/*
 * Flow Model Pump Controller  (ESP32, ESP-IDF, FreeRTOS)
 * ------------------------------------------------------
 * ASSESSMENT ONLY - not intended for medical or clinical use.
 *
 * Architecture
 *   gptimer ISR (1 kHz) --notify--> control_task (high prio)
 *       - pulsatile PWM generation + soft ramp
 *       - ADC sampling @200 Hz, moving average, systolic/diastolic per beat
 *       - overpressure trip (-> FAULT, pump off), button debounce, LEDs
 *   comm_task (low prio)
 *       - UART0 command parser, 10 Hz CSV stream, NVS save
 *   cmd_queue: comm_task / button -> control_task (START, STOP, CLEAR, ...)
 *   Task watchdog: control_task must check in, else the chip resets.
 *
 * Pins:  PUMP PWM=GPIO18  STATUS LED=GPIO19  FAULT LED=GPIO5
 *        BUTTON=GPIO4 (to GND, internal pull-up)  PRESSURE (pot)=GPIO34 (ADC1_CH6)
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <ctype.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/gptimer.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"

/* ---------------- Pins ---------------- */
#define PIN_PUMP_PWM    GPIO_NUM_18
#define PIN_LED_STATUS  GPIO_NUM_19
#define PIN_LED_FAULT   GPIO_NUM_5
#define PIN_BUTTON      GPIO_NUM_4
#define ADC_CH_PRESSURE ADC_CHANNEL_6          /* GPIO34 */

/* ---------------- Tunables ---------------- */
#define BPM_MIN 40
#define BPM_MAX 180
#define BPM_DEFAULT 70
#define PMAX_MIN 50
#define PMAX_MAX 300
#define PMAX_DEFAULT 250
#define STROKE_MIN 10
#define STROKE_MAX 100
#define STROKE_DEFAULT 80

#define SYSTOLE_PERCENT   35        /* part of each beat where the pump pushes */
#define RAMP_MS           1500      /* soft start / stop time */
#define ADC_PERIOD_MS     5         /* 200 Hz sampling */
#define FILTER_N          8         /* moving average length (40 ms) */
#define TRIP_SAMPLES      2         /* consecutive over-limit samples (10 ms) */
#define DEBOUNCE_SAMPLES  4         /* 4 x 5 ms = 20 ms */
#define WDT_TIMEOUT_MS    200
#define PWM_BITS          10
#define STREAM_PERIOD_US  100000    /* 10 Hz */

/* ---------------- Shared state ---------------- */
typedef enum { ST_IDLE, ST_RUNNING, ST_FAULT } state_t;
static const char *STATE_NAME[] = { "IDLE", "RUNNING", "FAULT" };

static volatile state_t g_state  = ST_IDLE;
static volatile int   g_bpm      = BPM_DEFAULT;
static volatile int   g_pmax     = PMAX_DEFAULT;
static volatile int   g_stroke   = STROKE_DEFAULT;
static volatile float g_pressure = 0;        /* filtered, mmHg */
static volatile float g_sys      = 0;        /* last beat systolic  */
static volatile float g_dia      = 0;        /* last beat diastolic */
static volatile bool  g_stream   = true;
static volatile bool  g_settings_dirty = false;

typedef enum { CMD_START, CMD_STOP, CMD_CLEAR_FAULT, CMD_TEST_WDT } cmd_t;
static QueueHandle_t s_cmd_q;
static TaskHandle_t  s_ctrl_task;
static adc_oneshot_unit_handle_t s_adc;

/* ---------------- Helpers ---------------- */
static inline float adc_to_mmhg(int raw) { return (float)raw * 300.0f / 4095.0f; } /* 0-3.3V = 0-300 */

static void pump_set(float duty01)
{
    if (duty01 < 0) duty01 = 0;
    if (duty01 > 1) duty01 = 1;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (uint32_t)(duty01 * ((1 << PWM_BITS) - 1)));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

/* Half-sine "systolic push" in the first part of the beat, zero afterwards */
static float pulse_shape(uint32_t t_ms, uint32_t period_ms)
{
    uint32_t sys_ms = period_ms * SYSTOLE_PERCENT / 100;
    if (t_ms >= sys_ms) return 0.0f;
    return sinf((float)M_PI * (float)t_ms / (float)sys_ms);
}

static void tx(const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n > 0) uart_write_bytes(UART_NUM_0, buf, n < (int)sizeof buf ? n : (int)sizeof buf - 1);
}

/* ---------------- Control task ---------------- */
static bool IRAM_ATTR on_timer_alarm(gptimer_handle_t t, const gptimer_alarm_event_data_t *e, void *u)
{
    BaseType_t hp = pdFALSE;
    vTaskNotifyGiveFromISR(s_ctrl_task, &hp);
    return hp == pdTRUE;
}

static void control_task(void *arg)
{
    esp_task_wdt_add(NULL);                       /* subscribe to watchdog */

    float    ramp = 0.0f;                         /* 0..1 soft start/stop factor */
    bool     stopping = false;
    uint32_t beat_ms = 0, tick = 0;
    float    sys_max = 0, dia_min = 999;

    float    buf[FILTER_N] = {0};
    int      bi = 0;
    bool     filt_init = false;
    int      over_cnt = 0;

    int      btn_prev = 0, btn_stable = 0, btn_cnt = 0;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  /* wake every 1 ms from timer ISR */
        esp_task_wdt_reset();
        tick++;

        /* ---- commands ---- */
        cmd_t c;
        while (xQueueReceive(s_cmd_q, &c, 0) == pdTRUE) {
            switch (c) {
            case CMD_START:
                if (g_state == ST_IDLE) { g_state = ST_RUNNING; beat_ms = 0; sys_max = 0; dia_min = 999; }
                if (g_state == ST_RUNNING) stopping = false;
                break;
            case CMD_STOP:
                if (g_state == ST_RUNNING) stopping = true;
                break;
            case CMD_CLEAR_FAULT:
                if (g_state == ST_FAULT && g_pressure < g_pmax) { g_state = ST_IDLE; over_cnt = 0; }
                break;
            case CMD_TEST_WDT:
                while (1) { __asm__ volatile(""); }   /* deliberate hang: watchdog must reset us */
            }
        }

        /* ---- every 5 ms: ADC + button ---- */
        if (tick % ADC_PERIOD_MS == 0) {
            int raw = 0;
            adc_oneshot_read(s_adc, ADC_CH_PRESSURE, &raw);
            float mmhg = adc_to_mmhg(raw);

            if (!filt_init) { for (int i = 0; i < FILTER_N; i++) buf[i] = mmhg; filt_init = true; }
            buf[bi] = mmhg; bi = (bi + 1) % FILTER_N;
            float sum = 0; for (int i = 0; i < FILTER_N; i++) sum += buf[i];
            float filt = sum / FILTER_N;
            g_pressure = filt;

            if (g_state == ST_RUNNING) {
                if (filt > sys_max) sys_max = filt;
                if (filt < dia_min) dia_min = filt;

                /* Safety: trip on raw (unfiltered) samples for fast reaction */
                over_cnt = (mmhg > g_pmax) ? over_cnt + 1 : 0;
                if (over_cnt >= TRIP_SAMPLES) {
                    pump_set(0);                  /* pump off immediately */
                    ramp = 0; stopping = false;
                    g_state = ST_FAULT;
                }
            }

            /* Debounced push button (active low) */
            int lvl = (gpio_get_level(PIN_BUTTON) == 0);
            if (lvl != btn_prev) { btn_prev = lvl; btn_cnt = 0; }
            else if (btn_cnt < DEBOUNCE_SAMPLES && ++btn_cnt == DEBOUNCE_SAMPLES && lvl != btn_stable) {
                btn_stable = lvl;
                if (lvl) {                        /* press event */
                    cmd_t b;
                    if (g_state == ST_FAULT)                b = CMD_CLEAR_FAULT;
                    else if (g_state == ST_IDLE || stopping) b = CMD_START;
                    else                                    b = CMD_STOP;
                    xQueueSend(s_cmd_q, &b, 0);
                }
            }
        }

        /* ---- 1 kHz: pump waveform ---- */
        if (g_state == ST_RUNNING) {
            float step = 1.0f / RAMP_MS;
            ramp += stopping ? -step : step;
            if (ramp > 1) ramp = 1;
            if (ramp <= 0) { ramp = 0; pump_set(0); if (stopping) { stopping = false; g_state = ST_IDLE; } }

            uint32_t period = 60000u / (uint32_t)g_bpm;
            if (++beat_ms >= period) {            /* new beat: latch sys/dia */
                beat_ms = 0;
                g_sys = sys_max; g_dia = dia_min;
                sys_max = 0; dia_min = 999;
            }
            if (g_state == ST_RUNNING)
                pump_set(ramp * (g_stroke / 100.0f) * pulse_shape(beat_ms, period));
        } else {
            pump_set(0);
        }

        /* ---- LEDs: IDLE off, RUNNING steady, FAULT fast blink (+ red LED) ---- */
        int st = (g_state == ST_RUNNING) ? 1 : (g_state == ST_FAULT) ? ((tick / 100) & 1) : 0;
        gpio_set_level(PIN_LED_STATUS, st);
        gpio_set_level(PIN_LED_FAULT, g_state == ST_FAULT);
    }
}

/* ---------------- NVS ---------------- */
static void settings_load(void)
{
    nvs_handle_t h; int32_t v;
    if (nvs_open("pump", NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_i32(h, "bpm", &v) == ESP_OK && v >= BPM_MIN && v <= BPM_MAX) g_bpm = v;
    if (nvs_get_i32(h, "pmax", &v) == ESP_OK && v >= PMAX_MIN && v <= PMAX_MAX) g_pmax = v;
    if (nvs_get_i32(h, "stroke", &v) == ESP_OK && v >= STROKE_MIN && v <= STROKE_MAX) g_stroke = v;
    nvs_close(h);
}

static void settings_save(void)
{
    nvs_handle_t h;
    if (nvs_open("pump", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "bpm", g_bpm);
    nvs_set_i32(h, "pmax", g_pmax);
    nvs_set_i32(h, "stroke", g_stroke);
    nvs_commit(h);
    nvs_close(h);
}

/* ---------------- Command parser ---------------- */
static bool parse_int(const char *s, int *out)
{
    if (!s || !*s) return false;
    char *end; long v = strtol(s, &end, 10);
    if (*end) return false;
    *out = (int)v;
    return true;
}

static void send_cmd(cmd_t c) { xQueueSend(s_cmd_q, &c, 0); }

static void handle_line(char *line)
{
    for (char *p = line; *p; p++) *p = (char)toupper((unsigned char)*p);
    char *sv, *t0 = strtok_r(line, " \t", &sv);
    if (!t0) return;
    char *t1 = strtok_r(NULL, " \t", &sv);
    char *t2 = strtok_r(NULL, " \t", &sv);
    char *t3 = strtok_r(NULL, " \t", &sv);
    int n;

    if (!strcmp(t0, "START") && !t1) {
        if (g_state == ST_FAULT) tx("ERR: FAULT active, send CLEAR FAULT first\n");
        else { send_cmd(CMD_START); tx("OK START\n"); }
    } else if (!strcmp(t0, "STOP") && !t1) {
        send_cmd(CMD_STOP); tx("OK STOP\n");
    } else if (!strcmp(t0, "STATUS") && !t1) {
        tx("STATUS state=%s bpm=%d pmax=%d stroke=%d p=%.1f sys=%.1f dia=%.1f\n",
           STATE_NAME[g_state], g_bpm, g_pmax, g_stroke, g_pressure, g_sys, g_dia);
    } else if (!strcmp(t0, "SET") && t1 && t2 && !t3) {
        if (!strcmp(t1, "BPM")) {
            if (!parse_int(t2, &n)) tx("ERR: BPM needs an integer\n");
            else if (n < BPM_MIN || n > BPM_MAX) tx("ERR: BPM out of range (%d-%d)\n", BPM_MIN, BPM_MAX);
            else { g_bpm = n; g_settings_dirty = true; tx("OK BPM=%d\n", n); }
        } else if (!strcmp(t1, "PMAX")) {
            if (!parse_int(t2, &n)) tx("ERR: PMAX needs an integer\n");
            else if (n < PMAX_MIN || n > PMAX_MAX) tx("ERR: PMAX out of range (%d-%d)\n", PMAX_MIN, PMAX_MAX);
            else { g_pmax = n; g_settings_dirty = true; tx("OK PMAX=%d\n", n); }
        } else if (!strcmp(t1, "STROKE")) {
            if (!parse_int(t2, &n)) tx("ERR: STROKE needs an integer\n");
            else if (n < STROKE_MIN || n > STROKE_MAX) tx("ERR: STROKE out of range (%d-%d)\n", STROKE_MIN, STROKE_MAX);
            else { g_stroke = n; g_settings_dirty = true; tx("OK STROKE=%d\n", n); }
        } else tx("ERR: unknown SET parameter '%s' (BPM, PMAX, STROKE)\n", t1);
    } else if (!strcmp(t0, "CLEAR") && t1 && !strcmp(t1, "FAULT") && !t2) {
        if (g_state != ST_FAULT) tx("ERR: not in FAULT state\n");
        else if (g_pressure >= g_pmax) tx("ERR: pressure still above limit (%.1f mmHg)\n", g_pressure);
        else { send_cmd(CMD_CLEAR_FAULT); tx("OK FAULT cleared\n"); }
    } else if (!strcmp(t0, "STREAM") && t1 && !t2) {
        if (!strcmp(t1, "ON")) { g_stream = true; tx("OK STREAM ON\n"); }
        else if (!strcmp(t1, "OFF")) { g_stream = false; tx("OK STREAM OFF\n"); }
        else tx("ERR: use STREAM ON|OFF\n");
    } else if (!strcmp(t0, "TESTWDT") && !t1) {
        tx("OK hanging control task, expect watchdog reset\n");
        send_cmd(CMD_TEST_WDT);
    } else if (!strcmp(t0, "HELP")) {
        tx("Commands: START | STOP | STATUS | SET BPM <40-180> | SET PMAX <50-300> | "
           "SET STROKE <10-100> | CLEAR FAULT | STREAM ON|OFF | TESTWDT\n");
    } else {
        tx("ERR: invalid command (type HELP)\n");
    }
}

/* ---------------- Communication task ---------------- */
static void comm_task(void *arg)
{
    char line[64]; size_t len = 0; bool overflow = false;
    int64_t next = esp_timer_get_time() + STREAM_PERIOD_US;
    tx("\nPump controller ready. Type HELP.\n");

    for (;;) {
        uint8_t ch;
        if (uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(10)) > 0) {
            if (ch == '\r' || ch == '\n') {
                if (overflow) tx("ERR: line too long\n");
                else if (len) { line[len] = 0; handle_line(line); }
                len = 0; overflow = false;
            } else if (len < sizeof line - 1) line[len++] = (char)ch;
            else overflow = true;
        }

        int64_t now = esp_timer_get_time();
        if (now >= next) {                                 /* 10 Hz CSV: time_ms,pressure,bpm,state */
            next = (now > next + 500000) ? now + STREAM_PERIOD_US : next + STREAM_PERIOD_US;
            if (g_stream)
                tx("%lu,%.1f,%d,%s\n", (unsigned long)(now / 1000), g_pressure,
                   g_state == ST_RUNNING ? g_bpm : 0, STATE_NAME[g_state]);
        }

        /* Flash writes can stall the CPU, so only persist while the pump is not running */
        if (g_settings_dirty && g_state != ST_RUNNING) { g_settings_dirty = false; settings_save(); }
    }
}

/* ---------------- Init ---------------- */
void setup(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase(); nvs_flash_init();
    }
    settings_load();

    /* GPIO */
    gpio_config_t out = { .pin_bit_mask = (1ULL << PIN_LED_STATUS) | (1ULL << PIN_LED_FAULT),
                          .mode = GPIO_MODE_OUTPUT };
    gpio_config(&out);
    gpio_config_t in = { .pin_bit_mask = 1ULL << PIN_BUTTON, .mode = GPIO_MODE_INPUT,
                         .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&in);

    /* PWM (LEDC): 5 kHz, 10-bit */
    ledc_timer_config_t lt = { .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = (ledc_timer_bit_t)PWM_BITS,
                               .timer_num = LEDC_TIMER_0, .freq_hz = 5000, .clk_cfg = LEDC_AUTO_CLK };
    ledc_timer_config(&lt);
    ledc_channel_config_t lc = { .gpio_num = PIN_PUMP_PWM, .speed_mode = LEDC_LOW_SPEED_MODE,
                                 .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0 };
    ledc_channel_config(&lc);

    /* ADC1 (GPIO34) */
    adc_oneshot_unit_init_cfg_t ac = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&ac, &s_adc));
    adc_oneshot_chan_cfg_t cc = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12 };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, ADC_CH_PRESSURE, &cc));

    /* UART0 (USB serial) */
    uart_config_t uc = { .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                         .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                         .source_clk = UART_SCLK_DEFAULT };
    uart_param_config(UART_NUM_0, &uc);
    uart_driver_install(UART_NUM_0, 512, 512, 0, NULL, 0);

    /* Watchdog: reset the chip if control_task stops checking in */
    esp_task_wdt_config_t wdt = { .timeout_ms = WDT_TIMEOUT_MS, .idle_core_mask = 0, .trigger_panic = true };
    if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) ESP_ERROR_CHECK(esp_task_wdt_init(&wdt));

    s_cmd_q = xQueueCreate(8, sizeof(cmd_t));
    xTaskCreate(control_task, "control", 4096, NULL, configMAX_PRIORITIES - 2, &s_ctrl_task);
    xTaskCreate(comm_task,    "comm",    4096, NULL, 5, NULL);

    /* 1 kHz hardware timer -> ISR -> control_task */
    gptimer_handle_t gt;
    gptimer_config_t gc = { .clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP,
                            .resolution_hz = 1000000 };
    ESP_ERROR_CHECK(gptimer_new_timer(&gc, &gt));
    gptimer_alarm_config_t al = {};
    al.alarm_count = 1000;
    al.reload_count = 0;
    al.flags.auto_reload_on_alarm = true;
    ESP_ERROR_CHECK(gptimer_set_alarm_action(gt, &al));
    gptimer_event_callbacks_t cb = { .on_alarm = on_timer_alarm };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(gt, &cb, NULL));
    ESP_ERROR_CHECK(gptimer_enable(gt));
    ESP_ERROR_CHECK(gptimer_start(gt));
}

/* Arduino requires loop(); all work happens in the FreeRTOS tasks above */
void loop(void)
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}
