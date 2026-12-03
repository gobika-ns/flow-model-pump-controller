# Flow Model Pump Controller (ESP32)

Firmware for a benchtop vascular flow model pump. It produces a pulsatile, heartbeat-like PWM drive, reads a pressure sensor, protects against overpressure and accepts text commands over serial.

> **Assessment only. Not intended for any medical or clinical use.**

- **Wokwi project:** `<paste your Wokwi link here>`
- **Demo video:** `<paste your video link here>`

---

## Board and simulation

| Item | Choice |
|---|---|
| Board | ESP32 DevKit (simulated in Wokwi) |
| Framework | ESP-IDF 5.x APIs (`gptimer`, `ledc`, `adc_oneshot`, `uart`, `nvs`, FreeRTOS), built through Wokwi's Arduino-ESP32 core (`sketch.ino`) |
| Language | C-style embedded code (compiled as C++ by the Arduino build) |
| Pump stand-in | Blue LED on a PWM pin |
| Pressure sensor stand-in | Potentiometer, 0-3.3 V = 0-300 mmHg |

## Pin map

| Function | ESP32 pin | Notes |
|---|---|---|
| Pump PWM | GPIO18 | 5 kHz, 10-bit LEDC, blue LED + 330 ohm to GND |
| Status LED (green) | GPIO19 | 330 ohm to GND |
| Fault LED (red) | GPIO5 | 330 ohm to GND |
| Push button | GPIO4 | other leg to GND, internal pull-up |
| Pressure sensor (pot wiper) | GPIO34 | ADC1_CH6, pot ends to 3V3 and GND |
| Serial (USB / UART0) | TX0 / RX0 | 115200 baud |

## Wiring diagram

```
                 +-------------------+
 3V3 ----------- | 3V3               |
 GND ----------- | GND               |
                 |                   |
 Pot wiper ----- | GPIO34 (ADC)      |
                 |                   |
 GPIO18 ---[330]--->|---- GND        |   Pump LED (blue)
 GPIO19 ---[330]--->|---- GND        |   Status LED (green)
 GPIO5  ---[330]--->|---- GND        |   Fault LED (red)
                 |                   |
 GPIO4 ---- Button ---- GND          |
                 +-------------------+
 Pot: one end to 3V3, other end to GND, middle pin (wiper) to GPIO34
```

`diagram.json` in this repo contains the same wiring for Wokwi.

---

## How it works

```
 1 kHz gptimer ISR --notify--> control_task (high priority)
        - pulsatile PWM generation + soft ramp
        - ADC @ 200 Hz, moving average, systolic/diastolic per beat
        - overpressure trip, button debounce, LEDs
 comm_task (low priority)
        - UART command parser, 10 Hz CSV stream, NVS save
 cmd_queue: comm_task / button  -->  control_task
 Task watchdog: control_task must check in every 200 ms
```

- **Timing:** a 1 kHz hardware timer interrupt wakes the control task. There are no blocking `delay()` loops in the control logic.
- **Pulsatile flow:** each beat is a half-sine "push" over the first 35% of the beat, then zero for the rest. Heart rate 40-180 BPM, stroke strength (peak duty) 10-100%.
- **Soft start/stop:** duty is scaled by a ramp factor that rises or falls over 1.5 s.
- **Pressure:** ADC sampled at 200 Hz, converted with a linear 0-3.3 V = 0-300 mmHg model, filtered with an 8-sample moving average. Systolic (peak) and diastolic (minimum) are latched at every beat boundary.
- **Safety:** two consecutive raw samples above the limit (about 10 ms) set the pump to 0 and enter FAULT. The default limit is 250 mmHg.
- **Watchdog:** the task watchdog resets the chip if the control task stops running (200 ms timeout).
- **Persistence:** BPM, pressure limit and stroke are saved to NVS and reloaded at boot. Saving is deferred while the pump is running so a flash write cannot delay the safety trip.

## State machine and controls

| State | Pump | Status LED (GPIO19) | Fault LED (GPIO5) |
|---|---|---|---|
| IDLE | off | off | off |
| RUNNING | pulsing | steady on | off |
| FAULT | off | fast blink | on |

- **Button:** in IDLE it starts the pump. In RUNNING it stops the pump with a smooth ramp-down. In FAULT it clears the fault if pressure is below the limit. It is debounced in software (4 samples x 5 ms).
- **Leaving FAULT:** the pump stays off until the user clears the fault with `CLEAR FAULT` or the button.

## Serial commands (115200 baud, newline terminated)

| Command | Effect |
|---|---|
| `START` | Start the pump (ramps up). Rejected while in FAULT. |
| `STOP` | Ramp down and return to IDLE |
| `STATUS` | Print state, BPM, limit, stroke, pressure, last systolic/diastolic |
| `SET BPM <40-180>` | Set heart rate |
| `SET PMAX <50-300>` | Set overpressure limit (mmHg) |
| `SET STROKE <10-100>` | Set peak duty cycle (%) |
| `CLEAR FAULT` | Leave FAULT (only if pressure is below the limit) |
| `STREAM ON` / `STREAM OFF` | Enable or disable the live CSV stream |
| `TESTWDT` | Deliberately hang the control task to demonstrate the watchdog reset |
| `HELP` | List commands |

Invalid or out-of-range input returns a clear message, for example:

```
> SET BPM 500
ERR: BPM out of range (40-180)
```

**Live stream (10 Hz, CSV):** `time_ms,pressure_mmHg,bpm,state`

```
58436,120.3,70,RUNNING
```

Command replies start with `OK`, `ERR` or `STATUS`, so a host tool can tell them apart from the CSV lines.

---

## Run it in Wokwi (the way this project was built)

1. Create a new **ESP32** project on wokwi.com.
2. Delete `main.c`. Create `sketch.ino` and paste the contents of this repo's `sketch.ino`.
3. Open the `diagram.json` tab and paste this repo's `diagram.json`.
4. Click **Start**, then use the serial monitor.

Quick test:

```
HELP
STATUS
SET BPM 90
START
```

Drag the potentiometer above about 83% of its range (about 250 mmHg) while running to trigger the overpressure FAULT. Turn it back down and send `CLEAR FAULT`. Send `TESTWDT` to see the watchdog reset the chip.

## Build and flash on real hardware (ESP-IDF)

The same code can be built as a plain ESP-IDF project (ESP-IDF 5.2 or newer):

1. Create an ESP-IDF project and put the code in `main/main.c`, using `app_main()` as the entry point instead of `setup()`.
2. Set the target and build:
   ```
   idf.py set-target esp32
   idf.py build
   ```
3. Flash and open the monitor (replace the port):
   ```
   idf.py -p COM3 flash monitor
   ```

For real sensors, replace the potentiometer with a 0-3.3 V pressure sensor and the LED with a MOSFET-driven pump. Do not connect it to a real medical setup.

## Repository contents

| File | Purpose |
|---|---|
| `sketch.ino` | Firmware for Wokwi (Arduino-ESP32 core) |
| `diagram.json` | Wokwi circuit |
| `README.md` | This file |

## Limitations

- The pressure input is a potentiometer, so there is no real fluid response to the pump. Pressure follows the pot, not the pump output.
- The ADC is treated as linear over 0-3.3 V, as the task specifies. Real ESP32 ADCs are not perfectly linear near the ends of the range.
- Host-side unit tests and a PC plotting tool were not included.
