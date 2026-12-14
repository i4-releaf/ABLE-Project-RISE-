# ABLE Wokwi Simulation — Wire Mapping You Can Run

This is the **wire mapping diagram of the ABLE probe unit as a live Wokwi simulation**:
the same resolved design, pin-for-pin, with the real ESP32 code running on screen.
Wokwi is the right tool for this (free, browser-based, runs ESP32 Arduino code with
MPU6050 / DS18B20 / ultrasonic / buzzer / LED / servo parts; Tinkercad has no ESP32
and Proteus is paid desktop software).

## Files

| File | Role |
|---|---|
| `diagram.json` | The wiring — 30 parts, 44 connections, every pin name verified against Wokwi docs |
| `sketch.ino` | The probe firmware (same logic as the real `ABLE_Prototype.ino`, with `WOKWI_SIM 1`) |
| `libraries.txt` | Wokwi library list (auto-installed by Wokwi) |

## How to open it (2 minutes, no account needed to view)

1. Go to **wokwi.com** → *New Project* → **ESP32**.
2. Delete the template `sketch.ino` content and paste the content of `sketch.ino`.
3. Open the `diagram.json` tab (next to `sketch.ino`), delete its content, paste this
   project's `diagram.json`.
4. Create a new file named exactly `libraries.txt` and paste this project's
   `libraries.txt`.
5. Press the green **Play** button.

(VS Code users: install the *Wokwi Simulator* extension, drop the three files in a
folder, and run *Wokwi: Start Simulator*.)

## Component mapping (real ABLE part ↔ what you see)

| Real component | On screen | Pins | Live in simulation? |
|---|---|---|---|
| ESP32-WROOM-32 DevKit v1 | `wokwi-esp32-devkit-v1` (real part) | all 30 | ✅ full |
| MPU6050 IMU (0x68) | `wokwi-mpu6050` (real part) | D21/D22 I2C | ✅ drag the ball / set attrs |
| DS18B20 temp probe | `wokwi-ds18b20` (real part) | D4 + 4.7 kΩ pull-up | ✅ temperature slider |
| JSN-SR04T ultrasonic | `wokwi-hc-sr04` stand-in | D13 TRIG, D32 ECHO | ✅ distance slider 2–400 cm |
| Capacitive soil sensor | potentiometer stand-in | D34 | ✅ knob = wetness |
| 5 V pressure transducer | slide potentiometer stand-in | D35 | ✅ slider |
| Piezo vibration 801S | potentiometer stand-in | VP (GPIO36) | ✅ knob = tremor |
| Rain board FC-37 | potentiometer stand-in | VN (GPIO39) | ✅ knob = rain |
| 12 V siren | buzzer stand-in | D25 | ✅ audible |
| 12 V strobe | LED stand-in | D33 | ✅ |
| Yellow status LED | LED + 220 Ω (real values) | D2 | ✅ |
| Warning-flag servo (future) | `wokwi-servo` | D14 | ✅ raises at Tier 2+ |
| **Air780E GSM** | **logic analyzer CH0/CH1** | TX2→CH0, RX2←CH1 | 📡 AT bytes captured |
| **SX1276 LoRa** | **logic analyzer CH2–CH7** | SCK/MOSI/MISO/NSS/RST/DIO0 | 📡 SPI handshake captured |
| BMP280 | — (no Wokwi part) | shares I2C D21/D22 | simulated in code, labeled |
| Solar/TP4056/18650/boosts | — (no Wokwi parts, no power netlist) | — | VIN = 5 V rail, 3V3 = 3.3 V rail |

The GSM and LoRa modules have no Wokwi equivalents and Wokwi custom chips require
compiling to WASM — so their **lines are wired to the 8-channel logic analyzer**,
which is a real Wokwi part: stop the simulation, and Wokwi downloads a `.vcd`
waveform file in which you can read the actual AT-command bytes (TX2) and the
LoRa SPI handshake. The wiring stays visible and real traffic flows on it.

## Things to try (30-second demo of a Tier-2 alert)

1. Press **Play**, watch the Serial Monitor boot log.
2. Click `potSoil` and press **Page Up** a few times (wetness ↑) — or drag the
   MPU6050 ball past 8°, or click `potVib` and raise it (tremor), or slide
   `hc1` distance below 25 cm.
3. After 3 consecutive samples above threshold the tier rises:
   **buzzer sounds first**, strobe + status LED blink, the flag servo raises,
   `[LORA TX]` prints, and **3 seconds later** the SMS attempt fires —
   the AT bytes `AT+CMGF=1 … AT+CMGS="…"` appear on logic analyzer CH0
   (R1 sequencing rule from the evaluation, live on screen).
4. Type `t` in the Serial Monitor to force a test alert; `s` prints full status;
   `c` prints calibration.

## Fidelity notes (why sim ≠ hardware exactly)

- Pin numbers **match the real build exactly** (VP = GPIO36, VN = GPIO39 on the
  DevKit V1; RX2/TX2 = GPIO16/17).
- The 10k/20k and 2k/3.3k **voltage dividers are not simulated** — Wokwi's analog
  netlist does not support resistor networks with pots. The stand-in code applies
  the divider math itself, and the diagram labels where the physical resistors go.
- Wokwi models no power chain: the solar → TP4056 → 18650 → 5 V boost → MT3608
  12 V tree lives in `ABLE_Wire_Mapping_Diagram.png` and the workbook.
- `libraries.txt` pins the same libraries as the hardware build; set
  `WOKWI_SIM 0` in `sketch.ino` and the code paths match `ABLE_Prototype.ino`
  one-to-one (that file also got the piezo-vibration fix).

## Upgrade path

For a fully answering GSM module in the simulator, write a Wokwi **Custom Chip
(C API → WASM)** that responds to AT commands on UART2 — the firmware here already
speaks plain AT, so no code changes would be needed. That is a stretch goal beyond
the current deliverable, which keeps everything runnable with zero build steps.
