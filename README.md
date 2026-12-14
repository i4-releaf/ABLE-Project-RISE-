# ABLE — Automated Baguio Landslide Early-warning

ESP32 probe firmware, REV 3 full build (`ABLE-3.1`): SW420 vibration module,
tipping-bucket rain gauge, red alert LED, plus soil moisture, pore pressure,
DS18B20, MPU6050, BMP280, JSN-SR04T, SX1276 LoRa (915 MHz), Air780E GSM
and a 12 V siren. Three units; Unit 1 is the SMS gateway.

## Layout

| Path | What it is |
|---|---|
| `src/main.cpp` | The firmware — the only firmware in use. |
| `platformio.ini` | Build config: `esp32dev` (default, arduino-esp32 3.x) and `esp32dev-arduino2` (2.0.17). |
| `archive/ABLE_Prototype-1.ino` | Superseded rev-2 prototype (piezo 801S, FC-37 rain, strobe). Not flashed. |
| `archive/wokwi/` | Wokwi simulator fork + its diagram, library list and README. Not flashed. |
| `ABLE_Budget_*.md` | Project budget (FINAL is the current one). |
| `ABLE_Complete_Wiring_Instructions (1).pdf` | Step-by-step wiring guide. |
| `ABLE_Material_Compatibility_Evaluation.pdf` | Component compatibility / design evaluation. |
| `ABLE_Wiring_Connection_Table.xlsx` | Pin-by-pin connection workbook. |
| `ABLE_Wire_Mapping_Diagram.png` | Wire-mapping diagram — **rev 2**: shows the piezo 801S, FC-37 rain board and strobe. The firmware is rev 3 (SW420, tipping bucket, red LED). |

## Build and flash

PlatformIO is installed at `%USERPROFILE%\.platformio\penv\Scripts\pio.exe`
(not on PATH by default).

```powershell
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"
& $pio run                  # build  -> .pio/build/esp32dev/firmware.bin
& $pio run -t upload        # flash over USB
& $pio device monitor       # serial log, 115200
```

## Serial bench hooks (115200)

`p` readable status · `a` force Tier-2 alert · `s` status line · `c` calibration ·
`v` +1 vibration pulse · `b` +1 bucket tip · `r` clear rain window ·
`d` drain 300 mAh · `g` reset fuel gauge · `l` send one LoRa test packet ·
`i` LoRa radio status · `k` dry-run relay of a synthetic Unit-2 alert (no RF, no SMS) ·
`m` modem status (`AT+CPIN?`, `AT+CSQ`, `AT+CREG?`) · `n` send one test SMS.

## LoRa bench test (needs two boards)

A gateway can never print `[LORA RX]` without a second transmitter — the radio is
half-duplex. Flash a second board, then:

1. Gateway: press `i` - expect `ok=1`, and the boot line `[LORA] cfg 915.0 MHz …`.
2. Second board: press `l` — expect `[LORA TX] ABLE,1,TEST,…`.
3. Gateway: expect `[LORA RX] … (RSSI=… dBm, SNR=… dB)`.

Also watch for the 10-minute `[LORA TX] … ST …` heartbeat on every unit.

With a single board (no second radio) the RF link cannot be verified, but the
gateway's receive/relay software path can: press `k` and expect
`[RELAY] would SMS: ABLE relay from Unit2 [TIER2-WARNING]`. That exercises the
packet parser, tier field and SMS body without transmitting anything.

## Before field use

Set the deployment constants at the top of `src/main.cpp`: `NODE_ID` (1 =
gateway), `SMS_RECIPIENTS[]`, `DRY_SOIL_MV` / `WET_SOIL_MV` (measure per probe),
`BASELINE_DISTANCE_CM`, `mmPerTip`, `BATT_MAH`.

## Known issues

See the LoRa notes and remaining logic issues listed in the working notes /
commit history. Highlights in `src/main.cpp`:

- `LoRa.setTxPower(17)` uses the library's default RFO output — the RA-02
  antenna is on PA_BOOST. Needs `LoRa.setTxPower(17, PA_OUTPUT_PA_BOOST_PIN)`.
- `loraSend()` drops packets while the siren is active (R2), with no retry.
- `gatewayForward()` parses the sequence number as the tier (line 704).
- No LoRa CRC (`LoRa.enableCrc()`), no RSSI logging.
- `ALERT_REPEAT_MS` repeat branch is unreachable (line 742 nested in tier-change block).
- Non-gateway GSM stays awake from boot until the first hourly window expires.
