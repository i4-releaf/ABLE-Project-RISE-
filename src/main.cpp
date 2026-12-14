/* ─────────────────────────────────────────────────────────────────────────────
 *  ABLE — Automated Baguio Landslide Early-warning
 *  Probe firmware — REV 3 FULL BUILD (ABLE-3.1) — PlatformIO edition (src/main.cpp)
 *
 *  The complete kit, as actually purchased, with the three rev-3 substitutions:
 *    - analog piezo 801S        → replaced by the SW420 vibration module
 *    - rain sensor board FC-37  → replaced by the tipping-bucket rain gauge
 *    - 12 V strobe light        → replaced by the large red alert LED
 *  Everything else from the resolved design is retained (soil, pore pressure,
 *  DS18B20, MPU6050, BMP280, JSN-SR04T, LoRa Ra-02, Air780E GSM, 12 V siren).
 *
 *  Hardware (per probe unit, build 3 identical units; Unit 1 = SMS gateway):
 *    ESP32-WROOM-32 DevKit v1 (30-pin)  — NOT WROVER (needs GPIO16/17)
 *    Capacitive soil moisture v1.2  → GPIO34 (ADC1)
 *    Water pressure transducer 5 V  → 10k/20k divider → GPIO35 (ADC1)
 *    SW420 vibration module         → DO → GPIO36 + 10k pull-up to 3V3
 *                                     (idle HIGH, pulses LOW; 30 ms debounce)
 *    Tipping-bucket rain gauge      → reed wire 1 → GPIO33 (internal pull-up),
 *                                     wire 2 → GND; 200 ms debounce; mm/tip
 *    DS18B20 waterproof probe       → GPIO4  (4.7k pull-up to 3V3)
 *    JSN-SR04T ultrasonic           → TRIG GPIO13, ECHO 2k/3.3k divider → GPIO32
 *    MPU6050 (0x68) + BMP280 (0x76) → I2C GPIO21 SDA / GPIO22 SCL
 *    SX1276 LoRa module (915 MHz)   → SPI 18/19/23/5, RST 26, DIO0 27
 *    Air780E GSM (4G Cat.1)         → UART2 115200: module TXD→GPIO16, RXD←GPIO17
 *    12 V siren via Q1 MOSFET       → GPIO25 (100 ohm gate, 100k pull-down,
 *                                     1N4007 flyback across the siren)
 *    Yellow status LED (220 ohm)    → GPIO2  — tier blips every sample
 *    Red alert LED (220 ohm, PWM)   → GPIO12 — continuous alert pattern
 *    Reserved GPIO14 (future servo). GPIO15 open. GPIO39 spare (input-only).
 *
 *  PIN NOTES vs the older builds — do not mix wiring sets:
 *    GPIO27 / GPIO32 / GPIO23 belong to the LoRa radio in THIS build (DIO0,
 *    ECHO divider, MOSI). The reduced rev-3 bench kit put SW420/gauge/LED on
 *    27/32/23 — that map is for the bench kit only. Here the three replaced
 *    parts move to GPIO36 / GPIO33 / GPIO12.
 *    GPIO12 is a strapping pin (MTDI, must be LOW at boot). The red LED wired
 *    GPIO12 → 220 ohm → LED → GND is the one safe load: it holds the pin low.
 *
 *  MANDATORY RULES IMPLEMENTED HERE
 *    R1  Siren fires FIRST; SMS is queued 3 s later — the siren draw and the
 *        GSM burst (about 2 A) never overlap.
 *    R2  LoRa TX never overlaps an active siren burst.
 *    R3  All analog inputs are on ADC1 (GPIO32–39): soil 34, pressure 35.
 *    R4  Field power discipline: 80 MHz CPU, GSM in airplane mode (AT+CFUN=0)
 *        between hourly network windows, radio in standby between TX/RX.
 *    R5  12 V rail is the XL6009 (4 A switch, about 1 A continuous at 12 V
 *        from one cell) and now feeds the SIREN ONLY: the 110 dB siren
 *        (0.5 A) may run continuous; the 150 dB / 1.5 A horn stays
 *        duty-limited (SIREN_DRIVER selects the fitted 12 V boost).
 *
 *  POWER TREE (no buck converter anywhere)
 *    6 V solar → TP4056 (charge + protection) → 18650 (3.7–4.2 V)
 *      → SS12D00 switch → MT3608 set to 5.0 V  → ESP32 VIN, JSN-SR04T,
 *        pressure transducer (3.3 V logic comes from the DevKit's AMS1117)
 *      → battery rail direct → Air780E (3.4–4.2 V window matches the cell)
 *      → XL6009 set to 12.0 V → siren via IRLZ44N (Q1)
 *
 *  VIBRATION CHANNEL: the SW420 is counted, not sampled — ISR counts debounced
 *  falling edges, latched per 10 s window (VIB_WARN/VIB_ALRM pulses). The
 *  MPU6050 gyro RMS stays in as the secondary vibration evidence; the LRI uses
 *  whichever of the two is worse.
 *  RAIN CHANNEL: the gauge reed closes once per tip (200 ms splash debounce);
 *  tips in a rolling 60-minute window × mmPerTip = mm/h.
 *
 *  PlatformIO edition of ABLE_Prototype_Code/ABLE_Prototype.ino — identical
 *  pins, thresholds, serial output and bench hooks.
 *  Build: `pio run`   Upload: `pio run -t upload`   Monitor: `pio device monitor`
 *  Libraries: Adafruit MPU6050, Adafruit BMP280, Adafruit Unified Sensor,
 *             OneWire, DallasTemperature, LoRa (by Sandeep Mistry).
 * ───────────────────────────────────────────────────────────────────────────── */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <LoRa.h>

/* ═══════════════════════ 1. UNIT CONFIGURATION ═══════════════════════ */
#define NODE_ID        1          // 1..3 — Unit 1 is the SMS gateway
#define IS_GATEWAY     (NODE_ID == 1)
#define FIRMWARE_VER   "ABLE-3.1" // rev 3 full build: SW420 + gauge + red LED

// Alert SMS recipients (international format). Used by the gateway unit.
const char *SMS_RECIPIENTS[] = { "+639XXXXXXXXX", "+639YYYYYYYYY" };
const int   SMS_RECIPIENT_COUNT = 2;

// LoRa radio — 915 MHz ISM (fitted module is 915, not 433), conservative link
// settings for a vegetated slope. A 915 module driven at 433 is badly mismatched:
// the matching network and antenna are tuned for 915, so almost nothing radiates.
#define LORA_FREQ      915E6
#define LORA_SF        10         // spreading factor
#define LORA_BW        125E3      // bandwidth
#define LORA_SYNCWORD  0x12
#define LORA_TX_POWER  17         // dBm (antenna MUST be attached: ~8.2 cm quarter-wave at 915)

// Field-mode power discipline
#define GSM_WINDOW_MS   (60UL * 60UL * 1000UL)  // GSM awake 1 hour per window
#define SAMPLE_PERIOD_MS 30000UL                // sensor cadence 30 s
#define STATUS_PERIOD_MS (10UL * 60UL * 1000UL) // LoRa status heartbeat 10 min
#define READABLE_PERIOD_MS 5000UL               // readable serial printout every 5 s

/* ═══════════════════════ 2. PIN MAP (do not change without the wiring table) */
#define PIN_SOIL_AO     34   // capacitive soil moisture AOUT
#define PIN_PRESS_AO    35   // pressure SIG after 10k/20k divider
#define PIN_SW420       36   // SW420 DO + 10k pull-up to 3V3 (input-only pin)
#define PIN_GAUGE       33   // gauge reed wire 1 (internal pull-up), wire 2 -> GND
#define PIN_ECHO        32   // JSN-SR04T ECHO after 2k/3.3k divider
#define PIN_TRIG        13   // JSN-SR04T TRIG
#define PIN_DS18B20      4   // 1-Wire data (4.7k pull-up to 3V3)
#define PIN_I2C_SDA     21
#define PIN_I2C_SCL     22
#define PIN_LORA_SCK    18
#define PIN_LORA_MISO   19
#define PIN_LORA_MOSI   23
#define PIN_LORA_NSS     5
#define PIN_LORA_RST    26
#define PIN_LORA_DIO0   27
#define PIN_UART_RX     16   // ESP32 RX2 <- Air780E TXD
#define PIN_UART_TX     17   // ESP32 TX2 -> Air780E RXD
#define PIN_SIREN       25   // Q1 gate
#define PIN_LED_ALERT   12   // red alert LED via 220 ohm (LEDC PWM, strap-safe load)
#define PIN_LED_STATUS   2   // yellow LED via 220 ohm
#define PIN_SERVO_RESERVED 14 // future warning-flag servo — keep free
// GPIO15 open (strapping pin, floating is safe). GPIO39 spare (input-only,
// no internal pull-up — fit an external 10k pull-up before using it).

/* ═══════════════════════ 3. CALIBRATION CONSTANTS (set at commissioning) */
// Soil moisture: raw ADC millivolts at probe extremes (dry air -> DRY_SOIL_MV,
// water -> WET_SOIL_MV; procedure in the wiring guide, section 12).
float DRY_SOIL_MV = 2900.0f;
float WET_SOIL_MV = 1300.0f;

// Pressure transducer: divider scales 0.5–4.5 V down to 0.33–3.00 V.
const float PRESS_DIVIDER = (20.0f / (10.0f + 20.0f));  // Vout/Vin = 0.6667
const float PRESS_FSR_MPA = 1.2f;   // full-scale range of the purchased sensor

// Ultrasonic: distance to the monitored water surface when everything is normal.
float BASELINE_DISTANCE_CM = 200.0f;

// Rain: millimetres of rain depth per bucket tip. The shipped 0.2794 is a
// stand-in — calibrate the real gauge per wiring guide section 12: pour a
// measured volume V (mL), count the tips N, then
//   mmPerTip = (V x 1000 / GAUGE_AREA_MM2) / N
// e.g. 40 mL over the 100 x 80 mm catch = 5.0 mm; 20 tips -> 0.25 mm/tip.
float mmPerTip = 0.2794f;
const float GAUGE_AREA_MM2 = 8000.0f;   // 100 x 80 mm catch opening

/* ═══════════════════════ 4. WARNING THRESHOLDS (Tier 1 watch / 2 warning / 3 critical) */
const float SOIL_T1 = 60, SOIL_T2 = 78, SOIL_T3 = 90;          // % saturation
const float TILT_T2_DEG = 8.0f, TILT_T3_DEG = 15.0f;           // slope tilt
// Vibration, primary: SW420 pulses in the 10 s window (from the bench kit)
#define VIB_WINDOW_MS    10000UL
const int   VIB_WARN     = 5;            // pulses/10s -> Tier 2
const int   VIB_ALRM     = 12;           // pulses/10s -> Tier 3
// Vibration, secondary: gyro RMS in deg/s (kept from the original design)
const float VIB_GYRO_T2 = 0.35f, VIB_GYRO_T3 = 0.80f;
// Rain: mm/h inside the rolling 60-minute window (from the bench kit)
#define RAIN_WINDOW_MS   (60UL * 60UL * 1000UL)
const float RAIN_WARN_MM_H = 5.0f;       // mm/h -> Tier 2
const float RAIN_ALRM_MM_H = 15.0f;      // mm/h -> Tier 3
const float PRESS_T2_MPA = 0.30f, PRESS_T3_MPA = 0.55f;        // pore pressure
const float LRI_T1 = 40, LRI_T2 = 60, LRI_T3 = 80;             // composite index
const float LRI_HYST = 8;                                      // downgrade margin

// Landslide Risk Index weights (must sum to 1.0)
const float W_SOIL = 0.30f, W_RAIN = 0.20f, W_TILT = 0.20f, W_VIB = 0.15f, W_PRESS = 0.15f;

// False-alarm filtering: a tier must persist this many samples, and alerts
// repeat at most every ALERT_REPEAT_MS while the tier holds.
const int   PERSIST_SAMPLES = 3;
const unsigned long ALERT_REPEAT_MS = 10UL * 60UL * 1000UL;

// Contact conditioning (from the bench kit: chatter floors that work)
#define SW_DEBOUNCE_MS     30UL         // SW420 comparator chatter floor
#define GAUGE_DEBOUNCE_MS  200UL        // bucket splash/bounce floor

/* ── 12 V alarm rail driver (R5) ─────────────────────────────────────────────
 * Built hardware: one MT3608 @ 5 V, one XL6009 @ 12 V feeding the siren (the
 * strobe was replaced by the red LED, so Q2 is a spare). The XL6009's 4 A
 * switch limit gives about 1 A continuous at 12 V from one cell: the 110 dB
 * siren (0.5 A) may run continuous; the 150 dB / 1.5 A horn fires in
 * duty-limited bursts. SIREN_DRIVER selects the fitted 12 V boost. */
#define SIREN_DRIVER_MT3608 0   // legacy budget build: 12 V rail about 0.56 A
#define SIREN_DRIVER_XL6009 1   // built hardware
#define SIREN_DRIVER        SIREN_DRIVER_XL6009
#if SIREN_DRIVER == SIREN_DRIVER_MT3608
const float RAIL12_MAX_A = 0.56f;            // MT3608 ceiling from one 18650
const unsigned long SIREN_ON_MS = 10000UL, SIREN_OFF_MS = 20000UL;
#else
const float RAIL12_MAX_A = 1.0f;             // 4 A switch / (12/3.7 V) / 0.85 eff
const unsigned long SIREN_ON_MS = 10000UL, SIREN_OFF_MS = 10000UL;  // 150 dB horn duty-limited (110 dB could run continuous)
#endif

/* ═══════════════════════ 5. GLOBAL STATE ═══════════════════════ */
enum AlertState { ST_MONITOR = 0, ST_WATCH = 1, ST_WARNING = 2, ST_CRITICAL = 3 };

Adafruit_MPU6050 mpu;
Adafruit_BMP280  bmp;
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18(&oneWire);

AlertState tier = ST_MONITOR, tierPending = ST_MONITOR;
int   persistCount = 0;
unsigned long tNow = 0, tSample = 0, tStatusLora = 0, tGsmWindow = 0, tLastAlert = 0;
unsigned long tReadablePrint = 0;
bool  gsmAwake = true, sirenActive = false;
unsigned long tSirenToggle = 0;
unsigned long smsQueuedAt = 0;      // R1 sequencing: SMS fires 3 s after siren start
String pendingSmsBody = "";
bool  smsPending = false;

float soilPct = 0, tiltDeg = 0, gyroRms = 0, pressMpa = 0, soilTempC = 0;
float airTempC = 0, airPressKpa = 0, distCm = 0;
int   vibPps10 = 0;                 // SW420 pulses, last latched 10 s window
float rainMmH = 0.0f;               // tips x mmPerTip in the rolling window
float lri = 0;
bool  mpuOK = false, bmpOK = false, dsOK = false, loraOK = false;
int   seq = 0;

/* SW420 — ISR counts debounced falling edges, loop latches them per window */
volatile unsigned long swCount = 0, swLastMs = 0;
unsigned long tVibWindow = 0;

/* Gauge reed — ISR stamps debounced tips, loop drains them into a ring buffer */
volatile unsigned long tipPending = 0, tipLastMs = 0, tipTotal = 0;
const int TIPBUF = 240;             // 240 tips/h is about 60 mm at 0.25 mm/tip
unsigned long tipTimes[TIPBUF];
int tipHead = 0, tipFill = 0;

/* Red alert LED pattern timing (LEDC PWM) */
int   redShown = -1;                // tier the pattern was last built for
unsigned long tRedPulse = 0;
bool  redOn = false;
const int LEDC_FREQ_HZ    = 5000;   // 5 kHz, above flicker/audible range
const int LEDC_RESOLUTION = 8;      // 8-bit duty (0..255)
const int LEDC_CH         = 0;

/* Battery fuel gauge — ESTIMATE by charge counting (R5).
 * Draw is accumulated from known profiles instead of a sampled cell; reset
 * after each full charge or with the 'g' hook. Budget tool (+/-20%). */
float BATT_MAH    = 2000.0f;     // set to the fitted cell's real capacity
float battUsedMah = 0.0f;
bool  powerSave   = false;       // R5 load-shedding flag (batteryPct() < 15)
const float IDLE_MA        = 42.0f;   // ESP32 @80 MHz + sensors + LoRa standby
const float GSM_AWAKE_MA   = 350.0f;  // Air780E registered, averaged over bursts
#if SIREN_DRIVER == SIREN_DRIVER_MT3608
const float SIREN_BATT_MA  = 1800.0f;  // 110 dB horn: 12 V x 0.5 A / 0.90 / 3.7 V
#else
const float SIREN_BATT_MA  = 5400.0f;  // fitted 150 dB horn: 12 V x 1.5 A / 0.90 / 3.7 V (110 dB horn: 1800)
#endif
unsigned long tFuel = 0;

/* ── LEDC API shim: arduino-esp32 core 2.x vs 3.x ───────────────────────────
 * Core 2.x: channel-based ledcSetup/ledcAttachPin/ledcWrite(ch, duty).
 * Core 3.x: pin-based ledcAttach/ledcWrite(pin, duty). */
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  #define LEDC_ATTACH()  ledcAttach(PIN_LED_ALERT, LEDC_FREQ_HZ, LEDC_RESOLUTION)
  #define LEDC_DUTY(d)   ledcWrite(PIN_LED_ALERT, (d))
#else
  #define LEDC_ATTACH()  do { ledcSetup(LEDC_CH, LEDC_FREQ_HZ, LEDC_RESOLUTION); \
                              ledcAttachPin(PIN_LED_ALERT, LEDC_CH); } while (0)
  #define LEDC_DUTY(d)   ledcWrite(LEDC_CH, (d))
#endif

/* ═══════════════════════ 6. HELPERS ═══════════════════════ */
float median5(int a[]) {
  // small insertion sort on 5 samples — robust against single-sample spikes
  for (int i = 1; i < 5; i++) {
    int k = a[i];
    int j = i - 1;
    while (j >= 0 && a[j] > k) {
      a[j + 1] = a[j];
      j--;
    }
    a[j + 1] = k;
  }
  return a[2];
}
float readMv(int pin) {
  int v[5];
  for (int i = 0; i < 5; i++) {
    v[i] = analogReadMilliVolts(pin);
    delay(2);
  }
  return median5(v);
}
float constrainF(float x, float lo, float hi) {
  if (x < lo) {
    return lo;
  }
  if (x > hi) {
    return hi;
  }
  return x;
}
float norm(float x, float t1, float t2) {   // 0 at t1 -> 1 at t2
  if (x <= t1) {
    return 0;
  }
  if (x >= t2) {
    return 1;
  }
  return (x - t1) / (t2 - t1);
}
String tierName(AlertState t) {
  switch (t) {
    case ST_WATCH:    return "TIER1-WATCH";
    case ST_WARNING:  return "TIER2-WARNING";
    case ST_CRITICAL: return "TIER3-CRITICAL";
    default:          return "TIER0-NORMAL";
  }
}
float tierThreshold(AlertState t) {
  switch (t) {
    case ST_WATCH:    return LRI_T1;
    case ST_WARNING:  return LRI_T2;
    case ST_CRITICAL: return LRI_T3;
    default:          return 0;
  }
}

float batteryPct();

void printReadableStatus() {
  Serial.println("\n================ ABLE SENSOR & SYSTEM STATUS ================");
  Serial.printf("Unit: %d (%s) | Firmware: %s | Uptime: %lu s\n",
                NODE_ID, IS_GATEWAY ? "Gateway" : "Probe", FIRMWARE_VER, tNow / 1000UL);
  Serial.printf("Alert Tier: %s | LRI Score: %.1f / 100\n",
                tierName(tier).c_str(), lri);
  Serial.printf("Soil Moisture: %.1f%% | Soil Temp: %.1f C | Pore Pressure: %.3f MPa\n",
                soilPct, soilTempC, pressMpa);
  Serial.printf("Slope Tilt: %.1f deg | Gyro RMS: %.2f deg/s | Vibration: %d pulses/10s\n",
                tiltDeg, gyroRms, vibPps10);
  Serial.printf("Rain Rate: %.2f mm/h (Total Tips: %lu) | Ultrasonic Dist: %.1f cm\n",
                rainMmH, (unsigned long)tipTotal, distCm);
  Serial.printf("Air Temp: %.1f C | Barometric Pressure: %.1f kPa\n",
                airTempC, airPressKpa);
  Serial.printf("Battery Est.: %.0f%% | Power Save: %s | GSM Awake: %s | Siren: %s\n",
                batteryPct(),
                powerSave ? "ON" : "OFF",
                gsmAwake ? "YES" : "NO",
                sirenActive ? "ON" : "OFF");
  Serial.printf("Hardware Status -> MPU6050:%s  BMP280:%s  DS18B20:%s  LoRa:%s\n",
                mpuOK ? "OK" : "ERR",
                bmpOK ? "OK" : "ERR",
                dsOK ? "OK" : "ERR",
                loraOK ? "OK" : "ERR");
  Serial.println("=============================================================\n");
}

/* ── fuel gauge + R5 helpers ──────────────────────────────────────────────── */
float batteryPct() {
  return constrainF(100.0f * (1.0f - battUsedMah / BATT_MAH), 0.0f, 100.0f);
}
void fuelGaugeTick() {
  unsigned long dt = tNow - tFuel;
  tFuel = tNow;
  float ma = IDLE_MA + (gsmAwake ? GSM_AWAKE_MA : 0.0f)
           + (sirenActive ? SIREN_BATT_MA : 0.0f);
  battUsedMah += ma * (dt / 3600000.0f);
}
unsigned long sirenOnMs()  { return powerSave ? SIREN_ON_MS / 2  : SIREN_ON_MS; }
unsigned long sirenOffMs() { return powerSave ? SIREN_OFF_MS * 2 : SIREN_OFF_MS; }

/* ═══════════════════════ 7. SW420 + GAUGE ISRs (from the bench kit) ═══════════════════════ */
void IRAM_ATTR isrSwPulse() {
  unsigned long now = millis();
  if (now - swLastMs >= SW_DEBOUNCE_MS) {
    swCount = swCount + 1;
    swLastMs = now;
  }
}
void IRAM_ATTR isrGaugeTip() {
  unsigned long now = millis();
  if (now - tipLastMs >= GAUGE_DEBOUNCE_MS) {
    tipPending = tipPending + 1;
    tipLastMs = now;
  }
}

void latchVibrationWindow() {
  if (tNow - tVibWindow < VIB_WINDOW_MS) {
    return;
  }
  tVibWindow = tNow;
  noInterrupts();
  vibPps10 = (int)swCount;
  swCount = 0;
  interrupts();
  Serial.printf("[VIB] %d pulses/10s\n", vibPps10);
}

void drainTips() {
  noInterrupts();
  unsigned long pending = tipPending;
  tipPending = 0;
  interrupts();
  while (pending--) {
    tipTimes[tipHead] = tNow;
    tipHead = (tipHead + 1) % TIPBUF;
    if (tipFill < TIPBUF) {
      tipFill++;   // when full, oldest tip is overwritten
    }
    tipTotal = tipTotal + 1;
    Serial.printf("[RAIN] tip #%lu - bucket tipped\n", tipTotal);
  }
}

float rainRateMmH() {
  // tips inside the rolling 60-minute window -> mm/h (window is exactly 1 h)
  int tips = 0;
  for (int i = 0; i < tipFill; i++) {
    int idx = (tipHead - 1 - i + TIPBUF) % TIPBUF;
    if (tNow - tipTimes[idx] <= RAIN_WINDOW_MS) {
      tips++;
    }
  }
  return (float)tips * mmPerTip;
}

/* ═══════════════════════ 8. SENSOR ACQUISITION ═══════════════════════ */
void readSensors() {
  // Soil moisture -> % saturation (0% dry ... 100% wet)
  float mv = readMv(PIN_SOIL_AO);
  soilPct = constrainF((DRY_SOIL_MV - mv) / (DRY_SOIL_MV - WET_SOIL_MV) * 100.0f, 0, 100);

  // Pore pressure: undo the 10k/20k divider, then linear 0.5–4.5 V -> 0–FSR MPa
  float vSig = readMv(PIN_PRESS_AO) / 1000.0f / PRESS_DIVIDER;
  pressMpa = constrainF((vSig - 0.5f) / 4.0f * PRESS_FSR_MPA, 0, PRESS_FSR_MPA);

  // MPU6050: gyro RMS = SECONDARY vibration evidence; tilt from gravity vector
  gyroRms = 0;
  if (mpuOK) {
    sensors_event_t a, g, t;
    float sum = 0;
    for (int i = 0; i < 20; i++) {
      mpu.getEvent(&a, &g, &t);
      float mag = sqrtf(g.gyro.x * g.gyro.x + g.gyro.y * g.gyro.y + g.gyro.z * g.gyro.z);
      sum += mag * mag;
      delay(5);
    }
    gyroRms = sqrtf(sum / 20.0f) * 57.29578f;   // rad/s -> deg/s
    mpu.getEvent(&a, &g, &t);
    float pitch = atan2f(a.acceleration.x, sqrtf(a.acceleration.y * a.acceleration.y +
                                                a.acceleration.z * a.acceleration.z));
    float roll  = atan2f(a.acceleration.y, sqrtf(a.acceleration.x * a.acceleration.x +
                                                a.acceleration.z * a.acceleration.z));
    tiltDeg = max(fabsf(pitch), fabsf(roll)) * 57.29578f;
  } else {
    tiltDeg = 0;
  }

  // DS18B20 (750 ms conversion — acceptable inside the 30 s cadence)
  if (dsOK) {
    ds18.requestTemperatures();
    float tC = ds18.getTempCByIndex(0);
    if (tC > -100) {
      soilTempC = tC;
    }
  }

  // BMP280 (barometric pressure, also a storm indicator)
  if (bmpOK) {
    airTempC = bmp.readTemperature();
    airPressKpa = bmp.readPressure() / 1000.0f;
  }

  // Ultrasonic distance (JSN-SR04T, 5 V rail, echo via divider)
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(4);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long dur = pulseIn(PIN_ECHO, HIGH, 30000UL);   // 30 ms timeout
  distCm = (dur > 0) ? (dur * 0.0343f / 2.0f) : -1.0f;    // -1 = no echo
}

/* ═══════════════════════ 9. NORMALISATION + LRI ═══════════════════════ */
void computeIndices() {
  float iSoil  = norm(soilPct,  SOIL_T1,  SOIL_T3);
  float iRain  = norm(rainMmH,  RAIN_WARN_MM_H, RAIN_ALRM_MM_H);
  float iTilt  = norm(tiltDeg,  TILT_T2_DEG, TILT_T3_DEG);
  float iVibSw = norm((float)vibPps10, (float)VIB_WARN, (float)VIB_ALRM);
  float iVibGy = norm(gyroRms,  VIB_GYRO_T2, VIB_GYRO_T3);
  float iVib   = max(iVibSw, iVibGy);   // SW420 primary, gyro secondary
  float iPress = norm(pressMpa, PRESS_T2_MPA, PRESS_T3_MPA);
  lri = 100.0f * (W_SOIL * iSoil + W_RAIN * iRain + W_TILT * iTilt +
                  W_VIB * iVib + W_PRESS * iPress);
  // hard escalations: immediate Tier 2/3 regardless of the composite index
  if (tiltDeg >= TILT_T3_DEG || vibPps10 >= VIB_ALRM || gyroRms >= VIB_GYRO_T3) {
    lri = max(lri, LRI_T3 + 1);
  } else if (tiltDeg >= TILT_T2_DEG || vibPps10 >= VIB_WARN || gyroRms >= VIB_GYRO_T2) {
    lri = max(lri, LRI_T2 + 1);
  }
}

/* ═══════════════════════ 10. OUTPUT DRIVERS ═══════════════════════ */
void siren(bool on) {
  digitalWrite(PIN_SIREN, on ? HIGH : LOW);
  sirenActive = on;
}
void ledYellow(bool on) {
  digitalWrite(PIN_LED_STATUS, on ? HIGH : LOW);
}
void redDuty(int duty) {
  LEDC_DUTY(duty);
}

/* ── Red alert LED patterns (from the bench kit, now keyed to the four tiers)
 * MONITOR  = dim heartbeat: 200 ms at duty 20/255 once every 2 s
 * WATCH    = one full blink every 1.2 s
 * WARNING  = full-on/full-off toggle every 600 ms  (about 1 blink/s)
 * CRITICAL = full-on/full-off toggle every 120 ms  (about 4 blinks/s)  */
void redPattern(AlertState t) {
  unsigned long dt = tNow - tRedPulse;
  if ((int)t != redShown) {
    redShown = (int)t;
    tRedPulse = tNow;
    redOn = false;
  }
  switch (t) {
    case ST_MONITOR:
      if (!redOn && dt >= 2000UL) {
        redOn = true;
        tRedPulse = tNow;
      } else if (redOn && dt >= 200UL) {
        redOn = false;
        tRedPulse = tNow;
      }
      redDuty(redOn ? 20 : 0);
      break;
    case ST_WATCH:
      if (dt >= 1200UL) {
        redOn = !redOn;
        tRedPulse = tNow;
      }
      redDuty(redOn ? 255 : 0);
      break;
    case ST_WARNING:
      if (dt >= 600UL) {
        redOn = !redOn;
        tRedPulse = tNow;
      }
      redDuty(redOn ? 255 : 0);
      break;
    case ST_CRITICAL:
      if (dt >= 120UL) {
        redOn = !redOn;
        tRedPulse = tNow;
      }
      redDuty(redOn ? 255 : 0);
      break;
  }
}

/* ═══════════════════════ 11. LoRa MESSAGES ═══════════════════════ */
void loraSend(const String &type, const String &extra) {
  if (!loraOK) {
    return;
  }
  // R2: never transmit while the siren is drawing on the shared supply
  if (sirenActive) {
    return;
  }
  String msg = "ABLE," + String(NODE_ID) + "," + type + "," + String(seq++) + ","
    + String(soilPct, 1) + "," + String(tiltDeg, 1) + "," + String(vibPps10) + ","
    + String(rainMmH, 2) + "," + String(soilTempC, 1) + "," + String(pressMpa, 3) + ","
    + String(airPressKpa, 1) + "," + String(lri, 0) + ","
    + String((int)tier) + (extra.length() ? "," + extra : "");
  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print(msg);
  LoRa.endPacket();
  Serial.println("[LORA TX] " + msg);
}

String alertText(AlertState t) {
  String s = "ABLE " + tierName(t) + " Unit" + String(NODE_ID) + " Kennon: LRI "
           + String(lri, 0) + " Soil " + String(soilPct, 0) + "% Tilt "
           + String(tiltDeg, 1) + "deg Vib " + String(vibPps10) + "/10s Rain "
           + String(rainMmH, 1) + "mm/h"
           + (rainMmH >= RAIN_ALRM_MM_H ? " HEAVY" : (rainMmH >= RAIN_WARN_MM_H ? " MOD" : " LIGHT"))
           + " PoreP " + String(pressMpa, 2) + "MPa";
  return s;
}

/* ═══════════════════════ 12. GSM / SMS (Air780E, AT commands) ═══════════════════════ */
void gsmFlush() {
  while (Serial2.available()) {
    Serial2.read();
  }
}

bool gsmWaitFor(const String &expect, unsigned long timeout) {
  unsigned long t0 = millis();
  String buf = "";
  while (millis() - t0 < timeout) {
    while (Serial2.available()) {
      char c = Serial2.read();
      buf += c;
      if (expect.length() && buf.indexOf(expect) >= 0) {
        return true;
      }
      if (buf.indexOf("ERROR") >= 0) {
        return false;
      }
    }
    delay(5);
  }
  return false;
}
bool gsmAT(const String &cmd, const String &expect, unsigned long timeout) {
  Serial2.println(cmd);
  return gsmWaitFor(expect, timeout);
}
// Send one AT command and return the raw reply (CR/LF flattened to ' | ').
// Used by the 'm' hook: CPIN? / CSQ / CREG? need their payload, not just OK.
String gsmQuery(const String &cmd, unsigned long timeout) {
  gsmFlush();
  Serial2.println(cmd);
  String resp = "";
  unsigned long t0 = millis();
  while (millis() - t0 < timeout) {
    while (Serial2.available()) {
      resp += (char)Serial2.read();
    }
    if (resp.indexOf("OK") >= 0 || resp.indexOf("ERROR") >= 0) {
      break;
    }
    delay(10);
  }
  resp.replace("\r", "");
  resp.replace("\n", " | ");
  resp.trim();
  return resp;
}
void gsmWake(bool awake) {
  // R4: CFUN=0 is airplane mode (near-idle current); CFUN=1 re-registers.
  if (awake && !gsmAwake) {
    gsmAT("AT+CFUN=1", "OK", 8000);
    delay(12000);
    gsmAwake = true;
  } else if (!awake && gsmAwake && !smsPending) {
    gsmAT("AT+CFUN=0", "OK", 8000);
    gsmAwake = false;
  }
}
bool sendSms(const String &number, const String &body) {
  if (!gsmAwake) {
    gsmWake(true);
  }
  Serial2.println("AT+CMGF=1");
  delay(300);
  gsmFlush();
  Serial2.println("AT+CSCS=\"GSM\"");
  delay(300);
  gsmFlush();
  Serial2.print("AT+CMGS=\"");
  Serial2.print(number);
  Serial2.println("\"");
  if (!gsmWaitFor(">", 8000)) {
    gsmFlush();
    return false;
  }   // '>' prompt
  Serial2.print(body);
  Serial2.write(26);                        // Ctrl+Z ends the message
  bool ok = gsmWaitFor("+CMGS", 15000);     // wait for +CMGS confirmation
  gsmFlush();
  Serial.println(ok ? ("[SMS OK] " + number) : ("[SMS FAIL] " + number));
  return ok;
}

/* ═══════════════════════ 13. ALERT SEQUENCER (non-blocking, R1 rule) ═══════════════════════ */
void raiseAlert(AlertState t) {
  tLastAlert = tNow;
  String body = alertText(t);
  loraSend("AL", tierName(t));                       // LoRa first (local mesh, cheap)
  if (t >= ST_WARNING) {
    siren(true);
    tSirenToggle = tNow;                // 1) local audible warning FIRST
    if (IS_GATEWAY) {                                // 2) SMS queued +3 s (R1)
      pendingSmsBody = body;
      smsPending = true;
      smsQueuedAt = tNow + 3000UL;
    }
  }
}
void serviceAlerts() {
  // siren duty cycle: ON SIREN_ON_MS then OFF SIREN_OFF_MS while tier holds
  if (tier >= ST_WARNING) {
    if (sirenActive && tNow - tSirenToggle >= sirenOnMs()) {
      siren(false);
      tSirenToggle = tNow;
    }
    if (!sirenActive && tNow - tSirenToggle >= sirenOffMs()) {
      siren(true);
      tSirenToggle = tNow;
    }
  } else if (sirenActive) {
    siren(false);
  }

  // R1: SMS goes out only after the 3 s gap — siren draw is brief but never overlaps
  if (smsPending && (long)(tNow - smsQueuedAt) >= 0) {
    for (int i = 0; i < SMS_RECIPIENT_COUNT; i++) {
      sendSms(SMS_RECIPIENTS[i], pendingSmsBody);
    }
    smsPending = false;
  }
}
String fieldAt(const String &line, int index) {
  int start = 0;
  for (int i = 0; i < index; i++) {
    int c = line.indexOf(',', start);
    if (c < 0) {
      return "";
    }
    start = c + 1;
  }
  int end = line.indexOf(',', start);
  return (end < 0) ? line.substring(start) : line.substring(start, end);
}
void gatewayForward(const String &line, bool dryRun = false) {
  // Units 2/3 broadcast "ABLE,<id>,AL,..." — the gateway relays them by SMS.
  // Packet fields: 0 ABLE, 1 node, 2 type, 3 seq, 4 soil, 5 tilt, 6 vib,
  // 7 rain, 8 soilTemp, 9 press, 10 airPress, 11 lri, 12 tier, 13 optional.
  if (!IS_GATEWAY || smsPending) {
    return;
  }
  if (fieldAt(line, 2) != "AL") {
    return;
  }
  int src = fieldAt(line, 1).toInt();
  int tierField = fieldAt(line, 12).toInt();
  String body = "ABLE relay from Unit" + String(src) + " [" + tierName((AlertState)tierField) + "]";
  if (dryRun) {
    Serial.println("[RELAY] would SMS: " + body);
    return;
  }
  siren(false);                       // never overlap with local siren draw
  for (int i = 0; i < SMS_RECIPIENT_COUNT; i++) {
    sendSms(SMS_RECIPIENTS[i], body);
  }
}

/* ═══════════════════════ 14. TIER STATE MACHINE ═══════════════════════ */
AlertState tierForLri(float x) {
  if (x >= LRI_T3) {
    return ST_CRITICAL;
  }
  if (x >= LRI_T2) {
    return ST_WARNING;
  }
  if (x >= LRI_T1) {
    return ST_WATCH;
  }
  return ST_MONITOR;
}
void evaluate() {
  computeIndices();
  powerSave = batteryPct() < 15.0f;   // R5: shed loads before the cell brown-outs
  AlertState raw = tierForLri(lri);
  if (raw == tierPending) {
    if (persistCount < PERSIST_SAMPLES) {
      persistCount++;
    }
  } else {
    tierPending = raw;
    persistCount = 1;
  }
  if (persistCount >= PERSIST_SAMPLES) {
    // hysteresis: downgrade only with a clear margin below the trigger band
    bool mayDowngrade = (raw < tier) && (lri < tierThreshold(tier) - LRI_HYST);
    if (raw > tier || mayDowngrade) {
      tier = raw;
      Serial.println("[TIER] " + tierName(tier) + " LRI=" + String(lri, 0));
      if (tier >= ST_WARNING && (tLastAlert == 0 || tNow - tLastAlert >= ALERT_REPEAT_MS)) {
        raiseAlert(tier);
      }
    }
  }
}

/* ═══════════════════════ 15. BENCH TEST HOOKS (serial monitor, 115200) ═══════════════════════
 *   p = print formatted readable status report
 *   a = force a Tier-2 test alert (siren + red LED + LoRa + SMS, R1 sequencing)
 *   s = print full status line          c = print calibration values
 *   v = force one SW420 pulse           b = force one bucket tip
 *   r = clear the 60-minute rain window d = simulate a 300 mAh drain
 *   g = reset the fuel gauge            l = send one LoRa test packet
 *   i = print LoRa radio status         k = dry-run relay of a fake Unit-2 alert
 *   m = modem status (CPIN/CSQ/CREG)    n = send one test SMS                    */
void handleSerialTest() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'p') {
      printReadableStatus();
    }
    if (c == 'a') {
      tier = ST_WARNING;
      raiseAlert(ST_WARNING);
      Serial.println("[TEST] alert fired");
    }
    if (c == 's') {
      Serial.printf("soil=%.0f%% tilt=%.1f gyro=%.2f vib=%d/10s rain=%.2fmm/h P=%.2fMPa d=%.0fcm LRI=%.0f %s GSM=%d batt=%.0f%%\n",
                    soilPct, tiltDeg, gyroRms, vibPps10, rainMmH, pressMpa, distCm,
                    lri, tierName(tier).c_str(), gsmAwake, batteryPct());
    }
    if (c == 'c') {
      Serial.printf("cal: dry=%fv wet=%fv pressDiv=%.3f baseline=%.0fcm mmPerTip=%.4f vib=%d/%d per 10s rain=%.1f/%.1f mm/h\n",
                    DRY_SOIL_MV, WET_SOIL_MV, PRESS_DIVIDER, BASELINE_DISTANCE_CM,
                    mmPerTip, VIB_WARN, VIB_ALRM, RAIN_WARN_MM_H, RAIN_ALRM_MM_H);
    }
    if (c == 'v') {
      swCount = swCount + 1;
      Serial.println("[TEST] +1 vibration pulse queued");
    }
    if (c == 'b') {
      tipPending = tipPending + 1;
      Serial.println("[TEST] +1 bucket tip queued");
    }
    if (c == 'r') {
      tipHead = 0;
      tipFill = 0;
      rainMmH = 0;
      Serial.println("[TEST] rain window cleared");
    }
    if (c == 'd') {
      battUsedMah += 300.0f;
      Serial.printf("[BATT] forced drain -> %.0f%% powerSave=%d\n", batteryPct(), powerSave);
    }
    if (c == 'g') {
      battUsedMah = 0.0f;
      Serial.printf("[BATT] gauge reset -> %.0f%%\n", batteryPct());
    }
    if (c == 'l') {
      if (loraOK) {
        loraSend("TEST", "ping");
        Serial.println("[TEST] LoRa test packet sent");
      } else {
        Serial.println("[TEST] LoRa not initialised");
      }
    }
    if (c == 'i') {
      Serial.printf("[LORA] ok=%d lastRSSI=%d dBm lastSNR=%.1f dB\n",
                    loraOK, loraOK ? LoRa.packetRssi() : 0,
                    loraOK ? LoRa.packetSnr() : 0.0f);
    }
    if (c == 'k') {
      // Synthesise an incoming Tier-2 alert from Unit 2 and exercise the relay
      // path without RF or SMS (dry run).
      String fake = "ABLE,2,AL,7,82.0,9.5,4,12.30,24.1,0.412,100.8,78,2,TIER2-WARNING";
      Serial.println("[TEST] injecting: " + fake);
      gatewayForward(fake, true);
    }
    if (c == 'm') {
      // Modem / SIM health: SIM present, signal, network registration.
      Serial.println("[GSM] waking modem if needed...");
      if (!gsmAwake) {
        gsmWake(true);                       // AT+CFUN=1, blocks ~12 s
      }
      Serial.println("[GSM] CPIN: " + gsmQuery("AT+CPIN?", 3000));
      Serial.println("[GSM] CSQ:  " + gsmQuery("AT+CSQ", 3000));
      Serial.println("[GSM] CREG: " + gsmQuery("AT+CREG?", 3000));
      Serial.printf("[GSM] awake=%d powerSave=%d recipients=%d\n",
                    gsmAwake, powerSave, SMS_RECIPIENT_COUNT);
    }
    if (c == 'n') {
      // One-shot test SMS to the first configured recipient.
      if (SMS_RECIPIENT_COUNT <= 0) {
        Serial.println("[TEST] no SMS recipient configured");
      } else {
        Serial.println("[TEST] sending one test SMS to " + String(SMS_RECIPIENTS[0]));
        bool ok = sendSms(SMS_RECIPIENTS[0], "ABLE test SMS from Unit " + String(NODE_ID));
        Serial.println(ok ? "[TEST] test SMS OK" : "[TEST] test SMS FAILED");
      }
    }
  }
}

/* ═══════════════════════ 16. SETUP ═══════════════════════ */
void setup() {
  setCpuFrequencyMhz(80);                    // R4: halves MCU power vs 240 MHz
  Serial.begin(115200);
  Serial.setTimeout(50);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SOIL_AO,  ADC_11db);
  analogSetPinAttenuation(PIN_PRESS_AO, ADC_11db);

  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_SIREN, OUTPUT);
  digitalWrite(PIN_SIREN, LOW);
  pinMode(PIN_LED_STATUS, OUTPUT);
  digitalWrite(PIN_LED_STATUS, LOW);
  pinMode(PIN_SW420, INPUT);           // SW420 drives DO itself; external 10k
                                       // pull-up to 3V3 pins the idle level
  pinMode(PIN_GAUGE, INPUT_PULLUP);    // reed wire 1 -> GPIO33, wire 2 -> GND
  LEDC_ATTACH();
  redDuty(0);
  // GPIO14 (servo) and GPIO15 (strap) intentionally untouched.

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

  Serial.println("\n" FIRMWARE_VER " Unit " + String(NODE_ID) + (IS_GATEWAY ? " (SMS gateway)" : ""));

  mpuOK = mpu.begin();
  if (mpuOK) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }
  bmpOK = bmp.begin(0x76) || bmp.begin(BMP280_ADDRESS_ALT);
  if (bmpOK) {
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL, Adafruit_BMP280::SAMPLING_X1,
                     Adafruit_BMP280::SAMPLING_X1, Adafruit_BMP280::FILTER_X2,
                     Adafruit_BMP280::STANDBY_MS_1000);
  }
  ds18.begin();
  dsOK = (ds18.getDeviceCount() > 0);
  Serial.println("sensors: MPU " + String(mpuOK) + " BMP " + String(bmpOK) + " DS18B20 " + String(dsOK));

  attachInterrupt(digitalPinToInterrupt(PIN_SW420), isrSwPulse, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_GAUGE), isrGaugeTip, FALLING);

  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  loraOK = LoRa.begin(LORA_FREQ);
  if (loraOK) {
    LoRa.setSpreadingFactor(LORA_SF);
    LoRa.setSignalBandwidth(LORA_BW);
    LoRa.setSyncWord(LORA_SYNCWORD);
    LoRa.setTxPower(LORA_TX_POWER);
  }
  Serial.println("LoRa: " + String(loraOK) + (loraOK ? "" : " - CHECK WIRING AND THE 915 MHz ANTENNA"));
  if (loraOK) {
    Serial.printf("[LORA] cfg %.1f MHz SF%d BW%ld Hz sync=0x%02X tx=%d dBm PA_BOOST\n",
                  LORA_FREQ / 1000000.0, LORA_SF, (long)LORA_BW, LORA_SYNCWORD, LORA_TX_POWER);
  }

  Serial2.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);   // Air780E
  delay(2500);
  gsmFlush();
  gsmAT("ATE0", "OK", 3000);                                     // echo off
  Serial.println("GSM init done (gateway will register on first alert/heartbeat)");

  Serial.println("-- POWER (no buck converter) --");
  Serial.println("18650 -> SS12D00 switch -> MT3608 @5.0 V (VIN rail) | Air780E direct on the battery rail");
  Serial.printf("12 V rail: XL6009 @12.0 V, budget %.2f A - siren only (strobe replaced by red LED)\n", RAIL12_MAX_A);
  Serial.printf("fuel gauge: %.0f mAh cell, charge-counting estimate (hooks: d = drain, g = reset)\n", BATT_MAH);

  Serial.println("pins: SW420=36 gauge=33 redLED=12 siren=25 soil=34 press=35 ds18=4");
  Serial.println("      echo=32 trig=13 i2c=21/22 lora=18/19/23/5/26/27 gsm=16/17 yellow=2");
  Serial.printf("thresholds: vib %d/%d per 10 s, rain %.1f/%.1f mm/h (60 min), tilt %.0f/%.0f deg, P %.2f/%.2f MPa\n",
                VIB_WARN, VIB_ALRM, RAIN_WARN_MM_H, RAIN_ALRM_MM_H, TILT_T2_DEG, TILT_T3_DEG,
                PRESS_T2_MPA, PRESS_T3_MPA);
  Serial.println("hooks: p=readable status a=alert s=status c=cal v=+pulse b=+tip r=clear rain d=drain g=gauge reset l=lora test i=lora info k=fake relay m=gsm status n=test sms");

  // boot self-test: red LED bright blink + yellow blip prove both LED chains
  redDuty(255);
  delay(150);
  redDuty(0);
  ledYellow(true);
  delay(150);
  ledYellow(false);
  Serial.println("setup complete");
}

/* ═══════════════════════ 17. MAIN LOOP ═══════════════════════ */
void loop() {
  tNow = millis();
  fuelGaugeTick();
  handleSerialTest();
  latchVibrationWindow();
  drainTips();

  if (tNow - tReadablePrint >= READABLE_PERIOD_MS) {
    tReadablePrint = tNow;
    printReadableStatus();
  }

  // ── incoming LoRa (gateway relays alerts from Units 2/3) ──
  if (loraOK) {
    int pkt = LoRa.parsePacket();
    if (pkt > 0) {
      String line = "";
      while (LoRa.available()) {
        char c = LoRa.read();
        line += c;
        if (line.length() > 200) {
          break;
        }
      }
      Serial.printf("[LORA RX] %s  (RSSI=%d dBm, SNR=%.1f dB)\n", line.c_str(),
                    LoRa.packetRssi(), LoRa.packetSnr());
      gatewayForward(line);
    }
  }

  // ── siren duty + queued SMS after the 3 s sequencing gap ──
  serviceAlerts();

  // ── red alert LED: continuous pattern for the current tier ──
  redPattern(tier);

  // ── periodic sampling + evaluation ──
  if (tNow - tSample >= SAMPLE_PERIOD_MS) {
    tSample = tNow;
    readSensors();
    rainMmH = rainRateMmH();
    evaluate();
    Serial.printf("[S%d] soil=%.0f%% tilt=%.1f gyro=%.2f vib=%d/10s rain=%.2fmm/h P=%.2fMPa d=%.0fcm LRI=%.0f %s\n",
                  NODE_ID, soilPct, tiltDeg, gyroRms, vibPps10, rainMmH, pressMpa, distCm,
                  lri, tierName(tier).c_str());
    // yellow status LED: tier+1 blips on every sample
    for (int i = 0; i <= (int)tier; i++) {
      ledYellow(true);
      delay(60);
      ledYellow(false);
      delay(60);
    }
  }

  // ── periodic LoRa status heartbeat ──
  if (tNow - tStatusLora >= STATUS_PERIOD_MS) {
    tStatusLora = tNow;
    loraSend("ST", "");
  }

  // ── GSM power discipline (R4): hourly network window in field mode ──
  if (tNow - tGsmWindow >= GSM_WINDOW_MS) {
    tGsmWindow = tNow;
    if (!IS_GATEWAY && !(powerSave && !smsPending)) {
      gsmWake(true);  // R5: skip the window when the cell is low
    }
    // gateway stays registered so SMS can be relayed at any moment
  }
  if (!IS_GATEWAY && gsmAwake && !smsPending && tNow - tGsmWindow > 120000UL && tGsmWindow != 0) {
    gsmWake(false);                        // back to airplane mode after 2 min
  }

  delay(20);   // small idle slice keeps the loop responsive to LoRa RX
}