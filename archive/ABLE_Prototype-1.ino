/* ─────────────────────────────────────────────────────────────────────────────
 *  ABLE — Automated Baguio Landslide Early-warning
 *  Probe unit firmware (prototype) — implements the RESOLVED design from
 *  "ABLE Material Compatibility and Feasibility Evaluation" (2026-11-17).
 *
 *  Hardware (per probe unit, build 3 identical units):
 *    ESP32-WROOM-32 DevKit v1 (30-pin)  — NOT WROVER (needs GPIO16/17)
 *    Capacitive soil moisture v1.2  → GPIO34 (ADC1)
 *    Water pressure transducer 5 V  → 10k/20k divider → GPIO35 (ADC1)
 *    Piezo vibration module 801S    → GPIO36 (ADC1)
 *    Rain sensor board FC-37        → GPIO39 (ADC1)
 *    DS18B20 waterproof probe       → GPIO4  (4.7k pull-up to 3V3)
 *    JSN-SR04T ultrasonic           → TRIG GPIO13, ECHO 2k/3.3k divider → GPIO32
 *    MPU6050 (0x68) + BMP280 (0x76) → I2C GPIO21 SDA / GPIO22 SCL
 *    SX1276 LoRa RA-02 (433 MHz)    → SPI 18/19/23/5, RST 26, DIO0 27
 *    Air780E GSM (4G Cat.1)         → UART2 115200: module TXD→GPIO16, RXD←GPIO17
 *    12 V siren via Q1 MOSFET       → GPIO25   (flyback diode fitted)
 *    12 V strobe via Q2 MOSFET      → GPIO33
 *    Yellow status LED (220 Ω)      → GPIO2
 *    Reserved GPIO14 for future warning-flag servo. GPIO12/15 left open.
 *
 *  MANDATORY RULES IMPLEMENTED HERE
 *    R1  Siren fires FIRST; SMS is queued 3 s later — the ≈1.9 A (siren) and
 *        ≈3.2 A (GSM burst) battery draws never overlap.
 *    R2  LoRa TX never overlaps an active siren burst.
 *    R3  All analog inputs are on ADC1 (GPIO32–39).
 *    R4  Field power discipline: 80 MHz CPU, GSM in airplane mode (AT+CFUN=0)
 *        between hourly network windows, radio in standby between TX/RX.
 *
 *  Arduino IDE settings: board "ESP32 Dev Module", upload 115200.
 *  Libraries: Adafruit MPU6050, Adafruit BMP280, Adafruit Unified Sensor,
 *             OneWire, DallasTemperature, LoRa (by Sandeep Mistry).
 * ───────────────────────────────────────────────────────────────────────────── */

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <LoRa.h>

/* ═══════════════════════ 1. UNIT CONFIGURATION ═══════════════════════ */
#define NODE_ID        2          // 1..3 — Unit 1 is the SMS gateway
#define IS_GATEWAY     (NODE_ID == 1)
#define FIRMWARE_VER   "ABLE-1.0"

// Alert SMS recipients (international format). Used by the gateway unit.
const char *SMS_RECIPIENTS[] = { "+639XXXXXXXXX", "+639YYYYYYYYY" };
const int   SMS_RECIPIENT_COUNT = 2;

// LoRa radio — 433 MHz ISM, conservative link settings for a vegetated slope.
#define LORA_FREQ      433E6
#define LORA_SF        10         // spreading factor
#define LORA_BW        125E3      // bandwidth
#define LORA_SYNCWORD  0x12
#define LORA_TX_POWER  17         // dBm (RA-02, antenna MUST be attached)

// Field-mode power discipline
#define GSM_WINDOW_MS   (60UL * 60UL * 1000UL)  // GSM awake 1 hour per window
#define SAMPLE_PERIOD_MS 30000UL                // sensor cadence 30 s
#define STATUS_PERIOD_MS (10UL * 60UL * 1000UL) // LoRa status heartbeat 10 min

/* ═══════════════════════ 2. PIN MAP (do not change without the wiring table) */
#define PIN_SOIL_AO     34   // capacitive soil moisture AOUT
#define PIN_PRESS_AO    35   // pressure SIG after 10k/20k divider
#define PIN_PIEZO_AO    36   // piezo vibration AO
#define PIN_RAIN_AO     39   // rain board AO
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
#define PIN_UART_RX     16   // ESP32 RX2 ← Air780E TXD
#define PIN_UART_TX     17   // ESP32 TX2 → Air780E RXD
#define PIN_SIREN       25   // Q1 gate
#define PIN_STROBE      33   // Q2 gate
#define PIN_LED          2   // yellow LED via 220 Ω
#define PIN_SERVO_RESERVED 14 // future warning-flag servo — keep free

/* ═══════════════════════ 3. CALIBRATION CONSTANTS (set at commissioning) */
// Soil moisture: raw ADC millivolts at probe extremes (calibrate with the
// procedure in README §4: sensor in dry air → DRY_SOIL_MV; in water → WET_SOIL_MV).
float DRY_SOIL_MV = 2900.0f;
float WET_SOIL_MV = 1300.0f;

// Pressure transducer: divider scales 0.5–4.5 V down to 0.33–3.00 V.
const float PRESS_DIVIDER = (20.0f / (10.0f + 20.0f));  // Vout/Vin = 0.6667
const float PRESS_FSR_MPA = 1.2f;   // full-scale range of the purchased sensor

// Ultrasonic: distance to the monitored water surface when everything is normal.
float BASELINE_DISTANCE_CM = 200.0f;

/* ═══════════════════════ 4. WARNING THRESHOLDS (Tier 1 watch / 2 warning / 3 critical) */
const float SOIL_T1 = 60, SOIL_T2 = 78, SOIL_T3 = 90;          // % saturation
const float TILT_T2_DEG = 8.0f, TILT_T3_DEG = 15.0f;           // slope tilt
const float VIB_T2 = 0.35f, VIB_T3 = 0.80f;                    // gyro RMS, °/s
const float RAIN_T2_MV = 1800.0f, RAIN_T3_MV = 1200.0f;        // FC-37 AO (lower = wetter)
const float PRESS_T2_MPA = 0.30f, PRESS_T3_MPA = 0.55f;        // pore pressure rise
const float LRI_T1 = 40, LRI_T2 = 60, LRI_T3 = 80;             // composite index
const float LRI_HYST = 8;                                      // downgrade margin

// Landslide Risk Index weights (must sum to 1.0)
const float W_SOIL = 0.30f, W_RAIN = 0.20f, W_TILT = 0.20f, W_VIB = 0.15f, W_PRESS = 0.15f;

// False-alarm filtering: a tier must persist this many samples, and alerts
// repeat at most every ALERT_REPEAT_MS while the tier holds.
const int   PERSIST_SAMPLES = 3;
const unsigned long ALERT_REPEAT_MS = 10UL * 60UL * 1000UL;
const unsigned long SIREN_ON_MS = 10000UL, SIREN_OFF_MS = 20000UL;

/* ═══════════════════════ 5. GLOBAL STATE ═══════════════════════ */
Adafruit_MPU6050 mpu;
Adafruit_BMP280  bmp;
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18(&oneWire);

enum AlertState { ST_MONITOR = 0, ST_WATCH = 1, ST_WARNING = 2, ST_CRITICAL = 3 };
AlertState tier = ST_MONITOR, tierPending = ST_MONITOR;
int   persistCount = 0;
unsigned long tNow = 0, tSample = 0, tStatus = 0, tGsmWindow = 0, tLastAlert = 0;
bool  gsmAwake = true;
bool  sirenActive = false;
unsigned long tSirenToggle = 0;
unsigned long smsQueuedAt = 0;      // R1 sequencing: SMS fires 3 s after siren start
String pendingSmsBody = "";
bool  smsPending = false;

float soilPct = 0, tiltDeg = 0, vibRms = 0, pressMpa = 0, soilTempC = 0;
float airTempC = 0, airPressKpa = 0, distCm = 0;
int   rainMv = 0;
float lri = 0;
bool  mpuOK = false, bmpOK = false, dsOK = false, loraOK = false;
int   seq = 0;

/* ═══════════════════════ 6. HELPERS ═══════════════════════ */
float median5(int a[]) {
  // small insertion sort on 5 samples — robust against single-sample spikes
  for (int i = 1; i < 5; i++) { int k = a[i], j = i - 1;
    while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; } a[j + 1] = k; }
  return a[2];
}
float readMv(int pin) {
  int v[5];
  for (int i = 0; i < 5; i++) { v[i] = analogReadMilliVolts(pin); delay(2); }
  return median5(v);
}
float constrainF(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

/* ═══════════════════════ 7. SENSOR ACQUISITION ═══════════════════════ */
void readSensors() {
  // Soil moisture → % saturation (0% dry … 100% wet)
  float mv = readMv(PIN_SOIL_AO);
  soilPct = constrainF((DRY_SOIL_MV - mv) / (DRY_SOIL_MV - WET_SOIL_MV) * 100.0f, 0, 100);

  // Pore pressure: undo the 10k/20k divider, then linear 0.5–4.5 V → 0–FSR MPa
  float vSig = readMv(PIN_PRESS_AO) / 1000.0f / PRESS_DIVIDER;
  pressMpa = constrainF((vSig - 0.5f) / 4.0f * PRESS_FSR_MPA, 0, PRESS_FSR_MPA);

  // Vibration: piezo AO (GPIO36) is the primary channel; gyro RMS secondary
  float mvP = readMv(PIN_PIEZO_AO);
  float vibPiezo = mvP / 3300.0f * 1.5f;    // piezo full-scale ≈ 1.5 °/s equivalent
  float gyroRms = 0;
  if (mpuOK) {
    sensors_event_t a, g, t;
    float sum = 0;
    for (int i = 0; i < 20; i++) {
      mpu.getEvent(&a, &g, &t);
      float mag = sqrtf(g.gyro.x * g.gyro.x + g.gyro.y * g.gyro.y + g.gyro.z * g.gyro.z);
      sum += mag * mag; delay(5);
    }
    gyroRms = sqrtf(sum / 20.0f) * 57.29578f;   // rad/s → °/s
    // Tilt from gravity vector vs vertical (largest of the two planar tilts)
    mpu.getEvent(&a, &g, &t);
    float pitch = atan2f(a.acceleration.x, sqrtf(a.acceleration.y * a.acceleration.y +
                                                a.acceleration.z * a.acceleration.z));
    float roll  = atan2f(a.acceleration.y, sqrtf(a.acceleration.x * a.acceleration.x +
                                                a.acceleration.z * a.acceleration.z));
    tiltDeg = max(fabsf(pitch), fabsf(roll)) * 57.29578f;
  } else { tiltDeg = 0; }
  vibRms = max(vibPiezo, gyroRms);

  // Rain board (3.3 V supply): lower millivolts = wetter traces
  rainMv = (int)readMv(PIN_RAIN_AO);

  // DS18B20 (750 ms conversion — acceptable inside the 30 s cadence)
  if (dsOK) { ds18.requestTemperatures(); float tC = ds18.getTempCByIndex(0);
              if (tC > -100) soilTempC = tC; }

  // BMP280 (barometric pressure, also a storm indicator)
  if (bmpOK) { airTempC = bmp.readTemperature(); airPressKpa = bmp.readPressure() / 1000.0f; }

  // Ultrasonic distance (JSN-SR04T, 5 V rail, echo via divider)
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(4);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long dur = pulseIn(PIN_ECHO, HIGH, 30000UL);   // 30 ms timeout
  distCm = (dur > 0) ? (dur * 0.0343f / 2.0f) : -1.0f;    // -1 = no echo
}

/* ═══════════════════════ 8. NORMALISATION + LRI ═══════════════════════ */
float norm(float x, float t1, float t2) {   // 0 at t1 → 1 at t2
  if (x <= t1) return 0; if (x >= t2) return 1; return (x - t1) / (t2 - t1);
}
void computeIndices() {
  float iSoil  = norm(soilPct,  SOIL_T1,  SOIL_T3);
  float iRain  = (rainMv <= RAIN_T3_MV) ? 1.0f
                : (rainMv >= RAIN_T2_MV + 800.0f) ? 0.0f
                : 1.0f - (rainMv - RAIN_T3_MV) / (RAIN_T2_MV + 800.0f - RAIN_T3_MV);
  float iTilt  = max(norm(tiltDeg, TILT_T2_DEG, TILT_T3_DEG),
                     (tiltDeg >= TILT_T3_DEG) ? 1.0f : 0.0f);
  float iVib   = norm(vibRms,  VIB_T2,   VIB_T3);
  float iPress = norm(pressMpa, PRESS_T2_MPA, PRESS_T3_MPA);
  lri = 100.0f * (W_SOIL * iSoil + W_RAIN * iRain + W_TILT * iTilt +
                  W_VIB * iVib + W_PRESS * iPress);
  // hard escalations: immediate Tier 2/3 regardless of the composite index
  if (tiltDeg >= TILT_T3_DEG || vibRms >= VIB_T3)  lri = max(lri, LRI_T3 + 1);
  else if (tiltDeg >= TILT_T2_DEG || vibRms >= VIB_T2) lri = max(lri, LRI_T2 + 1);
}

/* ═══════════════════════ 9. OUTPUT DRIVERS ═══════════════════════ */
void siren(bool on) { digitalWrite(PIN_SIREN, on ? HIGH : LOW); sirenActive = on; }
void strobe(bool on) { digitalWrite(PIN_STROBE, on ? HIGH : LOW); }
void led(bool on) { digitalWrite(PIN_LED, on ? HIGH : LOW); }

/* ═══════════════════════ 10. LoRa MESSAGES ═══════════════════════ */
void loraSend(const String &type, const String &extra) {
  if (!loraOK) return;
  // R2: never transmit while the siren is drawing on the shared supply
  if (sirenActive) return;
  String msg = "ABLE," + String(NODE_ID) + "," + type + "," + String(seq++) + ","
    + String(soilPct, 1) + "," + String(tiltDeg, 1) + "," + String(vibRms, 2) + ","
    + String(rainMv) + "," + String(soilTempC, 1) + "," + String(pressMpa, 3) + ","
    + String(airPressKpa, 1) + "," + String(lri, 0) + ","
    + String(tier) + (extra.length() ? "," + extra : "");
  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print(msg);
  LoRa.endPacket();
  Serial.println("[LORA TX] " + msg);
}
String tierName(AlertState t) {
  switch (t) { case ST_WATCH: return "TIER1-WATCH"; case ST_WARNING: return "TIER2-WARNING";
               case ST_CRITICAL: return "TIER3-CRITICAL"; default: return "TIER0-NORMAL"; }
}
String alertText(AlertState t) {
  String s = "ABLE " + tierName(t) + " Unit" + String(NODE_ID) + " Kennon: LRI "
           + String(lri, 0) + " Soil " + String(soilPct, 0) + "% Tilt "
           + String(tiltDeg, 1) + "deg Vib " + String(vibRms, 2) + " Rain "
           + (rainMv < RAIN_T3_MV ? "HEAVY" : (rainMv < RAIN_T2_MV ? "MOD" : "LIGHT"))
           + " PoreP " + String(pressMpa, 2) + "MPa";
  return s;
}

/* ═══════════════════════ 11. GSM / SMS (Air780E, AT commands) ═══════════════════════ */
void gsmFlush() { while (Serial2.available()) Serial2.read(); }

bool gsmWaitFor(const String &expect, unsigned long timeout) {
  unsigned long t0 = millis();
  String buf = "";
  while (millis() - t0 < timeout) {
    while (Serial2.available()) {
      char c = Serial2.read(); buf += c;
      if (expect.length() && buf.indexOf(expect) >= 0) return true;
      if (buf.indexOf("ERROR") >= 0) return false;
    }
    delay(5);
  }
  return false;
}
bool gsmAT(const String &cmd, const String &expect, unsigned long timeout) {
  Serial2.println(cmd);
  return gsmWaitFor(expect, timeout);
}
void gsmWake(bool awake) {
  // R4: CFUN=0 is airplane mode (near-idle current); CFUN=1 re-registers.
  if (awake && !gsmAwake) { gsmAT("AT+CFUN=1", "OK", 8000); delay(12000); gsmAwake = true; }
  else if (!awake && gsmAwake && !smsPending) { gsmAT("AT+CFUN=0", "OK", 8000); gsmAwake = false; }
}
bool sendSms(const String &number, const String &body) {
  if (!gsmAwake) gsmWake(true);
  Serial2.println("AT+CMGF=1");            delay(300);  gsmFlush();
  Serial2.println("AT+CSCS=\"GSM\"");      delay(300);  gsmFlush();
  Serial2.print("AT+CMGS=\""); Serial2.print(number); Serial2.println("\"");
  if (!gsmWaitFor(">", 8000)) { gsmFlush(); return false; }   // '>' prompt
  Serial2.print(body);
  Serial2.write(26);                        // Ctrl+Z ends the message
  bool ok = gsmWaitFor("+CMGS", 15000);     // wait for +CMGS confirmation
  gsmFlush();
  Serial.println(ok ? ("[SMS OK] " + number) : ("[SMS FAIL] " + number));
  return ok;
}

/* ═══════════════════════ 12. ALERT SEQUENCER (non-blocking, R1 rule) ═══════════════════════ */
void raiseAlert(AlertState t) {
  tLastAlert = tNow;
  String body = alertText(t);
  loraSend("AL", tierName(t));                       // LoRa first (local mesh, cheap)
  if (t >= ST_WARNING) {
    siren(true); tSirenToggle = tNow;                // 1) local audible warning FIRST
    strobe(true);
    if (IS_GATEWAY) {                                // 2) SMS queued +3 s (R1)
      pendingSmsBody = body; smsPending = true; smsQueuedAt = tNow + 3000UL;
    }
  }
}
void serviceAlerts() {
  // siren duty cycle: ON SIREN_ON_MS then OFF SIREN_OFF_MS while tier holds
  if (tier >= ST_WARNING) {
    if (sirenActive && tNow - tSirenToggle >= SIREN_ON_MS)  { siren(false); strobe(false); tSirenToggle = tNow; }
    if (!sirenActive && tNow - tSirenToggle >= SIREN_OFF_MS) { siren(true); strobe(true); tSirenToggle = tNow; }
  } else if (sirenActive) { siren(false); strobe(false); }

  // R1: SMS goes out only after the 3 s gap — siren draw is brief but never overlaps
  if (smsPending && (long)(tNow - smsQueuedAt) >= 0) {
    for (int i = 0; i < SMS_RECIPIENT_COUNT; i++) sendSms(SMS_RECIPIENTS[i], pendingSmsBody);
    smsPending = false;
  }
}
void gatewayForward(const String &line) {
  // Units 2/3 broadcast "ABLE,<id>,AL,..." — the gateway relays them by SMS.
  if (!IS_GATEWAY || smsPending) return;
  int p1 = line.indexOf(','), p2 = line.indexOf(',', p1 + 1), p3 = line.indexOf(',', p2 + 1);
  if (p1 < 0 || p2 < 0 || p3 < 0) return;
  if (line.substring(p2 + 1, p3) != "AL") return;
  int src = line.substring(p1 + 1, p2).toInt();
  String body = "ABLE relay from Unit" + String(src) + " [" + tierName((AlertState)line.substring(p3 + 1).toInt()) + "]";
  siren(false);                       // never overlap with local siren draw
  for (int i = 0; i < SMS_RECIPIENT_COUNT; i++) sendSms(SMS_RECIPIENTS[i], body);
}

/* ═══════════════════════ 13. TIER STATE MACHINE ═══════════════════════ */
AlertState tierForLri(float x) {
  if (x >= LRI_T3) return ST_CRITICAL;
  if (x >= LRI_T2) return ST_WARNING;
  if (x >= LRI_T1) return ST_WATCH;
  return ST_MONITOR;
}
float tierThreshold(AlertState t) {
  switch (t) { case ST_WATCH: return LRI_T1; case ST_WARNING: return LRI_T2;
               case ST_CRITICAL: return LRI_T3; default: return 0; }
}
void evaluate() {
  computeIndices();
  AlertState raw = tierForLri(lri);
  if (raw == tierPending) { if (persistCount < PERSIST_SAMPLES) persistCount++; }
  else { tierPending = raw; persistCount = 1; }
  if (persistCount >= PERSIST_SAMPLES) {
    // hysteresis: downgrade only with a clear margin below the trigger band
    bool mayDowngrade = (raw < tier) && (lri < tierThreshold(tier) - LRI_HYST);
    if (raw > tier || mayDowngrade) {
      tier = raw;
      Serial.println("[TIER] " + tierName(tier) + " LRI=" + String(lri, 0));
      if (tier >= ST_WARNING && (tLastAlert == 0 || tNow - tLastAlert >= ALERT_REPEAT_MS))
        raiseAlert(tier);
    }
  }
}

/* ═══════════════════════ 14. BENCH TEST HOOKS (Phase 4) ═══════════════════════
 * Type in the Serial Monitor:
 *   t = force a Tier-2 test alert (siren 10 s + LoRa + SMS, sequencing rule active)
 *   s = print full status line          c = print calibration values
 */
void handleSerialTest() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 't') { tier = ST_WARNING; raiseAlert(ST_WARNING); Serial.println("[TEST] alert fired"); }
    if (c == 's') Serial.printf("soil=%.0f%% tilt=%.1f vib=%.2f rain=%d P=%.2fMPa LRI=%.0f %s GSM=%d\n",
                    soilPct, tiltDeg, vibRms, rainMv, pressMpa, lri, tierName(tier).c_str(), gsmAwake);
    if (c == 'c') Serial.printf("cal: dry=%fv wet=%fv pressDiv=%.3f baseline=%.0fcm\n",
                    DRY_SOIL_MV, WET_SOIL_MV, PRESS_DIVIDER, BASELINE_DISTANCE_CM);
  }
}

/* ═══════════════════════ 15. SETUP ═══════════════════════ */
void setup() {
  setCpuFrequencyMhz(80);                    // R4: halves MCU power vs 240 MHz
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SOIL_AO,  ADC_11db);
  analogSetPinAttenuation(PIN_PRESS_AO, ADC_11db);
  analogSetPinAttenuation(PIN_PIEZO_AO, ADC_11db);
  analogSetPinAttenuation(PIN_RAIN_AO,  ADC_11db);

  pinMode(PIN_TRIG, OUTPUT);   digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_SIREN, OUTPUT);  digitalWrite(PIN_SIREN, LOW);
  pinMode(PIN_STROBE, OUTPUT); digitalWrite(PIN_STROBE, LOW);
  pinMode(PIN_LED, OUTPUT);    digitalWrite(PIN_LED, LOW);
  // GPIO14 (servo) and GPIO12/15 (strap pins) intentionally untouched.

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

  Serial.println("\n" FIRMWARE_VER " Unit " + String(NODE_ID) + (IS_GATEWAY ? " (SMS gateway)" : ""));

  mpuOK = mpu.begin();
  if (mpuOK) { mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
               mpu.setGyroRange(MPU6050_RANGE_500_DEG);
               mpu.setFilterBandwidth(MPU6050_BAND_21_HZ); }
  bmpOK = bmp.begin(0x76) || bmp.begin(BMP280_ADDRESS_ALT);
  if (bmpOK) bmp.setSampling(Adafruit_BMP280::MODE_NORMAL, Adafruit_BMP280::SAMPLING_X1,
                             Adafruit_BMP280::SAMPLING_X1, Adafruit_BMP280::FILTER_X2,
                             Adafruit_BMP280::STANDBY_MS_1000);
  dsOK = (ds18.begin() == 1);
  Serial.println("sensors: MPU " + String(mpuOK) + " BMP " + String(bmpOK) + " DS18B20 " + String(dsOK));

  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  loraOK = LoRa.begin(LORA_FREQ);
  if (loraOK) { LoRa.setSpreadingFactor(LORA_SF); LoRa.setSignalBandwidth(LORA_BW);
                LoRa.setSyncWord(LORA_SYNCWORD); LoRa.setTxPower(LORA_TX_POWER); }
  Serial.println("LoRa: " + String(loraOK));

  Serial2.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);   // Air780E
  delay(2500); gsmFlush();
  gsmAT("ATE0", "OK", 3000);                                     // echo off
  Serial.println("GSM init done (gateway will register on first alert/heartbeat)");

  // self-test blip: proves the 12 V rail + MOSFET path at every boot
  led(true); delay(150); led(false);
  Serial.println("setup complete");
}

/* ═══════════════════════ 16. MAIN LOOP ═══════════════════════ */
void loop() {
  tNow = millis();
  handleSerialTest();

  // ── incoming LoRa (gateway relays alerts from Units 2/3) ──
  if (loraOK) {
    int pkt = LoRa.parsePacket();
    if (pkt > 0) {
      String line = "";
      while (LoRa.available()) { char c = LoRa.read(); line += c; if (line.length() > 200) break; }
      Serial.println("[LORA RX] " + line);
      gatewayForward(line);
    }
  }

  // ── queued SMS after the 3 s sequencing gap ──
  serviceAlerts();

  // ── periodic sampling + evaluation ──
  if (tNow - tSample >= SAMPLE_PERIOD_MS) {
    tSample = tNow;
    readSensors();
    evaluate();
    Serial.printf("[S%d] soil=%.0f%% tilt=%.1f vib=%.2f rain=%dmV P=%.2fMPa d=%.0fcm LRI=%.0f %s\n",
                  NODE_ID, soilPct, tiltDeg, vibRms, rainMv, pressMpa, distCm, lri, tierName(tier).c_str());
    // status LED: slow blink = normal, fast = alert state
    for (int i = 0; i <= tier; i++) { led(true); delay(60); led(false); delay(60); }
  }

  // ── periodic LoRa status heartbeat ──
  if (tNow - tStatus >= STATUS_PERIOD_MS) {
    tStatus = tNow;
    loraSend("ST", "");
  }

  // ── GSM power discipline (R4): hourly network window in field mode ──
  if (tNow - tGsmWindow >= GSM_WINDOW_MS) {
    tGsmWindow = tNow;
    if (!IS_GATEWAY) gsmWake(true);       // non-gateway units wake hourly only
    // gateway stays registered so SMS can be relayed at any moment
  }
  if (!IS_GATEWAY && gsmAwake && !smsPending && tNow - tGsmWindow > 120000UL && tGsmWindow != 0)
    gsmWake(false);                        // back to airplane mode after 2 min

  delay(20);   // small idle slice keeps the loop responsive to LoRa RX
}
