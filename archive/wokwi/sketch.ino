/* ─────────────────────────────────────────────────────────────────────────────
 *  ABLE — Automated Baguio Landslide Early-warning
 *  WOKWI SIMULATION sketch (loads on wokwi.com together with diagram.json).
 *
 *  This is the same firmware as ABLE_Prototype.ino, adapted for the Wokwi
 *  simulator.  WOKWI_SIM=1 switches the stand-in read paths in; set it to 0
 *  and the code paths match the real hardware build exactly.
 *
 *  STAND-IN MAP (what you see on screen ↔ real ABLE component)
 *   potSoil   (knob)   → capacitive soil moisture v1.2   → GPIO34 (ADC1)
 *   potPress  (slider) → 5 V pressure transducer         → GPIO35 via 10k/20k*
 *   potVib    (knob)   → piezo vibration module 801S     → GPIO36 = VP (ADC1)
 *   potRain   (knob)   → rain board FC-37                → GPIO39 = VN (ADC1)
 *   hc1       (slider) → JSN-SR04T (HC-SR04 part)        → TRIG D13, ECHO D32*
 *   mpu1               → MPU6050 (real part, 0x68)       → I2C D21/D22
 *   ds1       (slider) → DS18B20 (real part)             → D4 + 4.7k pull-up
 *   buzzer1            → 12 V siren (MOSFET stage implied) → D25
 *   ledStrobe          → 12 V strobe (MOSFET stage implied) → D33
 *   ledStatus          → yellow status LED (220 Ω)       → D2
 *   servo1             → future warning-flag servo       → D14
 *   la1 (logic analyzer) → Air780E GSM UART (TX2/RX2) + SX1276 LoRa SPI/RST/DIO0
 *                        — these two modules have no Wokwi part; their lines are
 *                        captured live.  Stop the sim → download the VCD.
 *   (* divider resistors are on the real build; Wokwi's analog netlist does not
 *      simulate resistor dividers, so the sim code applies the math instead.)
 *
 *  RULES KEPT FROM THE RESOLVED DESIGN
 *   R1  siren first, SMS queued +3 s — the draws never overlap
 *   R2  LoRa TX never overlaps an active siren burst
 *   R3  all analog inputs on ADC1 (GPIO32–39)
 * ───────────────────────────────────────────────────────────────────────────── */

#define WOKWI_SIM 1        // ← set to 0 to compile for the real ABLE hardware

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <LoRa.h>
#if WOKWI_SIM
  #include <Servo.h>
#endif

/* ═══════════════════════ 1. UNIT CONFIGURATION ═══════════════════════ */
#define NODE_ID        1          // Unit 1 = SMS gateway in the real fleet
#define IS_GATEWAY     (NODE_ID == 1)
#define FIRMWARE_VER   "ABLE-1.0-wokwi"

const char *SMS_RECIPIENTS[] = { "+639171234567", "+639181234567" };
const int   SMS_RECIPIENT_COUNT = 2;

#define LORA_FREQ      433E6
#define LORA_SF        10
#define LORA_BW        125E3
#define LORA_SYNCWORD  0x12
#define LORA_TX_POWER  17

#define GSM_WINDOW_MS     (60UL * 60UL * 1000UL)
#define SAMPLE_PERIOD_MS  5000UL     // 5 s cadence in the sim (30 s on hardware)
#define STATUS_PERIOD_MS  (30UL * 1000UL)

/* ═══════════════════════ 2. PIN MAP (identical to the real build) ═════ */
#define PIN_SOIL_AO     34   // potSoil SIG        (VP-style ADC1, input-only)
#define PIN_PRESS_AO    35   // potPress SIG       (ADC1, input-only)
#define PIN_PIEZO_AO    36   // potVib SIG = VP    (ADC1, input-only)
#define PIN_RAIN_AO     39   // potRain SIG = VN   (ADC1, input-only)
#define PIN_ECHO        32   // hc1 ECHO
#define PIN_TRIG        13   // hc1 TRIG
#define PIN_DS18B20      4   // ds1 DQ (4.7k pull-up to 3V3)
#define PIN_I2C_SDA     21
#define PIN_I2C_SCL     22
#define PIN_LORA_SCK    18
#define PIN_LORA_MISO   19
#define PIN_LORA_MOSI   23
#define PIN_LORA_NSS     5
#define PIN_LORA_RST    26
#define PIN_LORA_DIO0   27
#define PIN_UART_RX     16   // RX2 ← Air780E TXD (captured on la1 CH1)
#define PIN_UART_TX     17   // TX2 → Air780E RXD (captured on la1 CH0)
#define PIN_SIREN       25   // buzzer1 (+)
#define PIN_STROBE      33   // ledStrobe A
#define PIN_LED          2   // ledStatus via 220 Ω
#define PIN_SERVO_FLAG  14   // servo1 PWM (future warning flag)

/* ═══════════════════════ 3. CALIBRATION ═══════════════════════ */
#if WOKWI_SIM
  // Sim: pots output 0–3.3 V directly (no divider network simulated)
  const float PRESS_ZERO_V  = 0.333f;          // post-divider zero-pressure level
  const float PRESS_SPAN_V  = 2.667f;          // 0.333→3.000 V spans 0→FSR
#else
  float DRY_SOIL_MV = 2900.0f;                 // calibrate on real hardware
  float WET_SOIL_MV = 1300.0f;
  const float PRESS_DIVIDER = (20.0f / (10.0f + 20.0f));
  const float PRESS_ZERO_V  = 0.5f;            // 0.5–4.5 V ratiometric output
  const float PRESS_SPAN_V  = 4.0f;
#endif
const float PRESS_FSR_MPA = 1.2f;
const float VIB_FULL_DEG  = 1.5f;              // piezo full-scale ↔ °/s equivalent
float BASELINE_DISTANCE_CM = 200.0f;

/* ═══════════════════════ 4. THRESHOLDS (unchanged from the evaluation) ═══ */
const float SOIL_T1 = 60, SOIL_T2 = 78, SOIL_T3 = 90;
const float TILT_T2_DEG = 8.0f, TILT_T3_DEG = 15.0f;
const float VIB_T2 = 0.35f, VIB_T3 = 0.80f;
const float RAIN_T2_MV = 1800.0f, RAIN_T3_MV = 1200.0f;
const float PRESS_T2_MPA = 0.30f, PRESS_T3_MPA = 0.55f;
const float LRI_T1 = 40, LRI_T2 = 60, LRI_T3 = 80;
const float LRI_HYST = 8;
const float W_SOIL = 0.30f, W_RAIN = 0.20f, W_TILT = 0.20f, W_VIB = 0.15f, W_PRESS = 0.15f;
const int   PERSIST_SAMPLES = 3;
const unsigned long ALERT_REPEAT_MS = 10UL * 60UL * 1000UL;
const unsigned long SIREN_ON_MS = 4000UL, SIREN_OFF_MS = 6000UL;  // shorter for demo

/* GSM AT timeouts — short in sim because there is no module answering */
#if WOKWI_SIM
  unsigned long GSM_PROMPT_MS = 1500UL, GSM_CMGS_MS = 2500UL;
#else
  unsigned long GSM_PROMPT_MS = 8000UL, GSM_CMGS_MS = 15000UL;
#endif

/* ═══════════════════════ 5. GLOBAL STATE ═══════════════════════ */
Adafruit_MPU6050 mpu;
Adafruit_BMP280  bmp;
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18(&oneWire);
#if WOKWI_SIM
  Servo flagServo;
#endif

enum AlertState { ST_MONITOR = 0, ST_WATCH = 1, ST_WARNING = 2, ST_CRITICAL = 3 };
AlertState tier = ST_MONITOR, tierPending = ST_MONITOR;
int   persistCount = 0;
unsigned long tNow = 0, tSample = 0, tStatus = 0, tGsmWindow = 0, tLastAlert = 0;
bool  gsmAwake = true, sirenActive = false;
unsigned long tSirenToggle = 0, smsQueuedAt = 0;
String pendingSmsBody = "";
bool  smsPending = false;

float soilPct = 0, tiltDeg = 0, vibRms = 0, pressMpa = 0, soilTempC = 22;
float airTempC = 24, airPressKpa = 100.2f, distCm = 0;
int   rainMv = 3300;
float lri = 0;
bool  mpuOK = false, bmpOK = false, dsOK = false, loraOK = false;
int   seq = 0;

/* ═══════════════════════ 6. HELPERS ═══════════════════════ */
float median5(int a[]) {
  for (int i = 1; i < 5; i++) { int k = a[i], j = i - 1;
    while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; } a[j + 1] = k; }
  return a[2];
}
float readMv(int pin) {
  int v[5];
  for (int i = 0; i < 5; i++) {
#if WOKWI_SIM
    v[i] = analogRead(pin) * 3300 / 4095;      // Wokwi ADC is basic; convert here
#else
    v[i] = analogReadMilliVolts(pin);
#endif
    delay(2);
  }
  return median5(v);
}
float constrainF(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

/* ═══════════════════════ 7. SENSOR ACQUISITION ═══════════════════════ */
void readSensors() {
  // Soil moisture → % saturation
  float mv = readMv(PIN_SOIL_AO);
#if WOKWI_SIM
  soilPct = constrainF(mv / 3300.0f * 100.0f, 0, 100);        // pot = wetness directly
#else
  soilPct = constrainF((DRY_SOIL_MV - mv) / (DRY_SOIL_MV - WET_SOIL_MV) * 100.0f, 0, 100);
#endif

  // Pore pressure
  float vSig = readMv(PIN_PRESS_AO) / 1000.0f;
#if !WOKWI_SIM
  vSig = vSig / PRESS_DIVIDER;                 // undo the 10k/20k divider
#endif
  pressMpa = constrainF((vSig - PRESS_ZERO_V) / PRESS_SPAN_V * PRESS_FSR_MPA, 0, PRESS_FSR_MPA);

  // Vibration: piezo AO is the primary channel (GPIO36), gyro RMS secondary
  float mvP = readMv(PIN_PIEZO_AO);
  float vibPiezo = mvP / 3300.0f * VIB_FULL_DEG;
  float gyroRms = 0;
  if (mpuOK) {
    sensors_event_t a, g, t;
    float sum = 0;
    for (int i = 0; i < 20; i++) {
      mpu.getEvent(&a, &g, &t);
      float mag = sqrtf(g.gyro.x * g.gyro.x + g.gyro.y * g.gyro.y + g.gyro.z * g.gyro.z);
      sum += mag * mag; delay(5);
    }
    gyroRms = sqrtf(sum / 20.0f) * 57.29578f;
    mpu.getEvent(&a, &g, &t);
    float pitch = atan2f(a.acceleration.x, sqrtf(a.acceleration.y * a.acceleration.y +
                                                a.acceleration.z * a.acceleration.z));
    float roll  = atan2f(a.acceleration.y, sqrtf(a.acceleration.x * a.acceleration.x +
                                                a.acceleration.z * a.acceleration.z));
    tiltDeg = max(fabsf(pitch), fabsf(roll)) * 57.29578f;
  }
  vibRms = max(vibPiezo, gyroRms);

  // Rain board: lower millivolts = wetter traces (pot inverted in sim)
  rainMv = (int)readMv(PIN_RAIN_AO);
#if WOKWI_SIM
  rainMv = 3300 - rainMv;
#endif

  if (dsOK) { ds18.requestTemperatures(); float tC = ds18.getTempCByIndex(0);
              if (tC > -100) soilTempC = tC; }

  if (bmpOK) { airTempC = bmp.readTemperature(); airPressKpa = bmp.readPressure() / 1000.0f; }
#if WOKWI_SIM
  else { airTempC = 24 + 0.5f * sinf(millis() / 60000.0f);          // simulated channel
         airPressKpa = 100.4f + 0.4f * sinf(millis() / 90000.0f); } // (no BMP280 part)
#endif

  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(4);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long dur = pulseIn(PIN_ECHO, HIGH, 30000UL);
  distCm = (dur > 0) ? (dur * 0.0343f / 2.0f) : -1.0f;
}

/* ═══════════════════════ 8. NORMALISATION + LRI ═══════════════════════ */
float norm(float x, float t1, float t2) {
  if (x <= t1) return 0; if (x >= t2) return 1; return (x - t1) / (t2 - t1);
}
void computeIndices() {
  float iSoil  = norm(soilPct,  SOIL_T1,  SOIL_T3);
  float iRain  = (rainMv <= RAIN_T3_MV) ? 1.0f
                : (rainMv >= RAIN_T2_MV + 800.0f) ? 0.0f
                : 1.0f - (rainMv - RAIN_T3_MV) / (RAIN_T2_MV + 800.0f - RAIN_T3_MV);
  float iTilt  = norm(tiltDeg, TILT_T2_DEG, TILT_T3_DEG);
  float iVib   = norm(vibRms,  VIB_T2,   VIB_T3);
  float iPress = norm(pressMpa, PRESS_T2_MPA, PRESS_T3_MPA);
  lri = 100.0f * (W_SOIL * iSoil + W_RAIN * iRain + W_TILT * iTilt +
                  W_VIB * iVib + W_PRESS * iPress);
  if (tiltDeg >= TILT_T3_DEG || vibRms >= VIB_T3)      lri = max(lri, LRI_T3 + 1);
  else if (tiltDeg >= TILT_T2_DEG || vibRms >= VIB_T2) lri = max(lri, LRI_T2 + 1);
}

/* ═══════════════════════ 9. OUTPUT DRIVERS ═══════════════════════ */
void siren(bool on) {
#if WOKWI_SIM
  if (on) tone(PIN_SIREN, 2000); else noTone(PIN_SIREN);   // buzzer stand-in
#else
  digitalWrite(PIN_SIREN, on ? HIGH : LOW);                // Q1 MOSFET gate
#endif
  sirenActive = on;
}
void strobe(bool on) { digitalWrite(PIN_STROBE, on ? HIGH : LOW); }
void led(bool on) { digitalWrite(PIN_LED, on ? HIGH : LOW); }
void updateFlagServo() {
#if WOKWI_SIM
  // GPIO14 warning flag: raised at Tier 2+, lowered when the risk clears
  flagServo.write(tier >= ST_WARNING ? 90 : 0);
#endif
}

/* ═══════════════════════ 10. LoRa MESSAGES ═══════════════════════ */
void loraSend(const String &type, const String &extra) {
  String msg = "ABLE," + String(NODE_ID) + "," + type + "," + String(seq++) + ","
    + String(soilPct, 1) + "," + String(tiltDeg, 1) + "," + String(vibRms, 2) + ","
    + String(rainMv) + "," + String(soilTempC, 1) + "," + String(pressMpa, 3) + ","
    + String(airPressKpa, 1) + "," + String(lri, 0) + ","
    + String(tier) + (extra.length() ? "," + extra : "");
  if (loraOK && !sirenActive) {                            // R2
    LoRa.beginPacket(); LoRa.print(msg); LoRa.endPacket();
    Serial.println("[LORA TX] " + msg);
  } else {
    Serial.println("[LORA TX → SX1276 lines] " + msg +
                   (loraOK ? "" : "  (radio absent in sim; SPI visible on logic analyzer)"));
  }
}
String tierName(AlertState t) {
  switch (t) { case ST_WATCH: return "TIER1-WATCH"; case ST_WARNING: return "TIER2-WARNING";
               case ST_CRITICAL: return "TIER3-CRITICAL"; default: return "TIER0-NORMAL"; }
}
String alertText(AlertState t) {
  return "ABLE " + tierName(t) + " Unit" + String(NODE_ID) + " Kennon: LRI "
       + String(lri, 0) + " Soil " + String(soilPct, 0) + "% Tilt "
       + String(tiltDeg, 1) + "deg Vib " + String(vibRms, 2) + " Rain "
       + (rainMv < RAIN_T3_MV ? "HEAVY" : (rainMv < RAIN_T2_MV ? "MOD" : "LIGHT"))
       + " PoreP " + String(pressMpa, 2) + "MPa";
}

/* ═══════════════════════ 11. GSM / SMS (AT over UART2 → la1 CH0/CH1) ═══ */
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
  if (awake && !gsmAwake) { gsmAT("AT+CFUN=1", "OK", GSM_PROMPT_MS); gsmAwake = true; }
  else if (!awake && gsmAwake && !smsPending) { gsmAT("AT+CFUN=0", "OK", GSM_PROMPT_MS); gsmAwake = false; }
}
bool sendSms(const String &number, const String &body) {
  Serial2.println("AT+CMGF=1");       delay(300); gsmFlush();
  Serial2.println("AT+CSCS=\"GSM\""); delay(300); gsmFlush();
  Serial2.print("AT+CMGS=\""); Serial2.print(number); Serial2.println("\"");
  if (!gsmWaitFor(">", GSM_PROMPT_MS)) {
    gsmFlush();
#if WOKWI_SIM
    Serial.println("[SMS] " + number + " — no Air780E in Wokwi; AT bytes captured on logic analyzer CH0");
#endif
    return false;
  }
  Serial2.print(body);
  Serial2.write(26);
  bool ok = gsmWaitFor("+CMGS", GSM_CMGS_MS);
  gsmFlush();
  Serial.println(ok ? ("[SMS OK] " + number) : ("[SMS FAIL] " + number));
  return ok;
}

/* ═══════════════════════ 12. ALERT SEQUENCER (R1) ═══════════════════════ */
void raiseAlert(AlertState t) {
  tLastAlert = tNow;
  String body = alertText(t);
  loraSend("AL", tierName(t));                       // 1) LoRa broadcast
  if (t >= ST_WARNING) {
    siren(true); tSirenToggle = tNow;                // 2) siren FIRST
    strobe(true);
    updateFlagServo();
    if (IS_GATEWAY) {
      pendingSmsBody = body; smsPending = true; smsQueuedAt = tNow + 3000UL;   // 3) SMS +3 s
    }
  }
}
void serviceAlerts() {
  if (tier >= ST_WARNING) {
    if (sirenActive && tNow - tSirenToggle >= SIREN_ON_MS)  { siren(false); strobe(false); tSirenToggle = tNow; }
    if (!sirenActive && tNow - tSirenToggle >= SIREN_OFF_MS) { siren(true); strobe(true); tSirenToggle = tNow; }
  } else if (sirenActive) { siren(false); strobe(false); updateFlagServo(); }

  if (smsPending && (long)(tNow - smsQueuedAt) >= 0) {
    for (int i = 0; i < SMS_RECIPIENT_COUNT; i++) sendSms(SMS_RECIPIENTS[i], pendingSmsBody);
    smsPending = false;
  }
}
void gatewayForward(const String &line) {
  if (!IS_GATEWAY || smsPending) return;
  int p1 = line.indexOf(','), p2 = line.indexOf(',', p1 + 1), p3 = line.indexOf(',', p2 + 1);
  if (p1 < 0 || p2 < 0 || p3 < 0) return;
  if (line.substring(p2 + 1, p3) != "AL") return;
  int src = line.substring(p1 + 1, p2).toInt();
  String body = "ABLE relay from Unit" + String(src) + " [tier " + line.substring(p3 + 1) + "]";
  siren(false);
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
    bool mayDowngrade = (raw < tier) && (lri < tierThreshold(tier) - LRI_HYST);
    if (raw > tier || mayDowngrade) {
      tier = raw;
      Serial.println("[TIER] " + tierName(tier) + " LRI=" + String(lri, 0));
      if (tier >= ST_WARNING && (tLastAlert == 0 || tNow - tLastAlert >= ALERT_REPEAT_MS))
        raiseAlert(tier);
      updateFlagServo();
    }
  }
}

/* ═══════════════════════ 14. SETUP ═══════════════════════ */
void setup() {
#if !WOKWI_SIM
  setCpuFrequencyMhz(80);
#endif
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

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

  Serial.println("\n" FIRMWARE_VER " Unit " + String(NODE_ID) + (IS_GATEWAY ? " (SMS gateway)" : ""));
#if WOKWI_SIM
  Serial.println("WOKWI MODE — stand-ins: pots=soil/pressure/vibration/rain, HC-SR04=JSN-SR04T,");
  Serial.println("buzzer=siren, LEDs=strobe/status, logic analyzer=Air780E UART + SX1276 SPI lines.");
  Serial.println("Interact: drag pot knobs + MPU6050 ball, slide HC-SR04/DS18B20 sliders, watch the");
  Serial.println("logic analyzer and Serial Monitor. Type t / s / c for test hooks.");
#endif

  mpuOK = mpu.begin();
  if (mpuOK) { mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
               mpu.setGyroRange(MPU6050_RANGE_500_DEG);
               mpu.setFilterBandwidth(MPU6050_BAND_21_HZ); }
  bmpOK = bmp.begin(0x76) || bmp.begin(BMP280_ADDRESS_ALT);
  if (bmpOK) bmp.setSampling(Adafruit_BMP280::MODE_NORMAL, Adafruit_BMP280::SAMPLING_X1,
                             Adafruit_BMP280::SAMPLING_X1, Adafruit_BMP280::FILTER_X2,
                             Adafruit_BMP280::STANDBY_MS_1000);
  dsOK = ds18.begin();
  Serial.println("sensors: MPU " + String(mpuOK) + " BMP280 " + String(bmpOK)
                 + " DS18B20 " + String(dsOK) + (bmpOK ? "" : " (simulated in Wokwi)"));

  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  loraOK = LoRa.begin(LORA_FREQ);          // SPI handshake visible on la1 CH2–CH7
  if (loraOK) { LoRa.setSpreadingFactor(LORA_SF); LoRa.setSignalBandwidth(LORA_BW);
                LoRa.setSyncWord(LORA_SYNCWORD); LoRa.setTxPower(LORA_TX_POWER); }
  Serial.println("LoRa: " + String(loraOK) + (loraOK ? "" : " (no SX1276 in sim — lines still captured)"));

  Serial2.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
  delay(2500); gsmFlush();
  gsmAT("ATE0", "OK", GSM_PROMPT_MS);      // AT bytes visible on la1 CH0/CH1

#if WOKWI_SIM
  flagServo.attach(PIN_SERVO_FLAG);
  flagServo.write(0);
#endif

  led(true); delay(150); led(false);
  Serial.println("setup complete\n");
}

/* ═══════════════════════ 15. BENCH TEST HOOKS ═══════════════════════ */
void handleSerialTest() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 't') { tier = ST_WARNING; raiseAlert(ST_WARNING); Serial.println("[TEST] alert fired"); }
    if (c == 's') Serial.printf("soil=%.0f%% tilt=%.1f vib=%.2f rain=%dmV P=%.2fMPa d=%.0fcm T=%.1fC LRI=%.0f %s GSM=%d\n",
                    soilPct, tiltDeg, vibRms, rainMv, pressMpa, distCm, soilTempC, lri,
                    tierName(tier).c_str(), gsmAwake);
    if (c == 'c') Serial.printf("cal: pressZero=%.3fV span=%.3fV FSR=%.1fMPa baseline=%.0fcm\n",
                    PRESS_ZERO_V, PRESS_SPAN_V, PRESS_FSR_MPA, BASELINE_DISTANCE_CM);
  }
}

/* ═══════════════════════ 16. MAIN LOOP ═══════════════════════ */
void loop() {
  tNow = millis();
  handleSerialTest();

  if (loraOK) {
    int pkt = LoRa.parsePacket();
    if (pkt > 0) {
      String line = "";
      while (LoRa.available()) { char c = LoRa.read(); line += c; if (line.length() > 200) break; }
      Serial.println("[LORA RX] " + line);
      gatewayForward(line);
    }
  }

  serviceAlerts();

  if (tNow - tSample >= SAMPLE_PERIOD_MS) {
    tSample = tNow;
    readSensors();
    evaluate();
    Serial.printf("[S%d] soil=%.0f%% tilt=%.1f vib=%.2f rain=%dmV P=%.2fMPa d=%.0fcm LRI=%.0f %s\n",
                  NODE_ID, soilPct, tiltDeg, vibRms, rainMv, pressMpa, distCm, lri, tierName(tier).c_str());
    for (int i = 0; i <= tier; i++) { led(true); delay(60); led(false); delay(60); }
  }

  if (tNow - tStatus >= STATUS_PERIOD_MS) { tStatus = tNow; loraSend("ST", ""); }

  if (tNow - tGsmWindow >= GSM_WINDOW_MS) {
    tGsmWindow = tNow;
    if (!IS_GATEWAY) gsmWake(true);
  }

  delay(20);
}
