#include <Wire.h>
#include <ESP32Servo.h>
#include <Adafruit_VL53L0X.h>
#include <Preferences.h>
#include <math.h>

// Pinout (dual I2C buses to avoid IMU/ToF contention)
const uint8_t SERVO_PIN = 14;
const uint8_t IMU_SDA = 9, IMU_SCL = 8, IMU_AD0 = 12, IMU_ADDR = 0x68;
const uint8_t TOF_SDA = 6, TOF_SCL = 7, TOF_XSHUT = 4;

// Track & physics constants (40 cm rail, hollow ping-pong ball)
const float DEG_LIM = 10.0f;
const float SP_MIN = 4.0f, SP_MAX = 36.0f;
const float G_CM = 981.0f;
const float ROLL_K = 2.0f / 3.0f;   // hollow sphere inertia factor
const float V0_CMS = 1.5f;          // tanh friction smoothing speed
const float BV = 0.18f;             // viscous damping
const float LEAD_S = 0.04f;         // 40 ms actuator lead time
const uint32_t NVS_MAGIC = 0xB41A0010;

struct CalPt { int us; float deg; };

Servo servo;
Adafruit_VL53L0X tof;
Preferences prefs;

// Hardware & calibration
bool imuOk = false, tofOk = false;
CalPt cal[45];
int calN = 0;
int zeroUs = 1450;
float backlashUs = 0.0f;
float pitchZeroOff = 0.0f;

// IMU complementary filter (5 ms)
float pitchDeg = 0.0f;
uint32_t lastImuMs = 0;

// ToF 3-sample median & 2-state Kalman filter
float medBuf[3] = {20.0f, 20.0f, 20.0f};
int medIdx = 0;
float rawCm = -1.0f;
float kx = 20.0f, kv = 0.0f;
float P00 = 4.0f, P01 = 0.0f, P11 = 25.0f;
int outlierCount = 0;
uint32_t lastTofMs = 0;

// Controller state
enum Mode { MODE_OFF, MODE_HOLD, MODE_BENCH };
Mode mode = MODE_OFF;
bool useFF = true;                  // true = PD+FF, false = PID
bool csvOn = false;
float spCm = 20.0f;
float Kp = 0.24f, Ki = 0.04f, Kd = 0.28f;
float plantScale = 1.0f, rollMu = 0.015f;
float ffT = 0.0f, pT = 0.0f, iT = 0.0f, dT = 0.0f, outDeg = 0.0f;
uint32_t benchStartMs = 0;

float clampf(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

// --- Direct I2C reads for MPU-6500 clone (WHO_AM_I = 0x70) ---
bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool imuRead(uint8_t reg, uint8_t n, uint8_t *buf) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)IMU_ADDR, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool initImu() {
  uint8_t id = 0;
  if (!imuRead(0x75, 1, &id)) return false;
  if (id != 0x70 && id != 0x68 && id != 0x69) return false;
  if (!imuWrite(0x6B, 0x01)) return false;
  delay(20);
  imuWrite(0x19, 0x04);   // 200 Hz
  imuWrite(0x1A, 0x03);   // ~42 Hz DLPF
  imuWrite(0x1B, 0x08);   // +/-500 dps
  imuWrite(0x1C, 0x08);   // +/-4 g
  return true;
}

bool readImuRaw(float &accPitch, float &gyroDps) {
  uint8_t b[14];
  if (!imuOk || !imuRead(0x3B, 14, b)) return false;
  float ax = (int16_t)((b[0] << 8) | b[1]) / 8192.0f;
  float ay = (int16_t)((b[2] << 8) | b[3]) / 8192.0f;
  float az = (int16_t)((b[4] << 8) | b[5]) / 8192.0f;
  gyroDps = (int16_t)((b[8] << 8) | b[9]) / 65.5f;
  accPitch = atan2f(ay, sqrtf(ax * ax + az * az)) * RAD_TO_DEG;
  return isfinite(accPitch) && isfinite(gyroDps);
}

void updateImu(uint32_t now) {
  if (!imuOk || now - lastImuMs < 5) return;
  float dt = (now - lastImuMs) / 1000.0f;
  lastImuMs = now;
  float accP, gx;
  if (!readImuRaw(accP, gx)) return;
  if (dt > 0.1f) pitchDeg = accP - pitchZeroOff;
  else pitchDeg = 0.94f * (pitchDeg + gx * dt) + 0.06f * (accP - pitchZeroOff);
}

float readSteadyPitch(int samples = 20) {
  float sum = 0.0f;
  int ok = 0;
  for (int i = 0; i < samples; i++) {
    float accP, gx;
    if (readImuRaw(accP, gx)) { sum += accP; ok++; }
    delay(6);
  }
  return ok ? (sum / ok - pitchZeroOff) : pitchDeg;
}

// --- Servo LUT, bidirectional calibration & NVS flash ---
int degToUs(float deg) {
  deg = clampf(deg, -DEG_LIM, DEG_LIM);
  if (calN < 2) return (int)roundf(zeroUs + deg * 35.0f);
  if (deg <= cal[0].deg) return cal[0].us;
  if (deg >= cal[calN - 1].deg) return cal[calN - 1].us;
  for (int i = 0; i < calN - 1; i++) {
    if (deg >= cal[i].deg && deg <= cal[i + 1].deg) {
      float t = (deg - cal[i].deg) / (cal[i + 1].deg - cal[i].deg);
      return (int)roundf(cal[i].us + t * (cal[i + 1].us - cal[i].us));
    }
  }
  return zeroUs;
}

void setBeam(float deg) {
  outDeg = clampf(deg, -DEG_LIM, DEG_LIM);
  servo.writeMicroseconds(clampf(degToUs(outDeg), 500, 2400));
}

void saveNvs() {
  prefs.begin("bal", false);
  prefs.putUInt("mag", NVS_MAGIC);
  prefs.putInt("zUs", zeroUs);
  prefs.putFloat("bl", backlashUs);
  prefs.putFloat("pOff", pitchZeroOff);
  prefs.putFloat("kp", Kp);
  prefs.putFloat("ki", Ki);
  prefs.putFloat("kd", Kd);
  prefs.putInt("cn", calN);
  if (calN > 0) prefs.putBytes("ct", cal, calN * sizeof(CalPt));
  prefs.end();
  Serial.println("# NVS saved");
}

void loadNvs() {
  prefs.begin("bal", true);
  if (prefs.getUInt("mag", 0) == NVS_MAGIC) {
    zeroUs = prefs.getInt("zUs", zeroUs);
    backlashUs = prefs.getFloat("bl", 0.0f);
    pitchZeroOff = prefs.getFloat("pOff", 0.0f);
    Kp = prefs.getFloat("kp", Kp);
    Ki = prefs.getFloat("ki", Ki);
    Kd = prefs.getFloat("kd", Kd);
    int n = prefs.getInt("cn", 0);
    if (n >= 2 && n <= 45 && prefs.getBytes("ct", cal, n * sizeof(CalPt)) == (size_t)n * sizeof(CalPt))
      calN = n;
  }
  prefs.end();
}

int findZeroUs(int startUs, int stepDir) {
  int us = startUs;
  for (int step = 25; step >= 1; step = (step > 5) ? 5 : (step > 1 ? 1 : 0)) {
    for (int iter = 0; iter < 40; iter++) {
      servo.writeMicroseconds(us);
      delay(120);
      float p = readSteadyPitch(12);
      if (fabsf(p) <= 0.02f) return us;
      if ((stepDir > 0 && p > 0.0f) || (stepDir < 0 && p < 0.0f)) {
        us -= stepDir * step;
        break;
      }
      us = (int)clampf(us + stepDir * step, 700, 2300);
    }
    if (step == 1) break;
  }
  return us;
}

void runCal() {
  mode = MODE_OFF;
  if (!imuOk) { Serial.println("# IMU offline"); return; }

  int usList[45];
  float upDeg[45], dnDeg[45];
  int n = 0;

  // 25 us sweep up and back down
  for (int us = 1000; us <= 2000 && n < 45; us += 25) {
    servo.writeMicroseconds(us);
    delay(180);
    float p = readSteadyPitch(12);
    usList[n] = us;
    upDeg[n++] = p;
    if (p > DEG_LIM + 1.0f) break;
  }
  for (int i = n - 1; i >= 0; i--) {
    servo.writeMicroseconds(usList[i]);
    delay(180);
    dnDeg[i] = readSteadyPitch(12);
  }

  calN = 0;
  for (int i = 0; i < n; i++) {
    float avg = 0.5f * (upDeg[i] + dnDeg[i]);
    if (calN == 0 || avg - cal[calN - 1].deg > 0.1f) {
      cal[calN++] = {usList[i], avg};
    }
  }

  // Bidirectional 0 deg lock down to 1 us to measure backlash
  int usFromLow  = findZeroUs(zeroUs - 120, +1);
  int usFromHigh = findZeroUs(zeroUs + 120, -1);
  zeroUs = (usFromLow + usFromHigh) / 2;
  backlashUs = 0.5f * fabsf((float)(usFromHigh - usFromLow));

  saveNvs();
  setBeam(0.0f);
  Serial.printf("# CAL ok: %d pts | zero=%d us | backlash=%.1f us\n", calN, zeroUs, backlashUs);
}

void runLevel() {
  if (!imuOk) return;
  float sum = 0.0f;
  int cnt = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 3500) {
    updateImu(millis());
    sum += pitchDeg;
    cnt++;
    delay(10);
  }
  if (cnt > 0) {
    pitchZeroOff += sum / cnt;
    pitchDeg = 0.0f;
    saveNvs();
    Serial.printf("# LEVEL ok: pitchZeroOff=%.2f deg\n", pitchZeroOff);
  }
}

// --- 3-sample median + 2-state Kalman filter (Eq. 1) ---
float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  return (a > b) ? a : b;
}

float ballAccel(float vel, float deg) {
  float th = deg * DEG_TO_RAD;
  float num = plantScale * G_CM * sinf(th)
            - rollMu * G_CM * cosf(th) * tanhf(vel / V0_CMS)
            - BV * vel;
  return num / (1.0f + ROLL_K);
}

void stepKalman(float zCm, float dt) {
  // Predict with hollow-sphere rolling model
  float a = ballAccel(kv, pitchDeg);
  kx += kv * dt + 0.5f * a * dt * dt;
  kv += a * dt;

  float p00 = P00 + dt * (2.0f * P01 + dt * P11) + 0.04f;
  float p01 = P01 + dt * P11;
  float p11 = P11 + 1.5f;

  // Range-scaled ToF noise & 3.5-sigma outlier gate
  float sig = 0.25f + 0.025f * zCm;
  float R = sig * sig;
  float r = zCm - kx;
  float S = p00 + R;

  if (r * r > 12.25f * S && outlierCount < 3) {
    outlierCount++;
    P00 = p00; P01 = p01; P11 = p11;
    return;
  }
  outlierCount = 0;

  float K0 = p00 / S;
  float K1 = p01 / S;
  kx = clampf(kx + K0 * r, 0.0f, 40.0f);
  kv += K1 * r;
  P00 = (1.0f - K0) * p00;
  P01 = (1.0f - K0) * p01;
  P11 = p11 - K1 * p01;
}

// --- Control step (PD+FF or PID) ---
void stepControl(float dt, float targetX, float targetV, float targetA) {
  if (useFF) {
    // 40 ms actuator lead prediction
    float aNow = ballAccel(kv, pitchDeg);
    float xLead = clampf(kx + kv * LEAD_S + 0.5f * aNow * LEAD_S * LEAD_S, 2.0f, 38.0f);
    float vLead = kv + aNow * LEAD_S;
    float err = targetX - xLead;
    float vErr = targetV - vLead;

    float num = (1.0f + ROLL_K) * targetA
              + rollMu * G_CM * tanhf(targetV / V0_CMS)
              + BV * targetV;
    ffT = asinf(clampf(num / (plantScale * G_CM), -0.17f, 0.17f)) * RAD_TO_DEG;

    // Taper gains slightly inside |e| < 2.2 cm to reduce servo buzz
    float zone = (fabsf(err) < 2.2f) ? (0.65f + 0.35f * (fabsf(err) / 2.2f)) : 1.0f;
    pT = Kp * zone * err;
    dT = Kd * zone * vErr;
    iT = 0.0f;
    setBeam(ffT + pT + dT);
  } else {
    float err = targetX - kx;
    ffT = 0.0f;
    pT = Kp * err;
    dT = -Kd * kv;
    float u = pT + iT + dT;
    bool sat = (u >= DEG_LIM && err > 0) || (u <= -DEG_LIM && err < 0);
    if (!sat && fabsf(err) > 0.3f) {
      iT = clampf(iT + Ki * err * dt, -3.0f, 3.0f);
    }
    setBeam(pT + iT + dT);
  }
}

void logCsvRow(uint32_t now, float actSp) {
  Serial.printf("%lu,%s,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%d\n",
                (unsigned long)now, useFF ? "FF" : "PID",
                actSp, rawCm, kx, kv, ffT, pT, iT, dT, outDeg, pitchDeg, (int)mode);
}

void updateToF(uint32_t now) {
  if (!tofOk || !tof.isRangeComplete()) return;
  uint16_t mm = tof.readRange();
  uint8_t st = tof.readRangeStatus();
  if (st == 4 || mm < 20 || mm > 420) return;

  rawCm = mm / 10.0f;
  medBuf[medIdx] = rawCm;
  medIdx = (medIdx + 1) % 3;
  float zCm = median3(medBuf[0], medBuf[1], medBuf[2]);

  float dt = (now - lastTofMs) / 1000.0f;
  lastTofMs = now;
  if (dt < 0.005f || dt > 0.3f) { kx = zCm; kv = 0.0f; return; }

  stepKalman(zCm, dt);

  float actSp = spCm, spV = 0.0f, spA = 0.0f;
  if (mode == MODE_BENCH) {
    float t = (now - benchStartMs) / 1000.0f;
    if (t < 4.0f) {
      actSp = 16.0f;
    } else if (t < 10.0f) {
      actSp = 28.0f;
    } else if (t < 22.5f) {
      float w = 2.0f * PI / 10.0f;
      float ts = t - 10.0f;
      actSp = 22.0f + 5.5f * sinf(w * ts);
      spV   = 5.5f * w * cosf(w * ts);
      spA   = -5.5f * w * w * sinf(w * ts);
    } else {
      mode = MODE_HOLD;
      csvOn = false;
      Serial.println("# BENCH done");
    }
  }

  if (mode != MODE_OFF) stepControl(dt, actSp, spV, spA);
  if (csvOn) logCsvRow(now, actSp);
}

// --- Serial CLI ---
void handleCmd(String s) {
  s.trim();
  if (!s.length()) return;

  if (s == "cal")   { runCal(); return; }
  if (s == "level") { runLevel(); return; }
  if (s == "ff")    { useFF = true;  mode = MODE_HOLD; iT = 0; Serial.println("# Mode: PD+FF"); return; }
  if (s == "pid")   { useFF = false; mode = MODE_HOLD; iT = 0; Serial.println("# Mode: PID"); return; }
  if (s == "off")   { mode = MODE_OFF; csvOn = false; setBeam(0.0f); Serial.println("# OFF"); return; }
  if (s == "save")  { saveNvs(); return; }
  if (s == "bench") {
    mode = MODE_BENCH;
    benchStartMs = millis();
    csvOn = true;
    Serial.println("t_ms,ctrl,sp_cm,raw_cm,pos_cm,vel_cms,ff_deg,p_deg,i_deg,d_deg,out_deg,pitch_deg,mode");
    return;
  }
  if (s.startsWith("sp ")) { spCm = clampf(s.substring(3).toFloat(), SP_MIN, SP_MAX); return; }
  if (s.startsWith("p "))  { Kp = fmaxf(0.0f, s.substring(2).toFloat()); return; }
  if (s.startsWith("i "))  { Ki = fmaxf(0.0f, s.substring(2).toFloat()); iT = 0; return; }
  if (s.startsWith("d "))  { Kd = fmaxf(0.0f, s.substring(2).toFloat()); return; }
}

void setup() {
  Serial.begin(115200);
  pinMode(IMU_AD0, OUTPUT);   digitalWrite(IMU_AD0, LOW);
  pinMode(TOF_XSHUT, OUTPUT); digitalWrite(TOF_XSHUT, HIGH);
  delay(50);

  Wire.begin(IMU_SDA, IMU_SCL, 100000);
  Wire1.begin(TOF_SDA, TOF_SCL, 400000);

  imuOk = initImu();
  if (imuOk) pitchDeg = readSteadyPitch(15);

  if (tof.begin(0x29, false, &Wire1)) {
    tof.configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE);
    tof.startRangeContinuous();
    tofOk = true;
  }

  loadNvs();
  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, 500, 2400);
  setBeam(0.0f);

  lastImuMs = lastTofMs = millis();
  Serial.printf("# Ready | IMU:%d ToF:%d Cal:%d | Cmds: cal, level, ff, pid, bench, sp/p/i/d, save, off\n",
                imuOk, tofOk, calN);
}

void loop() {
  if (Serial.available()) handleCmd(Serial.readStringUntil('\n'));
  uint32_t now = millis();
  updateImu(now);
  updateToF(now);
}