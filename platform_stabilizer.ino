#include <Wire.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define CORE3 1
  #include "soc/gpio_reg.h"
  #include "soc/soc.h"
#else
  #define CORE3 0
#endif

const float HOME_MM = 75.0f;
const float STEP_DEG = 3.0f;
const float STEP_HYST_DEG = 0.4f;
const float DEAD_MM = 2.5f;
const float STOP_MM = 1.0f;
const float SMOOTH_TAU = 0.10f;
const float MAX_FOLLOW_DEG = 25.0f;
const float MAX_RESUME_DEG = 23.0f;
float RP_MM = 200.0f;
float PITCH_SIGN = +1.0f;
float ROLL_SIGN = +1.0f;
const unsigned long START_DELAY_MS = 3000;
const bool LEVEL_FROM_CODE = false;
const float LEVEL_PITCH_DEG = 0.0f;
const float LEVEL_ROLL_DEG = 0.0f;
const int STATUS_LED = -1;

const int NUM = 6;
const int UP_PIN[NUM] = {33, 5, 25, 27, 2, 19};
const int DOWN_PIN[NUM] = {32, 18, 26, 14, 15, 21};
const int DRV_EN = 4;
const int IMU_SDA = 22, IMU_SCL = 23;
const int PAIR[3][2] = {{0, 1}, {2, 3}, {4, 5}};
const char* VSHORT[3] = {"REAR(1+2)", "FR(3+4)", "FL(5+6)"};
const float VX[3] = {-1.0f, 0.5f, 0.5f };
const float VY[3] = { 0.0f, -0.866f, 0.866f};

const int MPU_FWD_AXIS = 1; const float MPU_FWD_SIGN = -1.0f;
const int MPU_LEFT_AXIS = 0; const float MPU_LEFT_SIGN = +1.0f;

const float SPEED_UP_MMS = 14.0f;
const float SPEED_DOWN_MMS = 14.0f;
const float STROKE_MM = 304.8f;
const float EST_MIN = 5.0f, EST_MAX = 295.0f;
const float BOTTOM_RUN_S = 10.0f;
const float FULL_BOTTOM_RUN_S = 25.0f;
const float HEAT_LIMIT_S = 60.0f;
const float REHOME_HINT_MM = 3000.0f;
const unsigned long RESTART_PAUSE_MS = 100;
const unsigned long START_STAGGER_MS = 80;
const uint32_t WDT_TIMEOUT_MS = 2000;

float est[3] = {0, 0, 0};
float target[3] = {0, 0, 0};
int dirNow[3] = {0, 0, 0};
float heat[3] = {0, 0, 0};
float downRun[3] = {0, 0, 0};
bool resting[3] = {false, false, false};
unsigned long lastStopMs[3] = {0, 0, 0};
unsigned long lastStartMs = 0;
bool homed = false;
bool estKnown = false;
float travelMm = 0;
bool rehomeHinted = false;
float bottomRunS = BOTTOM_RUN_S;
bool driversOn = false;
bool mountOK = true;

const int IDLE = 0, TO_BOTTOM = 1, TO_HOME = 2, FOLLOW = 3;
int mode = IDLE;
bool correcting = false, tooSteep = false;
float stepP = 0, stepR = 0;
bool autoPending = true;
unsigned long readyMs = 0;
unsigned long lastLoopUs = 0, lastPrint = 0;

const uint8_t IMU_ADDR = 0x68;
const unsigned long IMU_PERIOD_US = 4000;
const unsigned long IMU_STALE_MS = 250;
const float COMP_TAU = 0.2f;
bool wireUp = false, imuReady = false, imuOutage = false, imuMissingShown = false;
int imuFails = 0, sameCount = 0;
uint8_t lastRaw[14];
float gFB = 0, gLB = 0, gUB = 0;
float frontUp = 0, leftUp = 0;
float fSm = 0, lSm = 0;
float front0 = 0, left0 = 0;
float aFLast = 0, aLLast = 0, gFL = 0, gLL = 0, gUL = 0;
unsigned long lastImuUs = 0, lastGoodMs = 0, lastTryMs = 0, lastNagMs = 0;

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float roomMm() { return (HOME_MM - EST_MIN < EST_MAX - HOME_MM) ? HOME_MM - EST_MIN : EST_MAX - HOME_MM; }

#if CORE3
extern "C" void esp_task_wdt_isr_user_handler(void);
extern "C" void esp_task_wdt_isr_user_handler(void) {
  REG_WRITE(GPIO_OUT_W1TC_REG, (1UL << DRV_EN));
}
#endif

void watchdogStart(uint32_t ms) {
#if CORE3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = ms;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init((ms + 999) / 1000, true);
  disableCore0WDT();
#endif
  esp_task_wdt_add(NULL);
}

void driversEnable(bool on) {
  if (on) {
    for (int i = 0; i < NUM; i++) { digitalWrite(UP_PIN[i], LOW); digitalWrite(DOWN_PIN[i], LOW); }
  }
  digitalWrite(DRV_EN, on ? HIGH : LOW);
  driversOn = on;
}

void writePair(int k, int dir) {
  for (int j = 0; j < 2; j++) {
    int i = PAIR[k][j];
    digitalWrite(UP_PIN[i], LOW);
    digitalWrite(DOWN_PIN[i], LOW);
    if (dir > 0) digitalWrite(UP_PIN[i], HIGH);
    if (dir < 0) digitalWrite(DOWN_PIN[i], HIGH);
  }
}

void stopPair(int k) {
  if (dirNow[k] != 0) lastStopMs[k] = millis();
  writePair(k, 0);
  dirNow[k] = 0;
}

void stopAll() { for (int k = 0; k < 3; k++) stopPair(k); }
bool anyMoving() { return dirNow[0] != 0 || dirNow[1] != 0 || dirNow[2] != 0; }

bool startPair(int k, int dir) {
  unsigned long now = millis();
  if (!driversOn) return false;
  if (resting[k]) return false;
  if (now - lastStopMs[k] < RESTART_PAUSE_MS) return false;
  if (now - lastStartMs < START_STAGGER_MS) return false;
  writePair(k, dir);
  dirNow[k] = dir;
  lastStartMs = now;
  return true;
}

void integrate(float dt) {
  for (int k = 0; k < 3; k++) {
    bool working = false;
    if (dirNow[k] > 0) {
      float e = est[k] + SPEED_UP_MMS * dt;
      working = !estKnown || e < STROKE_MM;
      est[k] = clampf(e, 0.0f, STROKE_MM);
      if (working) travelMm += SPEED_UP_MMS * dt / 3.0f;
    } else if (dirNow[k] < 0) {
      float e = est[k] - SPEED_DOWN_MMS * dt;
      working = !estKnown || e > 0.0f;
      est[k] = clampf(e, 0.0f, STROKE_MM);
      downRun[k] += dt;
      if (working) travelMm += SPEED_DOWN_MMS * dt / 3.0f;
    }
    if (working) heat[k] += dt;
    else if (dirNow[k] == 0) { heat[k] -= dt / 3.0f; if (heat[k] < 0) heat[k] = 0; }
    if (!resting[k] && heat[k] > HEAT_LIMIT_S) {
      resting[k] = true; stopPair(k);
      Serial.printf("%s resting (duty cycle) - continues by itself in ~90 s\n", VSHORT[k]);
    }
    if (resting[k] && heat[k] < HEAT_LIMIT_S * 0.5f) {
      resting[k] = false;
      Serial.printf("%s OK again\n", VSHORT[k]);
    }
  }
  if (homed && !rehomeHinted && travelMm > REHOME_HINT_MM) {
    rehomeHinted = true;
    Serial.println("Note: the legs have moved a lot since the last homing, so the estimated "
                   "positions may have drifted. Press the EN button on the ESP32 (or send g) to re-home.");
  }
}

void servoPair(int k) {
  float err = target[k] - est[k];
  if (dirNow[k] == 0) {
    if (fabsf(err) > DEAD_MM) startPair(k, err > 0 ? 1 : -1);
  } else if (fabsf(err) < STOP_MM || (err > 0) != (dirNow[k] > 0)) {
    stopPair(k);
  }
}

bool bottomPair(int k) {
  if (downRun[k] >= bottomRunS) { if (dirNow[k] != 0) stopPair(k); return true; }
  if (dirNow[k] > 0) stopPair(k);
  else if (dirNow[k] == 0) startPair(k, -1);
  return false;
}

bool atTargets() {
  for (int k = 0; k < 3; k++) if (dirNow[k] != 0 || fabsf(target[k] - est[k]) > DEAD_MM) return false;
  return true;
}

bool mountingValid() {
  if (MPU_FWD_AXIS < 0 || MPU_FWD_AXIS > 1 || MPU_LEFT_AXIS < 0 || MPU_LEFT_AXIS > 1) return false;
  if (MPU_FWD_AXIS == MPU_LEFT_AXIS) return false;
  float f[2] = {0, 0}, l[2] = {0, 0};
  f[MPU_FWD_AXIS] = MPU_FWD_SIGN;
  l[MPU_LEFT_AXIS] = MPU_LEFT_SIGN;
  return f[0] * l[1] - f[1] * l[0] > 0.5f;
}

bool writeReg(uint8_t r, uint8_t v) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(r); Wire.write(v);
  return Wire.endTransmission() == 0;
}

int readReg(uint8_t r) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(r);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)IMU_ADDR, (size_t)1, true) != 1) return -1;
  return Wire.read();
}

bool imuRead(float& aF, float& aL, float& aU, float& gF, float& gL, float& gU) {
  Wire.beginTransmission(IMU_ADDR); Wire.write((uint8_t)0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)IMU_ADDR, (size_t)14, true) != 14) return false;
  uint8_t b[14]; for (int i = 0; i < 14; i++) b[i] = Wire.read();
  if (memcmp(b, lastRaw, 14) == 0) { if (++sameCount >= 25) return false; }
  else { sameCount = 0; memcpy(lastRaw, b, 14); }
  float a[3], g[3];
  for (int i = 0; i < 3; i++) {
    a[i] = (int16_t)(b[2 * i] << 8 | b[2 * i + 1]) / 16384.0f;
    g[i] = (int16_t)(b[8 + 2 * i] << 8 | b[9 + 2 * i]) / 131.0f;
  }
  if (a[0] * a[0] + a[1] * a[1] + a[2] * a[2] < 0.09f) return false;
  aF = MPU_FWD_SIGN * a[MPU_FWD_AXIS]; aL = MPU_LEFT_SIGN * a[MPU_LEFT_AXIS]; aU = a[2];
  gF = MPU_FWD_SIGN * g[MPU_FWD_AXIS]; gL = MPU_LEFT_SIGN * g[MPU_LEFT_AXIS]; gU = g[2];
  return true;
}

void accAngles(float aF, float aL, float aU, float& f, float& l) {
  f = atan2f(aF, sqrtf(aL * aL + aU * aU)) * RAD_TO_DEG;
  l = atan2f(aL, aU) * RAD_TO_DEG;
}

bool imuWake() {
  if (!writeReg(0x6B, 0x01)) return false;
  delay(20);
  if (!(writeReg(0x1A, 0x05)
        && writeReg(0x1B, 0x00)
        && writeReg(0x1C, 0x00))) return false;
  int who = readReg(0x75);
  if (who == 0x70 || who == 0x71) return writeReg(0x1D, 0x05);
  return who >= 0;
}

void busClear() {
  pinMode(IMU_SDA, INPUT_PULLUP);
  pinMode(IMU_SCL, INPUT_PULLUP);
  digitalWrite(IMU_SCL, HIGH);
  pinMode(IMU_SCL, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9 && digitalRead(IMU_SDA) == LOW; i++) {
    digitalWrite(IMU_SCL, LOW); delayMicroseconds(6);
    digitalWrite(IMU_SCL, HIGH); delayMicroseconds(6);
  }
  digitalWrite(IMU_SCL, LOW); delayMicroseconds(6);
  digitalWrite(IMU_SDA, LOW);
  pinMode(IMU_SDA, OUTPUT_OPEN_DRAIN);
  delayMicroseconds(6);
  digitalWrite(IMU_SCL, HIGH); delayMicroseconds(6);
  digitalWrite(IMU_SDA, HIGH); delayMicroseconds(6);
  pinMode(IMU_SDA, INPUT_PULLUP);
  pinMode(IMU_SCL, INPUT_PULLUP);
}

void busStart() {
  if (wireUp) { Wire.end(); wireUp = false; }
  busClear();
  wireUp = Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
}

bool imuRecover() {
  busStart();
  if (!imuWake()) return false;
  sameCount = 0;
  float aF, aL, aU, gF, gL, gU;
  if (!imuRead(aF, aL, aU, gF, gL, gU)) return false;
  float a2 = aF * aF + aL * aL + aU * aU;
  if (millis() - lastGoodMs > 500 && a2 > 0.64f && a2 < 1.44f)
    accAngles(aF, aL, aU, frontUp, leftUp);
  return true;
}

bool imuBegin() {
  busStart();
  Wire.beginTransmission(IMU_ADDR);
  if (Wire.endTransmission() != 0 || !imuWake()) {
    if (!imuMissingShown) {
      imuMissingShown = true;
      Serial.println("MPU6050 NOT FOUND - check wiring (VCC = 3V3, SDA = D22, SCL = D23, AD0 = GND). "
                     "(I keep looking; no reset needed.)");
    }
    return false;
  }
  imuMissingShown = false;
  delay(100);
  int who = readReg(0x75);
  Serial.printf("MPU found (ID 0x%02X%s).\n", who < 0 ? 0 : who,
                who == 0x68 ? " = MPU6050" : who == 0x70 ? " = MPU6500" : who == 0x71 ? " = MPU9250" : " - unknown/clone chip");
  float sgF = 0, sgL = 0, sgU = 0, saF = 0, saL = 0, saU = 0;
  bool still = false;
  for (int attempt = 1; attempt <= 3 && !still; attempt++) {
    Serial.println("Calibrating - keep the base STILL and LEVEL (2 s)...");
    float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
    float aF, aL, aU, g[3];
    int n = 0;
    sgF = sgL = sgU = saF = saL = saU = 0; sameCount = 0;
    for (int i = 0; i < 450; i++) {
      esp_task_wdt_reset();
      if (imuRead(aF, aL, aU, g[0], g[1], g[2])) {
        sgF += g[0]; sgL += g[1]; sgU += g[2]; saF += aF; saL += aL; saU += aU; n++;
        for (int j = 0; j < 3; j++) { if (g[j] < lo[j]) lo[j] = g[j]; if (g[j] > hi[j]) hi[j] = g[j]; }
      }
      delay(2);
    }
    if (n < 300) { Serial.println("MPU answers badly (read errors) - check SDA/SCL wires."); return false; }
    sgF /= n; sgL /= n; sgU /= n; saF /= n; saL /= n; saU /= n;
    float spread = 0;
    for (int j = 0; j < 3; j++) if (hi[j] - lo[j] > spread) spread = hi[j] - lo[j];
    still = spread < 3.0f;
    if (!still) Serial.println(attempt < 3 ? "The base moved - calibrating again..."
                                           : "WARNING: the base kept moving during calibration. Hold it still and press reset.");
  }
  if (saU < 0.5f)
    Serial.printf("WARNING: the MPU reads %.2f g on its Z axis. It must lie flat with the chip face UP, "
                  "otherwise the tilt angles are wrong.\n", saU);
  gFB = sgF; gLB = sgL; gUB = sgU;
  accAngles(saF, saL, saU, frontUp, leftUp);
  fSm = frontUp; lSm = leftUp;
  if (LEVEL_FROM_CODE) { front0 = LEVEL_PITCH_DEG; left0 = LEVEL_ROLL_DEG; }
  else { front0 = frontUp; left0 = leftUp; }
  Serial.printf("MPU reads pitch %.2f / roll %.2f deg now. \"Level\" = %s (%.2f / %.2f).\n",
                frontUp, leftUp, LEVEL_FROM_CODE ? "the values in the code" : "this power-up position", front0, left0);
  imuFails = 0; imuOutage = false;
  lastGoodMs = millis(); lastImuUs = micros();
  readyMs = millis();
  imuReady = true;
  Serial.println("MPU ready.");
  return true;
}

bool imuFresh() { return imuReady && millis() - lastGoodMs < IMU_STALE_MS; }
float tiltPitch() { return PITCH_SIGN * (fSm - front0); }
float tiltRoll() { return ROLL_SIGN * (lSm - left0); }

void imuService() {
  unsigned long nowUs = micros();
  if (nowUs - lastImuUs < IMU_PERIOD_US) return;
  float dt = (nowUs - lastImuUs) * 1e-6f;
  lastImuUs = nowUs;
  if (!imuReady) {
    if (mode == IDLE && !anyMoving() && millis() - lastTryMs > 1000) {
      imuBegin();
      lastTryMs = millis();
    }
    return;
  }
  if (imuFails >= 3) {
    unsigned long away = millis() - lastGoodMs;
    if (millis() - lastTryMs < (away < 2000 ? 250UL : 1000UL)) return;
    lastTryMs = millis();
    if (!imuOutage) { imuOutage = true; lastNagMs = millis(); Serial.println("MPU glitch - reconnecting..."); }
    if (!imuRecover()) {
      if (millis() - lastNagMs > 5000) {
        lastNagMs = millis();
        Serial.println("MPU still not answering - check the SDA/SCL wires. Platform holds until it is back.");
      }
      return;
    }
  }
  float aF, aL, aU, gF, gL, gU;
  if (!imuRead(aF, aL, aU, gF, gL, gU)) { imuFails++; return; }
  if (imuOutage) { imuOutage = false; Serial.printf("MPU reconnected (was away %lu ms).\n", millis() - lastGoodMs); }
  imuFails = 0; lastGoodMs = millis();
  aFLast = aF; aLLast = aL; gFL = gF - gFB; gLL = gL - gLB; gUL = gU - gUB;
  float dtG = dt > 0.05f ? 0.05f : dt;
  frontUp -= gLL * dtG;
  leftUp += gFL * dtG;
  float a2 = aF * aF + aL * aL + aU * aU;
  if (a2 > 0.64f && a2 < 1.44f) {
    float accF, accL; accAngles(aF, aL, aU, accF, accL);
    float c = dt / (COMP_TAU + dt);
    frontUp += c * (accF - frontUp);
    leftUp += c * (accL - leftUp);
  }
  float a = dt / (SMOOTH_TAU + dt);
  fSm += a * (frontUp - fSm);
  lSm += a * (leftUp - lSm);
}

float toStep(float x, float q) {
  for (int i = 0; i < 40 && x > q + 0.5f * STEP_DEG + STEP_HYST_DEG; i++) q += STEP_DEG;
  for (int i = 0; i < 40 && x < q - 0.5f * STEP_DEG - STEP_HYST_DEG; i++) q -= STEP_DEG;
  return q;
}

void updateTargets() {
  float p = tiltPitch(), r = tiltRoll();
  float mag = sqrtf(p * p + r * r);
  if (!tooSteep && mag > MAX_FOLLOW_DEG) { tooSteep = true; Serial.println("Tilt too big - holding."); }
  else if (tooSteep && mag < MAX_RESUME_DEG) { tooSteep = false; Serial.println("Tilt back in range - stabilising."); }
  if (tooSteep) return;
  stepP = toStep(p, stepP);
  stepR = toStep(r, stepR);
  correcting = (stepP != 0.0f || stepR != 0.0f);
  float d[3], biggest = 0;
  for (int k = 0; k < 3; k++) {
    d[k] = -(VX[k] * stepP + VY[k] * stepR) * DEG_TO_RAD * RP_MM;
    if (fabsf(d[k]) > biggest) biggest = fabsf(d[k]);
  }
  float room = roomMm();
  float scale = biggest > room ? room / biggest : 1.0f;
  for (int k = 0; k < 3; k++) target[k] = HOME_MM + d[k] * scale;
}

const char* modeName() {
  switch (mode) {
    case FOLLOW: return tooSteep ? "HOLDING (too steep)" : correcting ? "STABILISING" : "STABILISING (level)";
    case TO_HOME: return "GOING UP";
    case TO_BOTTOM: return "GOING DOWN";
    default: return !mountOK ? "STOPPED (fix MPU orientation setting)"
                  : !autoPending ? "STOPPED" : imuReady ? "STARTING SOON" : "WAITING FOR MPU";
  }
}

void printStatus() {
  if (millis() - lastPrint < 500) return;
  lastPrint = millis();
  Serial.printf("acc fwd %+.2f left %+.2f | gyro F %+6.1f L %+6.1f U %+6.1f | roll %+5.1f pitch %+5.1f "
                "(step %+.0f/%+.0f) | REAR %3.0f>%3.0f FR %3.0f>%3.0f FL %3.0f>%3.0f mm | %s%s%s%s\n",
                aFLast, aLLast, gFL, gLL, gUL, tiltRoll(), tiltPitch(), stepR, stepP,
                est[0], target[0], est[1], target[1], est[2], target[2], modeName(),
                !imuReady ? " [NO MPU]" : !imuFresh() ? " [MPU STALE]" : "",
                homed ? "" : " [POSITION UNKNOWN]",
                (resting[0] || resting[1] || resting[2]) ? " [RESTING]" : "");
}

void printHelp() {
  Serial.println("\nAUTO mode - no commands needed. Optional keys:");
  Serial.println("s / space = STOP | g = start sequence again | f = start with FULL 25 s run down");
  Serial.println("+/- = correction strength | z = zero | p / r = flip pitch / roll | ? = help");
  Serial.printf("HOME %.0f mm | RP_MM %.0f | STEP %.1f deg | PITCH_SIGN %+.0f | ROLL_SIGN %+.0f\n",
                HOME_MM, RP_MM, STEP_DEG, PITCH_SIGN, ROLL_SIGN);
  Serial.println("Corners: REAR = legs 1+2 | FRONT-RIGHT = legs 3+4 | FRONT-LEFT = legs 5+6");
  Serial.printf("MPU: front = %cY arrow, left = %cX arrow, chip face up\n",
                MPU_FWD_SIGN < 0 ? '-' : '+', MPU_LEFT_SIGN < 0 ? '-' : '+');
}

const char* lastResetText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power-on / reset button";
    case ESP_RST_SW: return "software restart";
    case ESP_RST_PANIC: return "CRASH (code error)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "WATCHDOG (the code hung - drivers were cut)";
    case ESP_RST_BROWNOUT: return "BROWN-OUT (the ESP32 supply dipped - check the power bank / USB cable)";
    default: return "other";
  }
}

void ledService() {
  if (STATUS_LED < 0) return;
  unsigned long t = millis();
  bool on;
  if (!imuReady || (mode == FOLLOW && !imuFresh())) on = (t / 100) % 2;
  else if (mode == FOLLOW) on = true;
  else if (mode == IDLE && !autoPending) on = false;
  else on = (t / 500) % 2;
  digitalWrite(STATUS_LED, on ? HIGH : LOW);
}

void beginBottom() {
  for (int k = 0; k < 3; k++) downRun[k] = 0;
  mode = TO_BOTTOM;
}

void beginHome() {
  for (int k = 0; k < 3; k++) target[k] = HOME_MM;
  mode = TO_HOME;
}

void bottomReached() {
  for (int k = 0; k < 3; k++) { est[k] = 0; target[k] = 0; }
  homed = true; estKnown = true; travelMm = 0; rehomeHinted = false;
}

void startSequence(float runDownS) {
  stopAll();
  autoPending = false;
  homed = false;
  bottomRunS = runDownS;
  driversEnable(true);
  beginBottom();
  Serial.printf("Start sequence: all the way down (%.0f s) -> up to %.0f mm -> stabilise.\n", bottomRunS, HOME_MM);
}

void command(char c) {
  if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
  switch (c) {
    case 's':
    case ' ':
      stopAll(); driversEnable(false); mode = IDLE; autoPending = false;
      Serial.println(">>> STOPPED (drivers off). Send g (or press the EN button) to start again.");
      break;
    case 'g':
    case 'f': {
      float runS = (c == 'f') ? FULL_BOTTOM_RUN_S : BOTTOM_RUN_S;
      if (!mountOK) { Serial.println("Fix MPU_FWD_AXIS / MPU_LEFT_AXIS / signs in the code first."); break; }
      if (!imuReady) { autoPending = true; bottomRunS = runS;
        Serial.println("No MPU yet - the sequence starts by itself when it is found."); break; }
      startSequence(runS);
      break;
    }
    case '+': RP_MM = clampf(RP_MM * 1.1f, 50.0f, 600.0f); Serial.printf("RP_MM = %.0f (stronger) - write it into the code\n", RP_MM); break;
    case '-': RP_MM = clampf(RP_MM / 1.1f, 50.0f, 600.0f); Serial.printf("RP_MM = %.0f (weaker) - write it into the code\n", RP_MM); break;
    case 'z':
      if (!imuFresh()) { Serial.println("No fresh MPU reading - cannot zero."); break; }
      front0 = fSm; left0 = lSm;
      Serial.printf("Current position = level. To keep it after a restart: LEVEL_FROM_CODE = true, "
                    "LEVEL_PITCH_DEG = %.2f, LEVEL_ROLL_DEG = %.2f\n", front0, left0);
      break;
    case 'p': PITCH_SIGN = -PITCH_SIGN; Serial.printf("PITCH_SIGN = %+.0f (write it into the code)\n", PITCH_SIGN); break;
    case 'r': ROLL_SIGN = -ROLL_SIGN; Serial.printf("ROLL_SIGN = %+.0f (write it into the code)\n", ROLL_SIGN); break;
    case '?': printHelp(); break;
    default: break;
  }
}

void readCommands() {
  static bool lineUsed = false;
  static unsigned long lastCharMs = 0;
  while (Serial.available()) {
    char c = Serial.read();
    unsigned long now = millis();
    if (now - lastCharMs > 100) lineUsed = false;
    lastCharMs = now;
    if (c == '\n' || c == '\r') { lineUsed = false; continue; }
    if (lineUsed) continue;
    lineUsed = true;
    command(c);
  }
}

void setup() {
  digitalWrite(DRV_EN, LOW); pinMode(DRV_EN, OUTPUT); digitalWrite(DRV_EN, LOW);
  for (int i = 0; i < NUM; i++) {
    digitalWrite(UP_PIN[i], LOW); digitalWrite(DOWN_PIN[i], LOW);
    pinMode(UP_PIN[i], OUTPUT); pinMode(DOWN_PIN[i], OUTPUT);
    digitalWrite(UP_PIN[i], LOW); digitalWrite(DOWN_PIN[i], LOW);
  }
  driversOn = false;
  if (STATUS_LED >= 0) pinMode(STATUS_LED, OUTPUT);
  Serial.setTxBufferSize(1024);
  Serial.begin(115200); delay(300);
  watchdogStart(WDT_TIMEOUT_MS);
  Serial.printf("\nHEXAPOD PLATFORM AUTO STABILISER - last reset: %s\n", lastResetText());
  mountOK = mountingValid();
  if (!mountOK) {
    autoPending = false;
    Serial.println("ERROR: MPU_FWD_AXIS / MPU_LEFT_AXIS / signs describe an impossible (mirrored) mounting. "
                   "The legs will not move until this is fixed.");
  }
  float covered = BOTTOM_RUN_S * SPEED_DOWN_MMS, highest = HOME_MM + roomMm();
  Serial.printf("Homing: %.0f s down covers %.0f mm; this program never drives a leg above %.0f mm.%s\n",
                BOTTOM_RUN_S, covered, highest,
                covered < highest * 1.2f ? " WARNING: too little margin - raise BOTTOM_RUN_S." : "");
  imuBegin();
  lastTryMs = millis();
  printHelp();
  if (imuReady && autoPending)
    Serial.printf("Legs start moving in %lu s - main switch (12 V) must be ON.\n", START_DELAY_MS / 1000);
  lastLoopUs = micros();
}

void loop() {
  esp_task_wdt_reset();
  imuService();
  unsigned long nowUs = micros();
  float dt = (nowUs - lastLoopUs) * 1e-6f;
  lastLoopUs = nowUs;
  integrate(dt);
  readCommands();
  switch (mode) {
    case TO_BOTTOM: {
      bool done = true;
      for (int k = 0; k < 3; k++) if (!bottomPair(k)) done = false;
      if (done) {
        bottomReached();
        beginHome();
        Serial.printf("At the bottom. Positions reset to 0. Going up to %.0f mm...\n", HOME_MM);
      }
      break;
    }
    case TO_HOME:
      for (int k = 0; k < 3; k++) servoPair(k);
      if (atTargets()) {
        mode = FOLLOW; correcting = false; tooSteep = false; stepP = stepR = 0;
        Serial.println("At home height. Stabilising ON.");
      }
      break;
    case FOLLOW:
      if (imuFresh()) updateTargets();
      for (int k = 0; k < 3; k++) servoPair(k);
      break;
    default:
      if (anyMoving()) stopAll();
      if (driversOn) driversEnable(false);
      if (autoPending && mountOK && imuReady && millis() - readyMs >= START_DELAY_MS) startSequence(bottomRunS);
      break;
  }
  ledService();
  printStatus();
  delay(2);
}
