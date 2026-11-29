#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define CORE3 1
  #include "soc/gpio_reg.h"
  #include "soc/soc.h"
#else
  #define CORE3 0
#endif

const char* BLE_NAME = "HEXAPOD-CAR";
#define NUS_SERVICE "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_TX      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

const int L_EN = 4, L_FWD = 19, L_REV = 18;
const int R_EN = 27, R_FWD = 25, R_REV = 26;

const float TURN_GAIN = 0.70f;
const float CURVE_STEER = 0.50f;
const float SPEEDS[3] = {0.40f, 0.70f, 1.00f};
const float MAX_SPEED = 1.00f;
const float MIN_DUTY = 0.10f;
const float ACCEL_PER_S = 1.5f;
const float DECEL_PER_S = 3.0f;
const unsigned long REVERSE_PAUSE_MS = 150;
const float LEFT_GAIN = 1.00f;
const float RIGHT_GAIN = 1.00f;
const bool LEFT_REVERSED = false;
const bool RIGHT_REVERSED = false;
const unsigned long CMD_TIMEOUT_MS = 350;
const unsigned long LOOP_STUCK_MS = 10000;
const uint32_t WDT_TIMEOUT_MS = 1000;
const unsigned long MOTOR_PERIOD_MS = 10;
const uint32_t PWM_FREQ = 5000;
const uint8_t PWM_BITS = 10;
const uint32_t PWM_MAX = (1UL << PWM_BITS) - 1;

struct Side {
  const char* name;
  int en, fwd, rev;
  int chF, chR;
  bool reversed;
  float out;
  int lastDir;
  uint32_t zeroMs;
  uint32_t dutyF, dutyR;
};
Side sideL = {"LEFT", L_EN, L_FWD, L_REV, 0, 1, LEFT_REVERSED, 0.0f, 0, 0, UINT32_MAX, UINT32_MAX};
Side sideR = {"RIGHT", R_EN, R_FWD, R_REV, 2, 3, RIGHT_REVERSED, 0.0f, 0, 0, UINT32_MAX, UINT32_MAX};

struct Cmd {
  float l, r;
  uint32_t untilMs;
  bool neutral;
  bool force;
};
portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;
Cmd cmd = {0.0f, 0.0f, 0, true, false};

enum { CS_WAIT, CS_READY, CS_DRIVE, CS_CENTER, CS_NO_SIGNAL, CS_ESTOP };
volatile bool estop = false;
volatile int state = CS_WAIT;
volatile float shownL = 0, shownR = 0;
volatile uint32_t loopAliveMs = 0;
volatile bool loopRunning = false;
bool pwmOK = true;

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

const char* stateText(int s) {
  switch (s) {
    case CS_READY: return "READY";
    case CS_DRIVE: return "DRIVING";
    case CS_CENTER: return "RELEASE ALL BUTTONS";
    case CS_NO_SIGNAL: return "NO SIGNAL - STOPPED";
    case CS_ESTOP: return "E-STOP";
    default: return "WAITING FOR PHONE";
  }
}

void setCmd(float l, float r, uint32_t holdMs, bool neutral, bool force) {
  uint32_t until = millis() + holdMs;
  if (until == 0) until = 1;
  portENTER_CRITICAL(&cmdMux);
  cmd.l = l; cmd.r = r; cmd.untilMs = until; cmd.neutral = neutral; cmd.force = force;
  portEXIT_CRITICAL(&cmdMux);
}

Cmd getCmd() {
  portENTER_CRITICAL(&cmdMux);
  Cmd c = cmd;
  portEXIT_CRITICAL(&cmdMux);
  return c;
}

void mixArcade(float t, float s, float v, float& l, float& r) {
  l = t + TURN_GAIN * s;
  r = t - TURN_GAIN * s;
  float m = fmaxf(1.0f, fmaxf(fabsf(l), fabsf(r)));
  float k = v * MAX_SPEED / m;
  l *= k * LEFT_GAIN;
  r *= k * RIGHT_GAIN;
}

#if CORE3
extern "C" void esp_task_wdt_isr_user_handler(void);
extern "C" void esp_task_wdt_isr_user_handler(void) {
  REG_WRITE(GPIO_OUT_W1TC_REG, (1UL << L_EN) | (1UL << R_EN));
}
#endif

void watchdogConfigure(uint32_t ms) {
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
}

bool pwmAttach(int pin, int ch) {
#if CORE3
  if (!ledcAttach(pin, PWM_FREQ, PWM_BITS)) return false;
  ledcWrite(pin, 0);
  return true;
#else
  if (ledcSetup(ch, PWM_FREQ, PWM_BITS) <= 0) return false;
  ledcAttachPin(pin, ch);
  ledcWrite(ch, 0);
  return true;
#endif
}

void pwmWrite(int pin, int ch, uint32_t duty) {
#if CORE3
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

void applySide(Side& sd) {
  float o = sd.reversed ? -sd.out : sd.out;
  float mag = fabsf(o);
  uint32_t duty = 0;
  if (mag > 0.0005f) duty = (uint32_t)lroundf((MIN_DUTY + (1.0f - MIN_DUTY) * clampf(mag, 0.0f, 1.0f)) * PWM_MAX);
  if (duty > PWM_MAX) duty = PWM_MAX;
  uint32_t dF = (o > 0) ? duty : 0;
  uint32_t dR = (o < 0) ? duty : 0;
  if (dF == 0 && sd.dutyF != 0) { pwmWrite(sd.fwd, sd.chF, 0); sd.dutyF = 0; }
  if (dR == 0 && sd.dutyR != 0) { pwmWrite(sd.rev, sd.chR, 0); sd.dutyR = 0; }
  if (dF != sd.dutyF) { pwmWrite(sd.fwd, sd.chF, dF); sd.dutyF = dF; }
  if (dR != sd.dutyR) { pwmWrite(sd.rev, sd.chR, dR); sd.dutyR = dR; }
}

void rampSide(Side& sd, float target, float dt, uint32_t now) {
  float o = sd.out;
  if (o != 0.0f && target != 0.0f && ((o > 0) != (target > 0))) target = 0.0f;
  if (o == 0.0f && target != 0.0f) {
    int dir = target > 0 ? 1 : -1;
    if (dir != sd.lastDir && now - sd.zeroMs < REVERSE_PAUSE_MS) target = 0.0f;
  }
  float rate = (fabsf(target) > fabsf(o)) ? ACCEL_PER_S : DECEL_PER_S;
  float step = rate * dt;
  if (target > o) o = fminf(o + step, target);
  else o = fmaxf(o - step, target);
  if (fabsf(o) < 1e-4f) o = 0.0f;
  if (o != 0.0f) sd.lastDir = o > 0 ? 1 : -1;
  if (o == 0.0f && sd.out != 0.0f) sd.zeroMs = now;
  sd.out = o;
}

void zeroNow(Side& sd, uint32_t now) {
  if (sd.out != 0.0f) sd.zeroMs = now;
  sd.out = 0.0f;
}

void allOff() {
  digitalWrite(L_EN, LOW); digitalWrite(R_EN, LOW);
  sideL.out = sideR.out = 0.0f; applySide(sideL); applySide(sideR);
}

bool needNeutral = true;
uint32_t motorLastUs = 0;

void motorStep() {
  uint32_t nowUs = micros();
  float dt = (nowUs - motorLastUs) * 1e-6f;
  motorLastUs = nowUs;
  if (dt > 0.05f) dt = 0.05f;
  uint32_t now = millis();
  Cmd c = getCmd();
  bool fresh = c.untilMs != 0 && (int32_t)(c.untilMs - now) > 0;
  float tl = 0.0f, tr = 0.0f;
  int st;
  if (estop) { st = CS_ESTOP; needNeutral = true; }
  else if (!fresh) { st = (c.untilMs == 0) ? CS_WAIT : CS_NO_SIGNAL; needNeutral = true; }
  else if (needNeutral && !c.neutral && !c.force) { st = CS_CENTER; }
  else {
    needNeutral = false;
    tl = c.l; tr = c.r;
    st = (tl != 0.0f || tr != 0.0f) ? CS_DRIVE : CS_READY;
  }
  if (estop) { zeroNow(sideL, now); zeroNow(sideR, now); }
  else { rampSide(sideL, tl, dt, now); rampSide(sideR, tr, dt, now); }
  applySide(sideL);
  applySide(sideR);
  shownL = sideL.out; shownR = sideR.out; state = st;
  if (loopRunning && now - loopAliveMs > LOOP_STUCK_MS) {
    allOff();
    Serial.println("Main loop froze - restarting.");
    Serial.flush();
    esp_restart();
  }
}

void motorTask(void*) {
  esp_task_wdt_add(NULL);
  motorLastUs = micros();
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(MOTOR_PERIOD_MS));
    esp_task_wdt_reset();
    motorStep();
  }
}

volatile uint8_t pad = 0;
volatile int speedIdx = 0;
volatile bool bleConnected = false;
volatile bool stopPressed = false, goPressed = false;
BLEServer* bleServer = nullptr;
BLECharacteristic* txChar = nullptr;

int parsePacket(const uint8_t* b, int n) {
  if (b[0] != '!') return -1;
  if (n < 2) return 0;
  if (b[1] != 'B') return -1;
  if (n < 5) return 0;
  uint8_t sum = 0;
  for (int i = 0; i < 4; i++) sum += b[i];
  if ((uint8_t)~sum != b[4]) return -1;
  int btn = b[2] - '1';
  if (btn < 0 || btn > 7 || (b[3] != '0' && b[3] != '1')) return -1;
  bool down = b[3] == '1';
  if (down) pad |= (1 << btn); else pad &= ~(1 << btn);
  if (down && btn <= 2) { speedIdx = btn; goPressed = true; }
  if (down && btn == 3) stopPressed = true;
  return 5;
}

void handleBytes(const uint8_t* b, int n) {
  int i = 0;
  while (i < n) {
    int used = parsePacket(b + i, n - i);
    if (used == 0) break;
    i += used > 0 ? used : 1;
  }
}

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    auto v = c->getValue();
    uint8_t buf[64];
    int n = (int)v.length();
    if (n > 64) n = 64;
    for (int i = 0; i < n; i++) buf[i] = (uint8_t)v[i];
    handleBytes(buf, n);
  }
};

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { pad = 0; bleConnected = true; }
  void onDisconnect(BLEServer*) override {
    pad = 0; bleConnected = false;
    BLEDevice::startAdvertising();
  }
};

void bleSend(const char* text) {
  if (!bleConnected || !txChar) return;
  txChar->setValue((uint8_t*)text, strlen(text));
  txChar->notify();
}

void bleStart() {
  BLEDevice::init(BLE_NAME);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());
  BLEService* svc = bleServer->createService(NUS_SERVICE);
  txChar = svc->createCharacteristic(NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());
  BLECharacteristic* rx = svc->createCharacteristic(NUS_RX, BLECharacteristic::PROPERTY_WRITE |
                                                    BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCallbacks());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.printf("Bluetooth \"%s\" ready - open Bluefruit Connect on the phone.\n", BLE_NAME);
}

void padToCommand() {
  if (!bleConnected) return;
  uint8_t p = pad;
  bool up = p & (1 << 4), dn = p & (1 << 5), lf = p & (1 << 6), rt = p & (1 << 7);
  float t = (up && !dn) ? 1.0f : (dn && !up) ? -1.0f : 0.0f;
  float s = (rt && !lf) ? 1.0f : (lf && !rt) ? -1.0f : 0.0f;
  if (t != 0.0f) s *= CURVE_STEER;
  float l, r;
  mixArcade(t, s, SPEEDS[speedIdx], l, r);
  setCmd(l, r, CMD_TIMEOUT_MS, t == 0.0f && s == 0.0f, false);
}

void printHelp() {
  Serial.println("\nBench tests - WHEELS OFF THE GROUND:");
  Serial.println("w / s = forward / reverse 1 s | a / d = curve left / right 1.5 s | q / e = spin left / right 0.6 s");
  Serial.println("1 / 2 = left side only / right side only 1 s | x or space = STOP (latched) | g = release STOP | ? = help");
  Serial.printf("TURN_GAIN %.2f | MIN_DUTY %.2f | PWM %lu Hz\n", TURN_GAIN, MIN_DUTY, (unsigned long)PWM_FREQ);
}

void benchMix(float t, float s, uint32_t ms, const char* what) {
  if (estop) { Serial.println("STOP is latched - send g first."); return; }
  float l, r;
  mixArcade(t, s, 1.0f, l, r);
  setCmd(l, r, ms, false, true);
  Serial.printf("TEST %s: left %+.0f %%, right %+.0f %% for %lu ms\n", what, l * 100, r * 100, (unsigned long)ms);
}

void benchSide(float l, float r, const char* what) {
  if (estop) { Serial.println("STOP is latched - send g first."); return; }
  setCmd(l, r, 1000, false, true);
  Serial.printf("TEST %s: left %+.0f %%, right %+.0f %% for 1000 ms\n", what, l * 100, r * 100);
}

void command(char c) {
  if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
  switch (c) {
    case 'w': benchMix( 0.4f,  0.0f, 1000, "forward"); break;
    case 's': benchMix(-0.4f,  0.0f, 1000, "reverse"); break;
    case 'a': benchMix( 0.4f, -0.5f, 1500, "curve left"); break;
    case 'd': benchMix( 0.4f,  0.5f, 1500, "curve right"); break;
    case 'q': benchMix( 0.0f, -0.6f,  600, "spin left"); break;
    case 'e': benchMix( 0.0f,  0.6f,  600, "spin right"); break;
    case '1': benchSide(0.3f, 0.0f, "LEFT side only (both left wheels must turn FORWARD)"); break;
    case '2': benchSide(0.0f, 0.3f, "RIGHT side only (both right wheels must turn FORWARD)"); break;
    case 'x':
    case ' ': estop = true; setCmd(0, 0, 0, true, false); Serial.println(">>> STOP (latched). g = release."); break;
    case 'g': estop = false; Serial.println("STOP released."); break;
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

void printStatus() {
  static unsigned long last = 0;
  if (millis() - last < 1000) return;
  last = millis();
  Cmd c = getCmd();
  Serial.printf("%-20s | wanted L %+4.0f%% R %+4.0f%% | output L %+4.0f%% R %+4.0f%% | phone %s | speed %.0f%%\n",
                stateText(state), c.l * 100, c.r * 100, shownL * 100, shownR * 100,
                bleConnected ? "connected" : "-", SPEEDS[speedIdx] * 100);
}

void reportToPhone() {
  static int lastState = -1;
  static int lastSpeed = -1;
  if (state == lastState && speedIdx == lastSpeed) return;
  lastState = state; lastSpeed = speedIdx;
  char buf[48];
  snprintf(buf, sizeof buf, "%s, speed %d%%\n", stateText(state), (int)lroundf(SPEEDS[speedIdx] * 100));
  bleSend(buf);
}

void setup() {
  digitalWrite(L_EN, LOW); pinMode(L_EN, OUTPUT); digitalWrite(L_EN, LOW);
  digitalWrite(R_EN, LOW); pinMode(R_EN, OUTPUT); digitalWrite(R_EN, LOW);
  const int ins[4] = {L_FWD, L_REV, R_FWD, R_REV};
  for (int i = 0; i < 4; i++) { pinMode(ins[i], OUTPUT); digitalWrite(ins[i], LOW); }
  Serial.begin(115200);
  delay(200);
  Serial.printf("\nHEXAPOD CAR (Bluetooth) - last reset: %s\n", lastResetText());
  pwmOK = pwmAttach(sideL.fwd, sideL.chF) && pwmAttach(sideL.rev, sideL.chR) &&
          pwmAttach(sideR.fwd, sideR.chF) && pwmAttach(sideR.rev, sideR.chR);
  if (pwmOK) { sideL.dutyF = sideL.dutyR = sideR.dutyF = sideR.dutyR = 0; }
  else Serial.println("ERROR: PWM setup failed - drivers stay OFF.");
  watchdogConfigure(WDT_TIMEOUT_MS);
  bleStart();
  loopAliveMs = millis();
  xTaskCreatePinnedToCore(motorTask, "motor", 4096, nullptr, 3, nullptr, ARDUINO_RUNNING_CORE);
  if (pwmOK) { digitalWrite(L_EN, HIGH); digitalWrite(R_EN, HIGH); }
  printHelp();
}

void loop() {
  static unsigned long lastCmd = 0;
  loopAliveMs = millis();
  loopRunning = true;
  if (stopPressed) { stopPressed = false; estop = true; setCmd(0, 0, 0, true, false); }
  if (goPressed) { goPressed = false; estop = false; }
  if (millis() - lastCmd >= 50) { lastCmd = millis(); padToCommand(); }
  readCommands();
  reportToPhone();
  printStatus();
  delay(5);
}
