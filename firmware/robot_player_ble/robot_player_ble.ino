/*
  SPIDER ROBOT gait player + BLE - ESP32 DevKit or ESP32-S3 DevKit + PCA9685 + 8 x MG90S + 0.96" SSD1306 OLED.

  Libraries (Arduino Library Manager): Adafruit PWM Servo Driver Library, Adafruit SSD1306,
  Adafruit GFX. (Adafruit BusIO is installed with them.) Board: "ESP32 Dev Module" (classic DevKit) or "ESP32S3 Dev Module".

  Wiring
    Classic ESP32: GPIO 21 SDA, GPIO 22 SCL      ESP32-S3: GPIO 8 SDA, GPIO 9 SCL
    3V3 -> PCA9685 VCC + OLED VCC      GND common to everything
    Booster 5 V -> PCA9685 V+ (green terminal) for the servos; booster USB-A -> ESP32 USB (short cable)
    PCA9685 channels:  0 FL hip   1 FL knee   2 FR hip   3 FR knee
                       4 BL hip   5 BL knee   6 BR hip   7 BR knee
  Set every servo to 90 deg with servo_center.ino BEFORE fitting the horns (hip: leg straight out
  sideways, knee: foot straight down), and save trims there - this sketch reads them.

  Control  (BLE version: Bluetooth Low Energy only, no Wi-Fi, no Bluetooth Classic)
    1) Web page  spider_ble_control.html  (Chrome / Edge on PC or Android) -> Connect -> press buttons
    2) Serial Monitor, 115200 baud, New Line - same commands as the buttons: walk back left right hi dance sit nap float pushup bow
            wiggle stretch stand | speed 0.5 | + | - | <ch 0..7> <deg> | status | help | off
  Servos stay limp (no pulses) after power-on until the first command.
*/
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_PWMServoDriver.h>
#define USE_BLE 1    // 1 = Bluetooth LE control, 0 = off (same as the plain robot_player sketch)
#define USE_OLED 1   // 1 = OLED faces, 0 = no display at all (the OLED libraries are not even needed)
#if USE_OLED
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#endif
#if USE_BLE
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "esp_bt.h"
#endif
#include "gaits.h"

#if defined(CONFIG_IDF_TARGET_ESP32S3)
static constexpr uint8_t SDA_PIN = 8, SCL_PIN = 9;      // ESP32-S3 DevKit: SDA GPIO 8, SCL GPIO 9
#else
static constexpr uint8_t SDA_PIN = 21, SCL_PIN = 22;    // classic ESP32 DevKit: SDA GPIO 21, SCL GPIO 22
#endif
static constexpr uint16_t SERVO_US_MIN = 500, SERVO_US_MAX = 2400;    // MG90S 0..180 deg
static constexpr uint16_t FRAME_MS = 1000 / GAIT_HZ;
static constexpr uint32_t BLEND_MS = 400;            // same smooth blend as MovePlayer in spider_sim.py
static constexpr float MAX_DEG_PER_S = 550.0f;       // slew limit per servo (MG90S ~600 deg/s unloaded)
static const char *CH_NAME[SERVO_COUNT] = {"FL hip", "FL knee", "FR hip", "FR knee", "BL hip", "BL knee", "BR hip", "BR knee"};

Adafruit_PWMServoDriver pca(0x40);
#if USE_OLED
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
#endif
Preferences prefs;

struct Gait { const char *name; const uint8_t (*frames)[SERVO_COUNT]; uint16_t count; bool loop; };
#define G(N, T) {N, T, sizeof(T) / sizeof(T[0]), T##_LOOP}
static const Gait GAITS[] = {
  G("stand", GAIT_STAND),
  G("walk", GAIT_WALK), G("back", GAIT_BACK), G("left", GAIT_LEFT), G("right", GAIT_RIGHT),
  G("hi", GAIT_HI), G("dance", GAIT_DANCE), G("sit", GAIT_SIT), G("nap", GAIT_NAP),
  G("float", GAIT_FLOAT), G("pushup", GAIT_PUSHUP), G("bow", GAIT_BOW), G("wiggle", GAIT_WIGGLE),
  G("stretch", GAIT_STRETCH),
};
static constexpr uint8_t GAIT_COUNT = sizeof(GAITS) / sizeof(GAITS[0]);

int8_t trimDeg[SERVO_COUNT] = {0};
float currentDeg[SERVO_COUNT], startDeg[SERVO_COUNT];
uint8_t activeGait = 0;
uint32_t gaitStartMs = 0, lastFrameMs = 0, blendStartMs = 0;
float speedScale = 1.0f;          // full speed (type  speed 0.5  for half speed)
bool blending = false, driving = false, oledReady = false, manualMode = false;
int8_t hipDir = 1, kneeDir = 1;   // +1 / -1: flip a joint type if the real robot moves the wrong way (saved)
String usbLine;
bool bleConnected = false;

// ------------------------------------------------------------------ servo output
void writeServo(uint8_t ch, float deg) {
  int8_t dir = (ch % 2 == 0) ? hipDir : kneeDir;      // even channels = hips, odd = knees
  deg = 90.0f + dir * (deg - 90.0f);
  float d = constrain(deg + trimDeg[ch], 0.0f, 180.0f);
  pca.writeMicroseconds(ch, SERVO_US_MIN + (uint16_t)((SERVO_US_MAX - SERVO_US_MIN) * d / 180.0f + 0.5f));
}
void servosOff() { for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) pca.setPWM(ch, 0, 4096); driving = false; }

void readFrame(const Gait &g, uint16_t f, float out[SERVO_COUNT]) {
  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) out[ch] = pgm_read_byte(&g.frames[f][ch]);
}

void getTarget(uint32_t now, float out[SERVO_COUNT]) {
  const Gait &g = GAITS[activeGait];
  if (!g.frames) { for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) out[ch] = 90; return; }
  float ef = (now - gaitStartMs) * (float)GAIT_HZ / 1000.0f * speedScale;
  uint16_t f = (uint16_t)ef; float frac = ef - f;
  if (g.loop) f %= g.count;
  else if (f >= g.count - 1) { f = g.count - 1; frac = 0; }
  uint16_t nx = f + 1; if (nx >= g.count) nx = g.loop ? 0 : f;
  float a[SERVO_COUNT], b[SERVO_COUNT]; readFrame(g, f, a); readFrame(g, nx, b);
  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) out[ch] = a[ch] + (b[ch] - a[ch]) * frac;
}

// ------------------------------------------------------------------ OLED face (one expression per move)
#if USE_OLED
const char *currentFace = "ready";

static void eyeOpen(int cx, int cy, int r, int px, int py) {          // white eye + pupil (px,py = look direction)
  oled.fillCircle(cx, cy, r, SSD1306_WHITE);
  oled.fillCircle(cx + px, cy + py, r / 3 + 1, SSD1306_BLACK);
}
static void eyeHappy(int cx, int cy) {                                // ^  arc
  for (int d = 0; d < 3; ++d) { oled.drawLine(cx - 13, cy + 5 + d, cx, cy - 7 + d, SSD1306_WHITE); oled.drawLine(cx, cy - 7 + d, cx + 13, cy + 5 + d, SSD1306_WHITE); }
}
static void eyeLine(int cx, int cy) {                                 // closed eye
  oled.fillRect(cx - 13, cy - 1, 27, 3, SSD1306_WHITE);
}
static void eyeSquint(int cx, int cy, bool left) {                    // > or <
  int s = left ? 1 : -1;
  for (int d = 0; d < 3; ++d) { oled.drawLine(cx - s * 10, cy - 8 + d, cx + s * 8, cy + d, SSD1306_WHITE); oled.drawLine(cx + s * 8, cy + d, cx - s * 10, cy + 8 + d, SSD1306_WHITE); }
}
static void eyeSleepy(int cx, int cy) {                               // half-closed eye
  oled.fillCircle(cx, cy, 9, SSD1306_WHITE); oled.fillRect(cx - 10, cy - 10, 21, 11, SSD1306_BLACK);
  oled.fillCircle(cx, cy + 2, 3, SSD1306_BLACK);
}
static void mouthSmile(bool wide) {
  int w = wide ? 22 : 14;
  oled.drawLine(64 - w, 46, 64 - w + 7, 53, SSD1306_WHITE); oled.drawLine(64 - w + 7, 53, 64 + w - 7, 53, SSD1306_WHITE); oled.drawLine(64 + w - 7, 53, 64 + w, 46, SSD1306_WHITE);
  if (wide) oled.fillRect(64 - w + 8, 47, 2 * w - 15, 6, SSD1306_WHITE);   // open happy mouth
}
static void mouthFlat()  { oled.fillRect(54, 49, 20, 2, SSD1306_WHITE); }
static void mouthO()     { oled.drawCircle(64, 50, 4, SSD1306_WHITE); }
static void mouthZig()   { for (int x = 48; x < 80; x += 8) { oled.drawLine(x, 52, x + 4, 47, SSD1306_WHITE); oled.drawLine(x + 4, 47, x + 8, 52, SSD1306_WHITE); } }
static void mouthGrit()  { oled.drawRoundRect(52, 46, 24, 8, 2, SSD1306_WHITE); for (int x = 58; x < 76; x += 6) oled.drawLine(x, 46, x, 53, SSD1306_WHITE); }
static void brows(bool angry) {                                       // angry = slanted inwards
  if (angry) { oled.drawLine(26, 10, 50, 16, SSD1306_WHITE); oled.drawLine(78, 16, 102, 10, SSD1306_WHITE); }
  else       { oled.drawLine(28, 12, 52, 12, SSD1306_WHITE); oled.drawLine(76, 12, 100, 12, SSD1306_WHITE); }
}
static void note(int x, int y) { oled.fillCircle(x, y + 8, 3, SSD1306_WHITE); oled.drawLine(x + 3, y + 8, x + 3, y, SSD1306_WHITE); oled.drawLine(x + 3, y, x + 8, y + 3, SSD1306_WHITE); }

void drawFaceB(const char *move, bool blink) {
  currentFace = move;
  if (!oledReady) return;
  oled.clearDisplay(); oled.setTextColor(SSD1306_WHITE); oled.setTextSize(1);
  const int L = 40, R = 88, Y = 28;
  auto is = [&](const char *n) { return !strcmp(move, n); };

  if (is("ready") || is("stand")) {
    if (blink) { eyeLine(L, Y); eyeLine(R, Y); } else { eyeOpen(L, Y, 10, 0, 0); eyeOpen(R, Y, 10, 0, 0); }
    mouthSmile(false);
  } else if (is("walk")) {
    eyeOpen(L, Y, 8, 0, -3); eyeOpen(R, Y, 8, 0, -3); mouthFlat(); brows(false);
  } else if (is("back")) {
    eyeOpen(L, Y, 8, 0, 3); eyeOpen(R, Y, 8, 0, 3); mouthO();
  } else if (is("left")) {
    eyeOpen(L, Y, 8, -4, 0); eyeOpen(R, Y, 8, -4, 0); mouthFlat(); brows(false);
  } else if (is("right")) {
    eyeOpen(L, Y, 8, 4, 0); eyeOpen(R, Y, 8, 4, 0); mouthFlat(); brows(false);
  } else if (is("hi")) {
    eyeHappy(L, Y + 2); eyeHappy(R, Y + 2); mouthSmile(true);
    oled.setTextSize(2); oled.setCursor(96, 40); oled.print("hi!"); oled.setTextSize(1);
  } else if (is("dance")) {
    eyeHappy(L, Y + 2); eyeHappy(R, Y + 2); mouthSmile(true); note(8, 20); note(108, 14);
  } else if (is("sit")) {
    eyeSleepy(L, Y); eyeSleepy(R, Y); mouthFlat();
  } else if (is("nap") || is("off")) {
    eyeLine(L, Y); eyeLine(R, Y);
    oled.setTextSize(2); oled.setCursor(96, 6); oled.print("z"); oled.setTextSize(1); oled.setCursor(110, 2); oled.print("z");
    oled.drawLine(56, 50, 72, 50, SSD1306_WHITE);
  } else if (is("float")) {
    eyeOpen(L, Y, 10, 0, -4); eyeOpen(R, Y, 10, 0, -4); mouthO();
    oled.drawCircle(14, 40, 3, SSD1306_WHITE); oled.drawCircle(114, 20, 4, SSD1306_WHITE); oled.drawCircle(20, 14, 2, SSD1306_WHITE);
  } else if (is("pushup")) {
    eyeOpen(L, Y + 2, 8, 0, 0); eyeOpen(R, Y + 2, 8, 0, 0); brows(true); mouthGrit();
  } else if (is("bow")) {
    for (int d = 0; d < 3; ++d) { oled.drawLine(L - 12, Y - 2 + d, L, Y + 6 + d, SSD1306_WHITE); oled.drawLine(L, Y + 6 + d, L + 12, Y - 2 + d, SSD1306_WHITE);
                                  oled.drawLine(R - 12, Y - 2 + d, R, Y + 6 + d, SSD1306_WHITE); oled.drawLine(R, Y + 6 + d, R + 12, Y - 2 + d, SSD1306_WHITE); }
    mouthSmile(false);
  } else if (is("wiggle")) {
    eyeOpen(L, Y, 10, 3, 0); eyeOpen(R, Y, 10, -3, 0); mouthZig();
  } else if (is("stretch")) {
    eyeSquint(L, Y, true); eyeSquint(R, Y, false); mouthO();
  } else {                                                            // manual or unknown
    eyeOpen(L, Y, 9, 0, 0); eyeOpen(R, Y, 9, 0, 0); mouthFlat();
  }
  oled.setCursor(0, 57); oled.print(move); oled.setCursor(84, 57); oled.print("speed x"); oled.print(speedScale, 1);
  if (bleConnected) { oled.setCursor(0, 0); oled.print("BLE"); }
  oled.display();
}
void drawFace(const char *move) { drawFaceB(move, false); }
#else
const char *currentFace = "ready";
void drawFace(const char *) {}
void drawFaceB(const char *, bool) {}
#endif

// ------------------------------------------------------------------ commands
void selectGait(uint8_t i) {
  uint32_t now = millis();
  manualMode = false;
  if (!driving) {                                    // first command after power-on: assume 90 deg
    for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) currentDeg[ch] = 90;
    driving = true;
  }
  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) startDeg[ch] = currentDeg[ch];
  activeGait = i; gaitStartMs = blendStartMs = now; lastFrameMs = now - FRAME_MS; blending = true;
  Serial.printf("Move: %s (speed x%.2f)\n", GAITS[i].name, speedScale);
  drawFace(GAITS[i].name);
}

bool gaitByName(const String &s) {
  for (uint8_t i = 0; i < GAIT_COUNT; ++i) if (s == GAITS[i].name) { selectGait(i); return true; }
  if (s == "stop") { selectGait(0); return true; }
  return false;
}

String status() {
  String s = "{\"move\":\"" + String(GAITS[activeGait].name) + "\",\"speed\":" + String(speedScale, 2) +
             ",\"driving\":" + (driving ? "true" : "false") + ",\"trims\":[";
  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) s += String(trimDeg[ch]) + (ch < SERVO_COUNT - 1 ? "," : "]}");
  return s;
}

String handleLine(String line) {
  line.trim(); line.toLowerCase();
  if (!line.length()) return "";
  if (gaitByName(line)) return "ok " + line;
  if (line == "+") { speedScale = min(speedScale * 1.2f, 1.5f); drawFace(GAITS[activeGait].name); return "speed " + String(speedScale, 2); }
  if (line == "-") { speedScale = max(speedScale / 1.2f, 0.25f); drawFace(GAITS[activeGait].name); return "speed " + String(speedScale, 2); }
  if (line.startsWith("speed ")) {
    float v = line.substring(6).toFloat();
    if (v < 0.25f || v > 1.5f) return "speed must be 0.25 .. 1.5";
    speedScale = v; drawFace(GAITS[activeGait].name); return "speed " + String(speedScale, 2);
  }
  if (line == "flip hips" || line == "flip knees") {
    if (line == "flip hips") hipDir = -hipDir; else kneeDir = -kneeDir;
    prefs.begin("spider", false); prefs.putInt("hipdir", hipDir); prefs.putInt("kneedir", kneeDir); prefs.end();
    return String("saved: hips ") + (hipDir > 0 ? "normal" : "flipped") + ", knees " + (kneeDir > 0 ? "normal" : "flipped");
  }
  if (line == "off") { servosOff(); drawFace("off"); return "servos off (limp)"; }
  if (line == "status" || line == "s") return status();
  if (line == "help" || line == "?")
    return "moves: walk back left right hi dance sit nap float pushup bow wiggle stretch stand | speed 0.5 | + | - | <ch 0-7> <deg> | off | status | flip hips | flip knees";
  int ch, deg; char extra;
  if (sscanf(line.c_str(), "%d %d %c", &ch, &deg, &extra) == 2 && ch >= 0 && ch < SERVO_COUNT && deg >= 0 && deg <= 180) {
    activeGait = 0; blending = false; driving = true; manualMode = true; currentDeg[ch] = deg; writeServo(ch, deg);
    drawFace("manual"); return "ch " + String(ch) + " (" + CH_NAME[ch] + ") -> " + String(deg);
  }
  return "unknown command - type help";
}

void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') { if (usbLine.length()) { Serial.println(handleLine(usbLine)); usbLine = ""; } }
    else if (usbLine.length() < 40) usbLine += c;
  }
}

// ------------------------------------------------------------------ Bluetooth LE (Nordic UART service)
#if USE_BLE
#define BLE_NAME    "SpiderBot"
#define UART_SVC    "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define UART_RX     "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // phone -> robot (write)
#define UART_TX     "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // robot -> phone (notify)
BLEServer *bleServer = nullptr;
BLECharacteristic *bleTx = nullptr;
char bleCmd[48]; volatile bool blePending = false;           // callbacks run in another task: hand over, never touch I2C there

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) {
    auto v = c->getValue(); const char *p = v.c_str();
    size_t n = strlen(p); if (n == 0 || n >= sizeof(bleCmd)) return;
    memcpy(bleCmd, p, n + 1); blePending = true;             // latest command wins
  }
};
class SrvCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) { bleConnected = true; }
  void onDisconnect(BLEServer *) { bleConnected = false; BLEDevice::startAdvertising(); }
};
void bleSend(const String &s) {                              // notify in 20-byte pieces, line ends with \n
  if (!bleConnected || !bleTx) return;
  String m = s + "\n";
  for (size_t i = 0; i < m.length(); i += 20) { bleTx->setValue((uint8_t *)m.c_str() + i, min((size_t)20, m.length() - i)); bleTx->notify(); delay(8); }
}
void bleBegin() {
#if defined(CONFIG_IDF_TARGET_ESP32)
  esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);     // no Bluetooth Classic: frees ~30 KB RAM
#endif
  BLEDevice::init(BLE_NAME);
  BLEDevice::setPower(ESP_PWR_LVL_N12);                      // -12 dBm: a few metres, smallest current peaks (use ESP_PWR_LVL_N0 for more range)
  BLEDevice::setPower(ESP_PWR_LVL_N12, ESP_BLE_PWR_TYPE_ADV);
  bleServer = BLEDevice::createServer(); bleServer->setCallbacks(new SrvCallbacks());
  BLEService *svc = bleServer->createService(UART_SVC);
  bleTx = svc->createCharacteristic(UART_TX, BLECharacteristic::PROPERTY_NOTIFY); bleTx->addDescriptor(new BLE2902());
  BLECharacteristic *rx = svc->createCharacteristic(UART_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCallbacks());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising(); adv->addServiceUUID(UART_SVC); adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("BLE ready: advertising as " BLE_NAME);
}
void blePoll() {
  static bool lastConn = false;
  if (bleConnected != lastConn) { lastConn = bleConnected; drawFace(currentFace); }   // show / hide the BLE tag on the OLED
  if (!blePending) return;
  String line = String(bleCmd); blePending = false;
  String r = handleLine(line);
  Serial.println("BLE> " + line + "  ->  " + r);
  bleSend(r);
}
#else
void bleBegin() {}
void blePoll() {}
#endif

// ------------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(115200); delay(300);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
#if USE_OLED
  oledReady = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);   // OLED first, so it can show what we are waiting for
  if (!oledReady) Serial.println("OLED not found at 0x3C - check SDA/SCL/VCC/GND of the OLED.");
#endif
  for (uint8_t tries = 0;; ++tries) {                  // wait for the PCA9685 (servo power may come on later)
    Wire.beginTransmission(0x40);
    if (Wire.endTransmission() == 0) break;
#if USE_OLED
    if (oledReady && tries % 5 == 0) {
      oled.clearDisplay(); oled.setTextColor(SSD1306_WHITE); oled.setTextSize(1);
      oled.setCursor(0, 8); oled.print("Waiting for PCA9685");
      oled.setCursor(0, 24); oled.printf("SDA %u  SCL %u", SDA_PIN, SCL_PIN);
      oled.setCursor(0, 40); oled.print("check wires / VCC / GND");
      oled.display();
    }
#endif
    if (tries % 5 == 0) Serial.printf("Waiting for PCA9685 at 0x40 - check SDA %u, SCL %u, VCC, GND ...\n", SDA_PIN, SCL_PIN);
    delay(400);
  }
  pca.begin(); pca.setOscillatorFrequency(27000000); pca.setPWMFreq(50); delay(10);
  servosOff();
  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) currentDeg[ch] = startDeg[ch] = 90;

  prefs.begin("spider", true);
  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) { char k[8]; snprintf(k, sizeof k, "trim%u", ch); trimDeg[ch] = (int8_t)prefs.getInt(k, 0); }
  hipDir = prefs.getInt("hipdir", 1) < 0 ? -1 : 1; kneeDir = prefs.getInt("kneedir", 1) < 0 ? -1 : 1;
  prefs.end();

  drawFace("ready");
  Serial.println("Servos are limp until the first command. Type help.");
  delay(1000);                                         // let the supply settle before the radio starts
  bleBegin();                                          // last: servos are already safe (limp) when the radio starts
}

void loop() {
  pollSerial();
  blePoll();
  static uint32_t nextBlink = 3000;
  if (oledReady && (!strcmp(currentFace, "ready") || (!blending && !manualMode && !strcmp(currentFace, "stand"))) && millis() > nextBlink) {
    drawFaceB(currentFace, true); delay(120); drawFaceB(currentFace, false);
    nextBlink = millis() + 2500 + (esp_random() % 3500);
  }
  uint32_t now = millis();
  if (!driving || manualMode || now - lastFrameMs < FRAME_MS) return;
  float dtS = (now - lastFrameMs) / 1000.0f;
  lastFrameMs = now;

  float target[SERVO_COUNT];
  getTarget(now, target);
  if (blending) {
    float t = constrain((now - blendStartMs) / (float)BLEND_MS, 0.0f, 1.0f);
    float k = 0.5f - 0.5f * cosf(PI * t);
    for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) target[ch] = startDeg[ch] + (target[ch] - startDeg[ch]) * k;
    if (t >= 1.0f) blending = false;
  }
  float maxStep = MAX_DEG_PER_S * dtS;                 // slew limit, like speed_max in the sim PID
  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) {
    currentDeg[ch] += constrain(target[ch] - currentDeg[ch], -maxStep, maxStep);
    writeServo(ch, currentDeg[ch]);
  }
}
