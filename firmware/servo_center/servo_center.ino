/*
  SPIDER ROBOT - servo centring, direction check and trim (run this BEFORE robot_player)
  ESP32 DevKit -> PCA9685 -> 8 x MG90S

  Wiring: ESP32 21 -> SDA, 22 -> SCL, 3V3 -> VCC, GND -> GND, booster 5 V -> PCA9685 V+ terminal.
  Channels: 0 FL hip  1 FL knee  2 FR hip  3 FR knee  4 BL hip  5 BL knee  6 BR hip  7 BR knee

  Serial Monitor, 115200 baud, line ending "Newline".
  On power-up every servo goes to 90 deg.  Fit the horns NOW, while it holds 90:
      hip  horn -> femur pointing straight out sideways (90 deg to the body side)
      knee horn -> foot hanging straight down
  Commands
    c              centre all (90 + trim)
    t              direction test: every joint moves its "+" way by 20 deg and back
                     hip  + = foot swings FORWARD        knee + = toe swings OUT and UP
    fr fl br bl    test one leg (hip then knee)
    3 110          set channel 3 to 110 deg
    trim 2 -4      nudge channel 2 by -4 deg (until the leg is exactly straight)
    p              print trims          s  save trims to flash          r  reset trims
  If a joint moves the wrong way in the "t" test, flip its sign in SIGN[] below AND in
  SERVO_SIGN in spider_sim.py, then re-run  uv run spider_sim.py --export-arduino.
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>

Adafruit_PWMServoDriver pca(0x40);
Preferences prefs;
const int SDA_PIN = 21, SCL_PIN = 22, NUM = 8;
const char *NAME[NUM] = {"FL hip", "FL knee", "FR hip", "FR knee", "BL hip", "BL knee", "BR hip", "BR knee"};
// +1: bigger servo angle = the sim's + direction (same as SERVO_SIGN in spider_sim.py)
const int SIGN[NUM] = {-1, +1, +1, -1, -1, -1, +1, +1};
const int US_MIN = 500, US_MAX = 2400;
int trim[NUM] = {0};
float pos[NUM];

void writeServo(int ch, float deg) {
  float d = constrain(deg + trim[ch], 0, 180);
  pca.writeMicroseconds(ch, US_MIN + (int)((US_MAX - US_MIN) * d / 180.0f + 0.5f));
}
void moveTo(int ch, float target) {                      // ~65 deg/s so nothing snaps
  target = constrain(target, 0, 180);
  while (fabsf(pos[ch] - target) > 0.5f) { pos[ch] += (target > pos[ch]) ? 1 : -1; writeServo(ch, pos[ch]); delay(15); }
  pos[ch] = target; writeServo(ch, target);
}
void centreAll() { for (int ch = 0; ch < NUM; ++ch) moveTo(ch, 90); Serial.println("all at 90 (+trim)"); }
void testJoint(int ch) {
  Serial.printf("%s (ch %d): + direction 20 deg ... ", NAME[ch], ch);
  moveTo(ch, 90 + SIGN[ch] * 20); delay(400); moveTo(ch, 90); delay(200);
  Serial.println(ch % 2 == 0 ? "did the foot swing FORWARD?" : "did the toe swing OUT and UP?");
}
void testLeg(int leg) { testJoint(leg * 2); testJoint(leg * 2 + 1); }
void printTrims() { Serial.print("trims:"); for (int ch = 0; ch < NUM; ++ch) Serial.printf(" %s=%d", NAME[ch], trim[ch]); Serial.println(); }

void setup() {
  Serial.begin(115200); delay(300);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() != 0) { Serial.println("PCA9685 not found at 0x40"); while (true) delay(1000); }
  pca.begin(); pca.setOscillatorFrequency(27000000); pca.setPWMFreq(50); delay(10);
  prefs.begin("spider", true);
  for (int ch = 0; ch < NUM; ++ch) { char k[8]; snprintf(k, sizeof k, "trim%d", ch); trim[ch] = prefs.getInt(k, 0); }
  prefs.end();
  for (int ch = 0; ch < NUM; ++ch) { pos[ch] = 90; writeServo(ch, 90); delay(150); }   // one at a time: less current spike
  Serial.println("All 8 servos at 90 deg. Fit the horns now (hip: leg out sideways, knee: foot straight down).");
  printTrims();
  Serial.println("Commands: c | t | fr fl br bl | <ch> <deg> | trim <ch> <+-deg> | p | s | r");
}

void loop() {
  if (!Serial.available()) return;
  String l = Serial.readStringUntil('\n'); l.trim(); l.toLowerCase();
  int a, b;
  if (l == "c") centreAll();
  else if (l == "t") { for (int leg = 0; leg < 4; ++leg) testLeg(leg); }
  else if (l == "fr") testLeg(0); else if (l == "fl") testLeg(1); else if (l == "br") testLeg(2); else if (l == "bl") testLeg(3);
  else if (l == "p") printTrims();
  else if (l == "r") { for (int ch = 0; ch < NUM; ++ch) trim[ch] = 0; centreAll(); printTrims(); }
  else if (l == "s") {
    prefs.begin("spider", false);
    for (int ch = 0; ch < NUM; ++ch) { char k[8]; snprintf(k, sizeof k, "trim%d", ch); prefs.putInt(k, trim[ch]); }
    prefs.end(); Serial.println("trims saved - robot_player will use them");
  }
  else if (sscanf(l.c_str(), "trim %d %d", &a, &b) == 2 && a >= 0 && a < NUM) {
    trim[a] = constrain(trim[a] + b, -30, 30); writeServo(a, pos[a]); printTrims();
  }
  else if (sscanf(l.c_str(), "%d %d", &a, &b) == 2 && a >= 0 && a < NUM && b >= 0 && b <= 180) {
    moveTo(a, b); Serial.printf("%s -> %d\n", NAME[a], b);
  }
  else Serial.println("? c | t | fr fl br bl | <ch> <deg> | trim <ch> <+-deg> | p | s | r");
}
