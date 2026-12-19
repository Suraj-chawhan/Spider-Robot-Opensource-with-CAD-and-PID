/*
  OLED faces test - ESP32 DevKit + 0.96" SSD1306 OLED only (no PCA9685, no servos, no Wi-Fi, no Bluetooth).

  Wiring:  OLED VCC -> ESP32 3V3     OLED GND -> GND     OLED SDA -> GPIO 21     OLED SCL -> GPIO 22
  Libraries: Adafruit SSD1306, Adafruit GFX.   Board: ESP32 Dev Module.

  It cycles through every face by itself, 3 s each. Serial Monitor (115200, Newline):
    type a name to hold that face:  ready walk back left right hi dance sit nap float pushup bow wiggle stretch off manual
    type  auto  to cycle again
*/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledReady = false;
float speedScale = 1.0f;

static void eyeOpen(int cx, int cy, int r, int px, int py) {
  oled.fillCircle(cx, cy, r, SSD1306_WHITE);
  oled.fillCircle(cx + px, cy + py, r / 3 + 1, SSD1306_BLACK);
}
static void eyeHappy(int cx, int cy) {
  for (int d = 0; d < 3; ++d) { oled.drawLine(cx - 13, cy + 5 + d, cx, cy - 7 + d, SSD1306_WHITE); oled.drawLine(cx, cy - 7 + d, cx + 13, cy + 5 + d, SSD1306_WHITE); }
}
static void eyeLine(int cx, int cy) { oled.fillRect(cx - 13, cy - 1, 27, 3, SSD1306_WHITE); }
static void eyeSquint(int cx, int cy, bool left) {
  int s = left ? 1 : -1;
  for (int d = 0; d < 3; ++d) { oled.drawLine(cx - s * 10, cy - 8 + d, cx + s * 8, cy + d, SSD1306_WHITE); oled.drawLine(cx + s * 8, cy + d, cx - s * 10, cy + 8 + d, SSD1306_WHITE); }
}
static void eyeSleepy(int cx, int cy) {
  oled.fillCircle(cx, cy, 9, SSD1306_WHITE); oled.fillRect(cx - 10, cy - 10, 21, 11, SSD1306_BLACK);
  oled.fillCircle(cx, cy + 2, 3, SSD1306_BLACK);
}
static void mouthSmile(bool wide) {
  int w = wide ? 22 : 14;
  oled.drawLine(64 - w, 46, 64 - w + 7, 53, SSD1306_WHITE); oled.drawLine(64 - w + 7, 53, 64 + w - 7, 53, SSD1306_WHITE); oled.drawLine(64 + w - 7, 53, 64 + w, 46, SSD1306_WHITE);
  if (wide) oled.fillRect(64 - w + 8, 47, 2 * w - 15, 6, SSD1306_WHITE);
}
static void mouthFlat() { oled.fillRect(54, 49, 20, 2, SSD1306_WHITE); }
static void mouthO()    { oled.drawCircle(64, 50, 4, SSD1306_WHITE); }
static void mouthZig()  { for (int x = 48; x < 80; x += 8) { oled.drawLine(x, 52, x + 4, 47, SSD1306_WHITE); oled.drawLine(x + 4, 47, x + 8, 52, SSD1306_WHITE); } }
static void mouthGrit() { oled.drawRoundRect(52, 46, 24, 8, 2, SSD1306_WHITE); for (int x = 58; x < 76; x += 6) oled.drawLine(x, 46, x, 53, SSD1306_WHITE); }
static void brows(bool angry) {
  if (angry) { oled.drawLine(26, 10, 50, 16, SSD1306_WHITE); oled.drawLine(78, 16, 102, 10, SSD1306_WHITE); }
  else       { oled.drawLine(28, 12, 52, 12, SSD1306_WHITE); oled.drawLine(76, 12, 100, 12, SSD1306_WHITE); }
}
static void note(int x, int y) { oled.fillCircle(x, y + 8, 3, SSD1306_WHITE); oled.drawLine(x + 3, y + 8, x + 3, y, SSD1306_WHITE); oled.drawLine(x + 3, y, x + 8, y + 3, SSD1306_WHITE); }

void drawFaceB(const char *move, bool blink) {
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
  } else {
    eyeOpen(L, Y, 9, 0, 0); eyeOpen(R, Y, 9, 0, 0); mouthFlat();
  }
  oled.setCursor(0, 57); oled.print(move); oled.setCursor(84, 57); oled.print("speed x"); oled.print(speedScale, 1);
  oled.display();
}
void drawFace(const char *move) { drawFaceB(move, false); }

const char *FACES[] = {"ready", "walk", "back", "left", "right", "hi", "dance", "sit", "nap", "float", "pushup", "bow", "wiggle", "stretch", "off", "manual"};
const int FACE_COUNT = sizeof(FACES) / sizeof(FACES[0]);
int faceIndex = 0;
bool autoCycle = true;
const char *holdFace = "ready";
uint32_t nextChange = 0, nextBlink = 3000;
String usbLine;

void handleLine(String line) {
  line.trim(); line.toLowerCase();
  if (!line.length()) return;
  if (line == "auto") { autoCycle = true; Serial.println("auto cycle"); return; }
  for (int i = 0; i < FACE_COUNT; ++i) if (line == FACES[i]) { autoCycle = false; holdFace = FACES[i]; drawFace(holdFace); Serial.printf("face: %s\n", holdFace); return; }
  if (line == "stand") { autoCycle = false; holdFace = "stand"; drawFace(holdFace); Serial.println("face: stand"); return; }
  Serial.println("names: ready walk back left right hi dance sit nap float pushup bow wiggle stretch off manual | auto");
}

void setup() {
  Serial.begin(115200); delay(300);
  Wire.begin(21, 22);
  oledReady = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!oledReady) { Serial.println("OLED not found at 0x3C - check VCC 3V3, GND, SDA 21, SCL 22"); }
  Serial.println("OLED faces test. Type a face name, or auto.");
  drawFace(FACES[0]);
  nextChange = millis() + 3000;
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') { handleLine(usbLine); usbLine = ""; }
    else if (usbLine.length() < 30) usbLine += c;
  }
  uint32_t now = millis();
  if (autoCycle && now > nextChange) {
    faceIndex = (faceIndex + 1) % FACE_COUNT;
    holdFace = FACES[faceIndex];
    drawFace(holdFace);
    Serial.printf("face: %s\n", holdFace);
    nextChange = now + 3000;
  }
  if (now > nextBlink && (!strcmp(holdFace, "ready") || !strcmp(holdFace, "stand"))) {
    drawFaceB(holdFace, true); delay(120); drawFaceB(holdFace, false);
    nextBlink = millis() + 2500 + (esp_random() % 3500);
  }
}
