/* BLE power test with the lighter NimBLE library - bare ESP32, nothing attached.
   Install first: Arduino Library Manager -> "NimBLE-Arduino" (by h2zero). Board: ESP32 Dev Module, 115200. */
#include <NimBLEDevice.h>
void setup() {
  Serial.begin(115200); delay(1500);
  Serial.println("starting NimBLE...");
  NimBLEDevice::init("TestNimBLE");
  NimBLEDevice::setPower(ESP_PWR_LVL_N12);   // -12 dBm
  NimBLEDevice::getAdvertising()->start();
  Serial.println("NimBLE running OK");
}
void loop() { delay(1000); Serial.println("alive"); }
