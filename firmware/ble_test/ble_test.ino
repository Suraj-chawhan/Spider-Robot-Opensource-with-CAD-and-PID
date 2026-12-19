#include <BLEDevice.h>
void setup() {
  Serial.begin(115200); delay(1500);
  Serial.println("starting BLE...");
  BLEDevice::init("TestBLE");
  BLEDevice::getAdvertising()->start();
  Serial.println("BLE running OK");
}
void loop() { delay(1000); Serial.println("alive"); }