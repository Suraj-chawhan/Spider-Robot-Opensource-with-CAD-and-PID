/* Wi-Fi power test - bare ESP32, nothing attached. Board: ESP32 Dev Module, Serial Monitor 115200.
   Starts a Wi-Fi hotspot at the LOWEST transmit power. If it still browns out, the board's supply is the problem. */
#include <WiFi.h>
void setup() {
  Serial.begin(115200); delay(1500);
  Serial.println("starting Wi-Fi hotspot (low power)...");
  WiFi.mode(WIFI_AP);
  WiFi.setTxPower(WIFI_POWER_2dBm);          // lowest setting; raise only if this works
  WiFi.softAP("SpiderTest", "12345678");
  Serial.println("Wi-Fi running OK");
  Serial.println(WiFi.softAPIP());
}
void loop() { delay(1000); Serial.println("alive"); }
