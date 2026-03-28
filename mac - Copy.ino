#include <WiFi.h>

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Start Wi‑Fi in AP mode (forces radio on)
  WiFi.mode(WIFI_AP);
  WiFi.softAP("GetMAC", "password");  // any SSID, not important

  // Now read the MAC addresses
  Serial.print("AP MAC Address: ");
  Serial.println(WiFi.softAPmacAddress());

  Serial.print("STA MAC Address: ");
  Serial.println(WiFi.macAddress());
}

void loop() {}