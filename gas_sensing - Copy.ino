#include <Wire.h>
#include <Adafruit_ADS1X15.h>

Adafruit_ADS1115 ads;     /* Use this for the 16-bit version */

// Threshold for "Smoke Detected" - You will need to calibrate this!
const int SMOKE_THRESHOLD = 5000; 

void setup(void) 
{
  Serial.begin(115200);
  Serial.println("MQ-2 Smoke Sensor Warm-up...");

  // Initialize I2C with your specific pins
  // SDA = 21, SCL = 22
  Wire.begin(21, 22);
  ads.setGain(GAIN_ONE);        // 1x gain   +/- 4.096V  1 bit = 0.125mV

  if (!ads.begin()) {
    Serial.println("Failed to initialize ADS1115. Check wiring!");
    while (1);
  }
}

void loop(void) 
{
  int16_t adc0;
  float voltage;

  // Read from Channel 0
  adc0 = ads.readADC_SingleEnded(0);
  voltage = ads.computeVolts(adc0);

  Serial.print("Raw ADC: "); Serial.print(adc0);
  Serial.print(" | Voltage: "); Serial.print(voltage);
  Serial.println("V");

  if (adc0 > SMOKE_THRESHOLD) {
    Serial.println("!!! WARNING: Smoke or Gas Detected !!!");
  }

  delay(1000); // Wait 1 second between readings
}