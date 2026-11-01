#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_BMP280.h>

Adafruit_BMP280 bmp(2);
float baselineAltitude = 0.0;

void setup() {
    Serial.begin(115200);
    Serial.println("BMP280 Test");

    Serial.println("BMP280 SPI Test");
    SPI.begin(18, 19, 23, BMP_CS);

    if (!bmp.begin(0x76))
    {
        Serial.println("BMP initialization failed!");
        while (1) {
            delay(10);
        }
    }
    else    Serial.println("BMP initialization successful");

    Serial.println("Calibrating bmp...");
    Serial.println("Be still for a couble secs");

    // High-accuracy filtering configs
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,     // Operating Mode.
                    Adafruit_BMP280::SAMPLING_X2,     // Temp. oversampling
                    Adafruit_BMP280::SAMPLING_X16,    // Pressure oversampling (Max accuracy)
                    Adafruit_BMP280::FILTER_X16,      // IIR Filter coefficient (Max filtering)
                    Adafruit_BMP280::STANDBY_MS_63);  // Fast 63ms response time for relative movement

    delay(1000);

    // Take a baseline average of 10 readings
    float sum = 0;
    for(int i=0; i<10; i++) {
      sum += bmp.readAltitude(1013.25); // Value inside doesn't matter for relative math
      delay(100);
    }
    baselineAltitude = sum / 10.0;
    Serial.print("Baseline Altitude set to: "); Serial.println(baselineAltitude);
}

void loop() {
    float currentAltitude = bmp.readAltitude(1013.25);    // 1013.25 is standard sea level pressure in hPa
    float p = bmp.readPressure();
    float temp = bmp.readTemperature();
    float relativeChange = currentAltitude - baselineAltitude;

    Serial.print("Temperature: ");
    Serial.print(temp);
    Serial.print(" °C");

    Serial.print(", Pressure: ");
    Serial.print(p);
    Serial.print(" Pa");
    Serial.print(", Relative Change: ");
    Serial.print(relativeChange);
    Serial.println(" m");

    delay(100);
}
