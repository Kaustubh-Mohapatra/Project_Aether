#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_QMC5883P.h>

Adafruit_QMC5883P mag;

int16_t mx,my,mz;

void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22);

    mag.setODR(QMC5883P_ODR_200HZ);
    mag.setRange(QMC5883P_RANGE_8G);

    if (!mag.begin()) {
        Serial.println("Magnetometer initialization failed");
        while (1) {
            delay(10);
        }
    }
    else{
        Serial.println("Magnetometer initialization successful");
    }
}

void loop() {
    mag.getRawMagnetic(&mx, &my, &mz);

    Serial.print("Mag X: ");
    Serial.print(mx);

    Serial.print(" | Mag Y: ");
    Serial.print(my);

    Serial.print(" | Mag Z: ");
    Serial.println(mz);

    delay(500);
}
