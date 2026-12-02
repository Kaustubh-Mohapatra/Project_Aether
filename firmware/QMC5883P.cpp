#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_QMC5883P.h>

Adafruit_QMC5883P mag;

int16_t mx,my,mz;

void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22);

    qmc.setMode(QMC5883P_MODE_CONTINUOUS);
    qmc.setODR(QMC5883P_ODR_100HZ);
    qmc.setOSR(QMC5883P_OSR_4);
    qmc.setDSR(QMC5883P_DSR_1);
    qmc.setRange(QMC5883P_RANGE_2G);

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
