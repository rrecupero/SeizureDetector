#include <Arduino.h>
#include "motion.h"

const uint32_t SAMPLE_INTERVAL = 20000;
uint32_t lastSample = 0;

void setup() {
    Serial.begin(115200);

    //wait for serial connection
    while (!Serial) {
        delay(10);
    }

    //initialize imu
    if (!initIMU()) {
        Serial.println("IMU initialization failed");
        while (true) {
            delay(100);
        }
    }

    Serial.println("IMU initialized");
    Serial.println("time,ax,ay,az,gx,gy,gz");

    lastSample = micros();
}

void loop() {
    uint32_t now = micros();

    //sample at 50 hz
    if (now - lastSample < SAMPLE_INTERVAL) {
        return;
    }

    lastSample = now;

    IMUSample sample;

    //check for read failure
    if (!readIMU(sample)) {
        Serial.println("IMU read failed");
        return;
    }

    Serial.print(sample.timestamp);
    Serial.print(",");
    Serial.print(sample.ax, 3);
    Serial.print(",");
    Serial.print(sample.ay, 3);
    Serial.print(",");
    Serial.print(sample.az, 3);
    Serial.print(",");
    Serial.print(sample.gx, 3);
    Serial.print(",");
    Serial.print(sample.gy, 3);
    Serial.print(",");
    Serial.println(sample.gz, 3);
}
