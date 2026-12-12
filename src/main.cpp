#include <Arduino.h>
#include <math.h>
#include "sampling.h"

static IMUSample window[BUFFER_SIZE];

void setup() {
    Serial.begin(115200);

    //wait briefly for serial connection
    uint32_t start = millis();

    while (!Serial && millis() - start < 3000) {
        delay(10);
    }

    if (!startSampling()) {
        Serial.println("Sampling initialization failed");

        while (true) {
            delay(100);
        }
    }

    Serial.println("Real-time sampling started");
}

void loop() {
    //wait for a complete motion window
    if (!getMotionWindow(window)) {
        delay(5);
        return;
    }

    float accelSum = 0.0f;
    float gyroSum = 0.0f;

    for (uint16_t i = 0; i < BUFFER_SIZE; i++) {
        //calculate acceleration magnitude
        float accelMagnitude = sqrtf(
            window[i].ax * window[i].ax +
            window[i].ay * window[i].ay +
            window[i].az * window[i].az
        );

        //calculate angular velocity magnitude
        float gyroMagnitude = sqrtf(
            window[i].gx * window[i].gx +
            window[i].gy * window[i].gy +
            window[i].gz * window[i].gz
        );

        accelSum += accelMagnitude;
        gyroSum += gyroMagnitude;
    }

    uint32_t duration =
        window[BUFFER_SIZE - 1].timestamp -
        window[0].timestamp;

    float actualRate = duration > 0
        ? (BUFFER_SIZE - 1) * 1000.0f / duration
        : 0.0f;

    //print window statistics
    Serial.print("Samples: ");
    Serial.print(BUFFER_SIZE);

    Serial.print(" | Duration: ");
    Serial.print(duration);

    Serial.print(" ms | Rate: ");
    Serial.print(actualRate, 2);

    Serial.print(" Hz | Avg accel: ");
    Serial.print(accelSum / BUFFER_SIZE, 3);

    Serial.print(" g | Avg gyro: ");
    Serial.print(gyroSum / BUFFER_SIZE, 3);

    Serial.println(" dps");
}
