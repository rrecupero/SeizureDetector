#include <Arduino.h>
#include "sampling.h"
#include "detection.h"

static IMUSample window[BUFFER_SIZE];

void setup() {
    Serial.begin(115200);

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

    Serial.println("Motion feature extraction started");
}

void loop() {
    if (!getMotionWindow(window)) {
        delay(5);
        return;
    }

    //measure processing time
    uint32_t start = micros();

    MotionFeatures features = extractFeatures(window);

    uint32_t processingTime = micros() - start;

    //print extracted features
    Serial.print("Var: ");
    Serial.print(features.accelVariance, 4);

    Serial.print(" | Peak: ");
    Serial.print(features.peakAccel, 3);

    Serial.print(" g | Gyro RMS: ");
    Serial.print(features.gyroRMS, 2);

    Serial.print(" dps | Freq: ");
    Serial.print(features.dominantFreq, 2);

    Serial.print(" Hz | Conc: ");
    Serial.print(features.spectralConcentration, 3);

    Serial.print(" | Processing: ");
    Serial.print(processingTime);
    Serial.println(" us");
}
