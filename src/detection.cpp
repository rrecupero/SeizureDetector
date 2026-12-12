#include "detection.h"
#include <arduinoFFT.h>
#include <math.h>

static float vReal[BUFFER_SIZE];
static float vImag[BUFFER_SIZE];

MotionFeatures extractFeatures(const IMUSample *window) {
    MotionFeatures features = {};

    float accelSum = 0.0f;
    float accelSquaredSum = 0.0f;
    float gyroSquaredSum = 0.0f;

    float axisSum[3] = {};
    float axisSquaredSum[3] = {};

    //calculate time domain features
    for (uint16_t i = 0; i < BUFFER_SIZE; i++) {
        float ax = window[i].ax;
        float ay = window[i].ay;
        float az = window[i].az;

        float gx = window[i].gx;
        float gy = window[i].gy;
        float gz = window[i].gz;

        float accelSquared = ax * ax + ay * ay + az * az;
        float accel = sqrtf(accelSquared);

        accelSum += accel;
        accelSquaredSum += accelSquared;

        gyroSquaredSum += gx * gx + gy * gy + gz * gz;

        if (accel > features.peakAccel) {
            features.peakAccel = accel;
        }

        //accumulate individual axis statistics
        axisSum[0] += ax;
        axisSum[1] += ay;
        axisSum[2] += az;

        axisSquaredSum[0] += ax * ax;
        axisSquaredSum[1] += ay * ay;
        axisSquaredSum[2] += az * az;
    }

    float accelMean = accelSum / BUFFER_SIZE;

    features.accelVariance = fmaxf(
        0.0f,
        accelSquaredSum / BUFFER_SIZE -
        accelMean * accelMean
    );

    features.gyroRMS = sqrtf(
        gyroSquaredSum / BUFFER_SIZE
    );

    //find the axis with the largest variance
    uint8_t bestAxis = 0;
    float bestVariance = 0.0f;

    for (uint8_t axis = 0; axis < 3; axis++) {
        float mean = axisSum[axis] / BUFFER_SIZE;

        float variance =
            axisSquaredSum[axis] / BUFFER_SIZE -
            mean * mean;

        if (variance > bestVariance) {
            bestVariance = variance;
            bestAxis = axis;
        }
    }

    //prepare fft input and remove dc offset
    float axisMean = axisSum[bestAxis] / BUFFER_SIZE;

    for (uint16_t i = 0; i < BUFFER_SIZE; i++) {
        float value;

        if (bestAxis == 0) {
            value = window[i].ax;
        } else if (bestAxis == 1) {
            value = window[i].ay;
        } else {
            value = window[i].az;
        }

        vReal[i] = value - axisMean;
        vImag[i] = 0.0f;
    }

    //calculate actual sampling frequency
    uint32_t duration =
        window[BUFFER_SIZE - 1].timestamp -
        window[0].timestamp;

    float actualRate = duration > 0
        ? (BUFFER_SIZE - 1) * 1000.0f / duration
        : SAMPLE_RATE;

    ArduinoFFT<float> FFT(
        vReal,
        vImag,
        BUFFER_SIZE,
        actualRate
    );

    //perform fft
    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();

    float totalPower = 0.0f;
    float peakPower = 0.0f;
    uint16_t peakBin = 1;

    //find dominant frequency and total spectral power
    for (uint16_t i = 1; i < BUFFER_SIZE / 2; i++) {
        float power = vReal[i] * vReal[i];

        totalPower += power;

        if (power > peakPower) {
            peakPower = power;
            peakBin = i;
        }
    }

    if (totalPower > 0.000001f) {
        features.dominantFreq =
            peakBin * actualRate / BUFFER_SIZE;

        features.spectralConcentration =
            peakPower / totalPower;
    }

    return features;
}
