#ifndef DETECTION_H
#define DETECTION_H

#include "sampling.h"

struct MotionFeatures {
    float accelVariance;
    float peakAccel;
    float gyroRMS;
    float dominantFreq;
    float spectralConcentration;
};

MotionFeatures extractFeatures(const IMUSample *window);

#endif
