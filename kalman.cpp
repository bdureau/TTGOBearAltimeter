#include "kalman.h"

KalmanFilter::KalmanFilter(float processNoise, float measurementNoise, float initialEstimate, float initialError) {
    init(processNoise, measurementNoise, initialEstimate, initialError);
}

void KalmanFilter::init(float processNoise, float measurementNoise, float initialEstimate, float initialError) {
    q = processNoise;
    r = measurementNoise;
    x = initialEstimate;
    p = initialError;
}

float KalmanFilter::update(float measurement) {
    // 1. Prediction step: project the error covariance ahead
    // x_temp = x (constant position model assumed between rapid samples)
    p = p + q;

    // 2. Compute the Kalman Gain (K)
    float k = p / (p + r);

    // 3. Measurement update: incorporate raw measurement
    x = x + k * (measurement - x);

    // 4. Update the error covariance
    p = (1.0f - k) * p;

    return x;
}
