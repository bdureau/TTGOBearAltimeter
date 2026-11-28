#ifndef KALMAN_H
#define KALMAN_H

class KalmanFilter {
  public:
    /**
     * @brief 1D Scalar Kalman Filter constructor.
     * @param processNoise Process noise variance (Q). Lower values yield smoother output.
     * @param measurementNoise Measurement noise variance (R). Typical sensor noise.
     * @param initialEstimate Initial state estimate (starting altitude).
     * @param initialError Initial estimation error covariance (P).
     */
    KalmanFilter(float processNoise = 0.2f, float measurementNoise = 4.0f, float initialEstimate = 0.0f, float initialError = 1.0f);

    /**
     * @brief Reinitializes the filter state and tuning parameters.
     */
    void init(float processNoise, float measurementNoise, float initialEstimate = 0.0f, float initialError = 1.0f);

    /**
     * @brief Updates the filter with a new altitude measurement.
     * @param measurement Raw altitude reading from the sensor.
     * @return Filtered altitude estimate.
     */
    float update(float measurement);

    /**
     * @brief Gets the latest filtered altitude estimate.
     */
    float getEstimate() const { return x; }

  private:
    float q; // Process noise covariance
    float r; // Measurement noise covariance
    float x; // State estimate (altitude)
    float p; // Estimation error covariance
};

#endif // KALMAN_H
