// Kalman filter over altitude and vertical velocity.
// The accelerometer drives the prediction; the barometer corrects it.
#pragma once

#include "fc/math.hpp"

namespace fc {

class Estimator {
  public:
    void reset(float h, float v) {
        h_ = h;
        v_ = v;
        p00_ = 4.0F;
        p01_ = 0.0F;
        p11_ = 4.0F;
    }

    // accel: vertical acceleration with gravity removed, m/s^2.
    // sigma_a: how much that value is trusted, m/s^2.
    void predict(float accel, float sigma_a, float dt) {
        h_ += v_ * dt + 0.5F * accel * dt * dt;
        v_ += accel * dt;
        // sigma_a is treated as noise correlated over `kTau`, so the result does not
        // depend on the sample rate.
        const float q = sigma_a * sigma_a * kTau;
        p00_ += dt * (2.0F * p01_ + dt * p11_) + q * dt * dt * dt / 3.0F;
        p01_ += dt * p11_ + q * dt * dt / 2.0F;
        p11_ += q * dt;
    }

    // Returns the innovation in standard deviations, without applying the measurement.
    float innovation_sigmas(float z, float sigma_z) const {
        const float s = p00_ + sigma_z * sigma_z;
        const float y = z - h_;
        const float d = y < 0.0F ? -y : y;
        return d / sqrt_newton(s);
    }

    void correct(float z, float sigma_z) {
        const float s = p00_ + sigma_z * sigma_z;
        const float k0 = p00_ / s;
        const float k1 = p01_ / s;
        const float y = z - h_;
        h_ += k0 * y;
        v_ += k1 * y;
        const float p00 = p00_;
        const float p01 = p01_;
        p00_ = (1.0F - k0) * p00;
        p01_ = (1.0F - k0) * p01;
        p11_ -= k1 * p01;
    }

    float altitude() const { return h_; }
    float velocity() const { return v_; }

  private:
    static constexpr float kTau = 0.05F;

    float h_ = 0.0F;
    float v_ = 0.0F;
    float p00_ = 4.0F;
    float p01_ = 0.0F;
    float p11_ = 4.0F;
};

}  // namespace fc
