// The flight computer: feed it sensor samples, read back the phase and the
// deployment commands. No heap, no exceptions, no RTTI.
#pragma once

#include <cstdint>

#include "fc/estimator.hpp"
#include "fc/filters.hpp"

namespace fc {

enum class Phase : std::uint8_t { Pad, Boost, Coast, Drogue, Main, Landed };

// Why a parachute was commanded.
enum class Reason : std::uint8_t { None, Estimate, Inertial, Timer, SensorLoss };

const char* name(Phase phase);
const char* name(Reason reason);

struct Config {
    // Pad
    float calibration_s = 0.5F;      // rest needed before liftoff can be detected
    float liftoff_g = 2.0F;          // along the up axis
    float liftoff_hold_s = 0.1F;
    float liftoff_alt_m = 30.0F;     // barometer-only liftoff
    float liftoff_speed_ms = 15.0F;
    // Ascent
    float burnout_hold_s = 0.1F;
    float max_boost_s = 8.0F;
    float apogee_lockout_s = 3.0F;   // no deployment earlier than this after liftoff
    float apogee_hold_s = 0.2F;
    float mach_lockout_ms = 230.0F;  // barometer ignored above this speed
    float backup_apogee_s = 30.0F;   // drogue fires at this time whatever the sensors say
    // Descent
    float main_altitude_m = 150.0F;
    float main_hold_s = 0.2F;
    float min_drogue_s = 0.5F;       // never open both at once
    float landed_speed_ms = 2.0F;
    float landed_hold_s = 5.0F;
    // Sensors
    float baro_sigma_m = 1.5F;
    float accel_sigma_ms2 = 3.0F;
    float accel_saturation_g = 15.9F;
    float baro_timeout_s = 0.5F;
    float gate_sigmas = 6.0F;
};

struct Event {
    bool happened = false;
    float t_s = 0.0F;  // time since the first sample
    float altitude_m = 0.0F;
    float velocity_ms = 0.0F;
    Reason reason = Reason::None;
};

class FlightComputer {
  public:
    explicit FlightComputer(const Config& config = Config()) : cfg_(config) {}

    // Acceleration as the IMU reports it, in g: a board at rest reads 1 g upward.
    void on_imu(std::uint64_t t_us, float x_g, float y_g, float z_g);
    void on_baro(std::uint64_t t_us, float pressure_pa);

    Phase phase() const { return phase_; }
    float altitude_m() const { return est_.altitude(); }
    float velocity_ms() const { return est_.velocity(); }
    bool baro_ok() const { return baro_ok_; }
    bool accel_ok() const { return accel_ok_; }

    const Event& liftoff() const { return liftoff_; }
    const Event& burnout() const { return burnout_; }
    const Event& drogue() const { return drogue_; }
    const Event& main_chute() const { return main_; }
    const Event& landed() const { return landed_; }

  private:
    float advance(std::uint64_t t_us);
    void check_sensors(float t);
    void step(float t);
    Event make_event(float t, Reason reason) const;
    void fire_drogue(float t, Reason reason);
    void fire_main(float t, Reason reason);

    Config cfg_;
    Estimator est_;
    Phase phase_ = Phase::Pad;

    bool started_ = false;
    std::uint64_t t0_us_ = 0;
    float t_ = 0.0F;

    // Pad calibration
    float rest_[3] = {0.0F, 0.0F, 0.0F};
    float rest_time_ = 0.0F;
    bool calibrated_ = false;
    int up_axis_ = 1;
    float up_sign_ = 1.0F;
    float offset_g_ = 0.0F;

    // Accelerometer
    float up_g_ = 1.0F;
    bool have_imu_ = false;
    bool saturated_ = false;
    float last_raw_[3] = {0.0F, 0.0F, 0.0F};
    float same_since_ = 0.0F;
    float last_imu_t_ = 0.0F;
    bool accel_ok_ = true;

    // Barometer
    Median<5> median_;
    float pad_pressure_ = 0.0F;
    bool have_pad_ = false;
    float last_pressure_ = 0.0F;
    float unchanged_since_ = 0.0F;
    float last_baro_t_ = 0.0F;
    bool have_baro_ = false;
    bool baro_ok_ = true;
    float baro_alt_ = 0.0F;
    int rejected_ = 0;
    float rejected_alt_ = 0.0F;
    float rejected_t_ = 0.0F;

    Debounce rebase_wait_;
    Debounce liftoff_accel_;
    Debounce liftoff_baro_;
    Debounce burnout_wait_;
    Debounce apogee_wait_;
    Debounce main_wait_;
    Debounce landed_wait_;

    Event liftoff_;
    Event burnout_;
    Event drogue_;
    Event main_;
    Event landed_;
};

}  // namespace fc
