#include "fc/flight_computer.hpp"

#include "fc/atmosphere.hpp"
#include "fc/math.hpp"

namespace fc {
namespace {

constexpr float kG = 9.80665F;
constexpr float kStuckImuS = 0.25F;
constexpr float kStuckBaroS = 1.5F;
constexpr int kResyncAfter = 25;  // half a second of rejected barometer samples at 50 Hz
// Above this speed the pressure changes by more than the sensor resolution between
// samples, so a repeated reading is stale.
constexpr float kFastMs = 15.0F;
constexpr float kRepeatS = 0.1F;
constexpr float kStuckFastS = 0.3F;

float absf(float x) { return x < 0.0F ? -x : x; }

}  // namespace

const char* name(Phase phase) {
    switch (phase) {
        case Phase::Pad: return "pad";
        case Phase::Boost: return "boost";
        case Phase::Coast: return "coast";
        case Phase::Drogue: return "drogue";
        case Phase::Main: return "main";
        case Phase::Landed: return "landed";
    }
    return "?";
}

const char* name(Reason reason) {
    switch (reason) {
        case Reason::None: return "none";
        case Reason::Estimate: return "estimate";
        case Reason::Inertial: return "inertial";
        case Reason::Timer: return "timer";
        case Reason::SensorLoss: return "sensor loss";
    }
    return "?";
}

// Seconds since the first sample. A timestamp that goes backwards is clamped.
float FlightComputer::advance(std::uint64_t t_us) {
    if (!started_) {
        started_ = true;
        t0_us_ = t_us;
    }
    const float t =
        t_us > t0_us_ ? static_cast<float>(static_cast<double>(t_us - t0_us_) * 1e-6) : 0.0F;
    const float dt = t - t_;
    if (dt <= 0.0F) return 0.0F;
    t_ = t;
    return dt;
}

void FlightComputer::on_imu(std::uint64_t t_us, float x_g, float y_g, float z_g) {
    const float dt = advance(t_us);
    const float raw[3] = {x_g, y_g, z_g};

    // A live accelerometer is noisy: identical readings for a while mean it froze.
    const bool same = have_imu_ && raw[0] == last_raw_[0] && raw[1] == last_raw_[1] &&
                      raw[2] == last_raw_[2];
    if (!same) same_since_ = t_;
    for (int i = 0; i < 3; ++i) last_raw_[i] = raw[i];
    have_imu_ = true;
    last_imu_t_ = t_;
    accel_ok_ = t_ - same_since_ < kStuckImuS;

    if (phase_ == Phase::Pad) {
        // Average the vector while the board is at rest, to find which way is up.
        const float mag2 = x_g * x_g + y_g * y_g + z_g * z_g;
        const bool still = mag2 > 0.8F * 0.8F && mag2 < 1.2F * 1.2F;
        if (still) {
            const float alpha = dt / (dt + 0.5F);
            if (rest_time_ == 0.0F) {
                for (int i = 0; i < 3; ++i) rest_[i] = raw[i];
            }
            for (int i = 0; i < 3; ++i) rest_[i] += alpha * (raw[i] - rest_[i]);
            rest_time_ += dt;
            if (rest_time_ >= cfg_.calibration_s) {
                calibrated_ = true;
                up_axis_ = 0;
                for (int i = 1; i < 3; ++i) {
                    if (absf(rest_[i]) > absf(rest_[up_axis_])) up_axis_ = i;
                }
                up_sign_ = rest_[up_axis_] < 0.0F ? -1.0F : 1.0F;
                // At rest the vector must measure 1 g; what is left over is offset.
                const float rest2 =
                    rest_[0] * rest_[0] + rest_[1] * rest_[1] + rest_[2] * rest_[2];
                offset_g_ = (sqrt_newton(rest2) - 1.0F) * absf(rest_[up_axis_]) /
                            sqrt_newton(rest2);
            }
        }
    }

    up_g_ = calibrated_ ? up_sign_ * raw[up_axis_] - offset_g_ : 1.0F;
    saturated_ = absf(up_g_) >= cfg_.accel_saturation_g;

    if (phase_ == Phase::Boost || phase_ == Phase::Coast) {
        // Accelerometer drives the estimate during the ascent only.
        float a = 0.0F;
        float sigma = 40.0F;
        if (accel_ok_) {
            a = (up_g_ - 1.0F) * kG;
            sigma = saturated_ ? 60.0F : cfg_.accel_sigma_ms2;
        } else if (phase_ == Phase::Coast) {
            a = -kG;
            sigma = 10.0F;
        }
        est_.predict(a, sigma, dt);
    } else if (phase_ == Phase::Drogue || phase_ == Phase::Main) {
        // Under a parachute the tumbling board says nothing useful: barometer only.
        est_.predict(0.0F, 8.0F, dt);
    }
    check_sensors(t_);
    step(t_);
}

void FlightComputer::on_baro(std::uint64_t t_us, float pressure_pa) {
    const float dt = advance(t_us);
    if (!have_imu_ || t_ - last_imu_t_ > cfg_.baro_timeout_s) {
        // No accelerometer: the barometer has to keep the clock of the filter.
        accel_ok_ = false;
        if (phase_ != Phase::Pad) est_.predict(0.0F, 30.0F, dt);
    }

    // Readings outside the range of a flight are bus errors, not air.
    if (!(pressure_pa > 20000.0F && pressure_pa < 120000.0F)) {
        check_sensors(t_);
        step(t_);
        return;
    }
    if (!have_baro_ || pressure_pa != last_pressure_) unchanged_since_ = t_;
    last_pressure_ = pressure_pa;
    last_baro_t_ = t_;
    have_baro_ = true;

    const float p = median_.push(pressure_pa);
    if (phase_ == Phase::Pad) {
        if (!have_pad_) {
            pad_pressure_ = p;
            have_pad_ = true;
            est_.reset(0.0F, 0.0F);
        }
        const float alt = pressure_to_altitude(p) - pressure_to_altitude(pad_pressure_);
        // Follow weather drift slowly; stop following as soon as it looks like a climb.
        if (absf(alt) < 10.0F) pad_pressure_ += (dt / (dt + 5.0F)) * (p - pad_pressure_);
        // Far from zero but not moving: the reference itself is wrong (a bad first
        // reading, or the rocket was carried to the pad). Take a new one.
        const bool off = absf(alt) >= 10.0F && absf(est_.velocity()) < 1.0F;
        if (rebase_wait_.update(off, t_, 3.0F)) {
            pad_pressure_ = p;
            est_.reset(0.0F, 0.0F);
            rebase_wait_.reset();
        }
    }
    baro_alt_ = pressure_to_altitude(p) - pressure_to_altitude(pad_pressure_);

    check_sensors(t_);
    if (baro_ok_) {
        const bool ascent = phase_ == Phase::Boost || phase_ == Phase::Coast;
        const bool mach = ascent && accel_ok_ && est_.velocity() > cfg_.mach_lockout_ms;
        const bool stale =
            ascent && absf(est_.velocity()) > kFastMs && t_ - unchanged_since_ >= kRepeatS;
        if (phase_ == Phase::Pad) {
            // Velocity on the pad comes from the barometer alone.
            est_.predict(0.0F, 5.0F, dt);
            est_.correct(baro_alt_, cfg_.baro_sigma_m);
        } else if (!mach && !stale) {
            // Gate out readings that cannot be true, but not for ever.
            if (est_.innovation_sigmas(baro_alt_, cfg_.baro_sigma_m) <= cfg_.gate_sigmas) {
                est_.correct(baro_alt_, cfg_.baro_sigma_m);
                rejected_ = 0;
            } else {
                if (rejected_++ == 0) {
                    rejected_alt_ = baro_alt_;
                    rejected_t_ = t_;
                }
                if (rejected_ >= kResyncAfter) {
                    // Take both altitude and speed from the barometer's own record
                    // of those readings, so a jump is not mistaken for speed.
                    const float span = t_ - rejected_t_;
                    est_.reset(baro_alt_,
                               span > 0.0F ? (baro_alt_ - rejected_alt_) / span : 0.0F);
                    rejected_ = 0;
                }
            }
        }
    }
    step(t_);
}

void FlightComputer::check_sensors(float t) {
    const bool silent = have_baro_ && t - last_baro_t_ > cfg_.baro_timeout_s;
    const bool moving = phase_ != Phase::Pad && phase_ != Phase::Landed;
    const bool ascent = phase_ == Phase::Boost || phase_ == Phase::Coast;
    const float unchanged = t - unchanged_since_;
    const bool frozen = moving && (unchanged > kStuckBaroS ||
                                   (ascent && absf(est_.velocity()) > kFastMs &&
                                    unchanged > kStuckFastS));
    baro_ok_ = have_baro_ && !silent && !frozen;
    if (have_imu_ && t - last_imu_t_ > cfg_.baro_timeout_s) accel_ok_ = false;
}

void FlightComputer::step(float t) {
    switch (phase_) {
        case Phase::Pad: {
            const bool by_accel = liftoff_accel_.update(
                calibrated_ && accel_ok_ && up_g_ > cfg_.liftoff_g, t, cfg_.liftoff_hold_s);
            const bool by_baro = liftoff_baro_.update(
                have_pad_ && baro_ok_ && baro_alt_ > cfg_.liftoff_alt_m &&
                    est_.velocity() > cfg_.liftoff_speed_ms,
                t, cfg_.liftoff_hold_s);
            if (by_accel || by_baro) {
                // The motor lit a moment before the condition was confirmed.
                const float lag = cfg_.liftoff_hold_s;
                const float a = by_accel ? (up_g_ - 1.0F) * kG : 0.0F;
                const float h = by_accel ? 0.5F * a * lag * lag : baro_alt_;
                const float v = by_accel ? a * lag : est_.velocity();
                est_.reset(h, v);
                phase_ = Phase::Boost;
                liftoff_ = make_event(by_accel ? t - lag : t, Reason::Estimate);
            }
            break;
        }
        case Phase::Boost: {
            const float since = t - liftoff_.t_s;
            const bool thrust_over =
                burnout_wait_.update(accel_ok_ && up_g_ < 0.5F, t, cfg_.burnout_hold_s);
            const bool too_long = since > cfg_.max_boost_s;
            const bool no_accel = !accel_ok_ && since > 1.0F;
            // The barometer can also tell that the climb is already over.
            const bool sinking = (baro_ok_ || accel_ok_) && since > 1.0F && est_.velocity() < 0.0F;
            if (thrust_over || too_long || no_accel || sinking) {
                phase_ = Phase::Coast;
                burnout_ = make_event(t, thrust_over ? Reason::Estimate : Reason::Timer);
            }
            break;
        }
        case Phase::Coast: {
            const float since = t - liftoff_.t_s;
            const bool falling = apogee_wait_.update(
                since >= cfg_.apogee_lockout_s && (baro_ok_ || accel_ok_) &&
                    est_.velocity() < 0.0F,
                t, cfg_.apogee_hold_s);
            if (falling) {
                fire_drogue(t, baro_ok_ ? Reason::Estimate : Reason::Inertial);
            } else if (since >= cfg_.backup_apogee_s) {
                fire_drogue(t, Reason::Timer);
            }
            break;
        }
        case Phase::Drogue: {
            const float since = t - drogue_.t_s;
            if (since < cfg_.min_drogue_s) break;
            const bool low = main_wait_.update(
                baro_ok_ && est_.altitude() < cfg_.main_altitude_m, t, cfg_.main_hold_s);
            if (low) {
                fire_main(t, Reason::Estimate);
            } else if (!baro_ok_ && since > 1.0F) {
                // With no altitude, opening the main early drifts further; opening it
                // never means hitting the ground at drogue speed.
                fire_main(t, Reason::SensorLoss);
            }
            break;
        }
        case Phase::Main: {
            const bool still = landed_wait_.update(
                baro_ok_ && absf(est_.velocity()) < cfg_.landed_speed_ms &&
                    t - main_.t_s > 2.0F,
                t, cfg_.landed_hold_s);
            // A barometer that stops changing for long after the main is a rocket on
            // the ground with a quantised reading.
            const bool quiet = t - unchanged_since_ > 20.0F && t - main_.t_s > 30.0F;
            if (still || quiet) {
                phase_ = Phase::Landed;
                landed_ = make_event(t, Reason::Estimate);
            }
            break;
        }
        case Phase::Landed: break;
    }
}

Event FlightComputer::make_event(float t, Reason reason) const {
    Event e;
    e.happened = true;
    e.t_s = t;
    e.altitude_m = est_.altitude();
    e.velocity_ms = est_.velocity();
    e.reason = reason;
    return e;
}

void FlightComputer::fire_drogue(float t, Reason reason) {
    drogue_ = make_event(t, reason);
    phase_ = Phase::Drogue;
}

void FlightComputer::fire_main(float t, Reason reason) {
    main_ = make_event(t, reason);
    phase_ = Phase::Main;
}

}  // namespace fc
