#include "sim.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

#include "fc/atmosphere.hpp"

namespace sim {
namespace {

constexpr double kG = 9.80665;
constexpr double kPi = 3.14159265358979323846;

// std::mt19937 is identical everywhere; the standard distributions are not, so the
// uniform and normal draws are written here to keep results reproducible.
class Random {
  public:
    explicit Random(std::uint32_t seed) : gen_(seed) {}
    double uniform(double lo, double hi) {
        return lo + (hi - lo) * (static_cast<double>(gen_()) / 4294967296.0);
    }
    double normal(double sigma) {
        const double u = uniform(1e-12, 1.0);
        const double v = uniform(0.0, 1.0);
        return sigma * std::sqrt(-2.0 * std::log(u)) * std::cos(2.0 * kPi * v);
    }

  private:
    std::mt19937 gen_;
};

}  // namespace

const char* name(Fault fault) {
    switch (fault) {
        case Fault::None: return "none";
        case Fault::BaroDead: return "barometer dies";
        case Fault::BaroStuck: return "barometer freezes";
        case Fault::BaroSpikes: return "barometer spikes";
        case Fault::BaroNoisy: return "barometer 8x noise";
        case Fault::Transonic: return "transonic pressure error";
        case Fault::AccelDead: return "accelerometer dies";
        case Fault::AccelStuck: return "accelerometer freezes";
        case Fault::AccelBias: return "accelerometer 0.15 g bias";
        case Fault::AccelLowRange: return "accelerometer clips at 4 g";
        case Fault::Tilted: return "board tilted 15 degrees";
        case Fault::PadHandling: return "handling on the pad";
    }
    return "?";
}

Rocket random_rocket(std::uint32_t seed) {
    Random r(seed * 7919U + 17U);
    Rocket rocket;
    rocket.boost_g = r.uniform(4.0, 14.0);
    rocket.burn_s = r.uniform(0.8, 3.5);
    rocket.drag_k = std::exp(r.uniform(std::log(2.0e-4), std::log(1.5e-3)));
    rocket.drogue_ms = r.uniform(18.0, 28.0);
    rocket.main_ms = r.uniform(5.0, 7.0);
    return rocket;
}

Result fly(const Rocket& rocket, Fault fault, std::uint32_t seed, const fc::Config& config,
           std::string* trace) {
    Random r(seed * 2654435761U + static_cast<std::uint32_t>(fault) + 1U);
    fc::FlightComputer computer(config);
    Result out;

    const double pad_alt = r.uniform(0.0, 900.0);
    const double ignition = r.uniform(3.0, 6.0);
    const double fault_t = ignition + r.uniform(0.3, 12.0);
    const double tilt = fault == Fault::Tilted ? 15.0 * kPi / 180.0 : 0.0;
    const double bias = fault == Fault::AccelBias ? (r.uniform(0.0, 1.0) < 0.5 ? -0.15 : 0.15) : 0.0;
    const double range = fault == Fault::AccelLowRange ? 4.0 : 16.0;

    double h = 0.0;
    double v = 0.0;
    double drogue_t = -1.0;
    double main_t = -1.0;
    double landed_at = -1.0;
    bool apogee_seen = false;
    float stuck_p = 0.0F;
    float stuck_a[3] = {0.0F, 0.0F, 0.0F};
    double next_trace = 0.0;
    if (trace != nullptr) *trace = "t,true_alt,true_vel,est_alt,est_vel,phase\n";

    constexpr int kImuPerBaro = 20;  // 1 kHz and 50 Hz
    constexpr double kDt = 0.001;
    for (int k = 0; k < 900000; ++k) {
        const double t = k * kDt;
        const bool flying = t >= ignition && landed_at < 0.0;

        // Truth
        double a = 0.0;
        if (flying) {
            const double since = t - ignition;
            const double thrust = since < rocket.burn_s ? (rocket.boost_g + 1.0) * kG : 0.0;
            double k_drag = rocket.drag_k;
            // Parachutes take a moment to open.
            if (main_t >= 0.0 && t > main_t + 0.5) {
                k_drag = kG / (rocket.main_ms * rocket.main_ms);
            } else if (drogue_t >= 0.0 && t > drogue_t + 0.5) {
                k_drag = kG / (rocket.drogue_ms * rocket.drogue_ms);
            }
            const double drag = std::min(k_drag * v * v, 30.0 * kG);
            a = thrust - kG - (v > 0.0 ? drag : -drag);
            v += a * kDt;
            h += v * kDt;
            if (!apogee_seen && since > rocket.burn_s && v <= 0.0) {
                apogee_seen = true;
                out.true_apogee_m = h;
                out.true_apogee_t = since;
            }
            out.max_mach = std::max(out.max_mach, std::fabs(v) / 340.0);
            if (h <= 0.0 && apogee_seen) {
                landed_at = t;
                out.touchdown_ms = std::fabs(v);
                h = 0.0;
                v = 0.0;
                a = 0.0;
            }
        }

        const std::uint64_t t_us = static_cast<std::uint64_t>(k) * 1000U + 5000000U;
        const bool faulty = t >= fault_t;

        // Accelerometer: specific force along the rocket axis, in g.
        double f = (a + kG) / kG;
        double bump = 0.0;
        if (fault == Fault::PadHandling && t < ignition - 0.3) {
            // Sharp knocks of a few tens of milliseconds, and being tilted upright.
            if (std::fmod(t, 0.7) < 0.03) bump = 4.0;
        }
        if (!(fault == Fault::AccelDead && faulty)) {
            const double y = std::clamp(f * std::cos(tilt) + bias + bump + r.normal(0.02), -range, range);
            const double x = std::clamp(f * std::sin(tilt) + r.normal(0.02), -range, range);
            const double z = std::clamp(r.normal(0.02), -range, range);
            float s[3] = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
            if (fault == Fault::AccelStuck) {
                if (!faulty) {
                    std::copy(s, s + 3, stuck_a);
                } else {
                    std::copy(stuck_a, stuck_a + 3, s);
                }
            }
            computer.on_imu(t_us, s[0], s[1], s[2]);
        }

        // Barometer
        if (k % kImuPerBaro == 0 && !(fault == Fault::BaroDead && faulty)) {
            double p = fc::altitude_to_pressure(static_cast<float>(pad_alt + h));
            double noise = 2.5;
            if (fault == Fault::BaroNoisy) noise = 20.0;
            if (fault == Fault::Transonic) {
                const double d = (std::fabs(v) / 340.0 - 1.0) / 0.15;
                p *= 1.0 + 0.03 * std::exp(-d * d);
            }
            if (fault == Fault::PadHandling && t < ignition - 0.3 && std::fmod(t, 1.3) < 0.2) {
                p -= 60.0;  // about 5 m
            }
            p += r.normal(noise);
            if (fault == Fault::BaroSpikes && r.uniform(0.0, 1.0) < 0.02) {
                p += r.uniform(-20000.0, 8000.0);
            }
            float reading = static_cast<float>(std::floor(p + 0.5));
            if (fault == Fault::BaroStuck) {
                if (!faulty) {
                    stuck_p = reading;
                } else {
                    reading = stuck_p;
                }
            }
            computer.on_baro(t_us, reading);
        }

        // Read the commands back into the truth.
        if (computer.drogue().happened && drogue_t < 0.0) {
            drogue_t = t;
            out.drogue = true;
            out.drogue_reason = computer.drogue().reason;
            out.drogue_speed_ms = std::fabs(v);
            if (t < ignition) out.fired_on_pad = true;
            // Before the true apogee nothing has been lost yet.
            out.drogue_loss_m = apogee_seen ? out.true_apogee_m - h : 0.0;
        }
        if (computer.main_chute().happened && main_t < 0.0) {
            main_t = t;
            out.main = true;
            out.main_altitude_m = h;
        }

        if (trace != nullptr && t >= next_trace) {
            next_trace += 0.1;
            char line[160];
            std::snprintf(line, sizeof line, "%.1f,%.1f,%.1f,%.1f,%.1f,%s\n", t - ignition, h, v,
                          static_cast<double>(computer.altitude_m()),
                          static_cast<double>(computer.velocity_ms()),
                          fc::name(computer.phase()));
            *trace += line;
        }

        if (landed_at >= 0.0 && t > landed_at + 40.0) break;
    }

    out.liftoff = computer.liftoff().happened;
    out.landed_detected = computer.landed().happened;
    if (out.drogue) out.drogue_delay_s = drogue_t - ignition - out.true_apogee_t;
    return out;
}

bool safe(const Result& r) {
    // Both parachutes commanded in flight, the drogue at a speed it survives, and a
    // landing no faster than the main allows.
    return !r.fired_on_pad && r.drogue && r.main && r.drogue_speed_ms <= 45.0 &&
           r.touchdown_ms <= 9.0;
}

}  // namespace sim
