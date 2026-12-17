// Closed-loop vertical flight simulator with sensor models and injected faults.
// The computer's deployment commands change the drag of the simulated rocket, so
// a late or missing command shows up as a hard landing.
#pragma once

#include <cstdint>
#include <string>

#include "fc/flight_computer.hpp"

namespace sim {

enum class Fault {
    None,
    BaroDead,      // barometer stops answering at a random time in flight
    BaroStuck,     // barometer repeats one value from a random time in flight
    BaroSpikes,    // random bad samples through the whole flight
    BaroNoisy,     // eight times the normal noise
    Transonic,     // pressure error while flying near Mach 1
    AccelDead,     // accelerometer stops answering at a random time in flight
    AccelStuck,    // accelerometer repeats one value from a random time in flight
    AccelBias,     // 0.15 g offset
    AccelLowRange, // clips at 4 g
    Tilted,        // board mounted 15 degrees off the axis
    PadHandling,   // knocks and lifting on the pad before launch
};

constexpr int kFaultCount = 12;
const char* name(Fault fault);

struct Rocket {
    double boost_g = 8.0;       // thrust minus weight, in g
    double burn_s = 1.6;
    double drag_k = 6.0e-4;     // deceleration = k v^2, 1/m
    double drogue_ms = 22.0;    // terminal speed under each parachute
    double main_ms = 6.0;
};

struct Result {
    bool liftoff = false;
    bool drogue = false;
    bool main = false;
    bool landed_detected = false;
    bool fired_on_pad = false;
    double true_apogee_m = 0.0;
    double true_apogee_t = 0.0;    // seconds after ignition
    double drogue_delay_s = 0.0;   // drogue time minus true apogee time
    double drogue_speed_ms = 0.0;  // true speed at the drogue command
    double drogue_loss_m = 0.0;    // altitude lost after apogee at the command
    double main_altitude_m = 0.0;  // true altitude at the main command
    double touchdown_ms = 0.0;
    double max_mach = 0.0;
    fc::Reason drogue_reason = fc::Reason::None;
};

// Draws a random rocket. The same seed always gives the same rocket.
Rocket random_rocket(std::uint32_t seed);

// Runs one flight. `trace`, if not null, receives a CSV of truth and estimate.
Result fly(const Rocket& rocket, Fault fault, std::uint32_t seed, const fc::Config& config,
           std::string* trace = nullptr);

// The acceptance rule used by the tests and the report.
bool safe(const Result& r);

}  // namespace sim
