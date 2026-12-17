// Unit and scenario tests. A few macros are enough; no test framework is needed.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <string>

#include "fc/atmosphere.hpp"
#include "fc/estimator.hpp"
#include "fc/filters.hpp"
#include "fc/flight_computer.hpp"
#include "sim.hpp"

// Counts every heap allocation in the test program.
static long g_allocations = 0;
void* operator new(std::size_t size) {
    ++g_allocations;
    if (void* p = std::malloc(size)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

namespace {

int failures = 0;

#define CHECK(condition)                                                    \
    do {                                                                    \
        if (!(condition)) {                                                 \
            std::printf("  FAIL %s:%d %s\n", __FILE__, __LINE__, #condition); \
            ++failures;                                                     \
        }                                                                   \
    } while (false)

bool near(float a, float b, float tolerance) { return std::fabs(a - b) <= tolerance; }

constexpr float kPadPa = 95000.0F;

// Feeds a board at rest for `seconds`, returns the time reached in microseconds.
std::uint64_t rest(fc::FlightComputer& c, double seconds, float x, float y, float z,
                   std::uint64_t t = 0) {
    const auto steps = static_cast<int>(seconds * 1000);
    for (int i = 0; i < steps; ++i, t += 1000) {
        const float n = (i % 2 == 0) ? 0.004F : -0.004F;
        c.on_imu(t, x + n, y + n, z + n);
        if (i % 20 == 0) c.on_baro(t, kPadPa + (i % 40 == 0 ? 1.0F : 0.0F));
    }
    return t;
}

void median_removes_spikes() {
    fc::Median<5> m;
    CHECK(m.push(10) == 10);
    CHECK(m.push(10) == 10);
    CHECK(m.push(900) == 10);
    CHECK(m.push(-900) == 10);
    CHECK(m.push(10) == 10);
}

void debounce_needs_an_unbroken_condition() {
    fc::Debounce d;
    CHECK(!d.update(true, 0.0F, 0.1F));
    CHECK(!d.update(false, 0.05F, 0.1F));
    CHECK(!d.update(true, 0.08F, 0.1F));
    CHECK(!d.update(true, 0.12F, 0.1F));
    CHECK(d.update(true, 0.19F, 0.1F));
}

void estimator_follows_constant_acceleration() {
    fc::Estimator e;
    e.reset(0, 0);
    float h = 0;
    float v = 0;
    for (int i = 0; i < 2000; ++i) {
        e.predict(20.0F, 1.0F, 0.001F);
        h += v * 0.001F + 10.0F * 1e-6F;
        v += 0.02F;
        if (i % 20 == 0) e.correct(h, 1.5F);
    }
    CHECK(near(e.velocity(), 40.0F, 0.5F));
    CHECK(near(e.altitude(), 40.0F, 0.5F));
}

void atmosphere_round_trip() {
    for (float m : {0.0F, 500.0F, 3000.0F, 9000.0F}) {
        CHECK(near(fc::pressure_to_altitude(fc::altitude_to_pressure(m)), m, 0.5F));
    }
}

void stays_on_the_pad_for_any_mounting_direction() {
    for (int axis = 0; axis < 3; ++axis) {
        for (float sign : {1.0F, -1.0F}) {
            fc::FlightComputer c;
            float v[3] = {0, 0, 0};
            v[axis] = sign;
            rest(c, 30.0, v[0], v[1], v[2]);
            CHECK(c.phase() == fc::Phase::Pad);
            CHECK(!c.drogue().happened);
        }
    }
}

void finds_the_up_axis_and_detects_liftoff() {
    fc::FlightComputer c;
    std::uint64_t t = rest(c, 2.0, 0.0F, 0.0F, -1.0F);  // up is -z
    for (int i = 0; i < 200; ++i, t += 1000) c.on_imu(t, 0.0F, 0.0F, -9.0F - static_cast<float>(i % 2) * 0.01F);
    CHECK(c.phase() == fc::Phase::Boost);
    CHECK(near(c.liftoff().t_s, 2.0F, 0.02F));
}

void a_short_knock_is_not_liftoff() {
    fc::FlightComputer c;
    std::uint64_t t = rest(c, 2.0, 0.0F, 1.0F, 0.0F);
    for (int i = 0; i < 60; ++i, t += 1000) c.on_imu(t, 0.0F, 6.0F + static_cast<float>(i % 2) * 0.01F, 0.0F);
    rest(c, 2.0, 0.0F, 1.0F, 0.0F, t);
    CHECK(c.phase() == fc::Phase::Pad);
}

void backup_timer_fires_when_both_sensors_are_useless() {
    fc::Config config;
    config.backup_apogee_s = 4.0F;
    fc::FlightComputer c(config);
    std::uint64_t t = rest(c, 2.0, 0.0F, 1.0F, 0.0F);
    // Liftoff, then a constant push that never ends and no barometer at all.
    for (int i = 0; i < 20000 && !c.drogue().happened; ++i, t += 1000) {
        c.on_imu(t, 0.0F, 3.0F + static_cast<float>(i % 2) * 0.01F, 0.0F);
    }
    CHECK(c.drogue().happened);
    CHECK(c.drogue().reason == fc::Reason::Timer);
}

void ignores_impossible_pressures_and_backward_time() {
    fc::FlightComputer c;
    const std::uint64_t t = rest(c, 2.0, 0.0F, 1.0F, 0.0F);
    c.on_baro(t, 0.0F);
    c.on_baro(t, -5.0F);
    c.on_baro(t, std::nanf(""));
    c.on_imu(t - 500000, 0.0F, 1.0F, 0.0F);
    CHECK(c.phase() == fc::Phase::Pad);
    CHECK(std::fabs(c.altitude_m()) < 2.0F);
}

void a_bad_first_reading_does_not_stay_as_ground_level() {
    fc::FlightComputer c;
    std::uint64_t t = 0;
    for (int i = 0; i < 8000; ++i, t += 1000) {
        c.on_imu(t, 0.0F, 1.0F + static_cast<float>(i % 2) * 0.004F, 0.0F);
        if (i % 20 == 0) c.on_baro(t, i == 0 ? kPadPa + 7000.0F : kPadPa + (i % 40 == 0 ? 1.0F : 0.0F));
    }
    CHECK(c.phase() == fc::Phase::Pad);
    CHECK(std::fabs(c.altitude_m()) < 2.0F);
}

// Flights that failed when first tried on new seeds.
void earlier_failures_stay_fixed() {
    const fc::Config config;
    const struct { std::uint32_t seed; sim::Fault fault; } cases[] = {
        {100527, sim::Fault::BaroSpikes},
        {100905, sim::Fault::BaroDead},
        {100905, sim::Fault::BaroStuck},
    };
    for (const auto& k : cases) {
        CHECK(sim::safe(sim::fly(sim::random_rocket(k.seed), k.fault, k.seed, config)));
    }
}

void the_core_allocates_nothing() {
    const long before = g_allocations;
    fc::FlightComputer c;
    std::uint64_t t = rest(c, 2.0, 0.0F, 1.0F, 0.0F);
    for (int i = 0; i < 40000; ++i, t += 1000) {
        c.on_imu(t, 0.0F, i < 1500 ? 8.0F : -0.3F, 0.0F);
        if (i % 20 == 0) c.on_baro(t, kPadPa - 50.0F);
    }
    CHECK(g_allocations == before);
}

void every_fault_ends_safely() {
    const fc::Config config;
    for (int f = 0; f < sim::kFaultCount; ++f) {
        for (std::uint32_t seed = 1; seed <= 40; ++seed) {
            const auto fault = static_cast<sim::Fault>(f);
            const sim::Result r = sim::fly(sim::random_rocket(seed), fault, seed, config);
            if (!sim::safe(r)) {
                std::printf("  unsafe: %s, seed %u\n", sim::name(fault), seed);
                ++failures;
            }
        }
    }
}

void clean_flights_deploy_near_apogee() {
    const fc::Config config;
    for (std::uint32_t seed = 1; seed <= 60; ++seed) {
        const sim::Result r =
            sim::fly(sim::random_rocket(seed), sim::Fault::None, seed, config);
        CHECK(r.drogue_delay_s > 0.0 && r.drogue_delay_s < 0.6);
        CHECK(r.drogue_loss_m < 2.0);
        // Below the set altitude, unless the rocket never climbed above it.
        CHECK(r.main_altitude_m < config.main_altitude_m + 5.0);
        CHECK(r.landed_detected);
    }
}

}  // namespace

int main() {
    const struct {
        const char* name;
        void (*run)();
    } tests[] = {
        {"median removes spikes", median_removes_spikes},
        {"debounce needs an unbroken condition", debounce_needs_an_unbroken_condition},
        {"estimator follows constant acceleration", estimator_follows_constant_acceleration},
        {"atmosphere round trip", atmosphere_round_trip},
        {"stays on the pad for any mounting direction", stays_on_the_pad_for_any_mounting_direction},
        {"finds the up axis and detects liftoff", finds_the_up_axis_and_detects_liftoff},
        {"a short knock is not liftoff", a_short_knock_is_not_liftoff},
        {"backup timer fires", backup_timer_fires_when_both_sensors_are_useless},
        {"ignores impossible input", ignores_impossible_pressures_and_backward_time},
        {"a bad first reading is replaced", a_bad_first_reading_does_not_stay_as_ground_level},
        {"earlier failures stay fixed", earlier_failures_stay_fixed},
        {"the core allocates nothing", the_core_allocates_nothing},
        {"every fault ends safely", every_fault_ends_safely},
        {"clean flights deploy near apogee", clean_flights_deploy_near_apogee},
    };
    for (const auto& test : tests) {
        const int before = failures;
        test.run();
        std::printf("%s %s\n", failures == before ? "ok  " : "FAIL", test.name);
    }
    std::printf("%zu tests, %d failed checks\n", sizeof tests / sizeof tests[0], failures);
    return failures == 0 ? 0 : 1;
}
