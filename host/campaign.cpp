// Runs every fault over many seeded random rockets and prints a CSV.
//   campaign [flights per fault] [first seed]
//   campaign --trace <seed> <fault index>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "sim.hpp"

namespace {

double percentile(std::vector<double> v, double q) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    return v[static_cast<std::size_t>(q * static_cast<double>(v.size() - 1) + 0.5)];
}

}  // namespace

int main(int argc, char** argv) {
    const fc::Config config;
    if (argc == 4 && std::string(argv[1]) == "--trace") {
        const auto seed = static_cast<std::uint32_t>(std::atoi(argv[2]));
        const auto fault = static_cast<sim::Fault>(std::atoi(argv[3]));
        std::string trace;
        sim::fly(sim::random_rocket(seed), fault, seed, config, &trace);
        std::fputs(trace.c_str(), stdout);
        return 0;
    }
    const int flights = argc > 1 ? std::atoi(argv[1]) : 500;
    const int first = argc > 2 ? std::atoi(argv[2]) : 1;

    std::printf(
        "fault,flights,safe,no_liftoff,fired_on_pad,no_drogue,no_main,fast_drogue,hard_landing,"
        "delay_median_s,delay_p5_s,delay_p95_s,loss_p95_m,timer_drogue,worst_seed\n");
    for (int f = 0; f < sim::kFaultCount; ++f) {
        const auto fault = static_cast<sim::Fault>(f);
        int ok = 0, no_lift = 0, pad = 0, no_drogue = 0, no_main = 0, fast = 0, hard = 0, timer = 0;
        int worst = 0;
        std::vector<double> delay, loss;
        for (int i = 0; i < flights; ++i) {
            const auto seed = static_cast<std::uint32_t>(first + i);
            const sim::Result r = sim::fly(sim::random_rocket(seed), fault, seed, config);
            if (sim::safe(r)) {
                ++ok;
            } else if (worst == 0) {
                worst = static_cast<int>(seed);
            }
            no_lift += !r.liftoff;
            pad += r.fired_on_pad;
            no_drogue += !r.drogue;
            no_main += !r.main;
            fast += r.drogue && r.drogue_speed_ms > 45.0;
            hard += r.touchdown_ms > 9.0;
            timer += r.drogue_reason == fc::Reason::Timer;
            if (r.drogue) {
                delay.push_back(r.drogue_delay_s);
                loss.push_back(r.drogue_loss_m);
            }
        }
        std::printf("%s,%d,%d,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.1f,%d,%d\n", sim::name(fault),
                    flights, ok, no_lift, pad, no_drogue, no_main, fast, hard,
                    percentile(delay, 0.5), percentile(delay, 0.05), percentile(delay, 0.95),
                    percentile(loss, 0.95), timer, worst);
    }
    return 0;
}
