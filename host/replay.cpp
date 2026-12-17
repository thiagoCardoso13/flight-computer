// Replays a Teensy flight log through the flight computer and compares it with a
// reference computed offline from the whole log. Prints one CSV row.
//   replay <id> <log file>
//   replay --series <log file>     altitude series for plots
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#include "fc/atmosphere.hpp"
#include "fc/flight_computer.hpp"

namespace {

bool field(const std::string& line, const char* key, double& out) {
    const std::string tag = std::string(", ") + key + ", ";
    const std::size_t at = line.find(tag);
    if (at == std::string::npos) return false;
    const char* begin = line.c_str() + at + tag.size();
    char* end = nullptr;
    out = std::strtod(begin, &end);
    return end != begin;
}

struct Point {
    double t;
    double h;
};

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fputs("usage: replay <id|--series> <log>\n", stderr);
        return 2;
    }
    const bool series = std::string(argv[1]) == "--series";
    std::ifstream file(argv[2]);
    if (!file) {
        std::fprintf(stderr, "cannot open %s\n", argv[2]);
        return 2;
    }

    fc::FlightComputer computer;
    std::vector<Point> baro;  // t, pressure
    std::vector<Point> estimate;
    double t0 = -1.0;
    double ref_liftoff = -1.0;
    double run_start = 0.0;
    int run = 0;
    double next_point = 0.0;

    std::string line;
    while (std::getline(file, line)) {
        const bool imu = line.compare(0, 4, "ICM,") == 0;
        const bool ms5 = line.compare(0, 4, "MS5,") == 0;
        double us = 0.0;
        if ((!imu && !ms5) || !field(line, "t", us)) continue;
        double x = 0.0, y = 0.0, z = 0.0, p = 0.0;
        if (imu) {
            if (!field(line, "xa", x) || !field(line, "ya", y) || !field(line, "za", z)) continue;
        } else if (!field(line, "P", p)) {
            continue;
        }
        if (t0 < 0.0) t0 = us;
        const double t = (us - t0) * 1e-6;
        const auto stamp = static_cast<std::uint64_t>(us);
        if (imu) {
            computer.on_imu(stamp, static_cast<float>(x / 1000.0), static_cast<float>(y / 1000.0),
                            static_cast<float>(z / 1000.0));
            if (ref_liftoff < 0.0) {
                if (std::sqrt(x * x + y * y + z * z) > 2000.0) {
                    if (run++ == 0) run_start = t;
                    if (run == 50) ref_liftoff = run_start;
                } else {
                    run = 0;
                }
            }
        } else {
            computer.on_baro(stamp, static_cast<float>(p));
            if (p > 20000.0 && p < 120000.0) baro.push_back({t, p});
        }
        if (t >= next_point) {
            next_point = t + 0.1;
            estimate.push_back({t, static_cast<double>(computer.altitude_m())});
        }
    }
    if (baro.size() < 100 || ref_liftoff < 0.0) {
        std::fputs("not a usable flight log\n", stderr);
        return 1;
    }

    // Reference altitude.
    std::vector<double> pad;
    for (const Point& b : baro) {
        if (b.t < ref_liftoff - 0.2) pad.push_back(b.h);
    }
    if (pad.empty()) pad.push_back(baro.front().h);
    std::sort(pad.begin(), pad.end());
    const float pad_alt = fc::pressure_to_altitude(static_cast<float>(pad[pad.size() / 2]));
    std::vector<double> alt;
    for (const Point& b : baro) {
        alt.push_back(static_cast<double>(
            fc::pressure_to_altitude(static_cast<float>(b.h)) - pad_alt));
    }
    std::vector<double> med(alt.size());
    for (std::size_t i = 0; i < alt.size(); ++i) {
        std::vector<double> w(alt.begin() + static_cast<long>(i < 2 ? 0 : i - 2),
                              alt.begin() + static_cast<long>(std::min(i + 3, alt.size())));
        std::sort(w.begin(), w.end());
        med[i] = w[w.size() / 2];
    }
    std::vector<Point> smooth;
    for (std::size_t i = 0; i < med.size(); ++i) {
        const std::size_t lo = i < 12 ? 0 : i - 12;
        const std::size_t hi = std::min(i + 13, med.size());
        double sum = 0.0;
        for (std::size_t j = lo; j < hi; ++j) sum += med[j];
        smooth.push_back({baro[i].t, sum / static_cast<double>(hi - lo)});
    }

    if (series) {
        std::puts("t,baro_alt,est_alt");
        std::size_t j = 0;
        for (const Point& e : estimate) {
            while (j + 1 < smooth.size() && smooth[j].t < e.t) ++j;
            std::printf("%.2f,%.1f,%.1f\n", e.t - ref_liftoff, smooth[j].h, e.h);
        }
        return 0;
    }

    double apogee = 0.0;
    double apogee_at = 0.0;
    for (const Point& s : smooth) {
        if (s.t > ref_liftoff && s.h > apogee) {
            apogee = s.h;
            apogee_at = s.t;
        }
    }
    double first = apogee_at, last = apogee_at;
    for (const Point& s : smooth) {
        if (std::fabs(s.t - apogee_at) < 5.0 && s.h > apogee - 1.0) {
            first = std::min(first, s.t);
            last = std::max(last, s.t);
        }
    }
    const double ref_apogee_t = (first + last) / 2.0;
    bool below_main = false;
    for (const Point& s : smooth) {
        below_main = below_main || (s.t > ref_apogee_t && s.h < 140.0);
    }

    // Event times are relative to the computer's first sample, which is t0.
    const auto& lift = computer.liftoff();
    const auto& drogue = computer.drogue();
    const auto& main_chute = computer.main_chute();
    const double lift_error = static_cast<double>(lift.t_s) - ref_liftoff;
    const double delay = static_cast<double>(drogue.t_s) - ref_apogee_t;
    const bool pass_lift = lift.happened && std::fabs(lift_error) <= 0.5;
    const bool pass_drogue = drogue.happened && delay >= -1.0 && delay <= 2.0;
    const bool pass_pad = !drogue.happened || static_cast<double>(drogue.t_s) > ref_liftoff;
    const bool pass_main = !below_main || (main_chute.happened && main_chute.t_s > drogue.t_s);

    double main_alt = 0.0;
    if (main_chute.happened) {
        for (const Point& s : smooth) {
            if (s.t >= static_cast<double>(main_chute.t_s)) {
                main_alt = s.h;
                break;
            }
        }
    }
    std::printf("%s,%.0f,%.2f,%.2f,%.2f,%s,%s,%.0f,%d,%d,%d,%d\n", argv[1], apogee,
                ref_apogee_t - ref_liftoff, lift.happened ? lift_error : -99.0,
                drogue.happened ? delay : -99.0, fc::name(drogue.reason),
                main_chute.happened ? fc::name(main_chute.reason) : (below_main ? "missed" : "not in log"),
                main_alt, pass_lift, pass_drogue, pass_pad, pass_main);
    return 0;
}
