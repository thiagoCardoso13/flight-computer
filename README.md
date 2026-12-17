# flight-computer

[![CI](https://github.com/thiagoCardoso13/flight-computer/actions/workflows/ci.yml/badge.svg)](https://github.com/thiagoCardoso13/flight-computer/actions/workflows/ci.yml)

A flight computer for a hobby rocket, in C++17. It reads a barometer and an accelerometer, detects
liftoff, burnout, apogee and landing, and decides when to open the drogue and main parachutes.

**[Test report](https://thiagocardoso13.github.io/flight-computer/)**

This is a study project. It has not flown and must not be used to fly anything.

![Demo](docs/demo.gif)

## Results

- **Simulation:** 12,000 of 12,000 flights safe, across 11 injected faults and a clean case, on random
  seeds not used while writing the code. The first run on unseen seeds gave 11,994 and exposed two
  bugs, now fixed and covered by tests.
- **Real flight logs:** 11 of 12 meet the [criteria committed beforehand](docs/VALIDATION_PROTOCOL.md).
  The twelfth commands the drogue 1.5 s before the reference apogee, which sits on a pressure bump
  just after the first peak.

## How it works

- **No heap, no exceptions, no RTTI** in the core. CI checks the symbols and compiles it for a
  Cortex-M4.
- A **Kalman filter** over altitude and velocity: the accelerometer predicts, the barometer corrects.
- The barometer is **ignored near Mach 1**, outlier readings are gated, and frozen or silent sensors
  are detected.
- **Deployment rules:** nothing before liftoff, a lockout after it, the main only after the drogue, a
  backup timer, and an early main if the altitude is lost during descent.
- The pad calibration finds which axis points up and removes the accelerometer offset.
- The **simulator is closed loop**: the computer's commands change the drag of the simulated rocket, so
  a missed command shows up as a hard landing.

```cpp
fc::FlightComputer computer;
computer.on_imu(t_us, x_g, y_g, z_g);   // as often as the IMU delivers
computer.on_baro(t_us, pressure_pa);
if (computer.drogue().happened) { /* fire */ }
```

## Run it

A C++17 compiler and `make` are enough.

```bash
make test        # unit and scenario tests
make sanitize    # the same with address and undefined-behaviour checks
make report      # rebuild docs/index.html (needs Python 3)
```

`cmake -B build && cmake --build build && ctest --test-dir build` also works.

To replay the real flights (downloads about 530 MB; the source states no licence, so the logs are not
stored here):

```bash
python3 scripts/fetch_flights.py
make build/replay
while read id _; do ./build/replay "$id" "data/$id.txt"; done < flights/list.txt
```

## Limits

Vertical flight only (no gyroscope). The simulator and the computer share one author and therefore
assumptions. All the real flights had working sensors. No hardware has run this code.

## License

MIT
