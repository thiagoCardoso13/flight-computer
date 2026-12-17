# Plan

A flight computer for a hobby rocket, written in C++17: it detects liftoff, burnout, apogee and
landing from a barometer and an accelerometer, and decides when to open the parachutes.
It is a study project. It has not flown and must not be used to fly anything.

## Constraints

- The flight core uses no heap, no exceptions and no RTTI, so it can run on a microcontroller.
- Host tools (simulator, log replay) may use the standard library freely.
- No dependencies: a compiler and `make` are enough. CMake is also provided.

## Phases

0. Repository, build, CI.
1. Filters and altitude/velocity estimator, with unit tests.
2. Flight state machine and deployment rules.
3. Closed-loop simulator: the computer's commands change the simulated rocket.
4. Fault injection over many seeded flights.
5. Replay of real flight logs. Thresholds are frozen and the protocol is committed first.
6. Report on GitHub Pages.
