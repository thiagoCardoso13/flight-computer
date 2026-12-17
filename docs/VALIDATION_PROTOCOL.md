# Real flight protocol

Committed before the flight computer ever processed a real log.

## Data

Teensy logger files from the Harvey Mudd E178 flight data page
(https://pages.hmc.edu/spjut/AdvRoc/FlightData.md.html): 12 flights of 4 rockets, listed in
`flights/list.txt`. No licence is stated, so no log is stored here. The GPS-only flight on that
page is left out because it has no accelerometer.

What was already known: the file format, and that the `ya` axis points up, from the first rows on
the pad of four logs and from an earlier project of mine that read apogee heights from these logs.
No threshold in the flight computer was chosen with them; all were set on the simulator.

## Run

The computer at the commit that adds this file, default `Config`, fed every `ICM` and `MS5` line in
file order. Nothing is changed and re-run to improve a result. If a change is needed to fix a bug,
both results are reported.

## Reference (computed offline, using the whole log)

- Liftoff: first of 50 consecutive accelerometer samples above 2 g.
- Apogee: highest point of the barometric altitude after a 5-sample median and a 0.5 s centred
  average. Time = middle of the stretch within 1 m of the highest point.

The reference comes from the same barometer the computer reads, so it measures how well the
computer works in real time, not how accurate the sensor is.

## Pass criteria, per flight

1. Liftoff detected within 0.5 s of the reference.
2. Drogue commanded between 1 s before and 2 s after reference apogee.
3. No deployment command before liftoff.
4. Main commanded after the drogue, when the log goes below 150 m on the way down; otherwise the
   result is "not in log".
