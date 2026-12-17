#!/usr/bin/env python3
"""Builds docs/index.html from the result files. Standard library only.

Run `make report`, which first produces docs/trace.csv from the simulator.
"""
import csv
import html
import pathlib

DOCS = pathlib.Path(__file__).resolve().parent.parent / "docs"
REPO = "https://github.com/thiagoCardoso13/flight-computer"


def rows(name):
    with open(DOCS / name, newline="") as f:
        return list(csv.DictReader(f))


def table(head, body):
    cells = "".join(f"<th>{html.escape(h)}</th>" for h in head)
    lines = "".join(
        "<tr>" + "".join(f"<td>{c}</td>" for c in row) + "</tr>" for row in body
    )
    return f'<div class="scroll"><table><tr>{cells}</tr>{lines}</table></div>'


def flight_chart():
    trace = rows("trace.csv")
    trace = [r for i, r in enumerate(trace) if i % 3 == 0]
    ts = [float(r["t"]) for r in trace]
    top = max(float(r["true_alt"]) for r in trace) * 1.12
    w, h, left, bottom = 760, 320, 60, 36

    def x(t):
        return left + (t - ts[0]) / (ts[-1] - ts[0]) * (w - left - 10)

    def y(v):
        return h - bottom - max(v, 0.0) / top * (h - bottom - 14)

    def line(key, cls):
        pts = " ".join(f"{x(float(r['t'])):.1f},{y(float(r[key])):.1f}" for r in trace)
        return f'<polyline class="{cls}" points="{pts}"/>'

    parts = [f'<svg viewBox="0 0 {w} {h}" role="img" aria-label="Altitude over time">']
    for i in range(5):
        v = top / 4 * i
        parts.append(f'<line class="grid" x1="{left}" x2="{w - 10}" y1="{y(v):.1f}" y2="{y(v):.1f}"/>')
        parts.append(f'<text x="{left - 6}" y="{y(v) + 4:.1f}" text-anchor="end">{v:.0f} m</text>')
    for s in range(0, int(ts[-1]) + 1, 20):
        parts.append(f'<text x="{x(s):.1f}" y="{h - 12}" text-anchor="middle">{s} s</text>')
    parts.append(line("true_alt", "truth"))
    parts.append(line("est_alt", "estimate"))
    previous = None
    for r in trace:
        if r["phase"] != previous and r["phase"] in ("drogue", "main"):
            label = "drogue" if r["phase"] == "drogue" else "main"
            px, py = x(float(r["t"])), y(float(r["true_alt"]))
            parts.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="4"/>')
            parts.append(f'<text x="{px + 7:.1f}" y="{py - 7:.1f}">{label}</text>')
        previous = r["phase"]
    parts.append("</svg>")
    return "".join(parts)


def campaign_table(name):
    body = []
    for r in rows(name):
        body.append([
            r["fault"],
            f'{r["safe"]} / {r["flights"]}',
            f'{float(r["delay_median_s"]):+.2f} s',
            f'{float(r["delay_p5_s"]):+.2f} to {float(r["delay_p95_s"]):+.2f} s',
        ])
    return table(["Injected fault", "Safe flights", "Drogue after apogee (median)", "5th to 95th percentile"], body)


def totals(name):
    data = rows(name)
    return sum(int(r["safe"]) for r in data), sum(int(r["flights"]) for r in data)


def real_table(name):
    body = []
    for r in rows(name):
        ok = all(r[k] == "1" for k in ("pass_liftoff", "pass_drogue", "pass_pad", "pass_main"))
        body.append([
            html.escape(r["id"]),
            f'{r["ref_apogee_m"]} m',
            f'{float(r["drogue_delay_s"]):+.2f} s',
            f'{r["main_alt_m"]} m',
            "pass" if ok else '<b class="fail">fail</b>',
        ])
    return table(["Flight", "Apogee", "Drogue after apogee", "Main at", "Result"], body)


def passed(name):
    data = rows(name)
    good = sum(all(r[k] == "1" for k in ("pass_liftoff", "pass_drogue", "pass_pad", "pass_main")) for r in data)
    return good, len(data)


def main():
    safe, flights = totals("campaign.csv")
    first, n = passed("real_flights.csv")
    after, _ = passed("real_flights_after_fix.csv")
    old_safe, old_flights = totals("campaign_before_fix.csv")
    page = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Flight computer: test report</title>
<style>
:root {{ color-scheme: light dark; --fg:#1b1f24; --bg:#fff; --mute:#66707a; --line:#d8dde3; --a:#1f6feb; --b:#d9480f; }}
@media (prefers-color-scheme: dark) {{ :root {{ --fg:#e6edf3; --bg:#0d1117; --mute:#8b949e; --line:#30363d; --a:#58a6ff; --b:#ff8c42; }} }}
body {{ font: 16px/1.55 system-ui, sans-serif; color: var(--fg); background: var(--bg); max-width: 820px; margin: 0 auto; padding: 24px; }}
a {{ color: var(--a); }} h1 {{ line-height: 1.2; }} h2 {{ margin-top: 2em; }}
.scroll {{ overflow-x: auto; }} table {{ border-collapse: collapse; width: 100%; font-size: 14px; }}
th, td {{ text-align: left; padding: 6px 10px; border-bottom: 1px solid var(--line); white-space: nowrap; }}
.fail {{ color: var(--b); }}
svg {{ width: 100%; height: auto; }} svg text {{ fill: var(--mute); font-size: 12px; }}
svg .grid {{ stroke: var(--line); }} svg circle {{ fill: var(--fg); }}
svg polyline {{ fill: none; stroke-width: 2; }} svg .truth {{ stroke: var(--a); }}
svg .estimate {{ stroke: var(--b); stroke-dasharray: 5 4; }}
.key span {{ margin-right: 16px; }} .key i {{ display:inline-block; width:18px; height:3px; vertical-align:middle; margin-right:6px; }}
.note {{ color: var(--mute); font-size: 14px; }}
</style></head><body>
<h1>A flight computer for a hobby rocket</h1>
<p>C++17, no heap, no exceptions. It reads a barometer and an accelerometer, finds liftoff, apogee
and landing, and decides when to open two parachutes. A study project: it has never flown.
<a href="{REPO}">Source code</a></p>

<h2>One simulated flight, with the barometer returning random spikes</h2>
{flight_chart()}
<p class="key"><span><i style="background:var(--a)"></i>true altitude</span>
<span><i style="background:var(--b)"></i>computer's estimate</span></p>
<p class="note">About one reading in fifty is wrong by as much as two kilometres. The estimate stays on
the true altitude, the drogue opens at the top and the main near 150 m.</p>

<h2>Fault injection: {safe:,} of {flights:,} flights safe</h2>
<p>Random rockets, one fault each, on random seeds that were not used while writing the code.
Safe means both parachutes commanded in flight, the drogue below 45 m/s and a landing below 9 m/s.</p>
{campaign_table("campaign.csv")}
<p class="note">The first run on unseen seeds gave {old_safe:,} of {old_flights:,}. It exposed two
bugs: a bad first barometer reading stayed as ground level for good, and a slow rocket whose motor
burnout was missed had no apogee check. Both are fixed and have tests; the table above uses new seeds.</p>

<h2>Real flights: {first} of {n} on the first run, {after} of {n} after the fixes</h2>
<p>Logs of 12 flights of 4 rockets from the
<a href="https://pages.hmc.edu/spjut/AdvRoc/FlightData.md.html">Harvey Mudd E178 flight data page</a>,
replayed through the computer. No threshold was tuned on them, and the
<a href="{REPO}/blob/main/docs/VALIDATION_PROTOCOL.md">pass criteria</a> were committed before the first run.</p>
<h3>First run</h3>
{real_table("real_flights.csv")}
<h3>After the two fixes</h3>
{real_table("real_flights_after_fix.csv")}
<p class="note">The reference apogee comes from the same barometer, using the whole log. It measures
how well the computer works in real time, not how accurate the sensor is. In
adv-j530-20220611 the barometer shows a bump of a few metres about two seconds after the top, and
the reference picks the bump; the computer fired at the first peak. It still counts as a fail.</p>

<h2>Limits</h2>
<ul>
<li>Vertical flight only: no gyroscope, so a strongly arcing flight is not modelled.</li>
<li>The simulator and the computer were written by the same person, so they share assumptions.</li>
<li>The real flights all had working sensors: the fault handling is tested in simulation only.</li>
<li>No hardware yet. CI compiles the core for a Cortex-M4 but nothing runs it on a board.</li>
</ul>
</body></html>
"""
    (DOCS / "index.html").write_text(page)
    print("wrote docs/index.html")


if __name__ == "__main__":
    main()
