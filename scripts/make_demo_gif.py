#!/usr/bin/env python3
"""Renders docs/demo.gif from the simulated flight in docs/trace.csv.

Needs Pillow (not a runtime dependency). Uses a macOS font when present.
"""
import csv
import pathlib
import sys

from PIL import Image, ImageDraw, ImageFont

DOCS = pathlib.Path(__file__).resolve().parent.parent / "docs"
W, H = 1200, 675
BG, WHITE, GREY, GRID = "#0d1117", "#e6edf3", "#8b949e", "#30363d"
BLUE, ORANGE, GREEN = "#58a6ff", "#ff8c42", "#3fb950"


def font(size):
    path = "/System/Library/Fonts/Menlo.ttc"
    if pathlib.Path(path).exists():
        return ImageFont.truetype(path, size)
    return ImageFont.load_default(size)


def main():
    with open(DOCS / "trace.csv", newline="") as f:
        data = [r for r in csv.DictReader(f) if -3 <= float(r["t"]) <= 115]
    top = max(float(r["true_alt"]) for r in data) * 1.15
    t0, t1 = float(data[0]["t"]), float(data[-1]["t"])
    x0, x1, y0, y1 = 130, 1140, 600, 160

    def xy(r, key="true_alt"):
        x = x0 + (x1 - x0) * (float(r["t"]) - t0) / (t1 - t0)
        return x, y0 - (y0 - y1) * max(float(r[key]), 0) / top

    def frame(n):
        img = Image.new("RGB", (W, H), BG)
        d = ImageDraw.Draw(img)
        d.text((56, 32), "Flight computer in C++", fill=WHITE, font=font(34))
        d.text((56, 86), "Simulated flight, barometer returning random spikes", fill=GREY, font=font(20))
        for i in range(5):
            v = top / 4 * i
            y = y0 - (y0 - y1) * i / 4
            d.line([(x0, y), (x1, y)], fill=GRID)
            d.text((x0 - 12, y), f"{v:.0f} m", fill=GREY, font=font(16), anchor="rm")
        shown = data[: n + 1]
        d.line([xy(r) for r in shown], fill=BLUE, width=6)
        d.line([xy(r, "est_alt") for r in shown], fill=ORANGE, width=2)
        seen = None
        for r in shown:
            if r["phase"] != seen and r["phase"] in ("drogue", "main"):
                x, y = xy(r)
                d.ellipse([x - 8, y - 8, x + 8, y + 8], fill=GREEN)
                d.text((x + 16, y - 26), f"{r['phase']} parachute", fill=GREEN, font=font(20))
            seen = r["phase"]
        now = shown[-1]
        d.text((1140, 40), f"phase: {now['phase']}", fill=GREEN, font=font(26), anchor="ra")
        d.text((1140, 86), f"{max(float(now['est_alt']), 0):.0f} m", fill=ORANGE, font=font(26), anchor="ra")
        d.text((x0, 628), "blue: true altitude    orange: computer's estimate", fill=GREY, font=font(18))
        return img

    frames = [frame(n) for n in range(5, len(data), 14)] + [frame(len(data) - 1)]
    frames[0].save(DOCS / "demo.gif", save_all=True, append_images=frames[1:],
                   duration=[90] * (len(frames) - 1) + [3000], loop=0, optimize=True)
    if len(sys.argv) > 1:
        frames[-1].save(sys.argv[1], quality=90)


if __name__ == "__main__":
    main()
