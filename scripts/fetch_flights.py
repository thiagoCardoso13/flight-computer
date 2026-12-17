#!/usr/bin/env python3
"""Downloads the flight logs listed in flights/list.txt into data/ (about 530 MB).

The source states no licence, so the files are never committed.
Source: https://pages.hmc.edu/spjut/AdvRoc/FlightData.md.html
"""
import pathlib
import urllib.parse
import urllib.request

BASE = "https://pages.hmc.edu/spjut/AdvRoc/FlightData/"
ROOT = pathlib.Path(__file__).resolve().parent.parent


def main():
    out = ROOT / "data"
    out.mkdir(exist_ok=True)
    for line in (ROOT / "flights" / "list.txt").read_text().split("\n"):
        if not line.strip():
            continue
        flight, remote = line.split()
        target = out / f"{flight}.txt"
        if target.exists():
            continue
        print("downloading", flight)
        part = target.with_suffix(".part")
        urllib.request.urlretrieve(BASE + urllib.parse.quote(remote), part)
        part.rename(target)


if __name__ == "__main__":
    main()
