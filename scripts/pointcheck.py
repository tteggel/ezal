#!/usr/bin/env python3
"""Measure the RFOne's noise power with the dish held at fixed positions.

Runs on the decoder Pi next to sunscan.py, whose controller and radio code it
uses. The first position is the reference: the dish returns to it between the
others, and each other position is reported against the reference readings
either side of it, so gain drift during the run cancels.

It tells a fixed source from the sun: a sweep peak that is still there with the
sun down or behind the hill was never the sun. On 2026-12-13 this showed that
the scan peak at az 203, el 26 had gone with the sun.

The coax stays connected. Release dashboard control first.
Without --go it only checks the controller and prints the plan.

  python3 pointcheck.py --site LAT LON --go 203,26 203,45 160,26 250,26
"""
import argparse
import sys
import time

import numpy as np

import sunscan as ss
from rftest import site_from_env


def position_arg(text):
    try:
        az, el = (float(v) for v in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected AZ,EL, got {text!r}")
    if not (0 <= az <= 450 and 0 <= el <= 85):
        raise argparse.ArgumentTypeError(f"{text}: az must be 0-450 and el 0-85")
    return az, el


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("positions", nargs="+", type=position_arg, metavar="AZ,EL",
                   help="feedback positions; the first is the reference")
    p.add_argument("--go", action="store_true", help="move the dish and measure (default: check only)")
    p.add_argument("--controller", default="ezal.legge.tt", help="host[:port] of the dashboard")
    p.add_argument("--site", type=float, nargs=2, metavar=("LAT", "LON"))
    p.add_argument("--freq", type=float, default=1701.0, help="MHz (default 1701)")
    p.add_argument("--gain", type=int, default=14, help="sensitivity gain (default 14)")
    p.add_argument("--dwell", type=float, default=30.0, help="seconds measured at each position")
    p.add_argument("--warmup", type=float, default=60.0,
                   help="seconds to let the LNA settle after the bias-tee comes on (default 60)")
    a = p.parse_args()
    site = a.site or site_from_env()
    if not site:
        sys.exit("need --site LAT LON (no .env found)")

    ref, others = a.positions[0], a.positions[1:]
    visits = [("ref", ref)]
    for i, pos in enumerate(others, 1):
        visits += [(f"pos{i}", pos), ("ref", ref)]

    ctl = radio = None
    rows = []
    failure = None
    try:
        ctl = ss.Controller(a.controller)
        tel = ctl.wait_telemetry()
        sun_az, sun_el = ss.sun_apparent(*site, time.time())
        duty = tel["control"]["duty_remaining_ms"]
        print(f"sun: az {sun_az:.1f}, el {sun_el:.1f}; duty left {duty[0] / 1000:.0f}/{duty[1] / 1000:.0f} s")
        print("plan: " + " -> ".join(f"{n} ({az:g},{el:g})" for n, (az, el) in visits)
              + f", {a.dwell:g} s each after a {a.warmup:g} s warm-up")
        ss.check_motion_allowed(tel)
        if not a.go:
            print("check only: run again with --go to measure")
            return
        radio = ss.Radio(a.freq, a.gain)
        radio.wait_ready()
        radio.warm_up(a.warmup)
        ctl.take_control()
        for name, target in visits:
            ss.goto(ctl, target)
            az, el = ss.settle(ctl)
            t0 = time.time()
            time.sleep(a.dwell)
            p_db = np.array([v for _, v, _ in radio.since(t0, time.time())])
            half = len(p_db) // 2
            drift = np.median(p_db[half:]) - np.median(p_db[:half])
            rows.append((name, az, el, float(np.median(p_db))))
            print(f"{name:5s}  az {az:6.1f}  el {el:5.1f}  power {np.median(p_db):7.2f} dB  "
                  f"sd {np.std(p_db):.3f}  drift {drift:+.2f} dB over {a.dwell:g} s", flush=True)
    except (ss.Abort, OSError) as e:
        failure = f"stopped: {e}"
    except KeyboardInterrupt:
        failure = "stopped: interrupted"
    finally:
        if ctl:
            ctl.close()
        if radio:
            radio.close()

    refs = [r[3] for r in rows if r[0] == "ref"]
    if len(refs) >= 2:
        print(f"\nreference readings: {', '.join(f'{v:.2f}' for v in refs)} dB "
              f"(spread {max(refs) - min(refs):.2f} dB)")
        for i, r in enumerate(rows):
            near = [rows[j][3] for j in (i - 1, i + 1) if 0 <= j < len(rows) and rows[j][0] == "ref"]
            if r[0] != "ref" and near:
                print(f"{r[0]} at ({r[1]:.1f}, {r[2]:.1f}) minus the reference readings either side: "
                      f"{r[3] - np.mean(near):+.2f} dB")
    if failure:
        sys.exit(failure)


if __name__ == "__main__":
    main()
