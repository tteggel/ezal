#!/usr/bin/env python3
"""Hardware-free RF regressions: python3 scripts/test_rf.py (requires NumPy)."""
import contextlib
import io
import itertools
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import rftest
import sunscan


class RadioTests(unittest.TestCase):
    def reader(self, data):
        radio = sunscan.Radio.__new__(sunscan.Radio)
        radio.proc = SimpleNamespace(stdout=io.BytesIO(data))
        radio.stderr = io.BytesIO(b"final radio diagnostic\n")
        radio.readings = []
        radio.error = None
        radio.lock = threading.Lock()
        radio.win = np.hanning(sunscan.NFFT).astype(np.float32)
        return radio

    def test_power_clipping_and_timestamp_cover_the_same_block(self):
        nfft, block = sunscan.NFFT, sunscan.BLOCK
        frame = np.random.default_rng(1).integers(-2000, 2001, 2 * nfft, dtype=np.int16)
        frame[-1] = 32767
        data = np.tile(frame, block // nfft)
        # The old leading slice sees only zeros and misses every clipped sample.
        data[:2 * nfft * 8] = 0
        radio = self.reader(data.tobytes())
        with patch.object(sunscan.time, "time", return_value=1000.0):
            radio._reader()
        self.assertEqual(len(radio.readings), 1)
        timestamp, power, clipped = radio.readings[0]
        x = frame.astype(np.float32) / 32768
        spectrum = np.abs(np.fft.fft((x[0::2] + 1j * x[1::2]) * radio.win)) ** 2
        c = nfft // 10
        expected = 10 * np.log10(np.median(np.fft.fftshift(spectrum)[c:-c]) * 120 / 128)
        self.assertAlmostEqual(power, expected, places=5)
        self.assertAlmostEqual(clipped, 120 / (2 * block))
        self.assertEqual(timestamp, 1000.0 - block / sunscan.SR / 2)

    def test_partial_block_is_discarded_and_diagnostic_is_retained(self):
        radio = self.reader(b"\x00" * (4 * sunscan.BLOCK - 1))
        radio._reader()
        self.assertEqual(radio.readings, [])
        self.assertIn("final radio diagnostic", radio.error)

    def test_stderr_larger_than_a_pipe_does_not_block_iq(self):
        popen = subprocess.Popen
        producer = (
            "import sys; "
            "sys.stderr.buffer.write(b'x' * 262144 + b'\\nfinal radio diagnostic\\n'); "
            "sys.stderr.flush(); "
            f"sys.stdout.buffer.write(b'\\x01\\x00' * {2 * sunscan.BLOCK}); "
            "sys.stdout.flush()"
        )
        def start(_cmd, **kwargs):
            return popen([sys.executable, "-c", producer], **kwargs)
        with patch.object(sunscan.subprocess, "Popen", side_effect=start):
            radio = sunscan.Radio(1699.3, 14)
        try:
            radio.proc.wait(timeout=5)
            radio.reader.join(timeout=5)
            self.assertFalse(radio.reader.is_alive())
            self.assertEqual(len(radio.readings), 1)
            self.assertIn("final radio diagnostic", radio.error)
        finally:
            radio.close()


class RunnerTests(unittest.TestCase):
    def test_dish_groups_share_baselines_and_summary_comparisons(self):
        for groups in itertools.permutations(("spur", "lna", "sky")):
            with self.subTest(groups=groups), tempfile.TemporaryDirectory() as directory:
                run = rftest.Runner(SimpleNamespace(dir=directory, gain=14, zoom=1700))
                def record(name, tuned, bias, _text, delay=0):
                    result = {
                        "floor_db": 13 if name == "ground" else 10 if bias else 0,
                        "level_dbfs": -20, "clip_pct": 0,
                        "line": (100, 20), "lines": [(100, 20, 0)],
                    }
                    run.rows.append((name, tuned, bias, result))
                    run.res[name] = result
                    return result
                output = io.StringIO()
                with patch.object(run, "test", side_effect=record), \
                        patch.object(run, "wifi_off_test"), contextlib.redirect_stdout(output):
                    for group in groups:
                        getattr(run, group)()
                    run.summary()
                names = [name for name, *_ in run.rows]
                self.assertEqual(names.count("sky_bias_on"), 1)
                self.assertEqual(names.count("sky_bias_off"), 1)
                self.assertNotIn("sky_1699.3", names)
                summary = output.getvalue()
                self.assertIn("LNA powered vs unpowered (bias on - off): +10.00 dB", summary)
                self.assertIn("ground - cold sky: +3.00 dB", summary)
                for tuning in ("1699.3", "1701", "1702.5"):
                    self.assertIn(f"{tuning} MHz -> +100 Hz 20.0 dB", summary)


class FakeRig:
    """Rotator, dashboard socket and radio for sunscan.run(), on one simulated clock.

    The beam points az_off and el_off deg of rotator below the feedback. Power
    is a 15 deg Gaussian beam on the sun plus ground pickup as the beam drops
    toward the horizon, with 2 % noise. A released axis coasts on for COAST
    seconds, as the installed rotator did in the 2026-12-13 scan (about 4 deg
    of azimuth and 1 deg of elevation)."""
    RATE = {"cw": ("az", 6.2), "ccw": ("az", -6.2), "up": ("el", 3.1), "down": ("el", -3.1)}
    COAST = {"az": 0.6, "el": 0.4}

    def __init__(self, site, az_off, el_off, start=1_797_076_800.0):   # 2026-12-12 12:00 UTC
        self.site, self.az_off, self.el_off = site, az_off, el_off
        self.now = start
        self.pos = {"az": 180.0, "el": 10.0}
        self.want = ()
        self.coast = {}                # axis -> (direction, time the coast ends)
        self.cond = threading.Condition()
        self.positions = [(start, 180.0, 10.0)]
        self.rng = np.random.default_rng(3)

    # stands in for sunscan's time module
    def time(self):
        return self.now

    def sleep(self, seconds):
        end = self.now + seconds
        while self.now < end - 1e-9:
            step = min(0.05, end - self.now)
            coasting = [d for d, until in self.coast.values() if self.now < until]
            for direction in set(self.want) | set(coasting):
                axis, rate = self.RATE[direction]
                self.pos[axis] += rate * step
            self.now += step
            self.positions.append((self.now, self.pos["az"], self.pos["el"]))

    # stands in for sunscan.Controller
    def state(self):
        held = {self.RATE[d][0]: d for d in self.want}
        return {"control": {"controller": True, "network_ready": True, "motion_fault": None,
                            "duty_startup_rest": False, "duty_remaining_ms": [600_000, 600_000],
                            "azimuth": held.get("az"), "elevation": held.get("el")},
                "feedback": {"health": "healthy", "azimuth_tenths": round(self.pos["az"] * 10),
                             "elevation_tenths": round(self.pos["el"] * 10)},
                "tracking": {"mode": "manual", "phase": "idle", "feedback_age_ms": 0}}

    def drive(self, directions):
        for d in set(self.want) - set(directions):
            axis = self.RATE[d][0]
            self.coast[axis] = (d, self.now + self.COAST[axis])
        self.want = tuple(directions)

    # stands in for sunscan.Radio
    def since(self, t0, t1):
        p = np.array(self.positions)
        lat, lon = self.site
        out = []
        for t in np.arange(t0, t1, 0.052):
            az = math.radians(np.interp(t, p[:, 0], p[:, 1]) - self.az_off)
            el = math.radians(np.interp(t, p[:, 0], p[:, 2]) - self.el_off)
            sun_az, sun_el = (math.radians(v) for v in sunscan.sun_apparent(lat, lon, t))
            cos_sep = math.sin(el) * math.sin(sun_el) + math.cos(el) * math.cos(sun_el) * math.cos(az - sun_az)
            sep = math.degrees(math.acos(max(-1.0, min(1.0, cos_sep))))
            power = 1 + 2 * math.exp(-4 * math.log(2) * (sep / 15) ** 2) + 1 / (1 + math.exp(math.degrees(el) / 5))
            power *= 1 + 0.02 * self.rng.standard_normal()
            out.append((float(t), 10 * math.log10(power), 0.0))
        return out


class SunScanSearchTests(unittest.TestCase):
    SITE = (51.44266, -2.84053)

    def scan(self, el_off, prior=sunscan.EL_OFFSET_DEG, az_off=1.5, az_prior=0.0):
        rig = FakeRig(self.SITE, az_off, el_off)
        a = SimpleNamespace(span_az=25.0, span_el=20.0, min_el=3.0, el_offset=prior,
                            az_offset=az_prior, freq=1701.0, gain=14)
        sweeps, fits, misses = [], [], []
        with patch.object(sunscan, "time", rig), contextlib.redirect_stdout(io.StringIO()):
            try:
                sunscan.run(a, self.SITE, rig, rig, sweeps, fits, misses)
                failure = None
            except sunscan.Abort as e:
                failure = str(e)
        return a, sweeps, fits, misses, failure

    def offsets(self, sweeps, fits):
        sun_el = np.median(np.concatenate([s["sun_el"] for s in sweeps]))
        az = np.mean([f["offset_deg"] for s, f in zip(sweeps, fits) if s["axis"] == "az"])
        el = np.mean([f["offset_deg"] for s, f in zip(sweeps, fits) if s["axis"] == "el"])
        return az / math.cos(math.radians(sun_el)), el

    def test_offset_reflector_beam_is_found_where_the_prior_expects_it(self):
        _, sweeps, fits, misses, failure = self.scan(el_off=25.7)
        self.assertIsNone(failure)
        self.assertEqual(misses, [])
        self.assertEqual([s["axis"] for s in sweeps], ["az", "el", "az", "el"])
        az, el = self.offsets(sweeps, fits)
        self.assertAlmostEqual(az, 1.5, delta=1.0)
        self.assertAlmostEqual(el, 25.7, delta=1.0)

    def test_an_azimuth_prior_centres_the_sweeps_on_a_large_feedback_error(self):
        # 2026-12-13: the beam was on the sun with the az feedback about 50 deg low.
        _, sweeps, fits, misses, failure = self.scan(el_off=25.7, az_off=-50.0, az_prior=-50.0)
        self.assertIsNone(failure)
        self.assertEqual(misses, [])
        az, el = self.offsets(sweeps, fits)
        self.assertAlmostEqual(az, -50.0, delta=1.0)
        self.assertAlmostEqual(el, 25.7, delta=1.0)

    def test_without_the_azimuth_prior_the_search_misses_a_large_error(self):
        _, _, _, _, failure = self.scan(el_off=25.7, az_off=-50.0)
        self.assertIn("no az sweep crossed the sun", failure)

    def test_a_sweep_leaves_the_other_axis_where_it_was_put(self):
        # Correcting the held axis mid-sweep overshot it by its coast: 4-5 deg of az.
        _, sweeps, _, misses, failure = self.scan(el_off=8.0)
        self.assertIsNone(failure)
        for s in sweeps + [s for s, _ in misses]:
            held = np.array(s["el"] if s["axis"] == "az" else s["az"])
            self.assertLessEqual(np.ptp(held), 0.15, f"{s['axis']} sweep moved the other axis")

    def test_search_steps_in_elevation_until_an_az_sweep_crosses_the_sun(self):
        # The prior is 17.7 deg high: the beam passes over the sun until the
        # search drops 10 deg.
        _, sweeps, fits, misses, failure = self.scan(el_off=8.0)
        self.assertIsNone(failure)
        self.assertEqual(len(misses), 2)
        self.assertTrue(all(not f["good"] for _, f in misses))
        az, el = self.offsets(sweeps, fits)
        self.assertAlmostEqual(az, 1.5, delta=1.0)
        self.assertAlmostEqual(el, 8.0, delta=1.0)

    def test_search_sweeps_alternate_and_the_az_pair_still_runs_both_ways(self):
        # Found by the second search sweep, which runs counter-clockwise.
        _, sweeps, fits, misses, failure = self.scan(el_off=40.0)
        self.assertIsNone(failure)
        self.assertEqual(len(misses), 1)
        az_sweeps = [s for s in sweeps if s["axis"] == "az"]
        self.assertLess(az_sweeps[0]["x"][-1], az_sweeps[0]["x"][0])
        self.assertGreater(az_sweeps[1]["x"][-1], az_sweeps[1]["x"][0])
        # No search sweep drives back to its start: each begins where the last
        # ended, give or take the coast at each end, not a sweep width away.
        ends = [s["az"][-1] for s, _ in misses]
        self.assertAlmostEqual(az_sweeps[0]["az"][0], ends[-1], delta=10.0)
        az, el = self.offsets(sweeps, fits)
        self.assertAlmostEqual(az, 1.5, delta=1.0)
        self.assertAlmostEqual(el, 40.0, delta=1.0)

    def test_a_search_that_never_crosses_the_sun_stops_and_saves_its_sweeps(self):
        a, sweeps, fits, misses, failure = self.scan(el_off=70.0)
        self.assertIn("no az sweep crossed the sun", failure)
        self.assertEqual(len(misses) + len(sweeps), len(sunscan.search_offsets(a, 15.5)))
        with tempfile.TemporaryDirectory() as out:
            a.out = out
            with contextlib.redirect_stdout(io.StringIO()):
                base = sunscan.report(a, self.SITE, sweeps, fits, misses, f"stopped: {failure}")
            with open(base + ".json") as f:
                saved = json.load(f)
            self.assertFalse(saved["complete"])
            self.assertEqual(len(saved["search_misses"]), len(misses))
            self.assertTrue(os.path.exists(base + ".png"))
            with open(base + ".txt") as f:
                self.assertIn("no az sweep crossed the sun", f.read())


if __name__ == "__main__":
    unittest.main()
