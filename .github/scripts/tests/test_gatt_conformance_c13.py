"""C13 serial-pause silence predicate of the GATT conformance script (#315), without hardware."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest

SCRIPT = (Path(__file__).resolve().parents[3]
          / "Mini_Robot/firmware/codecell-c6/scripts/gatt_conformance_host.py")


def load_script():
    # The script imports pyserial at module level; the predicate does not use it.
    sys.modules.setdefault("serial", types.ModuleType("serial"))
    spec = importlib.util.spec_from_file_location("gatt_conformance_host", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


conformance = load_script()
START, END = 100.0, 130.0  # A 30 s pause on the host clock.


def steady(start, end, period=0.1, offset=0.05):
    times, t = [], start + offset
    while t <= end:
        times.append(t)
        t += period
    return times


class C13SilenceTests(unittest.TestCase):
    def test_early_frames_then_silence_fails(self):
        times = [START + 0.05, START + 0.15]
        self.assertFalse(conformance.c13_silence_ok(times, START, END))
        gap, where = max(conformance.pause_gaps(times, START, END), key=lambda g: g[0])
        self.assertEqual(where, "end")
        self.assertAlmostEqual(gap, 29.85)

    def test_silence_then_late_frames_fails(self):
        times = [END - 0.15, END - 0.05]
        self.assertFalse(conformance.c13_silence_ok(times, START, END))
        self.assertEqual(max(conformance.pause_gaps(times, START, END), key=lambda g: g[0])[1], "start")

    def test_no_frames_fails(self):
        self.assertEqual(conformance.pause_gaps([], START, END), [(END - START, "whole")])
        self.assertFalse(conformance.c13_silence_ok([], START, END))

    def test_single_frame_mid_pause_fails(self):
        self.assertFalse(conformance.c13_silence_ok([START + 15.0], START, END))

    def test_stall_between_frames_fails(self):
        times = steady(START, START + 10.0) + steady(START + 12.0, END)
        self.assertFalse(conformance.c13_silence_ok(times, START, END))

    def test_steady_telemetry_passes(self):
        self.assertTrue(conformance.c13_silence_ok(steady(START, END), START, END))

    def test_frames_outside_the_pause_are_ignored(self):
        times = [START - 0.05] + steady(START, END) + [END + 0.05]
        gaps = conformance.pause_gaps(times, START, END)
        self.assertTrue(all(gap >= 0 for gap, _ in gaps))
        self.assertTrue(conformance.c13_silence_ok(times, START, END))
        self.assertFalse(conformance.c13_silence_ok([START - 0.05, END + 0.05], START, END))


if __name__ == "__main__":
    unittest.main()
