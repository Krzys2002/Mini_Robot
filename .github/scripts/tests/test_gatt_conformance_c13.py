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


class FakeClock:
    """Host clock that advances only when the code under test sleeps or writes."""

    def __init__(self, now=START):
        self.now = now

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class NullLog:
    def __init__(self):
        self.lines = []

    def write(self, source, text):
        self.lines.append((source, text))


class C13WriteLoadTests(unittest.TestCase):
    def run_load(self, write, clock=None):
        clock = clock or FakeClock()
        start, writes, write_max_s, error = conformance.serial_pause_load(
            write, END - START, NullLog(), clock=clock, sleep=clock.sleep)
        return start, clock.now, writes, write_max_s, error

    def test_steady_telemetry_and_failing_first_write_fails(self):
        attempts = []

        def write(i):
            attempts.append(i)
            raise OSError("write failed")

        start, end, writes, write_max_s, error = self.run_load(write)
        self.assertEqual(attempts, [0])  # No more writes after the first failure.
        self.assertGreaterEqual(end, START + 30.0)  # The pause still runs to its end.
        self.assertEqual(writes, 0)
        times = steady(start, end)
        self.assertTrue(conformance.c13_silence_ok(times, start, end))
        passed, reason = conformance.c13_verdict(times, start, end, writes, write_max_s, error)
        self.assertFalse(passed)
        self.assertIn("write load incomplete", reason)
        self.assertIn("OSError", reason)

    def test_write_failing_later_fails(self):
        def write(i):
            if i == 100:
                raise OSError("write failed")

        start, end, writes, write_max_s, error = self.run_load(write)
        self.assertEqual(writes, 100)
        passed, _ = conformance.c13_verdict(steady(start, end), start, end, writes, write_max_s, error)
        self.assertFalse(passed)

    def test_no_write_sent_fails(self):
        passed, reason = conformance.c13_verdict(steady(START, END), START, END, 0, 0.0, None)
        self.assertFalse(passed)
        self.assertIn("no write sent", reason)

    def test_full_write_load_and_steady_telemetry_passes(self):
        start, end, writes, write_max_s, error = self.run_load(lambda i: None)
        self.assertIsNone(error)
        self.assertGreaterEqual(writes, 299)
        self.assertEqual(
            conformance.c13_verdict(steady(start, end), start, end, writes, write_max_s, error), (True, "ok"))

    def test_full_write_load_and_silent_telemetry_fails(self):
        start, end, writes, write_max_s, error = self.run_load(lambda i: None)
        passed, reason = conformance.c13_verdict(
            [start + 0.05, start + 0.15], start, end, writes, write_max_s, error)
        self.assertFalse(passed)
        self.assertIn("silent", reason)

    def test_one_blocked_write_fails(self):
        clock = FakeClock()

        def write(i):
            if i == 5:
                clock.sleep(29.0)

        start, end, writes, write_max_s, error = self.run_load(write, clock)
        self.assertIsNone(error)
        passed, reason = conformance.c13_verdict(steady(start, end), start, end, writes, write_max_s, error)
        self.assertFalse(passed)
        self.assertIn("a write took 29.000 s", reason)

    def test_too_few_writes_fails(self):
        clock = FakeClock()
        start, end, writes, write_max_s, error = self.run_load(lambda i: clock.sleep(0.25), clock)
        self.assertLess(write_max_s, 0.3)  # No single write is slow enough to fail on its own.
        passed, reason = conformance.c13_verdict(steady(start, end), start, end, writes, write_max_s, error)
        self.assertFalse(passed)
        self.assertIn("at least 150 needed", reason)


if __name__ == "__main__":
    unittest.main()
