"""Test the stated independent-run margins with no simulated traffic."""
from collections import Counter
import importlib.util
from pathlib import Path
import sys
import unittest


@unittest.skipUnless(importlib.util.find_spec("numpy"), "statistical comparisons require NumPy")
class CityMetrics(unittest.TestCase):
    def test_two_bridge_waves_and_sample_split(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        try:
            from tools.city_compare import bridge_trips, grid_trips, seed_pairs
        finally:
            sys.path.pop(0)
        trips = list(bridge_trips())
        self.assertEqual(trips, list(bridge_trips()))
        self.assertEqual(len(trips), len(list(grid_trips())))
        self.assertEqual(Counter(t for t, _, _ in trips), {40 * i: 80 for i in range(6)})
        self.assertEqual(set(Counter((t, start) for t, start, _ in trips).values()), {20})
        self.assertEqual({(a[0], b[0]) for _, a, b in trips}, {("A", "F"), ("G", "B")})
        seen = set()
        for scenario in ("grid", "bridges"):
            for pilot, confirm in ((False, False), (False, True), (True, False)):
                if scenario == "grid" and pilot:
                    continue  # the legacy pilot uses the first two diagnostic seeds
                pairs = seed_pairs(scenario, pilot, confirm)
                self.assertEqual(len(pairs), 160 if confirm else 2 if pilot else 20)
                for left, right in pairs:
                    self.assertNotEqual(left, right)
                    self.assertNotIn(left, seen)
                    self.assertNotIn(right, seen)
                    seen.update((left, right))

    def test_fixed_margins_and_inconclusive_interval(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        try:
            from tools.city_compare import primary
        finally:
            sys.path.pop(0)

        def group(completions, average, p95):
            return [dict(completion=r, duration=average, p95=p95) for r in completions]

        baseline = group([.8] * 20, 100, 200)
        self.assertTrue(all(r["verdict"] == "within" for r in primary(baseline, baseline).values()))
        fast = group([.799] * 20, 90, 208)
        report = primary(baseline, fast)
        self.assertEqual(report["completion"]["verdict"], "within")
        self.assertEqual(report["duration"]["verdict"], "outside")
        self.assertEqual(report["p95"]["verdict"], "within")
        uncertain = group([.6, 1.] * 10, 101, 220)
        report = primary(baseline, uncertain)
        self.assertEqual(report["completion"]["verdict"], "inconclusive")
        self.assertEqual(report["p95"]["verdict"], "outside")
        self.assertGreater(report["p95"]["upperContrast90"][0], 0)
        # Uncertainty on the reference side must enter both contrasts.
        noisy = [dict(completion=.8, duration=r, p95=200) for r in [60, 140] * 10]
        result = primary(noisy, baseline)["duration"]
        self.assertEqual(result["verdict"], "inconclusive")
        lo, hi = result["lowerContrast90"], result["upperContrast90"]
        self.assertGreater(hi[1] - hi[0], lo[1] - lo[0])


if __name__ == "__main__":
    unittest.main()
