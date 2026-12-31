"""Test the stated independent-run margins with no simulated traffic."""
import importlib.util
from pathlib import Path
import sys
import unittest


@unittest.skipUnless(importlib.util.find_spec("numpy"), "statistical comparisons require NumPy")
class CityMetrics(unittest.TestCase):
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
