"""Traffic comparisons require observations and a shared measurement unit."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("sumotest", HERE / "tools/sumotest.py")
sumotest = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(sumotest)
BEST = importlib.util.spec_from_file_location("bestcompare", HERE / "tools/bestcompare.py")
bestcompare = importlib.util.module_from_spec(BEST)
BEST.loader.exec_module(bestcompare)


class ObservationComparison(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        for side in ("S", "P"):
            (self.root / side).mkdir()

    def test_missing_walking_output_is_not_a_statistical_pass(self):
        source = self.root / "trips.xml"
        source.write_text('<tripinfos><personinfo id="p"><walk arrival="10" duration="10" routeLength="12" '
                          'timeLoss="1" waitingTime="0"/></personinfo></tripinfos>')
        empty = sumotest.trip_means(source, False)
        active = dict(empty, **sumotest.walk_means(source, False))
        self.assertIsNone(sumotest.walk_means(self.root / "missing.csv", True))
        for a, b in (([empty, empty], [empty, empty]), ([empty, active], [empty, empty]),
                     ([active, active], [active, empty]), ([active], [active])):
            self.assertTrue(sumotest.compare_means(a, b).startswith("INCONCLUSIVE "))
        self.assertTrue(sumotest.compare_means([active] * 2, [active] * 2).startswith("OK "))
        slow = dict(active, **{"walk.duration": 12.})
        self.assertTrue(sumotest.compare_means([active] * 2, [slow] * 2).startswith("CHECK "))

    def test_process_wall_is_distinct_from_engine_time(self):
        folder = self.root / "P1"
        folder.mkdir()
        for f in ("tripinfo", "summary", "edgedata"):
            (folder / (f + ".csv")).write_text("")
        (folder / "wall.txt").write_text("12.5\n")
        (folder / "summary.txt").write_text(
            "wall 9.5\nteleported 0\nteleJam 0\nteleYield 0\nteleWrongLane 0\ninserted 0\n")
        run = bestcompare.read_psim(1, self.root)
        self.assertEqual((run["wall"], run["engineWall"]), (12.5, 9.5))
        self.assertEqual(bestcompare.edge_table({(0, "A"): (40, 20, 60, 180)}, 20)[0, "A"], (40, 3., .05))

    def compare(self, a, b):
        for side, body in (("S", a), ("P", b)):
            (self.root / side / "observed-tls.xml").write_text(f"<tlsStates>{body}</tlsStates>")
        return sumotest.compare_switches(self.root)

    def test_compare_each_signal_at_each_time(self):
        a = '<tlsState time="0.00" id="A" phase="0" programID="day" state="Gr" name="go"/>'
        b = '<tlsState time="0.00" id="B" phase="0" programID="day" state="rG"/>'
        c = a.replace("0.00", "4.00").replace("day", "night")
        self.assertEqual(self.compare(a + b + c, b + a + c), 3)
        for changed in (a, a + a + b + c, a + b + c + a,
                        (a + b + c).replace("night", "rain"),
                        (a + b + c).replace("4.00", "4.01"),
                        (a + b + c).replace("Gr", "GG"),
                        (a + b + c).replace('phase="0"', 'phase="1"'),
                        (a + b + c).replace(' name="go"', "")):
            with self.assertRaises(ValueError):
                self.compare(a + b + c, changed)
        with self.assertRaisesRegex(ValueError, "no signal states"):
            self.compare("", "")


if __name__ == "__main__":
    unittest.main()
