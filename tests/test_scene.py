"""Diagnostics for the public native scene loader, including older short records."""
from pathlib import Path
import os
import subprocess
import tempfile
import unittest

BINARY = Path(os.environ.get("PSIM2_BINARY", Path(__file__).resolve().parents[1] / "psim2/psim2")).resolve()


class SceneDiagnostics(unittest.TestCase):
    def test_shared_lane_change_footprint(self):
        # The lead vehicle spans both edges for three steps. Both edge
        # changers are active, even though the follower uses another lane.
        network = """STEP 1
TYPE car passenger length=20 maxSpeed=5 sigma=0
NETVERSION 1 20
NOINTERNAL 1
EDGE a normal A B -1 -
LANE a_0 a 0 5 100 3.2 8589934591 8589934591 8589934591 0,0;100,0
LANE a_1 a 1 5 100 3.2 8589934591 8589934591 8589934591 0,3.2;100,3.2
EDGE b normal B C -1 -
LANE b_0 b 0 5 100 3.2 8589934591 8589934591 8589934591 100,0;200,0
LANE b_1 b 1 5 100 3.2 8589934591 8589934591 8589934591 100,3.2;200,3.2
JUNC A dead_end - -
JUNC B priority a_0,a_1 -
REQ B 0 00 00 0
REQ B 1 00 00 0
JUNC C dead_end b_0,b_1 -
CONN a_0 b_0 - s M - -1 - 1 0
CONN a_1 b_1 - s M - -1 - 1 0
ROUTE through a b
VEH lead car through 0 0 5 99 max - current current
VEH follow car through 0 1 5 40 max - current current
"""
        traces = []
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            path = d / "span.psim2"
            path.write_text(network)
            for count in ("1", "4"):
                subprocess.run([BINARY, path, "--out", tmp + "/", "--end", "4", "--fcd",
                                "--threads", count, "--lc-single", "--parallel-min-vehicles", "0"],
                               cwd=d, check=True, capture_output=True, timeout=10)
                traces.append((d / "fcd.csv").read_bytes())
                stats = (d / "summary.txt").read_text()
                self.assertIn("lcScheduleConflicts 3\n", stats)
                self.assertIn("pool.lc calls=0 serial=3 ", stats)
        self.assertEqual(traces[0], traces[1])
        self.assertIn(b"lead,b_0,14.00", traces[0])


    def test_legacy_internal_lane_indices(self):
        fixture = Path(__file__).parent / "rail/waypoint.psim2"
        # Give the two internal paths one edge with two physical lanes,
        # both declared index zero, as in the published Bologna network.
        text = fixture.read_text().replace("EDGE :B_1 internal B B -1 -\n", "")
        text = text.replace(":B_1_0", ":B_0_1").replace("LANE :B_0_1 :B_1 ", "LANE :B_0_1 :B_0 ")
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "legacy.psim2"
            path.write_text(text)
            r = subprocess.run([BINARY, path, "--end", "2", "--out", d + "/"],
                               cwd=d, capture_output=True, text=True, timeout=5)
            self.assertEqual(r.returncode, 0, r.stderr)

    def test_railway_rerouter_records(self):
        fixture = Path(__file__).parent / "rail/waypoint.psim2"
        with tempfile.TemporaryDirectory() as d:
            scene = Path(d) / "rerouter.psim2"
            network = fixture.read_text().replace("JUNC B priority", "JUNC B rail_signal")
            network = network.replace("CONN ab_0 bc_0 :B_1_0 s M - -1", "CONN ab_0 bc_0 :B_1_0 s M B 0")
            scene.write_text(network + "\nTLS B rail_signal 0 0\nBUSSTOP platform ab_0 0 25 0\n"
                             "REROUTER dispatch 1 0 0 - ab\nRRINTERVAL dispatch 0 60\n"
                             "RROVERTAKE dispatch bc ab 30 -\nRRSTATION dispatch platform 1\n")
            result = subprocess.run([BINARY, scene, "--end", "1", "--out", d + "/"], cwd=d,
                                    capture_output=True, text=True, timeout=5)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_invalid_records(self):
        samples = [
            ("", 1, "EDGE"),
            ("# header\nLANE x", 2, "field 2"),
            ("LANE x nowhere 0 1 2 3 0 0 0 0,0", 1, "edge ID 'nowhere'"),
            ("EDGE e normal a b -1\nLANE l e 0 10oops 20 3 1 1 1 0,0;1,1", 2, "lane speed '10oops'"),
            ("STEP nan", 1, "step length 'nan'"),
            ("STEP 0", 1, "step length"),
            ("EDGE e normal a b -1", 1, "has no lanes"),
            ("EDGE e normal a b -1\nLANE a e 0 10 20 3 1 1 1 0,0;1,1\nLANE b e 0 10 20 3 1 1 1 0,0;1,1", 3, "out of order"),
            ("EDGE e internal a a -1\nLANE a e -1 10 20 3 1 1 1 0,0;1,1", 2, "out of order"),
            ("EDGE e internal a a -1\nLANE a e 1 10 20 3 1 1 1 0,0;1,1", 2, "out of order"),
            ("EDGE e normal a b -1\nTLS t static 0 0", 2, "has no phases"),
            ("ROUTE r", 1, "field 2"),
            ("TYPE t passenger sigma=wrong", 1, "sigma 'wrong'"),
            ("TYPE t rail\nRAILTYPE t ICE3 maxTraction=150", 2, "Undefined maxPower"),
            ("TYPE t rail\nRAILTYPE t ICE3 maxPower=4000", 2, "Undefined maxTraction"),
            ("TYPE t rail\nRAILTYPE t custom", 2, "Rail model type 'custom'"),
            ("TYPE t rail\nRAILTYPE t custom maxTraction=150 maxPower=4400", 2, "resistanceTable"),
            ("TYPE t rail\nRAILTYPE t ICE3 speedTable=0,30 tractionTable=12,inf", 2, "tractionTable"),
            ("TYPE t rail\nRAILTYPE t ICE3 speedTable=0,0 tractionTable=12,9", 2, "distinct"),
            ("TYPE t rail\nRAILTYPE t ICE3 massFactor=1.12bad", 2, "massFactor"),
            ("STOP missing @l,0,1 2 - 0", 1, "vehicle or flow 'missing'"),
            ("VEH car missing r 0 0 0 0 max", 1, "type or distribution ID 'missing'"),
        ]
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "scene"
            for data, line, field in samples:
                with self.subTest(data=data):
                    path.write_text(data + "\n")
                    result = subprocess.run([BINARY, path], cwd=d, capture_output=True, text=True, timeout=5)
                    self.assertEqual(result.returncode, 1)
                    self.assertIn(f"{path}:{line}:", result.stderr)
                    self.assertIn(field, result.stderr)


if __name__ == "__main__":
    unittest.main()
