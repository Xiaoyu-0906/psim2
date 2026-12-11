"""Diagnostics for the public native scene loader, including older short records."""
from pathlib import Path
import os
import subprocess
import tempfile
import unittest

BINARY = Path(os.environ.get("PSIM2_BINARY", Path(__file__).resolve().parents[1] / "psim2/psim2")).resolve()


class SceneDiagnostics(unittest.TestCase):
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
