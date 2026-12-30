"""Check raw switch records independently of the number of cars in the scene."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import ROOT, SUMO, LAUNCHER, rows


class SwitchOutput(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        net = ET.parse(ROOT / "examples/signal/road.net.xml")
        signal = net.find("tlLogic")
        signal[0].attrib.update(duration="2", name="A and B")
        signal.insert(1, ET.Element("phase", duration="1", state=signal[0].get("state"), name="other"))
        net.write(self.d / "net.xml")
        self.extra = self.d / "input.xml"
        self.extra.write_text('<additional><timedEvent type="SaveTLSSwitchStates" dest="history.xml.gz"/>'
                              '<timedEvent type="SaveTLSProgram" source="B1" dest="program.xml"/></additional>')

    def run_cmd(self, cmd, *, fail=False):
        result = subprocess.run(list(map(str, cmd)), env=self.env, cwd=self.d, capture_output=True,
                                text=True, timeout=45)
        if fail:
            self.assertNotEqual(result.returncode, 0, result.stdout)
        else:
            self.assertEqual(result.returncode, 0, result.stderr)
        return result.stderr

    def record(self, binary, *args):
        self.run_cmd([binary, "-n", "net.xml", "-a", self.extra, "-e", 104, "--no-step-log",
                      "--step-length", 0.5, *args])
        return rows(self.d / "history.xml.gz"), rows(self.d / "program.xml")

    @unittest.skipUnless(SUMO, "requires SUMO 1.28")
    def test_reference_and_resume(self):
        expected, duration = self.record(SUMO)
        self.assertGreater(len(expected), 5)
        self.assertEqual(expected[0][1]["name"], "A and B")
        self.assertEqual(expected[1][1]["time"], "3.00")
        observed, program = self.record(LAUNCHER, "--threads", 4, "--save-state.times", 8,
                                        "--save-state.files", "cut.xml")
        self.assertEqual(observed, expected)
        self.assertEqual(program, duration)
        self.assertIn("revision=10 ", (self.d / "cut.xml").read_text())
        tail, resumed_program = self.record(LAUNCHER, "--load-state", "cut.xml")
        self.assertEqual(tail, [r for r in expected if float(r[1]["time"]) >= 8])
        self.assertEqual(resumed_program, duration)
        self.extra.write_text('<additional><timedEvent type="SaveTLSProgram" dest="program.xml"/></additional>')
        self.assertIn("measurement configuration differs",
                      self.run_cmd([LAUNCHER, "-n", "net.xml", "-a", self.extra, "-e", 104, "--step-length", 0.5,
                                    "--load-state", "cut.xml"], fail=True))

    def test_native_empty_demand_with_explicit_horizon(self):
        import sys
        self.run_cmd([sys.executable, ROOT / "tools/psim2scen.py", "net.xml", "", "scene.psim2", "--full-net"])
        basic = [ROOT / "psim2/psim2", "scene.psim2", "--end", "65", "--out", "./"]
        self.run_cmd(basic)
        self.assertIn("steps 1\n", (self.d / "summary.txt").read_text())
        self.run_cmd([*basic, "--measurement", "kind=SaveTLSSwitchStates\tid=B1\tfile=states.xml"])
        self.assertIn("steps 65\n", (self.d / "summary.txt").read_text())
        self.assertEqual([float(r[1]["time"]) for r in rows(self.d / "states.xml")][:3], [0, 3, 6])

    def test_escape_names(self):
        net = ET.parse(self.d / "net.xml")
        net.find("tlLogic/phase").set("name", 'A & "B"')
        net.write(self.d / "net.xml")
        observed, program = self.record(LAUNCHER)
        self.assertEqual(observed[0][1]["name"], 'A & "B"')
        self.assertEqual(program[1][1]["name"], 'A & "B"')

    def test_native_type_and_file_conflicts_precede_writes(self):
        dest = self.d / "keep.xml"
        dest.write_bytes(b"keep")
        first = ["--measurement", "kind=SaveTLSSwitchStates\tid=B1\tfile=keep.xml"]
        for kind, expected in [("SaveTLSProgram", "output conflict"), ("missing", "unknown measurement")]:
            message = self.run_cmd([ROOT / "psim2/psim2", ROOT / "examples/grid3x3/scene.psim2",
                                    "--sumo-mode", "--end", 1, *first, "--measurement",
                                    f"kind={kind}\tid=B1\tfile=keep.xml"], fail=True)
            self.assertIn(expected, message)
            self.assertEqual(dest.read_bytes(), b"keep")
        self.extra.write_text('<additional><timedEvent type="SaveTLSSwitchStates" dest="keep.xml"/>'
                              '<timedEvent type="SaveTLSProgram" dest="keep.xml"/></additional>')
        self.assertIn("conflicts", self.run_cmd([LAUNCHER, "-n", "net.xml", "-a", self.extra, "-e", 1], fail=True))
        self.assertEqual(dest.read_bytes(), b"keep")


if __name__ == "__main__":
    unittest.main()
