"""Signal identifiers and parameters may contain whitespace in network files."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import EXAMPLE, LAUNCHER, ROOT, SUMO, compare


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class SignalTokens(unittest.TestCase):
    def test_tokens(self):
        import traci
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            net = ET.parse(EXAMPLE.parent / "road.net.xml")
            signal = "join 100%20"
            program = net.find("tlLogic")
            program.set("id", signal)
            ET.SubElement(program, "param", key="test key", value="north 100% green")
            for connection in net.findall("connection[@tl='B1']"):
                connection.set("tl", signal)
            net.write(folder / "net.xml")
            demand = EXAMPLE.parent / "demand.rou.xml"
            args = ["-n", str(folder / "net.xml"), "-r", str(demand), "-e", "120"]
            compare(folder, args, "<additional/>", ["--tripinfo-output", "trips.xml"])
            for binary in (SUMO, LAUNCHER):
                traci.start([str(binary), *args, "--no-step-log"], numRetries=5)
                try:
                    tls = traci.trafficlight
                    self.assertEqual(tls.getIDList(), (signal,))
                    params = tls.getAllProgramLogics(signal)[0].getParameters()
                    self.assertEqual(params["test key"], "north 100% green")
                finally:
                    traci.close()
            scene = folder / "converted.psim2"
            subprocess.run([sys.executable, ROOT / "tools/psim2scen.py", folder / "net.xml", demand, scene,
                            "--full-net"], check=True, capture_output=True, timeout=30)
            text = scene.read_text()
            self.assertIn("join%20100%2520", text)
            command = [ROOT / "psim2/psim2", scene, "--threads", "1", "--out", str(folder) + "/"]
            for token in ("%", "%4", "%Q0", "%01"):
                scene.write_text(text.replace("join%20100%2520", token))
                result = subprocess.run(command, capture_output=True, text=True, timeout=30)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("invalid percent escape", result.stderr)
            # Old files had no escaping. Even a literal trailing '%' was legal.
            scene.write_text(text.replace(" TLS_ESCAPES", "").replace("join%20100%2520", "join%"))
            subprocess.run(command, capture_output=True, check=True, timeout=30)
