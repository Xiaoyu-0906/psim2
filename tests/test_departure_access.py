"""Compare routing, discarded trips and waiting for a temporary closure with SUMO."""
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import LAUNCHER, SUMO


@unittest.skipUnless(SUMO, "requires SUMO and netgenerate")
class DepartureAccess(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.d = Path(folder.name)
        subprocess.run([Path(SUMO).with_name("netgenerate"), "--grid", "--grid.number", "3", "--default.lanenumber",
                        "2", "--no-turnarounds", "--seed", "1", "-o", "grid.net.xml"],
                       cwd=self.d, capture_output=True, check=True, timeout=30)

    def compare(self, action, kind, lane, *options):
        close = ('<closingReroute id="A1B1" disallow="all"/>' if action == "road" else
                 '<closingLaneReroute id="A1B1_0" disallow="all"/>')
        (self.d / "close.xml").write_text('<additional><rerouter id="rr" edges="B1C1">'
                                          f'<interval begin="0" end="30">{close}</interval></rerouter></additional>')
        vehicle = 'id="test" type="fixed" depart="6"'
        if lane is not None:
            vehicle += f' departLane="{lane}"'
        trip = (f'<trip {vehicle} from="A1B1" to="B1C1"/>' if kind == "trip" else
                f'<vehicle {vehicle}><route edges="A1B1 B1C1"/></vehicle>')
        (self.d / "trips.xml").write_text('<routes><vType id="fixed" sigma="0" speedFactor="1" speedDev="0"/>' +
                                          trip + '</routes>')

        def run(app):
            out = Path(app).name + ".xml"
            cmd = [app, "-n", "grid.net.xml", "-r", "trips.xml", "-a", "close.xml", "--begin", "3", "--end", "75",
                   "--tripinfo-output", out, "--no-step-log", "--no-duration-log", *options]
            r = subprocess.run(cmd, cwd=self.d, timeout=30, text=True, capture_output=True)
            self.assertIn(r.returncode, (0, 1), r.stderr)
            diagnoses = [line.split(": ", 1)[-1] for line in r.stderr.splitlines()
                         if "Vehicle 'test'" in line or "departLane definition" in line]
            trips = [] if r.returncode else [(t.get("depart"), t.get("departLane"), t.get("arrival"))
                                              for t in ET.parse(self.d / out).findall("tripinfo")]
            return r.returncode, diagnoses, trips

        result = run(SUMO)
        self.assertEqual(run(LAUNCHER), result)
        return result

    def test_closed_departures(self):
        for kind in ("trip", "vehicle"):
            with self.subTest(entity=kind):
                rc, errors, trips = self.compare("road", kind, "best")
                self.assertEqual((rc, len(trips)), (1, 0))
                self.assertIn("not allowed to depart", errors[0])
                rc, errors, trips = self.compare("lane", kind, 0, "--ignore-route-errors")
                self.assertEqual((rc, trips), (0, []))
                self.assertIn("Invalid departLane", errors[0])
                rc, errors, trips = self.compare("lane", kind, 0, "--device.rerouting.mode", "8")
                self.assertEqual(rc, 1)
                self.assertIn("Invalid departLane", errors[0])
                self.assertEqual(self.compare("lane", kind, 1)[2][0][:2], ("6.00", "A1B1_1"))
                self.assertEqual(self.compare("road", kind, None, "--device.rerouting.mode", "8")[2][0][0], "30.00")


if __name__ == "__main__":
    unittest.main()
