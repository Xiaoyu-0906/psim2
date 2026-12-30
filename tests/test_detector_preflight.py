"""Check signal observer validation without starting an engine or opening outputs."""
import json
import subprocess
import unittest

import test_signal_areas as areas
from test_measurements import LAUNCHER


class DetectorCheck(unittest.TestCase):
    def test_controller_parity(self):
        fixture = areas.SignalAreas()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        for sensor, expression, error in [
            (areas.AREA, None, ""),
            (areas.AREA, "w:watch >= 3", ""),
            (areas.AREA, "a:watch > 0", ""),
            (areas.AREA, "d:watch > 0", ""),
            (areas.POINT, "d:watch > 0", ""),
            (areas.AREA, "z:watch > 0", "requires an induction loop"),
            (areas.AREA.replace('lane="A1B1_0"', 'lanes="A1B1_0 B1C1_0"'), "w:watch > 0", "single lane"),
            (areas.AREA.replace('length="46"', 'length="99999"'), "d:watch > 0", "invalid extent"),
            (areas.POINT.replace("A1B1_0", "absent"), "d:watch > 0", "absent"),
        ]:
            with self.subTest(device=sensor, expression=expression):
                fixture.network(sensor, expression)
                p = subprocess.run([LAUNCHER, "-n", "net.xml", "-r", "cars.xml", "-a", "devices.xml",
                                    "--psim2.check-json"], cwd=fixture.d, env=fixture.env,
                                   capture_output=True, text=True, timeout=20)
                report = json.loads(p.stdout)
                self.assertEqual(p.returncode == 0, not error, report)
                self.assertEqual(report["ok"], not error)
                if error:
                    self.assertIn(error, p.stdout)
                self.assertFalse((fixture.d / "phases.xml").exists())


if __name__ == "__main__":
    unittest.main()
