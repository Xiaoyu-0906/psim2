"""Compare stop edits, diagnostics, output and shared schedules with SUMO."""
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import LAUNCHER, SUMO
from test_traci_vehicle import road


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class TestStops(unittest.TestCase):
    def trace(self, folder, binary, threads):
        import traci
        from traci.constants import STOP_BUS_STOP
        output = folder / "routes.xml"
        args = [str(binary), "-n", str(folder / "net.xml"), "-r", str(folder / "input.xml"),
                "-a", str(folder / "stops.xml"), "--no-step-log", "--vehroute-output", str(output)]
        if threads:
            args.extend(["--threads", str(threads)])
        traci.start(args, numRetries=5)
        obs = []
        v = traci.vehicle
        try:
            traci.simulationStep()
            def edit(method, i, name):
                method("car", i, name, flags=STOP_BUS_STOP, duration=4)

            for method in (v.insertStop, v.replaceStop):
                for name in ("bay", "unknown"):
                    with self.assertRaises(traci.TraCIException) as err:
                        edit(method, 3, name)
                    obs.append(str(err.exception))
                    self.assertFalse(v.getStops("car"))
            edit(v.insertStop, 0, "bay")
            v.insertStop("car", 1, "road", 320, duration=7)
            edit(v.replaceStop, 0, "bay")
            obs.append(v.getStopParameter("car", 0, "busStop"))
            reached = False
            for _ in range(100):
                if "car" not in v.getIDList():
                    break
                obs.append((v.getRoadID("car"), round(v.getLanePosition("car"), 6),
                            v.getStopState("car"), repr(v.getStops("car"))))
                if v.isStopped("car") and not reached:
                    reached = True
                    for method in (v.insertStop, v.replaceStop):
                        with self.assertRaises(traci.TraCIException) as err:
                            edit(method, 0, "bay")
                        obs.append(str(err.exception))
                traci.simulationStep()
            self.assertTrue(reached)
            self.assertNotIn("car", v.getIDList())
        finally:
            traci.close()
        return obs, [s.attrib for s in ET.parse(output).iter("stop")]

    def test_timed_stops(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            road(folder)
            (folder / "stops.xml").write_text('<additional><busStop id="bay" lane="road_0" '
                                              'startPos="100" endPos="120"/></additional>')
            expected = self.trace(folder, SUMO, None)
            self.assertEqual(len(expected[1]), 2)
            for n in (1, 4):
                self.assertEqual(expected, self.trace(folder, LAUNCHER, n))
