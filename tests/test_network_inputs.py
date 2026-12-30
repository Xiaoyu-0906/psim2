"""Additional-file road rules must survive batch and in-process replacements."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import LIB, LAUNCH, ROOT, add_side_road, car, road, signal


def restriction(speed):
    return (f'<additional><type id="local"><restriction vClass="passenger" speed="{speed}"/>'
            '</type></additional>')


class NetworkInputs(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.d = Path(directory.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        self.set_network(road().replace('id="a" from=', 'id="a" type="local" from='))
        (self.d / "cars.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>' +
                                         car("one", "a b", 10, 3) + '</routes>')
        (self.d / "extras.xml").write_text('<additional><include href="rules.xml"/></additional>')

    def set_network(self, xml):
        (self.d / "old.xml").write_text(xml)
        (self.d / "next.xml").write_text(add_side_road(xml))

    def launch(self, plan):
        (self.d / "plan").write_text(plan)
        subprocess.run([LAUNCH, "-n", "old.xml", "-r", "cars.xml", "-a", "extras.xml", "--step-length", "0.2",
                        "--no-step-log", "--end", "25", "--fcd-output", "cars.fcd.xml", "--psim2.net-updates", "plan"],
                       cwd=self.d, env=self.env, check=True, timeout=30)
        receipts = [json.loads(r) for r in (self.d / "plan.jsonl").read_text().splitlines()]
        return receipts, (self.d / "cars.fcd.xml").read_bytes()

    def test_retain_vehicle_class_limits_across_cache_hits(self):
        for limit in (4, 7, 4):
            with self.subTest(limit=limit):
                (self.d / "rules.xml").write_text(restriction(limit))
                baseline = self.launch("")[1]
                rows, updated = self.launch("1 0 dryRun next.xml\n1 0 publish next.xml\n")
                self.assertEqual([r["status"] for r in rows], ["preview", "published"], rows)
                self.assertFalse(rows[-1]["unchanged"])
                speeds = [float(v.get("speed")) for v in ET.fromstring(updated).iter("vehicle")
                          if v.get("lane") == "a_0" and float(v.get("pos")) < 70]
                self.assertEqual(max(speeds), limit)
                self.assertEqual(updated, baseline)

    def test_retain_additional_program_and_custom_loop(self):
        self.set_network(signal())
        (self.d / "rules.xml").write_text(
            '<additional><inductionLoop lane="a_0" id="sample" pos="65" file="NUL"/>'
            '<tlLogic id="y" programID="supplement" type="actuated" offset="0">'
            '<phase duration="13" minDur="4" maxDur="25" state="Gr"/>'
            '<phase duration="3" state="yr"/><phase duration="13" state="rG"/>'
            '<phase duration="3" state="ry"/><param key="a_0" value="sample"/></tlLogic></additional>')
        baseline = self.launch("")[1]
        rows, updated = self.launch("1 0 publish next.xml\n6 1 publish old.xml\n")
        self.assertEqual([r["status"] for r in rows], ["published", "published"], rows)
        self.assertEqual(updated, baseline)

    @unittest.skipUnless(LIB.is_file(), "build the in-process library")
    def test_inprocess_keeps_the_loaded_configuration(self):
        (self.d / "rules.xml").write_text(restriction(4))
        (self.d / "other.xml").write_text(restriction(7))
        self.env.update(LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"))
        subprocess.run([sys.executable, "-c", """
from pathlib import Path
import libsumo as sim
for limit in (4, 7, 7):
    sim.start(["sumo", "-n", "old.xml", "-r", "cars.xml", "-a", "extras.xml", "--step-length", "0.2"])
    try:
        sim.simulationStep(1)
        assert sim.vehicle.getAllowedSpeed("one") == limit
        Path("rules.xml").write_bytes(Path("other.xml").read_bytes())
        receipt = sim.publishNetwork("next.xml", expectedRevision=0, migrateOccupied=True)
        assert receipt["status"] == "published", receipt
        assert sim.vehicle.getAllowedSpeed("one") == limit, sim.vehicle.getAllowedSpeed("one")
    finally:
        sim.close()
"""], env=self.env, cwd=self.d, timeout=45, check=True)


if __name__ == "__main__":
    unittest.main()
