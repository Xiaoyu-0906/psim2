"""Resume a published graph, active construction or the in-process controller."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_net_updates import LAUNCH, LIB, ROOT, car, road


class PublishedState(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        for name, speed in [("old", 10), ("new", 4), ("third", 7)]:
            (self.root / (name + ".xml")).write_text(road(speed=speed))
        demand = car("first", "a b", 9, 3) + car("later", "a b", 8, 2, depart=4)
        (self.root / "cars.xml").write_text('<routes><vType id="car" sigma="0.2" speedDev="0.1"/>'
                                             + demand + '</routes>')
        self.plan = self.root / "plan"
        self.plan.write_text("1 0 publish new.xml\n6 1 publish third.xml\n")

    def launch(self, *args, fails=False):
        cmd = [LAUNCH, "-n", "old.xml", "-r", "cars.xml", "--psim2.net-updates", "plan",
               "--fcd-output", "fcd.xml", "--summary-output", "summary.xml", "--tripinfo-output", "trip.xml",
               "--end", 40, "--step-length", "0.2", "--no-step-log", *args]
        result = subprocess.run(list(map(str, cmd)), cwd=self.root, timeout=30, text=True, capture_output=True)
        self.assertEqual(result.returncode, int(fails), result.stderr)
        if fails:
            return result.stderr
        return [(self.root / name).read_bytes() for name in ("plan.jsonl", "fcd.xml", "summary.xml", "trip.xml")]

    def compare(self, full, tail, cut):
        before = [line for line in full[0].splitlines(True) if json.loads(line)["timeMs"] >= cut * 1000]
        self.assertEqual(b"".join(before), tail[0])
        for a, b, tag in zip(full[1:], tail[1:], (b"<timestep ", b"<step ", b"<tripinfo ")):
            self.assertTrue(a.endswith(b[b.index(tag):]))
        self.assertEqual(full[-1], tail[-1])

    def test_restart(self):
        full = self.launch("--threads", "1")
        changes = list(map(json.loads, full[0].splitlines()))
        self.assertEqual([(r["status"], r["revision"], r["unchanged"]) for r in changes],
                         [("published", 1, False), ("published", 2, False)])
        for n in ("1", "4", "8"):
            self.assertEqual(full, self.launch("--threads", n, "--save-state.times", "2", "--save-state.files", "s.xml"))
            self.assertIn("network=1", (self.root / "s.xml").read_text())
            self.compare(full, self.launch("--threads", n, "--load-state", "s.xml", "--save-state.times", "7",
                                           "--save-state.files", "t.xml.gz"), 2)
            self.compare(full, self.launch("--threads", n, "--load-state", "t.xml.gz"), 7)

    def test_construction(self):
        self.plan.write_text("1 0 drain new.xml - a 30\n")
        full = self.launch("--save-state.times", "3", "--save-state.files", "d.xml")
        self.assertEqual([json.loads(line)["status"] for line in full[0].splitlines()], ["draining", "published"])
        self.compare(full, self.launch("--load-state", "d.xml"), 3)

    def test_reject_changed_source(self):
        self.launch("--save-state.times", "2", "--save-state.files", "s.xml")
        saved = self.root / "s.xml"
        data = saved.read_text()
        saved.write_text(data.replace("network=1", "network=2", 1))
        self.assertIn("header", self.launch("--load-state", "s.xml", fails=True))
        saved.write_text(data)
        (self.root / "new.xml").write_text(road(speed=5))
        self.assertIn("schedule", self.launch("--load-state", "s.xml", fails=True))
        (self.root / "old.xml").write_text(road(speed=9))
        self.assertIn("scene fingerprint", self.launch("--load-state", "s.xml", fails=True))

    @unittest.skipUnless(LIB.is_file(), "build the in-process library")
    def test_rewind_across_publication(self):
        env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"))
        subprocess.run([sys.executable, "-c", """
import libsumo as api
api.start(["sumo", "-n", "old.xml", "-r", "cars.xml", "--step-length", "0.2"])
try:
    api.simulationStep(1)
    api.simulation.saveState("old-state.xml")
    assert api.publishNetwork("new.xml", expectedRevision=0, migrateOccupied=True)["status"] == "published"
    api.simulation.saveState("new-state.xml")
    api.simulationStep(2)
    assert api.publishNetwork("third.xml", expectedRevision=1, migrateOccupied=True)["status"] == "published"
    api.simulation.loadState("old-state.xml")
    assert api.lane.getMaxSpeed("b_0") == 10
    api.simulation.loadState("new-state.xml")
    assert api.lane.getMaxSpeed("b_0") == 4
    api.simulationStep(2)
    assert api.publishNetwork("third.xml", expectedRevision=1, migrateOccupied=True)["revision"] == 2
finally:
    api.close()
"""], cwd=self.root, env=env, check=True, timeout=30)


if __name__ == "__main__":
    unittest.main()
