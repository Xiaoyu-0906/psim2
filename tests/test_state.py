"""Native recovery, SUMO micro interchange and both simulation transports."""
import gzip
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT / "tools/psim2-sumo"
SIGNAL = ROOT / "examples/signal"
CONFIG = SIGNAL / "scene.sumocfg"
NATIVE = [ROOT / "psim2/psim2", ROOT / "examples/grid3x3/scene.psim2", "--no-lc-output", "--fcd"]
LIB = ROOT / "psim2/build" / ("libpsim2.dylib" if sys.platform == "darwin" else "libpsim2.so")


def frames(file):
    return [(t.get("time"), [(v.get("id"), v.get("lane", v.get("edge")), float(v.get("pos")), float(v.get("speed")))
                             for v in t]) for t in ET.parse(file).getroot()]


def episode(directory):
    import traci
    test = unittest.TestCase()
    state = str(directory / "episode.xml")
    bad = directory / "bad.xml"
    traci.start([str(APP), "-c", str(CONFIG), "--no-warnings", "--no-step-log"], numRetries=5)
    sim = traci.simulation

    def capture():
        rows = []
        for _ in range(15):
            traci.simulationStep()
            rows.append((sim.getTime(), [(v, traci.vehicle.getSpeed(v), traci.vehicle.getLanePosition(v))
                                         for v in traci.vehicle.getIDList()]))
        return rows

    try:
        traci.simulationStep(5)
        traci.vehicle.setSpeed("east.0", 3)
        traci.trafficlight.setPhaseDuration(traci.trafficlight.getIDList()[0], 7)
        sim.saveState(state)
        expected = capture()
        bad.write_text(Path(state).read_text().replace("network=", "network=99", 1))
        with test.assertRaises(traci.TraCIException):
            sim.loadState(str(bad))
        test.assertEqual(sim.getTime(), 20)
        for _ in range(2):
            sim.loadState(state)
            test.assertEqual(sim.getTime(), 5)
            test.assertEqual(capture(), expected)
    finally:
        traci.close()


class StateTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.d = Path(temp.name)

    def call(self, *args, fails=False):
        result = subprocess.run(list(map(str, args)), cwd=self.d, capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, int(fails), result.stderr)
        return result.stderr

    def test_restart_and_retention(self):
        command = [APP, "-c", CONFIG]
        self.call(*command, "--threads", 1, "--save-state.times", "0,6", "--save-state.files", "zero.xml,cut.xml.gz",
                  "--save-state.precision", 3, "--save-state.rng", "--save-state.period", 40,
                  "--save-state.period.keep", 2, "--save-state.suffix", ".xml", "--fcd-output", "full.xml")
        self.assertEqual(sorted(p.name for p in self.d.glob("state_*")), ["state_40.00.xml", "state_80.00.xml"])
        self.assertIn(b"counterSeed=", gzip.decompress((self.d / "cut.xml.gz").read_bytes()))
        self.call(*command, "--threads", 4, "--load-state", "cut.xml.gz", "--save-state.times", 15,
                  "--save-state.files", "again.xml", "--fcd-output", "tail.xml")
        self.call(*command, "--load-state", "again.xml", "--fcd-output", "last.xml")
        full = (self.d / "full.xml").read_bytes()
        for name in ("tail.xml", "last.xml"):
            tail = (self.d / name).read_bytes()
            self.assertTrue(full.endswith(tail[tail.index(b"<timestep "):]))
        with (self.d / "again.xml").open("rb+") as f:
            f.truncate(200)
        self.call(*command, "--load-state", "again.xml", fails=True)
        self.call(*command, "--save-state.times", "1,2", "--save-state.files", "one.xml", fails=True)

    def test_remove_and_offset(self):
        command = [APP, "-c", CONFIG]
        self.call(*command, "--save-state.times", "3", "--save-state.files", "snapshot.xml")
        self.call(*command, "--load-state", "snapshot.xml", "--load-state.remove-vehicles", "north.0,east.1",
                  "--load-state.offset", 3, "--begin", 0, "--fcd-output", "tail.xml")
        observed = frames(self.d / "tail.xml")
        self.assertEqual(float(observed[0][0]), 0)
        self.assertEqual({v[0] for _, rows in observed for v in rows}, {"east.0"})

    @unittest.skipUnless(shutil.which("sumo"), "requires SUMO on PATH")
    def test_interchange(self):
        net = ["-n", SIGNAL / "road.net.xml", "-e", 120, "--no-step-log"]
        for binary, name in [("sumo", "ref.xml"), (APP, "ps.xml")]:
            self.call(binary, *net, "-r", SIGNAL / "demand.rou.xml", "--save-state.times", 15,
                      "--save-state.files", name, "--save-state.precision", 9)
        for engine, state, out in [("sumo", "ref.xml", "base"), (APP, "ref.xml", "read"), ("sumo", "ps.xml", "write")]:
            self.call(engine, *net, "--load-state", state, "--fcd-output", out + ".xml")
        expected = frames(self.d / "base.xml")
        self.assertTrue(any(row for _, row in expected))
        for name in ("read", "write"):
            self.assertEqual(frames(self.d / (name + ".xml")), expected)

    def test_settings_after_restart(self):
        """Given settings hold after loading, the others come from the saved run."""
        scene = Path(NATIVE[1]).read_text().replace("sigma=0.0", "sigma=0.5").replace("speedFactorDev=0.0", "speedFactorDev=0.1")
        (self.d / "random.psim2").write_text(scene)
        engine = [NATIVE[0], "random.psim2", *NATIVE[2:]]
        rows = {}
        for name, *options in [("full", "--seed", 42, "--save-state.times", 20, "--save-state.files", "cut.xml"),
                               ("rng", "--seed", 42, "--save-state.times", 20, "--save-state.files", "rng.xml", "--save-state.rng"),
                               ("same", "--seed", 42, "--load-state", "cut.xml"),
                               ("none", "--load-state", "cut.xml"),
                               ("kept", "--seed", 7, "--load-state", "rng.xml"),
                               ("other", "--seed", 7, "--load-state", "cut.xml")]:
            (self.d / name).mkdir()
            self.call(*engine, *options, "--out", name + "/")
            rows[name] = [r for r in (self.d / name / "fcd.csv").read_text().splitlines()[1:] if float(r.split(",")[0]) >= 20]
        for name in ("same", "none", "kept"):
            self.assertEqual(rows[name], rows["full"], name)
        self.assertNotEqual(rows["other"], rows["full"])
        self.assertEqual({r.split(",")[1] for r in rows["other"]}, {r.split(",")[1] for r in rows["full"]})
        for option in (["--lc-single"], ["--lateral-resolution", 0.8], ["--device.rerouting.probability", 1]):
            self.assertIn(option[0] + " differs from the saved run",
                          self.call(*engine, *option, "--load-state", "cut.xml", fails=True))
        self.assertIn("lane-change schedule", self.call(*engine, "--sumo-mode", "--load-state", "cut.xml", fails=True))

    def test_edits_after_restart(self):
        """An edits file continues a run that used it, and starts a branch of a run that did not."""
        (self.d / "slow.txt").write_text("20 LANE_SPEED A1B1_0 2\n50 LANE_SPEED B1C1_0 3\n")
        rows = {}
        for name, *options in [("full", "--edits", "slow.txt", "--save-state.times", 30, "--save-state.files", "cut.xml"),
                               ("plain", "--save-state.times", 10, "--save-state.files", "plain.xml"),
                               ("same", "--edits", "slow.txt", "--load-state", "cut.xml"),
                               ("held", "--load-state", "cut.xml"),
                               ("branch", "--edits", "slow.txt", "--load-state", "plain.xml")]:
            (self.d / name).mkdir()
            self.call(*NATIVE, *options, "--out", name + "/")
            rows[name] = (self.d / name / "fcd.csv").read_text().splitlines()[1:]
        self.assertNotEqual(rows["plain"], rows["full"])
        for name, start in [("same", 30), ("held", 30), ("branch", 10)]:
            self.assertEqual(rows[name], [row for row in rows["full"] if float(row.split(",")[0]) >= start], name)

    def test_prefix_and_input_identity(self):
        self.call(APP, "-c", CONFIG, "--output-prefix", "run-", "--save-state.times", "4",
                  "--save-state.files", "state.xml", "--save-state.period", 60)
        self.assertTrue((self.d / "run-state_60.00.xml.gz").is_file())
        saved = self.d / "run-state.xml"
        data = saved.read_bytes()
        self.call(APP, "-c", CONFIG, "--load-state", saved, "--fcd-output", saved, fails=True)
        self.assertEqual(saved.read_bytes(), data)
        self.assertIn("scene fingerprint", self.call(APP, "-n", SIGNAL / "road.net.xml", "--load-state",
                                                     saved, fails=True))

    @unittest.skipUnless(shutil.which("sumo"), "requires SUMO on PATH")
    def test_walking_projection(self):
        path = self.d / "walk.xml"
        path.write_text('<routes><vType id="walker" vClass="pedestrian" speedDev="0"/>'
                        '<person id="p" depart="1" type="walker" departPos="5">'
                        '<walk edges="A1B1" arrivalPos="60"/><stop lane="A1B1_0" endPos="60" duration="3"/>'
                        '</person></routes>')
        args = ["-n", SIGNAL / "road.net.xml", "--no-step-log", "-e", 90, "--pedestrian.striping.dawdling", 0]
        self.call(APP, *args, "-r", path, "--save-state.transportables", "--save-state.times", 12,
                  "--save-state.precision", 8, "--save-state.files", "walk-state.xml", "--fcd-output", "full.xml")
        self.call("sumo", *args, "--load-state", "walk-state.xml", "--fcd-output", "tail.xml")
        expected = [row for row in frames(self.d / "full.xml") if float(row[0]) >= 12]
        self.assertTrue(any(row for _, row in expected))
        self.assertEqual(frames(self.d / "tail.xml"), expected)

    def test_tcp(self):
        episode(self.d)

    @unittest.skipUnless(LIB.is_file(), "optional target: make -C psim2 inprocess")
    def test_inprocess(self):
        env = dict(os.environ, PYTHONPATH=str(ROOT / "experimental/inprocess"), LIBSUMO_AS_TRACI="quiet")
        subprocess.run([sys.executable, __file__, "embedded", self.d], check=True, env=env, timeout=30)


if __name__ == "__main__":
    if sys.argv[1:2] == ["embedded"]:
        episode(Path(sys.argv[2]))
    else:
        unittest.main()
