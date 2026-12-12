"""Compare one opt-in Python process with the real socket path."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import unittest

ROOT = Path(__file__).resolve().parents[1]
LIB = ROOT / "psim2/build" / ("libpsim2.dylib" if sys.platform == "darwin" else "libpsim2.so")
CONFIG = str(ROOT / "examples/signal/scene.sumocfg")
COMMAND = [str(ROOT / "tools/psim2-sumo"), "-c", CONFIG, "--end", "2", "--no-warnings", "--no-step-log"]


def record(session, test):
    sim, light = session.simulation, session.trafficlight
    test.assertEqual(sim.getTime(), 0)
    test.assertEqual(sim.getDeltaT(), 1)
    test.assertFalse(sim.getAllSubscriptionResults())
    with test.assertRaises(session.TraCIException):
        session.lane.getLength("absent")
    sim.subscribe([session.constants.VAR_DEPARTED_VEHICLES_IDS])
    frames = []
    tls = light.getIDList()[0]
    for i in range(15):
        if i == 5:
            light.setPhase(tls, 0)
        session.simulationStep()
        frames.append([sim.getTime(), sim.getSubscriptionResults(), light.getRedYellowGreenState(tls),
                       [(v, session.vehicle.getSpeed(v)) for v in session.vehicle.getIDList()]])
    # A client may continue past --end. There is a departure at t=4.
    test.assertIn("east.1", session.vehicle.getIDList())
    return frames


def embedded(target):
    import traci
    test = unittest.TestCase()
    test.assertTrue(traci.PSIM2_INPROCESS)
    test.assertFalse(traci.isLoaded())
    for args in (["--remote-port", "8888"], ["--invalid-flag"]):
        with test.assertRaises(ValueError):
            traci.start(COMMAND + args)
        test.assertFalse(traci.isLoaded())
    traci.start(COMMAND + ["--step-length", "0.5", "--step-method.ballistic"])
    try:
        with test.assertRaises(traci.FatalTraCIError):
            traci.start(COMMAND)
        traci.simulationStep()
        test.assertEqual(traci.simulation.getTime(), .5)
        errors = []

        def other_thread():
            try:
                traci.simulationStep()
            except traci.FatalTraCIError as error:
                errors.append(str(error))

        thread = threading.Thread(target=other_thread)
        thread.start()
        thread.join(timeout=2)
        test.assertFalse(thread.is_alive())
        test.assertEqual(len(errors), 1)
        test.assertEqual(traci.simulation.getTime(), .5)
    finally:
        traci.close()
    results = []
    for n in ("1", "4", "1"):
        traci.start(COMMAND + ["--threads", n, "--summary-output", str(target / (n + ".xml"))])
        try:
            results.append(record(traci, test))
        finally:
            traci.close()
        traci.close()
        test.assertFalse(traci.isLoaded())
        with test.assertRaises(traci.FatalTraCIError):
            traci.simulation.getTime()
    (target / "frames.json").write_text(json.dumps(results))


@unittest.skipUnless(LIB.is_file(), "optional target: make -C psim2 inprocess")
class InProcessTest(unittest.TestCase):
    def test_repeated_start(self):
        import traci
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp)
            env = dict(os.environ, PYTHONPATH=str(ROOT / "experimental/inprocess"), LIBSUMO_AS_TRACI="quiet")
            subprocess.run([sys.executable, __file__, "embedded", tmp], env=env, check=True, timeout=45)
            output = target / "tcp.xml"
            traci.start(COMMAND + ["--threads", "1", "--summary-output", str(output)], numRetries=5)
            try:
                expected = json.loads(json.dumps(record(traci, self)))
            finally:
                traci.close()
            self.assertEqual(json.loads((target / "frames.json").read_text()), [expected] * 3)
            for name in ("1.xml", "4.xml"):
                self.assertEqual(output.read_bytes(), (target / name).read_bytes())


if __name__ == "__main__":
    if sys.argv[1:2] == ["embedded"]:
        embedded(Path(sys.argv[2]))
    else:
        unittest.main()
