"""Compare client exceptions and server diagnostics from ordinary TraCI calls."""
import subprocess
import sys
import unittest

from test_measurements import EXAMPLE, LAUNCHER, SUMO


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class TestDiagnostics(unittest.TestCase):
    def test_vehicle_errors(self):
        program = """
import sys
import traci
traci.start([sys.argv[1], '-c', sys.argv[2], '--no-warnings', '--no-step-log'], numRetries=5)
try:
    for query in (traci.vehicle.getSpeed, lambda car: traci.vehicle.setSpeed(car, 3)):
        try:
            query('missing')
        except traci.TraCIException as exc:
            print('client:', exc)
    traci.simulationStep()
finally:
    traci.close()
"""
        def trace(binary):
            run = subprocess.run([sys.executable, "-c", program, binary, EXAMPLE],
                                 check=True, timeout=30, text=True, capture_output=True)
            return ([x for x in run.stdout.splitlines() if x.startswith("client:")],
                    [x for x in run.stderr.splitlines() if x.startswith("Error:")])

        client, server = trace(SUMO)
        self.assertEqual(len(client), 2)
        self.assertEqual(len(server), 2)
        self.assertEqual(trace(LAUNCHER), (client, server))

    def test_relative_lane_below_zero(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from test_traci_vehicle import road
        program = """
import sys
import traci
args = [sys.argv[1], '-n', 'net.xml', '-r', 'input.xml', '--no-step-log'] + sys.argv[2:]
traci.start(args, numRetries=5)
try:
    traci.simulationStep()
    traci.vehicle.setLaneChangeMode('car', 0)
    traci.vehicle.changeLane('car', 1, 3)
    traci.vehicle.changeLaneRelative('car', -1, 0)
    traci.simulationStep()
    print('lane:', traci.vehicle.getLaneIndex('car'))
finally:
    traci.close()
"""
        with TemporaryDirectory() as tmp:
            road(Path(tmp))

            def trace(binary, *options):
                proc = subprocess.run([sys.executable, "-c", program, binary, *options], cwd=tmp,
                                      check=True, timeout=30, text=True, capture_output=True)
                return ([line for line in proc.stdout.splitlines() if line.startswith("lane:")],
                        [line for line in proc.stderr.splitlines() if line.startswith("Warning:")])

            expected = trace(SUMO)
            self.assertEqual(expected[0], ["lane: 1"])
            self.assertEqual(len(expected[1]), 1)
            self.assertEqual(trace(LAUNCHER, "--threads", "1"), expected)
            self.assertEqual(trace(LAUNCHER, "--threads", "4"), expected)
            self.assertEqual(trace(LAUNCHER, "--no-warnings"), (expected[0], []))
