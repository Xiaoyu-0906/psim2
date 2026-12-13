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
