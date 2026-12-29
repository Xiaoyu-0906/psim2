"""Link data from SUMO itself, including phase changes and internal connections."""
from pathlib import Path
import sys
import tempfile
import unittest

from test_measurements import EXAMPLE, LAUNCHER, ROOT, SUMO

sys.path.insert(0, str(ROOT / 'tools'))
from tracicheck import session, tc
from traci_official import case_files


class TraCISelection(unittest.TestCase):
    def test_explicit_runner_follows_relocated_test_root(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / 'renamed'
            case = root / 'complex/traci/vehicle/getNextLinks'
            reference = case.parent / 'nextTLS/runner.py'
            reference.parent.mkdir(parents=True)
            case.mkdir()
            (case / 'options.complex').write_text('tests/complex/traci/vehicle/nextTLS/runner.py --example')
            (case / 'runner.py').touch()
            self.assertIsNone(case_files(root, case)[0])
            reference.touch()
            self.assertEqual(case_files(root, case)[:2], (reference, ['--example']))


@unittest.skipUnless(SUMO, "requires SUMO 1.28")
class ClientLinks(unittest.TestCase):
    def trace(self, binary, vehicles):
        snapshots = []
        with session(binary, ['-c', EXAMPLE, '--no-warnings', '--no-step-log']) as c:
            for t in range(1, 50):
                c.simulationStep()
                if vehicles:
                    active = c.vehicle.getIDList()
                    current = [(v, c.vehicle.getNextLinks(v)) for v in sorted(active)]
                    snapshots.append(current)
                else:
                    lane = 'A1B1_0'
                    if t == 1:
                        c.lane.subscribe(lane, [tc.LANE_LINKS, tc.LANE_LINK_NUMBER])
                    links = c.lane.getLinks(lane)
                    self.assertEqual(len(links), c.lane.getLinkNumber(lane))
                    self.assertEqual(links, c.lane.getSubscriptionResults(lane)[tc.LANE_LINKS])
                    snapshots.append((links, c.lane.getLinks(lane, False), c.lane.getLinks("B1C1_0")))
        return snapshots

    def test_routed_links(self):
        baseline = self.trace(SUMO, True)
        self.assertTrue(any(links for cars in baseline for _, links in cars))
        self.assertEqual(self.trace(LAUNCHER, True), baseline)

    def test_lane_links(self):
        baseline = self.trace(SUMO, False)
        self.assertTrue(any(frame[0] != baseline[0][0] for frame in baseline))
        self.assertEqual(self.trace(LAUNCHER, False), baseline)


if __name__ == "__main__":
    unittest.main()
