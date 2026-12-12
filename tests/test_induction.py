"""Vehicle E1 file and TCP comparisons with SUMO 1.28."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_measurements import EXAMPLE, LAUNCHER, SUMO, compare, rows

sys.path.insert(0, str(LAUNCHER.parent))

DEVICES = """<additional>
  <inductionLoop id="mid" pos="7" lane="A1B1_0" period="3" file="loop.xml.gz"/>
  <e1Detector id="at" pos="5" lane="A1B1_0" freq="5" file="loop.xml.gz"/>
  <inductionLoop id="end" pos="999" lane="A1B1_0" friendlyPos="true" file="loop.xml.gz"/>
  <inductionLoop id="back" pos="-1" lane="A1B1_0" vTypes="car" file="loop.xml.gz"/>
  <inductionLoop id="skip" pos="15" lane="A1B1_0" period="7" vTypes="bus" file="loop.xml.gz"/>
  <inductionLoop id="wide" pos="15" length="12" lane="A1B1_0" file="NUL"/>
  <inductionLoop id="exit" pos="1" lane="B1C1_0" file="loop.xml.gz"/>
  <inductionLoop id="last" pos="-1" lane="B1C1_0" file="loop.xml.gz"/>
  <edgeData id="edge" file="edge.xml" excludeEmpty="true"/>
</additional>"""


@unittest.skipUnless(SUMO, 'SUMO 1.28 is required')
class Induction(unittest.TestCase):
    def test_turn_with_tail_on_previous_lane(self):
        # Steering onto A1B1_1 at 49 s cancels the reminder on :A1_9_0.
        from randomdiff import BIN, run
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp).resolve()
            run(d, BIN / 'netgenerate', '--grid', '--grid.number', '3', '--grid.length', '140',
                '--default.lanenumber', '3', '--no-turnarounds', '--default-junction-type', 'traffic_light',
                '--tls.default-type', 'static', '--seed', '1', '-o', 'net.xml')
            (d / 'rou.xml').write_text("""<routes>
                <vType id="fixed" speedFactor="1" speedDev="0" sigma="0"/>
                <vehicle id="v" depart="39" type="fixed" departLane="best" departSpeed="max">
                    <route edges="A0A1 A1B1 B1B2 B2A2 A2A1"/>
                </vehicle></routes>""")
            compare(d, ['-n', d / 'net.xml', '-r', d / 'rou.xml', '-e', '60'],
                    '<additional><inductionLoop id="a" lane=":A1_9_0" pos="-0.2" file="det.xml"/></additional>')
            self.assertEqual(rows(d / 'four/det.xml')[0][1]['occupancy'], '0.19')

    def test_files(self):
        for extra in ([], ['--step-length', '0.5', '--step-method.ballistic']):
            with self.subTest(extra=extra), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                compare(root, ['-c', EXAMPLE, '-e', '97', *extra], DEVICES)
                if not extra:
                    data = {a['begin']: a for _, a in rows(root / 'four/loop.xml.gz') if a['id'] == 'mid'}
                    self.assertEqual((data['3.00']['nVehEntered'], data['3.00']['nVehContrib']), ('1', '0'))
                    self.assertEqual((data['6.00']['nVehEntered'], data['6.00']['nVehContrib']), ('0', '1'))

    def test_invalid(self):
        with tempfile.TemporaryDirectory() as tmp:
            add = Path(tmp) / 'det.add.xml'
            for devices in (DEVICES.replace('friendlyPos="true"', 'friendlyPos="false"'),
                            DEVICES.replace('id="exit"', 'id="mid"'), DEVICES.replace('period="3"', 'period="0"')):
                add.write_text(devices)
                for binary in (SUMO, LAUNCHER):
                    p = subprocess.run([binary, '-c', EXAMPLE, '-a', add], capture_output=True, cwd=tmp)
                    self.assertNotEqual(p.returncode, 0, p.args)

    def test_tcp(self):
        from tracicheck import session, tc, traci
        with tempfile.TemporaryDirectory() as tmp:
            add = Path(tmp) / 'det.add.xml'
            add.write_text(DEVICES)
            reference = None
            for binary, extra in ((SUMO, []), (LAUNCHER, ['--psim2.sumo-order']),
                                  (LAUNCHER, ['--threads', '1']), (LAUNCHER, ['--threads', '4'])):
                record = []
                with session(binary, ['-c', EXAMPLE, '-a', add, '--no-step-log', '--no-warnings', *extra]) as c:
                    loop = c.inductionloop
                    names = loop.getIDList()
                    record.append((names, loop.getIDCount()))
                    with self.assertRaisesRegex(traci.TraCIException, "Induction loop 'absent' is not known"):
                        loop.getPosition('absent')
                    for name in names:
                        record.append((loop.getLaneID(name), loop.getPosition(name)))
                    loop.subscribe('mid', [tc.LAST_STEP_VEHICLE_NUMBER, tc.LAST_STEP_OCCUPANCY])
                    for _ in range(11):
                        record.append(loop.getSubscriptionResults('mid'))
                        for name in ('at', 'mid', 'wide'):
                            record.append((loop.getLastStepVehicleNumber(name), loop.getLastStepVehicleIDs(name),
                                           loop.getLastStepMeanSpeed(name), loop.getLastStepMeanLength(name),
                                           loop.getLastStepOccupancy(name), loop.getTimeSinceDetection(name)))
                        c.simulationStep()
                if reference is None:
                    reference = record
                else:
                    self.assertEqual(reference, record)
