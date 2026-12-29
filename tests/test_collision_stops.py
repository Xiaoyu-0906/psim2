"""Delayed road collision handling and the clock of a checkpoint in a pile-up."""
import json
from pathlib import Path
import os
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import SUMO, LAUNCHER
from test_net_updates import add_side_road


@unittest.skipUnless(SUMO, "requires SUMO 1.28")
class CollisionStops(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.d = Path(self.tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        self.d.joinpath("nodes.xml").write_text(
            '<nodes><node id="west" x="0" y="0"/><node id="mid" x="500" y="0"/>'
            '<node id="east" x="1500" y="0"/></nodes>')
        self.d.joinpath("edges.xml").write_text(
            '<edges><edge id="in" from="west" to="mid" speed="27.8"/>'
            '<edge id="out" from="mid" to="east" speed="27.8"/></edges>')
        self.d.joinpath("routes.xml").write_text(
            '<routes><vType id="slow" maxSpeed="20" tau=".5" sigma="0" minGap="0" speedDev="0"/>'
            '<vType id="fast" maxSpeed="40" tau=".5" sigma="0" minGap="0" speedDev="0"/>'
            '<route id="eastbound" edges="in out"/>'
            '<vehicle id="head" type="slow" route="eastbound" depart="0">'
            '<stop lane="out_0" duration="0" endPos="200"/></vehicle>'
            '<flow id="tail" type="fast" route="eastbound" begin="2" end="8" period="1" departPos="last"/></routes>')
        self.command(Path(SUMO).with_name('netconvert'), '-n', 'nodes.xml', '-e', 'edges.xml',
                     '--no-internal-links', '--no-turnarounds', '-o', 'net.xml')

    def command(self, *args):
        proc = subprocess.run(list(map(str, args)), cwd=self.d, env=self.env,
                              timeout=45, capture_output=True, text=True)
        self.assertEqual(proc.returncode, 0, proc.stderr[-1200:])

    def simulate(self, app, action, *args):
        self.command(app, '-n', 'net.xml', '-r', 'routes.xml', '--end', 120, '--no-step-log',
                     '--collision.action', action, '--fcd-output', 'frames.xml', '--stop-output', 'stops.xml',
                     '--tripinfo-output', 'trips.xml', *args)
        frames = [(float(s.get('time')), sorted((v.get('id'), v.get('lane'), v.get('pos'), v.get('speed'))
                  for v in s)) for s in ET.parse(self.d / 'frames.xml').iter('timestep')]
        stops = sorted((v.get('id'), v.get('lane'), v.get('pos'), v.get('started'), v.get('ended'))
                       for v in ET.parse(self.d / 'stops.xml').iter('stopinfo'))
        trips = sorted((v.get('id'), v.get('arrival')) for v in ET.parse(self.d / 'trips.xml').iter('tripinfo'))
        return frames, stops, trips

    def test_pileup(self):
        for action in ('warn', 'teleport'):
            with self.subTest(action=action):
                args = ('--collision.stoptime', 10)
                ref = self.simulate(SUMO, action, *args)
                self.assertEqual(len(ref[2]), 7)
                self.assertGreaterEqual(len(ref[1]), 7)
                self.assertNotEqual(ref, self.simulate(SUMO, action))
                for n in (1, 4):
                    self.assertEqual(ref, self.simulate(LAUNCHER, action, *args, '--threads', n))

    def test_resume_during_stop_and_after_release(self):
        for action in ('warn', 'teleport'):
            with self.subTest(action=action):
                full = self.simulate(LAUNCHER, action, '--collision.stoptime', 10, '--save-state.times',
                                     '40,50', '--save-state.files', 'stop.xml,released.xml')
                self.assertGreaterEqual(len(full[1]), 7)
                for t, name in ((40, 'stop.xml'), (50, 'released.xml')):
                    self.assertIn('revision=5', (self.d / name).read_text())
                    later = self.simulate(LAUNCHER, action, '--threads', 4, '--load-state', name)
                    self.assertEqual(later[0], [row for row in full[0] if row[0] >= t])

    def test_disabled(self):
        self.assertEqual(self.simulate(LAUNCHER, 'teleport'),
                         self.simulate(LAUNCHER, 'teleport', '--collision.stoptime', 0))
        self.assertEqual(self.simulate(LAUNCHER, 'none'),
                         self.simulate(LAUNCHER, 'none', '--collision.stoptime', 10))

    def test_collision_clock_with_signals_and_network_history(self):
        # Keep the approach green throughout the pile-up. A structural change
        # before it is safe. A second one during the stop must roll back.
        network = ET.parse(self.d / 'net.xml')
        network.find("junction[@id='mid']").set("type", "traffic_light")
        network.find("connection[@from='in']").attrib.update(tl="mid", linkIndex="0", state="O")
        controller = ET.Element('tlLogic', id='mid', type='delay_based', programID='0', offset='0')
        ET.SubElement(controller, 'phase', duration='120', minDur='120', maxDur='120', state='G')
        ET.SubElement(controller, 'phase', duration='3', state='r')
        root = network.getroot()
        root.insert(list(root).index(root.find("junction")), controller)
        network.write(self.d / 'net.xml')
        self.d.joinpath('next.xml').write_text(add_side_road((self.d / 'net.xml').read_text()))
        self.d.joinpath('plan').write_text('2 0 publish next.xml\n40 1 publish net.xml\n')
        args = ('--psim2.net-updates', 'plan')
        full = self.simulate(LAUNCHER, 'warn', *args, '--collision.stoptime', 10,
                             '--save-state.times', 40, '--save-state.files', 'hold.xml')
        self.assertIn('revision=7', (self.d / 'hold.xml').read_text())
        self.assertTrue(any(float(t[3]) < 40 < float(t[4]) for t in full[1]))
        records = list(map(json.loads, (self.d / 'plan.jsonl').read_text().splitlines()))
        self.assertEqual([r['status'] for r in records], ['published', 'rejected'], records)
        self.assertIn('collision', records[-1]['reason'])
        self.assertEqual(records[-1]['revision'], 1)
        after = self.simulate(LAUNCHER, 'warn', *args, '--threads', 4, '--load-state', 'hold.xml')
        self.assertEqual(after[0], [row for row in full[0] if row[0] >= 40])
        self.assertEqual(after[1:], full[1:])
        self.assertEqual(json.loads((self.d / 'plan.jsonl').read_text()), records[-1])


if __name__ == '__main__':
    unittest.main()
