"""A bus departing on a short exit can occupy a conflicting movement behind it."""
from pathlib import Path
import os
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import LAUNCHER, SUMO


@unittest.skipUnless(SUMO, 'requires SUMO 1.28')
class DepartureOrder(unittest.TestCase):
    def command(self, *args):
        p = subprocess.run(list(map(str, args)), cwd=self.d, text=True, capture_output=True, timeout=60, env=self.env)
        self.assertEqual(p.returncode, 0, p.stderr[-800:])

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / 'cache'))
        self.d.joinpath('nodes.xml').write_text(
            '<nodes><node id="east" x="100" y="0"/><node id="j" x="0" y="0"/>'
            '<node id="west" x="-200" y="0"/><node id="north" x="0" y="100"/></nodes>')
        edges = [('entry', 'east', 'j', 3.5, 11.1), ('out', 'j', 'west', 3.5, 11.1),
                 ('other', 'west', 'j', 3.5, 11.1), ('branch', 'j', 'north', 8, 11.7)]
        self.d.joinpath('edges.xml').write_text(
            '<edges>' + ''.join(f'<edge id="{e}" from="{a}" to="{b}" width="{width}" speed="{v}" priority="3"/>'
                                 for e, a, b, width, v in edges) + '</edges>')
        self.d.joinpath('connections.xml').write_text(
            '<connections><connection from="entry" to="branch"/><connection from="entry" to="out"/>'
            '<connection from="other" to="branch"/></connections>')
        self.command(Path(SUMO).with_name('netconvert'), '-n', 'nodes.xml', '-e', 'edges.xml', '-x',
                     'connections.xml', '--no-turnarounds', '-o', 'net.xml')
        net = ET.parse(self.d / 'net.xml')
        for key in ('entry', 'branch'):
            net.find(f"edge[@id='{key}']/lane").set('length', '0.2')
        net.write(self.d / 'net.xml')

    def trace(self, exe, *opts):
        self.command(exe, '-n', 'net.xml', '-r', 'routes.xml', '--end', '5', '--no-step-log',
                     '--fcd-output', 'frames.xml', *opts)
        return [(float(t.get('time')), v.get('lane'), float(v.get('pos')), float(v.get('speed')))
                for t in ET.parse(self.d / 'frames.xml').iter('timestep') for v in t if v.get('id') == 'car']

    def test_simultaneous_departures(self):
        bus = ('<vehicle id="bus" type="bus" depart="1" departLane="best" departPos="base" departSpeed="0">'
               '<route edges="branch"/></vehicle>')
        car = ('<vehicle id="car" type="car" depart="1" departLane="best" departPos="base" departSpeed="max">'
               '<route edges="entry out"/></vehicle>')
        for demand, start in ((car, 11.1), (bus + car, 0), (car + bus, 11.1),
                              (bus.replace('depart="1"', 'depart="0"') + car, 11.1)):
            with self.subTest(demand=demand):
                self.d.joinpath('routes.xml').write_text(
                    '<routes><vType id="bus" vClass="bus" length="11" minGap="2.6" accel="1.1" '
                    'decel="3.5" speedDev="0" sigma="0" width="2.6"/>'
                    '<vType id="car" length="4.6" minGap="2.2" accel="2.2" decel="4" speedDev="0" '
                    'sigma="0" width="1.9"/>' + demand + '</routes>')
                expected = self.trace(SUMO)
                self.assertEqual(expected[0], (1, 'entry_0', 0.2, start))
                self.assertEqual(len(expected), 4)
                self.assertEqual(self.trace(LAUNCHER, '--psim2.sumo-order'), expected)
                self.assertEqual(self.trace(LAUNCHER, '--threads', 4), expected)


if __name__ == '__main__':
    unittest.main()
