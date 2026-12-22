"""Compare all interval rows and attributes, including absent values, and thread bytes."""
import gzip
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

# SUMO includes host measurements that vary even for identical simulations.
HOST_FIELDS = {"clockBegin", "clockEnd", "clockDuration", "traciDuration", "realTimeFactor",
               "vehicleUpdatesPerSecond", "personUpdatesPerSecond"}
ROOT = Path(__file__).resolve().parents[1]
LAUNCHER = ROOT / 'tools/psim2-sumo'
SUMO = Path(os.environ.get('SUMO_HOME', '')) / 'bin/sumo'
if not SUMO.is_file():
    SUMO = shutil.which('sumo')
EXAMPLE = ROOT / 'examples/signal/scene.sumocfg'
MEAN = """<additional>
  <edgeData id="all" file="all.xml.gz" freq="10" withInternal="true" excludeEmpty="true"/>
  <laneData id="bylane" file="lanes.xml" period="10" begin="4" end="17" excludeEmpty="defaults" minSamples="3"/>
  <edgeData id="weights" file="weights.xml.gz" period="30" minSamples="1" excludeEmpty="true"/>
  <edgeData id="selected" file="mask.xml" period="10" writeAttributes="traveltime speed" excludeEmpty="true"/>
  <edgeData id="cap" file="cap.xml" begin="5" end="19" excludeEmpty="true" maxTraveltime="4" vTypes="car"/>
  <laneData id="empty" file="empty.xml" vTypes="absent" excludeEmpty="true"/>
</additional>"""


def rows(path):
    with (gzip.open if path.suffix == '.gz' else open)(path, 'rb') as stream:
        root = ET.parse(stream).getroot()
    return [(item.tag, item.attrib) for item in root.iter() if item is not root]


def same_state(a, b):
    """Two rows of a trajectory. Names, times and lanes are equal. Positions, speeds and angles may differ by one in the
    last printed digit: compilers and processors round differently, so one program can print 1.00 and the other 1.01."""
    if a[0] != b[0] or a[1].keys() != b[1].keys():
        return False
    for key, value in a[1].items():
        if value != b[1][key]:
            if key not in ("x", "y", "z", "pos", "speed", "angle", "slope"):
                return False
            difference = abs(float(value) - float(b[1][key]))
            if min(difference, abs(360 - difference) if key == "angle" else difference) > .0101:
                return False
    return True


def compare(folder, args, content, cli=()):
    snapshots = {}
    reference = {}
    sizes = {}
    for mode, binary, extra in [('sumo', SUMO, []), ('order', LAUNCHER, ['--psim2.sumo-order']),
                                ('one', LAUNCHER, ['--threads', '1']), ('four', LAUNCHER, ['--threads', '4'])]:
        d = folder / mode
        d.mkdir()
        add = d / 'extra.add.xml'
        add.write_text(content)
        run = subprocess.run([binary, *args, '-a', add, *cli, *extra, '--no-step-log'], cwd=d,
                             env=dict(os.environ, PSIM2_CACHE_DIR=str(folder / 'cache')), text=True, capture_output=True)
        if run.returncode:
            raise AssertionError(f'{mode}: {run.stderr[:750]}')
        for path in sorted(d.glob('*.xml*')):
            if path == add:
                continue
            data = rows(path)
            name = path.name
            sizes[name] = (len(data), sum(len(a) for _, a in data))
            if mode == 'sumo':
                if data and data[0][0] == "performance":
                    for key in HOST_FIELDS:
                        data[0][1].pop(key)
                reference[name] = data
            else:
                expected = reference[name]
                if len(expected) != len(data):
                    raise AssertionError(f'{mode}/{name}: expected {len(expected)} rows, got {len(data)}')
                for i, (a, b) in enumerate(zip(expected, data)):
                    if a != b:
                        raise AssertionError(f'{mode}/{name}/{i}: {a} != {b}')
            if mode == 'one':
                snapshots[name] = path.read_bytes()
            if mode == 'four' and path.read_bytes() != snapshots[name]:
                raise AssertionError(f'1/4 byte mismatch in {name}')
        if not reference or set(reference) != {p.name for p in d.glob('*.xml*') if p != add}:
            raise AssertionError('missing interval output')
    return sizes


@unittest.skipUnless(SUMO, 'SUMO 1.28 is required')
class TestMeasurements(unittest.TestCase):
    def test_mean(self):
        with tempfile.TemporaryDirectory() as d:
            sizes = compare(Path(d), ['-c', EXAMPLE, '-e', '73'], MEAN,
                            ['--edgedata-output', 'edges.xml', '--lanedata-output', 'cli.xml'])
            self.assertEqual(len(sizes), 8)
            with gzip.open(Path(d) / "four/weights.xml.gz") as stream:
                row = ET.parse(stream).find(".//interval[@begin='30.00']/edge[@id='A1B1']")
                # The overlap speed would give about 155 seconds here.
                self.assertEqual(row.get("traveltime"), "301.53")
                self.assertEqual(row.get("distance"), "9.50")
            self.assertGreater(sizes['all.xml.gz'][1], 200)

    def test_short_step(self):
        with tempfile.TemporaryDirectory() as d:
            compare(Path(d), ['-c', EXAMPLE, '-e', '47.5', '--step-length', '.5'], MEAN)

    def test_offset_and_grouping(self):
        with tempfile.TemporaryDirectory() as d:
            content = """<additional>
              <laneData id="l" file="common.xml" period="20" begin="0" excludeEmpty="true"/>
              <edgeData id="e" file="common.xml" period="10" begin="0" excludeEmpty="true"/>
            </additional>"""
            compare(Path(d), ['-c', EXAMPLE, '-b', '3', '-e', '49'], content)

    def test_teleport_reminders(self):
        # The first transfer enters lane 0 virtually. The turn requires lane 1.
        # SUMO keeps the original reminders when it reinserts the vehicle.
        with tempfile.TemporaryDirectory() as d:
            base = Path(d)
            net = base / 'grid.xml'
            generator = Path(SUMO).with_name("netgenerate")
            subprocess.run([generator, "--grid", "--grid.number", "4", "--grid.length", "95",
                            "--default.lanenumber", "2", "--default-junction-type", "traffic_light",
                            "--tls.default-type", "static", "--no-turnarounds", "-o", net],
                           cwd=d, check=True, capture_output=True)
            tree = ET.parse(net)
            for phase in tree.iter('phase'):
                phase.set('state', 'r' * len(phase.get('state')))
            tree.write(net)
            routes = base / 'demand.xml'
            routes.write_text("""<routes><vType id="car" sigma="0" speedDev="0" speedFactor="1"/>
              <vehicle type="car" id="test" depart="0"><route edges="A2B2 B2C2 C2C3"/></vehicle></routes>""")
            compare(base, ['-n', net, '-r', routes, '--time-to-teleport', '4', '-e', '80'],
                    """<additional><laneData id="test" file="tele.xml" excludeEmpty="true" period="20"/>
                       <edgeData id="totals" file="edges.xml" excludeEmpty="true"/></additional>""")
            totals = ET.parse(base / "four/edges.xml")
            self.assertEqual(totals.find(".//edge[@id='A2B2']").get('teleported'), '1')
            self.assertEqual(totals.find(".//edge[@id='B2C2']").get('entered'), '1')

    def test_restored_speed_limit(self):
        # A sign overrides class limits while it is active. The base speed on
        # the lane is lower than the speed for this particular vehicle class.
        with tempfile.TemporaryDirectory() as d:
            base = Path(d)
            net = ET.parse(EXAMPLE.parent / 'road.net.xml')
            kind = ET.Element('type', id='special')
            ET.SubElement(kind, 'restriction', vClass='passenger', speed='10')
            net.getroot().insert(1, kind)
            net.find("edge[@id='A1B1']").set('type', 'special')
            net.find(".//lane[@id='A1B1_0']").set('speed', '5')
            net.write(base / 'n.xml')
            routes = base / 'r.xml'
            routes.write_text("""<routes>
              <vType id="c" sigma="0" speedFactor="1" speedDev="0"/>
              <vTypeDistribution id="dist" vTypes="c"/>
              <vehicle id="x" type="c" depart="0"><route edges="A1B1 B1C1"/></vehicle>
            </routes>""")
            compare(base, ['-n', base / 'n.xml', '-r', routes, '-e', '10'], """<additional>
              <variableSpeedSign id="s" lanes="A1B1_0">
                <step time="0" speed="2"/><step time="3"/>
              </variableSpeedSign>
              <edgeData id="e" file="e.xml" period="5" edges="B1C1 A1B1" vTypes="dist"/>
            </additional>""", ['--fcd-output', 'f.xml'])
            speeds = [float(x.get('speed')) for x in ET.parse(base / 'four/f.xml').iter('vehicle')]
            self.assertGreater(max(speeds), 5)
            self.assertGreater(float(ET.parse(base / 'four/e.xml').find(".//edge[@id='A1B1']").get('distance')), 0)

    def test_empty_measurement_window_fails_preflight(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / 'empty.xml'
            for tag in ('edgeData', 'laneData'):
                path.write_text(f'<additional><{tag} id="bad" begin="12" end="12"'
                                ' period="10" file="empty-out.xml"/></additional>')
                for flag in (['--psim2.check'], []):
                    run = subprocess.run([LAUNCHER, *flag, '-c', EXAMPLE, '-a', path],
                                         cwd=d, text=True, capture_output=True)
                    self.assertNotEqual(run.returncode, 0)
                    self.assertIn('invalid interval', run.stderr + run.stdout)
                    self.assertFalse((Path(d) / 'empty-out.xml').exists())

    def test_unsupported(self):
        with tempfile.TemporaryDirectory() as d:
            for kind in ('emissions', 'harmonoise'):
                path = Path(d) / 'bad.xml'
                path.write_text(f'<additional><edgeData id="x" type="{kind}" file="badout.xml"/></additional>')
                run = subprocess.run([LAUNCHER, '-c', EXAMPLE, '-a', path], cwd=d, text=True, capture_output=True)
                self.assertNotEqual(run.returncode, 0)
                self.assertIn('unsupported edgeData', run.stderr)
                self.assertFalse((Path(d) / 'badout.xml').exists())


if __name__ == '__main__':
    unittest.main()
