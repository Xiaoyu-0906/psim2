"""Trip and trajectory parity when SUMO reads a psim2 checkpoint."""
import gzip
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
LAUNCHER = ROOT / 'tools/psim2-sumo'
NET = ROOT / 'examples/signal/road.net.xml'
SUMO = shutil.which('sumo')


def run(folder, engine, *args):
    proc = subprocess.run([engine, *map(str, args)], cwd=folder, text=True, capture_output=True, timeout=120)
    if proc.returncode:
        raise AssertionError((proc.args, proc.returncode, proc.stderr[-1400:]))


def trajectory(path, cut):
    with gzip.open(path, 'rb') as stream:
        for _, step in ET.iterparse(stream):
            if step.tag != 'timestep':
                continue
            if float(step.get('time')) >= cut:
                yield step.get('time'), sorted((v.get('id'), v.get('lane'), v.get('pos'), v.get('speed')) for v in step)
            step.clear()


def trips(path, cut):
    rows = [v.attrib for v in ET.parse(path).findall('tripinfo') if float(v.get('arrival')) >= cut]
    result = {v['id']: v for v in rows}
    if not result or len(result) != len(rows):
        raise AssertionError(f'empty or duplicate trip rows in {path}')
    return result


def compare_run(test, folder, net, routes, cut, end):
    """Use the original demand on both sides for vehicles outside the loader horizon."""
    common = ['-n', net, '-r', routes, '--end', end, '--seed', 42, '--no-step-log']
    run(folder, LAUNCHER, *common, '--psim2.sumo-order', '--save-state.times', cut,
        '--save-state.files', 'cut.xml', '--tripinfo-output', 'full.xml', '--fcd-output', 'full.xml.gz')
    run(folder, SUMO, *common, '--load-state', 'cut.xml', '--tripinfo-output', 'tail.xml',
        '--fcd-output', 'tail.xml.gz')
    full, tail = (trips(folder / name, cut) for name in ('full.xml', 'tail.xml'))
    test.assertEqual(full.keys(), tail.keys())
    for name, row in full.items():
        test.assertEqual(row, tail[name], name)
    samples = 0
    for a, b in zip(trajectory(folder / 'full.xml.gz', cut), trajectory(folder / 'tail.xml.gz', cut), strict=True):
        test.assertEqual(a[0], b[0])
        test.assertEqual(len(a[1]), len(b[1]), a[0])
        for expected, observed in zip(a[1], b[1]):
            test.assertEqual(expected, observed, a[0])
            samples += 1
    test.assertGreater(samples, 0)
    return len(full), sum(float(v['arrival']) > cut for v in full.values()), samples


class StateExport(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.folder = Path(d.name)

    def test_thread_independent_files(self):
        for n in (1, 4, 8):
            run(self.folder, ROOT / 'psim2/psim2', ROOT / 'examples/grid3x3/scene.psim2', '--threads', n,
                '--parallel-min-vehicles', 0, '--save-state.times', '0,30,183', '--save-state.files',
                'start.xml,middle.xml.gz,end.xml')
            current = [(self.folder / name).read_bytes() for name in ('start.xml', 'middle.xml.gz', 'end.xml')]
            if n == 1:
                baseline = current
            else:
                self.assertTrue(current == baseline, f'different checkpoint bytes at {n} threads')

    def check_type(self, type_id):
        explicit = type_id != 'DEFAULT_VEHTYPE'
        demand = ET.parse(NET.with_name('demand.rou.xml'))
        t = demand.find('vType')
        t.set('id', type_id)
        t.attrib.pop('speedFactor')
        if explicit:
            t.set('accel', '2.2')
        for v in demand.findall('vehicle'):
            if not explicit:
                v.attrib.pop('type')
        path = self.folder / 'demand.xml'
        demand.write(path)
        count, _, _ = compare_run(self, self.folder, NET, path, 6, 120)
        self.assertEqual(count, 3)
        doc = ET.parse(self.folder / 'cut.xml')
        self.assertTrue(any(key.endswith('noNamespaceSchemaLocation') for key in doc.getroot().attrib))
        self.assertIsNotNone(doc.find(f"vType[@id='{type_id}']"))
        for v in doc.findall('vehicle'):
            self.assertEqual('type' in v.attrib, explicit)
            self.assertEqual(bool(int(v.get('state').split()[0]) & 2), explicit)

    @unittest.skipUnless(SUMO, 'requires SUMO 1.28')
    def test_overridden_default(self):
        self.check_type('DEFAULT_VEHTYPE')

    @unittest.skipUnless(SUMO, 'requires SUMO 1.28')
    def test_named_type_without_deviation(self):
        self.check_type('car')

    @unittest.skipUnless(SUMO, 'requires SUMO 1.28')
    def test_declared_parameters(self):
        attrs = dict(id='car', vClass='passenger', speedFactor='normc(1.0123,0.003,0.81,1.31)',
                     carFollowModel='IDM', delta='3.5', stepping='0.25', accel='1.7', decel='3.5',
                     emergencyDecel='7', apparentDecel='3', tau='1.4', actionStepLength='2',
                     minGap='2', width='1.9', length='4.75', maxSpeed='32.1', desiredMaxSpeed='28',
                     personCapacity='5', boardingDuration='1.25', impatience='0.2', jmTimegapMinor='1.7',
                     laneChangeModel='LC2013', lcStrategic='1.15', lcCooperative='0.7', lcSpeedGain='0.2',
                     lcKeepRight='0.4', latAlignment='right', minGapLat='0.51', lcExperimental1='0.57')
        routes = ET.parse(NET.with_name('demand.rou.xml'))
        routes.find('vType').attrib = dict(attrs, jmStoplineCrossingGap='1.9')
        ET.SubElement(routes.find('vType'), 'param', key='parking.distanceto.weight', value='1.73')
        ET.SubElement(routes.getroot(), 'vType', id='DEFAULT_BUSTYPE', vClass='bus', sigma='0', speedDev='0')
        path = self.folder / 'demand.xml'
        routes.write(path)
        run(self.folder, LAUNCHER, '-n', NET, '-r', path, '-e', 20, '--save-state.times', 5,
            '--save-state.precision', 3, '--save-state.files', 'cut.xml')
        doc = ET.parse(self.folder / 'cut.xml')
        self.assertEqual(float(doc.find("vType[@id='DEFAULT_BUSTYPE']").get('sigma')), 0)
        car = doc.find("vType[@id='car']")
        self.assertEqual(car.find("param[@key='parking.distanceto.weight']").get('value'), '1.73')
        for k, v in attrs.items():
            try:
                number = float(v)
            except ValueError:
                self.assertEqual(car.get(k), v, k)
            else:
                self.assertEqual(float(car.get(k)), number, k)
        self.assertEqual(len(doc.find('vehicle').get('pos').split()[0].split('.')[1]), 3)
        run(self.folder, SUMO, '-n', NET, '--load-state', 'cut.xml', '--end', 30, '--save-state.times', 6,
            '--save-state.precision', 8, '--save-state.files', 'echo.xml')
        echoed = ET.parse(self.folder / 'echo.xml').find("vType[@id='car']")
        self.assertEqual(echoed.get('carFollowModel'), 'IDM')
        self.assertEqual(float(echoed.get('jmTimegapMinor')), 1.7)
        self.assertEqual(float(echoed.get('lcStrategic')), 1.15)
        self.assertEqual(float(echoed.get('lcExperimental1')), .57)
        self.assertEqual(echoed.find("param[@key='jmStoplineCrossingGap']").get('value'), '1.9')
        self.assertEqual([float(x) for x in echoed.get('speedFactor')[6:-1].split(',')], [1.0123, .003, .81, 1.31])


if __name__ == '__main__':
    unittest.main()
