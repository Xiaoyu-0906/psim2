"""Cars of twelve kinds without random behaviour: in SUMO's processing order each car moves as in SUMO 1.28."""
from math import cos, pi, sin
from pathlib import Path
import heapq
import os
import random
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import LAUNCHER, SUMO, rows, same_state

NETS = {
    "blocks": ["--grid", "--grid.number", "5", "--grid.length", "45", "--grid.attach-length", "100"],
    "rings": ["--spider", "--spider.arm-number", "6", "--spider.circle-number", "2", "--spider.space-radius", "90"],
    "lights": ["--grid", "--grid.number", "4", "--grid.length", "120", "--grid.attach-length", "120", "--tls.guess"],
}


def network(folder, kind):
    if kind in NETS:
        command = ["netgenerate", *NETS[kind], "-L", "3", "--no-turnarounds"]
    else:  # a three-lane roundabout with six arms
        nodes, edges = ["<nodes>"], ["<edges>"]
        for i in range(6):
            x, y = cos(pi * i / 3), sin(pi * i / 3)
            nodes.append(f'<node id="c{i}" x="{32 * x:.2f}" y="{32 * y:.2f}"/>'
                         f'<node id="o{i}" x="{200 * x:.2f}" y="{200 * y:.2f}"/>')
            edges.append(f'<edge id="in{i}" from="o{i}" to="c{i}" numLanes="3" speed="13.89" priority="1"/>'
                         f'<edge id="out{i}" from="c{i}" to="o{i}" numLanes="2" speed="13.89" priority="1"/>'
                         f'<edge id="r{i}" from="c{i}" to="c{(i + 1) % 6}" numLanes="3" speed="11" priority="3"/>')
        (folder / "a.nod.xml").write_text("\n".join([*nodes, "</nodes>"]))
        (folder / "a.edg.xml").write_text("\n".join([*edges, "</edges>"]))
        command = ["netconvert", "-n", "a.nod.xml", "-e", "a.edg.xml", "--roundabouts.guess"]
    subprocess.run([Path(SUMO).with_name(command[0]), *command[1:], "-o", "net.xml"], cwd=folder, check=True,
                   capture_output=True, timeout=30)


def demand(folder, seed, until=180, gap=.55):
    """Routes between the borders of the network, by distance. The kinds of cars differ in most parameters."""
    root = ET.parse(folder / "net.xml").getroot()
    length = {e.get("id"): float(e.find("lane").get("length")) for e in root.iter("edge") if e.get("function") != "internal"}
    after = {e: [] for e in length}
    for c in root.iter("connection"):
        if c.get("from") in length and c.get("to") not in after[c.get("from")]:
            after[c.get("from")].append(c.get("to"))
    entered = {e for es in after.values() for e in es}
    sources = sorted(set(length) - entered) or sorted(length)
    targets = sorted(e for e in length if not after[e]) or sorted(length)

    def route(a, b):
        heap, seen = [(0., a, (a,))], set()
        while heap:
            d, e, path = heapq.heappop(heap)
            if e == b:
                return path
            if e not in seen:
                seen.add(e)
                for f in after[e]:
                    heapq.heappush(heap, (d + length[f], f, (*path, f)))
        return None

    rnd = random.Random(seed)
    out = ["<routes>"]
    for k in range(12):
        out.append(f'<vType id="t{k}" sigma="0" speedDev="0" speedFactor="{rnd.uniform(.7, 1.3):.2f}" '
                   f'accel="{rnd.uniform(1.2, 3.2):.1f}" decel="{rnd.uniform(3.5, 5.5):.1f}" '
                   f'length="{rnd.choice((4.3, 5, 5, 7, 12))}" minGap="{rnd.uniform(1.5, 2.8):.1f}" '
                   f'tau="{rnd.uniform(1, 1.6):.1f}" lcCooperative="{rnd.choice((1, 1, .6))}" '
                   f'lcSpeedGain="{rnd.choice((1, 1, 2))}"/>')
    t = 0.
    while t < until:
        path = route(rnd.choice(sources), rnd.choice(targets))
        if path and len(path) > 1:
            out.append(f'<vehicle id="v{len(out)}" type="t{rnd.randrange(12)}" depart="{int(t)}" '
                       f'departLane="{rnd.choice(("best", "free", "first"))}" '
                       f'departSpeed="{rnd.choice(("max", "0", "desired"))}"><route edges="{" ".join(path)}"/></vehicle>')
        t += rnd.expovariate(1 / gap)
    (folder / "cars.rou.xml").write_text("\n".join([*out, "</routes>"]))


def positions(folder, name, binary, *options):
    subprocess.run([binary, "-n", "net.xml", "-r", "cars.rou.xml", "--end", "240", "--fcd-output", name + ".xml",
                    "--no-step-log", "--no-warnings", *options], cwd=folder, check=True, capture_output=True, timeout=120,
                   env=dict(os.environ, PSIM2_CACHE_DIR=str(folder / "cache")))
    return folder / (name + ".xml")


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class TestSameCars(unittest.TestCase):
    def check(self, kind, seed):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            network(folder, kind)
            demand(folder, seed)
            expected = rows(positions(folder, "sumo", SUMO))
            data = rows(positions(folder, "order", LAUNCHER, "--psim2.sumo-order"))
            self.assertGreater(len(expected), 10000)
            for a, b in zip(expected, data):
                if not same_state(a, b):
                    self.fail(f"{kind} {seed}: {a} != {b}")
            self.assertEqual(len(expected), len(data))
            # psim2's own order: one and four threads
            one = positions(folder, "one", LAUNCHER, "--threads", "1").read_bytes()
            four = positions(folder, "four", LAUNCHER, "--threads", "4").read_bytes()
            self.assertEqual(one, four)

    def test_blocks(self):
        self.check("blocks", 7)

    def test_rings(self):
        for seed in (6, 8):
            with self.subTest(seed=seed):
                self.check("rings", seed)

    def test_lights(self):
        self.check("lights", 1)

    def test_roundabout(self):
        for seed in (1, 12):
            with self.subTest(seed=seed):
                self.check("roundabout", seed)


if __name__ == "__main__":
    if len(sys.argv) > 1:  # KIND SEED ...
        for n in sys.argv[2:]:
            TestSameCars().check(sys.argv[1], int(n))
            print(sys.argv[1], n, "equal", flush=True)
    else:
        unittest.main()
