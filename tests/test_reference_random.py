"""Reference draws with Krauss demand, stable road IDs and detached snapshots."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import SUMO, LAUNCHER, ROOT, rows
from test_net_updates import add_side_road

ORDER = "--psim2.ordered-parallel"
SERIAL = "--psim2.sumo-order"
RANDOM = "--psim2.reference-random"


class ReferenceDraws(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.d = Path(tmp.name)
        self.addCleanup(tmp.cleanup)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        core = (ROOT / "examples/signal/road.net.xml").read_text()
        # Removal at the first revision changes every remaining lane's numeric ID.
        extra = ET.fromstring(add_side_road(core))
        extra.find("junction[@id='left']").attrib.update(x="0", y="40")
        extra.find("junction[@id='right']").attrib.update(x="20", y="40")
        ET.ElementTree(extra).write(self.d / "base.xml")
        (self.d / "bare.xml").write_text(core)
        (self.d / "changed.xml").write_text(core.replace('duration="42"', 'duration="40"', 1))
        routes = ET.Element("routes")
        ET.SubElement(routes, "vType", id="car", sigma="0.22", speedDev="0.12")
        ET.SubElement(routes, "route", id="east", edges="A1B1 B1C1")
        ET.SubElement(routes, "route", id="north", edges="B0B1 B1B2")
        for i in range(76):
            ET.SubElement(routes, "vehicle", id=f"v{i}", type="car", route=("east", "north")[i % 2],
                          depart=str(i), departLane="best", departPos="random_free", departSpeed="max")
        ET.ElementTree(routes).write(self.d / "input.xml")

    def run_app(self, engine, *flags, seed=42, step=1, fail=None):
        args = [engine, "-n", "base.xml", "-r", "input.xml", "--seed", seed, "--step-length", step,
                "--end", 120, "--no-warnings", "--no-step-log", "--fcd-output", "frames.xml",
                "--tripinfo-output", "trips.xml", "--tripinfo-output.write-unfinished", *flags]
        p = subprocess.run(list(map(str, args)), capture_output=True, cwd=self.d, env=self.env, text=True, timeout=90)
        if fail:
            self.assertNotEqual(p.returncode, 0)
            self.assertIn(fail, p.stdout + p.stderr)
            return
        self.assertEqual(p.returncode, 0, p.stderr[-670:])
        return rows(self.d / "frames.xml"), rows(self.d / "trips.xml")

    @unittest.skipUnless(SUMO, "requires SUMO 1.28")
    def test_fixed_vehicle_demand(self):
        def selected(items):
            return [(tag, tuple(fields.get(k) for k in ("time", "id", "lane", "pos", "speed"))) for tag, fields in items]
        observations = []
        for seed, step in [(1, 1), (42, 0.5), (103, 1)]:
            with self.subTest(seed=seed, step=step):
                expected, trips = self.run_app(SUMO, seed=seed, step=step)
                ref = self.run_app(LAUNCHER, SERIAL, RANDOM, seed=seed, step=step)
                active = self.run_app(LAUNCHER, ORDER, RANDOM, "--threads", 6, seed=seed, step=step)
                self.assertEqual(active, ref)
                self.assertGreater(len(expected), 500)
                self.assertEqual(selected(ref[0]), selected(expected))
                def factors(xml):
                    return {v["id"]: v["speedFactor"] for tag, v in xml if tag == "tripinfo"}
                self.assertEqual(factors(trips), factors(ref[1]))
                observations.append(expected)
        self.assertEqual(len(observations), 3)
        self.assertNotEqual(observations[0], observations[-1])

    def test_previews_reindex_and_restore(self):
        control, trips = self.run_app(LAUNCHER, SERIAL, RANDOM)
        (self.d / "plan").write_text("3 0 dryRun bare.xml\n3 0 publish bare.xml\n6 1 publish changed.xml\n"
                                    "26 1 publish base.xml\n28 2 access side_0 bus\n31 3 restore side_0\n"
                                    "34 4 publish bare.xml\n")
        flags = ("--psim2.net-updates", "plan")
        live = self.run_app(LAUNCHER, ORDER, RANDOM, "--threads", 4, *flags, "--save-state.times", "12,30",
                            "--save-state.files", "first.xml,second.xml")
        self.assertEqual(live, (control, trips))
        def records():
            return [json.loads(x) for x in (self.d / "plan.jsonl").read_text().splitlines()]
        log = records()
        self.assertEqual([row["status"] for row in log],
                         ["preview", "published", "rejected", "published", "published", "published", "published"])
        for at, name, workers in [(12, "first.xml", 1), (30, "second.xml", 6)]:
            self.assertIn("revision=11 ", (self.d / name).read_text())
            tail, finished = self.run_app(LAUNCHER, ORDER, RANDOM, "--threads", workers, *flags,
                                          "--load-state", name)
            first = next(i for i, (tag, v) in enumerate(control) if tag == "timestep" and float(v["time"]) == at)
            self.assertEqual(tail, control[first:])
            self.assertEqual(records(), [row for row in log if row["timeMs"] >= 1000 * at])
            self.assertTrue(finished)
            self.assertEqual(finished, [row for row in trips if float(row[1]["arrival"]) < 0
                                        or float(row[1]["arrival"]) >= at])
        self.run_app(LAUNCHER, ORDER, *flags, "--load-state", "first.xml", fail="reference random mode")
        self.run_app(LAUNCHER, ORDER, RANDOM, *flags, "--load-state", "first.xml",
                     seed=53, fail="reference random seed")
        self.run_app(LAUNCHER, RANDOM, fail="requires")
        self.run_app(LAUNCHER, RANDOM, "--psim2.check-json", fail="requires")


if __name__ == "__main__":
    unittest.main()
