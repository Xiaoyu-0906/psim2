"""Road publication contracts on an independent two-edge fixture."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
LAUNCH = ROOT / "tools/psim2-sumo"
LIB = ROOT / "psim2/build" / ("libpsim2.dylib" if sys.platform == "darwin" else "libpsim2.so")


def road(length=40, speed=10):
    return f"""<net version="1.20">
    <edge id="a" from="x" to="y"><lane id="a_0" index="0" speed="10" length="100" shape="0,0 100,0"/></edge>
    <edge id="b" from="y" to="z"><lane id="b_0" index="0" speed="{speed}" length="{length}" shape="100,0 140,0"/></edge>
    <junction id="x" type="dead_end" incLanes="" intLanes=""/>
    <junction id="y" type="priority" incLanes="a_0" intLanes="">
        <request index="0" response="0" foes="0" cont="0"/>
    </junction>
    <junction id="z" type="dead_end" incLanes="b_0" intLanes=""/>
    <connection from="a" to="b" fromLane="0" toLane="0" dir="s" state="M"/>
    </net>"""


def add_side_road(xml):
    # Prepend so that removal reindexes every other road and lane.
    edge = ('<edge id="side" from="left" to="right">'
            '<lane id="side_0" index="0" speed="10" length="20" shape="0,40 20,40"/></edge>')
    nodes = ('<junction id="left" type="dead_end" incLanes="" intLanes=""/>'
             '<junction id="right" type="dead_end" incLanes="side_0" intLanes=""/>')
    return xml.replace('<edge ', edge + '<edge ', 1).replace('</net>', nodes + '</net>')


def split_road():
    """Two equally good continuations from the same lane."""
    xml = ET.fromstring(road())
    out = xml.find("edge[@id='b']")
    ET.SubElement(out, "lane", id="b_1", index="1", speed="10", length="40", shape="100,3 140,3")
    xml.find("junction[@id='z']").set("incLanes", "b_0 b_1")
    crossing = xml.find("junction[@id='y']")
    crossing.find("request").attrib.update(response="00", foes="00")
    ET.SubElement(crossing, "request", index="1", response="00", foes="00", cont="0")
    ET.SubElement(xml, "connection", {"from": "a", "to": "b", "fromLane": "0",
                                     "toLane": "1", "dir": "s", "state": "M"})
    return ET.tostring(xml, encoding="unicode")


def signal(rows=("00", "01"), states=("O", "o"), phases=(("Gr", 10), ("yr", 3), ("rG", 10), ("ry", 3)), indices=(0, 1)):
    """A fixed-time merge. Swapping rows and states mimics netconvert re-deriving priority."""
    program = "".join(f'<phase duration="{d}" state="{s}"/>' for s, d in phases)
    return f"""<net version="1.20">
    <edge id="a" from="x" to="y"><lane id="a_0" index="0" speed="10" length="100" shape="0,0 100,0"/></edge>
    <edge id="c" from="w" to="y"><lane id="c_0" index="0" speed="10" length="100" shape="100,-100 100,0"/></edge>
    <edge id="b" from="y" to="z"><lane id="b_0" index="0" speed="10" length="40" shape="100,0 140,0"/></edge>
    <tlLogic id="y" type="static" programID="0" offset="0">{program}</tlLogic>
    <junction id="x" type="dead_end" incLanes="" intLanes=""/>
    <junction id="w" type="dead_end" incLanes="" intLanes=""/>
    <junction id="y" type="traffic_light" incLanes="a_0 c_0" intLanes="">
        <request index="0" response="{rows[0]}" foes="10" cont="0"/>
        <request index="1" response="{rows[1]}" foes="01" cont="0"/>
    </junction>
    <junction id="z" type="dead_end" incLanes="b_0" intLanes=""/>
    <connection from="a" to="b" fromLane="0" toLane="0" tl="y" linkIndex="{indices[0]}" dir="s" state="{states[0]}"/>
    <connection from="c" to="b" fromLane="0" toLane="0" tl="y" linkIndex="{indices[1]}" dir="r" state="{states[1]}"/>
    </net>"""


def queue(rows=("00", "01"), states=("O", "o")):
    """A side car squeezes into a short road b behind a red light; a queued car on a is left inside minGap."""
    return f"""<net version="1.20">
    <edge id="a" from="x" to="y"><lane id="a_0" index="0" speed="10" length="100" shape="0,0 100,0"/></edge>
    <edge id="c" from="w" to="y"><lane id="c_0" index="0" speed="10" length="100" shape="100,-100 100,0"/></edge>
    <edge id="b" from="y" to="z"><lane id="b_0" index="0" speed="10" length="14" shape="100,0 114,0"/></edge>
    <edge id="d" from="z" to="v"><lane id="d_0" index="0" speed="10" length="100" shape="114,0 214,0"/></edge>
    <tlLogic id="y" type="static" programID="0" offset="0"><phase duration="20" state="rG"/>
        <phase duration="3" state="ry"/><phase duration="20" state="Gr"/><phase duration="3" state="yr"/></tlLogic>
    <tlLogic id="z" type="static" programID="0" offset="0"><phase duration="30" state="r"/>
        <phase duration="27" state="G"/><phase duration="3" state="y"/></tlLogic>
    <junction id="x" type="dead_end" incLanes="" intLanes=""/>
    <junction id="w" type="dead_end" incLanes="" intLanes=""/>
    <junction id="y" type="traffic_light" incLanes="a_0 c_0" intLanes="">
        <request index="0" response="{rows[0]}" foes="10" cont="0"/>
        <request index="1" response="{rows[1]}" foes="01" cont="0"/>
    </junction>
    <junction id="z" type="traffic_light" incLanes="b_0" intLanes="">
        <request index="0" response="0" foes="0" cont="0"/>
    </junction>
    <junction id="v" type="dead_end" incLanes="d_0" intLanes=""/>
    <connection from="a" to="b" fromLane="0" toLane="0" tl="y" linkIndex="0" dir="s" state="{states[0]}"/>
    <connection from="c" to="b" fromLane="0" toLane="0" tl="y" linkIndex="1" dir="r" state="{states[1]}"/>
    <connection from="b" to="d" fromLane="0" toLane="0" tl="z" linkIndex="0" dir="s" state="O"/>
    </net>"""


def car(name, edges, pos, speed=0, depart=0):
    return (f'<vehicle id="{name}" type="car" depart="{depart}" departPos="{pos}" departSpeed="{speed}">'
            f'<route edges="{edges}"/></vehicle>')


class NetworkUpdates(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="update test ")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        (self.root / "initial.xml").write_text(road())
        self.schedule = self.root / "updates"
        self.net = self.root / "candidate network.xml"
        self.demand = self.root / "routes.xml"

    def traffic(self, *vehicles):
        self.demand.write_text('<routes><vType id="car" speedDev="0" sigma="0"/>' + ''.join(vehicles) + '</routes>')

    def launch(self, plan="", *options):
        args = [LAUNCH, "-n", "initial.xml", "-r", self.demand, "--step-length", "0.2", "--end", "35",
                "--fcd-output", "fcd.xml", "--tripinfo-output", "trip.xml", "--no-step-log", *options]
        if plan:
            self.schedule.write_text(plan)
            args += ["--psim2.net-updates", self.schedule]
        subprocess.run(args, cwd=self.root, check=True, timeout=30)
        receipts = ([json.loads(line) for line in (self.root / "updates.jsonl").read_text().splitlines()]
                    if plan else [])
        return receipts, [(self.root / name).read_bytes() for name in ("fcd.xml", "trip.xml")]

    def test_preview_reject_and_repeated_publish(self):
        self.traffic(car("one", "a b", 10, 3))
        self.net.write_text(road(speed=4))
        baseline = self.launch()[1]
        receipts, files = self.launch('1 0 dryRun "candidate network.xml"\n1 1 publish initial.xml\n')
        self.assertEqual(files, baseline)
        self.assertEqual([x["status"] for x in receipts], ["preview", "rejected"])
        self.assertIn("stale", receipts[-1]["reason"])
        receipts, files = self.launch('1 0 publish "candidate network.xml"\n2 1 publish initial.xml\n')
        self.assertEqual([x["revision"] for x in receipts], [1, 2])
        self.assertEqual(files, baseline)

    def test_physical_receipt_escapes_ids_and_preserves_precision(self):
        self.traffic(car(r'车\A&quot;1', "a b", 10.123456789012345, 3))
        self.net.write_text(add_side_road(road()))
        plan = '0.2 0 dryRun "candidate network.xml"\n0.2 0 publish "candidate network.xml"\n'
        rows, _ = self.launch(plan)
        self.assertEqual([r["status"] for r in rows], ["preview", "published"])
        self.assertEqual(rows[0]["physicalMigration"], rows[1]["physicalMigration"])
        vehicle, = rows[1]["physicalMigration"]["vehicles"]
        self.assertEqual(vehicle["id"], r'车\A"1')
        self.assertEqual(vehicle["positionBefore"], 10.123456789012345)
        self.assertEqual(vehicle["positionBefore"], vehicle["positionAfter"])

    def test_unrelated_edit_keeps_a_chosen_continuation(self):
        # At departure, lcContRight chooses b_1. Dropping an earlier edge
        # renumbers the entire route. Drawing again at t=1 picks b_0 instead.
        split = split_road()
        (self.root / "initial.xml").write_text(add_side_road(split))
        self.net.write_text(split)
        self.demand.write_text('<routes><vType id="car" speedDev="0" sigma="0" '
                               'lcContRight="0.5" lcKeepRight="0"/>' + car("one", "a b", 10, 3) + '</routes>')
        baseline = self.launch("", "--seed", "42")[1]

        def entry_lane(files):
            return next(v.get("lane") for v in ET.fromstring(files[0]).iter("vehicle")
                        if v.get("lane").startswith("b_"))

        self.assertEqual(entry_lane(baseline), "b_1")
        plan = '1 0 publish "candidate network.xml"\n3 1 publish initial.xml\n'
        rows, files = self.launch(plan, "--seed", "42")
        self.assertEqual([r["status"] for r in rows], ["published", "published"], rows)
        self.assertEqual(entry_lane(files), entry_lane(baseline))
        self.assertEqual(files, baseline)

        self.net.write_text(road())
        # A promised turn protects the junction. A rejected edit must not
        # change the continuation either.
        rows, files = self.launch('1 0 publish "candidate network.xml"', "--seed", "42")
        self.assertIn("committed junction y", rows[0]["reason"])
        self.assertEqual(files, baseline)
        # Immediately after insertion (before that commitment), removing
        # the selected lane must invalidate the cached choice.
        rows, files = self.launch('0.2 0 publish "candidate network.xml"', "--seed", "42")
        self.assertEqual(rows[0]["status"], "published", rows)
        self.assertEqual(entry_lane(files), "b_0")
        self.assertEqual(len(ET.fromstring(files[1]).findall("tripinfo")), 1)

    def test_queue_compression_and_rollback(self):
        self.traffic(car("lead", "b", 26), car("rear", "b", 17))
        self.net.write_text(road(length=28))
        baseline = self.launch()[1]
        preview, files = self.launch('0.2 0 dryRun "candidate network.xml"')
        self.assertEqual(files, baseline)
        self.assertEqual(preview[0]["status"], "preview", preview)
        self.assertLess(preview[0]["physicalMigration"]["vehicles"][1]["queueAdjustment"], 0)
        receipt, _ = self.launch('0.2 0 publish "candidate network.xml"')
        self.assertEqual(receipt[0]["physicalMigration"]["vehicles"], preview[0]["physicalMigration"]["vehicles"])
        self.net.write_text(road(length=12))
        receipt, files = self.launch('0.2 0 publish "candidate network.xml"')
        self.assertEqual(receipt[0]["status"], "rejected")
        self.assertEqual(files, baseline)

    def test_unmoved_upstream_follower(self):
        self.traffic(car("front", "b", 10), car("rear", "a b", 97, 4))
        self.net.write_text(road(length=39))
        baseline = self.launch()[1]
        receipts, files = self.launch('0.2 0 publish "candidate network.xml"')
        self.assertEqual(files, baseline)
        self.assertIn("following distance", receipts[0]["reason"], receipts)
        check = receipts[0]["physicalMigration"]["followingChecks"][0]
        self.assertTrue(check["crossLane"])
        self.assertFalse(check["followerMigrated"])
        self.assertLess(check["gap"], check["requiredGap"])
        self.net.write_text(road(length=41))
        receipts, _ = self.launch('0.2 0 publish "candidate network.xml"')
        self.assertEqual(receipts[0]["status"], "published", receipts)
        self.assertTrue(receipts[0]["physicalMigration"]["followingChecks"][0]["crossLane"])

    def test_reordered_changed_network(self):
        self.traffic(car("front", "b", 15), car("rear", "a b", 15))
        self.net.write_text(road(speed=7))
        plan = '1 0 publish "candidate network.xml"'
        first, original = self.launch(plan)
        self.assertEqual(first[0]["status"], "published")
        self.assertFalse(first[0]["unchanged"])
        tree = ET.parse(self.net)
        root = tree.getroot()
        root[0], root[1] = root[1], root[0]
        tree.write(self.net)
        second, reordered = self.launch(plan)
        self.assertEqual(original, reordered)
        self.assertEqual(first, second)

    def test_committed_turn_includes_receiving_lane(self):
        self.traffic(car("one", "a b", 10, 3))
        baseline = self.launch()[1]
        for candidate in (road().replace('state="M"', 'state="m"'),
                          road().replace('id="b_0"', 'id="b_0" allow="bus"')):
            self.net.write_text(candidate)
            receipts, files = self.launch('1 0 publish "candidate network.xml"')
            self.assertIn("committed junction y", receipts[0]["reason"])
            self.assertEqual(files, baseline)

    def test_signal_keeps_lights_across_rebuilt_junction(self):
        (self.root / "initial.xml").write_text(signal())
        self.traffic(car("late", "a b", 10, 3, depart=2))
        baseline = self.launch()[1]
        self.net.write_text(signal(rows=("10", "00"), states=("o", "O")))
        receipts, files = self.launch('1 0 publish "candidate network.xml"')
        self.assertEqual(receipts[0]["status"], "published", receipts)
        self.assertFalse(receipts[0]["unchanged"])
        self.assertEqual(files, baseline)
        for candidate, reason in ((signal(phases=(("Gr", 12), ("yr", 3), ("rG", 8), ("ry", 3))), "signal program or index changed"),
                                  (signal(indices=(1, 0)), "controlled movement changed")):
            self.net.write_text(candidate)
            receipts, files = self.launch('1 0 publish "candidate network.xml"')
            self.assertIn(reason, receipts[0]["reason"])
            self.assertEqual(files, baseline)
        self.traffic(car("early", "a b", 50, 10))
        baseline = self.launch()[1]
        self.net.write_text(signal(rows=("10", "00"), states=("o", "O")))
        receipts, files = self.launch('1 0 publish "candidate network.xml"')
        self.assertIn("committed junction y", receipts[0]["reason"])
        self.assertEqual(files, baseline)

    def test_existing_close_queue_is_kept(self):
        (self.root / "initial.xml").write_text(queue())
        self.traffic(car("blocker", "b d", 13), car("rear", "a b d", 80), car("side", "c b d", 60))
        self.net.write_text(queue(rows=("10", "00"), states=("o", "O")))
        receipts, _ = self.launch('12 0 publish "candidate network.xml"')
        self.assertEqual(receipts[0]["status"], "published", receipts)
        close = [c for c in receipts[0]["physicalMigration"]["followingChecks"] if c["follower"] == "rear"]
        self.assertLess(close[0]["gap"], 0, close)

    def test_unreached_request_is_reported(self):
        self.traffic(car("one", "a b", 10, 3))
        self.net.write_text(road(speed=4))
        receipts, _ = self.launch('1 0 dryRun "candidate network.xml"\n90 0 publish "candidate network.xml"\n')
        self.assertEqual([x["status"] for x in receipts], ["preview", "skipped"], receipts)
        self.assertIn("simulation ended", receipts[1]["reason"])

    def test_random_flow_template(self):
        self.demand.write_text('<routes><vType id="car" speedDev="0" sigma="0"/><route id="r" edges="a b"/>'
                               '<flow id="f" type="car" route="r" begin="0" end="20" probability="0.3"/></routes>')
        self.net.write_text(road(speed=4))
        baseline = self.launch()[1]
        receipts, files = self.launch('1 0 dryRun "candidate network.xml"')
        self.assertEqual(receipts[0]["status"], "preview", receipts)
        self.assertEqual(files, baseline)
        receipts, _ = self.launch('1 0 publish "candidate network.xml"')
        self.assertEqual(receipts[0]["status"], "published", receipts)

    def test_measurements_allow_speed_but_refuse_geometry(self):
        self.traffic(car("one", "a b", 10, 3))
        self.net.write_text(road(speed=4))
        args = ["--edgedata-output", "edges.xml"]
        receipts, _ = self.launch('1 0 publish "candidate network.xml"', *args)
        self.assertEqual(receipts[0]["status"], "published", receipts)
        self.assertEqual(receipts[0]["laneLimitCount"], 1)
        self.net.write_text(road(length=42))
        receipts, files = self.launch('1 0 publish "candidate network.xml"', *args)
        self.assertIn("measurements", receipts[0]["reason"])
        self.assertEqual(files, self.launch("", *args)[1])

    def test_sparse_limits_are_atomic(self):
        self.traffic(car("one", "a b", 10, 3))
        baseline = self.launch()[1]
        plan = ("1 0 dryLimits a_0 3 b_0 5\n1 0 limits a_0 3 missing 4\n"
                "1 0 limits a_0 3 a_0 4\n1 0 limits a_0 3 b_0 -1\n")
        rows, files = self.launch(plan)
        self.assertEqual(files, baseline)
        self.assertEqual([r["status"] for r in rows], ["preview"] + ["rejected"] * 3)
        self.assertEqual([r["revision"] for r in rows], [0] * 4)
        self.assertTrue(rows[0]["dryRun"])
        rows, files = self.launch(plan + "2 0 limits a_0 3 b_0 5\n2 0 limits a_0 10\n")
        self.assertEqual([r["status"] for r in rows[-2:]], ["published", "rejected"])
        self.assertEqual(rows[-2]["laneLimitCount"], 2)
        self.assertEqual(rows[-1]["revision"], 1)
        self.assertIn("stale", rows[-1]["reason"])
        self.assertNotEqual(files, baseline)
        samples = [float(v.get("speed")) for step in ET.fromstring(files[0]).iter("timestep")
                   if float(step.get("time")) > 4 for v in step if v.get("lane") == "a_0"]
        self.assertTrue(samples)
        self.assertLessEqual(max(samples), 3)

    def test_drain_multiple_sources_and_cancel(self):
        (self.root / "initial.xml").write_text(signal())
        self.net.write_text(signal(rows=("10", "00"), states=("o", "O")))
        self.traffic(car("east", "a b", 30, 4), car("north", "c b", 30, 4),
                     car("east2", "a b", 10, 2, 2), car("north2", "c b", 10, 2, 2))
        plan = '1 0 drain "candidate network.xml" - a c 30\n'
        rows, files = self.launch(plan, "--save-state.times", "3", "--save-state.files", "cut.xml")
        self.assertEqual([r["status"] for r in rows], ["draining", "published"], rows)
        self.assertGreater(rows[1]["timeMs"], 3000)
        for name in ("east2", "north2"):
            when = [float(step.get("time")) for step in ET.fromstring(files[0]).iter("timestep")
                    if any(v.get("id") == name for v in step)]
            self.assertTrue(when)
            self.assertGreaterEqual(when[0] * 1000, rows[1]["timeMs"])
        later, after = self.launch(plan, "--load-state", "cut.xml", "--threads", "4")
        self.assertEqual(later, rows[1:])
        self.assertTrue(files[0].endswith(after[0][after[0].index(b"<timestep "):]))
        rows, _ = self.launch(plan + "3 0 cancel\n")
        self.assertEqual([r["status"] for r in rows], ["draining", "cancelled"])
        rows, files = self.launch(plan.replace("a c 30", "a a 30"))
        self.assertEqual(rows[0]["status"], "rejected")
        self.assertEqual(files, self.launch()[1])
        rows, _ = self.launch(plan.replace("a c 30", "a c 2"))
        self.assertEqual([r["status"] for r in rows], ["draining", "timeout"])

    def test_actuated_detector_history(self):
        initial = signal().replace('type="static"', 'type="actuated"').replace(
            'duration="10"', 'duration="10" minDur="5" maxDur="20"')
        (self.root / "initial.xml").write_text(initial)
        self.traffic(car("onloop", "a b", 75, 3), car("north", "c b", 80, 2),
                     car("late", "a b", 10, 4, 9))
        baseline = self.launch()[1]
        # Attach a new, independent road. The signal must not restart at t=2.
        new = add_side_road(initial)
        self.net.write_text(new)
        plan = '2 0 publish "candidate network.xml"\n'
        rows, files = self.launch(plan)
        self.assertEqual(rows[0]["status"], "published", rows)
        self.assertFalse(rows[0]["unchanged"])
        self.assertEqual(files, baseline)
        self.net.write_text(new.replace('length="100"', 'length="110"', 1))
        rows, files = self.launch(plan)
        self.assertIn("detector", rows[0]["reason"])
        self.assertEqual(files, baseline)
        self.net.write_text(new.replace('minDur="5"', 'minDur="6"', 1))
        rows, files = self.launch(plan)
        self.assertIn("program", rows[0]["reason"])
        self.assertEqual(files, baseline)

    def test_unaffected_active_timed_stop(self):
        self.traffic(car("waiting", "a b", 20).replace("</vehicle>",
                     '<stop lane="a_0" endPos="22" duration="10"/></vehicle>'))
        self.net.write_text(road(length=42))
        rows, files = self.launch('4 0 publish "candidate network.xml"', "--stop-output", "stops.xml")
        self.assertEqual(rows[0]["status"], "published", rows)
        stops = list(ET.parse(self.root / "stops.xml").iter("stopinfo"))
        self.assertEqual(len(stops), 1)
        self.assertLess(float(stops[0].get("started")), 4)
        self.assertGreater(float(stops[0].get("ended")), 4)
        self.assertIn(b'waiting', files[1])

    @unittest.skipUnless(LIB.is_file(), "build the inprocess library")
    def test_inprocess(self):
        self.traffic(car("one", "a b", 10, 3))
        self.net.write_text(road(speed=4))
        (self.root / "expanded.xml").write_text(add_side_road(road()))
        env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"))
        subprocess.run([sys.executable, "-c", """
import libsumo as api
api.start(["sumo", "-n", "initial.xml", "-r", "routes.xml", "--step-length", "0.2"])
try:
    api.simulationStep(1)
    v = api.vehicle
    def state():
        return (api.simulation.getTime(), v.getSpeed("one"), v.getAcceleration("one"),
                v.getLanePosition("one"), v.getRoute("one"), api.lane.getMaxSpeed("b_0"))
    before = state()
    assert before[2] != 0
    assert api.publishNetwork("candidate network.xml", expectedRevision=0)["status"] == "rejected"
    xml = open("candidate network.xml").read()
    preview = api.publishNetwork(xml, expectedRevision=0, dryRun=True, migrateOccupied=True,
                                 laneReplacements={"a_0":"a_0"})
    assert preview["physicalMigration"]["vehicles"][0]["accelerationBefore"] == before[2]
    assert preview["revision"] == 0 and state() == before
    for dry, status in [(True, "preview"), (False, "published")]:
        result = api.publishNetwork("candidate network.xml", migrateOccupied=True, expectedRevision=0, dryRun=dry)
        assert result["status"] == status, result
        assert state()[:-1] == before[:-1]
        assert state()[-1] == (10 if dry else 4)
    assert api.publishNetwork("initial.xml", migrateOccupied=True, expectedRevision=0)["status"] == "rejected"
    assert state()[-1] == 4
    api.simulationStep(2)
    assert api.publishNetwork("initial.xml", migrateOccupied=True, expectedRevision=1)["revision"] == 2
    assert state()[-1] == 10
    links = v.getNextLinks("one")
    assert len(links) == api.lane.getLinkNumber("a_0") == 1
    assert links == api.lane.getLinks("a_0") and links[0][0] == "b_0"
    api.simulation.saveState("two.xml")
    assert api.publishNetwork("expanded.xml", migrateOccupied=True, expectedRevision=2)["revision"] == 3
    assert api.lane.getLinks("side_0") == ()
    assert v.getNextLinks("one") == links
    api.simulation.loadState("two.xml")
    assert api.getNetworkRevision() == 2 and "side_0" not in api.lane.getIDList()
    assert v.getNextLinks("one") == links
finally:
    api.close()
"""], env=env, cwd=self.root, check=True, timeout=30)


if __name__ == "__main__":
    unittest.main()
