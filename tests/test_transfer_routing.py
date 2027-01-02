"""An ordinary teleport retains a virtual lane and can still have a due routing device."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import SUMO
from test_net_updates import LIB, ROOT


def fixture(folder):
    # A red light triggers the timeout. The first lane of B has no space,
    # and only its second lane serves the longer alternate route via D.
    root = ET.Element("net", version="1.20")
    x = {"w": 0, "a": 100, "b": 112, "m": 182, "e": 300}
    for name, left, right, distance, limit in (("A", "w", "a", 100, 10), ("B", "a", "b", 12, 10),
                                                ("C", "b", "m", 70, 15), ("D", "b", "m", 90, 8),
                                                ("E", "m", "e", 118, 10)):
        edge = ET.SubElement(root, "edge", id=name, attrib={"from": left, "to": right})
        for i in range(2 if name == "B" else 1):
            shape = f"{x[left]},{3.2 * i} {x[right]},{3.2 * i}" if name != "D" else "112,3.2 147,30 182,0"
            ET.SubElement(edge, "lane", id=f"{name}_{i}", index=str(i), speed=str(limit), length=str(distance),
                          shape=shape)
    light = ET.SubElement(root, "tlLogic", id="a", type="static", programID="0", offset="0")
    for duration, state in (("60", "rr"), ("30", "GG"), ("3", "yy")):
        ET.SubElement(light, "phase", duration=duration, state=state)
    for name, incoming in (("w", ""), ("a", "A_0"), ("b", "B_0 B_1"), ("m", "C_0 D_0"), ("e", "E_0")):
        kind = "traffic_light" if name == "a" else "priority" if name in ("b", "m") else "dead_end"
        node = ET.SubElement(root, "junction", id=name, incLanes=incoming, intLanes="", x=str(x[name]), y="0",
                             type=kind)
        if name in ("a", "b", "m"):
            for k in (0, 1):
                ET.SubElement(node, "request", index=str(k), response="01" if name == "m" and k else "00",
                              foes=("10", "01")[k] if name == "m" else "00", cont="0")
    for a, b, i, k in (("A", "B", 0, 0), ("A", "B", 0, 1), ("B", "C", 0, 0),
                       ("B", "D", 1, 0), ("C", "E", 0, 0), ("D", "E", 0, 0)):
        link = ET.SubElement(root, "connection", {"from": a, "to": b}, fromLane=str(i), toLane=str(k),
                             dir="s", state="m" if a == "D" else "M")
        if a == "A":
            link.attrib.update(tl="a", linkIndex=str(k), state="O")
    ET.ElementTree(root).write(folder / "place.xml")
    (folder / "demand.xml").write_text(
        '<routes><vType id="car" speedDev="0" sigma="0"/>'
        '<vehicle id="block" depart="0" type="car" departLane="0" departPos="7" departSpeed="0">'
        '<route edges="B C E"/><stop lane="B_0" endPos="7" until="60"/></vehicle>'
        '<vehicle id="ego" depart="0" type="car" departPos="98" departSpeed="0">'
        '<route edges="A B C E"/></vehicle></routes>')


def episode(api, mode, period):
    stock = mode == "sumo"
    args = [str(SUMO) if stock else "sumo", "-n", "place.xml", "-r", "demand.xml", "--step-length", "0.5",
            "--time-to-teleport", "2", "--end", "25", "--no-step-log", "--device.rerouting.explicit", "ego",
            "--device.rerouting.period", period, "--device.rerouting.adaptation-steps", "5"]
    if not stock:
        args.extend(["--threads", mode, "--psim2.ordered-parallel", "--psim2.reference-random"])
    api.start(args)
    check = unittest.TestCase()

    def step():
        api.simulationStep()
        v = api.vehicle
        return [api.simulation.getTime(), tuple(v.getRoute("ego")), v.getLaneID("ego"), v.getLanePosition("ego"),
                v.getSpeed("ego"), api.simulation.getStartingTeleportNumber(), api.simulation.getEndingTeleportNumber()]

    try:
        records = [step() for _ in range(8)]
        check.assertEqual(records[-1][2], "")
        check.assertEqual(records[-1][5:], [1, 0])
        api.lane.setMaxSpeed("C_0", 1.)
        if not stock:
            check.assertNotIn("ego", {v.id for v in api.getVehicleFrame().vehicles})
            row = next(v for v in api.getMobilityFrame()["vehicles"] if v["id"] == "ego")
            check.assertEqual((row["state"], row["pose"]), ("teleporting", None))
            api.simulation.saveState("away.xml")
        tail = [step() for _ in range(18)]
        if not stock:
            events = api.getTransferEvents()["events"]
            check.assertEqual([e["event"] for e in events], ["start", "reinserted"])
            check.assertNotEqual(events[0]["reason"], "road-work")
            api.simulation.loadState("away.xml")
            check.assertEqual([step() for _ in range(18)], tail)
        return records + tail
    finally:
        api.close()


def transfer_batch(folder, count):
    """Copy the same junction into disconnected rows with independent vehicle slots."""
    fixture(folder)
    graph = ET.parse(folder / "place.xml")
    trips = ET.parse(folder / "demand.xml")
    roads = ET.Element("net", version="1.20")
    fleet = ET.Element("routes")
    fleet.append(trips.find("vType"))
    for i in range(count):
        prefix = f"row{i}."
        for element in [*graph.getroot(), *trips.findall("vehicle")]:
            copy = ET.fromstring(ET.tostring(element))
            for item in copy.iter():
                for key in ("id", "from", "to", "tl", "lane"):
                    if key in item.attrib:
                        item.set(key, prefix + item.get(key))
                for key in ("edges", "incLanes"):
                    if key in item.attrib:
                        item.set(key, " ".join(prefix + name for name in item.get(key).split()))
                if "shape" in item.attrib:
                    pairs = (point.split(",") for point in item.get("shape").split())
                    item.set("shape", " ".join(f"{x},{float(y) + 100 * i}" for x, y in pairs))
                if "y" in item.attrib:
                    item.set("y", str(float(item.get("y")) + 100 * i))
            (fleet if element.tag == "vehicle" else roads).append(copy)
    ET.ElementTree(roads).write(folder / "net.xml")
    ET.ElementTree(fleet).write(folder / "cars.xml")
    (folder / "edits").write_text("".join(f"4 LANE_SPEED row{i}.C_0 1\n" for i in range(count)))


class ParallelTransfers(unittest.TestCase):
    def test_parallel_periodic_reroute_during_transfer(self):
        engine = Path(os.environ.get("PSIM2_BIN", ROOT / "psim2/psim2")).resolve()
        count = 24
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            transfer_batch(folder, count)
            actors = {f"row{i}.ego" for i in range(count)}
            subprocess.run([sys.executable, str(ROOT / "tools/psim2scen.py"), "net.xml", "cars.xml", "scene",
                            "--full-net", "--step", "0.5"], cwd=tmp, timeout=60, check=True, capture_output=True)

            def simulate(threads, period="4.5"):
                cmd = [str(engine), "scene", "--threads", str(threads), "--parallel-min-vehicles", "0",
                       "--ordered-parallel", "--reference-random", "--time-to-teleport", "2",
                       "--edits", "edits", "--device.rerouting.explicit", ",".join(sorted(actors)),
                       "--device.rerouting.period", period, "--device.rerouting.adaptation-steps", "5",
                       "--device.rerouting.pre-period", "0.026" if period == "0.037" else "60",
                       "--fcd", "--fcd-events", "--out", "./", "--end", "13"]
                result = subprocess.run(cmd, cwd=tmp, capture_output=True, text=True, timeout=90)
                self.assertEqual(result.returncode, 0, result.stderr[-1700:])
                if threads > 1:
                    self.assertRegex((folder / "summary.txt").read_text(), r"pool\.route calls=[1-9]")
                return (folder / "fcd.csv").read_bytes(), (folder / "fcd-events.jsonl").read_bytes()

            expected = simulate(1)
            self.assertEqual(simulate(6), expected)
            events = list(map(json.loads, expected[1].splitlines()))
            self.assertEqual(len(events), 2 * count)
            for action, time in (("start", 3500), ("reinserted", 4500)):
                self.assertEqual({e["id"] for e in events if e["event"] == action and e["timeMs"] == time}, actors)
            for e in events:
                if e["event"] == "reinserted":
                    self.assertEqual(e["lane"], e["id"].replace(".ego", ".B_1"))
            # Repeated deadlines within a step must not create parallel
            # writes to the same slot. The TSan job also runs this case.
            self.assertEqual(simulate(6, "0.037"), simulate(1, "0.037"))


@unittest.skipUnless(SUMO and LIB.is_file(), "requires Eclipse SUMO 1.28 and the in-process library")
class TransferRouting(unittest.TestCase):
    def test_due_and_not_yet_due_during_gridlock_transfer(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            fixture(root)
            env = dict(os.environ, PSIM2_CACHE_DIR=str(root / "cache"))
            env.pop("LIBSUMO_AS_TRACI", None)
            env.pop("LIBTRACI_AS_TRACI", None)
            traces = {}
            for mode in ("sumo", "1", "6"):
                if mode != "sumo":
                    env.update(LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"))
                p = subprocess.run([sys.executable, str(Path(__file__).resolve()), "run", mode],
                                   cwd=root, env=env, text=True, capture_output=True, timeout=100)
                self.assertEqual(p.returncode, 0, p.stderr[-1750:])
                traces[mode] = json.loads((root / (mode + ".json")).read_text())
            for period, at, lane, branch in (("4.5", 5., "B_1", "D"), ("8", 6., "C_0", "C")):
                with self.subTest(period=period):
                    expected = traces["sumo"][period]
                    reentry, = [row for row in expected if row[-1]]
                    self.assertEqual((reentry[0], reentry[2], reentry[1][2]), (at, lane, branch))
                    self.assertEqual(traces["1"][period], expected)
                    self.assertEqual(traces["6"][period], expected)


if __name__ == "__main__":
    if sys.argv[1:2] == ["run"]:
        mode = sys.argv[2]
        if mode == "sumo":
            import traci as client
        else:
            import libsumo as client
        Path(mode + ".json").write_text(json.dumps({p: episode(client, mode, p) for p in ("4.5", "8")}))
    else:
        unittest.main()
