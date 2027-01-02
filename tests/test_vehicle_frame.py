"""One local frame, its scalar TraCI equivalents and safe interpolation boundaries."""
from concurrent.futures import ThreadPoolExecutor
import os
import struct
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_net_updates import ROOT, LIB, add_side_road, car, road


def owner():
    import libsumo as sim
    from traci.exceptions import FatalTraCIError, TraCIException

    case = unittest.TestCase()
    with case.assertRaises(FatalTraCIError):
        sim.getVehicleFrame()
    with case.assertRaises(FatalTraCIError):
        sim.getVehicleFrameBytes()

    def start(net, demand, *more):
        Path("net.xml").write_text(net)
        Path("routes.xml").write_text('<routes><vType id="car" sigma="0" speedDev="0"/>' + demand + '</routes>')
        sim.start(["sumo", "-n", "net.xml", "-r", "routes.xml", "--step-length", "0.2", "--threads", "4",
                   "--no-warnings", *more])

    def current():
        frame = sim.getVehicleFrame()
        v = sim.vehicle
        case.assertEqual(frame.timeMs, round(1000 * sim.simulation.getTime()))
        case.assertEqual(frame.revision, sim.getNetworkRevision())
        case.assertEqual(tuple(q.id for q in frame.vehicles), tuple(v.getIDList()))
        for row in frame.vehicles:
            i = row.id
            case.assertEqual(row[:8], (i, v.getLaneID(i), v.getTypeID(i), *v.getPosition(i),
                                       v.getAngle(i), v.getSpeed(i), v.getLanePosition(i)))
        if frame.vehicles:
            row = frame.vehicles[0]
            bounds = (row.x, row.y, row.x, row.y)
            chosen = tuple(q for q in frame.vehicles if q.x == row.x and q.y == row.y)
            case.assertEqual(sim.getVehicleFrame(bounds=bounds), frame._replace(vehicles=chosen))
        return frame

    def change(xml, expected, status, **kwargs):
        r = sim.publishNetwork(xml, expectedRevision=expected, migrateOccupied=True, **kwargs)
        case.assertEqual(r["status"], status, r)

    name = "市车" + "a" * 240
    start(road(), car(name, "a b", 8, 3) + car("next", "b", 10))
    try:
        case.assertEqual(current().vehicles, ())
        with ThreadPoolExecutor(1) as pool, case.assertRaises(FatalTraCIError):
            pool.submit(sim.getVehicleFrame).result(timeout=10)
        sim.simulationStep(1)
        first = current()
        case.assertEqual(len(first.vehicles), 2)
        case.assertEqual(sim.getVehicleFrame(bounds=[-4, -9, -1, -1]), first._replace(vehicles=()))
        for invalid in ([1, 2, 3], [True, 0, 1, 1], [1, 0, 0, 2], [0, 0, 1, -1],
                        [float("nan"), 0, 1, 2], [0, 0, float("inf"), 1], [0, 0, 1, 10**500]):
            with case.assertRaises(ValueError):
                sim.getVehicleFrame(bounds=invalid)
        case.assertEqual(sim.getVehicleFrame(), first)
        case.assertIn(name, [x.id for x in first.vehicles])
        sim.simulation.saveState("start.xml")
        old_repr = repr(first)
        edit = road().replace("0,0 100,0", "0,1 100,1")
        change(edit, 0, "rejected", maxDisplacement=0.5)
        change(edit, 0, "preview", dryRun=True)
        case.assertEqual(current(), first)
        change(add_side_road(road()), 0, "published")
        case.assertEqual(current().vehicles, first.vehicles)
        change(edit, 1, "published", includePhysicalDetails=False)
        moved = current()
        case.assertEqual(moved.epoch, first.epoch)
        for a, b in zip(first.vehicles, moved.vehicles):
            case.assertEqual(a.slot, b.slot)
            case.assertEqual(b.segment - a.segment, int(a.id == name))
            case.assertEqual(b.y - a.y, int(a.id == name))
        sim.setLaneSpeeds({"a_0": 5}, expectedRevision=2)
        case.assertEqual(current().vehicles, moved.vehicles)
        with case.assertRaises(TraCIException):
            sim.simulation.loadState("does-not-exist.xml")
        case.assertEqual(current().epoch, first.epoch)
        sim.simulation.loadState("start.xml")
        rewind = current()
        case.assertNotEqual(rewind.epoch, first.epoch)
        case.assertEqual(rewind.vehicles, first.vehicles)
        case.assertEqual(repr(first), old_repr)
        sim.vehicle.remove(name)
        case.assertEqual([r.id for r in current().vehicles], ["next"])
    finally:
        sim.close()

    # The same vehicle may leave and return between two frame requests.
    waiting = car("block", "b", 6).replace("</vehicle>", '<stop lane="b_0" endPos="6" duration="9" parking="false"/></vehicle>')
    start(road(length=10), waiting + car("rear", "a b", 93), "--time-to-teleport", "1")
    try:
        sim.simulationStep(1)
        before = current()
        case.assertNotEqual(before.epoch, rewind.epoch)
        first = next(v for v in before.vehicles if v.id == "rear")
        sim.simulationStep(7)
        case.assertNotIn("rear", [v.id for v in current().vehicles])
        found = False
        for _ in range(50):
            sim.simulationStep()
            for row in current().vehicles:
                if row.id == "rear":
                    case.assertEqual(row.slot, first.slot)
                    case.assertGreater(row.segment, first.segment)
                    found = True
            if found:
                break
        case.assertTrue(found)
    finally:
        sim.close()

    stopped = car("p", "a b", 10, 3).replace("</vehicle>",
        '<stop lane="a_0" endPos="38" duration="4" parking="true"/></vehicle>')
    start(road(), stopped)
    try:
        rows = []
        for _ in range(78):
            sim.simulationStep()
            rows.extend(current().vehicles)
        parked = [q for q in rows if not q.laneID]
        case.assertTrue(parked)
        case.assertLess(rows[0].segment, parked[0].segment)
        case.assertLess(parked[-1].segment, rows[-1].segment)
    finally:
        sim.close()


    start(road(), car("manual", "a b", 10))
    try:
        sim.simulationStep()
        old = current()
        sim.vehicle.moveTo("manual", "a_0", 35)
        moved = current()
        case.assertEqual((old.timeMs, old.revision), (moved.timeMs, moved.revision))
        case.assertEqual(moved.vehicles[0].lanePosition, 35)
        case.assertEqual(moved.vehicles[0].segment, old.vehicles[0].segment + 1)
        with case.assertRaisesRegex(FatalTraCIError, "stale"):
            sim.getMobilityDetails(old, vehicleSlots=[old.vehicles[0].slot])
        details = sim.getMobilityDetails(moved, vehicleSlots=[moved.vehicles[0].slot])
        case.assertEqual(details["vehicles"][0]["pose"]["position"], 35)
        sim.vehicle.moveTo("manual", "a_0", 35)
        case.assertEqual(current(), moved)
    finally:
        sim.close()

    # Exercise multiple encoding blocks and repeated window queries. A
    # same-step deletion changes neither the time nor graph revision.
    n = 1152
    base = road().replace('length="100" shape="0,0 100,0"', 'length="16000" shape="0,0 16000,0"')
    start(base, ''.join(car(f"car{i}", "a", 10 + 12*i) for i in range(n)))
    try:
        sim.simulationStep(0.6)
        sim.simulation.saveState("large.xml")
        first = sim.getVehicleFrameBytes()
        case.assertIsInstance(first, bytes)
        frame = sim.getVehicleFrame()
        case.assertEqual(struct.unpack_from("!QQQI", first), (600, 0, frame.epoch, n))
        case.assertEqual([v.id for v in frame.vehicles], sorted(f"car{i}" for i in range(n)))
        case.assertEqual(sim.getVehicleFrameBytes(), first)
        inside = (0, -1, 500, 1)
        limited = sim.getVehicleFrameBytes(bounds=inside)
        case.assertEqual(sim.getVehicleFrameBytes(bounds=list(inside)), limited)
        case.assertEqual(sim.getVehicleFrame(bounds=inside).vehicles, tuple(v for v in frame.vehicles if v.x <= 500))
        with case.assertRaises(ValueError):
            sim.getVehicleFrameBytes(bounds=(0, 1, 2, 0))
        case.assertEqual(sim.getVehicleFrameBytes(), first)
        sim.vehicle.remove("car20")
        with case.assertRaisesRegex(FatalTraCIError, "stale"):
            sim.getMobilityDetails(frame, vehicleSlots=[next(v.slot for v in frame.vehicles if v.id == "car20")])
        removed = sim.getVehicleFrame()
        case.assertEqual((removed.timeMs, removed.revision), (frame.timeMs, frame.revision))
        case.assertEqual(removed.vehicles, tuple(v for v in frame.vehicles if v.id != "car20"))
        sim.simulation.loadState("large.xml")
        rewind = sim.getVehicleFrame()
        case.assertNotEqual(rewind.epoch, frame.epoch)
        case.assertEqual(rewind.vehicles, frame.vehicles)
        case.assertEqual(sim.getVehicleFrameBytes()[28:], first[28:])
        sim.setLaneSpeeds({"a_0": 5}, expectedRevision=0)
        case.assertEqual(struct.unpack_from("!QQQI", sim.getVehicleFrameBytes()), (600, 1, rewind.epoch, n))
        case.assertEqual(sim.getVehicleFrame().vehicles, frame.vehicles)
        away = (0, 2, 500, 4)
        original = sim.getVehicleFrame(bounds=inside)
        case.assertTrue(original.vehicles)
        case.assertFalse(sim.getVehicleFrame(bounds=away).vehicles)
        for i in range(4):
            rev = i + 1
            dy = 0 if i % 2 else 3
            cmd = {"a_0": (0, dy)}
            before = sim.getVehicleFrame(bounds=inside)
            case.assertEqual(sim.setLaneOffsets(cmd, expectedRevision=rev, dryRun=True)["status"], "preview")
            case.assertEqual(sim.getVehicleFrame(bounds=inside), before)
            case.assertEqual(sim.setLaneOffsets(cmd, expectedRevision=rev)["revision"], rev + 1)
            case.assertFalse(sim.getVehicleFrame(bounds=inside if dy else away).vehicles)
            sample = sim.getVehicleFrame(bounds=away if dy else inside)
            case.assertEqual(sample.vehicles, tuple(r._replace(y=r.y + dy, segment=r.segment + rev)
                                                    for r in original.vehicles))
        sim.simulation.loadState("large.xml")
        case.assertEqual(sim.getVehicleFrame(bounds=inside).vehicles, original.vehicles)
        case.assertFalse(sim.getVehicleFrame(bounds=away).vehicles)
        sim.simulationStep()
        full = sim.getVehicleFrame()
        case.assertGreater(full.timeMs, frame.timeMs)
        case.assertEqual(sim.getVehicleFrame(bounds=inside).vehicles, tuple(v for v in full.vehicles if v.x <= 500))
        case.assertNotEqual(sim.getVehicleFrameBytes(), first)
    finally:
        sim.close()


@unittest.skipUnless(LIB.is_file(), "build the in-process library")
class ReadFrame(unittest.TestCase):
    def test_positions_and_discontinuities(self):
        with tempfile.TemporaryDirectory() as d:
            env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                       PSIM2_CACHE_DIR=str(Path(d) / "cache"))
            subprocess.run([sys.executable, Path(__file__).resolve(), "owner"], cwd=d,
                           env=env, check=True, timeout=45)


if __name__ == "__main__":
    if sys.argv[1:] == ["owner"]:
        owner()
    else:
        unittest.main()
