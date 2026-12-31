"""Repeated cuts under moving cars, checked at every edit. Run from a source checkout."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
import os
from pathlib import Path
import resource
import sys
import tempfile
from time import perf_counter_ns
import xml.etree.ElementTree as ET


def road(rows, path, middle):
    """Independent A -> B or C -> D corridors. Removing the middle leaves a gap."""
    graph = ET.Element("net", version="1.20")
    for i in range(rows):
        y = 32 * i
        for name, start, end in (("A", 0, 150), (middle, 150, 250), ("D", 250, 350)):
            if not name:
                continue
            offset = 2 if name == "C" else 0
            edge = ET.SubElement(graph, "edge", id=f"{name}{i}", to=f"n{i}.{end}",
                                 attrib={"from": f"n{i}.{start}"})
            ET.SubElement(edge, "lane", id=f"{name}{i}_0", index="0", speed="10", length=str(end - start),
                          shape=f"{start},{y + offset} {end},{y + offset}")
    for i in range(rows):
        for at, incoming in ((0, ""), (150, "A"), (250, middle), (350, "D")):
            open_end = at in (150, 250) and bool(middle)
            node = ET.SubElement(graph, "junction", id=f"n{i}.{at}",
                                 type="priority" if open_end else "dead_end",
                                 incLanes=f"{incoming}{i}_0" if incoming else "", intLanes="")
            if open_end:
                ET.SubElement(node, "request", index="0", response="0", foes="0", cont="0")
    if middle:
        for i in range(rows):
            for a, b in (("A", middle), (middle, "D")):
                ET.SubElement(graph, "connection", attrib={"from": f"{a}{i}"}, to=f"{b}{i}",
                              fromLane="0", toLane="0", dir="s", state="M")
    ET.ElementTree(graph).write(path)


def require(test, message):
    if not test:
        raise RuntimeError(message)


def distribution(values):
    ordered = sorted(values)
    return {key: round(ordered[math.ceil(q * len(values)) - 1] / 1e6, 4)
            for key, q in (("p50", .5), ("p95", .95), ("p99", .99), ("max", 1.))}


def run(api, folder, count, cycles, workers, detailed):
    timers = {stage: [] for stage in ("preparation", "preview", "commit", "reentryStep")}
    fingerprints = hashlib.sha256()
    jobs = [{"id": f"car{i}", "type": "car", "from": f"A{i}", "to": f"D{i}"} for i in range(count)]
    paths = {k: str(folder / f"{k}.xml") for k in ("B", "C", "cut")}
    prefix = folder / f"t{workers}-{'full' if detailed else 'compact'}"
    trips, statistics = str(prefix) + ".xml", str(prefix) + "-stat.xml"
    api.start(["sumo", "-n", paths["B"], "-r", str(folder / "vehicles.xml"), "--no-step-log",
               "--time-to-teleport", "2", "--threads", str(workers), "--tripinfo-output", trips,
               "--statistic-output", statistics])

    def publish(key, background):
        start = perf_counter_ns()
        api.precompileNetwork(paths[key], executor=background, native=True).result(timeout=120)
        ready = perf_counter_ns()
        options = dict(live=True, expectedRevision=api.getNetworkRevision(),
                       includePhysicalDetails=False, includeJourneyDetails=detailed)
        preview = api.publishNetwork(paths[key], dryRun=True, **options)
        checked = perf_counter_ns()
        result = api.publishNetwork(paths[key], **options)
        committed = perf_counter_ns()
        require(preview["status"] == "preview" and result["status"] == "published", result.get("reason"))
        require(result["demandMigration"] == preview["demandMigration"], "preview differs from commit")
        require(result["demandMigration"]["journeyCount"] == count, "lost a disrupted journey")
        require(len(result["demandMigration"]["vehicles"]) == (count if detailed else 0), "unexpected detail mode")
        for name, duration in (("preparation", ready - start), ("preview", checked - ready), ("commit", committed - checked)):
            timers[name].append(duration)
        return result["revision"]

    try:
        initial = api.publishNetwork(paths["B"], expectedRevision=0, live=True)
        require(initial["status"] == "published", initial.get("reason"))
        rows = api.submitTrips(jobs, expectedRevision=1)["rows"]
        require(all(row["status"] == "accepted" for row in rows), "demand was rejected")
        api.simulationStep(21)
        before = api.getVehicleFrame()
        require(len(before.vehicles) == count and all(v.laneID.startswith("B") for v in before.vehicles),
                "not all cars reached the bridge")
        original = api.vehicle.getDistance("car0")
        with ThreadPoolExecutor(max_workers=1) as background:
            for i in range(cycles):
                version = publish("cut", background)
                require(not api.getVehicleFrame().vehicles, "visible vehicle on the removed bridge")
                require(len(api.getRoadWorkState()["holds"]) == count, "missing cut hold")
                api.simulationStep(api.simulation.getTime() + 3)
                if i == cycles // 2:
                    state = str(prefix) + "-cut.xml.gz"
                    old = api.getMobilityClock()
                    api.simulation.saveState(state)
                    api.simulation.loadState(state)
                    clock = api.getMobilityClock()
                    require(clock.epoch != old.epoch and clock.revision == version, "failed rewind")
                key = "C" if i % 2 == 0 else "B"
                publish(key, background)
                start = perf_counter_ns()
                api.simulationStep()
                timers["reentryStep"].append(perf_counter_ns() - start)
                frame = api.getVehicleFrame()
                require(len(frame.vehicles) == count and all(v.laneID == f"{key}{v.slot}_0" for v in frame.vehicles),
                        "lost, misplaced or hidden vehicle on reopening")
                require(abs(api.vehicle.getDistance("car0") - original) < 1e-6, "jump counted as driving")
                fingerprints.update(api.getVehicleFrameBytes()[24:])
        work = api.getRoadWorkState()
        require(work["reinserted"] == work["displaced"] == cycles * count and not work["holds"],
                "construction counters do not reconcile")
        api.simulationStep(api.simulation.getTime() + 80)
        require(api.simulation.getMinExpectedNumber() == 0, "work remained after draining")
    finally:
        api.close()
    finished = list(ET.parse(trips).iter("tripinfo"))
    require(len(finished) == count and {v.get("id") for v in finished} == {j["id"] for j in jobs},
            "not exactly one completion per vehicle")
    stats = ET.parse(statistics)
    require(int(stats.find("safety").attrib["collisions"]) == 0, "collision during construction")
    require(int(stats.find("teleports").attrib["total"]) == 0, "unexpected jam teleport")
    return dict(threads=workers, detailed=detailed, vehicles=count, cycles=cycles, arrivals=len(finished),
                displaced=work["displaced"], reinserted=work["reinserted"], distance=work["relocationMeters"],
                frames=fingerprints.hexdigest(), milliseconds={k: distribution(v) for k, v in timers.items()},
                samplesNs=timers)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out", required=True, type=Path)
    cli.add_argument("--vehicles", type=int, default=320)
    cli.add_argument("--cycles", type=int, default=50)
    cli.add_argument("--threads", type=int, nargs="+", default=[1, 4, 6])
    args = cli.parse_args()
    if not 1 <= args.vehicles <= 65536 or args.cycles < 1 or any(n < 1 for n in args.threads):
        cli.error("expected 1..65536 vehicles, positive cycle and thread counts")
    if args.out.exists():
        cli.error("use a new report path")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "experimental/inprocess"))
    os.environ["LIBSUMO_AS_TRACI"] = "quiet"
    import libsumo as api
    require(getattr(api, "PSIM2_INPROCESS", False), "unexpected library")
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        os.environ["PSIM2_CACHE_DIR"] = str(folder / "cache")
        (folder / "vehicles.xml").write_text('<routes><vType id="car" sigma="0" speedDev="0"/></routes>')
        for key in ("B", "C", "cut"):
            road(args.vehicles, folder / f"{key}.xml", "" if key == "cut" else key)
        rows = []
        for i, workers in enumerate(args.threads):
            for detailed in ((True, False) if i % 2 == 0 else (False, True)):
                row = run(api, folder, args.vehicles, args.cycles, workers, detailed)
                print(workers, "full" if detailed else "compact", row["frames"][:12], row["milliseconds"], flush=True)
                require(not rows or row["frames"] == rows[0]["frames"], "thread or detail dependent result")
                rows.append(row)
        factor = 1 if sys.platform == "darwin" else 1024
        report = dict(peakProcessBytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss * factor, runs=rows)
        with args.out.open("x") as dest:
            json.dump(report, dest, indent=2, allow_nan=False)


if __name__ == "__main__":
    main()
