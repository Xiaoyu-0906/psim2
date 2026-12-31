"""Time one host reading the entire fleet or selected actors at each step.

Uses a synthetic network and the checkout's in-process library. Only
observation time is measured. The simulation, rendering and equality
checks are outside the measured regions.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
from time import perf_counter_ns
import xml.etree.ElementTree as ET

if __package__:
    from .live_road_bench import distribution, require
else:
    from live_road_bench import distribution, require


def setup(folder, count):
    network = ET.Element("net", version="1.20")
    demand = ET.Element("routes")
    ET.SubElement(demand, "vType", id="car", speedDev="0", sigma="0")
    for i in range(count // 50):
        road = ET.SubElement(network, "edge", id=f"road{i}", attrib={"from": f"a{i}", "to": f"b{i}"})
        ET.SubElement(road, "lane", id=f"road{i}_0", index="0", speed="14", length="1800",
                      shape=f"0,{i * 20} 1800,{i * 20}")
    for i in range(count // 50):
        ET.SubElement(network, "junction", id=f"a{i}", type="dead_end", incLanes="", intLanes="")
        ET.SubElement(network, "junction", id=f"b{i}", type="dead_end", incLanes=f"road{i}_0", intLanes="")
    for i in range(count):
        vehicle = ET.SubElement(demand, "vehicle", id=f"car{i}", type="car", depart="0", departSpeed="5",
                                departPos=str(15 + 25 * (i % 50)))
        ET.SubElement(vehicle, "route", edges=f"road{i // 50}")
    ET.ElementTree(network).write(folder / "roads.xml")
    ET.ElementTree(demand).write(folder / "cars.xml")


def measure(api, count, steps):
    bounds = (0., -1., 401., 23.)
    names = ["binary", "window", "allActivity", "allDetails", "selectedDetails"]
    durations = {k: [] for k in names}
    visible = []
    digest = hashlib.sha256()
    warmup = 3
    for step in range(steps + warmup):
        api.simulationStep()

        def read(name, method, *args, **options):
            start = perf_counter_ns()
            result = method(*args, **options)
            elapsed = perf_counter_ns() - start
            if step >= warmup:
                durations[name].append(elapsed)
            return result

        # The detail read always uses the actual visible frame. Alternate
        # which view gets to observe the engine's buffers first.
        if step % 2:
            raw = read("binary", api.getVehicleFrameBytes)
        window = read("window", api.getVehicleFrame, bounds=bounds)
        slots = [row.slot for row in window.vehicles]
        visible.append(len(slots))
        selected = read("selectedDetails", api.getMobilityDetails, window, vehicleSlots=slots, includeRoutes=True)
        if not step % 2:
            raw = read("binary", api.getVehicleFrameBytes)
        ordinary = read("allActivity", api.getMobilityFrame)
        full = read("allDetails", api.getMobilityFrame, includeRoutes=True, includeContext=True)
        require(len(full["vehicles"]) == len(ordinary["vehicles"]) == count, "incomplete fleet")
        indexed = {v["slot"]: v for v in full["vehicles"]}
        require([indexed[k] for k in slots] == selected["vehicles"], "off-camera context changed")
        digest.update(raw[24:])
        digest.update(json.dumps(selected["vehicles"], sort_keys=True).encode())
    require(min(visible) > 0, "empty camera window")
    return dict(vehicles=count, steps=steps, visibleRange=[min(visible), max(visible)], sha256=digest.hexdigest(),
                milliseconds={k: distribution(v) for k, v in durations.items()}, samplesNs=durations)


def main():
    options = argparse.ArgumentParser(description=__doc__)
    options.add_argument("--vehicles", type=int, default=8000)
    options.add_argument("--steps", type=int, default=21)
    options.add_argument("--threads", type=int, default=6)
    options.add_argument("--out", type=Path, required=True)
    args = options.parse_args()
    if not 50 <= args.vehicles <= 50000 or args.vehicles % 50 or not 1 <= args.steps <= 100 or args.threads < 1:
        options.error("use 50..50000 vehicles in multiples of 50, 1..100 steps and a positive thread count")
    if args.out.exists():
        options.error("use a new report path")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "experimental/inprocess"))
    os.environ["LIBSUMO_AS_TRACI"] = "quiet"
    import libsumo as api
    require(getattr(api, "PSIM2_INPROCESS", False), "unexpected library")
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        os.environ["PSIM2_CACHE_DIR"] = str(root / "cache")
        setup(root, args.vehicles)
        api.start(["sumo", "-n", str(root / "roads.xml"), "-r", str(root / "cars.xml"),
                   "--step-length", "0.2", "--no-step-log", "--threads", str(args.threads)])
        try:
            result = measure(api, args.vehicles, args.steps)
        finally:
            api.close()
    result["threads"] = args.threads
    with args.out.open("x") as report:
        json.dump(result, report, indent=2, allow_nan=False)
    print(result["visibleRange"], result["milliseconds"])


if __name__ == "__main__":
    main()
