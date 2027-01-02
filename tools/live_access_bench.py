"""Time sparse lane permissions and whole-network limit changes with a live fleet."""
import argparse
import hashlib
import inspect
import json
import os
from pathlib import Path
import sys
import tempfile
from time import perf_counter_ns, process_time_ns
import xml.etree.ElementTree as ET

from live_road_bench import distribution, require


def network(folder, columns, per_road):
    """Disjoint A -> B/C -> D corridors. Only the first car on each has departed."""
    root = ET.Element("net", version="1.20")
    for i in range(columns):
        y = 80 * i
        for name, left, right, x, length in (
                ("A", "w", "m", 0, 2000), ("B", "m", "n", 2000, 150),
                ("C", "m", "n", 2000, 180), ("D", "n", "e", 2150, 100)):
            edge = ET.SubElement(root, "edge", id=f"{name}{i}", to=f"{right}{i}", attrib={"from": f"{left}{i}"})
            shape = f"2000,{y} 2075,{y - 48} 2150,{y}" if name == "C" else f"{x},{y} {x + length},{y}"
            ET.SubElement(edge, "lane", id=f"{name}{i}_0", index="0", speed="10", shape=shape, length=str(length))
    for i in range(columns):
        for name, inc in (("w", ""), ("m", f"A{i}_0"), ("n", f"B{i}_0 C{i}_0"), ("e", f"D{i}_0")):
            junction = ET.SubElement(root, "junction", id=f"{name}{i}", incLanes=inc, intLanes="",
                                     type="priority" if name in "mn" else "dead_end")
            if name in "mn":
                for j in range(2):
                    ET.SubElement(junction, "request", index=str(j), cont="0",
                                  foes=("10", "01")[j] if name == "n" else "00",
                                  response="01" if j and name == "n" else "00")
    for i in range(columns):
        for a, b in ("AB", "AC", "BD", "CD"):
            ET.SubElement(root, "connection", {"from": f"{a}{i}", "to": f"{b}{i}"}, fromLane="0", toLane="0",
                          dir="s", state="m" if a == "C" else "M")
    ET.ElementTree(root).write(folder / "roads.xml")
    root.find("edge[@id='D0']/lane").set("speed", "9")
    ET.ElementTree(root).write(folder / "limits.xml")
    with (folder / "fleet.xml").open("w") as stream:
        stream.write('<routes><vType id="car" speedDev="0" sigma="0"/>\n')
        for i in range(columns):
            stream.write(f'<route id="r{i}" edges="A{i} B{i} D{i}"/>\n')
        for j in range(per_road * columns):
            stream.write(f'<vehicle id="v{j}" type="car" depart="{0 if j < columns else 1000}" '
                         f'route="r{j % columns}" departSpeed="5"/>\n')
        stream.write("</routes>")


def trial(api, folder, workers, args):
    options = ["--psim2.access-check", args.check] if args.check != "auto" else []
    api.start(["sumo", "-n", str(folder / "roads.xml"), "-r", str(folder / "fleet.xml"), "--no-step-log",
               "--route-steps", "0", "--step-length", "0.2", "--threads", str(workers), "--end", "2100"] + options)

    def publish(path):
        return api.publishNetwork(str(folder / path), expectedRevision=api.getNetworkRevision(), live=True,
                                  includePhysicalDetails=False, includeJourneyDetails=False)

    def frame():
        return api.getMobilityFrame(includeRoutes=True, includePending=True)["vehicles"]

    try:
        require(publish("roads.xml")["status"] == "published", "activation failed")
        api.simulationStep(1)
        initial = frame()
        require(len(initial) == args.columns * args.per_road, "missing scheduled vehicles")
        require(len(api.getVehicleFrame().vehicles) == args.columns, "unexpected active count")
        snapshots = {"identical": [], "limit": []}
        for _ in range(4):
            for kind, path in (("identical", "roads.xml"), ("limit", "limits.xml"), ("limit", "roads.xml")):
                start = perf_counter_ns()
                reply = publish(path)
                snapshots[kind].append(perf_counter_ns() - start)
                require(reply["status"] == "published", reply["reason"])
        require(frame() == initial, "whole-network edit moved a vehicle or changed its route")
        fingerprint = hashlib.sha256()
        samples = []
        # Keep the same workload runnable on the previous release.
        diagnostics = "includeAccess" in inspect.signature(api.getRoadWorkState).parameters
        for i in range(args.edits):
            mask = {f"B{i // 2}_0": ["all"] if i % 2 else ["bus"]}
            version = api.getNetworkRevision()
            start, cpu = perf_counter_ns(), process_time_ns()
            result = api.setLanePermissions(mask, expectedRevision=version)
            applied = perf_counter_ns()
            require(result["status"] == "published", result["reason"])
            api.simulationStep()
            end = perf_counter_ns()
            sample = dict(set=applied - start, step=end - applied, wall=end - start, cpu=process_time_ns() - cpu)
            if diagnostics:
                stat = api.getRoadWorkState(includeAccess=True)["lastAccess"]
                require(stat["repairs"] == (0 if i % 2 else args.per_road), "wrong repair count")
                sample.update(access=stat)
            samples.append(sample)
            # Omit only the session stamp, keeping time, revision and all vehicle bytes.
            raw = api.getVehicleFrameBytes()
            fingerprint.update(raw[:16])
            fingerprint.update(raw[24:])
        changed = 0
        for before, after in zip(initial, frame(), strict=True):
            changed += before["route"] != after["route"]
            fingerprint.update(json.dumps(after, sort_keys=True).encode())
        require(changed == args.per_road * (args.edits // 2), "wrong number of vehicles detoured")
        steady = {k: distribution([t[k] for t in samples[2:]]) for k in ("set", "step", "wall", "cpu")}
        return dict(threads=workers, identity=fingerprint.hexdigest(), changed=changed, steadyMs=steady,
                    publicationMs={k: distribution(t) for k, t in snapshots.items()},
                    publicationNs=snapshots, editsNs=samples)
    finally:
        api.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--columns", type=int, default=128)
    parser.add_argument("--per-road", type=int, default=94)
    parser.add_argument("--edits", type=int, default=50)
    parser.add_argument("--threads", nargs="+", type=int, default=[1, 6])
    parser.add_argument("--check", choices=["auto", "full", "indexed", "verify"], default="auto")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if (not 6 <= args.edits <= min(2 * args.columns, 800) or args.edits % 2 or
            args.per_road <= 0 or any(n < 1 for n in args.threads)):
        parser.error("expected positive counts and 6 to min(2 * columns, 800) even edits")
    root = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(root / "experimental/inprocess"))
    os.environ["LIBSUMO_AS_TRACI"] = "quiet"
    import libsumo as api
    trials = []
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        network(folder, args.columns, args.per_road)
        for threads in args.threads:
            result = trial(api, folder, threads, args)
            print(threads, result["identity"][:16], result["steadyMs"]["wall"], result["steadyMs"]["cpu"], flush=True)
            trials.append(result)
    require(len({x["identity"] for x in trials}) == 1, "vehicle frames or routes differ across worker counts")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x") as stream:
        json.dump(dict(columns=args.columns, perRoad=args.per_road, check=args.check, runs=trials), stream, indent=2)
        stream.write("\n")


if __name__ == "__main__":
    main()
