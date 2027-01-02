"""Compare grouped searches with single-request paths, costs and response order."""
from argparse import ArgumentParser
import hashlib
import json
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
from time import perf_counter_ns, process_time_ns
import xml.etree.ElementTree as ET


def quantiles(values):
    ordered = sorted(values)
    return {label: round(ordered[math.ceil(q * len(values)) - 1] / 1e6, 4)
            for label, q in (("p50", .5), ("p95", .95), ("p99", .99))}


def cases(edges, count):
    rng = random.Random(1674)
    for label, origins in (("station", 1), ("districts", 32), ("distributed", count)):
        starts = rng.sample(edges, min(len(edges), origins))
        yield label, [{"id": f"q{i}", "type": "car", "from": starts[i % len(starts)], "to": rng.choice(edges),
                       "departPos": (i % 233) / 20., "arrivalPos": 12. + (i % 127) / 10.}
                      for i in range(count)]


def trial(api, network, vehicles, workers, scenarios, repeats, samples):
    api.start(["sumo", "-n", network, "-r", vehicles, "--threads", str(workers), "--no-step-log"])
    out = {}
    try:
        result = api.publishNetwork(network, live=True, expectedRevision=0)
        if result["status"] != "published":
            raise RuntimeError(result["reason"])
        for label, rows in scenarios:
            def query(batch):
                return api.planRoutes(batch, expectedRevision=result["revision"])

            base = query(rows)
            for i in range(min(samples, len(rows))):
                index = i * len(rows) // min(samples, len(rows))
                if query([rows[index]])["rows"][0] != base["rows"][index]:
                    raise RuntimeError(f"{label} row {index} differs from individual request")
            wall, cpu = [], []
            for _ in range(repeats):
                start, used = perf_counter_ns(), process_time_ns()
                res = query(rows)
                wall.append(perf_counter_ns() - start)
                cpu.append(process_time_ns() - used)
                if res != base:
                    raise RuntimeError("batch changed without simulation advance")
            data = json.dumps(base["rows"], sort_keys=True, separators=(",", ":")).encode()
            out[label] = {"queries": base["queries"], "legs": base["legs"], "sharedLegs": base.get("sharedLegs", 0),
                          "routed": sum(x["status"] == "routed" for x in base["rows"]),
                          "sha256": hashlib.sha256(data).hexdigest(), "wallMs": quantiles(wall),
                          "cpuMs": quantiles(cpu), "wallNs": wall, "cpuNs": cpu}
            print(workers, label, out[label]["sharedLegs"], out[label]["sha256"][:16],
                  out[label]["wallMs"], out[label]["cpuMs"], flush=True)
        if api.getMobilityFrame(includePending=True, includeFinished=True)["vehicles"]:
            raise RuntimeError("queries installed vehicles")
    finally:
        api.close()
    return out


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--side", type=int, default=16)
    parser.add_argument("--count", type=int, default=512)
    parser.add_argument("--repeat", type=int, default=12)
    parser.add_argument("--samples", type=int, default=24)
    parser.add_argument("--threads", nargs="+", type=int, default=[1, 6])
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if (not 4 <= args.side <= 80 or not 1 <= args.count <= 4096 or args.repeat < 1 or
            args.samples < 0 or any(w < 1 for w in args.threads)):
        parser.error("invalid grid size, query count, repetitions, sample count or worker count")
    root = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(root / "experimental/inprocess"))
    os.environ["LIBSUMO_AS_TRACI"] = "quiet"
    import libsumo as api
    folder = os.environ.get("PSIM2_SUMO_BIN")
    generator = str(Path(folder) / "netgenerate") if folder else shutil.which("netgenerate")
    if not generator:
        parser.error("netgenerate is required on PATH or in PSIM2_SUMO_BIN")
    with tempfile.TemporaryDirectory() as tmp:
        net = Path(tmp) / "grid.net.xml"
        subprocess.run([generator, "--grid", "--grid.number", str(args.side), "--grid.length", "100",
                        "--no-turnarounds", "--output-file", str(net)], check=True, timeout=120)
        edges = sorted(e.get("id") for e in ET.parse(net).iter("edge")
                       if e.get("function", "normal") == "normal" and float(e.find("lane").get("length")) >= 30)
        types = Path(tmp) / "types.xml"
        types.write_text('<routes><vType id="car" speedDev="0" sigma="0"/></routes>')
        scenarios = list(cases(edges, args.count))
        report = {"side": args.side, "roads": len(edges), "count": args.count, "repeat": args.repeat,
                  "samples": min(args.samples, args.count), "runs": []}
        for workers in args.threads:
            result = trial(api, str(net), str(types), workers, scenarios, args.repeat, args.samples)
            if report["runs"]:
                for label, row in result.items():
                    if report["runs"][0]["workloads"][label]["sha256"] != row["sha256"]:
                        raise RuntimeError("different paths or costs across worker counts")
            report["runs"].append({"threads": workers, "workloads": result})
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x") as stream:
            json.dump(report, stream, indent=2)
            stream.write("\n")


if __name__ == "__main__":
    main()
