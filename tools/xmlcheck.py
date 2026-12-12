"""Compare SUMO output attributes and nesting, exercise sumolib readers, and check 1/4-thread bytes."""
import argparse
import collections
import gzip
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from tracicheck import ROOT, HOME, session, sumolib

OUTPUTS = {"tripinfo": ("tripinfos", "tripinfo"), "fcd": ("fcd-export", "timestep"), "summary": ("summary", "step")}


def index(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rb") as f:
        root = ET.parse(f).getroot()
    result = {}
    def visit(key, el):
        result[key] = el.attrib
        seen = collections.Counter()
        for child in el:
            label = child.tag + "=" + child.get("id", child.get("time", ""))
            seen[label] += 1
            visit(key + "/" + label + "#" + str(seen[label]), child)
    visit(root.tag, root)
    return root, result


def compare(ref, other):
    mismatches = collections.Counter()
    first = {}
    checked = 0
    for key in sorted(ref.keys() | other.keys()):
        if key not in ref or key not in other:
            kind = "missing" if key not in other else "extra"
            mismatches[kind] += 1
            first.setdefault(kind, key)
            continue
        for a in sorted(ref[key].keys() | other[key].keys()):
            checked += 1
            v, w = ref[key].get(a), other[key].get(a)
            if v != w:
                field = key.rsplit("/",1)[-1].split("=")[0] + "/@" + a
                mismatches[field] += 1
                first.setdefault(field, (key, v, w))
    return dict(checked=checked, differences=sum(mismatches.values()), counts=dict(mismatches), first=first)


def run(config, output, steps, compressed=False, client=False, sample=0, default_duration=False):
    engines = [("sumo", HOME / "bin/sumo", []), ("ordered", ROOT/"tools/psim2-sumo", ["--psim2.sumo-order"]),
               ("one", ROOT/"tools/psim2-sumo", ["--threads", "1"]), ("four", ROOT/"tools/psim2-sumo", ["--threads", "4"])]
    paths = {}
    for tag, binary, extra in engines:
        folder = output.resolve() / tag
        folder.mkdir(parents=True, exist_ok=True)
        paths[tag] = {k: folder / (k + (".xml.gz" if compressed else ".xml")) for k in OUTPUTS}
        args = ["-c", str(config.resolve()), "-e", str(steps), "--no-warnings", "--no-step-log", "--seed", "23423",
                "--tripinfo-output.write-unfinished", *extra]
        if not default_duration:
            args.append("--duration-log.disable")
        if sample:
            args.extend(["--summary-output.period", str(sample)])
        for k, f in paths[tag].items():
            args.extend(["--" + k + "-output", str(f)])
        if client:
            with session(binary, args) as c:
                lights = c.trafficlight.getIDList()
                if lights:
                    c.trafficlight.setPhase(lights[0],0)
                c.simulationStep(3)
                if lights:
                    c.trafficlight.setPhaseDuration(lights[0],6.)
                c.simulationStep(steps)
        else:
            subprocess.run([str(binary), *args], check=True, cwd=folder)
        assert set(folder.iterdir()) == set(paths[tag].values()), folder
    summary = {}
    for k, (root, rec) in OUTPUTS.items():
        loaded = {}
        for tag in paths:
            f = paths[tag][k]
            xml, loaded[tag] = index(f)
            assert xml.tag == root
            reported = list(sumolib.output.parse(str(f), rec))
            assert len(reported) == len(xml.findall(rec))
        r = compare(loaded["sumo"], loaded["ordered"])
        # Byte equality across thread counts can mask a shared scheduling error.
        for mode in ("one", "four"):
            check = compare(loaded["sumo"], loaded[mode])
            r[mode] = check
            if check["differences"]:
                r["differences"] += check["differences"]
                r["first"][mode] = check["first"]
        r["rows"] = len(loaded["sumo"])
        r["thread_bytes"] = paths["one"][k].read_bytes() == paths["four"][k].read_bytes()
        summary[k] = r
    (output / "comparison.json").write_text(json.dumps(summary, indent=2))
    return summary


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", type=Path, default=ROOT/"examples/signal/scene.sumocfg")
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--steps", type=int, default=120)
    p.add_argument("--compressed", action="store_true")
    p.add_argument("--client", action="store_true")
    p.add_argument("--summary-period", type=int, default=0)
    p.add_argument("--default-duration", action="store_true", help="audit SUMO's optional wall-clock field")
    a = p.parse_args()
    result = run(a.config, a.output, a.steps, a.compressed, a.client, a.summary_period, a.default_duration)
    print(json.dumps(result, indent=2))
    sys.exit(any(r["differences"] or not r["thread_bytes"] for r in result.values()))
