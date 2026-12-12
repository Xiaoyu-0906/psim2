"""python -m statcheck SUMO_DIR PSIM2_DIR --out REPORT_DIR"""

from pathlib import Path
from collections import Counter
import argparse
import csv
import gzip
import json
import numpy as np
from .reader import extract
from .energy import compare, mean_differences


def seeds(folder):
    rows = []
    for child in folder.iterdir():
        if child.is_dir() and not child.name.startswith("."):
            label = child.name.removeprefix("seed").lstrip("_-")
            if not label.isdecimal():
                raise ValueError(f"invalid seed folder {child}")
            rows.append((int(label), child))
    if len(rows) != len(set(k for k, _ in rows)):
        raise ValueError(f"duplicate seed labels in {folder}")
    return sorted(rows)


def load(left, right, minimum, options):
    groups = (seeds(left), seeds(right))
    n, m = map(len, groups)
    if min(n, m) < max(2, minimum):
        raise ValueError(f"need at least {max(2,minimum)} distinct seeds each, found {n} and {m}")
    if left.resolve() == right.resolve():
        raise ValueError("supply independent groups")
    directories = [run.resolve() for group in groups for _, run in group]
    if len(set(directories)) != len(directories):
        raise ValueError("seed directories must refer to distinct runs")
    mats, names = {}, {}
    meta: list[dict] = []
    for i, (label, d) in enumerate(groups[0] + groups[1]):
        try:
            views, info = extract(d, **options)
        except (ValueError, KeyError, OSError) as err:
            raise ValueError(f"{d}: {err}") from err
        info.update(seed=label, group="sumo" if i < n else "psim2")
        if i and info["window"] != meta[0]["window"]:
            raise ValueError(f"window mismatch in {d}")
        meta.append(info)
        for view, values in views.items():
            if not i:
                names[view] = list(values)
                mats[view] = np.empty((n + m, len(values)), dtype=float)
            if len(values) != len(names[view]) or not all(k in values for k in names[view]):
                mismatch = sorted(set(values) ^ set(names[view]))
                raise ValueError(f"{d}: {view} schema mismatch: {mismatch[:5]}")
            mats[view][i] = [values[k] for k in names[view]]
    return mats, names, meta, n


def rank(row):
    if row["margin"]:
        return row["absolute"] / row["margin"]
    return float("inf") if row["absolute"] else 0.0


def view_report(name, mat, n, labels, out, permutations, seed, save_vectors):
    x, y = mat[:n], mat[n:]
    test = compare(x, y, permutations, seed)
    rows = mean_differences(x, y, labels)
    with gzip.open(out / (name + ".csv.gz"), "wt", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    if save_vectors:
        np.savez_compressed(out / (name + ".npz"), matrix=mat, labels=np.array(labels))
    hits = [r for r in rows if r["different"]]
    top = sorted(hits, key=lambda r: (-rank(r), r["name"]))[:20]
    report = dict(
        test=test,
        counts=dict(Counter(r["verdict"] for r in rows)),
        detected_inside=sum(r["equivalent"] for r in hits),
        top=top,
        largest=sorted(rows, key=lambda r: (-rank(r), r["name"]))[:20],
    )
    if name in ("network", "series", "duration"):
        report["rows"] = rows
    return report


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("sumo", type=Path)
    p.add_argument("psim2", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--min-seeds", type=int, default=20)
    p.add_argument("--permutations", type=int, default=4999)
    p.add_argument("--seed", type=int, default=1, help="permutation RNG seed")
    p.add_argument("--save-vectors", action="store_true")
    patterns = p.add_argument_group("seed-relative XML globs")
    patterns.add_argument("--trip", default="trips.xml*")
    patterns.add_argument("--summary-file", default="summary.xml*")
    patterns.add_argument("--stat", default="stat.xml*")
    patterns.add_argument("--edge", default="edges.xml*")
    patterns.add_argument("--e1", default="e1*.xml*")
    patterns.add_argument("--every", type=int, default=300)
    patterns.add_argument("--require-reasons", action="store_true")
    p.add_argument(
        "--traffic-only", action="store_true", help="compare trips and summary without edgeData or E1"
    )
    o = p.parse_args(argv)
    if o.permutations < 1 or o.seed < 0:
        p.error("need a positive permutation count and non-negative RNG seed")
    opts = {
        k: getattr(o, k)
        for k in ("traffic_only", "trip", "summary_file", "stat", "edge", "e1", "every", "require_reasons")
    }
    if any(o.out.resolve().is_relative_to(folder.resolve()) for folder in (o.sumo, o.psim2)):
        p.error("report directory must be outside the input directories")
    mats, names, meta, n = load(o.sumo, o.psim2, o.min_seeds, opts)
    if o.out.exists() and (not o.out.is_dir() or any(o.out.iterdir())):
        p.error("use a new or empty output directory")
    o.out.mkdir(parents=True, exist_ok=True)
    report = dict(runs=meta, options=opts, views={})
    if not meta[0]["reasons"]:
        print("No statistic-output. Cause-specific teleport counts unavailable.")
    for view in mats:
        result = view_report(view, mats[view], n, names[view], o.out, o.permutations, o.seed, o.save_vectors)
        report["views"][view] = result
        print(view, "p", result["test"]["p"], "A/B", result["test"]["rho_ref"], result["counts"], flush=True)
    temp = o.out / "report.json.tmp"
    temp.write_text(
        json.dumps(report, allow_nan=False, ensure_ascii=False, indent=1) + "\n", encoding="utf-8"
    )
    temp.replace(o.out / "report.json")


if __name__ == "__main__":
    main()
