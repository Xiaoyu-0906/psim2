#!/usr/bin/env python3
"""Statically check SUMO configurations without loading an engine, a cache or a network port."""
import argparse
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("configs", nargs="+", type=Path, help="configurations or directories to scan recursively")
    parser.add_argument("--json", action="store_true", help="emit a single machine-readable report")
    args = parser.parse_args(argv)
    paths = sorted({p.resolve() for src in args.configs
                    for p in (src.rglob("*.sumocfg") if src.is_dir() else [src])})
    if not paths:
        parser.error("no configurations found")
    rows, counts = [], Counter()
    for path in paths:
        result = subprocess.run([sys.executable, Path(__file__).with_name("psim2-sumo"),
                                 "--psim2.check-json", "-c", path], text=True, capture_output=True)
        if result.returncode not in (0, 1) or not result.stdout:
            raise RuntimeError(f"{path}: {result.stderr}")
        report = json.loads(result.stdout)
        if report["ok"] != (result.returncode == 0):
            raise RuntimeError(f"{path}: inconsistent check status")
        rows.append(dict(path=str(path), **report))
        reasons = sorted({f"{item['category']} {item['name']}" for item in report["issues"]
                          if item["level"] == "error"})
        counts.update(reasons)
        if not args.json:
            print(path, ", ".join(reasons) or "OK", sep="\t")
    passed = sum(row["ok"] for row in rows)
    if args.json:
        print(json.dumps(dict(passed=passed, total=len(paths), blockers=dict(counts.most_common()),
                              configurations=rows), ensure_ascii=False))
    else:
        print(f"{passed}/{len(rows)} passed static checks.")
        for reason, n in counts.most_common():
            print(n, reason, sep="\t")
    return int(passed != len(rows))


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
