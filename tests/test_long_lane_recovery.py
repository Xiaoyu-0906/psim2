"""A transient long footprint must not disable future parallel movement."""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

from test_net_updates import ROOT


def long_tail_scene(n=16, independent=4):
    rows = ["STEP 1", "TYPE truck truck length=22 maxSpeed=5 sigma=0", "TYPE car passenger maxSpeed=5 sigma=0",
            "NETVERSION 1 20", "NOINTERNAL 1"]
    permissions = "8589934591 8589934591 8589934591"
    for i in range(n+1):
        length = 1 if i < n else 250
        rows.extend([f"EDGE a{i} normal n{i} n{i+1} -1 -",
                     f"LANE a{i}_0 a{i} 0 5 {length} 3.2 {permissions} {i},0;{i+length},0"])
    for i in range(independent):
        rows.append(f"EDGE b{i} normal p{i} q{i} -1 -")
        for j in range(2):
            y = 20 + 10*i + 3.2*j
            rows.append(f"LANE b{i}_{j} b{i} {j} 5 500 3.2 {permissions} 0,{y};500,{y}")
    rows.append("JUNC n0 dead_end - -")
    for i in range(n):
        rows.extend([f"JUNC n{i+1} priority a{i}_0 -", f"REQ n{i+1} 0 0 0 0"])
    rows.append(f"JUNC n{n+1} dead_end a{n}_0 -")
    for i in range(independent):
        rows.extend([f"JUNC p{i} dead_end - -", f"JUNC q{i} dead_end b{i}_0,b{i}_1 -"])
    for i in range(n):
        rows.append(f"CONN a{i}_0 a{i+1}_0 - s M - -1 - 1 0")
    rows.append(f"ROUTE short a{n}")
    rows.extend(f"ROUTE separate{i} b{i}" for i in range(independent))
    rows.append("VEH delivery truck short 0 0 5 1 max - current current")
    rows.extend(f"VEH c{i} car separate{i} 0 0 5 12 max - current current" for i in range(independent))
    return "\n".join(rows) + "\n"


class LongTailRecovery(unittest.TestCase):
    def test_single_oversized_footprint_and_resume(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d / "scene").write_text(long_tail_scene())

            def run(n, *args):
                p = subprocess.run([ROOT / "psim2/psim2", "scene", "--threads", n, "--lc-single", "--end", "19",
                                    "--parallel-min-vehicles", "0", "--out", "./", "--fcd", *args],
                                   cwd=d, text=True, capture_output=True, timeout=30)
                self.assertEqual(p.returncode, 0, p.stderr[-640:])
                summary = (d / "summary.txt").read_text()
                self.assertRegex(summary, r"furtherOverflow [1-9]")
                groups = re.search(r"pool\.lc calls=(\d+) serial=(\d+)", summary)
                self.assertIsNotNone(groups, summary)
                return tuple(map(int, groups.groups())), (d / "fcd.csv").read_bytes()

            (serial, all_steps), result = run("1")
            self.assertEqual(serial, 0)
            (parallel, fallback), check = run("4", "--save-state.times", "8", "--save-state.files", "after.xml.gz")
            self.assertEqual(check, result)
            self.assertEqual(parallel + fallback, all_steps)
            self.assertGreater(fallback, 0)
            self.assertGreater(parallel, 0)
            (parallel, fallback), tail = run("6", "--load-state", "after.xml.gz")
            self.assertGreater(parallel, 0)
            self.assertEqual(fallback, 0)
            self.assertTrue(result.endswith(tail.split(b"\n", 1)[1]))


if __name__ == "__main__":
    unittest.main()
