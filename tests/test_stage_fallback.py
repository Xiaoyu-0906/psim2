"""A footprint conflict serializes only the stage in which it occurs."""
from pathlib import Path
import os
import re
import subprocess
import tempfile
import unittest


BINARY = Path(os.environ.get("PSIM2_BINARY", Path(__file__).resolve().parents[1] / "psim2/psim2")).resolve()


def corridors(count=3):
    # The two ends of five consecutive roads share a color. The truck's
    # rear reaches the upstream end through three one-metre connecting
    # roads. Traffic on lane 1 activates the other color(s) independently.
    rows = ["STEP 1", "TYPE truck truck length=30 maxSpeed=5 sigma=0",
            "TYPE car passenger length=4 maxSpeed=5 sigma=0", "NETVERSION 1 20", "NOINTERNAL 1"]
    junctions, connections, routes, cars = [], [], [], []
    permissions = "8589934591 8589934591 8589934591"
    for j in range(count):
        prefix = f"r{j}_"
        coords = (0, 200, 201, 202, 203, 403) if j == 0 else (0, 200, 400, 600, 800, 1000)
        junctions.append(f"JUNC {prefix}n0 dead_end - -")
        for i in range(5):
            edge = prefix + str(i)
            rows.append(f"EDGE {edge} normal {prefix}n{i} {prefix}n{i+1} -1 -")
            x, end = coords[i:i+2]
            for lane in range(2):
                y = j * 12 + 3.2 * lane
                rows.append(f"LANE {edge}_{lane} {edge} {lane} 5 {end-x} 3.2 {permissions} {x},{y};{end},{y}")
                if i < 4:
                    connections.append(f"CONN {edge}_{lane} {prefix}{i+1}_{lane} - s M - -1 - 1 0")
            node = prefix + "n" + str(i+1)
            kind = "dead_end" if i == 4 else "priority"
            junctions.append(f"JUNC {node} {kind} {edge}_0,{edge}_1 -")
            if i < 4:
                junctions.extend([f"REQ {node} 0 00 00 0", f"REQ {node} 1 00 00 0"])
            routes.append(f"ROUTE path{edge} {edge}")
            if j == 0 and i == 4:
                cars.append(f"VEH truck truck path{edge} 0 0 5 1 max - current current")
            elif j > 0 or i == 0:
                cars.append(f"VEH c{edge} car path{edge} 0 1 5 40 max - current current")
    return "\n".join(rows + junctions + connections + routes + cars) + "\n"


class StageFallback(unittest.TestCase):
    def test_other_colors_remain_parallel(self):
        with tempfile.TemporaryDirectory() as folder:
            d = Path(folder)
            d.joinpath("scene").write_text(corridors())
            def run(n):
                result = subprocess.run([BINARY, "scene", "--end", "4", "--threads", str(n),
                                         "--parallel-min-vehicles", "0", "--out", "./", "--fcd"],
                                        timeout=15, cwd=d, capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                report = d.joinpath("summary.txt").read_text()
                self.assertIn("lcScheduleConflicts 3\n", report)
                match = re.search(r"pool\.lc calls=(\d+) serial=(\d+)", report)
                self.assertIsNotNone(match, report)
                return tuple(map(int, match.groups())), {f.name: f.read_bytes() for f in d.glob("*.csv")}

            (one, stages), control = run(1)
            self.assertEqual(one, 0)
            self.assertGreater(stages, 3)
            for n in (4, 8):
                (parallel, serial), observed = run(n)
                self.assertEqual(observed, control)
                self.assertEqual(parallel + serial, stages)
                self.assertEqual(serial, 3)
                self.assertGreater(parallel, 0)


if __name__ == "__main__":
    unittest.main()
