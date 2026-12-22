"""Compare disconnected and ordinary waiting limits with SUMO 1.28."""
from pathlib import Path
import subprocess
import tempfile
import unittest

from test_measurements import LAUNCHER, SUMO, rows


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class TestDisconnected(unittest.TestCase):
    def test_waiting_limit(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            subprocess.run([Path(SUMO).with_name("netgenerate"), "--grid", "--grid.number", "4",
                            "--grid.length", "250", "--default.lanenumber", "2", "--tls.guess",
                            "--no-turnarounds", "-o", "net.xml"], cwd=tmp, timeout=30, check=True, capture_output=True)
            (folder / "gap.xml").write_text(
                '<routes><vType id="fixed" sigma="0" speedDev="0"/>'
                '<vehicle id="gap" type="fixed" depart="0"><route edges="A0A1 A1A2 B1C1 C1D1"/></vehicle></routes>')

            def run(binary, args, threads=None):
                cmd = [binary, "-n", "net.xml", "-r", "gap.xml", "--ignore-route-errors", "--end", "160",
                       "--no-step-log", "--duration-log.disable", "--tripinfo-output", "trips.xml", *args]
                if threads:
                    cmd.extend(["--threads", str(threads)])
                result = subprocess.run(cmd, cwd=tmp, capture_output=True, text=True, check=True, timeout=30)
                return result.stderr.splitlines(), rows(folder / "trips.xml")

            for general, gap, quiet in [(9, -1, False), (9, 0, False), (-1, 1, False), (1, 9, False), (1, 9, True)]:
                with self.subTest(general=general, gap=gap, quiet=quiet):
                    args = ["--time-to-teleport", str(general), "--time-to-teleport.disconnected", str(gap)]
                    if quiet:
                        args.append("--no-warnings")
                    ref = run(SUMO, args)
                    self.assertEqual(len(ref[1]), 1)
                    self.assertEqual(len(ref[0]), 0 if quiet else 2)
                    if not quiet:
                        self.assertEqual("disconnected" in ref[0][0], gap >= 0)
                    for n in (1, 4):
                        self.assertEqual(ref, run(LAUNCHER, args, n))

    def test_broken_route_is_an_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            subprocess.run([Path(SUMO).with_name("netgenerate"), "--grid", "--grid.number", "4", "--grid.length", "250",
                            "--no-turnarounds", "-o", "net.xml"], cwd=tmp, timeout=30, check=True, capture_output=True)
            for name, edges in {"gap": "A0A1 A1A2 B1C1 C1D1", "connected": "A0A1 A1A2 A2B2"}.items():
                (folder / f"{name}.xml").write_text(
                    f'<routes><vehicle id="v" depart="5"><route edges="{edges}"/></vehicle></routes>')
            for name, options, code in [("gap", [], 1), ("gap", ["--ignore-route-errors"], 0), ("connected", [], 0)]:
                with self.subTest(name, options=options):
                    seen = []
                    for binary in (SUMO, LAUNCHER):
                        run = subprocess.run([binary, "-n", "net.xml", "-r", f"{name}.xml", "--end", "30", "--no-step-log",
                                              "--duration-log.disable", *options], cwd=tmp, capture_output=True, text=True, timeout=30)
                        self.assertEqual(run.returncode, code, run.stderr)
                        seen.append([line for line in run.stderr.splitlines() if "no valid route" in line])
                    self.assertEqual(*seen)
                    self.assertEqual(len(seen[0]), code)
