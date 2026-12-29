"""A reordered candidate must preserve edge order without hiding duplicate IDs."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from test_net_updates import ROOT, road, car


class CandidateOrder(unittest.TestCase):
    def test_streamed_deferred_and_duplicate_edges(self):
        with tempfile.TemporaryDirectory() as folder:
            d = Path(folder)

            def call(*args):
                result = subprocess.run(list(map(str, args)), cwd=d, timeout=30, text=True, capture_output=True)
                self.assertEqual(result.returncode, 0, result.stderr)

            (d / "old.xml").write_text(road())
            (d / "cars.xml").write_text(
                '<routes><vType id="car" sigma="0" speedDev="0"/>' + car("one", "a b", 10, 1) + '</routes>')
            call(sys.executable, ROOT / "tools/psim2scen.py", "old.xml", "cars.xml", "road.psim2", "--full-net")
            call(sys.executable, ROOT / "tools/psim2net.py", "old.xml", "graph")
            lines = (d / "graph").read_text().splitlines()
            left, right = [i for i, line in enumerate(lines) if line.startswith("EDGE ")]
            end = next(i for i, line in enumerate(lines) if line.startswith("JUNC "))
            a, b = lines[left:right], lines[right:end]
            reference = None
            for blocks, valid in ((a + b, True), (b + a, True), (a + a + b, False),
                                  (b + a + b, False), (b + b + a, False)):
                with self.subTest(valid=valid, first=blocks[0]):
                    # Cover the original whitespace grammar and an unterminated last line.
                    data = "\r\n".join("\t" + line.replace(" ", "\t ") for line in lines[:left] + blocks + lines[end:])
                    (d / "current").write_bytes(data.encode())
                    (d / "plan").write_text("2 0 publish current\n")
                    call(ROOT / "psim2/psim2", "road.psim2", "--psim2.net-updates", "plan", "--end", 5,
                         "--fcd", "--out", "./")
                    row = json.loads((d / "plan.jsonl").read_text())
                    if valid:
                        self.assertEqual((row["status"], row["unchanged"]), ("published", True), row)
                        if reference is None:
                            reference = (d / "fcd.csv").read_bytes()
                    else:
                        self.assertEqual((row["status"], row["revision"]), ("rejected", 0))
                        self.assertIn("duplicate", row["reason"])
                    self.assertEqual((d / "fcd.csv").read_bytes(), reference)


if __name__ == "__main__":
    unittest.main()
