"""Plain native CSV directly to a consumer, including the closed-pipe error."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class StreamedFCD(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)

    def simulate(self, *options, target=subprocess.PIPE):
        cmd = [ROOT / "psim2/psim2", ROOT / "examples/grid3x3/scene.psim2",
               "--threads", "4", "--parallel-min-vehicles", "0", "--out", "./", *options]
        return subprocess.run(cmd, cwd=self.root, stdout=target, stderr=subprocess.PIPE, timeout=40)

    def test_stream_and_regular_files(self):
        fcd = self.root / "fcd.csv"
        for opts in ([], ["--device.fcd.begin", "20", "--device.fcd.period", "3"], ["--device.fcd.begin", "999"]):
            with self.subTest(options=opts):
                reference = self.simulate("--fcd", "--fcd-events", *opts)
                self.assertEqual(reference.returncode, 0, reference.stderr)
                self.assertEqual(reference.stdout, b"")
                expected = fcd.read_bytes()
                files = ["tripinfo.csv", "summary.csv", "collisions.csv", "fcd-events.jsonl"]
                rest = [(self.root / k).read_bytes() for k in files]
                fcd.write_bytes(b"unrelated")
                for mode in (["--fcd-stdout"], ["--fcd-stdout", "--fcd-buffered"]):
                    actual = self.simulate(*mode, "--fcd-events", *opts)
                    self.assertEqual(actual.returncode, 0, actual.stderr)
                    self.assertEqual(actual.stdout, expected)
                    self.assertEqual(fcd.read_bytes(), b"unrelated")
                    self.assertEqual([(self.root / k).read_bytes() for k in files], rest)
                regular = self.simulate("--fcd", "--fcd-buffered", "--fcd-events", *opts)
                self.assertEqual(regular.returncode, 0, regular.stderr)
                self.assertEqual(fcd.read_bytes(), expected)
                self.assertEqual([(self.root / k).read_bytes() for k in files], rest)

    def test_closed_reader_and_conflicts(self):
        invalid = self.simulate("--fcd-buffered")
        self.assertEqual(invalid.returncode, 1)
        self.assertIn(b"--fcd-buffered", invalid.stderr)
        r, w = os.pipe()
        os.close(r)
        try:
            run = self.simulate("--fcd-stdout", target=w)
        finally:
            os.close(w)
        self.assertEqual(run.returncode, 1, run.stderr)
        self.assertIn(b"stdout", run.stderr)
        for opts in (["--fcd"], ["--gzip"], ["--sumo-mode"], ["--tripinfo-output", "stdout"],
                     ["--measurement", "kind=SaveTLSProgram\tid=B1\tfile=stdout"]):
            with self.subTest(options=opts):
                conflict = self.simulate("--fcd-stdout", *opts)
                self.assertEqual(conflict.returncode, 1, conflict.stderr)
                self.assertIn(b"--fcd-stdout", conflict.stderr)
                self.assertEqual(conflict.stdout, b"")


if __name__ == "__main__":
    unittest.main()
