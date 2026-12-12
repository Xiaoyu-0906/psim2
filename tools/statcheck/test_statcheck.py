"""Small self-test: python -m unittest statcheck.test_statcheck"""

import gzip
import json
import tempfile
import unittest
from pathlib import Path
from .__main__ import main, seeds
from .reader import extract
from .energy import mean_differences, compare, bh, student_p, _critical


def fixture(d, k=0):
    d.mkdir(parents=True, exist_ok=True)
    (d / "trips.xml").write_text(
        '<tripinfos><tripinfo id="v" duration="3" arrival="4" '
        'departDelay="1" routeLength="2" waitingTime="0" timeLoss="2"/>'
        '<tripinfo id="x" arrival="-1"/></tripinfos>'
    )
    (d / "summary.xml").write_text(
        "<summary>"
        + "".join(
            f'<step time="{t}" arrived="1" running="1" waiting="0" discarded="0" stopped="1" '
            f'halting="0" meanSpeed="{k}" teleports="0" collisions="0"/>'
            for t in range(2)
        )
        + "</summary>"
    )
    (d / "stat.xml").write_text(
        '<statistics><teleports total="0" jam="0" yield="0" wrongLane="0"/>'
        '<safety collisions="0"/></statistics>'
    )
    (d / "edges.xml").write_text(
        '<meandata><interval id="a" begin="0" end="2">'
        '<edge id="x/y" sampledSeconds="0" entered="0" speed="13"/></interval></meandata>'
    )
    with gzip.open(d / "e1.xml.gz", "wt") as f:
        f.write(
            '<detector><interval id="l" begin="0" end="2" nVehContrib="0" '
            'nVehEntered="1" occupancy="75"/></detector>'
        )


class TestStatistics(unittest.TestCase):
    def test_student_and_bh(self):
        self.assertAlmostEqual(student_p(1.0, 1.0), 0.5, 12)
        self.assertAlmostEqual(_critical(1.0, 0.05), 12.706204736, 8)
        self.assertAlmostEqual(_critical(10.0, 0.05), 2.228138852, 8)
        self.assertAlmostEqual(_critical(38.0, 0.1), 1.68595446, 7)
        self.assertAlmostEqual(student_p(_critical(5.61, 0.05), 5.61), 0.05, 11)
        self.assertEqual([round(v, 5) for v in bh([0.01, 0.5, 0.03, 0.04])], [0.04, 0.5, 0.05333, 0.05333])

    def test_welch(self):
        a = [[k] for k in (1, 2, 3)]
        b = [[k] for k in (2, 3, 4)]
        r = mean_differences(a, b)[0]
        self.assertEqual(r["df"], 4)
        self.assertAlmostEqual(r["p"], 0.2878641347, 8)
        self.assertFalse(r["equivalent"] or r["different"])
        c = [[k] for k in (1, 2, 3) * 50]
        shifted = [[z[0] + 0.4] for z in c]
        r = mean_differences(c, shifted)[0]
        self.assertTrue(r["equivalent"] and r["different"])

    def test_energy(self):
        fixed = [[0, 0.1]] * 6
        shifted = [[2, 0.1]] * 6
        self.assertTrue(compare(fixed, fixed, 19)["identical"])
        r = compare(fixed, shifted, 999)
        self.assertEqual(r["dims"], 1)
        self.assertIsNone(r["rho_ref"])
        self.assertLess(r["p"], 0.05)
        self.assertEqual(compare(fixed, shifted, 999), r)
        rows = mean_differences(fixed, shifted)
        self.assertIsNone(rows[0]["diff_rel"])
        self.assertEqual([z["verdict"] for z in rows], ["different", "identical"])
        a = [[0], [2]]
        b = [[3], [5], [7]]
        self.assertAlmostEqual(compare(a, b, 29, scale=False)["rho_ref"], 2)
        for bad in ([[float("nan")], [1]], [[1]], [[1, 2], [1, 3]]):
            with self.assertRaises(ValueError):
                compare(bad, a, 19)

    def test_extract_and_cli(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            for side in ("a", "b"):
                for k in range(3):
                    fixture(d / side / str(k), k)
            run = d / "a/0"
            views, meta = extract(run, every=2)
            self.assertEqual(views["e1"]["l/0-2/nVehContrib"], 0)
            self.assertEqual(views["edge"]["a/x%2Fy/0-2/speed"], 13)
            self.assertEqual(meta["skipped"], 1)
            self.assertEqual(views["duration"]["p99"], 3)
            argv = [
                str(d / "a"),
                str(d / "b"),
                "--out",
                str(d / "out"),
                "--every",
                "2",
                "--min-seeds",
                "3",
                "--permutations",
                "29",
                "--require-reasons",
            ]
            main(argv)
            self.assertEqual(len(json.loads((d / "out/report.json").read_text())["views"]), 5)
            (run / "edges.xml").write_text((run / "edges.xml").read_text().replace('end="2"', 'end="1"'))
            with self.assertRaisesRegex(ValueError, "incomplete"):
                main(argv)
            (d / "a/seed0").mkdir()
            with self.assertRaisesRegex(ValueError, "duplicate"):
                seeds(d / "a")

    def test_traffic_only_and_reused_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            for side in ("ref", "trial"):
                for seed in range(2):
                    run = d / side / f"seed-{seed}"
                    fixture(run, seed)
                    for name in ("e1.xml.gz", "edges.xml", "stat.xml"):
                        (run / name).unlink()
            args = [
                str(d / "ref"),
                str(d / "trial"),
                "--out",
                str(d / "report"),
                "--min-seeds",
                "2",
                "--permutations",
                "9",
                "--every",
                "2",
            ]
            with self.assertRaisesRegex(ValueError, "no edge"):
                main(args)
            main(args + ["--traffic-only"])
            report = json.loads((d / "report/report.json").read_text())
            self.assertSetEqual(set(report["views"]), {"duration", "series", "network"})
            (d / "trial/99").symlink_to(d / "ref/seed-1", target_is_directory=True)
            with self.assertRaisesRegex(ValueError, "distinct runs"):
                main(args + ["--traffic-only"])
