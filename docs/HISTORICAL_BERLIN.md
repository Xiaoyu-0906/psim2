# Berlin Mitte full day (BeST v2)

Compared on 2026-11-24 against official Eclipse SUMO 1.28.0 using the
[BeST v2](https://www.dcaiti.tu-berlin.de/research/simulation/downloads/get/best-scenario-v2.zip)
Berlin Mitte scenario (0–86,400 s, 361,122 vehicles including 3,223 buses,
1,809 junctions, 281 traffic lights). Both engines ran 3 seeds (`1, 2, 3`) with
all stochasticity enabled (SUMO single-threaded, psim2 commit `61cd8885` on 4
threads) via `tools/bestrun.py` and `tools/bestcompare.py`.

| Metric | SUMO 1.28.0 (mean ± sd) | psim2 (mean ± sd) | Diff | z |
|---|---:|---:|---:|---:|
| Inserted vehicles | 361,122 ± 0 | 361,122 ± 0 | 0.00% | – |
| Teleports | 92.0 ± 6.1 | 86.0 ± 20.4 | -6.52% | -0.5 |
| Car trip duration (357.7k cars) | 414.90 ± 0.07 s | 414.97 ± 0.06 s | +0.02% | +1.2 |
| Car route length | 3,476.62 ± 0.02 m | 3,476.62 ± 0.02 m | +0.00% | +0.4 |
| Car time loss | 126.65 ± 0.08 s | 126.59 ± 0.08 s | -0.04% | -0.8 |
| Car waiting time | 56.20 ± 0.03 s | 56.17 ± 0.08 s | -0.06% | -0.6 |
| Bus trip duration (3,223 buses) | 1,149.09 ± 0.21 s | 1,149.32 ± 0.21 s | +0.02% | +1.4 |
| Bus time loss | 197.08 ± 0.86 s | 197.74 ± 0.30 s | +0.33% | +1.2 |
| Bus stop time | 492.57 ± 0.98 s | 492.20 ± 0.15 s | -0.08% | -0.6 |

Across 49,074 hourly edge cells (≥ 20 veh/h), inter-run RMS between psim2 and
SUMO matches SUMO's own seed-to-seed RMS:

| Edge-hour metric | SUMO–SUMO RMS | psim2–psim2 RMS | psim2–SUMO RMS | Bias |
|---|---:|---:|---:|---:|
| Flow, `entered` (mean 178.32) | 2.358 | 2.404 | 2.400 | -0.001 |
| Mean speed (mean 8.28 m/s) | 0.367 | 0.363 | 0.363 | +0.001 |
| Waiting time (mean 0.11 s) | 0.050 | 0.052 | 0.050 | -0.000 |

For individual cars (357,670 matched by ID), trip duration RMS is 57.7 s across
SUMO–SUMO, psim2–psim2, and psim2–SUMO (mean bias +0.07 s).

Runtime and memory on a 10-core Apple Silicon machine:

| Engine | Threads | Wall time (seeds 1 / 2 / 3) | Median wall | User CPU (mean) | Peak RSS |
|---|---:|---|---:|---:|---:|
| SUMO 1.28.0 | 1 | 1,490.2 / 1,480.6 / 1,479.9 s | 1,480.6 s | 1,356.7 s | 1.34–1.40 GB |
| psim2 | 4 | 127.4 / 129.9 / 363.3 s | 129.9 s (~11.4×) | 431.8 s (seeds 1–2) | 0.87–1.91 GB |

Notes on this measurement:
- The host was running background compilation during the test (1-min load
  average 9.4 at start, peaking at 33.4 during psim2 seed 3, 9.7 after SUMO),
  which caused the 363 s outlier on seed 3. Treat these timings as a rough
  loaded-machine comparison rather than an isolated benchmark.
- Full-day peak RSS includes `--stop-output` and buffered trip records for all
  361k vehicles. Right after loading Mitte, psim2 uses about 0.45 GB.
