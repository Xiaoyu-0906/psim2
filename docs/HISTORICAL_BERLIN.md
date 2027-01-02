# Berlin Mitte full day (BeST v2)

For the later Berlin morning and afternoon tests and the live closure,
see [the Windows WSL results](BERLIN_BEST_V2.md).

This historical comparison used Eclipse SUMO 1.28.0 and the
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
| Mean number of waiting vehicles (mean 0.11) | 0.050 | 0.052 | 0.050 | -0.000 |

Each edge-hour divides accumulated waiting vehicle-seconds by 3,600 seconds.
The previous label gave the wrong unit. These historical quantities have
not been recomputed. Current timing comparisons use process wall time for
both engines and show the psim2 internal timer separately.

For individual cars (357,670 matched by ID), trip duration RMS is 57.7 s across
SUMO–SUMO, psim2–psim2, and psim2–SUMO (mean bias +0.07 s).

These three runs describe an older build. A later build was compared
with the same SUMO runs on 2026-12-22 (seeds 1–3, 49,107 edge-hours): the RMS
difference between psim2 and SUMO was 2.422 vehicles per hour in flow and
0.365 m/s in mean speed, against 2.357 and 0.367 between two SUMO runs. For
the larger seed samples see
[the validation results](COMPARISONS.md#traffic-distributions-and-individual-trajectories).

## Paired timings

The same Mitte inputs were timed on 2026-12-12 on the shared Apple M4 Mac
described under [performance](COMPARISONS.md#wall-time-and-cpu-measurements). For each window and
seed, SUMO 1.28.0 on one thread and psim2 on one and four threads ran back to
back in rotating order, while other work kept the one-minute load average
between 4 and 11. Times include loading the 170 MB network, about 10 s in
either engine, and gzipped tripinfo and summary output. psim2 used a warm
conversion cache; converting the network the first time took 10 to 20 s more.

| Window (seeds 1–3) | SUMO / psim2, 1 thread | SUMO / psim2, 4 threads | Instructions, SUMO / psim2, 1 thread |
|---|---:|---:|---:|
| 7–9 a.m. (25,200–32,400 s) | 2.12 [2.04, 2.29] | 3.21 [3.14, 3.58] | 1.48 [1.47, 1.48] |
| Full day (0–86,400 s) | 2.48 [2.44, 2.59] | 4.06 [2.84, 4.43] | 1.94 [1.93, 1.95] |

Each cell gives the median [minimum, maximum] over the three seeds. Over the
full day SUMO took 799–1,016 s, psim2 309–416 s on one thread and 180–357 s
on four threads; the slowest four-thread run had the highest load. Completed
trips differed by at most 8 of about 360,900 and the mean trip duration by at
most 0.64 s. Peak resident memory was 1,450–1,474 MiB for SUMO, 971–1,084 MiB
for psim2 on one thread and 1,276–1,712 MiB on four threads. With
`--psim2.lc-color`, four threads took 1.22–1.71 times the default's wall time
in the morning window and 0.60–1.08 times over the full day.

These runs used `eb9f650` with the traffic-light identifier fix. A repeat of the morning window with `706b896` retired the same number of instructions to within 1% and gave the ratios in the [timing comparison](COMPARISONS.md#wall-time-and-cpu-measurements).
