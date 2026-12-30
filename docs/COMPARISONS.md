# Earlier SUMO comparisons and timings

These results come from earlier psim2 builds. The machines, workloads,
sampling choices and revisions are recorded below where available.
For current code, see [how to measure worker scaling](../README.md#performance)
and the [stepwise comparisons](../README.md#agreement-with-sumo).

## Traffic distributions and individual trajectories

The stochastic comparisons measure distributions across runs. Fixed-demand comparisons also check individual vehicles. Equal seed numbers do not synchronize the two random generators, so each run counts as one sample and the two engines are compared as independent groups. [statcheck](../tools/statcheck/README.md) reports psim2 minus SUMO with a Welch 95% interval. A measure counts as equivalent when its 90% interval lies strictly inside ±max(one SUMO sample standard deviation, 1% of the absolute SUMO mean), with the margin estimated from the observed runs. Constants that are identical in both engines are counted separately.

The Bologna "joined" scenario from the [DLR sumo-scenarios repository](https://github.com/DLR-TS/sumo-scenarios) ran with seeds 1201–1230 on each engine for 4,200 simulated seconds. All 16 network measures (including trip duration, departure delay, waiting time, time loss, arrivals and unfinished traffic) and all 11 trip duration quantiles were identical or equivalent.

| Bologna measure | SUMO | psim2 | Difference [95% interval] |
|---|---:|---:|---:|
| Mean trip duration (s) | 354.937 | 355.516 | +0.579 [−1.399, 2.557] |
| Mean departure delay (s) | 5.739 | 5.457 | −0.282 [−1.036, 0.471] |
| Completed trips | 10,757.33 | 10,756.67 | −0.67 [−14.63, 13.30] |
| 95th percentile duration (s) | 826.3 | 837.6 | +11.3 [−1.10, 23.63] |

The equivalence margin for the 95th percentile was 24.34 s. In a time series with one point per minute, 9 of 280 points were inconclusive and the others equivalent. An earlier comparison on the same seeds at `eb9f650` also recorded every edge and detector: 441 of 11,214 edge measures and 35 of 636 E1 loop measures were inconclusive. Check the locations and intervals that matter for your study.

On the RESCO grid4x4 network distributed with [sumo-rl](https://github.com/LucasAlegre/sumo-rl), with stochastic demand, each engine ran two batches of 30 seeds (701–730 and 901–930) for 3,600 s. All 16 network measures and 11 trip duration quantiles met the same criterion in both batches, with mean trip duration differences of −0.029 s and +0.120 s. In the first batch, after correction for multiple comparisons, speed at 1,800 s was 0.201 m/s lower and three more vehicles were halting. The second batch gave +0.009 m/s and −0.2 vehicles at the same time, and the overall time-series permutation test gave p = 0.0050 and p = 0.9882 for the two batches.

The RESCO runs used `eb9f650`, as did a count of the lane changes on Bologna: psim2 made 22,990.57 lane changes per run and SUMO 23,076.30. The total, the left and right counts and the counts for five lane-change reasons were all identical or within their margins. Neither engine reported a collision on these seeds.

Lane changes on different edges run in parallel stages. By default the launcher orders the stages by active lanes, following SUMO's sequential sweep. `--psim2.lc-color` uses the static edge coloring of the native engine instead. It also met the network-level criterion on Bologna but gave no consistent speed advantage. `--psim2.sumo-order` runs the sequential sweep on one thread for reference comparisons. A different schedule can change individual trajectories: on Bologna (seeds 1201–1230, the same random numbers in each pair of runs), the launcher's stages gave 65% of the vehicles another trip duration than the sequential sweep, while the mean changed by −0.18 s [−1.96, 1.60] of 355.7 s. With the static coloring it changed by +0.32 s [−1.14, 1.77].

An older [full-day Berlin comparison](HISTORICAL_BERLIN.md) with three seeds is kept for reference.

### Individual vehicle checks

- 200 generated grids (7,817 trips) matched SUMO on every trip attribute by vehicle ID, in SUMO-ordered, one-thread and four-thread runs. The one-thread and four-thread files were byte-identical.
- In an earlier benchmark across 12 SUMO 1.28.0 test suites, 2,200 of 2,507 cases matched by normalized trajectory or expected error (2,050 at `eb9f650`). The matches include 57 cases that both simulators reject as expected and 262 cases without vehicle states. Two skipped cases count as mismatches. Results range from 323/323 rail cases to 232/315 traffic light cases and 14/79 opposite-direction cases.
- A test build replaces the random numbers of psim2 by those of SUMO, in SUMO's order, and leaves everything else unchanged. In 198 runs with random drivers, 37,863,365 vehicle positions were compared second by second and 137 differed, all in two runs of the SmartSK model. The runs cover Bologna, a motorway near Berlin, parts of Berlin, small networks and 15 car-following models. Ten minutes of the whole of Berlin with 27,275 vehicles, compared every ten seconds, also agreed. Random draws and the order of lane changes both affect individual trajectories. These runs used Apple silicon. On x86-64 the last digits of the two programs can be rounded differently, and a single vehicle can then decide differently when two choices are exactly equal, such as two lanes with equally fast leaders. This build is a development tool and not part of the repository.

## Wall time and CPU measurements

The timings in this section come from one shared Apple M4 Mac with 4 performance and 6 efficiency cores (macOS 27.2, Apple Clang 21, `-O2`). They include process startup and gzipped tripinfo and summary output, with a warm conversion cache for psim2. SUMO 1.28.0 ran on one thread. Both engines used one-second steps and stochastic driving.

**Idle machine.** Median wall time of seeds 42–44, with the engines in rotating order and a one-minute load average below 4 at every start:

| Scenario (simulated seconds) | SUMO, 1 thread | psim2, 1 thread | psim2, 2 threads | psim2, 4 threads |
|---|---:|---:|---:|---:|
| RESCO Ingolstadt21 (57,600–58,800) | 1.164 s | 0.574 s | 0.500 s | 0.481 s |
| Bologna joined (0–4,200) | 8.866 s | 3.650 s | 2.499 s | 2.255 s |

On one thread psim2 retired about half as many instructions as SUMO (7.42 versus 15.42 billion on Ingolstadt21, 50.06 versus 107.78 billion on Bologna) and needed less memory (peak resident size 22.2 versus 82.2 MiB, and 29.0 versus 78.2 MiB). These runs used `eb9f650`. The follow-up build in that comparison retired about 1.5% more instructions than `eb9f650` on Bologna.

**Busy machine.** SUMO wall time divided by psim2 wall time, as the median [minimum, maximum] of same-seed pairs run back to back in alternating order, while other work kept the one-minute load average between 4 and 11:

| Scenario (simulated seconds; seeds) | psim2, 1 thread | psim2, 4 threads |
|---|---:|---:|
| RESCO Ingolstadt21 (57,600–58,800; 42–45) | 1.99 [1.77, 2.05] | 2.13 [1.88, 2.20] |
| Bologna joined (0–4,200; 42–45) | 2.58 [2.43, 3.70] | 2.89 [2.47, 3.86] |
| [BeST](HISTORICAL_BERLIN.md) Berlin Mitte, 7–9 a.m. (25,200–32,400; 1–3) | 1.90 [1.67, 2.46] | 4.07 [3.86, 4.84] |

A stage ends when its slowest worker finishes. On the busy machine four threads were only 5–7% faster than one on Ingolstadt21 and Bologna, against 1.2 and 1.6 times on the idle machine. The much larger Berlin scenario still gained 1.4 to 2.3 times. [Full-day Berlin timings](HISTORICAL_BERLIN.md#paired-timings) are on a separate page.

## TraCI clients

In a baseline before checkpoint support, of 168 SUMO 1.28.0 TraCI scripts selected by [the comparison tool](../tools/traci_official.py), 43 matched every expected output stream with the original driving parameters. Another 64 finished with differences, 46 exited with errors and 15 timed out. This measures complete scenarios in that selection. A supported command can still produce a different trace because of speed sampling, driver imperfection or lane-change order. The launcher retains the endpoint in port-conflict errors. Some output options and several stop and vehicle parameters remain unsupported.
