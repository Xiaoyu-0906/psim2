# psim2

[![Build and test](https://github.com/Xiaoyu-0906/psim2/actions/workflows/ci.yml/badge.svg)](https://github.com/Xiaoyu-0906/psim2/actions/workflows/ci.yml)
[![License: EPL-2.0](https://img.shields.io/badge/license-EPL--2.0-blue.svg)](LICENSE)

psim2 is a multithreaded microscopic traffic simulator written in C++17. It reimplements a subset of the [Eclipse SUMO 1.28.0](https://github.com/eclipse-sumo/sumo/tree/v1_28_0) models, runs SUMO configuration, network and route files directly, and implements part of the TraCI protocol, so the standard Python client can control it.

- **Runs SUMO scenarios.** `tools/psim2-sumo` takes a `.sumocfg` file and the usual SUMO options and writes SUMO XML output. It can run `duaIterate.py` and TraCI scripts that use the supported options and commands.
- **City benchmarks.** See [performance](#performance) for paired timings on two specific workloads. Speedup varies with traffic, input processing and system load.
- **Independent of the thread count.** With the same build, inputs, seed and client commands, one thread and four threads produce byte-identical output.
- **Network-level agreement on Bologna.** psim2 draws its own random numbers, so it does not reproduce SUMO's trajectories for a given seed. Compared over 30 seeds per engine on the Bologna scenario, every network-level measure was identical or within a predefined equivalence margin.

psim2 is an independent, experimental project. It is not affiliated with the Eclipse SUMO project or the German Aerospace Center (DLR), and the `.psim2` scene format and native command-line options may still change. It suits headless experiments, repeated traffic assignment and signal-control training. Use SUMO itself for its GUI, for the devices and TraCI commands psim2 lacks, or to reproduce a specific SUMO trajectory.

## Build

psim2 builds on Linux and macOS. It needs Make, a C++17 compiler, POSIX threads and the zlib headers and library. The Makefile uses `clang++` on macOS and `g++` elsewhere; set `CXX` to choose another compiler.

```sh
make -C psim2 -j4
```

This builds `psim2/psim2`. Other targets are `inprocess` (the shared library for the in-process Python adapter), `psim2-tsan` (ThreadSanitizer), `psim2-debug` (AddressSanitizer and UndefinedBehaviorSanitizer) and `clean`. `make install PREFIX="$HOME/.local"` installs the simulator as `bin/psim2`, the SUMO launcher as `bin/psim2-sumo` and the scene converter as `bin/psim2scen`.

## Quick start

`examples/grid3x3/` contains a preconverted 3×3 grid with 113 vehicles. It runs without SUMO or Python.

```sh
make -C psim2 -j4
mkdir -p work/grid
./psim2/psim2 examples/grid3x3/scene.psim2 --threads 4 --fcd --out work/grid/
wc -l work/grid/fcd.csv work/grid/tripinfo.csv
```

`fcd.csv` has 7,244 lines (7,243 vehicle states and a header) and `tripinfo.csv` has 114 (113 trips and a header). `--out` is a filename prefix, so keep the trailing slash. [Native scenes and diagnostics](docs/ENVIRONMENT.md) lists the native options and shows how to convert SUMO files to a `.psim2` scene.

### Run a SUMO configuration

The launcher uses Python to check the inputs, convert the scenario and cache the conversion by content. The commands below create a Python 3.12 environment with the pinned SUMO 1.28.0 distribution, which provides the reference simulator, `duarouter`, the TraCI client and NumPy for comparisons. Run them from the repository root and keep the shell open for the following examples.

```sh
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install --no-cache-dir -r tools/requirements.txt
export SUMO_HOME="$(python -c 'from sumo import SUMO_HOME; print(SUMO_HOME)')"
export PSIM2_CACHE_DIR="$PWD/work/cache"
export SUMO_BINARY="$PWD/tools/psim2-sumo"
tools/psim2-sumo --psim2.check -c examples/signal/scene.sumocfg
tools/psim2-sumo -c examples/signal/scene.sumocfg --threads 4 --seed 42 \
    --tripinfo-output work/trips.xml.gz --summary-output work/summary.xml.gz
```

`--psim2.check` inspects a configuration without running it. A clean check covers only the [recognized options](docs/SUMO_OPTIONS.md) and the [input checks](docs/SUMO_OUTPUTS.md), so try a short run before a large batch. To run your own scenario, replace `examples/signal/scene.sumocfg`. Paths inside a configuration file resolve from its directory, and paths on the command line from the working directory.

### Route assignment

SUMO's `duaIterate.py` runs the program named by `SUMO_BINARY` for each simulation and keeps `duarouter` for routing. With `SUMO_BINARY` set as above, psim2 simulates and writes the [edge travel times](docs/MEASUREMENTS.md) that the router reads. This example runs two iterations in a fresh directory.

```sh
(
    project="$PWD"
    job=$(mktemp -d "$project/work/assignment.XXXXXXXX") || exit 1
    cd "$job" || exit 1
    python "$SUMO_HOME/tools/assign/duaIterate.py" \
        -n "$project/examples/signal/road.net.xml" \
        -r "$project/examples/signal/demand.rou.xml" \
        -l 2 -a 30 sumo--threads 4 sumo--seed 42
)
```

### Control the simulation from Python

Because `SUMO_BINARY` points to the launcher, `sumolib.checkBinary("sumo")` starts psim2, so a client can use the same launch code for either engine. Unset `SUMO_BINARY` to run the same script with SUMO. psim2 accepts one client over local TCP and supports the [calls listed here](docs/TRACI.md). For ordinary road vehicles you can set and release speed, request lane changes, add and remove vehicles, change routes, manage timed stops, and inspect leaders and upcoming lights. The linked reference describes limits on parameters, vehicle types and relocation. This example runs until the last vehicle arrives.

```sh
python - <<'PY'
import sumolib, traci
traci.start([sumolib.checkBinary("sumo"), "-c", "examples/signal/scene.sumocfg"])
try:
    print(traci.getVersion())
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
    print(traci.simulation.getTime())
finally:
    traci.close()
PY
```

Eight fixed-driver examples in [the vehicle tests](tests/test_traci_vehicle.py) compare step-by-step observations with SUMO. The [stop tests](tests/test_traci_stops.py) also cover changes to a live schedule, repeated visits and route output. See [the command table](docs/TRACI.md) for restrictions on individual calls.

Of 168 SUMO 1.28.0 TraCI scripts selected by [the comparison tool](tools/traci_official.py), 43 matched every expected output stream with the original driving parameters. Another 64 finished with differences, 46 exited with errors and 15 timed out. This measures complete scenarios in that selection. A supported command can still produce a different trace because of speed sampling, driver imperfection or lane-change order. The launcher retains the endpoint in port-conflict errors. State files, some output options and several stop and vehicle parameters remain unsupported.

The optional [in-process adapter](docs/INPROCESS.md) runs the engine inside the Python process instead of behind a socket. It supports one session per process. Enable it only for the command that needs it:

```sh
make -C psim2 -j4 inprocess
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python - <<'PY'
import traci
assert traci.PSIM2_INPROCESS
traci.start(["psim2-sumo", "-c", "examples/signal/scene.sumocfg"])
try:
    for _ in range(15):
        traci.simulationStep()
    print(traci.simulation.getTime(), traci.vehicle.getIDList())
finally:
    traci.close()
PY
```

## Scope

| Area | Supported features |
|---|---|
| Inputs | Native `.psim2` scenes, `.sumocfg`, networks, routes, trips, flows, additional files and local additional-file includes |
| Roads | Internal junctions, priority and zipper merges, static and actuated signals, 17 implemented car-following models including Krauss, IDM, EIDM and ACC (CC is unavailable), LC2013 and [partial SL2015](docs/SUBLANE.md) |
| Other traffic | [Pedestrian striping, public transport and transfers](docs/PEDESTRIANS.md), parking, Dijkstra rerouting, rail signals, crossings, reversals and train splits and joins |
| Outputs | Native CSV, [SUMO XML and gzip](docs/SUMO_OUTPUTS.md) for trips, FCD, routes, stops, lane changes, summaries and statistics, [E1 vehicle loops and edge/lane traffic data](docs/MEASUREMENTS.md) |
| [TraCI API 22](docs/TRACI.md) | Vehicle control, named routes and selected variable subscriptions for simulation, trafficlight, vehicle, lane, edge and inductionloop |
| Tools | Static checks and scenario census, `duaIterate.py`, client and XML comparisons, scenario generation and seed-based statistics |

**Not supported:** E2 and E3 detectors, calibrators, WAUT switching, vaporizers, taxi dispatch, state save and restore, A* and CH routing, parking maneuvers, opposite-direction overtaking, two-way left-turn lanes, NEMA, delay-based signals and custom phase conditions, mesoscopic simulation, emissions and noise output, live topology changes, GUI rendering, multiple TraCI clients and context subscriptions. The launcher reports unsupported options and additional-file elements instead of ignoring them.

## Agreement with SUMO

The stochastic comparisons measure distributions across runs. Fixed-demand comparisons also check individual vehicles. Equal seed numbers do not synchronize the two random generators, so each run counts as one sample and the two engines are compared as independent groups. [statcheck](tools/statcheck/README.md) reports psim2 minus SUMO with a Welch 95% interval. A measure counts as equivalent when its 90% interval lies strictly inside ±max(one SUMO sample standard deviation, 1% of the absolute SUMO mean), with the margin estimated from the observed runs. Constants that are identical in both engines are counted separately.

The Bologna "joined" scenario from the [DLR sumo-scenarios repository](https://github.com/DLR-TS/sumo-scenarios) ran with seeds 1201–1230 on each engine for 4,200 simulated seconds. All 16 network measures (including trip duration, departure delay, waiting time, time loss, arrivals and unfinished traffic) and all 11 trip duration quantiles were identical or equivalent.

| Bologna measure | SUMO | psim2 | Difference [95% interval] |
|---|---:|---:|---:|
| Mean trip duration (s) | 354.937 | 355.454 | +0.517 [−1.348, 2.382] |
| Mean departure delay (s) | 5.739 | 5.595 | −0.144 [−0.913, 0.624] |
| Completed trips | 10,757.33 | 10,755.93 | −1.40 [−14.18, 11.38] |
| 95th percentile duration (s) | 826.3 | 836.8 | +10.5 [−1.36, 22.36] |

The equivalence margin for the 95th percentile was 24.34 s. At finer resolution, 441 of 11,214 edge measures, 35 of 636 E1 loop measures and 1 of 56 time-series points were inconclusive, so check the locations and intervals that matter for your study.

On the RESCO grid4x4 network distributed with [sumo-rl](https://github.com/LucasAlegre/sumo-rl), with stochastic demand, each engine ran two batches of 30 seeds (701–730 and 901–930) for 3,600 s. All 16 network measures and 11 trip duration quantiles met the same criterion in both batches, with mean trip duration differences of −0.029 s and +0.120 s. In the first batch, after correction for multiple comparisons, speed at 1,800 s was 0.201 m/s lower and three more vehicles were halting. The second batch gave +0.009 m/s and −0.2 vehicles at the same time, and the overall time-series permutation test gave p = 0.0050 and p = 0.9882 for the two batches.

SUMO ran on one thread and psim2 on four in both comparisons. On Bologna, mean lane changes per run were 23,076.30 for SUMO and 22,990.57 for psim2. The total, left and right counts and five reason counts were identical or within their margins. Neither engine reported a collision on these seeds.

The launcher uses active-lane ordering with parallel stages by default. `--psim2.lc-color` selects protected static coloring, the native default. Coloring on the same Bologna seeds gave 22,961.83 lane changes per run and 564 inconclusive edge measures. A joint permutation test for the eight lane-change counts gave p = 0.0366 for coloring and 0.2376 for the default. On fresh seeds 1401–1430 these were 0.5982 and 0.7524. A different schedule can change individual trajectories. Use `--psim2.sumo-order` for a serial reference comparison.

An older [full-day Berlin comparison](docs/HISTORICAL_BERLIN.md) with three seeds is kept for reference.

Two deterministic checks isolate differences under fixed demand:

- 200 generated grids (7,817 trips) matched SUMO on every trip attribute by vehicle ID, in SUMO-ordered, one-thread and four-thread runs. The one-thread and four-thread files were byte-identical.
- In a baseline run of 12 SUMO 1.28.0 test suites at `eb9f650`, 2,050 of 2,507 cases matched by normalized trajectory or expected error. The matches include 52 cases that both simulators reject as expected and 256 cases without vehicle states. Two skipped cases count as mismatches. Results range from 321/323 rail cases to 160/315 traffic light cases and 14/79 opposite-direction cases.

**Known differences.** Vehicles on different edges in the same [lane-change stage](docs/SUBLANE.md) see one another’s pre-stage state. Their decisions can differ from a sequential sweep. When a vehicle's entry to an edge rounds to zero seconds, SUMO 1.28.0 can omit its later samples from edge measurements, while psim2 [keeps them](docs/MEASUREMENTS.md). Incremental loading, output order and unfinished passenger stages have [further limits](docs/SUMO_OUTPUTS.md).

## Performance

The table gives **SUMO / psim2** ratios on a shared 10-core Apple Silicon Mac with Apple Clang and `-O2`. Each cell shows the median [minimum, maximum] of four same-seed pairs. SUMO 1.28.0 ran on one thread. Each block ran SUMO, then psim2 on one, two and four threads, reversing the order on alternate seeds (42–45). The one-minute load average ranged from 6.1 to 10.2 at launch and 6.0 to 10.2 across samples. The measurements include startup, a warm conversion cache for psim2, and gzipped tripinfo and summary output. The time windows are 57,600–58,800 s for Ingolstadt21 and 0–4,200 s for Bologna, with one-second steps and stochastic driving.

| Scenario | psim2 threads | Wall time | Total CPU time | Retired instructions |
|---|---:|---:|---:|---:|
| Ingolstadt21 | 1 | 1.99 [1.77, 2.05] | 1.99 [1.77, 2.05] | 2.05 [2.04, 2.08] |
| Ingolstadt21 | 2 | 1.97 [1.74, 2.10] | 1.46 [1.31, 1.57] | 1.85 [1.83, 1.88] |
| Ingolstadt21 | 4 | 2.13 [1.88, 2.20] | 0.83 [0.72, 0.85] | 1.33 [1.33, 1.35] |
| Bologna | 1 | 2.58 [2.43, 3.70] | 2.58 [2.44, 3.65] | 2.15 [2.08, 2.20] |
| Bologna | 2 | 2.93 [2.26, 3.42] | 1.76 [1.49, 2.17] | 1.89 [1.81, 1.92] |
| Bologna | 4 | 2.89 [2.47, 3.86] | 0.91 [0.80, 1.22] | 1.41 [1.36, 1.44] |

A wall-time ratio above 1 means psim2 finished sooner. A CPU ratio below 1 means it used more total CPU time. Compared with psim2 on one thread, four threads gave a median wall-time speedup of 1.07 [1.05, 1.09] on Ingolstadt21 and 1.05 [0.94, 1.27] on Bologna. Workload and system load both matter.

### Historical timings

The absolute timings below are the published `eb9f650` baseline from a shared 10-core Apple Silicon Mac (arm64, macOS 27.2.1, Apple Clang 21, `-O2`). Each value is the median wall time of three command-line runs with seeds 42, 43 and 44. One simulator ran at a time, the order of engines rotated between seeds, and every run started with a one-minute load average below 4. Both engines used the supplied route files, a one-second step and stochastic driving, and wrote gzipped tripinfo and summary XML. Times include process startup and output; psim2 used a warm conversion cache.

| Scenario (simulated seconds) | SUMO, 1 thread | psim2, 1 thread | psim2, 2 threads | psim2, 4 threads |
|---|---:|---:|---:|---:|
| RESCO Ingolstadt21 (57,600–58,800) | 1.164 s | 0.574 s | 0.500 s | 0.481 s |
| Bologna joined (0–4,200) | 8.866 s | 3.650 s | 2.499 s | 2.255 s |

In that baseline, on one thread psim2 retired about half as many instructions as SUMO (7.42 versus 15.42 billion on Ingolstadt21, 50.06 versus 107.78 billion on Bologna) and needed less memory (peak resident size 22.2 versus 82.2 MiB, and 29.0 versus 78.2 MiB).

More threads help when enough lanes are active at the same time to offset synchronization. By default, steps with fewer than 256 running vehicles and fewer than 256 running people run serially. To run many seeds, start separate processes with their own output directories and keep the total number of workers within the available cores.

## How it works

Each time step runs as a sequence of phases separated by barriers: movement planning, junction approach registration, movement, merging, lane changes and insertion. Independent work within a phase runs in parallel, and results are merged in a fixed order. Random draws come from a counter-based hash instead of a shared stream, so the scheduling of worker threads cannot change the result.

## Testing

The commands below assume the environment from [Run a SUMO configuration](#run-a-sumo-configuration).

```sh
for tool in sumo netconvert netgenerate; do
    "$SUMO_HOME/bin/$tool" --version
done
python tests/rail_regress.py psim2/psim2
python -m unittest discover -s tests -p 'test_movement_events.py'
make -C psim2 -j4 inprocess
python -m unittest discover -s tests -p 'test_traci_vehicle.py'
python -m unittest -v tools.statcheck.test_statcheck
```

- [CI](.github/workflows/ci.yml) runs the full test suite, the client and XML comparisons, warning-free builds with `g++` and `clang++` on Ubuntu and `clang++` on macOS, a one-thread versus four-thread output comparison and ThreadSanitizer.
- For the [SUMO 1.28.0 test tree](https://github.com/eclipse-sumo/sumo/tree/v1_28_0/tests/sumo), set `PSIM2_SUMO_TESTS` to its `tests/sumo` directory and `PSIM2_SUMO_BIN` to `$SUMO_HOME/bin`. Start with `python tools/sumotest.py --expect-count 18 --derandomize basic`. The harness stores comparisons under `work/`.
- Run `python tools/randomdiff.py --count 200 --out work/random` to generate routed grids and compare every trip attribute by ID.
- For repeated runs, follow the [statcheck example](tools/statcheck/README.md). Inspect the intervals and inconclusive coordinates in the report. The exit status only indicates whether the calculation completed.

## Repository layout

```text
psim2/                    C++17 engine, TraCI server and Makefile
tools/                    SUMO launcher and checks, scene converters, comparison scripts, statcheck
tests/                    Regression tests
examples/grid3x3/         Preconverted native scene that runs without SUMO
examples/signal/          Small SUMO network with a traffic light, used in the examples above
experimental/inprocess/   In-process Python adapter
docs/                     Options, outputs, measurements, TraCI, pedestrians and lane changes
```

## Feedback

Bug reports and questions are welcome in [GitHub Issues](https://github.com/Xiaoyu-0906/psim2/issues). If psim2 behaves differently from SUMO, please attach the input files (or the converted `.psim2` scene) and the command line.

## License

psim2 is distributed under the [Eclipse Public License 2.0](LICENSE). Most simulation models are adapted from Eclipse SUMO 1.28.0 (copyright German Aerospace Center (DLR) and others). [NOTICE](NOTICE) lists the upstream sources, the BeST data attribution and the MIT terms for the sumo-rl signal-control equations. Scenario data used for validation is not included in this repository.
