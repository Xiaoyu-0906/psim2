# psim2

[![Build and test](https://github.com/Xiaoyu-0906/psim2/actions/workflows/ci.yml/badge.svg)](https://github.com/Xiaoyu-0906/psim2/actions/workflows/ci.yml)
[![License: EPL-2.0](https://img.shields.io/badge/license-EPL--2.0-blue.svg)](LICENSE)

psim2 is a multithreaded microscopic traffic simulator for road traffic, public
transport, pedestrians, and rail. It reimplements selected behavioral models
from [Eclipse SUMO 1.28.0](https://github.com/eclipse-sumo/sumo/tree/v1_28_0)
in C++17 on top of contiguous arrays and phase-parallel time steps, with only
POSIX threads and `zlib` as dependencies. Thread-count reproducibility is checked by comparing
one- and four-thread output files byte for byte.

This is a personal experiment (`v0.1-experimental`) and is not affiliated with
the Eclipse SUMO project or DLR. The `.psim2` scene format and command-line
options may still change, and parts of SUMO are not implemented yet (see
[Limitations](#limitations)).

## Building

Supported on Linux and macOS. Requirements: `make`, a C++17 compiler (`clang++`
is selected by default on macOS, `g++` on Linux; override with `CXX`), POSIX
threads, and `zlib` development headers.

```sh
make -C psim2 -j4
```

This builds `psim2/psim2`. Other Makefile targets are `psim2-tsan`
(ThreadSanitizer), `psim2-debug` (ASan + UBSan), and `clean`.

For single-process signal-control experiments, the optional
[`inprocess` target](docs/INPROCESS.md) works with the Python TraCI 1.28.0
client and sumo-rl 1.4.5. It has a single owner thread and a single active
session. The default build remains standalone.

## Quick start

`examples/grid3x3/` contains a preconverted 3×3 urban grid (113 vehicles), so
you can run psim2 without installing SUMO:

```sh
mkdir -p /tmp/grid
./psim2/psim2 examples/grid3x3/scene.psim2 --threads 4 --fcd --out /tmp/grid/
wc -l /tmp/grid/fcd.csv /tmp/grid/tripinfo.csv
```

Expected line counts: 7,244 in `fcd.csv` (7,243 vehicle states + header) and
114 in `tripinfo.csv` (113 completed trips + header).

`--out` is a filename prefix rather than a directory path, so make sure the
directory exists and keep the trailing `/`.

## Use psim2 in place of SUMO

From the repository root, install the engine, launcher and standalone converter in a local prefix. The launcher uses the Python 3.9+ standard library.

```sh
make -j4
make install PREFIX="$HOME/.local"
export SUMO_BINARY="$HOME/.local/bin/psim2-sumo"
"$SUMO_BINARY" -c examples/signal/scene.sumocfg --tripinfo-output trips.xml --fcd-output trace.xml.gz --summary-output summary.xml
```

The example runs for 120 seconds. With the included fixed demand, psim2 and SUMO 1.28.0 both produce three completed trips and 121 vehicle records across 120 FCD timesteps. Recreate the network with `python3 examples/signal/generate.py` using SUMO 1.28.0 netgenerate. The native grid example above has a separate demand file and regression baseline.

For existing TraCI scripts, keep `SUMO_BINARY` pointing to the installed launcher or the absolute path of `tools/psim2-sumo`. The following commands set up the official client in a fresh Python 3.12 environment from the repository root.

```sh
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install -r tools/requirements.txt
export SUMO_HOME="$(python -c 'from sumo import SUMO_HOME; print(SUMO_HOME)')"
export PYTHONPATH="$SUMO_HOME/tools${PYTHONPATH:+:$PYTHONPATH}"
```

The pinned wheels put `traci` and `sumolib` under `$SUMO_HOME/tools`. The following script uses the usual SUMO lookup and startup calls.

```python
import sumolib
import traci

traci.start([sumolib.checkBinary("sumo"), "-c", "examples/signal/scene.sumocfg"])
try:
    while traci.simulation.getMinExpectedNumber():
        traci.simulationStep()
    print(traci.simulation.getTime())
finally:
    traci.close()
```

- Configuration input paths are relative to the configuration file. Command-line paths are relative to the working directory. A network alone is sufficient to start a controller. A client can step beyond the configured end time and closes its own connection.
- Run `--save-configuration run.sumocfg` to save the effective inputs and output settings and exit before simulation. Use `--save-configuration.relative` to make absolute file arguments relative to the saved file. `--output-prefix 001/` inserts the prefix before each XML output basename. Create the output directory first.
- Set `PSIM2_CACHE_DIR` to choose the conversion cache. The default is `~/.cache/psim2`. SUMO mode writes the requested output files. Gzip compression follows the `.gz` filename suffix. Use `stdout` or `stderr` for a standard stream.
- GUI-only options and options that only quiet or format the console log, such as `--no-step-log` and `--duration-log.disable`, are accepted silently, as `sumo` accepts them. So is `--device.rerouting.threads`, which sets SUMO's routing parallelism without changing its results. Options that ask for a log or report psim2 does not write, such as `--verbose`, `--log` and `--duration-log.statistics`, produce a warning. `--no-warnings` suppresses these notices. Unsupported result-changing options produce an error. Use `--psim2.allow-unsupported` only if accepting those omissions is appropriate for your experiment. [Command-line option table](docs/SUMO_OPTIONS.md)
- The server accepts one local client. It supports simulation, vehicle, lane, edge, E1 induction loop, traffic light and variable subscription calls. Signal program installation supports fixed-time logic. Context subscriptions, multi-client coordination, vehicle insertion or removal, and in-process reload remain outside the supported interface. [TraCI method table](docs/TRACI.md)
- Check a configuration before running it with `tools/psim2-sumo --psim2.check -c examples/signal/scene.sumocfg`. Use `python3 tools/census.py --json examples` for a directory. See [static checks and XML outputs](docs/SUMO_OUTPUTS.md) for vehicle routes, stops, discrete lane changes, person summaries and statistics.
- Unsupported options with a nonempty SUMO 1.28.0 template default accept that value explicitly. One example is `--time-to-teleport.highways 0`. Additional inputs requesting unsupported detector, probe or timed-event output, calibrators, WAUTs or vaporizers stop with a list of omissions. Local includes at the root of an additional file are expanded before conversion.
- Use `--edgedata-output weights.xml.gz` or `--lanedata-output lanes.xml.gz` for whole-run network statistics. For intervals include `<edgeData id="cost" file="weights.xml.gz" period="300" excludeEmpty="true"/>` in an additional file. [Measurements and dynamic assignment](docs/MEASUREMENTS.md)
- Vehicle `inductionLoop` and `e1Detector` elements write E1 interval XML. Use `file="NUL"` for a TraCI-only loop. [E1 measurements](docs/MEASUREMENTS.md#vehicle-induction-loops)
- `--threads 4` selects parallel execution. SUMO mode uses active-lane layers by default. `--psim2.lc-color` selects static coloring, which can change individual lane changes. `--psim2.sumo-order` uses a single thread and SUMO processing order for reference comparisons. In the native CLI the spelling is `--sumo-order`. Use the launcher or converter for `--no-internal-links` so the network is constructed with the requested geometry.
- Summary XML omits the optional per-step wall-clock `duration` field so output bytes are reproducible. Use `--duration-log.disable` on the reference SUMO process for an attribute-by-attribute comparison. Stochastic trajectories can differ because the engines use different random generators. The demonstrated signal comparisons use fixed demand and fixed vehicle parameters.
- `tools/tracicheck.py` compares official client calls, subscriptions, thread counts and signal-control episodes. `tools/xmlcheck.py` checks all default XML attributes against SUMO and checks output bytes across psim2 thread counts. [Native diagnostic environment](docs/ENVIRONMENT.md)

The 2026-12-12 deterministic recheck on S8 covered seven networks for 60 steps (51,796 recorded values) and nine 60-step signal-control episodes (8,814 observation components and rewards). The reference-order, one-thread and four-thread runs each matched SUMO, with absolute tolerance 1e-9 for doubles. The 1-thread and 4-thread recordings were byte-identical.

The [signal program guide](docs/SUMO_OUTPUTS.md#static-signal-programs) explains TraCI zero-duration phases and how to save the states actually displayed. The unchanged upstream TraCI scripts have additional stdout, stderr and output-file expectations. The selected 24 cases include save/load, mesoscopic traffic, network state dumps and verbose logs outside the supported subset. The runner exits with status 1 for any mismatch or an empty selection. Run it against the `tests/` directory of the SUMO 1.28.0 source distribution.

## Usage

The standalone converter uses the Python 3.9+ standard library.

```sh
python3 tools/psim2scen.py net.net.xml routes.rou.xml scene.psim2 --full-net
```

Without `--full-net`, the network is trimmed to the junctions used by the
routes. Run `python3 tools/psim2scen.py --help` for additional files, time
bounds, and overrides such as `--sigma` and `--speeddev`.

Run a converted scene:

```sh
mkdir -p results
./psim2/psim2 scene.psim2 --threads 8 --seed 1 --out results/
```

Common options:

| Option | Description |
|---|---|
| `--threads N` | Number of worker threads |
| `--seed N` | Random seed |
| `--begin S`, `--end S` | Simulation start and end time in seconds |
| `--out PREFIX` | Output file prefix |
| `--fcd` | Write per-step vehicle states (`fcd.csv`, plus `personfcd.csv` if persons are present) |
| `--gzip` | Gzip-compress large per-step outputs |
| `--edits FILE` | Apply scheduled lane speed or permission edits between steps |
| `--sumo-order` | Run in SUMO's sequential processing order for step-by-step comparison |

Many SUMO flags are accepted under their original names (`--pedestrian.*`,
`--device.rerouting.*`, `--weights.*`, `--time-to-teleport`, etc.); see
[psim2/main.cpp](psim2/main.cpp) for the full list.

Default outputs are `tripinfo.csv`, `summary.csv`, `summary.txt`,
`lanechange.csv` (disable with `--no-lc-output`), and `collisions.csv`. Other
outputs (`fcd.csv`, `edgedata.csv`, `stopinfo.csv`, `personinfo.csv`, and rail
signal XML files) are written when their options or scene features are active.

An `--edits` file has one edit per line (`TIME KIND LANE VALUE`):

```text
120 LANE_SPEED A0A1_0 8.33
300 LANE_PERMISSIONS A1A0_0 passenger,bicycle
```

## Implemented features

- **Roads and junctions**: internal lanes and junctions, conflict geometry
  (`foe links` / `foe lanes`), priority, right-before-left, unregulated,
  dead-end, and zipper junctions, static and actuated traffic lights (with
  automatic loop detectors), jam/yield/wrong-lane teleports, and junction
  collision checks.
- **Driving models**: 17 SUMO car-following models (`Krauss`, `KraussOrig1`,
  `KraussPS`, `KraussX`, `SmartSK`, `Daniel1`, `PWagner2009`, `IDM`, `IDMM`,
  `EIDM`, `BKerner`, `Wiedemann`, `W99`, `ACC`, `CACC`, `Rail`, `NaSch`),
  ballistic updates, action step lengths, `LC2013` lane-changing, and indirect
  bicycle turns.
- **Public transport and parking**: bus stops (`duration`, `until`, `parking`,
  `parkingLength`), on-road and off-road `parkingArea` with reservations and
  badges, and `parkingAreaReroute` with memory and frustration.
- **Routing and scheduled edits**: pre-insertion and periodic Dijkstra
  rerouting, closing and variable-speed rerouters, and between-step lane speed
  / permission edits via `--edits` (signal program updates supported
  internally).
- **Pedestrians and intermodal**: `MSPModel_Striping` sidewalks, walking areas,
  signalized and unsignalized crossings, vehicle-pedestrian yielding,
  `personTrip` routing (walk, bus, car, bike), stop access stages, and
  container transport/tranship. Implementation notes (in Chinese):
  [docs/PEDESTRIANS.md](docs/PEDESTRIANS.md).
- **Rail**: `rail_signal` driveways (flank protection, bidirectional tracks,
  sidings, moving block), rail crossings, bidirectional reversal, `Rail`
  traction/resistance curves, `RailwayRouter`, split/join, overtaking and
  station rerouting, deadlock detection, and rail block/vehicle/deadlock XML
  outputs.

Each step runs as barrier-separated phases (`planMove` → lock-free bucketed
junction approach registration → `executeMove` → merge → parallel lane-changing
→ insertion), with 3-wave parallel pedestrian stepping and
speculative parallel rail signal updates. Random draws use a stateless
counter-based hash instead of a shared stream so results stay identical across
thread counts. Native runs retain graph coloring. The SUMO launcher orders
nearby lane changers by active-lane priority and processes independent edges
at the same stage. This reduces order-dependent differences at junctions.
Use `--psim2.sumo-order` for the serial comparison.

## Validation

Results below are local measurements on 12 December 2026, based on
`0464345` and the uncommitted compatibility changes. They cover different
inputs and stages of development. Run a preflight check and compare the
traffic measures used by your own study.

### Default behavior with stochastic demand

RESCO grid4x4 ran for 3,600 simulated seconds per seed with the original
routes, SUMO 1.28.0 on one thread and psim2 requesting four. Each sample is
one run. Each batch uses 30 seeds per engine (701–730 and 901–930) and
independent-group intervals. The table shows psim2 minus SUMO, with 95%
Welch intervals. Travel time and departure delay refer to completed trips.

| Quantity | Batch 1 | Batch 2 |
|---|---:|---:|
| Mean trip duration (s) | −0.029 [−0.248, 0.189] | +0.120 [−0.100, 0.341] |
| Completed trips | +0.033 [−0.416, 0.482] | 0 [−0.438, 0.438] |
| 95th percentile duration (s) | 0 [−1.298, 1.298] | +0.900 [−0.245, 2.045] |
| Vehicles still running | −0.033 [−0.482, 0.416] | 0 [−0.438, 0.438] |

For the [statcheck](tools/statcheck/README.md) equivalence decision, the
90% interval must fit inside the larger of one SUMO seed standard deviation
and 1% of the absolute SUMO mean. This is a sample-based tolerance.
All 16 network measures (including departure delay) and 11 duration
quantiles were constant and equal or met this criterion in both batches.

We also compared four state variables every 300 s, 80 edges and 80 E1
loops. The first state-series permutation test gave p = 0.0050 (4,999
permutations). At 1,800 s, mean speed was lower by 0.201 m/s and three
more vehicles were halting. Both passed a 5% within-view Benjamini–Hochberg
test. With fresh seeds those differences were +0.009 m/s and −0.2 vehicles,
and the series test gave p = 0.9882. The two batches left 164 and 184
of 2,880 edge measurements and 72 and 71 of 1,920 loop measurements
inconclusive. A network mean cannot establish local agreement.

A second network, Bologna joined, used seeds 1201–1230 and a 4,200 s
window. We reused 30 independent SUMO runs and ran S8 on four threads
for all 30 seeds. The mean duration difference was +0.517 s (95% interval
−1.348 to +2.382), mean departure delay −0.144 s (−0.913 to +0.624),
and completed trips −1.400 (−14.182 to +11.382). All 16 network metrics
and 11 trip time quantiles met the same criterion. The 95th percentile
difference was +10.5 s with an empirical tolerance of 24.34 s. Among
11,214 edge and 636 loop measures, 441 and 35 respectively remained
inconclusive. For seeds 1201, 1215 and 1230, the five output files were
byte-identical across psim2 runs with one and four threads.

### Which workloads ran

- A 600-second screen of 50 public configurations at the output-support
  milestone (S4) ran 22 in strict mode. Both simulators completed with
  arrivals in 21. Six more launched only with omissions enabled. The
  limited option and additional-element inventory accepted 43. The full
  check also inspects demand and referenced files. Nineteen cases lacked
  some inputs. S8 reproduced the full check results for all 50 configurations.
- Of 24 selected unmodified SUMO client scripts, 13 passed, including all
  eight previous passes. SUMO passed 24. Saved state, network dumps,
  mesoscopic traffic, some logs, and individual vehicle behavior still
  account for differences. See [TraCI support](docs/TRACI.md).
- In six small control networks, the optional psim2 in-process backend
  reproduced the socket observations and rewards. libsumo was faster on
  these networks. In a 180 s LuST window controlling 32 lights, median
  step-and-action latency was 141.0 ms for libsumo and 70.9 / 67.9 ms
  for psim2 with one / four threads. Setup was slower for psim2. These
  S5 timings exclude setup and use three seeds.

### Thread scaling

S7 launcher wall seconds, median over seeds 42–44, on a busy ten-core
Mac with cached conversion and gzip trip and summary outputs. The simulated
windows were 57,600–58,800 s and 0–4,200 s respectively.

| Input | SUMO 1 thread | psim2 1 | psim2 2 | psim2 4 |
|---|---:|---:|---:|---:|
| RESCO Ingolstadt21 | 1.195 | 0.599 | 0.478 | 0.527 |
| Bologna joined | 13.984 | 5.976 | 5.695 | 3.810 |

On Bologna, the psim2 CPU time rose from 5.944 to 11.932 seconds between
one and four threads. The psim2 trip and summary files were byte-identical
across these thread counts for each seed. Median arrivals differed between
engines (10,751 for SUMO, 10,766 for psim2). First-launch conversion costs,
background load and traffic mix matter. The [Berlin full-day benchmark](docs/HISTORICAL_BERLIN.md)
used an older revision and three seeds.

### SUMO 1.28 test suites

S8 matched 2,050 of 2,507 cases in a fresh run of all twelve suites.
This includes every match recorded for the earlier S1 sweep. A match
means that the expected error matched or the normalized trajectory
comparison passed. Counts of matched errors and cases with no vehicle
states are subsets of the matches. Zero vehicle states may still include
pedestrians. The five local synthetic cases are excluded.

| Suite | Matched | Cases | Matched errors | Zero vehicle states | A | B | C | D |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| action_step_length | 91 | 111 | 0 | 0 | 0 | 0 | 1 | 19 |
| basic | 18 | 18 | 1 | 0 | 0 | 0 | 0 | 0 |
| cf_model | 241 | 275 | 1 | 1 | 5 | 20 | 2 | 7 |
| devices | 224 | 231 | 19 | 40 | 2 | 3 | 0 | 2 |
| extended | 269 | 306 | 9 | 4 | 6 | 9 | 2 | 20 |
| junction_model | 78 | 86 | 0 | 1 | 0 | 4 | 0 | 4 |
| lc_model | 223 | 249 | 2 | 2 | 16 | 0 | 0 | 10 |
| opposite_direction_driving | 14 | 79 | 0 | 2 | 65 | 0 | 0 | 0 |
| pedestrian_model | 201 | 212 | 5 | 120 | 0 | 0 | 0 | 11 |
| rail | 321 | 323 | 7 | 4 | 0 | 0 | 0 | 2 |
| sublane_model | 210 | 302 | 1 | 1 | 77 | 0 | 0 | 15 |
| tls | 160 | 315 | 7 | 81 | 152 | 2 | 0 | 1 |
| Ten suites excluding rail and sublane | 1519 | 1882 | 44 | 251 | 246 | 38 | 5 | 74 |
| All twelve suites | 2050 | 2507 | 52 | 256 | 323 | 38 | 5 | 91 |

A = missing feature, B = random draws left after demand normalization,
C = test setup or comparison problem, D = observed engine, conversion or
validation discrepancy. These are diagnostic groups. Some cases exercise
multiple features. The ten-suite total includes both skipped cases, including
the 70 GB stress trace. The previous published denominator was 1,881.
`tools/sumotest.py` uses `--derandomize` and single-thread reference order
for this comparison. It checks FCD IDs, lanes, positions and speeds with
0.011 numeric tolerance. Matching these traces does not establish identical
behavior on arbitrary networks.

Separately, `python3 tools/randomdiff.py --count 200 --out work/random`
generated 200 fixed-demand grids with 7,817 trips. All SUMO trip attributes
matched in reference, one-thread and four-thread runs. Both thread settings
produced byte-identical trip XML. This test uses fixed speed factors, zero
imperfection, static signals or priority junctions, and a 450 s horizon.

The 2 rail differences (`rail/tramwayLoop/basic` at 1,863 s and `track_closed`
at 2,286 s, where `tram8` is at 51.94 m / 6.19 m/s vs SUMO's 52.47 m / 6.71
m/s) are intentional: psim2's reversal logic counts only ordinary route edges,
whereas SUMO 1.28 also counts internal lanes. Because of these two cases, the
rail run of `tools/sumotest.py` currently exits with status 1.

## Testing

Standalone checks that do not require SUMO:

```sh
python3 tests/rail_regress.py psim2/psim2

make -C psim2 psim2-tsan
mkdir -p /tmp/grid-tsan
TSAN_OPTIONS=halt_on_error=1 ./psim2/psim2-tsan examples/grid3x3/scene.psim2 --threads 4 --fcd --out /tmp/grid-tsan/
```

[CI](.github/workflows/ci.yml) runs on Ubuntu (`g++`, `clang++`) and macOS
(`clang++`): warning-free `-Wall -Wextra` build, 1- vs 4-thread SHA-256 output
check on `examples/grid3x3`, `tests/rail_regress.py`, and 4-thread TSan on
macOS.

### Running SUMO comparison scripts

To run the SUMO 1.28 comparison harnesses, install the pinned packages in a
Python 3.12 virtual environment and point to `tests/sumo` from the
[SUMO v1_28_0 source tree](https://github.com/eclipse-sumo/sumo/tree/v1_28_0/tests/sumo):

```sh
python3 -m pip install -r tools/requirements.txt
export SUMO_HOME="$(python3 -c 'from sumo import SUMO_HOME; print(SUMO_HOME)')"
export PSIM2_SUMO_BIN="$SUMO_HOME/bin"
export PSIM2_SUMO_TESTS=/path/to/sumo/tests/sumo

python3 tools/sumotest.py --expect-count 323 --derandomize rail
bash tools/cityregress.sh
bash tools/railbench.sh
```

- `cityregress.sh` checks generated networks, buses, edge statistics, SUMO's
  zipper and bicycle cases (two known bicycle diffs are checked against stored
  baseline reports), and a scheduled `--edits` case against TraCI (requires
  local loopback access). Set `PSIM2_BEST_DIR` to include five Berlin cut-outs,
  and `PSIM2_CITY_DIR` / `PSIM2_WORK` to override scratch paths.
- `railbench.sh` benchmarks a multithreaded rail grid against SUMO. It locates
  SUMO via `SUMO_HOME` or `$PYTHON`'s `sumo` package, with `PSIM2_SUMO_BIN` as
  an override.
- To rerun BeST Berlin Mitte, set `PSIM2_BEST_DIR` to the extracted BeST v2
  directory, convert the scene to `work/best/mitte.psim2`, run
  `python3 tools/bestrun.py {sumo|psim} <seed>`, and compare with
  `python3 tools/bestcompare.py --sumo 1,2,3 --psim 1,2,3`.
- `tools/fcddiff.py` diffs SUMO's `fcd.xml` against psim2's `fcd.csv` step by
  step (IDs, lanes, positions, speeds; tolerance `0.011`).

## Limitations

- The engine runs headless in batch mode or with one local TraCI client. GUI rendering is unavailable.
- No live topology editing yet: `--edits` only supports lane speed limits and
  lane permissions (plus internal signal program updates), not adding/removing
  lanes or rebuilding junctions mid-run.
- Sublane (`SL2015`) support is partial (210/302 official cases).
- Not yet implemented: opposite-direction overtaking and two-way left-turn
  lanes (TWLT), taxis (`MSDevice_Taxi`), `delay_based` and `NEMA` traffic light
  types, parking maneuvers (`--parking.maneuver`), A* and CH routers, and PLEXE
  cooperative cruise control (`CC`).

## Plans

No fixed timeline, roughly in these directions:

- Implement the remaining SUMO features (including completing SL2015 sublane
  support and the missing components listed above).
- Add live hot-editing support for modifying road network topology during a
  running simulation.
- Further optimize multi-core scaling and simulation throughput.

## Repository layout

```text
psim2/             C++17 simulation engine and Makefile
examples/grid3x3/  Preconverted 3×3 grid (113 vehicles), runs without SUMO
tests/             Railway scenes, movement, XML and control regressions
experimental/      Optional in-process Python client adapter
tools/             SUMO XML converters (psim2net.py, psim2scen.py) and comparison scripts
docs/              Compatibility, measurements, control and model notes
```

## Issues & feedback

Since this is a personal experiment, bug reports, questions, and feedback via
GitHub Issues are welcome. If you find a case where psim2 behaves differently
from SUMO, attaching the input files (or converted `.psim2` scene) and the
command line makes it much easier to reproduce.

## License

Distributed under the [Eclipse Public License 2.0](LICENSE).

Most simulation models are adapted from Eclipse SUMO 1.28.0 (Copyright German
Aerospace Center (DLR) and contributors); see [NOTICE](NOTICE) for detailed
upstream attributions. The BeST v2 Berlin scenario (DCAITI / TU Berlin,
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)) was used for
validation only and is not included in this repository.

## Statistical comparisons

For stochastic inputs, compare independent seed groups before interpreting
individual trajectory differences. Check arrivals and unfinished trips as
well as travel time and departure delay. The optional [statcheck tool](tools/statcheck/README.md)
compares traffic summaries, link measurements and detector outputs. It
reports detectable differences and practical equivalence separately. Run
`cd tools && python -m statcheck --help` with Python 3.10+ and NumPy.
