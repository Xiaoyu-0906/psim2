# psim2

[![Build and test](https://github.com/Xiaoyu-0906/psim2/actions/workflows/ci.yml/badge.svg)](https://github.com/Xiaoyu-0906/psim2/actions/workflows/ci.yml)
[![License: EPL-2.0](https://img.shields.io/badge/license-EPL--2.0-blue.svg)](LICENSE)

psim2 is a multithreaded microscopic traffic simulator written in C++17. It reimplements a subset of the [Eclipse SUMO 1.28.0](https://github.com/eclipse-sumo/sumo/tree/v1_28_0) models, runs SUMO configuration, network and route files directly, and implements part of the TraCI protocol, so the standard Python client can control it.

- **Runs SUMO scenarios.** `tools/psim2-sumo` takes a `.sumocfg` file and the usual SUMO options and writes SUMO XML output. It can take the place of `sumo` in `duaIterate.py` and in TraCI scripts that use the [supported calls](docs/TRACI.md).
- **Faster than SUMO.** In the [city scenarios measured below](#performance), psim2 finished 1.9 to 2.6 times sooner than SUMO on one thread and 2.1 to 4.1 times sooner on four. Extra threads help most on large scenarios and when cores are free.
- **Independent of the thread count.** With the same build, inputs, seed and client commands, one thread and four threads produce byte-identical output.
- **Statistical comparisons with SUMO.** The default per-vehicle sampler gives different trajectories for a given seed. Over 30 seeds per engine on Bologna and two 30-seed batches on a RESCO grid, every network-level measure was identical or within a predefined equivalence margin. The optional [ordered modes](#scheduling-and-random-draws) align selected individual decisions.

psim2 is an independent, experimental project. It is not affiliated with the Eclipse SUMO project or the German Aerospace Center (DLR), and the `.psim2` scene format and native command-line options may still change. It suits headless experiments, repeated traffic assignment and signal-control training. Use SUMO itself for its GUI, for the devices and TraCI commands psim2 lacks, or to reproduce a specific SUMO trajectory.

For [live road edits](docs/NET_UPDATES.md), use the standard TraCI lane or
edge setters, a batch plan (`--psim2.net-updates FILE`) or the in-process
adapter. `setLaneSpeeds` and `setLanePermissions` apply a group of limits
or allow-lists in one call. `setLaneRules` changes both in one revision.
Experimental
`publishNetwork` stages a replacement road graph between steps and returns
a revisioned receipt. Compatible subscriptions, detector histories and
open lane or edge intervals can continue across a publication.
A controller can request totals with
`includePhysicalDetails=False` while keeping every validation check.
Use [precompileNetwork](docs/NET_UPDATES.md#preparing-xml-while-the-simulation-runs)
to convert a proposed XML file while the original episode keeps running.
`native=True` also builds its static road network in the background.
`discardNetworkPreparation()` lets the owner abandon a preview and
its native preload without stepping or changing traffic.
For [construction with traffic](docs/NET_UPDATES.md#construction-with-traffic),
`construction=True` permits overlapping vehicles at the edit boundary.
Ordinary publications retain the strict checks.
The [live construction example](docs/NET_UPDATES.md#run-a-construction-example)
shows both policies on the same occupied road and rewinds a running session.
For a small shift of an ordinary road, [setLaneOffsets](docs/NET_UPDATES.md#translating-lanes-in-place)
moves the lane shape with its vehicles. Set the offset to zero to
restore the original coordinates. This path allows clipping and leaves
longitudinal positions and connectivity unchanged.
[setLaneShapes](docs/NET_UPDATES.md#reshaping-a-lane-between-fixed-endpoints)
can bend a flat lane between its existing endpoints and restore it
without loading a second graph.
[getVehicleFrame](docs/INPROCESS.md#reading-a-vehicle-frame) returns the
visible vehicles, positions, headings and continuity markers in one local call.
Use optional `bounds` to return only the vehicles in a local view.
`getVehicleFrameBytes` returns the same frame as an owned byte string
for clients that decode rows outside Python.
[getLaneGeometry](docs/INPROCESS.md#reading-the-live-map) returns selected
lane polylines or the current set of locally edited shapes. Match its
epoch and revision to the vehicle frame before drawing. Reading these
shapes, traffic frames and the documented view queries between preview
and commit keeps the prepared road graph.
[Native FCD](docs/ENVIRONMENT.md#recording-trajectories) supports a
recording window and a separate log of discontinuities. Use
`--fcd-edit-events` for transfers and road changes together. The optional
[streaming output](docs/ENVIRONMENT.md#a-streaming-vehicle-reader)
sends the same vehicle CSV directly to a reader.

## Build

psim2 builds on Linux and macOS. It needs Make, a C++17 compiler, POSIX threads and development headers and libraries for zlib and Expat. The Makefile uses `clang++` on macOS and `g++` elsewhere; set `CXX` to choose another compiler.

```sh
make -C psim2 -j4
```

This builds `psim2/psim2`. Other targets are `inprocess` (the shared library for the in-process Python adapter), `psim2-tsan` (ThreadSanitizer), `psim2-debug` (AddressSanitizer and UndefinedBehaviorSanitizer) and `clean`. `make install PREFIX="$HOME/.local"` installs the simulator as `bin/psim2`, the SUMO launcher as `bin/psim2-sumo` and the scene converter as `bin/psim2scen`.

## Quick start

`examples/grid3x3/` contains a preconverted 3×3 grid with 113 vehicles. It runs without SUMO or Python.
Native scene files can be plain or gzip-compressed. Keep their original
record bytes for checkpoint restarts, including whitespace.

```sh
make -C psim2 -j4
mkdir -p work/grid
./psim2/psim2 examples/grid3x3/scene.psim2 --threads 4 --fcd --out work/grid/
wc -l work/grid/fcd.csv work/grid/tripinfo.csv
```

`fcd.csv` has 7,244 lines (7,243 vehicle states and a header) and `tripinfo.csv` has 114 (113 trips and a header). `--out` is a filename prefix, so keep the trailing slash. [Checkpoints](docs/STATE.md) describes exact restarts and SUMO snapshot interchange. [Native scenes and diagnostics](docs/ENVIRONMENT.md) lists the native options and shows how to convert SUMO files to a `.psim2` scene.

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

In a baseline before checkpoint support, of 168 SUMO 1.28.0 TraCI scripts selected by [the comparison tool](tools/traci_official.py), 43 matched every expected output stream with the original driving parameters. Another 64 finished with differences, 46 exited with errors and 15 timed out. This measures complete scenarios in that selection. A supported command can still produce a different trace because of speed sampling, driver imperfection or lane-change order. The launcher retains the endpoint in port-conflict errors. Some output options and several stop and vehicle parameters remain unsupported.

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
| Roads | Internal junctions, priority and zipper merges, [type calibration](docs/ROAD_CONTROL.md#type-calibration), [WAUT schedules](docs/ROAD_CONTROL.md#time-of-day-programs), static, actuated and [delay-based signals](docs/ROAD_CONTROL.md), actuated conditions using E1 loops and single-lane E2 areas, timed vehicle collision stops, 17 implemented car-following models including Krauss, IDM, EIDM and ACC (CC is unavailable), LC2013 and [partial SL2015](docs/SUBLANE.md) |
| Other traffic | [Pedestrian striping, public transport and transfers](docs/PEDESTRIANS.md), parking, Dijkstra rerouting, rail signals, crossings, reversals and train splits and joins |
| Outputs | Native CSV, [SUMO XML and gzip](docs/SUMO_OUTPUTS.md) for trips, FCD, routes, stops, lane changes, summaries and statistics, [E1 vehicle loops and edge/lane traffic data](docs/MEASUREMENTS.md) |
| [TraCI API 22](docs/TRACI.md) | Lane and edge speed and permission changes, outgoing and upcoming link queries, vehicle control, named routes and selected variable subscriptions for simulation, trafficlight, vehicle, lane, edge and inductionloop |
| Tools | Static checks and scenario census, `duaIterate.py`, client and XML comparisons, scenario generation and seed-based statistics |

**Not supported:** E2 and E3 reports, multi-lane detection areas, flow and speed calibrators, WAUT Stretch and adaptive WAUT targets, vaporizers, taxi dispatch and other vehicle devices, A* and CH routing, parking maneuvers, random stop durations, opposite-direction overtaking, road lanes that both directions share (such as two-way left-turn lanes), NEMA signals, rerouting of walking persons, mesoscopic simulation, emissions and noise output, unrestricted topology changes, GUI rendering, multiple TraCI clients and context subscriptions. The launcher reports unsupported options, devices and additional-file elements instead of ignoring them. It prints a warning and continues when the network allows opposite-direction overtaking, when both directions share a road lane and when a rerouter would also redirect walking persons.

Use [road updates](docs/NET_UPDATES.md#release-temporary-lane-edits) to release permanent speed and permission changes before removing a temporary road. [Signal event logs](docs/SUMO_OUTPUTS.md) expose program changes even in the absence of vehicles. Native checkpoints preserve pending WAUT switches and lane restorations.

## Agreement with SUMO

### Scheduling and random draws

| Launcher mode | Execution |
|---|---|
| Default | Parallel planning, movement and staged lane changing with per-vehicle random draws. |
| `--psim2.sumo-order` | Single worker in the active-lane order used by the reference sweep. |
| `--psim2.ordered-parallel --threads 6` | Preserve order-sensitive decisions and the sequential lane-change sweep. Share independent planning, registration, movement, integration and collision tasks. |
| `--psim2.grouped-parallel --threads 6` | Experimental. Use ordered movement and group eligible lane changes by their dependencies on upstream and downstream traffic. |

Choose one schedule. Ordered movement can be useful when different
orders at a junction lead to different trajectories. Small steps can
still execute serially. For native scenes, omit the `psim2.` prefix.

The ordered worker mode splits the active-lane list into independent
movement ranges. It executes a possible withdrawal of a junction request
or a read of a live foe's motion at its position in the original sweep.
Trains, pedestrians, active rerouting, parking, continuous lane changes
and disconnection-specific timeouts retain serial movement. Other phases
can still use the pool.

For a large discrete road network, the grouped mode also looks at
occupied continuation lanes, connecting turns, upstream vehicle
tails and the range of the follower search. Roads with pending
requests at a shared junction keep their relative sweep order.
It runs unrelated lane changes together and publishes each group
in order. Group members see a snapshot until publication. Their
decisions can differ from those of a sequential lane sweep.
Use the same schedule when comparing worker counts or loading a
checkpoint. See [eligibility and fallbacks](docs/SUBLANE.md#grouped-lane-changes).

An optional mode aligns selected random draws with SUMO 1.28.0.
Run from the project root with a built engine and the SUMO Python tools.

```sh
mkdir -p work
tools/psim2-sumo -c examples/signal/scene.sumocfg --seed 42 \
    --psim2.ordered-parallel --threads 6 --psim2.reference-random \
    --fcd-output work/ordered.xml
```

`--psim2.reference-random` requires one of the ordered schedules. It
tracks type and speed-factor sampling for eligible fixed demand, random
departure lanes, positions and speeds, Krauss and KraussPS dawdling,
all-way-stop ties and selected junction conflict draws. The routing
device assignment stream is separate. Eligible fixed departures use
vehicle creation order, including route-file lookahead and due flow
members. Rerouter triggers and selected parking decisions use the
corresponding lane or global generator. With `lcContRight < 1`, a
continuation tie uses the current lane's stream. Previews use a private
copy, so an abandoned edit consumes no draws. Planning and movement
group lanes sharing one of 64 random streams. Surviving lane IDs keep their
stream after a graph replacement.

The reference mode also aligns selected car-following decisions in
KraussOrig1, KraussX, W99, Wiedemann, SmartSK, Daniel1, PWagner2009
and NaSch. BKerner uses the global stream at vehicle creation and
the current lane's stream when driving. EIDM updates its correlated
errors with global draws, so these movements keep their order even
in the worker mode. Uncovered operations can use psim2's own draws.
Reconvert the original XML for this mode. The converter can emit
`DEMANDDRAW` records that preserve the ordering of type and speed draws.
Runtime-generated flows, scaled demand, route distributions and triggered
departures can prevent reconstruction of the parsing sequence.
[Native checkpoints](docs/STATE.md) retain the generator states.

For fixed vehicle demand, schedules with ordered movement also follow SUMO 1.28's
order of vehicle-type draws. The converter records when routes are read,
including look-ahead into independent files and flow definitions that
consume a draw before any vehicle leaves. New scenes store the ordering
in `TYPEORDER` rows. The engine uses the run's seed, so a cached scene can
be used with different seeds. Native users select `--sumo-order` and
`--sumo-seed` (default 23423).

The `TYPEORDER` path requires fixed speed factors, unscaled demand, explicit vehicles
or pre-expanded fixed flows, with no person demand, triggered vehicles or
route distributions. The ordinary parallel mode and scenes without this
ordering retain the per-vehicle sampler. Reconvert XML to obtain the new
metadata. Keep the original scene for existing checkpoint fingerprints.
Use `probabilities` on `vTypeDistribution`. The previous `probs` spelling
is accepted if the SUMO attribute is absent.

For stepwise comparisons, `tools/sumotest.py --ordered-parallel N` and
`tools/sumotest.py --grouped-parallel N` force worker regions even on
small inputs. Add `--reference-random` for
the supported draws or `--check-signals` to require nonempty matching
signal transitions. Keep these separate from statistical sampling.

The stochastic comparisons measure distributions across runs. Fixed-demand comparisons also check individual vehicles. Equal seed numbers do not synchronize the two random generators, so each run counts as one sample and the two engines are compared as independent groups. [statcheck](tools/statcheck/README.md) reports psim2 minus SUMO with a Welch 95% interval. A measure counts as equivalent when its 90% interval lies strictly inside ±max(one SUMO sample standard deviation, 1% of the absolute SUMO mean), with the margin estimated from the observed runs. Constants that are identical in both engines are counted separately.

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

An older [full-day Berlin comparison](docs/HISTORICAL_BERLIN.md) with three seeds is kept for reference.

Three checks look at individual vehicles:

- 200 generated grids (7,817 trips) matched SUMO on every trip attribute by vehicle ID, in SUMO-ordered, one-thread and four-thread runs. The one-thread and four-thread files were byte-identical.
- In an earlier benchmark across 12 SUMO 1.28.0 test suites, 2,200 of 2,507 cases matched by normalized trajectory or expected error (2,050 at `eb9f650`). The matches include 57 cases that both simulators reject as expected and 262 cases without vehicle states. Two skipped cases count as mismatches. Results range from 323/323 rail cases to 232/315 traffic light cases and 14/79 opposite-direction cases.
- A test build replaces the random numbers of psim2 by those of SUMO, in SUMO's order, and leaves everything else unchanged. In 198 runs with random drivers, 37,863,365 vehicle positions were compared second by second and 137 differed, all in two runs of the SmartSK model. The runs cover Bologna, a motorway near Berlin, parts of Berlin, small networks and 15 car-following models. Ten minutes of the whole of Berlin with 27,275 vehicles, compared every ten seconds, also agreed. So the different trajectories of an ordinary run come from the random numbers and, with parallel lane changes, from the order of the lane changes. These runs used Apple silicon. On x86-64 the last digits of the two programs can be rounded differently, and a single vehicle can then decide differently when two choices are exactly equal, such as two lanes with equally fast leaders. This build is a development tool and not part of the repository.

**Known differences.** Vehicles on different edges in the same [lane-change stage](docs/SUBLANE.md) see one another’s pre-stage state. Their decisions can differ from a sequential sweep. Where SUMO overtakes on the opposite side of the road, psim2 stays behind the slower vehicle. Speeds on road lanes that both directions share can differ. When a vehicle's entry to an edge rounds to zero seconds, SUMO 1.28.0 can omit its later samples from edge measurements, while psim2 [keeps them](docs/MEASUREMENTS.md). Incremental loading, output order and unfinished passenger stages have [further limits](docs/SUMO_OUTPUTS.md).

## Performance

To [measure worker scaling](docs/ENVIRONMENT.md#measuring-the-parallel-phases)
on a native input use `python3 tools/threadbench.py SCENE --end SECONDS`.
It checks work counts and CSV content for every seed before reporting
throughput, speedup and parallel efficiency.

The timings in this section come from one shared Apple M4 Mac with 4 performance and 6 efficiency cores (macOS 27.2, Apple Clang 21, `-O2`). They include process startup and gzipped tripinfo and summary output, with a warm conversion cache for psim2. SUMO 1.28.0 ran on one thread. Both engines used one-second steps and stochastic driving.

**Idle machine.** Median wall time of seeds 42–44, with the engines in rotating order and a one-minute load average below 4 at every start:

| Scenario (simulated seconds) | SUMO, 1 thread | psim2, 1 thread | psim2, 2 threads | psim2, 4 threads |
|---|---:|---:|---:|---:|
| RESCO Ingolstadt21 (57,600–58,800) | 1.164 s | 0.574 s | 0.500 s | 0.481 s |
| Bologna joined (0–4,200) | 8.866 s | 3.650 s | 2.499 s | 2.255 s |

On one thread psim2 retired about half as many instructions as SUMO (7.42 versus 15.42 billion on Ingolstadt21, 50.06 versus 107.78 billion on Bologna) and needed less memory (peak resident size 22.2 versus 82.2 MiB, and 29.0 versus 78.2 MiB). These runs used `eb9f650`. The current version retires about 1.5% more instructions than `eb9f650` on Bologna.

**Busy machine.** SUMO wall time divided by psim2 wall time, as the median [minimum, maximum] of same-seed pairs run back to back in alternating order, while other work kept the one-minute load average between 4 and 11:

| Scenario (simulated seconds; seeds) | psim2, 1 thread | psim2, 4 threads |
|---|---:|---:|
| RESCO Ingolstadt21 (57,600–58,800; 42–45) | 1.99 [1.77, 2.05] | 2.13 [1.88, 2.20] |
| Bologna joined (0–4,200; 42–45) | 2.58 [2.43, 3.70] | 2.89 [2.47, 3.86] |
| [BeST](docs/HISTORICAL_BERLIN.md) Berlin Mitte, 7–9 a.m. (25,200–32,400; 1–3) | 1.90 [1.67, 2.46] | 4.07 [3.86, 4.84] |

Every parallel stage waits for its slowest worker. On the busy machine four threads were only 5–7% faster than one on Ingolstadt21 and Bologna, against 1.2 and 1.6 times on the idle machine. The much larger Berlin scenario still gained 1.4 to 2.3 times. [Full-day Berlin timings](docs/HISTORICAL_BERLIN.md#paired-timings) are on a separate page.

More threads help when enough lanes are active at the same time to offset synchronization. By default, steps with fewer than 256 running vehicles and fewer than 256 running people run serially. To run many seeds, start separate processes with their own output directories and keep the total number of workers within the available cores.

## How it works

Each step plans movements, registers junction approaches, moves and merges vehicles, changes lanes and admits departures. Workers join before the next phase. The default sampler uses a counter-based hash. In reference mode, a single task consumes each shared stream in the original lane order.

## Testing

The commands below assume the environment from [Run a SUMO configuration](#run-a-sumo-configuration).

```sh
for tool in sumo netconvert netgenerate; do
    "$SUMO_HOME/bin/$tool" --version
done
python tests/rail_regress.py psim2/psim2
python -m unittest discover -s tests -p 'test_movement_events.py'
python -m unittest discover -s tests -p 'test_type_draws.py'
make -C psim2 -j4 inprocess
python -m unittest discover -s tests -p 'test_vehicle_frame.py'
python -m unittest discover -s tests -p 'test_geometry_frame.py'
python -m unittest discover -s tests -p 'test_traci_vehicle.py'
make -C psim2 check-network
make -C psim2 check-inprocess
python -m unittest discover -s tests -p 'test_net*.py'
python -m unittest discover -s tests -p 'test_speed_state.py'
python -m unittest discover -s tests -p 'test_fcd_clock.py'
python -m unittest discover -s tests -p 'test_runtime_edits.py'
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
examples/live_construction.py  Live overlap, undo and checkpoint recovery in one episode
experimental/inprocess/   In-process Python adapter
docs/                     Options, outputs, measurements, TraCI, pedestrians and lane changes
```

## Feedback

Bug reports and questions are welcome in [GitHub Issues](https://github.com/Xiaoyu-0906/psim2/issues). If psim2 behaves differently from SUMO, please attach the input files (or the converted `.psim2` scene) and the command line.

## License

psim2 is distributed under the [Eclipse Public License 2.0](LICENSE). Most simulation models are adapted from Eclipse SUMO 1.28.0 (copyright German Aerospace Center (DLR) and others). [NOTICE](NOTICE) lists the upstream sources, the BeST data attribution and the MIT terms for the sumo-rl signal-control equations. Scenario data used for validation is not included in this repository.
