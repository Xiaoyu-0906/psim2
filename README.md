# psim2

[![Build and test](https://github.com/Xiaoyu-0906/psim2/actions/workflows/ci.yml/badge.svg)](https://github.com/Xiaoyu-0906/psim2/actions/workflows/ci.yml)
[![License: EPL-2.0](https://img.shields.io/badge/license-EPL--2.0-blue.svg)](LICENSE)

**psim2 is a parallel microscopic traffic simulator for SUMO scenarios.**
It reads SUMO networks, routes and configurations, and runs individual vehicles through lane changes, junctions and traffic lights. You can control an episode from Python, modify a road while vehicles are moving, or run a batch of scenarios from the command line.

[Quick start](#quick-start) · [Live road edits](#live-road-edits) · [Parallel modes](#scheduling-and-random-draws) · [Performance](#performance) · [SUMO compatibility](#scope) · [Tests](#testing) · [Changelog](CHANGELOG.md)

The [dynamic road network development plan (中文)](docs/DYNAMIC_NETWORK_PLAN.md) separates current capabilities from proposed work on live road edits, parallel routing and statistical validation against SUMO.

| Goal | Start here |
|---|---|
| Run a bundled scenario with no Python dependencies | [Native 3×3 grid](#quick-start) |
| Run a `.sumocfg` and write SUMO XML | [SUMO launcher](#run-a-sumo-configuration) |
| Control traffic and read vehicle state | [TraCI client](#control-the-simulation-from-python) or [in-process adapter](docs/INPROCESS.md) |
| Edit an occupied road and undo the change | [Runnable construction example](examples/live_construction.py) |
| Check whether additional threads help | [Worker benchmark](#performance) |

psim2 implements a [subset](#scope) of [Eclipse SUMO 1.28.0](https://github.com/eclipse-sumo/sumo/tree/v1_28_0). It is an independent, experimental project with no affiliation to Eclipse SUMO or DLR. Native scene and checkpoint formats may evolve. Use SUMO itself when you need its GUI, an unsupported model or an exact reference trajectory.

## Build

Build on Linux or macOS. On Windows, run the same commands inside a WSL2 Linux distribution. You need Make, a C++17 compiler, POSIX threads and the development files for zlib and Expat. The Makefile uses `clang++` on macOS and `g++` elsewhere. Set `CXX` to choose another compiler.

```sh
make -C psim2 -j4
```

This builds `psim2/psim2`. For an embedded client, add the `inprocess` target. The diagnostic targets are `psim2-tsan` (ThreadSanitizer) and `psim2-debug` (AddressSanitizer and UndefinedBehaviorSanitizer). Use `clean` to remove build products.

`make install PREFIX="$HOME/.local"` installs the simulator as `bin/psim2`, the SUMO launcher as `bin/psim2-sumo` and the scene converter as `bin/psim2scen`.

## Quick start

After the [build](#build), run the bundled 3×3 grid with 113 vehicles. It needs no SUMO installation or Python environment.
Native scene files can be plain or gzip-compressed. Keep the original bytes of a scene when loading a checkpoint, including whitespace.

```sh
mkdir -p work/grid
./psim2/psim2 examples/grid3x3/scene.psim2 --threads 4 --fcd --out work/grid/
wc -l work/grid/fcd.csv work/grid/tripinfo.csv
```

`fcd.csv` has 7,244 lines (7,243 vehicle states and a header) and `tripinfo.csv` has 114 (113 trips and a header). `--out` is a filename prefix, so keep the trailing slash. See [native options and conversion](docs/ENVIRONMENT.md) and [checkpoint compatibility](docs/STATE.md).

### Run a SUMO configuration

The launcher uses Python to check the inputs, convert the scenario and cache the conversion by content. The commands below create a Python 3.12 environment with the pinned SUMO 1.28.0 distribution, which provides the reference simulator, `duarouter`, the TraCI client and NumPy for comparisons. Run them from the repository root and keep the shell open for the following examples.

```sh
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install --no-cache-dir -r tools/requirements.txt
export SUMO_HOME="$(python -c 'from sumo import SUMO_HOME; print(SUMO_HOME)')"
export PSIM2_CACHE_DIR="$PWD/work/cache"
export SUMO_BINARY="$PWD/tools/psim2-sumo"
mkdir -p work
tools/psim2-sumo --psim2.check -c examples/signal/scene.sumocfg
tools/psim2-sumo -c examples/signal/scene.sumocfg --threads 4 --seed 42 \
    --tripinfo-output work/trips.xml.gz --summary-output work/summary.xml.gz
```

`--psim2.check` inspects a configuration without running it. A clean check covers only the [recognized options](docs/SUMO_OPTIONS.md) and the [input checks](docs/SUMO_OUTPUTS.md), so try a short run before a large batch. To run your own scenario, replace `examples/signal/scene.sumocfg`. Paths inside a configuration file resolve from its directory, and paths on the command line from the working directory.

## Live road edits

Run this example from the repository root after setting up the [Python environment](#run-a-sumo-configuration).

```sh
make -C psim2 -j4 inprocess
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python examples/live_construction.py
```

Two cars start on separate roads. The example first shows strict validation rejecting an overlap. It then prepares a replacement in the background, keeps driving, and commits the same change under the construction policy. Look for `construction` in the JSON output. The cars share a position but retain different IDs and slots. The example restores the original road, bends it, undoes the bend, rewinds to the overlap and continues driving.

| Change | In-process API | Batch operation |
|---|---|---|
| Speed, access or both | `setLaneSpeeds`, `setLanePermissions`, [`setLaneRules`](docs/NET_UPDATES.md#combined-lane-rules) | `limits`, `access`, `rules` |
| Restore tracked limits and access | [`restoreLaneOverrides`](docs/NET_UPDATES.md#release-temporary-lane-edits) | `restore` |
| Translate a lane or bend it between fixed endpoints | [`setLaneOffsets`](docs/NET_UPDATES.md#translating-lanes-in-place), [`setLaneShapes`](docs/NET_UPDATES.md#reshaping-a-lane-between-fixed-endpoints) | `offsets`, `reshape` |
| Replace a connected road graph under strict checks | [`publishNetwork`](docs/NET_UPDATES.md#in-process-publication) | `dryRun`, `publish` |
| Project traffic onto a replacement with temporary overlaps | [`publishNetwork(..., construction=True)`](docs/NET_UPDATES.md#construction-with-traffic) | `dryBuild`, `build` |

For scripted changes, pass [`--psim2.net-updates FILE`](docs/NET_UPDATES.md#batch-example) to the SUMO launcher. Standard lane and edge setters remain available over [TraCI](docs/TRACI.md).

**Publishing a change.** Preview on the owner thread between steps. Check the returned status and revision before committing. A preview reserves nothing. A stale revision or a failed validation leaves the live graph in place. Local shape edits keep lane length, vehicle speed and connectivity. Use a complete graph for lane merges, length changes or new turns.

**Editing while vehicles find routes.** Ordinary road trips can keep routing through [the addition or removal of a disconnected component](docs/NET_UPDATES.md#automatic-routing-and-disconnected-roads). Every surviving road and its junctions must stay unchanged. A new branch attached to an existing junction falls outside this case. Use the standard lane or edge permissions for a temporary restriction and request a reroute when needed.

**Keeping the session responsive.** [`precompileNetwork(..., native=True)`](docs/NET_UPDATES.md#preparing-xml-while-the-simulation-runs) prepares a detached road graph while the original episode advances. The owner still validates live traffic at publication. A full-network switch can pause the simulation. Read-only [view queries](docs/INPROCESS.md#reading-the-live-map) can share a preview. Use `discardNetworkPreparation()` to cancel an unused draft.

**Construction and playback.** The construction policy allows temporary vehicle overlap while retaining identity and checking displacement and route validity. Normal collision handling resumes for an affected pair after separation. Exclude these artificial contacts from collision-rate studies.

Read [`getVehicleFrame`](docs/INPROCESS.md#reading-a-vehicle-frame) or `getVehicleFrameBytes` with optional viewport bounds. Match the frame time, epoch and revision to [`getLaneGeometry`](docs/INPROCESS.md#reading-the-live-map). Interpolate only when the epoch, slot and continuous segment agree. For offline playback, [`--fcd-edit-events`](docs/ENVIRONMENT.md#recording-trajectories) records transfers and relocations alongside the original CSV. The reader also needs the corresponding road geometry.

## Route assignment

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

## Control the simulation from Python

With `SUMO_BINARY` set as above, `sumolib.checkBinary("sumo")` returns the psim2 launcher path. Unset `SUMO_BINARY` to run the same script with SUMO. psim2 accepts one client over local TCP and supports the [calls listed here](docs/TRACI.md). For ordinary road vehicles you can set and release speed, request lane changes, add and remove vehicles, change routes, manage timed stops, and inspect leaders and upcoming lights. The linked reference describes limits on parameters, vehicle types and relocation. This example runs until the last vehicle arrives.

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

Earlier runs of selected upstream TraCI scripts are [documented separately](docs/COMPARISONS.md#traci-clients).

The optional [in-process adapter](docs/INPROCESS.md) runs one session inside the Python process. The following command enables it for this example only.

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

## How it works

Each step plans movements, registers junction approaches, moves and merges vehicles, changes lanes and admits departures. Workers join before the next phase. The default sampler uses a counter-based hash. In reference mode, a single task consumes each shared stream in the original lane order.

## Performance

Measure worker scaling on the same scene, seeds and output options. This small example forces worker regions so you can check the pipeline on the bundled grid.

```sh
python3 tools/threadbench.py examples/grid3x3/scene.psim2 --end 120 \
    --workers 1,2,4 --seeds 1,42 --force-workers --fcd
```

The [benchmark](tools/threadbench.py) compares work counters and CSV hashes before reporting speedup, parallel efficiency and vehicle steps per second. Speedup uses the one-worker simulator time. Process CPU and end-to-end time are reported separately in the optional JSON output.

For throughput measurements, use a larger network and omit `--fcd` unless trajectory output is part of the workload. Leave out `--force-workers` to measure the normal small-step shortcut. By default, steps with fewer than 256 running vehicles and fewer than 256 running people run serially. See [timing fields and benchmark options](docs/ENVIRONMENT.md#measuring-the-parallel-phases).

Earlier [city benchmarks](docs/COMPARISONS.md#wall-time-and-cpu-measurements) compare psim2 to stock SUMO on the same machine. Those ratios measure different engines. Worker scaling compares a single build at different thread counts. Both depend on the scenario, system load and output volume.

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

Use `--psim2.reference-random` with an ordered or grouped schedule to reproduce selected SUMO 1.28.0 draws. Run this example with the [Python environment](#run-a-sumo-configuration) active.

```sh
mkdir -p work
tools/psim2-sumo -c examples/signal/scene.sumocfg --seed 42 \
    --psim2.ordered-parallel --threads 6 --psim2.reference-random \
    --fcd-output work/ordered.xml
```

Reconvert the original XML so the converter can retain the demand draw order. Keep the same mode and source files when [restarting](docs/STATE.md). Identical seeds alone do not guarantee identical trajectories.

<details>
<summary>Which draws and demand formats are covered?</summary>

`--psim2.reference-random` tracks type and speed-factor sampling for eligible fixed demand, random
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

</details>

**Known differences.** Vehicles on different edges in the same [lane-change stage](docs/SUBLANE.md) see one another’s pre-stage state. Their decisions can differ from a sequential sweep. Where SUMO overtakes on the opposite side of the road, psim2 stays behind the slower vehicle. Speeds on road lanes that both directions share can differ. When a vehicle's entry to an edge rounds to zero seconds, SUMO 1.28.0 can omit its later samples from edge measurements, while psim2 [keeps them](docs/MEASUREMENTS.md). Incremental loading, output order and unfinished passenger stages have [further limits](docs/SUMO_OUTPUTS.md).

Historical results for [Bologna, RESCO and individual trajectories](docs/COMPARISONS.md) include the sampling protocol and known limitations. The [Berlin study](docs/HISTORICAL_BERLIN.md) reports full-day and peak-hour measurements.

## Scope

| Area | Supported features |
|---|---|
| Inputs | Native `.psim2` scenes, `.sumocfg`, networks, routes, trips, flows, additional files and local additional-file includes |
| Roads | Internal junctions, priority and zipper merges, [type calibration](docs/ROAD_CONTROL.md#type-calibration), [WAUT schedules](docs/ROAD_CONTROL.md#time-of-day-programs), static, actuated and [delay-based signals](docs/ROAD_CONTROL.md), actuated conditions using E1 loops and single-lane E2 areas, timed vehicle collision stops, 17 implemented car-following models including Krauss, IDM, EIDM and ACC (CC is unavailable), LC2013 and [partial SL2015](docs/SUBLANE.md) |
| Other traffic | [Pedestrian striping, public transport and transfers](docs/PEDESTRIANS.md), parking, Dijkstra rerouting, rail signals, crossings, reversals and train splits and joins |
| Outputs | Native CSV, [SUMO XML and gzip](docs/SUMO_OUTPUTS.md) for trips, FCD, routes, stops, lane changes, summaries and statistics, [E1 vehicle loops and edge/lane traffic data](docs/MEASUREMENTS.md) |
| [TraCI API 22](docs/TRACI.md) | Lane and edge speed and permission changes, outgoing and upcoming link queries, vehicle control, named routes and selected variable subscriptions for simulation, trafficlight, vehicle, lane, edge and inductionloop |
| Tools | Static checks and scenario census, `duaIterate.py`, client and XML comparisons, scenario generation and seed-based statistics |

### Limits

- **Signals and devices.** E2 and E3 output reports, multi-lane detection areas, flow and speed calibrators, WAUT Stretch and adaptive WAUT targets, vaporizers, taxi dispatch and NEMA signals are unsupported.
- **Routing and movement.** Limits include A* and CH routing, parking maneuvers, random stop durations, overtaking in the opposing lane, road lanes shared by both directions and rerouting pedestrians.
- **Runtime.** The engine is headless and microscopic. It does not provide a GUI, mesoscopic simulation, emissions or noise reports, arbitrary topology changes, multiple TraCI clients or context subscriptions.

The launcher reports unsupported options, devices and additional-file elements. It warns and continues for networks with opposite-direction overtaking, lanes shared between directions and rerouters that would redirect pedestrians. Review these warnings before using results.

Use [road updates](docs/NET_UPDATES.md#release-temporary-lane-edits) to release permanent speed and permission changes before removing a temporary road. [Signal event logs](docs/SUMO_OUTPUTS.md) expose program changes even in the absence of vehicles. Native checkpoints preserve pending WAUT switches and lane restorations.

## Testing

Use the Python environment above. Build the shared library before test discovery so the embedded checks run.

```sh
make -C psim2 -j4 all inprocess
make -C psim2 check-network check-inprocess
python -m unittest discover -s tests -p 'test_*.py'
python tests/rail_regress.py psim2/psim2
(cd tools && python -m unittest -v statcheck.test_statcheck)
```

The [CI workflow](.github/workflows/ci.yml) covers GCC and Clang builds on Linux, Clang and ThreadSanitizer on macOS, thread-count comparisons, the Python client, XML readers and installed entry points.

For a targeted comparison, set the environment variable `PSIM2_SUMO_TESTS` to the path of the [SUMO 1.28.0 test directory](https://github.com/eclipse-sumo/sumo/tree/v1_28_0/tests/sumo) in a local source checkout. The following case exercises two approaches that share a downstream junction.

```sh
export PSIM2_SUMO_BIN="$SUMO_HOME/bin"
python tools/sumotest.py --expect-count 1 --derandomize \
    --grouped-parallel 6 --reference-random lc_model/bugs/ticket14587
```

On Linux x86-64, the grouped schedule matched all 275,765 vehicle states over 2,000 steps in this case with 1, 4, 6 and 8 workers. This is a fixed-demand regression. For other workloads, inspect unhandled options and compare individual outputs. [The regression tests](tests/test_ordered_workers.py) also cover moving a registration across a network change and a checkpoint restart.

Run `python tools/randomdiff.py --count 200 --out work/random` for routed grids. For repeated stochastic trials, follow [statcheck](tools/statcheck/README.md) and inspect its intervals and inconclusive measures.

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

Bug reports and questions are welcome in [GitHub Issues](https://github.com/Xiaoyu-0906/psim2/issues). For a discrepancy, include the versions, seed, worker count, command and a small input you can share publicly.

## License

psim2 is distributed under the [Eclipse Public License 2.0](LICENSE). Most simulation models are adapted from Eclipse SUMO 1.28.0 (copyright German Aerospace Center (DLR) and others). [NOTICE](NOTICE) lists the upstream sources, the BeST data attribution and the MIT terms for the sumo-rl signal-control equations. Scenario data used for validation is not included in this repository.
