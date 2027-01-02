# psim2

[![Build and test](https://github.com/Xiaoyu-0906/psim2/actions/workflows/ci.yml/badge.svg)](https://github.com/Xiaoyu-0906/psim2/actions/workflows/ci.yml)
[![License: EPL-2.0](https://img.shields.io/badge/license-EPL--2.0-blue.svg)](LICENSE)

**psim2 is a parallel C++17 traffic simulator for SUMO networks.** Run a scenario from the command line or embed the engine in a city simulation. The host supplies roads, entrances and trips. psim2 computes routes, moves individual vehicles and pedestrians, and reports where they are and what they are doing.

[**v0.3-experimental**](https://github.com/Xiaoyu-0906/psim2/releases/tag/v0.3-experimental) · [Build](#build) · [Quick start](#quick-start) · [Live road edits](#live-road-edits) · [Berlin results](#berlin-benchmarks) · [Parallel modes](#scheduling-and-random-draws) · [Compatibility](#scope) · [Tests](#testing) · [Changelog](CHANGELOG.md) · [Earlier versions](#versions-and-checkpoints)

## What changed in v0.3

- **Road edits under traffic.** Cars keep a committed turn when a later road disappears. Disconnected trips can wait and resume, including a required return to the same destination. Independent actuated lights retain their clocks across supported junction edits.
- **Routing and recovery.** [Queue or cancel route queries](docs/INPROCESS.md#city-query-queue), share eligible searches and [check local access changes](docs/NET_UPDATES.md#checking-live-permissions). A blocked pedestrian can wait on a surviving sidewalk, then continue to a bus or destination.
- **Reproducible city tests.** Prepare [Berlin BeST v2 time windows](docs/BERLIN_BEST_V2.md#berlin-replay) from an extracted dataset. The report separates fixed-network throughput, temporary restrictions and physical road removal.

**中文入口**　[柏林实测和复现](docs/BERLIN_BEST_V2.md) · [城市接入](docs/CITY_TRAFFIC.md) · [道路编辑和人车数据](docs/CITY_OPERATIONS.md) · [SUMO 对照](docs/CITY_RESULTS.md) · [开发计划](docs/DYNAMIC_NETWORK_PLAN.md#live-trial)

城建接入建议先跑[拆桥和重连示例](#live-road-edits)。`live=True` 会优先绕行，无路时保留原任务。车身所在道路被拆掉时，车辆可暂时离网，等到安全间隙再重入。`construction=True` 是单独允许重叠的选项。完整换图仍可能暂停仿真线程，频繁限行优先使用车道批量接口。

<details>
<summary>Examples and guides by task</summary>

| Goal | Start here |
|---|---|
| Run a bundled scenario with no Python dependencies | [Native 3×3 grid](#quick-start) |
| Run a `.sumocfg` and write SUMO XML | [SUMO launcher](#run-a-sumo-configuration) |
| Control traffic and read vehicle state | [TraCI client](#control-the-simulation-from-python) or [in-process adapter](docs/INPROCESS.md) |
| Cut a bridge under a moving vehicle and recover without overlap exceptions | [Host event stream](examples/occupied_bridge.py) |
| Reproduce Berlin Mitte 07:00–09:00 or Berlin 15:00–16:30 | [Window preparation](tools/bestwindow.py) and [measurement protocol](docs/BERLIN_BEST_V2.md) |
| Close a road and two pedestrian paths during a bus commute | [Walk, wait, board and resume](examples/walk_closure.py) |
| Compare strict validation with explicit overlap permission and undo | [Construction policy example](examples/live_construction.py) |
| Submit journeys from a city simulation and observe people and vehicles | [City integration guide (中文)](docs/CITY_TRAFFIC.md) and [runnable example](examples/live_city.py) |
| Map editor actions, signals, transit, lamps and transfer events to traffic data | [City operations and limits (中文)](docs/CITY_OPERATIONS.md) |
| Dispatch a train and a passenger on fixed track | [Rail example](examples/live_rail.py) |
| Check whether additional threads help | [Worker benchmark](#performance) |

</details>

psim2 implements a [subset](#scope) of [Eclipse SUMO 1.28.0](https://github.com/eclipse-sumo/sumo/tree/v1_28_0). It is an independent, experimental project with no affiliation to Eclipse SUMO or DLR. Native scene and checkpoint formats may evolve. Use SUMO itself when you need its GUI, an unsupported model or an exact reference trajectory.

## Build

Build on Linux or macOS. On Windows, run the same commands inside a WSL2 Linux distribution. You need Make, a C++17 compiler, POSIX threads and the development files for zlib and Expat. The Makefile uses `clang++` on macOS and `g++` elsewhere. Set `CXX` to choose another compiler.

Clone the release tag and build the executable. If you already have the source, start with `make` at the repository root.

```sh
git clone --branch v0.3-experimental https://github.com/Xiaoyu-0906/psim2.git
cd psim2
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

Run the [occupied bridge example](examples/occupied_bridge.py) from the repository root after setting up the [Python environment](#run-a-sumo-configuration).

```sh
make -C psim2 -j4 inprocess
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python examples/occupied_bridge.py
```

The example waits for a car to enter the bridge, cuts both paths, waits ten simulated seconds and connects a bypass. A commuter on another street walks to a stop, rides a bus and walks to the destination. Each line is JSON.

| Event | What the host should see |
|---|---|
| `on-bridge` | The car is moving on the road that will be removed. |
| `relocating`, `no-path`, `waiting` | Keep the trip and its vehicle slot. Hide the car while its pose is null. |
| `resumed` | The same car is on `bypass_0`. Start a new visual segment at that position. |
| `complete` | One displacement, one reinsertion and no outstanding construction holds. |

Choose an edit policy before publishing a network.

| Policy | Use it when |
|---|---|
| Default strict validation | An edit must be rejected if the current traffic cannot be preserved. |
| `live=True` | Occupied roads may disappear. Reroute where possible, hold disconnected trips, and check vehicle bodies and insertion gaps before reentry. |
| `live=True, roam=True` | An eligible car may take one legal circuit of at most 32 edges before waiting for a route. |
| `construction=True` | A host explicitly accepts overlapping vehicles. This separate [example](examples/live_construction.py) shows overlap, undo and rewind. |

Some changes still require pausing or redesigning the edit. A live crossing, an occupied platform, mandatory stops or active railway reservations can prevent publication. A complete graph replacement can still pause the owner thread. See the [live policy and exclusions](docs/NET_UPDATES.md#live-road-work).

| Change | In-process API | Batch operation |
|---|---|---|
| Speed, access or both | `setLaneSpeeds`, `setLanePermissions`, [`setLaneRules`](docs/NET_UPDATES.md#combined-lane-rules) | `limits`, `access`, `rules` |
| Restore tracked limits and access | [`restoreLaneOverrides`](docs/NET_UPDATES.md#release-temporary-lane-edits) | `restore` |
| Translate a lane or bend it between fixed endpoints | [`setLaneOffsets`](docs/NET_UPDATES.md#translating-lanes-in-place), [`setLaneShapes`](docs/NET_UPDATES.md#reshaping-a-lane-between-fixed-endpoints) | `offsets`, `reshape` |
| Replace a connected road graph under strict checks | [`publishNetwork`](docs/NET_UPDATES.md#in-process-publication) | `dryRun`, `publish` |
| Remove occupied roads, redirect trips or hold until a path opens | [`publishNetwork(..., live=True)`](docs/NET_UPDATES.md#live-road-work) | `dryLive`, `live` |
| Allow one legal circuit while a destination is cut off | `publishNetwork(..., live=True, roam=True)` | `dryRoam`, `roam` |
| Project traffic onto a replacement with temporary overlaps | [`publishNetwork(..., construction=True)`](docs/NET_UPDATES.md#construction-with-traffic) | `dryBuild`, `build` |

For scripted changes, pass [`--psim2.net-updates FILE`](docs/NET_UPDATES.md#batch-example) to the SUMO launcher. Standard lane and edge setters remain available over [TraCI](docs/TRACI.md).

**Publishing a change.** Preview on the owner thread between steps. Check the returned status and revision before committing. A preview reserves nothing. A stale revision or a failed validation leaves the live graph in place. Local shape edits keep lane length, vehicle speed and connectivity. Use a complete graph for lane merges, length changes or new turns.

**Editing while vehicles find routes.** Ordinary publication supports [disconnected additions and removals](docs/NET_UPDATES.md#automatic-routing-and-disconnected-roads). For occupied edits use the opt-in [live policy](docs/NET_UPDATES.md#live-road-work). It can repair a lost turn, suspend a displaced car, check a real gap for reentry and keep its original destination. It never enables the overlap policy. Query `getRoadWorkState()` for pending holds.

The [city example](examples/live_city.py) accepts vehicle trips, freight, a walk, a bus service and a passenger. It replaces a road while the episode runs. The host can cost road or bus options with `planRoutes` before dispatch. Use the binary frame for fast positions, `getMobilityDetails` for selected actors and `getMobilityFrame` for a broader snapshot. `getTransferEvents` reports even a same-step disappearance and reentry. The [rail example](examples/live_rail.py) dispatches on fixed track. Structural rail migration remains unsupported.

```sh
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 examples/live_city.py
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 examples/live_rail.py
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 examples/occupied_bridge.py
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 examples/walk_closure.py
```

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

For throughput measurements, use a larger network and omit `--fcd` unless trajectory output is part of the workload. Leave out `--force-workers` to measure the normal small-step shortcut. By default, regular movement runs serially below 256 active vehicles and 256 active people. Large arrivals, search batches and reentry work can engage the workers separately. Native `summary.txt` reports `pool.route` and `sharedDepartureSearches`. See [timing fields and benchmark options](docs/ENVIRONMENT.md#measuring-the-parallel-phases).

Earlier [city benchmarks](docs/COMPARISONS.md#wall-time-and-cpu-measurements) compare psim2 to stock SUMO on the same machine. Those ratios measure different engines. Worker scaling compares a single build at different thread counts. Both depend on the scenario, system load and output volume.

### Berlin benchmarks

These measurements used the v0.3 engine in Linux on Windows (WSL2) with a one-second simulation step, the same pre-routed car demand and bus schedules, and the same output types. The native conversion cache was warm. Wall time covers process start through exit. Speedup compares **one and six psim2 workers** for each seed.

| BeST v2 window | 1 worker | 6 workers | Speedup |
|---|---:|---:|---:|
| Berlin, 15:00–16:30, one seed | 1,958.08 s | 352.78 s | 5.55× |
| Mitte, 07:00–09:00, three seeds | 132.89–161.48 s | 44.91–52.74 s | 3.06× median |

The Berlin run loaded 250,289 vehicles and peaked at 39,061 on the road. Both thread counts produced identical trip records, per-second traffic summaries and stop records. SUMO 1.28.0 completed 211,719 trips and psim2 completed 211,629. Mean completed travel times were 740.33 s and 738.75 s. For the 209,951 trips completed by both engines, the mean absolute difference was 63.96 s. The shared machine's load and the chosen window affect timing.

**Editing an occupied street** was a separate replay with 915 active vehicles. A permission change plus the next step took 71.6 ms with six workers and index verification. Removing the road and rebuilding its two junctions took 4.41 s of background preparation, 919 ms for preview and 141 ms to commit the preview. The edit left 909 trips waiting for a route. After restoration the remaining 11 vehicles waiting for a gap reentered on the next step. All 14 construction relocations across both edits ended in reentry. The run recorded two ordinary congestion teleports and zero collisions. These individual events exclude rendering.

See [inputs, timings and repeat runs](docs/BERLIN_BEST_V2.md) and the [SUMO comparison protocol](docs/CITY_RESULTS.md). To prepare the fixed-network windows, set `PSIM2_BEST_DIR` to the extracted BeST v2 directory. The data is external. Use new output directories.

```sh
python3 tools/bestwindow.py mitte --out work/best-mitte
python3 tools/bestwindow.py berlin --out work/best-berlin
```

Both commands produce `cars.rou.xml` and `window.sumocfg`. Follow the [paired run instructions](docs/BERLIN_BEST_V2.md#berlin-replay) to compare identical windows in SUMO and psim2.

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
Ordinary routing devices can use those ranges. In a mixed scene, passenger
operations and crossing conflicts keep their order. Vehicles on ordinary
lanes can read the completed pedestrian step in parallel. Trains,
inline rerouters, separate turn weights, parking, continuous lane changes
and disconnection-specific timeouts retain serial movement. Other phases
can still use the pool. Large batches of requests can use workers even
before enough vehicles have departed to parallelize a whole step.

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

`tools/sumotest.py --stats N` screens trip means across N runs per engine.
Equal seed numbers use different driver streams. The tool uses the sample
variance within each group. Missing observations, no completed walks or
trips in either group, and fewer than two runs per group can yield
`INCONCLUSIVE`. Both `CHECK` and `INCONCLUSIVE` retain the output files.
For the city scenarios use the predeclared limits in
[the city comparison](docs/CITY_OPERATIONS.md#验证和接续).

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
- **Routing and movement.** Limits include A* and CH routing, parking maneuvers, random stop durations, overtaking in the opposing lane, road lanes shared by both directions and general pedestrian rerouter devices. [Live walk repair](docs/NET_UPDATES.md#walking-during-an-edit) requires a surviving sidewalk and preserves an absent final road by ID.
- **Runtime.** The engine is headless and microscopic. It does not provide a GUI, mesoscopic simulation, emissions or noise reports, arbitrary topology changes, multiple TraCI clients or context subscriptions.

The launcher reports unsupported options, devices and additional-file elements. It warns and continues for networks with opposite-direction overtaking, lanes shared between directions and rerouters that would redirect pedestrians. Review these warnings before using results.

Use [road updates](docs/NET_UPDATES.md#release-temporary-lane-edits) to release permanent speed and permission changes before removing a temporary road. [Signal event logs](docs/SUMO_OUTPUTS.md) expose program changes even in the absence of vehicles. Native checkpoints preserve pending WAUT switches and lane restorations.

## Testing

The v0.3 WSL build passed **418 project tests** with the in-process library enabled. A separate comparison matched **2,260 of 2,507** selected SUMO 1.28.0 cases. These include 69 expected errors and 108 cases without vehicle or person states to compare. The ordered six-worker rerouting comparison matched 229 of 231 cases. The [full breakdown and commands](docs/CITY_RESULTS.md#回归与原版案例的区别) cover the remaining differences, including sublane motion, opposing lanes and traffic lights.

Use the Python environment above. Build the shared library before test discovery so the embedded checks run.

```sh
make -C psim2 -j4 all inprocess
make -C psim2 check-network check-inprocess
python -m unittest discover -s tests -p 'test_*.py'
python tests/rail_regress.py psim2/psim2
(cd tools && python -m unittest -v statcheck.test_statcheck)
```

For paired SUMO observations run `python tests/test_city_reference.py -v`.
For a live closure and reopening run `python tests/test_live_reference.py -v`.
This checks the stock simulator and the parallel engine at the same edit
times, including a routed vehicle that has yet to enter the road.
Run `python tests/test_transfer_routing.py -v` to exercise a route update
while a vehicle is temporarily off the road after a gridlock timeout.
For a separate stochastic comparison run `python -m tools.city_compare --out work/city-runs`
with a new output path. This uses 20 SUMO runs, 20 ordinary parallel
runs with independent seeds and 20 ordered diagnostics. Use `--confirm`
and a fresh output path for 160 new independent runs per engine. See the
[comparison protocol](docs/CITY_OPERATIONS.md#验证和接续) before interpreting results.
Add `--scenario bridges` to either command to test six waves of 80
simultaneous trips between two districts connected by only two bridges.
Each workload has its own input files and seed schedule.
The [observed results](docs/CITY_RESULTS.md) include unfinished trips
and low-volume road measurements. To exercise repeated construction
and checkpoint recovery on a POSIX host, build the in-process library
and run `python3 tools/live_road_bench.py --out work/cuts.json`.
For a view-read benchmark, run `python3 tools/visibility_bench.py --out work/visibility.json`.
It checks every requested detail against the full fleet at the same step.

The [CI workflow](.github/workflows/ci.yml) covers GCC and Clang builds on Linux, Clang and ThreadSanitizer on macOS, thread-count comparisons, the Python client, XML readers and installed entry points.

For a targeted comparison, set the environment variable `PSIM2_SUMO_TESTS` to the path of the [SUMO 1.28.0 test directory](https://github.com/eclipse-sumo/sumo/tree/v1_28_0/tests/sumo) in a local source checkout. The following case exercises two approaches that share a downstream junction.

```sh
export PSIM2_SUMO_BIN="$SUMO_HOME/bin"
python tools/sumotest.py --expect-count 1 --derandomize \
    --grouped-parallel 6 --reference-random lc_model/bugs/ticket14587
```

On Linux x86-64, the grouped schedule matched all 275,765 vehicle states over 2,000 steps in this case with 1, 4, 6 and 8 workers. This is a fixed-demand regression. For other workloads, inspect unhandled options and compare individual outputs. [The regression tests](tests/test_ordered_workers.py) also cover moving a registration across a network change and a checkpoint restart.

Run `python tools/randomdiff.py --count 200 --out work/random` for routed grids. For repeated stochastic trials, follow [statcheck](tools/statcheck/README.md) and inspect its intervals and inconclusive measures.

For the city adapter, run these after the in-process build. Use new output names on each run. The first benchmark needs `netgenerate`. Each compares a single build across worker counts and reports wall and CPU time separately.

```sh
python3 -m unittest discover -s tests -v -k test_walk_edits -k test_live_access -k test_route_tree -k test_city_traffic -k test_ordered_workers
python3 -m unittest discover -s tests -v -k test_city_boundaries -k test_live_reentry -k test_transfer_routing
python3 -m unittest discover -s tests -v -k test_live_turn -k test_live_actuated -k test_bestwindow
python3 tools/city_route_bench.py --out work/queries.json --threads 1 6
python3 tools/live_access_bench.py --out work/access.json --threads 1 6
python3 tools/live_access_bench.py --out work/full.json --threads 1 6 --check full
```

## Versions and checkpoints

| Version | Source and migration |
|---|---|
| [v0.3-experimental](https://github.com/Xiaoyu-0906/psim2/releases/tag/v0.3-experimental) | Live junction edits, route recovery and waiting walks. See [release changes](CHANGELOG.md) and [native saves](docs/STATE.md). |
| [Snapshot immediately before v0.3](https://github.com/Xiaoyu-0906/psim2/tree/snapshot-before-v0.3) | Main at `9b049f0`, the same commit as v0.2. |
| [v0.2-experimental](https://github.com/Xiaoyu-0906/psim2/releases/tag/v0.2-experimental) | Live road work, parallel route batches and the optional city adapter. See the [changelog](CHANGELOG.md) and [checkpoint guide](docs/STATE.md). |
| [Snapshot immediately before v0.2](https://github.com/Xiaoyu-0906/psim2/tree/snapshot-before-v0.2) | The previous main branch at `fc0c57e`, including the updates following the first release. |
| [v0.1-experimental](https://github.com/Xiaoyu-0906/psim2/releases/tag/v0.1-experimental) | The original experimental release. |

**Upgrading from v0.2.** Rebuild the in-process library and use the Python adapter from the same checkout. Keep the original inputs, a copy of older saves, the host's entrance mappings and unsent tasks. Live road work uses native payload 16. A disconnected walking leg can require payload 17, which v0.2 cannot read. Restore the host queues after loading a checkpoint. See [checkpoint formats](docs/STATE.md).

To compare versions without disturbing the current checkout, use a separate worktree and output directory.

```sh
git fetch --tags origin
git worktree add --detach ../psim2-before-v0.3 snapshot-before-v0.3
```

## Repository layout

```text
psim2/                    C++17 engine, TraCI server and Makefile
tools/                    SUMO launcher and checks, scene converters, comparison scripts, statcheck
tests/                    Regression tests
examples/grid3x3/         Preconverted native scene that runs without SUMO
examples/signal/          Small SUMO network with a traffic light, used in the examples above
examples/live_construction.py  Live overlap, undo and checkpoint recovery in one episode
examples/live_city.py      Road planning, live demand, pedestrian and bus activity
examples/occupied_bridge.py  Cut a bridge under a car, wait for a path and resume
examples/walk_closure.py   Walk to a bus after a simultaneous road and sidewalk closure
examples/live_rail.py      Fixed-track service and passenger admission
experimental/inprocess/   In-process Python adapter
docs/                     Options, outputs, measurements, TraCI, pedestrians and lane changes
```

## Feedback

Bug reports and questions are welcome in [GitHub Issues](https://github.com/Xiaoyu-0906/psim2/issues). For a discrepancy, include the versions, seed, worker count, command and a small input you can share publicly.

## License

psim2 is distributed under the [Eclipse Public License 2.0](LICENSE). Most simulation models are adapted from Eclipse SUMO 1.28.0 (copyright German Aerospace Center (DLR) and others). [NOTICE](NOTICE) lists the upstream sources, the BeST data attribution and the MIT terms for the sumo-rl signal-control equations. Scenario data used for validation is not included in this repository.
