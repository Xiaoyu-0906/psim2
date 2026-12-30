# Native scenes and diagnostics

Run a native scene with `./psim2/psim2 scene.psim2 --threads 4 --seed 1 --out results/`
after creating the output directory. Use `python3 tools/psim2scen.py net.net.xml routes.rou.xml scene.psim2 --full-net`
to convert a SUMO network and routes directly. Omitting `--full-net` trims the network to the routes.
For a SUMO configuration and XML outputs use [the launcher](../README.md#run-a-sumo-configuration).

The native `--begin` and `--end` options take seconds. Use `--fcd` for per-step vehicle
and pedestrian positions and `--gzip` to compress them. Native tripinfo and summary
use CSV. The SUMO launcher uses a different lane-change schedule and XML writers.
For ordered comparisons use `--sumo-order` in the native engine or `--psim2.sumo-order`
in the launcher. See [option parsing](../psim2/options.cpp) for the complete native list.

The native reader accepts plain or gzip-compressed scenes. Both passes
use the same whitespace separators, including tabs and leading spaces.
The first pass counts vehicles for ordered draws and sizes the lane,
edge, junction and connection tables. It does not reorder the input.
Changing whitespace changes the input bytes and can invalidate a
checkpoint fingerprint, even if the simulation records are equivalent.

Use `--edits FILE` to apply lane changes in speed or permissions between steps.
Each line contains time in seconds, operation, lane ID and new value.

```text
120 LANE_SPEED A0A1_0 8.33
300 LANE_PERMISSIONS A1A0_0 passenger,bicycle
```

Use nonnegative, finite times and speeds. Use `none` for no vehicle classes
or `all` to reopen a lane to every class. Bad records fail with a file and
line number. Same-time edits keep their file order. For previews, batches of
limits or a different graph use a [network schedule](NET_UPDATES.md).
At a step boundary the engine applies pending attribute edits first.

## Measuring the parallel phases

Run a native scene at several worker counts with the same seeds.
Use a new path for the optional report on each run.

```sh
mkdir -p work
python3 tools/threadbench.py examples/grid3x3/scene.psim2 --end 120 \
    --workers 1,2,4 --seeds 1,42 --fcd --json work/grid-threads.json
```

This small example checks the measurement harness. For throughput use
a larger scene and omit `--fcd` to exclude trajectory writes. Keep 1
in the worker list. `--force-workers` disables the small-step shortcut.
`--mode ordered` compares the one-thread reference sweep to the ordered
worker implementation. `--mode reference` also enables the supported
reference draws. `--mode grouped` and `--mode grouped-reference` use
the same [lane groups](SUBLANE.md#grouped-lane-changes) at every
worker count. Use `--teleport 90` to set a 90-second timeout for
gridlock and `--timeout` to bound each benchmark process in real seconds.

`--compare PATH` runs a second compatible executable. Across builds,
worker counts and repeats, each seed must yield identical work counters
and CSV hashes. Mismatches stop the comparison. `--repeat N` repeats
the seed list. Successive trials reverse execution order. Use the same
compiled scene and output switches for speed comparisons.

The report contains the input SHA-256 digests, simulator wall seconds,
vehicle steps per second and separate end-to-end process wall and CPU
times. Speedup is the sum of one-worker simulator times divided by the
sum at the tested worker count. Efficiency divides speedup by worker
count. P50, P95 and P99 describe whole runs, so report the sample count
and avoid interpreting the largest of a few observations as a stable
tail estimate. Process CPU includes initialization and output completion.
Load from other applications can affect every timing.

### Interpreting the pool counters

Each native `pool.*` row gives the number of parallel dispatches
(`calls`), serial calls, and elapsed times in seconds. `wall` includes
both kinds. `serialWall` counts time on the submitting thread during
serial calls. `busy` counts this time once, plus each participant's
elapsed span from its first claim to its last completed work in
parallel calls. Workers publish their time before signalling completion.
`wait` is the remaining capacity, `threads × wall − busy`. It includes
workers deliberately left idle in a serial region. A participant's
elapsed span can include time descheduled by the OS.

The JSON report keeps the raw `regions` and a structured `pool` map.
In each per-worker-count total, `occupiedFraction` is the sum of busy
seconds divided by summed capacity. `serialFraction` is the share of
wall time in serial calls. A zero denominator yields `null`. With older
executables lacking `serialWall`, `pool` is `null`. Those builds could
count every worker as busy during serial calls. Compare process CPU
and one-worker speedup directly when assessing parallel efficiency.

`summary.txt` reports elapsed seconds inside the simulator. `tInsert`
includes admission, collision checks and post-insertion work. The three
components are `tAdmission`, `tInsertionCheck` and `tAfterInsertion`.
`pool.depart` counts regions preparing routes and lane choices for
fresh best-lane departures. The owner still handles capacity, random
positions, order-sensitive speed decisions and final admission in order.
The pool can stay serial when traffic is sparse.

Use at most one native schedule selector per run. The alternatives
are `--sumo-order`, `--ordered-parallel`, `--grouped-parallel`, `--lc-color`, `--lc-single`,
`--lc-levels` and `--lc-dyncolor`. Mixing selectors can otherwise
process an occupied edge twice in the same step. The engine rejects
conflicting selectors before opening any output.

`reusedInsertionChecks` and `reusedLaneChangeChecks` count steps where
the preceding collision scan was clean and only changed lanes required
another scan. This includes vacated lanes and the old and new upstream
tails. `insertionLanesChecked` and `laneChangeLanesChecked` count lane
visits. Two insertions on the same lane can share one check. Junction,
bidirectional, continuous lane-change and timed collision handling use
the full path when relevant. Compare `vehSteps` and output hashes as
well as wall time when changing worker counts.

`lcScheduleConflicts` counts pairs of edges swept in the same stage
that share an occupant. The fallback applies to the affected stage.
Other stages can proceed in parallel once the preceding stage is published.
`furtherOverflow` counts occupied lanes beyond the historical 12-lane
threshold. It is cumulative. A long tail forces serial lane changes while
present. Once clear, unrelated steps can resume parallel work, including
after a checkpoint. See `pool.lc` for actual parallel and serial calls.

## Native report clocks

`--summary-period` and `--edgedata-period` use seconds. Nonpositive
periods disable the corresponding report. A positive period must round
to at least one millisecond. Align it with the simulation step for
regular samples. Without an explicit new summary period, resuming a
checkpoint keeps the stored setting, including a disabled summary.

Collision, summary and edge interval times keep their integer spelling
at whole seconds. Fractional times use two decimal places, or three for
millisecond offsets. Trip, pedestrian and collision rows are sized to
include the complete identifier and row terminator.

## Recording trajectories

For a half-second simulation, pass `--step 0.5` to `tools/psim2scen.py`
when creating the scene or `--step-length 0.5` to `tools/psim2-sumo`.
The native engine reads its step length from the scene. Sampling the output
does not change that step length. For example, to simulate all 100 seconds
of a grid but start recording at 30 seconds, run

```sh
mkdir -p work/replay
./psim2/psim2 examples/grid3x3/scene.psim2 --end 100 --threads 4 --out work/replay/ \
    --fcd --device.fcd.begin 30 --device.fcd.period 1 --fcd-events
```

The native CSV and launcher XML writers follow SUMO 1.28's FCD clock.
An omitted origin follows the simulation's `--begin`. An explicit `-1`
anchors the period at minus one second, even for a later simulation start. The engine records a step at time `t` when `t >= begin` and either
the period is nonpositive or `(t - begin) % period == 0`, using integer
milliseconds. An off-grid request can select no frames. A resumed run uses
the current output options and the restored simulation clock. Repeat the
options on restart for the same suffix.

The native `--fcd-events` option writes `fcd-events.jsonl` under the same
output prefix. It works with or without `--fcd`. The event stream is
uncompressed and independent of FCD sampling. Each record includes `timeMs`,
`revision`, `id`, `lane`, `pos` in metres, `kind` (`teleport` or `jump`) and
`event`. Close a rendered segment on `start` or `removed`. Start a new one on
`reinserted`, even at the same time. `arrived` closes an off-network journey.
A start or removal includes a reason. The writer flushes this sidecar
before emitting each sampled frame. A streaming reader can consume complete
lines through the current frame time and retain future events for later. A checkpoint can split an event pair.
Do not infer a physical path through the time the vehicle was off the road.
Ordinary parking does not create teleport events. The original five CSV
columns and the optional sublane column stay in their usual order.

For native playback across road construction, use `--fcd-edit-events`
instead of `--fcd-events`. It retains all transfer records and adds
`event="relocated"` with `kind="network"`. A record gives the vehicle
ID, the committed revision, the edit time in milliseconds, `fromLane`,
the new `lane`, its longitudinal `pos` and the operation as `reason`.
At the first sample at or after the event, close any preceding track
before appending a new point. Several edits can occur between samples,
including a move and its inverse in one step.

Only vehicles affected by a successful geometry change receive these
markers. A changed tail can cause a break even with the same front
coordinates. Rejections, previews, identical targets and speed-only
updates produce no relocation marker. The extension keeps the CSV
layout and does not encode new road polylines. To place cars on edited
roads, use the matching map revision or read [local XY snapshots](INPROCESS.md#reading-a-vehicle-frame).
Keep `--fcd-events` with readers that only understand transfer events.

Check the native exit code before using a run. psim2 reports failures
at the final flush of native CSV, text and rail reports. Earlier
records may be present even if the last write failed.

## A streaming vehicle reader

Use native `--fcd-stdout` to send the vehicle CSV to standard output.
It replaces `--fcd` for this run. Other files, including the optional
person CSV and transfer log, still use the output prefix. For example,
this Bash pipeline records the same grid window as above and counts
the rows without creating a named pipe.

```bash
set -o pipefail
mkdir -p work/stream
./psim2/psim2 examples/grid3x3/scene.psim2 --end 100 --threads 4 --out work/stream/ \
    --fcd-stdout --device.fcd.begin 30 --device.fcd.period 1 --fcd-events |
    python3 -c 'import csv, sys; print(sum(1 for row in csv.DictReader(sys.stdin)))'
```

Reserve stdout for the CSV. Keep diagnostics on stderr. Do not combine
this mode with gzip, SUMO mode or an XML output targeting stdout. Without
buffering the engine flushes every nonempty frame. A closed reader is a
write error and the native process exits with a nonzero status. For an
external packer, write into a temporary file and rename it only after
both processes succeed.

For a slow consumer, `--fcd-buffered` adds one I/O worker and a 32 MiB
queue to plain native `--fcd` or `--fcd-stdout`. The simulation thread still
chooses the records and their order. Only formatted bytes enter the queue.
A full buffer blocks further writes. Shutdown drains pending bytes before
checking stream errors and reporting elapsed simulation wall time. The
worker is separate from the simulation threads requested by `--threads`.
A consumer may lag behind the simulation. For control feedback use
[TraCI](TRACI.md) or [the in-process interface](INPROCESS.md).

For a separate native build, set `PSIM2_BIN` to its absolute executable
path for `tests/test_runtime_edits.py` and `tools/sumotest.py`. The launcher
continues to use the engine in its own installation.

## Diagnostic variables

The native engine reads these optional environment variables. Leave them unset for reproducible production runs. Presence enables a trace even when its value is empty, except where a value is specified.

| Variable | Effect | Implementation |
|---|---|---|
| PSIM2_DEBUG_TRIPS | Writes intermodal candidate costs to stderr | trips.cpp |
| PSIM2_FCD_PRECISION | Number of fractional digits for native CSV positions and speeds (default 2) | sim.cpp |
| PSIM2_TRACE_LC_ORDER | Writes the order of sublane manoeuvre candidates | sublane.cpp |
| PSIM_TRACE_BUILD | Writes loaded vehicle IDs and intended departure times | insert.cpp |
| PSIM_TRACE_DEADLOCK | Traces deadlock resolution during movement | move.cpp |
| PSIM_TRACE_RAIL | Traces railway departures blocked by a conflicting driveway | rail.cpp |
| PSIM_TRACE_RC | Traces rail-crossing signal logic | tls.cpp |
| PSIM_TRACE_RS | Selects a rail signal by ID and disables speculative evaluation for all rail signals | rail.cpp |
| PSIM_RS_SPEC | Allows speculative evaluation even with one thread or one active signal, subject to the normal exclusions | rail.cpp |

The last two variables change the evaluation path. Ordinary runs use the default scheduling and do not enable these diagnostics.


## Signal tokens in converted scenes

The converter marks the NETVERSION record with `TLS_ESCAPES`. In these files,
signal and program identifiers, signal parameter keys and values and signal
references use percent escapes for spaces, tabs, CR, LF and percent signs.
`%00` denotes an empty field and `%2D` a literal single hyphen. An unescaped
hyphen can still denote a missing signal on a connection. Scenes without the
marker keep literal percent signs. Regenerate converted files when exchanging
them with an older engine.
