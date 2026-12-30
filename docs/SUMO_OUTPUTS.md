# Checking a SUMO scenario and recording results

When a simulation error occurs between completed records, psim2 marks open
XML outputs with a `partial output` comment and closes the root element.
The process still fails. Always check the exit status before treating
the file as a completed run. A failed storage device, a broken pipe or
an interrupted write can leave an incomplete record or a damaged file.
Output conflicts with source XML, including expanded additional-file
inputs, are checked before launching the writers. Use distinct paths
even if two spellings refer to the same file. Measurement definitions
that deliberately share an output continue to use one stream.

Build with `make -C psim2 -j4` in the repository root. The static checker needs
only Python and the converter files. Use the same options as for a normal run.

```sh
tools/psim2-sumo --psim2.check -c examples/signal/scene.sumocfg
tools/psim2-sumo --psim2.check-json -c examples/signal/scene.sumocfg
python3 tools/census.py --json examples
```

The checker reads configuration, network, demand and additional inputs locally.
It does not bind the TraCI port, create the scene cache, save a configuration
or simulate. Exit status 0 means that it found no static blocker. Status 1
means at least one error. The JSON report has `ok` and an array of `issues`
with severity (`level`), `category`, `name`, `source`, `message` and `count`.
The census also counts the number of configurations affected by each issue.

The checker uses the [1.28.0 option table](SUMO_OPTIONS.md) and checks XML
vocabulary including top-level demand and additional elements, vehicle type
attributes, car-following models, lane-change models, junction types, signal
types and conditional phases. It checks explicit route edges against network
edge IDs. It reports missing simulation inputs and continues with the other
files. Presentation fields such as colors can produce warnings. The checker
can flag unsupported features which the converter would omit. A clean report
cannot certify network connectivity, attributes on every nested element,
departure feasibility, auxiliary GUI files, writable output paths, runtime
performance or agreement with SUMO. Always run a short window as well.

Set `--end` to -1 for an open-ended run or to a time at or after `--begin`.
Choose at most one positive setting for `--lanechange.duration` and
`--lateral-resolution`. The alternative schedules `--psim2.lc-color`,
`--psim2.ordered-parallel`, `--psim2.grouped-parallel` and
`--psim2.sumo-order` are mutually exclusive. A negative rerouting
adaptation interval fails both preflight and startup.

An `include` directly under `additional` loads another local XML file.
Its href and detector files resolve from the declaring directory. Nested
includes are bounded to 64 files per chain. Cyclic references fail. The cache
uses expanded content. Route-file includes remain unsupported.
[Fixed-time WAUT switching](ROAD_CONTROL.md#time-of-day-programs) can use
bindings in later files. [Type calibration](ROAD_CONTROL.md#type-calibration)
can change a vehicle on entry. Other calibrators can change demand and vaporizers remove vehicles.
Ignoring them can change both volumes and travel times. A calibrator's rate
target is never added to ordinary demand by the converter. An explicit
`has.taxi.device=true` requires dispatch and fails in strict mode. Allowing
the omission runs ordinary vehicles without fulfilling taxi reservations.

## Output example

```sh
tools/psim2-sumo -c examples/signal/scene.sumocfg --threads 4 \
  --vehroute-output routes.xml.gz --vehroute-output.sorted \
  --vehroute-output.exit-times --vehroute-output.route-length \
  --tripinfo-output trips.xml --stop-output stops.xml \
  --lanechange-output changes.xml --statistic-output counts.xml
```

Use a different path for each output. The signal example has no scheduled
stops. The XML files for such event streams can be empty apart from the root.
The native executable keeps its original `--stop-output` CSV switch.

* `--device.fcd.begin` and `--device.fcd.period` sample whole frames on the
  [FCD clock](ENVIRONMENT.md#recording-trajectories). The engine still processes
  every simulation step and updates other outputs on their own clocks.
* With discrete lane changes, `--fcd-output.acceleration` adds the vehicle's
  longitudinal acceleration in m/s² to each FCD vehicle record. Continuous
  and sublane runs would also need lateral acceleration and reject this flag.
* Routes use actual departure times by default. `--vehroute-output.intended-depart`
  selects planned times. `.sorted` buffers records until close. Use the
  unsorted stream for large scenarios. `.last-route` suppresses replaced
  routes, `.write-unfinished` includes departed traffic still in the simulation
  and `.skip-ptlines` omits vehicles with a line. Prefix each suffix with
  `--vehroute-output`. Exit times follow ordinary edges, and a missing exit
  is marked `-1`. Route length follows the network route distance. Actual
  trip length can differ when vehicles take different internal lanes.
  After an early arrival, the route may include unvisited edges with
  missing exit times. Teleportation records the first exit from each edge.
  In tests with simultaneous departures of a vehicle and its triggered
  passenger, SUMO 1.28 sometimes omitted one sorted record. psim2 retains
  both. Use unsorted output to inspect completion order.
* Stop output records completed stops with their boarding and alighting counts.
  Fixed departures, scheduled stops, a rerouter, truncated trips and simple
  person rides are exercised in `tests/test_vehicle_output.py`. Detailed
  reproduction of dynamically edited stops, complex intermodal plans, blocked
  stop durations, extended color names and arbitrary input metadata is incomplete.
* Lane-change XML covers discrete changes with neighbor and secure gaps.
  The order of simultaneous changes can differ from SUMO even when all
  attributes agree. Continuous and sublane changes, start/end events and
  XY output are unsupported.
* `--person-summary-output` records per-step person counts. An explicit
  simulation end can leave people waiting. At natural exhaustion a ride
  wait is closed at the final step boundary without a timeout teleport.
  Writing unfinished routes can close active persons before the last
  periodic summary. At an early cutoff, psim2 uses elapsed walking time.
  SUMO 1.28 can report a negative duration in aggregate walk statistics.
* Each route file has an independent read position. The first departure
  beyond the current horizon has already been read. Explicit vehicles count
  towards `loaded` at read time, even when their departure is past the
  simulation end. Flow definitions advance the reader, and individual
  vehicles count as their departures become due. At a shared departure
  step, explicit vehicles keep their queue order before flow departures.
  Use `--route-steps 0` to read all files in sequence. Regenerate native
  scenes after changing the horizon or demand.
* The converter materializes demand in advance. Scaling across files,
  stochastic person flows and TraCI load notifications can differ from
  incremental reading. Simultaneous ordinary arrivals in SUMO mode are
  reported in internal vehicle order. This order can differ from SUMO
  when vehicle creation and departure order differ across files.
* `--statistic-output` includes simulated time, vehicle and person
  counts, teleports and safety counters. With trip reporting it adds trip
  aggregates. Clock and host throughput fields (`clockBegin`, `clockEnd`,
  `clockDuration`, `traciDuration`, `realTimeFactor`, `vehicleUpdatesPerSecond`
  and `personUpdatesPerSecond`) are deliberately absent for deterministic
  replay. Consumers requiring all upstream attributes should use SUMO.
  Trip statistics with complex transfers, aborted rides, late loading and
  mixed modes have limited validation.
* Output precision follows the default formats. Custom precision and
  arbitrary additional device output are unsupported. See
  [measurements](MEASUREMENTS.md) for E1, edge and lane statistics.

## Queues at junctions

For a vehicle type, `jmIgnoreKeepClearTime` controls when accumulated
waiting can relax the downstream space check. The default of `-1` keeps
the check in force. Zero disables it. A positive value applies after that
many seconds of waiting within `--waiting-time-memory` (default 100 s).
Signal permissions and car-following gaps still apply. In a fixed queue
test with a stopped vehicle just past the signal, entry occurred at 75 s
by default, 45 s with zero, and 49 s with a three-second threshold.
Shortening the memory to one second restored the 75 s entry.

## Static signal programs

A TraCI program can include a phase lasting zero seconds. Static programs
follow the first explicit successor, or the next phase in cyclic order.
Installing a negative duration, an invalid successor or a cycle consisting
only of zero-duration phases fails before replacing the active program.
This includes cycles reachable only with `setPhase`. Network XML still
uses SUMO's separate positive-duration check.

In SUMO mode the simulator warns on a headway below the step length,
green-to-red transitions without yellow on motorized approaches and used
links never assigned a passing state. Use `--no-warnings` to suppress these
diagnostics. This covers a subset of SUMO's program checks. In particular,
it does not certify the absence of simultaneous conflicting greens.

To capture the phases actually displayed, specify this in an additional file:

```xml
<additional>
    <timedEvent type="SaveTLSProgram" source="B1" dest="history.xml.gz"/>
    <timedEvent type="SaveTLSSwitchStates" source="B1" dest="switches.xml.gz"/>
</additional>
```

Omit `source` to include all controllers on a network of road signals.
`SaveTLSProgram` records one static program block per uninterrupted program ID.
Blocks from different controllers can appear in a different order than in
SUMO. Compare each controller by ID and simulated time.
Adjacent equal states merge under the first phase name. The sample is
taken once at the end of each step. A zero-time phase need never appear.
The last block is written on close. Storage grows with state changes since
the last program switch.

`SaveTLSSwitchStates` writes a `tlsStates` document. It records the first
observed state and then each change in program ID or colors, even on an
empty road. Each `tlsState` carries time, ID, program ID, phase index,
colors and the optional phase name. Changing only the phase number or
name does not emit a row. Use separate destinations for the two formats.
Rail controllers and other timed-event types remain outside this scope.
