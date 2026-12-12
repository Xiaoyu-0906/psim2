# Checking a SUMO scenario and recording results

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

An `include` directly under `additional` loads another local XML file.
Its href and detector files resolve from the declaring directory. Nested
includes are bounded to 64 files per chain. Cyclic references fail. The cache
uses expanded content. Route-file includes and conditional WAUT switching
remain unsupported. Calibrators change demand, and vaporizers remove vehicles.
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

* Routes use actual departure times by default. `--vehroute-output.intended-depart`
  selects planned times. `.sorted` buffers records until close. Use the
  unsorted stream for large scenarios. `.last-route` suppresses replaced
  routes, `.write-unfinished` includes departed traffic still in the simulation
  and `.skip-ptlines` omits vehicles with a line. Prefix each suffix with
  `--vehroute-output`. Exit times follow ordinary edges, and a missing exit
  is marked `-1`. Route length follows the network route distance. Actual
  trip length can differ when vehicles take different internal lanes.
* Stop output records completed stops with their boarding and alighting counts.
  Fixed departures, scheduled stops, a rerouter, truncated trips and simple
  person rides are exercised in `tests/test_vehicle_output.py`. Detailed
  reproduction of dynamically edited stops, complex intermodal plans, blocked
  stop durations, extended color names and arbitrary input metadata is incomplete.
* Lane-change XML covers discrete changes with neighbor and secure gaps.
  Continuous and sublane changes, start/end events and XY output are unsupported.
* `--person-summary-output` records per-step person counts. Demand is converted
  before running, which can change loaded counts relative to incremental SUMO
  loading. `--statistic-output` includes simulated time, vehicle and person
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
</additional>
```

Omit `source` to include all controllers on a network of road signals.
The file records one static program block per uninterrupted program ID.
Adjacent equal states merge under the first phase name. The sample is
taken once at the end of each step. A zero-time phase need never appear.
The last block is written on close. Storage grows with state changes since
the last program switch. Rail controllers and the other timed-event types
are outside this output's scope.
