# Network statistics

The SUMO launcher writes traffic measures using the movement of both ends of each
vehicle. Edge travel time uses front time and distance. Speed and sampled seconds
include the time the back of the vehicle remains on the lane. A vehicle can
therefore contribute to more than one lane in the same step. The native
`--edgedata-period` CSV is a separate diagnostic and does not contain these
routing weights.

```sh
tools/psim2-sumo -c examples/signal/scene.sumocfg --threads 4 \
    --edgedata-output weights.xml.gz --lanedata-output lanes.xml.gz
```

The two command-line outputs skip empty rows and internal edges and span the
whole run. For repeated intervals use `-a measures.add.xml`. The file names
below resolve relative to the additional file.

```xml
<additional>
  <edgeData id="cost" file="cost.xml.gz" period="300" excludeEmpty="true" minSamples="1"/>
  <laneData id="lanes" file="lanes.xml.gz" period="60" withInternal="true"
            writeAttributes="sampledSeconds entered left waitingTime speed"/>
</additional>
```

The traffic output accepts `begin`, `end`, `period` (or `freq`), `excludeEmpty`,
`withInternal`, `edges`, `vTypes`, `speedThreshold`, `minSamples`, `maxTraveltime` and
`writeAttributes`. An interval already started can run past the measurement end.
Closing the simulation writes the last partial interval. A row with samples can
lack `traveltime` when no front has moved. `excludeEmpty="defaults"` supplies
free-flow values. Emissions, noise, per-vehicle tracking and TAZ aggregates are
unsupported. Use separate paths for different output formats.

For edge and lane measurements, `period="0"` writes one interval per step.
An explicit `trackVehicles="false"` selects the usual time-based grouping.
Tracking vehicles until exit and measuring pedestrians with E1 loops are
unsupported. Specify measurement boundaries on the simulation time grid.
A future start that never coincides with a step can produce no intervals.
An explicit end must follow the start. After a collision or a teleport
the source lane and any occupied loops release the vehicle. A step can
include multiple short lanes, each with a separate crossing offset.

## Dynamic assignment

Use an empty working directory. The official script creates numbered directories
and a fresh set of weights on every iteration. SUMO 1.28.0 supplies the Python
tools and duarouter. Only the simulator command changes.

```sh
project="$PWD"
mkdir assignment && cd assignment
SUMO_BINARY="$project/tools/psim2-sumo" \
    python3 "$SUMO_HOME/tools/assign/duaIterate.py" \
    -n "$project/examples/signal/road.net.xml" \
    -r "$project/examples/signal/demand.rou.xml" \
    -l 10 -a 30 sumo--threads 4 sumo--seed 42
```

Use a network with alternative paths for a route-choice study. The example
checks file exchange only. With random vehicle parameters a SUMO seed and
the same psim2 seed need not generate the same travel times. Compare multiple
seeds, completed journeys and vehicle delays before relying on weights from
a congested network.

Run `python3 tests/test_measurements.py` from the project root for interval
comparisons against SUMO and thread reproducibility checks.

## Vehicle induction loops

Save this additional file and pass its path with `-a` alongside the signal example.

```xml
<additional>
    <inductionLoop id="east" lane="A1B1_0" pos="-5" period="30" file="loops.xml.gz"/>
</additional>
```

The launcher accepts `e1Detector`, `freq`, vehicle type lists, negative offsets,
`length` and `friendlyPos`. A missing period writes the full run on close.
Use `NUL` for a live sensor with no output file. Relative filenames use the
additional file's directory. Overlapping vehicles remain present across
intervals. Only completed passes contribute to flow, speed and mean length.
The live ID count can therefore be positive when last-step speed is −1.
The [TraCI table](TRACI.md) lists supported queries. Person detection,
next-edge filters, E2, E3 and instant loop output are outside this implementation.
