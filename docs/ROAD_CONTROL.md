# Road signals and timed collision stops

## Time-of-day programs

A WAUT switches a controller among predefined fixed-time programs.
Save this example as `programs.add.xml` in a working directory. The
network in `examples/signal/road.net.xml` already defines program `0`.

```xml
<additional>
    <tlLogic id="B1" type="static" programID="day" offset="3">
        <phase duration="8" state="GGgrrrGGgrrr"/>
        <phase duration="2" state="yyyrrryyyrrr"/>
        <phase duration="8" state="rrrGGgrrrGGg"/>
        <phase duration="2" state="rrryyyrrryyy"/>
        <param key="GSP" value="3"/>
    </tlLogic>
    <WAUT id="clock" startProg="0" period="90">
        <wautSwitch time="13" to="day"/>
        <wautSwitch time="72" to="0"/>
    </WAUT>
    <wautJunction wautID="clock" junctionID="B1"/>
    <timedEvent type="SaveTLSSwitchStates" source="B1" dest="events.xml"/>
</additional>
```

Run the following command from the checkout, supplying the path to your
additional file. The log is written beside that file. Keep an explicit end
time to observe the lights during periods without vehicles.

```sh
tools/psim2-sumo -n examples/signal/road.net.xml -a programs.add.xml -e 195 --no-step-log
```

Declare the schedule before its bindings. A schedule can serve several
controllers. A controller can have only one schedule. Times accept seconds
or `[days:]hours:minutes:seconds`. Each event time includes `refTime`
(default zero) and wraps modulo a positive `period`. A period of zero runs
once. List events in increasing order after those operations. The initial
choice includes switches up to the start time. As in SUMO 1.28, a late
start past the final event in the first period keeps its last program.

The default procedure switches using the destination program's clock.
`to="off"` derives colors from the controlled links. With
`procedure="GSP"`, a pending change waits for the source program's
designated cycle position and enters the target at its own `GSP`
(default zero). Add `synchron="true"` to extend the first target phase
for synchronization. Align times to the step for predictable switches.
An unreachable GSP stays pending. For an event inside a step, the next
interval is measured from the step boundary and added to the precise
event time. This can shift a later switch.

TraCI and the schedule share inactive programs. Online colors suppress
scheduled activation of existing programs while the client has control.
Compatible road replacements retain the original programs and movements.
[Native snapshots](STATE.md) carry pending changes, repeat clocks and
the last [observed event](SUMO_OUTPUTS.md).

The supported subset excludes Stretch, adaptive and rail programs in a
WAUT, duplicate bindings, reordered switch times and combination with
`--tls.all-off`. The example illustrates program timing. The engine does
not add clearance phases between plans.

## Type calibration

On a single-lane road, an additional file can change a vehicle's
driving parameters when it enters the edge. This example applies to
vehicles of type `approach` entering `A1B1`. Declare both types before
the calibrator. Use the source type for selected trips in your demand.

```xml
<additional>
    <vType id="approach" carFollowModel="Krauss" speedDev="0" accel="1" decel="2"/>
    <vType id="crossing" carFollowModel="Krauss" speedDev="0" accel="2" decel="3"/>
    <calibrator id="entry" edge="A1B1" pos="0" vTypes="approach">
        <flow begin="2" end="6" type="crossing"/>
    </calibrator>
</additional>
```

The interval test uses the previous step's clock. SUMO activates
these rules at the end of a step. With one-second steps starting at
zero, the example changes entries at 3, 4, 5 and 6 seconds. Vehicles
already on the edge retain their type. The change persists after
leaving it. The rule does not insert, remove or relocate vehicles.
The source scene fixes the rules across restarts. A graph replacement
must retain the controlled road under the same ID.

Use at most one such calibrator per edge. Supply one source type,
`pos="0"` and ordered, non-overlapping intervals containing only
`begin`, `end` and `type`. Both types must use stateless Krauss with
the same class, length, width, minimum gap, fixed speed factor and
action interval. This subset excludes sublanes, continuous lane
changes, bidirectional roads, rail, local undo, type distributions,
volume and speed targets, custom frequencies and calibrator output.
Use `--psim2.check-json` to check input references and unsupported
declarations. Native `TYPECAL` records use milliseconds for the two
interval boundaries.

## Delay-based signals

Set `type="delay_based"` on an active `tlLogic`. The controller samples each
incoming lane after movements, insertions and transfers. At the start of a
simulation step the signal logic reads the previous sample. A head within
range contributes the time lost relative to its maximum allowed speed on
that lane. Vehicles newly inserted in this step add no time loss. Crossing
the detector boundary partway through a step counts the fraction inside.
A tail still in the area can keep a competing approach nonempty.

When a green phase reaches its decision point the controller considers
vehicles whose loss exceeds `minTimeloss` (default 1 second). It estimates
remaining travel time using the lane speed limit. A vehicle that could
clear the approach before the maximum green time can extend the phase.
When all competing approaches are empty the controller can check again
after one second. Set `extendMaxDur=true` to allow this empty-road extension
past the maximum duration. Explicit minimum and maximum durations and
coordination parameters still participate in switching.

- The default range is 100 m. Override it with
  `--tls.delay_based.detector-range` or the program's `detectorRange`.
  A short approach may include an unbranched upstream section back to
  another traffic light. The program can filter observations by `vTypes`.
- A lane can use its own single-lane E2 detector as described below.
  Switching into or out of a delay-based program through TraCI and
  writing E2 reports remain outside this implementation. Use
  `SaveTLSProgram` to inspect the phases. The parameters `file` and
  `freq` on a controller cannot request an E2 report.
- A pending graph change must preserve signal programs and detector paths.
  Moving a detector's lane can invalidate accumulated observations.
  A [native checkpoint](STATE.md) retains them. A plain SUMO snapshot
  does not provide equivalent detector history.

## Observations used by signal programs

A controller can read a single-lane `laneAreaDetector` or `e2Detector` from an
additional file. Give two of `pos`, `endPos` and `length`. Negative positions are
measured from the lane end. A vehicle is present while its front has
entered and its rear has not passed the end. `vTypes` can restrict detection.

```xml
<additional>
    <laneAreaDetector id="watch" lane="A1B1_0" endPos="-0.1" length="46" file="NUL"/>
</additional>
```

To use this interval in a delay-based signal, add
`<param key="A1B1_0" value="watch"/>` to its `tlLogic`. The detector must
be on the named incoming lane. The controller estimates remaining time
from the detector end, which may be upstream of the stop line. Other
approaches still use generated detectors.

An actuated controller can instead use the detector ID in its conditions.

| Expression | E1 loop | E2 area |
|---|---|---|
| `a:watch` | Whether the detection gap is zero | Number of vehicles present |
| `w:watch` | Continuous occupancy in seconds | Maximum waiting time of a queue leader in seconds |
| `d:watch` | Maximum next-stop arrival delay of last-step entrants | Maximum next-stop arrival delay among current vehicles |
| `z:watch` | Seconds since detection | Unsupported |

For `d:` the vehicle's next stop must have a scheduled `arrival`. The delay
can be negative. If no observed vehicle has a qualifying stop, the
expression returns SUMO's negative sentinel.
For `w:` the E2 detector considers the halting speed and duration thresholds
before identifying queue leaders. These observations serve the signal
controller only. Use `file="NUL"` for E2. The launcher still rejects a
request for an E2 output file. Multi-lane intervals, next-edge filters
and pedestrian observations are outside this subset.

## Simultaneous departures

After a successful insertion, a vehicle that is longer than its available
departure lane may still occupy a junction or an upstream lane. Later
departures in the same step check that occupancy immediately. Failed
insertions leave no such record. This affects intersection safety, so
the change applies to both native and SUMO-style runs. Comparing traffic
from different versions can reveal different speeds or subsequent routes
even with identical inputs.

## Vehicle collisions

`--collision.stoptime S` sets the stopping duration in seconds. The default
is zero and retains the previous collision path. For a positive duration,
the collision reducer creates vehicle stops after the parallel lane scan.
It uses the difference in headings, emergency braking and the available
space to choose stop positions. A vehicle already taking part in a pile-up
keeps its first collision stop.

With `--collision.action teleport` transfer happens after the stop expires.
With `warn` the vehicles resume with a short immunity to repeat contacts.
With `none` the collision scan is disabled. The timed path handles vehicle
pairs. Intermodal collision stops and the `remove` action are outside the
supported subset. Dense lateral traffic can still diverge from SUMO.

A structural replacement is rejected while a vehicle has a collision
stop. A new speed limit can still be set. Keep the stop duration when
restarting a checkpoint. Explicitly replacing an active duration fails.

## Compare with SUMO 1.28.0

Build the executable and install the pinned SUMO clients from the
[quick start](../README.md). From the checkout run

```sh
python3 tests/test_insertion_overlap.py -v
python3 tests/test_collision_stops.py -v
python3 tests/test_delay_signals.py -v
python3 tests/test_traci_links.py -v
```

The signal test compares the emitted phase program separately from
vehicle trajectories. This matters when no vehicles pass during a phase.
The link test queries both the current lane and the vehicle route through
the official client. The collision tests check vehicle motion, stop
times, arrival times and replay with a different worker count.
