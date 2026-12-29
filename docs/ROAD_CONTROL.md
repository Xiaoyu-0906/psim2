# Road signals and timed collision stops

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
- Only the controller's own built-in detection areas are supported.
  Arbitrary lane-area detector definitions, E2 reports and switching
  into or out of a delay-based program through TraCI are outside this
  implementation. The detector output parameters `file` and `freq` do
  not produce an E2 report. Use `SaveTLSProgram` to inspect the phases.
- A pending graph change must preserve signal programs and detector paths.
  Moving a detector's lane can invalidate accumulated observations.
  A [native checkpoint](STATE.md) retains them. A plain SUMO snapshot
  does not provide equivalent detector history.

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
