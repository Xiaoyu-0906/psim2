# Lane changes and lateral motion

For a conventional lane-based network, use the default discrete LC2013
changes. The [lane-change XML output](SUMO_OUTPUTS.md) covers this mode.

| Setting | What changes |
|---|---|
| `--lanechange.duration` above zero | LC2013 moves a vehicle across the boundary over several steps. The body can occupy both lanes while the primary lane changes. |
| `--lateral-resolution` above zero | The SL2015 model uses lateral positions and several leader and follower slots across the lane. Vehicle width, lateral gaps and alignment affect each decision. |

Choose one of these alternatives. An explicit LC2013 vehicle type is
incompatible with positive lateral resolution. For lateral position traces
use FCD. Continuous and sublane maneuvers cannot be exported with
`--lanechange-output`.

Both modes track the portion of a vehicle that overlaps the next lane
and the lanes under its tail. A long vehicle can span several short edges.
If two lane changers in the same parallel stage could both move it, the
engine runs that stage serially. Other stages keep their worker schedule
and wait for publication of the preceding stage. The whole step uses
serial lane changes when the vehicle or its shadow extends across more
than 12 upstream lanes. Both paths keep the ordering within one schedule.

## Grouped lane changes

Schedules that track SUMO's active lanes put newly active lane
changers first. Vehicle insertions activate lanes in numeric order.
Incoming traffic after movement activates lanes in lane ID order.
For either source the changing lanes enter the front in reverse
order, ahead of retained lanes. Other lanes append in forward order.
Batch insertion avoids moving the retained list once per new lane.
When a replacement graph preserves an active lane, it retains that
lane's place within its class. Newly occupied lanes enter through the
ordinary activation step.

The experimental `--psim2.grouped-parallel` launcher mode keeps
ordered vehicle movement. Workers read each occupied road's upstream
tails and best continuations, including intermediate connections.
They also follow incoming lanes within the braking horizon. A vehicle
can be a candidate follower on a short approach even if its own
route ends or turns before the junction. The scheduler uses the
rearmost candidate's back and the largest lane braking distance as
an upper bound. It includes the last lane examined and the primary
lanes of partial occupants. At a fork the shortest approach sets the
reach, so a cycle cannot trigger repeated expansion of the same lane.

Two approaches can also share a junction without sharing a lane.
When a vehicle changes lane, it can move or remove registered turns
at several upcoming junctions. The scheduler collects the junctions
in the remaining drive plans on each active road. At a shared junction,
the later sweep waits for the earlier sweep to publish its changes.
This includes a priority vehicle that can block a later merge. The
list is rebuilt from the live graph each step, including after a
publication or a restart.

The scheduler visits the active roads in order and separates
neighbours, producers and readers of those lanes. A group
publishes its lane lists and messages after the workers join. Newly
active lanes and change events retain their original road order.

Grouping is available for discrete Krauss and KraussPS traffic without
stateful following variables, stochastic continuation ties or lateral
drift. Continuous changes, sublanes, rail, joining or splitting,
persons, parking areas, rerouters, active measurement devices and
junction collision checks retain the one-edge sweep. The eligibility
test does not depend on worker count. On a small scene, the submitting
thread can execute a whole group by itself. The native summary records
the number of calls that actually ran in parallel under `pool.lc`.

These checks do not establish equivalence for every possible
intersection layout or lookahead. To compare with a
sequential lane-change sweep, use `--psim2.ordered-parallel` on the
same input and check the trajectory files. Group construction has a
cost, so measure the intended workload before selecting this mode.

## Comparison with SUMO

The SUMO comparisons use a specified lane-change schedule and random
draw mode. Opposing-lane passing and road lanes shared by both directions
remain unsupported. Continuous lane changes and rounding at decision
thresholds can also give different trajectories. See the
[comparison procedure](../README.md#scheduling-and-random-draws).

An ordinary run draws other random numbers and changes lanes on several edges
at a time. At a merge, a follower on the same edge sees the leader's updated
junction registration. Other edges in the same stage see the previous
registrations until the stage completes. Check local throughput and queues
before using these modes for capacity estimates.

The main implementations are `psim2/lc.cpp` and `lc.hpp` for LC2013,
`sublane.cpp` for SL2015, `lateral.cpp` for overlapping lanes and
`leaderinfo.cpp` for lateral leader searches. They follow the corresponding
Eclipse SUMO 1.28.0 models listed in [NOTICE](../NOTICE).
