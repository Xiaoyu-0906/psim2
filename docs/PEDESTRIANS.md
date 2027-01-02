# Pedestrians and public transport

A SUMO network supplies sidewalks, walking areas, crossings and their signal
links. Use `person` or `personFlow` with `walk`, `stop`, `ride` or `personTrip`
stages. Give a walk a sequence of edges or a named route to fix its path.
A walk with endpoints uses the pedestrian router when the stage starts.
The router accounts for direction, walking areas and signal penalties.
Check that the destination is accessible to the chosen pedestrian class.

The striping model follows Eclipse SUMO 1.28.0's `MSPModel_Striping`. A
pedestrian chooses a lateral strip using nearby obstacles, oncoming traffic
and walking speed. Vehicles check pedestrian conflicts at crossings, on
shared lanes and in walking areas. Individual walks can take different
times in the two engines. For a controlled comparison, use a fixed walking
speed and speed factor and set `--pedestrian.striping.dawdling 0`.

## Runtime city input

An [embedded city session](CITY_TRAFFIC.md) can also submit a walk,
a timed bus, a train on [fixed track](../examples/live_rail.py) and a ride
between registered stops. A rider can also supply `from` and `to` roads
with optional positions for the first and last walks. The adapter
validates both foot paths before registering the person. Platform access
uses a sidewalk or an explicit access link. Without an initial walk,
a zero-duration stop assigns a waiting position, released on boarding.
`getMobilityFrame` reports walking, waiting, riding and
transfer states. A rider is linked to the actual vehicle. Active walks and
stop bindings are preserved only on compatible corridors. A protected
walk or platform can veto a structural edit. A pedestrian may keep
walking through an unchanged crossing when an unrelated road changes.
The occupied walking-area curve, approaches and continuation must still
match. Full walking-area and rail reconstruction are outside the live
road policy. [Operational details](CITY_OPERATIONS.md) distinguish line
IDs, actual vehicles and host responsibilities.

With `--reference-random` the ordered pedestrian sweep uses the global
simulation generator for randomized intermodal costs, striping dawdling
and random lateral starts. Zero dawdling still consumes a reference draw.
Ordinary parallel runs retain the per-agent and per-query sampler.

## Movement order

For each direction, psim2 processes crossings, walking areas, then other
lanes. Within each group, a lane task owns its pedestrians and reads a
snapshot of peers on other lanes in that group. Transfers and registration
at crossings take effect in lane order at the group boundary. Vehicles see
the completed pedestrian step. Use `--psim2.sumo-order` for serial comparison.

## Outputs and limits

With the opt-in [live policy](NET_UPDATES.md#walking-during-an-edit), a
broken pedestrian itinerary can detour from a surviving sidewalk, wait
for a new path or resume a previously disconnected leg. The city frame
reports `waiting-path` separately from waiting at a transit stop. The
native checkpoint stores the held stage and its orientation. Keep the
same person ID when drawing the different stages of a commute.
For an unfinished held walk, the public route XML describes only the
connected prefix up to the current position. Read `finalDestination`
from the activity frame or restore the native checkpoint for the original goal.

* SUMO mode supports person records in trip and route XML, person positions
  in FCD, and `--person-summary-output`. See [output details](SUMO_OUTPUTS.md)
  for triggered passengers, unfinished stages and simultaneous departures.
* Native `--fcd` adds `personfcd.csv` when people are present. Walking stages
  are reported in `personinfo.csv`.
* Transfers depend on stop access, line IDs and available vehicles. Taxi
  dispatch and E1 person counts are unavailable. Check mixed crossings,
  disconnected walks and incomplete transfers against SUMO for your network.
* Rerouters act on vehicles only. A rerouter that would also redirect walking
  persons produces a warning.

The walking model and router are in `psim2/peds.cpp` and `psim2/pedrouter.cpp`.

Departures and waiting stages use the simulation's step boundaries, including
a nonzero start that falls between whole steps. A zero-duration platform wait
can finish at the same boundary. When a road is shortened, active destinations
and future starting positions must still fit. A route written in XML may omit
the walking areas and crossings between two consecutive streets. Live edits
keep this itinerary when a directed internal connection remains.

The position of a walker on an ordinary inclined sidewalk uses that lane's
spatial shape. The activity view and XML FCD read the same lane and progress.
During a parked stop, riders who cannot all leave in the first step continue
to unload on subsequent steps. [Clock and geometry checks](../tests/test_city_boundaries.py)
and [multi-passenger comparisons](../tests/test_movement_events.py) cover these cases.
Boarding and transfers use `transport.cpp`, `trips.cpp` and `intermodal.cpp`.
