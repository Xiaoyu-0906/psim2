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

## Movement order

For each direction, psim2 processes crossings, walking areas, then other
lanes. Within each group, a lane task owns its pedestrians and reads a
snapshot of peers on other lanes in that group. Transfers and registration
at crossings take effect in lane order at the group boundary. Vehicles see
the completed pedestrian step. Use `--psim2.sumo-order` for serial comparison.

## Outputs and limits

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
Boarding and transfers use `transport.cpp`, `trips.cpp` and `intermodal.cpp`.
