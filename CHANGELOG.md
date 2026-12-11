# Changelog

## Unreleased

- Read right-on-red traffic light junctions and preserve repeated declared lane indices on legacy internal edges. The lane vector retains its connection order and TraCI reports the declared index.
- Use the vehicle's route-edge speed limit for summary XML meanSpeedRelative while crossing internal lanes, following SUMO's MSVehicleControl.
- Accept explicit nonempty SUMO 1.28.0 template defaults for unsupported options, including signed zero for numeric defaults. Save configurations with rebased file paths and apply output prefixes to tripinfo, FCD and summary files.
- Stop with a list when additional files request outputs psim2 does not write (detectors, edgeData, laneData, probes, timed events) or contain elements it does not apply (calibrators, WAUTs, vaporizers, includes). The converter skips these elements, so they previously had no effect and no notice.
- Close the requested XML outputs when a TraCI client breaks the framing or the connection, as `sumo` does.
- Add the vehicle type's `impatience` to the impatience of its vehicles, as SUMO's MSVehicle::getImpatience does, and read `impatience="off"`. Until now the attribute only affected pedestrians, and `off` stopped the conversion. Accept `--time-to-impatience` in the engine and the launcher.
- Accept `--device.rerouting.threads` silently. It sets SUMO's routing parallelism and does not change its results.
- Add the `psim2-sumo` launcher for SUMO configuration, network, route and additional files. Relative configuration paths, command-line overrides, additive file lists and net-only startup are supported. Multiple processes can share a content-addressed conversion cache. GUI-only and console-quieting options are accepted silently, as `sumo` accepts them.
- Add a single-client, loopback TraCI API 22 server, variable subscriptions and fixed-time signal control. Preserve additional signal programs, phase names and fixed-time transitions during conversion. Detect ports reserved on all interfaces on macOS while retaining same-port episode restarts.
- Stream SUMO tripinfo, FCD and summary XML to files, gzip files or the selected standard stream. Keep simulation time independent of wall-clock timing and preserve native grid CSV output.
- Report malformed scene records with their file, line and field or object ID. Correct elevated vehicle position interpolation and missing pedestrian stop activity labels.
- Add an install target, an original SUMO signal example, and direct comparisons using the SUMO 1.28.0 Python client and XML readers.
