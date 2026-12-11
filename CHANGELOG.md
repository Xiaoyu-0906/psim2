# Changelog

## Unreleased

- Read right-on-red traffic light junctions and preserve repeated declared lane indices on legacy internal edges. The lane vector retains its connection order and TraCI reports the declared index.
- Use the vehicle's route-edge speed limit for summary XML meanSpeedRelative while crossing internal lanes, following SUMO's MSVehicleControl.
- Accept explicit nonempty SUMO 1.28.0 template defaults for unsupported options, including signed zero for numeric defaults. Save configurations with rebased file paths and apply output prefixes to tripinfo, FCD and summary files. Diagnose missing E1/E2, edgeData and laneData outputs when requested in additional files.

- Add the `psim2-sumo` launcher for SUMO configuration, network, route and additional files. Relative configuration paths, command-line overrides, additive file lists and net-only startup are supported. Multiple processes can share a content-addressed conversion cache. GUI-only and console-quieting options are accepted silently, as `sumo` accepts them.
- Add a single-client, loopback TraCI API 22 server, variable subscriptions and fixed-time signal control. Preserve additional signal programs, phase names and fixed-time transitions during conversion. Detect ports reserved on all interfaces on macOS while retaining same-port episode restarts.
- Stream SUMO tripinfo, FCD and summary XML to files, gzip files or the selected standard stream. Keep simulation time independent of wall-clock timing and preserve native grid CSV output.
- Report malformed scene records with their file, line and field or object ID. Correct elevated vehicle position interpolation and missing pedestrian stop activity labels.
- Add an install target, an original SUMO signal example, and direct comparisons using the SUMO 1.28.0 Python client and XML readers.
