# Changelog

## Unreleased

- Refresh cached lane choices for vehicles waiting to depart when a road reopens.
- Apply `jmIgnoreKeepClearTime` using the configured waiting-time window. Use the same window for rerouter thresholds and handle one-step expiration.
- Allow the first stage of a controlled indirect turn to proceed while respecting the next signal. Handle opposing traffic on shared bidirectional sublanes and missing sidewalks with route error handling enabled.
- Retain long-vehicle footprints and every lane crossing in a step. Release E1 and traffic measurements after a collision or teleport. Account for braking losses during ballistic stops.
- Correct the order of explicit departures across route files and the count of scaled, late-starting flows. Check empty measurement windows before opening files.
- Preserve stop metadata, route exit times, walking destinations and the final state of waiting passengers. Support per-step traffic measurements with a zero period.

- Accept zero-duration TraCI phases and reject zero-time cycles before replacing a program. Save displayed signal programs with `timedEvent type="SaveTLSProgram"`.
- Check output path conflicts and duplicate loops during preflight. Warn on short headways and missing yellow or green signal phases in SUMO mode.

- Share TraCI dispatch with an optional experimental in-process Python adapter. Propagate worker exceptions to the caller and preserve the embedding thread's scheduling policy.
- Serialize lane-change stages if one vehicle spans two simultaneously scheduled edges or the number of upstream lanes exceeds the old inline limit.
- Run small steps serially below 256 running vehicles and 256 running people. Use the native option `--parallel-min-vehicles 0` to profile the original parallel regions.

- Preserve counted vehicle bursts at equal begin and end times, resolve triggered riders on vehicle flows, and reject unsupported explicit taxi devices in strict mode.
- Add static SUMO XML checks and a directory census. Resolve local includes in additional files and reject cycles.
- Export vehicle routes, completed stops, discrete lane changes, person summaries and deterministic statistics.
- Honor default emergency braking rates and bidirectional teleport timeouts. Expand fixed triggered person and container flows and exclude calibration targets from ordinary traffic when skipping unsupported controls.
- Write vehicle E1 detector intervals, expose last-step readings and subscriptions over TraCI, and store large lists of detector definitions in the conversion cache.
- Expose static lane-change coloring through `--psim2.lc-color`. Keep the default and single-thread reference schedules available.

- Restore class-specific speed limits when a variable speed sign returns to the original limit.

- Write edgeData and laneData traffic measurements and routing weights for SUMO's duaIterate.py. Keep the native CSV diagnostic unchanged.

- Fix two crashes when loading internal junctions with `--no-internal-links`. Reject malformed internal connections early.
- Honor vehicle red/yellow crossing exceptions, the speed limit while crossing on red, class-specific edge speed restrictions and departure speed validation. Check conflicting lane-change settings, signal phases and duplicate additional definitions.
- Retain absolute departure times and start flow numbering at zero after `--begin`. Honor signal offsets relative to the start. Keep millisecond precision in FCD timestamps and formatted times when centiseconds cannot represent the step.
- Allow stops inside junctions on explicit routes and trips. Order stops with `index="fit"` and preserve a given end position at named stops.
- In SUMO mode schedule neighbouring lane changers in active-lane order. Preserve the native CSV scheduling default. Compare all three execution modes against SUMO in `tools/xmlcheck.py` and add a seeded trip differential test with vehicle reduction in `tools/randomdiff.py`.

- Read right-on-red traffic light junctions and preserve repeated declared lane indices on legacy internal edges. The lane vector retains its connection order and TraCI reports the declared index.
- Use the vehicle's route-edge speed limit for summary XML meanSpeedRelative while crossing internal lanes, following SUMO's MSVehicleControl.
- Accept explicit nonempty SUMO 1.28.0 template defaults for unsupported options, including signed zero for numeric defaults. Save configurations with rebased file paths and apply output prefixes to tripinfo, FCD and summary files.
- Stop with a list when additional files request outputs psim2 does not write (unsupported detectors, probes, timed events) or contain elements it does not apply (calibrators, WAUTs, vaporizers, includes). The converter skips these elements, so they previously had no effect and no notice.
- Close the requested XML outputs when a TraCI client breaks the framing or the connection, as `sumo` does.
- Add the vehicle type's `impatience` to the impatience of its vehicles, as SUMO's MSVehicle::getImpatience does, and read `impatience="off"`. Until now the attribute only affected pedestrians, and `off` stopped the conversion. Accept `--time-to-impatience` in the engine and the launcher.
- Accept `--device.rerouting.threads` silently. It sets SUMO's routing parallelism and does not change its results.
- Add the `psim2-sumo` launcher for SUMO configuration, network, route and additional files. Relative configuration paths, command-line overrides, additive file lists and net-only startup are supported. Multiple processes can share a content-addressed conversion cache. GUI-only and console-quieting options are accepted silently, as `sumo` accepts them.
- Add a single-client, loopback TraCI API 22 server, variable subscriptions and fixed-time signal control. Preserve additional signal programs, phase names and fixed-time transitions during conversion. Detect ports reserved on all interfaces on macOS while retaining same-port episode restarts.
- Stream SUMO tripinfo, FCD and summary XML to files, gzip files or the selected standard stream. Keep simulation time independent of wall-clock timing and preserve native grid CSV output.
- Report malformed scene records with their file, line and field or object ID. Correct elevated vehicle position interpolation and missing pedestrian stop activity labels.
- Add an install target, an original SUMO signal example, and direct comparisons using the SUMO 1.28.0 Python client and XML readers.
