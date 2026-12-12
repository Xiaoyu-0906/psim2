# Experimental in-process TraCI

This optional target runs the psim2 engine in a single Python process. It uses
the same parser, command dispatcher, simulation and XML writers as the socket
server. The Python adapter uses the installed TraCI 1.28.0 command encoder,
domain registration and response parser. These are version-specific internal
interfaces. The ordinary executable has no dependency on Python headers.

From the source checkout, with Python 3.12 and the pinned client installed:

```sh
make -C psim2 -j4 inprocess
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 - <<'PY'
import traci
assert traci.PSIM2_INPROCESS
traci.start(["psim2-sumo", "-c", "examples/signal/scene.sumocfg", "--threads", "4"])
try:
    for _ in range(15):
        traci.simulationStep()
    print(traci.simulation.getTime(), traci.vehicle.getIDList())
finally:
    traci.close()
PY
python3 tests/test_inprocess.py
```

Use `traci==1.28.0` and `sumolib==1.28.0`. For an existing **sumo-rl 1.4.5**
script, use the same two environment variables and the usual `SUMO_HOME`. For
example, if the script is named train.py, run the following from this checkout:

```sh
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 train.py
```

Keep these environment variables local to the command. The opt-in path selects
a module named `libsumo` through TraCI's backend import hook. This module runs
psim2. `traci.isLibsumo()` returns false. Check `traci.PSIM2_INPROCESS` before a
benchmark to catch a different package earlier on the Python search path.
Keep the ordinary Python client for tests of the TCP path. Do not set
`LIBTRACI_AS_TRACI` at the same time.

## Scope

- One active headless session per process. Use a single owner thread, close
  before another start, and use independently spawned interpreters for
  parallel environments. Do not fork a process with a live simulation.
- Supply a command list as in the example. The first item is a placeholder.
  Conversion, caching and option checks use the same launcher as TCP.
  Labels, reload, GUI, remote ports, trace files and multiple clients are
  outside the supported interface. Start again to reset.
- Client methods are limited to [psim2's supported TraCI commands](TRACI.md).
  A domain appearing in the Python client does not imply engine support.
  A failed native exchange requires closing and discarding the episode.
  Close also flushes outputs. Keep a separate output directory per worker.
- The adapter still encodes TraCI messages and copies replies. Many individual
  queries can dominate small simulations. Native failures share the Python
  process. Use the socket server if process isolation is required.
- The executable and library share a worker pool policy. At step boundaries
  with fewer than 256 running vehicles and fewer than 256 running people,
  the submitting thread executes all regions in order. The thread count
  still controls chunk layout. The native option `--parallel-min-vehicles 0`
  disables this shortcut for profiling and sanitizer runs.
- Independent of this threshold, the engine runs lane-change stages
  serially for the step if one vehicle occupies two edges of the same
  stage. The engine retains every lane under a long vehicle. Spanning
  more than 12 upstream lanes still selects serial lane-change stages for
  the rest of the run. The native `furtherOverflow` diagnostic counts
  those excess lanes, which are now retained.
- For batches of small independent scenarios, start separate single-thread
  processes and limit concurrency to the available CPU and memory.
