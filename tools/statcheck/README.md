# Compare independent runs of SUMO and psim2

Use the [Python environment in the quick start](../../README.md#run-a-sumo-configuration)
with Python 3.12 and NumPy. The simulator itself does not import NumPy.
This example checks the file layout and comparison on a small fixed scenario.
For stochastic inference, use independent runs with random demand or driving parameters.

```sh
runs=$(mktemp -d "$PWD/work/stat.XXXXXXXX")
for engine in sumo psim2; do
    exe="$SUMO_HOME/bin/sumo"
    if [ "$engine" = psim2 ]; then exe="$SUMO_BINARY"; fi
    for seed in $(seq 1 20); do
        d="$runs/$engine/$seed"
        mkdir -p "$d"
        "$exe" -c examples/signal/scene.sumocfg --seed "$seed" --no-step-log \
            --tripinfo-output "$d/trips.xml" --summary-output "$d/summary.xml" \
            --statistic-output "$d/stat.xml"
    done
done
python -m tools.statcheck "$runs/sumo" "$runs/psim2" --out "$runs/report" \
    --every 60 --traffic-only --require-reasons --save-vectors
```

Put one run per seed directory (e.g. `runs/sumo/seed42`). Use distinct runs with the same network, demand, processing options, step length, warm-up, horizon and output schedule. Keep a manifest of the intended seeds and any failures. The program checks labels and windows but cannot verify input identity. At least 20 seeds per group are expected. Use `--min-seeds` only for pilot studies. Keep output outside both inputs and use an empty directory.

Each run needs XML or gzipped XML. See `python -m tools.statcheck --help` for custom globs.

* `trips.xml*` is tripinfo. Duration, departure delay, waiting time, time loss, route length and last arrival use finished, non-vaporized vehicles. Quantiles use zero-based sorted index floor(nq). Counts of skipped trips and the discrepancy from summary arrivals are in the report.
* `summary.xml*` needs every step. Sample running, halting, stopped and mean speed at the last step of each complete 300 s bin (`--every`). The last row provides arrivals, unfinished traffic, discards, teleports and collisions. Supply `stat.xml*` (statistic-output) to reconcile totals and include teleport causes. Use `--require-reasons` to make it mandatory.
* `edges.xml*` contains edgeData. Set `excludeEmpty="defaults"` and collect the entire window. Mean speed uses the supplied default on empty edges. Missing density is treated as zero only for zero sampled seconds. Entered counts, speed and density are separate coordinates for each edge and period.
* `e1*.xml*` contains E1 counts (`nVehContrib`) and occupancy. Meter intervals must cover the window with no gaps. Use `--traffic-only` to omit both meter views.

The independent observation is a **seed**. Equal seed numbers across engines do not imply paired samples. For each coordinate, read the psim2 minus SUMO difference, its Welch 95% interval, and the 90% interval for practical equivalence. The descriptive margin is the larger of one between-seed SUMO sample standard deviation and 1% of the absolute SUMO mean. Its value is estimated from this sample. Equivalence requires the 90% interval strictly inside the margin. A zero-variance coordinate with the same value on both sides is identical. A fixed offset is recorded directly. Statistical differences use Benjamini–Hochberg at 5% within each view. A detected difference may also be within tolerance. Report both flags. Otherwise an uncertain comparison stays inconclusive.

For each view, a separate two-sample energy test uses label-independent pooled standard deviations and 4,999 random permutations by default. A/B compares the average cross-engine distance with the within-SUMO distance. It is descriptive and unavailable at zero denominator. Failure to detect a difference does not establish equivalence. Confirm signals with fresh seeds and use deterministic inputs to investigate causes.

A successful exit means the calculation finished. Read `report.json` for group sizes, flags, top differences and global tests, and the per-view compressed CSV files for all coordinates. The optional NPZ files contain the seed vectors. Check arrival counts and unfinished traffic alongside travel times to avoid selection bias.
