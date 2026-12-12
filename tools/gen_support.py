"""Regenerate the public SUMO compatibility table from the dispatch registry."""
import argparse
from pathlib import Path
from sumo_launcher import registry

ROOT = Path(__file__).resolve().parents[1]


def options_document():
    rows = ["# SUMO 1.28.0 command-line options", "",
            "An unknown name fails. Explicit nonempty template defaults for unsupported options are accepted silently. "
            "Other unsupported values fail unless explicitly allowed with "
            "`--psim2.allow-unsupported`. GUI-only options, options that only quiet or format the console "
            "log, and `--device.rerouting.threads` are accepted silently, as `sumo` accepts them. "
            "`--meso-lane-queue` has no effect on microscopic lanes. `--mesosim` remains unsupported. Options that "
            "request a log or report psim2 does not write are accepted with a warning unless `--no-warnings` "
            "is set. Additional files that request unsupported detector, probe or timed-event output, "
            "or that contain calibrators, WAUTs or vaporizers, require "
            "`--psim2.allow-unsupported` to continue without them. "
            "See [Static checks and XML outputs](SUMO_OUTPUTS.md) for restrictions including deterministic "
            "statistics, discrete lane changes and additional file includes.", "",
            "| Option | Aliases | Type | Handling |", "|---|---|---|---|"]
    for o in dict.fromkeys(registry().values()):
        status = {"convert": "Converter", "engine": "Engine", "engine-value": "Engine", "both": "Engine and converter",
                  "launcher": "Launcher", "unsupported": "Unsupported", "quiet": "Accepted, no effect",
                  "ignore": "Accepted with warning"}[o.mode]
        rows.append(f"| `--{o.name}` | {o.aliases} | {o.kind} | {status} |")
    return "\n".join(rows) + "\n"


def traci_methods():
    methods = {}
    for filename in ("traci.cpp", "traci_domains.cpp"):
        for line in (ROOT / "psim2" / filename).read_text().splitlines():
            if "// @traci " in line:
                domains, *names = line.split("// @traci ", 1)[1].split()
                for domain in domains.split(","):
                    methods.setdefault(domain, set()).update(names)
    return methods


def traci_document():
    lines = ["# TraCI API 22", "", "Supported Python calls for a single loopback client.", "",
             "| Domain | Methods |", "|---|---|"]
    for domain, names in sorted(traci_methods().items()):
        lines.append("| " + domain + " | " + ", ".join("`" + n + "`" for n in sorted(names)) + " |")
    lines.extend(["", "Variable subscriptions support the listed getters. Traffic light program installation "
                  "supports fixed-time programs. Context subscriptions, multiple clients, and reload are outside this interface."])
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    for name, content in (("SUMO_OPTIONS.md", options_document()), ("TRACI.md", traci_document())):
        path = ROOT / "docs" / name
        if args.check:
            if not path.is_file() or path.read_text() != content:
                raise SystemExit(f"Regenerate {path.name} with tools/gen_support.py")
        else:
            path.write_text(content)
