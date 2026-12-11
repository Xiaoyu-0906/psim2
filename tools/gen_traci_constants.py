"""Generate the used wire constants from SUMO 1.28.0 tools/traci/constants.py."""
import argparse
import ast
import os
from pathlib import Path
import re

ENGINE = Path(__file__).resolve().parents[1] / "psim2"


def generate(source):
    text = source.read_text()
    if "SPDX-License-Identifier: EPL-2.0" not in text:
        raise ValueError("SUMO license notice missing")
    values = {}
    for node in ast.parse(text).body:
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
            try:
                values[node.targets[0].id] = ast.literal_eval(node.value)
            except ValueError:
                continue
    if values.get("TRACI_VERSION") != 22:
        raise ValueError("expected TraCI API 22 from SUMO 1.28.0")
    names = set()
    for path in [*ENGINE.glob("traci*.cpp"), *ENGINE.glob("traci*.hpp")]:
        if path.name != "traci_constants.hpp":
            names.update(re.findall(r"tc::([A-Z][A-Z_0-9]+)", path.read_text()))
    header = ["// Generated from Eclipse SUMO 1.28.0 tools/traci/constants.py.",
              "// Copyright (C) 2009-2026 German Aerospace Center (DLR) and others.",
              "// SPDX-License-Identifier: EPL-2.0 OR GPL-2.0-or-later", "#pragma once", "", "namespace ps::tc {"]
    for name in sorted(names):
        v = values[name]
        header.append(f"inline constexpr {'int' if isinstance(v, int) else 'double'} {name} = {v};")
    return "\n".join(header + ["}  // namespace ps::tc", ""])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", nargs="?", type=Path, default=Path(os.getenv("SUMO_HOME", ".")) / "tools/traci/constants.py")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    content = generate(args.source)
    output = ENGINE / "traci_constants.hpp"
    if args.check:
        raise SystemExit(content != output.read_text())
    output.write_text(content)
