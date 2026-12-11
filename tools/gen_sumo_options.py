"""Refresh SUMO 1.28.0 template metadata while preserving psim2's dispatch policy."""
import argparse
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET


REGISTRY = Path(__file__).with_name("sumo-options.tsv")
HEADER = """# SUMO 1.28.0 template metadata, copyright DLR and others (EPL-2.0). See NOTICE.
# name, type, aliases, psim2 handling, SUMO default, template group, optional engine target (TSV).
# Handling and target are maintained here. Refresh the other columns with tools/gen_sumo_options.py.
"""


def generate(binary):
    version = subprocess.check_output([binary, "--version"], text=True).splitlines()[0]
    if version.split()[-1] != "1.28.0":
        raise ValueError(f"Expected SUMO 1.28.0, found {version}")
    policy = {}
    for line in REGISTRY.read_text().splitlines():
        if line and not line.startswith("#"):
            name, _, _, mode, _, _, *target = line.split("\t")
            policy[name] = (mode, target)
    with tempfile.TemporaryDirectory() as tmp:
        template = Path(tmp) / "options.xml"
        subprocess.run([binary, "--save-template", template], check=True, capture_output=True)
        root = ET.parse(template).getroot()
    rows = []
    for group in root:
        for opt in group:
            mode, target = policy.pop(opt.tag, ("unsupported", []))
            fields = [opt.tag, opt.attrib["type"], opt.get("synonymes", ""), mode,
                      opt.attrib["value"], group.tag, *target]
            if any("\t" in value or "\n" in value for value in fields):
                raise ValueError(f"Option {opt.tag} cannot be represented as TSV.")
            rows.append("\t".join(fields))
    if policy:
        raise ValueError(f"Options absent from template: {sorted(policy)}")
    return HEADER + "\n".join(rows) + "\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sumo", default="sumo")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    result = generate(args.sumo)
    if args.check:
        if result != REGISTRY.read_text():
            raise SystemExit("Regenerate tools/sumo-options.tsv with SUMO 1.28.0.")
    else:
        REGISTRY.write_text(result)

