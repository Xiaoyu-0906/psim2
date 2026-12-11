"""Regenerate the checked-in road network with SUMO 1.28 netgenerate."""
import os
from pathlib import Path
import re
import subprocess

directory = Path(__file__).resolve().parent
home = os.environ.get("SUMO_HOME")
binary = str(Path(home) / "bin/netgenerate") if home else "netgenerate"
subprocess.run([binary, "--grid", "--grid.number", "3", "--grid.length", "100", "--tls.set", "B1",
                "--no-turnarounds", "--seed", "17", "-o", "road.net.xml"], cwd=directory, check=True)
path = directory / "road.net.xml"
# Remove the generated timestamp/configuration comment for a reproducible file.
path.write_text(re.sub(r"<!--.*?-->\s*", "", path.read_text(), count=1, flags=re.S))
