"""Prepare a shared SUMO configuration for the two BeST v2 Berlin windows.

Reads an existing extracted scenario. Only the car file is sliced. Keep
the bus timetable and stop definitions available at their original paths.
"""
import argparse
import gzip
import math
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET


WINDOWS = {
    "mitte": ("cutouts/mitte", 25200, 32400, 1),
    "berlin": ("berlin", 54000, 59400, 251920),
}


def select_cars(source, target, begin, end):
    """Stream the original top-level vehicle definitions in departure order."""
    types, selected = set(), set()
    last = -math.inf
    with gzip.open(source, "rb") as stream, target.open("xb") as out:
        events = ET.iterparse(stream, ("start", "end"))
        _, root = next(events)
        if root.tag != "routes":
            raise ValueError(f"Expected a routes file in {source}")
        out.write(b"<routes>\n")
        depth = 1
        for event, item in events:
            if event == "start":
                depth += 1
                continue
            depth -= 1
            if depth != 1:
                continue
            if item.tag == "vType":
                types.add(item.attrib["id"])
                out.write(ET.tostring(item, encoding="utf-8"))
            elif item.tag == "vehicle":
                depart = float(item.attrib["depart"])
                if not math.isfinite(depart) or depart < last:
                    raise ValueError(f"Invalid or out-of-order departure at {item.get('id')}")
                last = depart
                if begin <= depart < end:
                    name = item.attrib["id"]
                    if name in selected or item.get("type") not in types or item.find("route") is None:
                        raise ValueError(f"Duplicate or incomplete BeST vehicle {name}")
                    selected.add(name)
                    out.write(ET.tostring(item, encoding="utf-8"))
            else:
                raise ValueError(f"Unexpected entry in BeST car file: {item.tag}")
            root.clear()
        if not selected:
            raise ValueError(f"No car departures in [{begin}, {end})")
        out.write(b"\n</routes>\n")
    return len(selected)


def prepare(source, area, destination):
    name, begin, end, seed = WINDOWS[area]
    source = Path(source).resolve()
    destination = Path(destination).absolute()
    if destination.exists() or destination.is_symlink():
        raise FileExistsError(f"Use a new output directory: {destination}")
    if "," in str(source) or "," in str(destination):
        raise ValueError("Commas separate SUMO input files. Use directory names without commas.")
    graph = source / "berlin.net.xml"
    stops = source / "berlin_bus_stops.add.xml"
    buses = source / (name + "_bus.rou.xml")
    cars = source / (name + ".rou.gz")
    for path in (graph, stops, buses, cars):
        if not path.is_file():
            raise FileNotFoundError(path)

    config = ET.Element("configuration")
    inputs = ET.SubElement(config, "input")
    ET.SubElement(inputs, "net-file", value=str(graph))
    ET.SubElement(inputs, "route-files", value=f"cars.rou.xml,{buses}")
    ET.SubElement(inputs, "additional-files", value=str(stops))
    time = ET.SubElement(config, "time")
    ET.SubElement(time, "begin", value=str(begin))
    ET.SubElement(time, "end", value=str(end))
    ET.SubElement(time, "step-length", value="1")
    processing = ET.SubElement(config, "processing")
    ET.SubElement(processing, "route-steps", value="200")
    ET.SubElement(processing, "ignore-junction-blocker", value="20")
    ET.SubElement(processing, "time-to-teleport", value="120")
    ET.SubElement(processing, "eager-insert", value="false")
    ET.SubElement(ET.SubElement(config, "random_number"), "seed", value=str(seed))
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        stage = Path(tmp) / "window"
        stage.mkdir()
        count = select_cars(cars, stage / "cars.rou.xml", begin, end)
        ET.ElementTree(config).write(stage / "window.sumocfg", encoding="utf-8", xml_declaration=True)
        stage.rename(destination)
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("area", choices=WINDOWS)
    parser.add_argument("--source", type=Path, default=os.environ.get("PSIM2_BEST_DIR"),
                        help="Extracted BeST v2 directory (default PSIM2_BEST_DIR)")
    parser.add_argument("--out", type=Path, required=True, help="New directory for cars.rou.xml and window.sumocfg")
    args = parser.parse_args()
    if args.source is None:
        parser.error("Provide --source or set PSIM2_BEST_DIR to the extracted BeST v2 directory.")
    try:
        count = prepare(args.source, args.area, args.out)
    except (OSError, ValueError, KeyError, ET.ParseError, EOFError) as exc:
        parser.error(str(exc))
    print(f"{args.area}  {count} cars  {args.out / 'window.sumocfg'}")


if __name__ == "__main__":
    main()
