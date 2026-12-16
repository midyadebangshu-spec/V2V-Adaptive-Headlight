"""Download a small OpenStreetMap extract by bounding box and log where it came from.

    python tools/fetch_osm.py NAME SOUTH WEST NORTH EAST [--out data/osm] [--note TEXT]

Uses the official OSM map API (area limited to 0.25 square degrees; keep boxes small, a
few km across). Be polite: this is for a handful of one-off downloads, not bulk use.
The data is (c) OpenStreetMap contributors, ODbL: credit it wherever the data or results
derived from it are shown.

Keeps only roads (and turn restrictions) unless --keep-all. Writes data/osm/NAME.osm and appends one line to data/osm/SOURCES.md.
"""

import argparse
import datetime
import os
import sys
import time
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET
from collections import Counter

API = "https://api.openstreetmap.org/api/0.6/map?bbox={w},{s},{e},{n}"
UA = "v2v-headlight-dipper-hackathon/0.1 (small research downloads)"   # generic; no personal details


def fetch(s, w, n, e, retries=3):
    url = API.format(w=w, s=s, e=e, n=n)
    for i in range(retries):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": UA})
            with urllib.request.urlopen(req, timeout=90) as r:
                return r.read()
        except urllib.error.HTTPError as ex:
            if ex.code in (429, 500, 502, 503, 504) and i < retries - 1:
                time.sleep(10 * (i + 1))
                continue
            raise
    raise RuntimeError("unreachable")


def roads_only(xml_bytes):
    """Keep only what a road-network import needs: highway ways, the nodes they use, and turn
    restrictions. Buildings, land use and the rest are dropped (the file is ~5x smaller).
    Element attributes and tags are left exactly as downloaded."""
    root = ET.fromstring(xml_bytes)
    keep_ways = []
    used = set()
    for w in root.findall("way"):
        if any(t.get("k") == "highway" for t in w.findall("tag")):
            keep_ways.append(w)
            used.update(nd.get("ref") for nd in w.findall("nd"))
    keep_rel = [r for r in root.findall("relation") if any(t.get("k") == "type" and t.get("v") == "restriction" for t in r.findall("tag"))]
    for r in keep_rel:
        used.update(m.get("ref") for m in r.findall("member") if m.get("type") == "node")
    keep_ways_ids = {w.get("id") for w in keep_ways}
    keep_rel = [r for r in keep_rel if all(m.get("type") != "way" or m.get("ref") in keep_ways_ids for m in r.findall("member"))]
    for el in list(root):
        if el.tag == "node" and el.get("id") not in used:
            root.remove(el)
        elif el.tag == "way" and el not in keep_ways:
            root.remove(el)
        elif el.tag == "relation" and el not in keep_rel:
            root.remove(el)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def summarise(xml_bytes):
    root = ET.fromstring(xml_bytes)
    ways = root.findall("way")
    hw = Counter()
    bridges = layers = oneway = 0
    for w in ways:
        tags = {t.get("k"): t.get("v") for t in w.findall("tag")}
        if "highway" in tags:
            hw[tags["highway"]] += 1
            bridges += tags.get("bridge") in ("yes", "viaduct")
            layers += "layer" in tags
            oneway += tags.get("oneway") == "yes"
    return {"nodes": len(root.findall("node")), "ways": len(ways), "highways": dict(hw),
            "bridges": bridges, "layer_tags": layers, "oneway": oneway}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name")
    ap.add_argument("south", type=float); ap.add_argument("west", type=float)
    ap.add_argument("north", type=float); ap.add_argument("east", type=float)
    ap.add_argument("--out", default="data/osm")
    ap.add_argument("--note", default="")
    ap.add_argument("--keep-all", action="store_true", help="keep buildings, land use etc. (default: roads only)")
    a = ap.parse_args(argv)
    if (a.north - a.south) * (a.east - a.west) > 0.01:
        sys.exit("box too large for a polite one-off download (limit 0.01 square degrees, about 10 km x 10 km)")
    data = fetch(a.south, a.west, a.north, a.east)
    if not a.keep_all:
        data = roads_only(data)
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, a.name + ".osm")
    with open(path, "wb") as f:
        f.write(data)
    info = summarise(data)
    when = datetime.date.today().isoformat()
    log = os.path.join(a.out, "SOURCES.md")
    new = not os.path.exists(log)
    with open(log, "a") as f:
        if new:
            f.write("# OSM extracts\n\nData (c) OpenStreetMap contributors, licensed under the ODbL "
                    "(https://www.openstreetmap.org/copyright). Downloaded with tools/fetch_osm.py from the "
                    "official OSM map API.\n\n| File | Bounding box (S,W,N,E) | Downloaded | Contents | Note |\n|---|---|---|---|---|\n")
        f.write(f"| {a.name}.osm | {a.south},{a.west},{a.north},{a.east} | {when} | {info['ways']} ways, {info['nodes']} nodes, "
                f"{info['bridges']} bridges, highways {info['highways']} | {a.note} |\n")
    print(path, info)


if __name__ == "__main__":
    main()
