"""OpenStreetMap extract -> SUMO network + plain road graph for the module's map layer.

This is the only place OSM data is read. The road graph is written as plain JSON in the SAME
coordinates as the SUMO network (metres), so v2v/roadmap.py never needs SUMO or a projection library.

The projection reproduces what netconvert does (UTM, zone from the network header) without pyproj,
and is checked against SUMO's own junction coordinates in tests/test_osmnet.py.
Data is (c) OpenStreetMap contributors, ODbL (see data/osm/SOURCES.md).
"""

import json
import math
import re
import subprocess
import xml.etree.ElementTree as ET
from typing import Dict, List, Optional, Tuple

import sumolib

# Highway classes that vehicles use (footways, paths, steps etc. are not roads for this purpose).
DRIVABLE = {"motorway", "motorway_link", "trunk", "trunk_link", "primary", "primary_link", "secondary",
            "secondary_link", "tertiary", "tertiary_link", "unclassified", "residential", "service",
            "living_street", "road"}


def utm_forward(lat: float, lon: float, zone: int) -> Tuple[float, float]:
    """WGS84 -> UTM easting, northing (northern hemisphere), Kruger series."""
    a, f, k0 = 6378137.0, 1 / 298.257223563, 0.9996
    n = f / (2 - f)
    A = a / (1 + n) * (1 + n ** 2 / 4 + n ** 4 / 64)
    al = (n / 2 - 2 * n ** 2 / 3 + 5 * n ** 3 / 16, 13 * n ** 2 / 48 - 3 * n ** 3 / 5, 61 * n ** 3 / 240)
    phi, lam = math.radians(lat), math.radians(lon - (zone * 6 - 183))
    s = math.sin(phi)
    c = 2 * math.sqrt(n) / (1 + n)
    t = math.sinh(math.atanh(s) - c * math.atanh(c * s))
    xi_ = math.atan2(t, math.cos(lam))
    eta_ = math.atanh(math.sin(lam) / math.sqrt(1 + t * t))
    xi = xi_ + sum(al[j] * math.sin(2 * (j + 1) * xi_) * math.cosh(2 * (j + 1) * eta_) for j in range(3))
    eta = eta_ + sum(al[j] * math.cos(2 * (j + 1) * xi_) * math.sinh(2 * (j + 1) * eta_) for j in range(3))
    return 500000.0 + k0 * A * eta, k0 * A * xi


def net_projection(net_xml: str):
    """Return f(lat, lon) -> SUMO (x, y) for a network that netconvert built from OSM."""
    with open(net_xml, encoding="utf-8") as fh:
        head = fh.read(4000)
    loc = re.search(r'<location netOffset="([^,"]+),([^"]+)"[^>]*projParameter="([^"]+)"', head)
    if not loc:
        raise ValueError("network has no UTM location header")
    ox, oy = float(loc.group(1)), float(loc.group(2))
    zone = int(re.search(r"\+zone=(\d+)", loc.group(3)).group(1))
    return lambda lat, lon: tuple(v + o for v, o in zip(utm_forward(lat, lon, zone), (ox, oy)))


def netconvert_osm(osm_path: str, net_out: str) -> None:
    """Import an extract; left-hand traffic as in India. Layers/bridges stay unconnected unless they share nodes."""
    exe = sumolib.checkBinary("netconvert")
    subprocess.run([exe, "--osm-files", osm_path, "--lefthand", "true", "--output-file", net_out,
                    "--geometry.remove", "--roundabouts.guess", "--ramps.guess", "--junctions.join",
                    "--no-warnings", "true"], check=True, capture_output=True)


def way_level(tags: Dict[str, str]) -> int:
    """Vertical level of a way: the layer tag if present, otherwise inferred from bridge (+1) or tunnel (-1).
    The inference is a heuristic [VERIFY]: OSM asks for an explicit layer where roads cross, but rural data
    often lacks it."""
    if "layer" in tags:
        try:
            return int(float(tags["layer"]))
        except ValueError:
            pass
    if tags.get("bridge") in ("yes", "viaduct", "movable"):
        return 1
    if tags.get("tunnel") in ("yes", "building_passage", "culvert"):
        return -1
    return 0


def build_graph(osm_path: str, net_xml: str, lat0: float = 13.0, lon0: float = 80.0) -> dict:
    """Road graph in SUMO coordinates. Keeps way id, class, one-way flag, level, name and the node ids
    (used for adjacency: two ways that share an OSM node are connected)."""
    proj = net_projection(net_xml)
    root = ET.parse(osm_path).getroot()
    nodes = {n.get("id"): proj(float(n.get("lat")), float(n.get("lon"))) for n in root.findall("node")}
    ways = []
    for w in root.findall("way"):
        tags = {t.get("k"): t.get("v") for t in w.findall("tag")}
        if tags.get("highway") not in DRIVABLE:
            continue
        refs = [nd.get("ref") for nd in w.findall("nd") if nd.get("ref") in nodes]
        if len(refs) < 2:
            continue
        oneway = tags.get("oneway") in ("yes", "true", "1") or tags.get("highway") in ("motorway", "motorway_link") \
            or tags.get("junction") == "roundabout"
        reverse = tags.get("oneway") == "-1"
        if reverse:
            refs = refs[::-1]
            oneway = True
        ways.append({"id": w.get("id"), "hw": tags["highway"], "oneway": bool(oneway), "level": way_level(tags),
                     "name": tags.get("name", tags.get("ref", "")), "nodes": refs,
                     "pts": [[round(nodes[r][0], 2), round(nodes[r][1], 2)] for r in refs]})
    return {"lat0": lat0, "lon0": lon0, "ways": ways}


def write_graph(graph: dict, path: str) -> None:
    with open(path, "w") as f:
        json.dump(graph, f, separators=(",", ":"))


def way_edges(net, way_id: str) -> List:
    """SUMO edges that came from one OSM way, in driving order (edge ids look like '123#0', '-123#1')."""
    pat = re.compile(r"^(-?)(\d+)(?:#(\d+))?$")    # '123' when the way was not split, '123#2' when it was
    fw, bw = [], []
    for e in net.getEdges():
        m = pat.match(e.getID())
        if m and m.group(2) == way_id:
            (bw if m.group(1) else fw).append((int(m.group(3) or 0), e))
    fw.sort(key=lambda p: p[0])
    bw.sort(key=lambda p: -p[0])
    return [e for _, e in fw], [e for _, e in bw]


def connected_route(net, edges) -> List:
    """Edges of one way in driving order with any gaps (pieces netconvert merged or renamed) filled by the
    shortest path between neighbours. Falls back to the plain list if no path exists."""
    out = [edges[0]]
    for e in edges[1:]:
        path, _ = net.getShortestPath(out[-1], e)
        out += (path[1:] if path else [e])
    return out
