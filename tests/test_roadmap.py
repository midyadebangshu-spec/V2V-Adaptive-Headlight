"""Map layer: matching, grade separation, and the rule that doubt never gates a vehicle."""

import math

import pytest

from sim import osmnet
from v2v.geometry import local_to_latlon
from v2v.params import Params
from v2v.roadmap import MatchState, RoadGraph

P = Params()
LAT0, LON0 = 13.0, 80.0


def way(wid, level, oneway, pts, hw="primary", nodes=None):
    return {"id": wid, "hw": hw, "oneway": oneway, "level": level, "name": wid,
            "nodes": nodes or [f"{wid}-{k}" for k in range(len(pts))], "pts": [list(p) for p in pts]}


def graph(*ways):
    return RoadGraph({"lat0": LAT0, "lon0": LON0, "ways": list(ways)})


def at(x, y):
    return local_to_latlon(LAT0, LON0, x, y)


def match(g, x, y, heading, state=None):
    lat, lon = at(x, y)
    return g.match(lat, lon, heading, state or MatchState(), P)


# east-bound flyover (level 1) over a west-bound road (level 0), 8 m apart in plan
OVER = way("over", 1, True, [(0, 0), (1000, 0)])
UNDER = way("under", 0, True, [(1000, 8), (0, 8)])


def test_oneway_heading_separates_stacked_roads_8m_apart():
    g = graph(OVER, UNDER)
    a = match(g, 500, 0.5, 90.0)       # on the flyover, driving east
    b = match(g, 500, 7.5, 270.0)      # on the road below, driving west
    assert a.way_id == "over" and b.way_id == "under"
    assert g.grade_separated(a, b, P)


def test_two_way_road_8m_below_is_ambiguous_so_not_gated():
    """Position cannot separate them and heading does not help (a two-way road carries both directions):
    the map must say 'not sure' and leave the decision to geometry."""
    g = graph(OVER, way("two", 0, False, [(0, 8), (1000, 8)]))
    a = match(g, 500, 1.0, 90.0)
    b = match(g, 500, 7.0, 270.0)
    assert not g.grade_separated(a, b, P)


def test_same_level_is_never_grade_separated():
    g = graph(way("e", 0, True, [(0, 0), (1000, 0)]), way("w", 0, True, [(1000, 8), (0, 8)]))
    assert not g.grade_separated(match(g, 500, 0, 90.0), match(g, 500, 8, 270.0), P)


def test_connected_ways_are_not_grade_separated():
    """A ramp that shares a node with the road is the same road network, whatever its layer tag says."""
    g = graph(way("ramp", 1, True, [(0, 0), (500, 0)], nodes=["n1", "n2"]),
              way("road", 0, True, [(500, 0), (1000, 0)], nodes=["n2", "n3"]))
    assert g.adjacent("ramp", "road")
    assert not g.grade_separated(match(g, 400, 0, 90.0), match(g, 600, 0, 90.0), P)


def test_no_nearby_way_means_no_match_and_no_gating():
    g = graph(OVER, UNDER)
    assert match(g, 500, 300, 90.0) is None
    assert not g.grade_separated(None, match(g, 500, 0, 90.0), P)


def test_far_from_the_way_is_not_trusted():
    g = graph(OVER, UNDER)
    a = match(g, 500, 30.0, 90.0)       # 30 m off the flyover: inside the search radius, beyond map_max_dist
    b = match(g, 500, 8.0, 270.0)
    assert a is not None and not g.grade_separated(a, b, P)


def test_continuity_does_not_inflate_confidence():
    """A wrong sticky match must not look certain: the jump penalty is excluded from the margin."""
    g = graph(OVER, way("two", 0, False, [(0, 8), (1000, 8)]))
    st = MatchState(way_id="two")
    m = match(g, 500, 1.0, 90.0, st)
    assert m.margin < P.map_min_margin


def test_heading_unknown_still_matches_by_position():
    g = graph(OVER, UNDER)
    m = match(g, 100, 0.2, None)
    assert m is not None and m.way_id in ("over", "under")


def test_shifted_copy_moves_every_point():
    g = graph(OVER).shifted(5.0, -3.0)
    assert g.ways["over"].pts[0] == (5.0, -3.0)


# ---------------------------------------------------------------- OSM conversion
def test_way_level_rules():
    assert osmnet.way_level({"layer": "2"}) == 2
    assert osmnet.way_level({"bridge": "yes"}) == 1
    assert osmnet.way_level({"tunnel": "yes"}) == -1
    assert osmnet.way_level({"bridge": "yes", "layer": "0"}) == 0     # an explicit layer wins
    assert osmnet.way_level({"highway": "primary"}) == 0


def test_utm_projection_matches_sumo_on_real_extract(tmp_path):
    osm = "data/osm/ecr_straight_divided.osm"
    net_xml = str(tmp_path / "net.net.xml")
    osmnet.netconvert_osm(osm, net_xml)
    import sumolib
    import xml.etree.ElementTree as ET
    net = sumolib.net.readNet(net_xml)
    proj = osmnet.net_projection(net_xml)
    osm_nodes = {n.get("id"): proj(float(n.get("lat")), float(n.get("lon"))) for n in ET.parse(osm).getroot().findall("node")}
    errs = [math.dist(n.getCoord(), osm_nodes[n.getID()]) for n in net.getNodes() if n.getID() in osm_nodes]
    assert len(errs) > 50 and max(errs) < 0.05      # centimetres


def test_real_extract_graph_has_flyover_levels(tmp_path):
    osm = "data/osm/gst_vandalur_flyovers.osm"
    net_xml = str(tmp_path / "net.net.xml")
    osmnet.netconvert_osm(osm, net_xml)
    g = osmnet.build_graph(osm, net_xml)
    by = {w["id"]: w for w in g["ways"]}
    assert by["940974645"]["level"] == 1 and by["940974645"]["name"] == "Vandalur Flyover"
    assert by["725928843"]["level"] == 0
    assert sum(1 for w in g["ways"] if w["level"] >= 1) >= 10
    assert all(w["hw"] in osmnet.DRIVABLE for w in g["ways"])      # footways and paths left out
