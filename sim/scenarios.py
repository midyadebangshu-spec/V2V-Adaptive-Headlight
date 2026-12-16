"""Scenario builders: generate SUMO networks and routes from code (no binaries in git).

Each builder writes node/edge/route files into a work directory, runs
netconvert (left-hand traffic, as in India) and returns a Scenario.
Roads are one lane per direction. Vehicles drive at a constant set speed
(sigma = 0, no car-following slowdown) so encounters are repeatable.
"""

import inspect
import json
import math
import os
import random
import subprocess
from dataclasses import dataclass
from typing import List, Optional, Tuple

import sumolib


@dataclass(frozen=True)
class Scenario:
    name: str
    net: str
    routes: str
    end_time: float            # s, stop the run here
    description: str = ""
    # Scripted vehicle actions: (time, vehicle id, kind, value, duration).
    # kind 'slow': change speed to `value` smoothly over `duration` s (works up or down);
    # kind 'speed': hold exactly `value` m/s (value < 0 hands control back to SUMO).
    actions: Tuple[Tuple[float, str, str, float, float], ...] = ()
    edge_levels: Optional[dict] = None   # TRUE vertical level of each SUMO edge (0 = ground); vehicles on unlisted edges are at 0
    graph: Optional[str] = None     # road graph JSON (OSM scenarios); the module uses it only if the run asks for the map


def _write(path: str, text: str) -> None:
    with open(path, "w") as f:
        f.write(text)


def _netconvert(workdir: str) -> str:
    net = os.path.join(workdir, "net.net.xml")
    subprocess.run(
        [sumolib.checkBinary("netconvert"),
         "--node-files", os.path.join(workdir, "n.nod.xml"),
         "--edge-files", os.path.join(workdir, "e.edg.xml"),
         "--lefthand", "true", "--no-turnarounds", "true",
         "--output-file", net, "--no-warnings", "true"],
        check=True, capture_output=True)
    return net


def _fmt(pts: List[Tuple[float, float]]) -> str:
    return " ".join(f"{x:.2f},{y:.2f}" for x, y in pts)


def _routes(workdir: str, vehicles, speed_limit: float) -> str:
    """vehicles: (id, route_edges, depart_time, speed[, depart_pos])."""
    lines = ['<routes>']
    speeds = sorted({v[3] for v in vehicles})
    for s_ in speeds:
        lines.append(f'  <vType id="car{int(s_)}" vClass="passenger" length="4.5" accel="2.6" decel="4.5" '
                     f'sigma="0" maxSpeed="{s_}" speedFactor="1" speedDev="0"/>')
    for v in sorted(vehicles, key=lambda v: v[2]):    # SUMO needs departures in time order
        vid, edge, depart, s_ = v[:4]
        pos = v[4] if len(v) > 4 else 0
        lines.append(f'  <vehicle id="{vid}" type="car{int(s_)}" depart="{depart}" departSpeed="max" '
                     f'departPos="{pos}"><route edges="{edge}"/></vehicle>')
    lines.append('</routes>')
    path = os.path.join(workdir, "routes.rou.xml")
    _write(path, "\n".join(lines))
    return path


def build_straight(workdir: str, length: float = 1200.0, speed: float = 20.0,
                   other_speed: Optional[float] = None) -> Scenario:
    """Two vehicles approach each other on one straight two-way road."""
    os.makedirs(workdir, exist_ok=True)
    _write(os.path.join(workdir, "n.nod.xml"),
           f'<nodes><node id="A" x="0" y="0"/><node id="B" x="{length}" y="0"/></nodes>')
    _write(os.path.join(workdir, "e.edg.xml"),
           '<edges><edge id="AB" from="A" to="B" numLanes="1" speed="30"/>'
           '<edge id="BA" from="B" to="A" numLanes="1" speed="30"/></edges>')
    net = _netconvert(workdir)
    o = other_speed or speed
    routes = _routes(workdir, [("east", "AB", 0, speed), ("west", "BA", 0, o)], 30)
    meet = length / (speed + o)
    return Scenario("straight", net, routes, end_time=meet + 20.0,
                    description=f"head-on on a {length:.0f} m straight; they meet at ~{meet:.0f} s")


def build_curve(workdir: str, radius: float = 300.0, lead: float = 600.0, speed: float = 20.0) -> Scenario:
    """Head-on on a road that goes straight, turns 90 degrees left on an arc, then straight again."""
    os.makedirs(workdir, exist_ok=True)
    arc = [(radius * math.sin(math.radians(a)), radius * (1 - math.cos(math.radians(a))))
           for a in range(5, 90, 5)]
    start, end = (-lead, 0.0), (radius, radius + lead)
    interior = [(-lead / 2, 0.0), (0.0, 0.0)] + arc + [(radius, radius), (radius, radius + lead / 2)]
    _write(os.path.join(workdir, "n.nod.xml"),
           f'<nodes><node id="A" x="{start[0]}" y="{start[1]}"/><node id="B" x="{end[0]}" y="{end[1]}"/></nodes>')
    _write(os.path.join(workdir, "e.edg.xml"),
           f'<edges><edge id="AB" from="A" to="B" numLanes="1" speed="30" shape="{_fmt([start] + interior + [end])}"/>'
           f'<edge id="BA" from="B" to="A" numLanes="1" speed="30" shape="{_fmt([end] + interior[::-1] + [start])}"/></edges>')
    net = _netconvert(workdir)
    routes = _routes(workdir, [("east", "AB", 0, speed), ("west", "BA", 0, speed)], 30)
    path_len = lead * 2 + math.pi * radius / 2
    return Scenario("curve", net, routes, end_time=path_len / (2 * speed) + 20.0,
                    description=f"head-on meeting inside a {radius:.0f} m radius bend")



def build_events(workdir: str, kind: str = "brake_stop", length: float = 1200.0, speed: float = 20.0) -> Scenario:
    """Head-on on a straight road where one or both vehicles change speed on the approach.

    brake_stop       the west vehicle brakes to a stop 80 m into its braking, east keeps driving
    face_to_face_stop  both brake to a stop and stay stopped facing each other (about 120 m apart)
    accelerate       the west vehicle speeds up from 20 to 30 m/s just before the pass
    """
    sc = build_straight(workdir, length=length, speed=speed)
    if kind == "brake_stop":
        acts = ((20.0, "west", "slow", 0.0, 8.0), (28.0, "west", "speed", 0.0, 0.0))
    elif kind == "face_to_face_stop":
        acts = ((22.0, "east", "slow", 0.0, 10.0), (22.0, "west", "slow", 0.0, 10.0),
                (32.0, "east", "speed", 0.0, 0.0), (32.0, "west", "speed", 0.0, 0.0))
    elif kind == "accelerate":
        acts = ((26.0, "west", "slow", 30.0, 5.0),)
    else:
        raise ValueError(f"unknown events kind {kind!r}")
    return Scenario(f"events_{kind}", sc.net, sc.routes, end_time=60.0, actions=acts,
                    description=f"straight head-on with scripted speed changes: {kind}")


def build_solo(workdir: str, length: float = 1600.0, speed: float = 20.0) -> Scenario:
    """One vehicle driving alone. Used with the spoofer: nobody real is ever oncoming."""
    sc = build_straight(workdir, length=length, speed=speed)
    routes = _routes(workdir, [("east", "AB", 0, speed)], 30)
    return Scenario("solo", sc.net, routes, end_time=length / speed + 5.0,
                    description="one vehicle alone on the road (spoof tests)")


def build_parallel(workdir: str, separation: float = 50.0, length: float = 1200.0, speed: float = 20.0) -> Scenario:
    """Opposite-direction vehicles on two separate roads `separation` m apart.

    50 m = an unrelated parallel road (the module should ignore it);
    10 m = a divided carriageway with a narrow median (glare crosses it, the module should dip).
    """
    os.makedirs(workdir, exist_ok=True)
    _write(os.path.join(workdir, "n.nod.xml"),
           f'<nodes><node id="A1" x="0" y="0"/><node id="B1" x="{length}" y="0"/>'
           f'<node id="A2" x="0" y="{separation}"/><node id="B2" x="{length}" y="{separation}"/></nodes>')
    _write(os.path.join(workdir, "e.edg.xml"),
           '<edges><edge id="E1" from="A1" to="B1" numLanes="1" speed="30"/>'
           '<edge id="E2" from="B2" to="A2" numLanes="1" speed="30"/></edges>')
    net = _netconvert(workdir)
    routes = _routes(workdir, [("east", "E1", 0, speed), ("west", "E2", 0, speed)], 30)
    return Scenario("parallel", net, routes, end_time=length / (2 * speed) + 20.0,
                    description=f"opposite directions on separate roads {separation:.0f} m apart")


def build_same_direction(workdir: str, length: float = 2000.0) -> Scenario:
    """A fast vehicle catches a slow one on the same road and follows it. Nobody is oncoming:
    the module must never dip."""
    os.makedirs(workdir, exist_ok=True)
    _write(os.path.join(workdir, "n.nod.xml"),
           f'<nodes><node id="A" x="0" y="0"/><node id="B" x="{length}" y="0"/></nodes>')
    _write(os.path.join(workdir, "e.edg.xml"),
           '<edges><edge id="AB" from="A" to="B" numLanes="1" speed="30"/>'
           '<edge id="BA" from="B" to="A" numLanes="1" speed="30"/></edges>')
    net = _netconvert(workdir)
    routes = _routes(workdir, [("lead", "AB", 0, 14.0, 300), ("follow", "AB", 0, 24.0, 0)], 30)
    return Scenario("same_direction", net, routes, end_time=75.0,
                    description="fast vehicle closes on a slow one ahead, same direction")


def build_overtake(workdir: str, length: float = 2000.0) -> Scenario:
    """A fast vehicle overtakes a slow one (two lanes eastbound) while a vehicle comes the other way.
    Only the oncoming vehicle justifies a dip; the same-direction pair must not trigger one."""
    os.makedirs(workdir, exist_ok=True)
    _write(os.path.join(workdir, "n.nod.xml"),
           f'<nodes><node id="A" x="0" y="0"/><node id="B" x="{length}" y="0"/></nodes>')
    _write(os.path.join(workdir, "e.edg.xml"),
           '<edges><edge id="AB" from="A" to="B" numLanes="2" speed="30"/>'
           '<edge id="BA" from="B" to="A" numLanes="1" speed="30"/></edges>')
    net = _netconvert(workdir)
    routes = _routes(workdir, [("lead", "AB", 0, 14.0, 420), ("follow", "AB", 0, 24.0, 0),
                               ("oncoming", "BA", 0, 24.0, 0)], 30)
    return Scenario("overtake", net, routes, end_time=70.0,
                    description="overtake on a two-lane carriageway with an oncoming vehicle")


def build_turnoff(workdir: str) -> Scenario:
    """The oncoming vehicle is dipped for, then turns off onto a side road before the pass.
    The veto must not stick."""
    os.makedirs(workdir, exist_ok=True)
    _write(os.path.join(workdir, "n.nod.xml"),
           '<nodes><node id="A" x="0" y="0"/><node id="J" x="600" y="0" type="priority"/>'
           '<node id="B" x="1200" y="0"/><node id="S" x="600" y="600"/></nodes>')
    _write(os.path.join(workdir, "e.edg.xml"),
           '<edges><edge id="AJ" from="A" to="J" numLanes="1" speed="30"/>'
           '<edge id="JA" from="J" to="A" numLanes="1" speed="30"/>'
           '<edge id="JB" from="J" to="B" numLanes="1" speed="30"/>'
           '<edge id="BJ" from="B" to="J" numLanes="1" speed="30"/>'
           '<edge id="JS" from="J" to="S" numLanes="1" speed="30"/>'
           '<edge id="SJ" from="S" to="J" numLanes="1" speed="30"/></edges>')
    net = _netconvert(workdir)
    routes = _routes(workdir, [("east", "AJ JB", 0, 20.0, 0), ("west", "BJ JS", 0, 20.0, 100)], 30)
    return Scenario("turnoff", net, routes, end_time=50.0,
                    description="oncoming vehicle turns off at a junction 100 m before the pass")


def build_traffic(workdir: str, seed: int = 0, length: float = 2500.0, per_direction: int = 12,
                  mean_headway_s: float = 10.0, speeds: Tuple[float, ...] = (16.0, 18.0, 20.0, 22.0, 24.0)) -> Scenario:
    """Busy two-way road: random departures in both directions at mixed speeds.

    Faster vehicles catch slower ones and follow them (SUMO car following), so
    there are platoons and same-direction pairs as well as many oncoming
    encounters. The traffic itself is generated from `seed` and is identical
    whatever the beams do, so runs at different penetration are comparable.
    """
    os.makedirs(workdir, exist_ok=True)
    _write(os.path.join(workdir, "n.nod.xml"),
           f'<nodes><node id="A" x="0" y="0"/><node id="B" x="{length}" y="0"/></nodes>')
    _write(os.path.join(workdir, "e.edg.xml"),
           '<edges><edge id="AB" from="A" to="B" numLanes="1" speed="30"/>'
           '<edge id="BA" from="B" to="A" numLanes="1" speed="30"/></edges>')
    net = _netconvert(workdir)
    rng = random.Random(f"traffic-{seed}")
    vehicles, last = [], 0.0
    for edge, tag in (("AB", "e"), ("BA", "w")):
        t = rng.uniform(0.0, 4.0)
        for i in range(per_direction):
            vehicles.append((f"{tag}{i:02d}", edge, round(t, 1), rng.choice(speeds)))
            last = max(last, t)
            t += rng.expovariate(1.0 / mean_headway_s)
    vehicles.sort(key=lambda v: v[2])
    routes = _routes(workdir, vehicles, 30)
    return Scenario("traffic", net, routes, end_time=last + length / min(speeds) + 5.0,
                    description=f"{2 * per_direction} vehicles on a {length:.0f} m two-way road, mixed speeds")


BUILDERS = {"straight": build_straight, "curve": build_curve, "traffic": build_traffic,
            "events": build_events, "parallel": build_parallel, "same_direction": build_same_direction,
            "overtake": build_overtake, "solo": build_solo, "turnoff": build_turnoff}


def _graph_json(workdir: str, ways) -> str:
    """Write a road graph for a synthetic network. ways: (id, level, oneway, [(x, y), ...]); every way gets its
    own node ids, so no two ways are connected."""
    data = {"lat0": 13.0, "lon0": 80.0,
            "ways": [{"id": wid, "hw": "primary", "oneway": ow, "level": lv, "name": wid,
                      "nodes": [f"{wid}-{k}" for k in range(len(pts))], "pts": [list(p) for p in pts]}
                     for wid, lv, ow, pts in ways]}
    path = os.path.join(workdir, "graph.json")
    with open(path, "w") as f:
        json.dump(data, f)
    return path


def build_flyover(workdir: str, separation: float = 14.0, stacked: float = 1.0, map_says_stacked: float = -1.0,
                  length: float = 1200.0, speed: float = 20.0) -> Scenario:
    """Synthetic flyover: two opposite-direction roads `separation` m apart in plan. With stacked=1 one is a flyover
    (level 1) over the other (level 0), so the vehicles can never dazzle each other; with stacked=0 both are on the
    ground (a divided carriageway), so they can and the module must still dip. The network is the same either way:
    only the map says which. map_says_stacked >= 0 makes the MAP disagree with the world (a wrong layer tag)."""
    os.makedirs(workdir, exist_ok=True)
    _write(os.path.join(workdir, "n.nod.xml"),
           f'<nodes><node id="A1" x="0" y="0"/><node id="B1" x="{length}" y="0"/>'
           f'<node id="A2" x="0" y="{separation}"/><node id="B2" x="{length}" y="{separation}"/></nodes>')
    _write(os.path.join(workdir, "e.edg.xml"),
           '<edges><edge id="E1" from="A1" to="B1" numLanes="1" speed="30"/>'
           '<edge id="E2" from="B2" to="A2" numLanes="1" speed="30"/></edges>')
    net = _netconvert(workdir)
    routes = _routes(workdir, [("east", "E1", 0, speed), ("west", "E2", 0, speed)], 30)
    mapped = stacked if map_says_stacked < 0 else map_says_stacked
    graph = _graph_json(workdir, [("E1", 1 if mapped else 0, True, [(0, 0), (length, 0)]),
                                  ("E2", 0, True, [(length, separation), (0, separation)])])
    return Scenario("flyover", net, routes, end_time=length / (2 * speed) + 20.0, graph=graph,
                    edge_levels={"E1": 1 if stacked else 0, "E2": 0},
                    description=f"opposite directions {separation:.0f} m apart, "
                                f"{'flyover over road' if stacked else 'divided carriageway'}")


OSM_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "data", "osm")


def _route_shape(net, edges):
    pts = []
    for e in edges:
        pts += [tuple(p) for p in e.getShape()]
    return pts


def _dense(pts, step=2.0):
    out = []
    for a, b in zip(pts, pts[1:]):
        k = max(1, int(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * i / k, a[1] + (b[1] - a[1]) * i / k) for i in range(k)]
    return out + [pts[-1]]


def _build_osm_pair(workdir: str, name: str, area: str, way_a: str, way_b: str, speed: float,
                    approach_m: float, desc: str, near_m: float = 25.0) -> Scenario:
    """Two vehicles on two real OSM ways (one each), timed to meet where the ways are closest.
    The extract is converted with netconvert; the road graph is written next to it for the map layer."""
    from . import osmnet
    os.makedirs(workdir, exist_ok=True)
    osm = os.path.join(OSM_DIR, area + ".osm")
    net_path = os.path.join(workdir, "net.net.xml")
    osmnet.netconvert_osm(osm, net_path)
    graph_path = os.path.join(workdir, "graph.json")
    gdata = osmnet.build_graph(osm, net_path)
    osmnet.write_graph(gdata, graph_path)
    way_level = {w["id"]: w["level"] for w in gdata["ways"]}
    net = sumolib.net.readNet(net_path)
    cands = []
    for w in (way_a, way_b):
        fw, bw = osmnet.way_edges(net, w)
        opts = [osmnet.connected_route(net, e) for e in (fw, bw) if e]
        if not opts:
            raise ValueError(f"way {w} has no SUMO edges")
        cands.append(opts)
    def heading_at(edges, pt):
        shape = _dense(_route_shape(net, edges), 4.0)
        i = min(range(len(shape) - 1), key=lambda k: math.dist(shape[k], pt))
        return math.degrees(math.atan2(shape[i + 1][0] - shape[i][0], shape[i + 1][1] - shape[i][1])) % 360

    # a two-way road has a route in each direction: use the one that runs against vehicle A
    routes = [cands[0][0]]
    da = _dense(_route_shape(net, routes[0]))
    best = None
    for opt in cands[1]:
        db_ = _dense(_route_shape(net, opt))
        near_ = [(p, min(db_, key=lambda q: math.dist(p, q))) for p in da]
        near_ = [(p, q) for p, q in near_ if math.dist(p, q) <= near_m]
        if near_:
            p, q = near_[len(near_) // 2]
            diff = abs((heading_at(routes[0], p) - heading_at(opt, q) + 180) % 360 - 180)
            if best is None or diff > best[0]:
                best = (diff, opt)
    if best is None:
        raise ValueError("the two ways never come within %.0f m of each other" % near_m)
    routes.append(best[1])
    db = _dense(_route_shape(net, routes[1]))
    # meeting point: the middle of the stretch where route A is within `near_m` of route B (not just the single
    # closest pair, which can be where the two roads merely touch at an end)
    near = []
    for p in da:
        q = min(db, key=lambda q: math.dist(p, q))
        if math.dist(p, q) <= near_m:
            near.append((p, q))
    if not near:
        raise ValueError("the two ways never come within %.0f m of each other" % near_m)
    pa, pb = near[len(near) // 2]
    d = math.dist(pa, pb)
    trimmed, delay = [], []
    for edges, pt in zip(routes, (pa, pb)):
        shape = _dense(_route_shape(net, edges))
        i = min(range(len(shape)), key=lambda k: math.dist(shape[k], pt))
        along = sum(math.dist(shape[k], shape[k + 1]) for k in range(i))
        # drop leading edges that lie more than approach_m before the meeting point
        run = 0.0
        start = 0
        for k, e in enumerate(edges):
            if along - run - e.getLength() >= approach_m:
                run += e.getLength()
                start = k + 1
            else:
                break
        trimmed.append(edges[start:])
        # travel time to the meeting point, honouring each edge's speed limit
        t_to, left = 0.0, along - run
        for e in edges[start:]:
            seg = min(left, e.getLength())
            t_to += seg / min(speed, e.getSpeed())
            left -= seg
            if left <= 1e-9:
                break
        delay.append(t_to)
    t_meet = max(delay)
    print(f"[{name}] meeting point: ways {d:.1f} m apart in plan; arrival times {delay[0]:.1f} s / {delay[1]:.1f} s") if os.environ.get("V2V_VERBOSE") else None
    vehicles = [("a", " ".join(e.getID() for e in trimmed[0]), round(t_meet - delay[0], 1), speed),
                ("b", " ".join(e.getID() for e in trimmed[1]), round(t_meet - delay[1], 1), speed)]
    rou = _routes(workdir, vehicles, speed)
    import re
    edge_levels = {}
    for e in net.getEdges():
        m = re.match(r"^-?(\d+)", e.getID())
        if m and m.group(1) in way_level:
            edge_levels[e.getID()] = way_level[m.group(1)]
    return Scenario(name, net_path, rou, end_time=t_meet + 25.0, description=desc, graph=graph_path,
                    edge_levels=edge_levels)


def build_osm_perungalathur(workdir: str, speed: float = 20.0) -> Scenario:
    """Real flyover: the Perungalathur Flyover (layer 1) over a tertiary road (layer 0) that passes within
    about 9 m of it in plan, travelling the opposite way. Close enough in plan to fool geometry."""
    return _build_osm_pair(workdir, "osm_perungalathur", "gst_vandalur_flyovers", "155486360", "1132700965", speed,
                           400.0, "OSM Perungalathur: flyover over an opposite-direction road, about 9 m apart in plan",
                           near_m=15.0)


BUILDERS.update({"flyover": build_flyover, "osm_perungalathur": build_osm_perungalathur})


def build(name: str, workdir: str, seed: int = 0, **kw) -> Scenario:
    if name not in BUILDERS:
        raise ValueError(f"unknown scenario {name!r}; choose from {sorted(BUILDERS)}")
    fn = BUILDERS[name]
    if "seed" in inspect.signature(fn).parameters:
        kw["seed"] = seed
    return fn(workdir, **kw)
