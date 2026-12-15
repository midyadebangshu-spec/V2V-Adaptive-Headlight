"""Scenario builders: generate SUMO networks and routes from code (no binaries in git).

Each builder writes node/edge/route files into a work directory, runs
netconvert (left-hand traffic, as in India) and returns a Scenario.
Roads are one lane per direction. Vehicles drive at a constant set speed
(sigma = 0, no car-following slowdown) so encounters are repeatable.
"""

import math
import os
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


def _routes(workdir: str, vehicles: List[Tuple[str, str, float, float]], speed_limit: float) -> str:
    """vehicles: (id, route_edge, depart_time, speed)."""
    lines = ['<routes>']
    speeds = sorted({v[3] for v in vehicles})
    for s in speeds:
        lines.append(f'  <vType id="car{int(s)}" vClass="passenger" length="4.5" accel="2.6" decel="4.5" '
                     f'sigma="0" maxSpeed="{s}" speedFactor="1" speedDev="0"/>')
    for vid, edge, depart, s in vehicles:
        lines.append(f'  <vehicle id="{vid}" type="car{int(s)}" depart="{depart}" departSpeed="{s}" '
                     f'departPos="0"><route edges="{edge}"/></vehicle>')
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


BUILDERS = {"straight": build_straight, "curve": build_curve}


def build(name: str, workdir: str, **kw) -> Scenario:
    if name not in BUILDERS:
        raise ValueError(f"unknown scenario {name!r}; choose from {sorted(BUILDERS)}")
    return BUILDERS[name](workdir, **kw)
