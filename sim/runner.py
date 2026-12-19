"""TraCI runner: drives SUMO, runs one BeamController per equipped vehicle, and
records a trace for the metrics stage.

This is the only module (with scenarios.py) that touches SUMO. The core logic
in v2v/ receives plain noisy inputs, exactly as it would from real sensors.

GUI note: sumo-gui must be started as a separate process with --start and an
explicit --remote-port, then connected with traci.init(); traci.start() with
sumo-gui hangs on this setup.
"""

import json
import math
import os
import random
import socket
import shutil
import subprocess
import tempfile
import time
from dataclasses import dataclass, field, replace
from typing import Dict, List, Optional, Tuple

import sumolib
import traci
import traci.constants as tc

from v2v.beam_fsm import BeamController, Event, Inputs, State
from v2v.roadmap import RoadGraph
from v2v.geometry import OwnState, local_to_latlon, heading_diff
from v2v.packet import Packet, PseudonymRotator
from v2v.params import Params
from sim.models import (Channel, ChannelConfig, Driver, DriverConfig, LevelSensorConfig, LevelSensors, SensorConfig, Spoof,
                        VehicleSensors)
from sim.scenarios import build

VIEW_RANGE_M = 400.0             # [P] a driver reacts to oncoming vehicles within this range
LAT0, LON0 = 13.0, 80.0          # map origin for the lat/lon the module sees


@dataclass(frozen=True)
class SimConfig:
    scenario: str = "straight"
    seed: int = 0
    system: bool = True               # False = nobody is equipped (baseline)
    penetration: float = 1.0          # share of vehicles that carry the module
    step_s: float = 0.1
    ambient_lux: float = 0.0          # night
    params: Params = field(default_factory=Params)
    sensors: SensorConfig = field(default_factory=SensorConfig)
    channel: ChannelConfig = field(default_factory=ChannelConfig)
    driver: DriverConfig = field(default_factory=DriverConfig)
    scenario_args: Tuple[Tuple[str, object], ...] = ()
    spoofs: Tuple[Spoof, ...] = ()
    map_offset_m: float = 0.0         # map error: the module's map is shifted by this many metres (seeded direction)
    levels: LevelSensorConfig = field(default_factory=LevelSensorConfig)   # barometer / antenna-angle sensors
    level_height_m: float = 7.0       # [P] TRUE height difference between adjacent levels (flyover over road)
    use_map: bool = False             # give each module the road graph of the scenario (OSM scenarios only)
    gui: bool = False
    gui_delay_ms: int = 60
    gui_hold_s: float = 0.0           # GUI only: keep the window open this long after the run ends
    screenshots: Tuple[float, ...] = ()   # GUI only: simulation times (s) at which to save a PNG
    workdir: str = "output"


@dataclass
class Row:
    t: float
    vid: str
    x: float
    y: float
    heading: float
    speed: float
    beam_high: bool            # TRUE beam state after the control step
    state: str                 # module state, or 'plain' for an unequipped vehicle
    equipped: bool
    z: float = 0.0             # TRUE height above the ground level of the scenario, m (metrics only)


@dataclass
class Trace:
    cfg: SimConfig
    rows: List[Row] = field(default_factory=list)
    events: Dict[str, List[Event]] = field(default_factory=dict)
    stats: Dict[str, int] = field(default_factory=dict)
    pseudonyms: Dict[str, str] = field(default_factory=dict)   # rotating packet ID -> true vehicle id (metrics only)


class _Agent:
    def __init__(self, vid: str, equipped: bool, cfg: SimConfig, roadmap=None):
        # Per-vehicle seeding: a vehicle gets the same sensor noise, driver and ID
        # stream whatever the penetration, so sweeps compare like with like.
        rng = random.Random(f"{cfg.seed}-{vid}-agent")
        self.vid = vid
        self.equipped = equipped
        self.sensors = VehicleSensors(random.Random(rng.getrandbits(32)), cfg.sensors, cfg.step_s)
        self.driver = Driver(random.Random(rng.getrandbits(32)), cfg.driver)
        self.ids = PseudonymRotator(rng.getrandbits(32), interval_s=300.0)
        self.ctl: Optional[BeamController] = BeamController(cfg.params, roadmap=roadmap) if equipped else None
        self.lsens = LevelSensors(random.Random(rng.getrandbits(32)), cfg.levels, cfg.step_s) if equipped else None
        self.beam_high = True          # night, high beam on until told otherwise
        self.prev_heading: Optional[float] = None
        self.own: Optional[OwnState] = None
        self.next_tx = 0.0
        self.vetoed = False            # was DIPPED after the last control step


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _start_sumo(cfg: SimConfig, net: str, routes: str):
    common = ["-n", net, "-r", routes, "--step-length", str(cfg.step_s),
              "--seed", str(cfg.seed), "--no-warnings", "true"]
    if not cfg.gui:
        traci.start([sumolib.checkBinary("sumo")] + common + ["--no-step-log", "true"])
        return None
    port = _free_port()
    proc = subprocess.Popen(
        [sumolib.checkBinary("sumo-gui")] + common +
        ["--remote-port", str(port), "--num-clients", "1", "--start", "--delay", str(cfg.gui_delay_ms),
         "--window-size", "1100,700"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for _ in range(100):
        try:
            traci.init(port)
            return proc
        except Exception:
            time.sleep(0.2)
    proc.terminate()
    raise RuntimeError("could not connect to sumo-gui")


def _oncoming_truth(me: Tuple[float, float, float], others: Dict[str, Tuple[float, float, float]],
                    exclude: str) -> Tuple[Optional[float], Optional[float]]:
    """True range of the nearest oncoming vehicle ahead, and of the nearest one just passed."""
    x, y, h = me
    fx, fy = math.sin(math.radians(h)), math.cos(math.radians(h))
    rx_, ry_ = math.cos(math.radians(h)), -math.sin(math.radians(h))
    ahead = behind = None
    for oid, (ox, oy, oh) in others.items():
        if oid == exclude or heading_diff(h, oh) < 150.0:
            continue
        dx, dy = ox - x, oy - y
        lon, lat = dx * fx + dy * fy, dx * rx_ + dy * ry_
        if abs(lat) > 20.0:
            continue
        r = math.hypot(dx, dy)
        if lon > 0:
            ahead = r if ahead is None else min(ahead, r)
        elif r < 300.0:
            behind = r if behind is None else min(behind, r)
    return ahead, behind


def _spoof_packet(sp: Spoof, t: float, seed: int, captured: List[Packet]) -> Optional[Packet]:
    uid = f"spoof-{sp.kind}-{seed}"
    if sp.kind == "replay":
        return captured[0] if captured else None
    along = sp.speed * (t - sp.t_start) if sp.kind in ("moving", "fast") else 0.0
    x = sp.x + along * math.sin(math.radians(sp.heading))
    y = sp.y + along * math.cos(math.radians(sp.heading))
    lat, lon = local_to_latlon(LAT0, LON0, x, y)
    speed = 150.0 if sp.kind == "fast" else sp.speed
    return Packet(uid, t, lat, lon, speed, sp.heading, 0.0, True, "wheel")


def _apply_action(kind: str, vid: str, value: float, dur: float) -> None:
    if kind == "slow":
        if value > traci.vehicle.getMaxSpeed(vid):
            traci.vehicle.setMaxSpeed(vid, value)
        traci.vehicle.slowDown(vid, value, dur)
    elif kind == "speed":
        traci.vehicle.setSpeed(vid, value)
    else:
        raise ValueError(f"unknown action {kind!r}")


def _draw(agents: Dict[str, _Agent], truth, drawn: set) -> None:
    """GUI only: colour by beam state, draw a beam cone."""
    for vid, a in agents.items():
        if vid not in truth:
            continue
        x, y, h, _ = truth[vid]
        colour = (60, 120, 255, 255) if a.beam_high else (255, 200, 0, 255)
        traci.vehicle.setColor(vid, colour)
        length, half = (70.0, 10.0) if a.beam_high else (25.0, 18.0)
        pts = [(x, y)] + [(x + length * math.sin(math.radians(h + d)), y + length * math.cos(math.radians(h + d)))
                          for d in (-half, 0.0, half)]
        pid = f"beam_{vid}"
        fill = (60, 120, 255, 70) if a.beam_high else (255, 200, 0, 70)
        if pid in drawn:
            traci.polygon.setShape(pid, pts)
            traci.polygon.setColor(pid, fill)
        else:
            traci.polygon.add(pid, pts, fill, fill=True, layer=5)
            drawn.add(pid)


def _frame(truth) -> None:
    """GUI only: keep all vehicles in view (for the demo recording)."""
    xs = [v[0] for v in truth.values()]
    ys = [v[1] for v in truth.values()]
    if not xs:
        return
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    half = max(150.0, (max(xs) - min(xs)) / 2 + 60.0, (max(ys) - min(ys)) / 2 + 60.0)
    traci.gui.setBoundary("View #0", cx - half * 1.5, cy - half, cx + half * 1.5, cy + half)


def run(cfg: SimConfig) -> Trace:
    rng = random.Random(cfg.seed)
    os.makedirs(os.path.join(cfg.workdir, "scenarios"), exist_ok=True)
    workdir = tempfile.mkdtemp(prefix=f"{cfg.scenario}-s{cfg.seed}-", dir=os.path.join(cfg.workdir, "scenarios"))
    sc = build(cfg.scenario, workdir, seed=cfg.seed, **dict(cfg.scenario_args))
    channel = Channel(random.Random(rng.getrandbits(32)), cfg.channel)
    trace = Trace(cfg)
    roadmap = None
    if cfg.use_map and sc.graph:
        with open(sc.graph) as fh:
            roadmap = RoadGraph(json.load(fh))
        if cfg.map_offset_m:
            ang = random.Random(f"{cfg.seed}-map-offset").uniform(0, 2 * math.pi)
            roadmap = roadmap.shifted(cfg.map_offset_m * math.cos(ang), cfg.map_offset_m * math.sin(ang))
    agents: Dict[str, _Agent] = {}
    drawn: set = set()
    fired: set = set()
    captured: List[Packet] = []
    zs: Dict[str, float] = {}             # TRUE height of each vehicle, m
    lvl = dict(sc.edge_levels or {})
    proc = _start_sumo(cfg, sc.net, sc.routes)
    tx_period = 1.0 / cfg.channel.tx_hz
    dt = cfg.step_s
    try:
        while True:
            traci.simulationStep()
            t = round(traci.simulation.getTime(), 6)
            for vid in traci.simulation.getDepartedIDList():
                traci.vehicle.subscribe(vid, [tc.VAR_POSITION, tc.VAR_ANGLE, tc.VAR_SPEED, tc.VAR_ROAD_ID])
            res = traci.vehicle.getAllSubscriptionResults()    # one round trip for every vehicle
            ids = list(res)
            if t > sc.end_time or (not ids and traci.simulation.getMinExpectedNumber() == 0):
                break
            for i, (ta, avid, akind, aval, adur) in enumerate(sc.actions):
                if i not in fired and t + 1e-9 >= ta and avid in res:
                    fired.add(i)
                    _apply_action(akind, avid, aval, adur)
            truth: Dict[str, Tuple[float, float, float, float]] = {}
            for vid in ids:
                r = res[vid]
                (x, y) = r[tc.VAR_POSITION]
                truth[vid] = (x, y, r[tc.VAR_ANGLE], r[tc.VAR_SPEED])
                edge = r[tc.VAR_ROAD_ID]
                if edge in lvl:
                    zs[vid] = lvl[edge] * cfg.level_height_m
                elif not edge.startswith(":"):         # inside a junction keep the last height
                    zs[vid] = 0.0
                zs.setdefault(vid, 0.0)
                if vid not in agents:
                    # Nested assignment: equipped at penetration p implies equipped at any p' > p.
                    u = random.Random(f"{cfg.seed}-{vid}-equip").random()
                    agents[vid] = _Agent(vid, cfg.system and u < cfg.penetration, cfg, roadmap)

            # 1. measure own state, 2. transmit
            positions = {v: (truth[v][0], truth[v][1]) for v in ids}
            for vid in ids:
                a = agents[vid]
                x, y, h, v = truth[vid]
                yaw = 0.0 if a.prev_heading is None else ((h - a.prev_heading + 180) % 360 - 180) / dt
                a.prev_heading = h
                nx, ny, nh, ns, nyaw = a.sensors.measure(x, y, h, v, yaw)
                lat, lon = local_to_latlon(LAT0, LON0, nx, ny)
                baro = a.lsens.baro_height(zs[vid]) if (a.equipped and cfg.levels.baro) else None
                a.own = OwnState(t, lat, lon, ns, nh, nyaw, baro)
                if a.equipped and t + 1e-9 >= a.next_tx:
                    a.next_tx = t + tx_period
                    pkt = Packet(a.ids.id_at(t), t, lat, lon, ns, nh, nyaw, a.beam_high, "wheel", elevation_m=baro)
                    trace.pseudonyms[pkt.vehicle_id] = vid
                    if len(captured) < 1 and t > 5.0:
                        captured.append(pkt)
                    channel.broadcast(t, vid, pkt, positions)

            # 2b. attackers
            for k, sp in enumerate(cfg.spoofs):
                if sp.t_start <= t < sp.t_end and (t + 1e-9) % tx_period < dt:
                    fake = _spoof_packet(sp, t, k, captured)
                    if fake is None:
                        continue
                    for rid, r in agents.items():
                        if rid in truth and r.equipped and r.own is not None \
                                and math.hypot(truth[rid][0] - sp.x, truth[rid][1] - sp.y) <= sp.range_m:
                            r.ctl.on_packet(fake, r.own, t)

            # 3. deliver
            for rid, pkt in channel.pop_due(t):
                r = agents.get(rid)
                if r is not None and r.equipped and r.own is not None:
                    aoa = None
                    src = trace.pseudonyms.get(pkt.vehicle_id)
                    if cfg.levels.aoa and src in truth and rid in truth:
                        gr = math.hypot(truth[src][0] - truth[rid][0], truth[src][1] - truth[rid][1])
                        aoa = r.lsens.aoa_deg(zs[src] - zs[rid], gr)
                    r.ctl.on_packet(pkt, r.own, t, aoa_deg=aoa)

            # 4. driver + controller
            others = {v: (truth[v][0], truth[v][1], truth[v][2]) for v in ids}
            for vid in ids:
                a = agents[vid]
                x, y, h, v = truth[vid]
                ahead, behind = _oncoming_truth((x, y, h), others, vid)
                request = a.driver.request_high(ahead, behind)
                if a.equipped:
                    # A human only reacts to oncoming traffic they can see: nothing within view = no reason for the veto.
                    visible = ahead if ahead is not None and ahead <= VIEW_RANGE_M else None
                    press = a.driver.wants_override(a.vetoed, visible, dt)
                    d = a.ctl.step(t, a.own, Inputs(request_high=request, override=press,
                                                    ambient_lux=cfg.ambient_lux))
                    a.beam_high, state = d.output_high, d.state.value
                    a.vetoed = d.state is State.DIPPED
                else:
                    a.beam_high, state = request, "plain"
                trace.rows.append(Row(t, vid, x, y, h, v, a.beam_high, state, a.equipped, zs[vid]))
            if cfg.gui:
                _draw(agents, truth, drawn)
                _frame(truth)
                if any(abs(t - st) < dt / 2 for st in cfg.screenshots):
                    os.makedirs(cfg.workdir, exist_ok=True)
                    time.sleep(0.3)
                    traci.gui.screenshot("View #0", os.path.abspath(
                        os.path.join(cfg.workdir, f"gui_{cfg.scenario}_{t:05.1f}s.png")))
                    time.sleep(0.3)
    finally:
        if cfg.gui and cfg.gui_hold_s > 0:
            time.sleep(cfg.gui_hold_s)
        try:
            traci.close()
        except Exception:
            pass
        if proc is not None:
            proc.terminate()
        shutil.rmtree(workdir, ignore_errors=True)

    for vid, a in agents.items():
        if a.ctl is not None:
            trace.events[vid] = list(a.ctl.events)
            for k, n in a.ctl.stats.items():
                trace.stats[k] = trace.stats.get(k, 0) + n
    trace.stats["packets_sent"], trace.stats["packets_delivered"] = channel.sent, channel.delivered
    return trace
