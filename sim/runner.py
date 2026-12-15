"""TraCI runner: drives SUMO, runs one BeamController per equipped vehicle, and
records a trace for the metrics stage.

This is the only module (with scenarios.py) that touches SUMO. The core logic
in v2v/ receives plain noisy inputs, exactly as it would from real sensors.

GUI note: sumo-gui must be started as a separate process with --start and an
explicit --remote-port, then connected with traci.init(); traci.start() with
sumo-gui hangs on this setup.
"""

import math
import os
import random
import socket
import subprocess
import time
from dataclasses import dataclass, field, replace
from typing import Dict, List, Optional, Tuple

import sumolib
import traci

from v2v.beam_fsm import BeamController, Event, Inputs, State
from v2v.geometry import OwnState, local_to_latlon, heading_diff
from v2v.packet import Packet, PseudonymRotator
from v2v.params import Params
from sim.models import (Channel, ChannelConfig, Driver, DriverConfig, SensorConfig, VehicleSensors)
from sim.scenarios import build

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
    scenario_args: Tuple[Tuple[str, float], ...] = ()
    gui: bool = False
    gui_delay_ms: int = 60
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


@dataclass
class Trace:
    cfg: SimConfig
    rows: List[Row] = field(default_factory=list)
    events: Dict[str, List[Event]] = field(default_factory=dict)
    stats: Dict[str, int] = field(default_factory=dict)


class _Agent:
    def __init__(self, vid: str, equipped: bool, cfg: SimConfig, rng: random.Random):
        self.vid = vid
        self.equipped = equipped
        self.sensors = VehicleSensors(random.Random(rng.getrandbits(32)), cfg.sensors, cfg.step_s)
        self.driver = Driver(random.Random(rng.getrandbits(32)), cfg.driver)
        self.ids = PseudonymRotator(rng.getrandbits(32), interval_s=300.0)
        self.ctl: Optional[BeamController] = BeamController(cfg.params) if equipped else None
        self.beam_high = True          # night, high beam on until told otherwise
        self.prev_heading: Optional[float] = None
        self.own: Optional[OwnState] = None
        self.next_tx = 0.0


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
    workdir = os.path.join(cfg.workdir, "scenarios", cfg.scenario)
    sc = build(cfg.scenario, workdir, **dict(cfg.scenario_args))
    channel = Channel(random.Random(rng.getrandbits(32)), cfg.channel)
    trace = Trace(cfg)
    agents: Dict[str, _Agent] = {}
    drawn: set = set()
    proc = _start_sumo(cfg, sc.net, sc.routes)
    tx_period = 1.0 / cfg.channel.tx_hz
    dt = cfg.step_s
    try:
        while True:
            traci.simulationStep()
            t = round(traci.simulation.getTime(), 6)
            ids = list(traci.vehicle.getIDList())
            if t > sc.end_time or (not ids and t > 1.0):
                break
            truth: Dict[str, Tuple[float, float, float, float]] = {}
            for vid in ids:
                x, y = traci.vehicle.getPosition(vid)
                truth[vid] = (x, y, traci.vehicle.getAngle(vid), traci.vehicle.getSpeed(vid))
                if vid not in agents:
                    equipped = cfg.system and rng.random() < cfg.penetration
                    agents[vid] = _Agent(vid, equipped, cfg, rng)

            # 1. measure own state, 2. transmit
            positions = {v: (truth[v][0], truth[v][1]) for v in ids}
            for vid in ids:
                a = agents[vid]
                x, y, h, v = truth[vid]
                yaw = 0.0 if a.prev_heading is None else ((h - a.prev_heading + 180) % 360 - 180) / dt
                a.prev_heading = h
                nx, ny, nh, ns, nyaw = a.sensors.measure(x, y, h, v, yaw)
                lat, lon = local_to_latlon(LAT0, LON0, nx, ny)
                a.own = OwnState(t, lat, lon, ns, nh, nyaw)
                if a.equipped and t + 1e-9 >= a.next_tx:
                    a.next_tx = t + tx_period
                    pkt = Packet(a.ids.id_at(t), t, lat, lon, ns, nh, nyaw, a.beam_high, "wheel")
                    channel.broadcast(t, vid, pkt, positions)

            # 3. deliver
            for rid, pkt in channel.pop_due(t):
                r = agents.get(rid)
                if r is not None and r.equipped and r.own is not None:
                    r.ctl.on_packet(pkt, r.own, t)

            # 4. driver + controller
            others = {v: (truth[v][0], truth[v][1], truth[v][2]) for v in ids}
            for vid in ids:
                a = agents[vid]
                x, y, h, v = truth[vid]
                ahead, behind = _oncoming_truth((x, y, h), others, vid)
                request = a.driver.request_high(ahead, behind)
                if a.equipped:
                    d = a.ctl.step(t, a.own, Inputs(request_high=request, ambient_lux=cfg.ambient_lux))
                    a.beam_high, state = d.output_high, d.state.value
                else:
                    a.beam_high, state = request, "plain"
                trace.rows.append(Row(t, vid, x, y, h, v, a.beam_high, state, a.equipped))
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
        try:
            traci.close()
        except Exception:
            pass
        if proc is not None:
            proc.terminate()

    for vid, a in agents.items():
        if a.ctl is not None:
            trace.events[vid] = list(a.ctl.events)
            for k, n in a.ctl.stats.items():
                trace.stats[k] = trace.stats.get(k, 0) + n
    trace.stats["packets_sent"], trace.stats["packets_delivered"] = channel.sent, channel.delivered
    return trace
