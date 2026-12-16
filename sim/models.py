"""Sensor, channel and driver models for the simulation (spec section 12).

Everything is seeded: pass a `random.Random` built from an explicit seed.
All numbers here are PLACEHOLDERS [P] to be tuned; none are validated figures.
Nothing in this file imports SUMO.
"""

import heapq
import math
import random
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


# ----------------------------------------------------------------- sensors
class AR1Noise:
    """Correlated (Gauss-Markov) noise: real GPS error drifts, it is not white."""

    def __init__(self, rng: random.Random, sigma: float, tau: float, dt: float):
        self.rng = rng
        self.phi = math.exp(-dt / tau) if tau > 0 else 0.0
        self.drive = sigma * math.sqrt(max(0.0, 1.0 - self.phi ** 2))
        self.x = rng.gauss(0.0, sigma)

    def step(self) -> float:
        self.x = self.phi * self.x + self.rng.gauss(0.0, self.drive)
        return self.x


@dataclass(frozen=True)
class SensorConfig:
    gps_sigma_m: float = 3.0          # [P] correlated position error, 1 sigma
    gps_tau_s: float = 30.0           # [P] correlation time of that error
    gps_white_m: float = 0.5          # [P] extra white position noise
    heading_sigma_deg: float = 2.0    # [P] GPS course noise at speed
    heading_low_speed_ms: float = 3.0  # [P] below this GPS course is unreliable
    heading_low_sigma_deg: float = 25.0  # [P]
    speed_scale_sigma: float = 0.015  # [P] per-vehicle wheel-speed scale error (1 sigma)
    speed_white_ms: float = 0.1       # [P]
    yaw_bias_sigma_dps: float = 0.2   # [P] per-vehicle yaw-rate bias
    yaw_white_dps: float = 0.3        # [P]
    perfect: bool = False             # ground truth, for debugging and baselines


class VehicleSensors:
    """Noisy measurements of one vehicle's true state."""

    def __init__(self, rng: random.Random, cfg: SensorConfig, dt: float):
        self.rng, self.cfg = rng, cfg
        self.east = AR1Noise(rng, cfg.gps_sigma_m, cfg.gps_tau_s, dt)
        self.north = AR1Noise(rng, cfg.gps_sigma_m, cfg.gps_tau_s, dt)
        self.speed_scale = 1.0 + rng.gauss(0.0, cfg.speed_scale_sigma)
        self.yaw_bias = rng.gauss(0.0, cfg.yaw_bias_sigma_dps)

    def measure(self, x: float, y: float, heading: float, speed: float,
                yaw_rate: float) -> Tuple[float, float, float, float, float]:
        """Returns noisy (x, y, heading_deg, wheel_speed, yaw_rate_dps)."""
        c, r = self.cfg, self.rng
        if c.perfect:
            return x, y, heading, speed, yaw_rate
        nx = x + self.east.step() + r.gauss(0.0, c.gps_white_m)
        ny = y + self.north.step() + r.gauss(0.0, c.gps_white_m)
        sh = c.heading_low_sigma_deg if speed < c.heading_low_speed_ms else c.heading_sigma_deg
        nh = (heading + r.gauss(0.0, sh)) % 360.0
        ns = max(0.0, speed * self.speed_scale + r.gauss(0.0, c.speed_white_ms))
        nyaw = yaw_rate + self.yaw_bias + r.gauss(0.0, c.yaw_white_dps)
        return nx, ny, nh, ns, nyaw


# ------------------------------------------------------- level sensors
@dataclass(frozen=True)
class LevelSensorConfig:
    """Barometer and vertical antenna pair. ALL numbers are placeholders [P], chosen to ask 'how much error can
    the level gate tolerate', not measured from hardware. No radio propagation is modelled."""
    baro: bool = False                # every equipped module carries a barometer (and broadcasts its height)
    aoa: bool = False                 # every equipped module has a vertical antenna pair
    baro_offset_sigma_m: float = 1.5  # [P] per-unit sensor offset, 1 sigma (not removed by the module)
    baro_drift_sigma_m: float = 0.5   # [P] slow drift (pressure change, air flow, HVAC), 1 sigma
    baro_drift_tau_s: float = 120.0   # [P]
    baro_white_m: float = 0.2         # [P]
    aoa_multipath_sigma_deg: float = 2.0   # [P] slow angle error from road and body reflections, 1 sigma
    aoa_multipath_tau_s: float = 5.0       # [P]
    aoa_pitch_sigma_deg: float = 0.5       # [P] residual body pitch after IMU compensation
    aoa_pitch_tau_s: float = 2.0           # [P]
    aoa_white_deg: float = 1.0             # [P] per-measurement noise
    baro_extra_offset_m: float = 0.0       # test knob: add this to EVERY unit's offset (a common bias is harmless;
    baro_bad_fraction: float = 0.0         # test knob: this share of units get an extra 'bad_offset_m'
    baro_bad_offset_m: float = 10.0        # [P] a faulty barometer


class LevelSensors:
    """One vehicle's barometer and antenna-angle measurement errors."""

    def __init__(self, rng: random.Random, cfg: LevelSensorConfig, dt: float):
        self.rng, self.cfg = rng, cfg
        self.offset = rng.gauss(0.0, cfg.baro_offset_sigma_m) + cfg.baro_extra_offset_m
        if rng.random() < cfg.baro_bad_fraction:
            self.offset += cfg.baro_bad_offset_m
        self.drift = AR1Noise(rng, cfg.baro_drift_sigma_m, cfg.baro_drift_tau_s, dt)
        self.multipath = AR1Noise(rng, cfg.aoa_multipath_sigma_deg, cfg.aoa_multipath_tau_s, dt)
        self.pitch = AR1Noise(rng, cfg.aoa_pitch_sigma_deg, cfg.aoa_pitch_tau_s, dt)
        self._t_drift = None

    def baro_height(self, true_height_m: float) -> float:
        return true_height_m + self.offset + self.drift.step() + self.rng.gauss(0.0, self.cfg.baro_white_m)

    def aoa_deg(self, true_dz_m: float, ground_range_m: float) -> float:
        """Measured elevation angle of a signal from a transmitter true_dz_m above (+) or below (-) us."""
        true = math.degrees(math.atan2(true_dz_m, max(ground_range_m, 1e-6)))
        return true + self.multipath.step() + self.pitch.step() + self.rng.gauss(0.0, self.cfg.aoa_white_deg)


# ----------------------------------------------------------------- channel
@dataclass(frozen=True)
class ChannelConfig:
    tx_hz: float = 10.0               # [P] packets per second per vehicle (spec: 5-10 Hz)
    range_m: float = 500.0            # [P] radio range
    loss_base: float = 0.05           # [P] packet loss at short range
    edge_frac: float = 0.7            # [P] loss rises linearly from this fraction of range to 1.0 at range
    latency_s: float = 0.02           # [P]
    jitter_s: float = 0.01            # [P]
    blackouts: Tuple[Tuple[float, float], ...] = ()   # (t_start, t_end) windows when nothing is delivered


class Channel:
    """Broadcast radio: loss, latency, limited range, optional blackouts."""

    def __init__(self, rng: random.Random, cfg: ChannelConfig):
        self.rng, self.cfg = rng, cfg
        self._heap: List[Tuple[float, int, str, object]] = []
        self._n = 0
        self.sent = 0
        self.delivered = 0

    def loss_prob(self, dist: float) -> float:
        c = self.cfg
        if dist > c.range_m:
            return 1.0
        edge = c.edge_frac * c.range_m
        extra = 0.0 if dist <= edge else (dist - edge) / (c.range_m - edge)
        return min(1.0, c.loss_base + (1.0 - c.loss_base) * extra)

    def broadcast(self, t: float, sender: str, packet, positions: Dict[str, Tuple[float, float]]) -> None:
        """positions: TRUE positions (the radio does not care about GPS error)."""
        self.sent += 1
        if any(a <= t < b for a, b in self.cfg.blackouts):
            return
        sx, sy = positions[sender]
        for rid, (rx, ry) in positions.items():
            if rid == sender:
                continue
            if self.rng.random() < self.loss_prob(math.hypot(rx - sx, ry - sy)):
                continue
            due = t + self.cfg.latency_s + self.rng.random() * self.cfg.jitter_s
            self._n += 1
            heapq.heappush(self._heap, (due, self._n, rid, packet))

    def pop_due(self, t: float):
        out = []
        while self._heap and self._heap[0][0] <= t + 1e-9:
            _, _, rid, pkt = heapq.heappop(self._heap)
            self.delivered += 1
            out.append((rid, pkt))
        return out


# ------------------------------------------------------------------ driver
@dataclass(frozen=True)
class DriverConfig:
    """What the human does with the high-beam stalk.

    Baseline (no system) behaviour is NOT yet backed by a cited source (open
    item in the spec). 'never' is the worst case: high beam stays on.
    """
    mode: str = "never"                # 'never' | 'fixed' | 'normal': when drivers dip for an oncoming vehicle
    dip_distance_m: float = 100.0      # [P] for 'fixed', mean for 'normal'
    dip_sigma_m: float = 40.0          # [P] for 'normal'
    restore_after_m: float = 30.0      # [P] drivers restore this far after passing
    # Impatience: a driver who sits on the system's low beam for this long with NO oncoming
    # vehicle ahead presses the override gesture. None = never overrides. [P], not measured.
    impatient_s: Optional[float] = None


class Driver:
    def __init__(self, rng: random.Random, cfg: DriverConfig):
        self.cfg = cfg
        if cfg.mode == "never":
            self.dip_at: Optional[float] = None
        elif cfg.mode == "fixed":
            self.dip_at = cfg.dip_distance_m
        elif cfg.mode == "normal":
            self.dip_at = max(10.0, rng.gauss(cfg.dip_distance_m, cfg.dip_sigma_m))
        else:
            raise ValueError(f"unknown driver mode {cfg.mode}")
        self._dipped = False
        self._vetoed_idle_s = 0.0

    def wants_override(self, vetoed: bool, oncoming_ahead: Optional[float], dt: float) -> bool:
        """True on the step the driver loses patience with an unjustified veto."""
        if self.cfg.impatient_s is None:
            return False
        if vetoed and oncoming_ahead is None:
            self._vetoed_idle_s += dt
            if self._vetoed_idle_s >= self.cfg.impatient_s - 1e-9:
                self._vetoed_idle_s = 0.0
                return True
        else:
            self._vetoed_idle_s = 0.0
        return False

    def request_high(self, nearest_oncoming_ahead: Optional[float], nearest_oncoming_behind: Optional[float]) -> bool:
        """Takes TRUE distances (a human sees the other car): ahead = approaching oncoming
        vehicle's range, behind = a vehicle just passed. Returns the stalk position."""
        if self.dip_at is None:
            return True
        if nearest_oncoming_ahead is not None and nearest_oncoming_ahead <= self.dip_at:
            self._dipped = True
        elif self._dipped and nearest_oncoming_behind is not None \
                and nearest_oncoming_behind > self.cfg.restore_after_m:
            self._dipped = False
        elif self._dipped and nearest_oncoming_ahead is None and nearest_oncoming_behind is None:
            self._dipped = False
        return not self._dipped


# ------------------------------------------------------------------ attacker
@dataclass(frozen=True)
class Spoof:
    """A roadside transmitter injecting fake packets at 10 Hz into every equipped vehicle within range.

    kind 'moving'  a phantom oncoming vehicle: consistent position, speed and heading (hard to detect)
    kind 'static'  claims to be moving but its position never changes (a stopped phantom)
    kind 'replay'  re-sends the first genuine packet it heard from anybody, unchanged
    kind 'fast'    claims an impossible speed
    """
    kind: str
    t_start: float
    t_end: float
    x: float = 800.0
    y: float = 0.0
    heading: float = 270.0
    speed: float = 20.0
    range_m: float = 600.0
