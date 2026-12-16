"""Beam state machine (spec sections 9-11).

States: GATED_OFF, HIGH_ALLOWED, DIPPED, SUSPENDED.

Design rules enforced here:
* Veto-only: output_high = driver requests high AND state != DIPPED. The
  controller can never turn high beam on by itself.
* Driver wins: an override (rising edge) suspends the system for `suspension_s`.
* Fail-safe is pass-through: module fault or invalid GPS means the driver's
  request goes straight to the beam. Engagement memory is kept so that a short
  glitch does not cost a re-confirmation delay.
* Soft gates (daylight, low own speed) have hysteresis and never lift the veto
  during an engaged encounter (a speed drop or a lit patch of road must not
  put high beam onto an oncoming driver).
* Early release is the harmful error. While packets arrive, release is decided
  by MEASURED evidence for EVERY engaged track: the vehicle has been seen to
  pass and the measured separation has reached `gap_needed`. The estimated
  crossing time + allowance is only a FALLBACK for lost packets, with
  extrapolation capped at `max_extrapolate`.
* A track that stops being oncoming without passing (U-turn, turn-off, lock-step
  on a parallel road) is dropped after `irrelevant_hold` so the veto cannot
  stick forever.
* Packets are validated (age, order, plausibility) before they touch a track.

The controller never imports SUMO. Feed it packets with on_packet() and call
step() once per control tick.
"""

import math
from collections import Counter
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, List, Optional

from .geometry import OwnState, compute_relative, latlon_to_local
from .packet import Packet
from .roadmap import MapMatch, MatchState, RoadGraph
from . import levelgate
from .params import Params
from .tracker import Track, TrackManager
from .trigger import allowance, dip_range, is_oncoming, trigger_condition


class State(Enum):
    GATED_OFF = "gated_off"
    HIGH_ALLOWED = "high_allowed"
    DIPPED = "dipped"
    SUSPENDED = "suspended"


@dataclass(frozen=True)
class Event:
    """One entry of the decision log: what the module decided and why.

    kinds: 'dip', 'map_gate' (a vehicle ruled out by the map), 'track_clear' (one track no longer needs the veto), 'release'
    (the beam is actually released, after every track is clear), 'state',
    'override', 'reject'.
    The metrics stage joins these with simulator ground truth.
    """
    t: float
    kind: str
    vehicle_id: Optional[str] = None
    detail: Dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class Inputs:
    request_high: bool              # driver's high-beam request (stalk position)
    override: bool = False          # deliberate override gesture (NOT flash-to-pass); edge-detected here
    ambient_lux: float = 0.0
    gps_valid: bool = True
    module_ok: bool = True


@dataclass(frozen=True)
class Decision:
    output_high: bool
    state: State
    reason: str
    suspended_remaining: float = 0.0


class BeamController:
    def __init__(self, params: Optional[Params] = None, own_id: Optional[str] = None,
                 roadmap: Optional[RoadGraph] = None):
        self.p = params or Params()
        self.roadmap = roadmap                # optional map layer; None = pure geometry
        self._own_ms = MatchState()
        self._own_cache: Optional[tuple] = None
        self.own_id = own_id
        self.tracks = TrackManager()
        self.state = State.GATED_OFF
        self.stats: Counter = Counter()      # rejected-packet counters, by reason
        self.events: List[Event] = []        # decision log
        self._suspended_until: Optional[float] = None
        self._prev_override = False
        self._susp_start = 0.0
        self._susp_ids: set = set()           # tracks that were ahead when the driver overrode
        self._susp_irrelevant: Dict[str, float] = {}
        self._speed_gated = False
        self._light_gated = False

    # ------------------------------------------------------------------ input
    def _relative(self, t: Track, own: OwnState, now: float):
        """compute_relative memoised per (track packet, own state, time): the same
        geometry is needed by on_packet, the engage check and the release check
        within one step."""
        c = t.rel_cache
        if c is not None and c[0] is t.packet and c[1] is own and c[2] == now:
            return c[3]
        rel = compute_relative(own, t.packet, now)
        t.rel_cache = (t.packet, own, now, rel)
        return rel

    def on_packet(self, pkt: Packet, own: OwnState, now: float, aoa_deg: Optional[float] = None) -> None:
        """aoa_deg: elevation angle of this packet's signal as measured by the module's vertical antenna pair
        (None = no such sensor)."""
        if pkt.vehicle_id == self.own_id:
            return
        reason = self._reject_reason(pkt, now)
        if reason:
            self.stats[reason] += 1
            self.events.append(Event(now, "reject", pkt.vehicle_id, {"reason": reason}))
            return
        t = self.tracks.update(pkt, now)
        if self.roadmap is not None:
            self._update_map_gate(t, pkt, own, now, aoa_deg)
        rel = self._relative(t, own, now)
        if trigger_condition(rel, self.p) and not t.map_gated:
            t.confirm_count += 1
        else:
            t.confirm_count = 0
        if t.engaged:
            self._update_release(t, rel, now)

    def _own_match(self, own: OwnState) -> Optional[MapMatch]:
        c = self._own_cache
        if c is not None and c[0] is own:
            return c[1]
        heading = own.heading if own.speed >= self.p.map_min_speed else None   # GPS course is unreliable when slow
        m = self.roadmap.match(own.lat, own.lon, heading, self._own_ms, self.p)
        self._own_cache = (own, m)
        return m

    def _update_map_gate(self, t: Track, pkt: Packet, own: OwnState, now: float, aoa_deg: Optional[float] = None) -> None:
        """Map layer: rule a vehicle out only if the map is SURE it is on another, unconnected level
        (flyover over road) for map_confirm packets in a row. Doubt means no gating (geometry decides)."""
        if t.map_state is None:
            t.map_state = MatchState()
        heading = pkt.heading if pkt.speed >= self.p.map_min_speed else None
        other = self.roadmap.match(pkt.lat, pkt.lon, heading, t.map_state, self.p)
        map_sep = self.roadmap.grade_separated(self._own_match(own), other, self.p)
        if t.level_state is None:
            t.level_state = levelgate.LevelState()
        rel = self._relative(t, own, now)
        verdict = levelgate.update(t.level_state, self.p, own.baro_m, pkt.elevation_m, aoa_deg, rel.range)
        if levelgate.gate_allows(map_sep, verdict, self.p, own.baro_m is not None or aoa_deg is not None):
            t.map_sep_count += 1
        else:
            t.map_sep_count = 0
        if map_sep and verdict.physical != levelgate.SEPARATED and t.map_sep_count == 0:
            self.stats["level_disagree"] += 1     # the map said 'other level' but the sensors did not confirm: geometry decides
        was = t.map_gated
        t.map_gated = t.map_sep_count >= self.p.map_confirm
        if t.map_gated and not t.map_gate_logged:
            t.map_gate_logged = True
            self.events.append(Event(now, "map_gate", t.vehicle_id, {"own_way": self._own_ms.way_id, "other_way": t.map_state.way_id,
                                                                  "baro": verdict.baro, "aoa": verdict.aoa, "dh_baro": verdict.dh_baro, "dh_aoa": verdict.dh_aoa}))
        if was and not t.map_gated:
            t.map_gate_logged = False

    def _reject_reason(self, pkt: Packet, now: float) -> str:
        """Age, order and plausibility checks (spec 8.1 / 11). '' = accept."""
        p = self.p
        if now - pkt.timestamp > p.max_packet_age:
            return "too_old"
        if pkt.timestamp - now > p.max_clock_skew:
            return "from_future"
        if pkt.speed > p.v_max_plausible:
            return "implausible_speed"
        t = self.tracks.get(pkt.vehicle_id)
        if t is None:
            return ""
        prev = t.packet
        if pkt.timestamp <= prev.timestamp:
            return "out_of_order"          # replay, duplicate or reordering
        dt = pkt.timestamp - prev.timestamp
        x, y = latlon_to_local(prev.lat, prev.lon, pkt.lat, pkt.lon)
        if math.hypot(x, y) > p.v_max_plausible * dt + p.jump_slack:
            t.reject_streak += 1
            if t.reject_streak < p.max_consecutive_rejects:
                return "implausible_jump"
            # Persistent: assume the vehicle really is there (avoid lock-out).
        t.reject_streak = 0
        return ""

    # ------------------------------------------------------------------- step
    def step(self, now: float, own: OwnState, inp: Inputs) -> Decision:
        prev = self.state
        d = self._step(now, own, inp)
        if d.state != prev:
            self.events.append(Event(now, "state", None,
                                     {"from": prev.value, "to": d.state.value, "reason": d.reason}))
        return d

    def _step(self, now: float, own: OwnState, inp: Inputs) -> Decision:
        p = self.p
        self.tracks.prune(now, p.packet_timeout + p.max_extrapolate + 1.0)
        override_edge = inp.override and not self._prev_override
        self._prev_override = inp.override

        hard = self._hard_gate_reason(inp)
        if hard:                         # fail-safe: pass-through, keep memory
            self.state = State.GATED_OFF
            return Decision(inp.request_high, self.state, hard)

        soft = self._soft_gate_reason(own, inp)
        if soft == "low own speed" and self._facing_close(own, now):
            soft = ""        # an oncoming or facing vehicle within d_min blinds us even when we crawl or stand
        if soft and not self.tracks.engaged():
            self.state = State.GATED_OFF
            return Decision(inp.request_high, self.state, soft)
        # (an engaged encounter is finished even if a soft gate has closed)

        if override_edge:
            self._reset_engagement()
            self._suspended_until = now + p.suspension_s
            self._susp_start = now
            self._susp_irrelevant = {}
            self._susp_ids = {t.vehicle_id for t in self.tracks.all()
                              if now - t.rx_time <= p.packet_timeout and self._relative(t, own, now).longitudinal > 0.0}
            self.events.append(Event(now, "override", None, {"suspended_until": self._suspended_until,
                                                             "tracked": len(self._susp_ids)}))

        if self._suspended_until is not None and now < self._suspended_until and p.suspension_adaptive:
            why = self._suspension_end_reason(own, now)
            if why:
                self.events.append(Event(now, "suspension_end", None, {"how": why}))
                self._suspended_until = None
        if self._suspended_until is not None and now < self._suspended_until:
            self.state = State.SUSPENDED
            return Decision(inp.request_high, self.state, "driver override",
                            self._suspended_until - now)

        # Not gated, not suspended.
        if self.state in (State.GATED_OFF, State.SUSPENDED):
            self.state = State.HIGH_ALLOWED
            self._suspended_until = None

        for t in self.tracks.all():
            if not t.engaged and self._is_triggering(t, own, now):
                t.engaged = True
                rel = self._relative(t, own, now)
                self._update_release(t, rel, now)
                self.events.append(Event(now, "dip", t.vehicle_id, {
                    "est_range": rel.range, "est_closing": rel.closing_speed,
                    "est_t_cpa": rel.t_cpa, "est_miss": rel.cpa_dist}))

        engaged = self.tracks.engaged()
        reason = "clear"
        if engaged:
            self.state = State.DIPPED
            reason = "oncoming vehicle"
            reasons = [(t, self._track_clear(t, own, now)) for t in engaged]
            for t, r in reasons:           # per-track log: when each track STOPPED needing the veto
                if r and not t.clear_logged:
                    t.clear_logged = True
                    self.events.append(Event(now, "track_clear", t.vehicle_id, {"how": r}))
            if all(r for _, r in reasons):
                for t, r in reasons:
                    self.events.append(Event(now, "release", t.vehicle_id, {"how": r}))
                    t.reset_engagement()
                self.state = State.HIGH_ALLOWED
                reason = "released"
        else:
            self.state = State.HIGH_ALLOWED

        return Decision(inp.request_high and self.state != State.DIPPED, self.state, reason)

    # ---------------------------------------------------------------- helpers
    @staticmethod
    def _hard_gate_reason(inp: Inputs) -> str:
        if not inp.module_ok:
            return "module fault: pass-through"
        if not inp.gps_valid:
            return "gps invalid: pass-through"
        return ""

    def _soft_gate_reason(self, own: OwnState, inp: Inputs) -> str:
        """Daylight and low own speed, each with hysteresis so noise near a
        threshold does not flicker the system."""
        p = self.p
        hi, lo = p.dark_lux * (1 + p.light_hyst), p.dark_lux * (1 - p.light_hyst)
        if self._light_gated:
            if inp.ambient_lux < lo:
                self._light_gated = False
        elif inp.ambient_lux > hi:
            self._light_gated = True

        if self._speed_gated:
            if own.speed >= p.v_min + p.v_hyst:
                self._speed_gated = False
        elif own.speed < p.v_min:
            self._speed_gated = True

        if self._light_gated:
            return "daylight"
        if self._speed_gated:
            return "low own speed"
        return ""

    def _facing_close(self, own: OwnState, now: float) -> bool:
        for t in self.tracks.all():
            if now - t.rx_time <= self.p.packet_timeout:
                rel = self._relative(t, own, now)
                if rel.range <= self.p.d_min and is_oncoming(rel, self.p):
                    return True
        return False

    def _suspension_end_reason(self, own: OwnState, now: float) -> str:
        """Adaptive suspension (replaces a fixed clock): the driver overrode ONE encounter, so the
        system stays off until the vehicles tracked at that moment are done with, not for a fixed
        time. A vehicle that was not tracked then re-engages the system at once. Capped by
        suspension_s; held for at least suspension_floor_s against flicker."""
        p = self.p
        for t in self.tracks.all():
            if t.vehicle_id not in self._susp_ids and self._is_triggering(t, own, now):
                return "new_vehicle"
        if now - self._susp_start < p.suspension_floor_s:
            return ""
        for vid in self._susp_ids:
            if not self._suspension_track_done(vid, own, now):
                return ""
        return "encounter_done"

    def _suspension_track_done(self, vid: str, own: OwnState, now: float) -> bool:
        p = self.p
        t = self.tracks.get(vid)
        if t is None:
            return True
        age = now - t.rx_time
        if age > p.packet_timeout:
            return age > p.max_extrapolate            # silent: trust it is gone only after the extrapolation limit
        rel = self._relative(t, own, now)
        if rel.longitudinal < 0.0 and rel.closing_speed < -p.opening_eps:
            return True                               # passed
        # Still relevant: oncoming by the full test, or simply far ahead and closing inside our corridor
        # (the prediction horizon does not reach a distant vehicle yet, so is_oncoming alone would say no).
        if is_oncoming(rel, p) or (rel.longitudinal > 0.0 and rel.closing_speed >= p.v_close_min
                                   and abs(rel.lateral) <= p.lat_max):
            self._susp_irrelevant.pop(vid, None)
            return False
        since = self._susp_irrelevant.setdefault(vid, now)
        return now - since >= p.irrelevant_hold        # no longer oncoming (turned off, same direction)

    def _reset_engagement(self) -> None:
        for t in self.tracks.engaged():
            t.reset_engagement()

    def _is_triggering(self, t: Track, own: OwnState, now: float) -> bool:
        if now - t.rx_time > self.p.packet_timeout:
            return False
        if t.confirm_count < self.p.n_confirm or t.map_gated:
            return False
        return trigger_condition(self._relative(t, own, now), self.p)

    def _update_release(self, t: Track, rel, now: float) -> None:
        """Maintain the FALLBACK estimate release_time = crossing + allowance,
        recomputed every packet until the vehicle is seen to pass; then frozen
        (the crossing is a fixed point in time). Also records the pass."""
        p = self.p
        if t.passed:
            return
        if rel.closing_speed >= -p.opening_eps:        # approaching or ambiguous
            if rel.closing_speed > 0:
                t.v_rel_last = rel.rel_speed           # steady through the pass, unlike range rate
            t_est = rel.t_cpa if rel.t_cpa is not None else rel.t_cross
            if t_est is None:
                t.release_time = float("inf")
            else:
                t.release_time = now + max(t_est, 0.0) + allowance(t.v_rel_last, p)
        elif rel.longitudinal < 0.0:                   # opening and behind us: passed
            t.passed = True
            t_cross = rel.t_cross if rel.t_cross is not None else 0.0
            t.crossed_at = now + t_cross
            t.release_time = t.crossed_at + allowance(t.v_rel_last, p)
        else:                                          # opening but still ahead: diverging
            t.release_time = float("inf")              # backstop/relevance valve decide

    def _track_clear(self, t: Track, own: OwnState, now: float) -> str:
        """Why this track no longer holds the veto, or '' if it still does.
        Reasons: 'measured' (primary), 'relevance', 'backstop', 'fallback_timer',
        'extrapolation_cap' (lost-packet paths)."""
        p = self.p
        age = now - t.rx_time
        if age <= p.packet_timeout:                    # track alive: MEASURED evidence
            rel = self._relative(t, own, now)
            if t.passed:
                # Primary release: seen to pass, at least allowance_floor since
                # closest approach (GPS error at the crossing), and MEASURED
                # separation >= gap_needed. The crossing-time estimate is
                # deliberately not used here.
                if now - t.crossed_at >= p.allowance_floor and rel.range >= p.gap_needed:
                    return "measured"
                return ""
            # Not yet passed: no timer can release it.
            # (1) Relevance valve: a track that stops being oncoming without ever
            #     passing (U-turn, turn-off, lock-step on a parallel road) must not
            #     hold the veto forever.
            if is_oncoming(rel, p):
                t.irrelevant_since = None
            else:
                if t.irrelevant_since is None:
                    t.irrelevant_since = now
                if now - t.irrelevant_since >= p.irrelevant_hold:
                    return "relevance"
            # (2) Backstop: diverged without crossing and already far away.
            d_back = max(p.d_restore, dip_range(t.v_rel_last, p))
            if rel.closing_speed < -p.opening_eps and rel.range > d_back:
                if t.apart_since is None:
                    t.apart_since = now
                return "backstop" if now - t.apart_since >= p.hold_time else ""
            t.apart_since = None
            return ""
        # Track lost (silent): FALLBACK. Stay dipped, dead-reckon, and release by
        # the crossing-time estimate + allowance, capped at max_extrapolate.
        if age > p.max_extrapolate:
            return "extrapolation_cap"
        return "fallback_timer" if now >= t.release_time else ""
