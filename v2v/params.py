"""All tunable parameters for the V2V dipper core logic.

Every value here marked [P] is a PLACEHOLDER to be tuned in simulation. None of
these are validated figures. See DESIGN_SPEC.md section 15.

Units: metres, seconds, m/s, degrees unless the name says otherwise.
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Params:
    # --- Dip trigger (spec 8.5) ---
    t_dip: float = 5.0            # [P] dip when time-to-crossing <= this
    d_min: float = 150.0          # [P] minimum dip range (was 100 m; raised so slow closing and 120 m standoffs dip)
    radio_range: float = 500.0    # [P] cap on dip range (limited radio range)
    n_confirm: int = 2            # [P] consecutive packets needed to confirm a trigger

    # --- Oncoming test (spec 8.3) ---
    theta_onc: float = 30.0       # [P] heading must be 180 +/- this
    lat_max: float = 20.0         # [P] ignore targets with larger lateral offset
    v_close_min: float = 2.0      # [P] m/s, must be approaching at least this fast

    # --- Gates (spec 8.4) ---
    v_min: float = 40.0 / 3.6     # [P] own speed gate, m/s (40 km/h)
    dark_lux: float = 50.0        # [P] system active only when ambient lux is below this

    # --- Release rule (spec 10) ---
    gap_needed: float = 50.0      # [P] separation wanted before restoring high beam
    allowance_floor: float = 1.0  # s, decided (D8)
    hold_time: float = 1.5        # [P] backstop: seconds apart before restore
    d_restore: float = 175.0      # [P] backstop restore distance (> dip range floor)
    packet_timeout: float = 1.0   # [P] track is "lost" if silent this long
    max_extrapolate: float = 10.0  # [P] stop trusting a lost track after this long
    opening_eps: float = 0.5      # m/s, closing speed below -eps counts as "opening"

    # --- Gate hysteresis (spec 8.4) ---
    v_hyst: float = 2.0           # [P] m/s above v_min needed to leave the low-speed gate
    light_hyst: float = 0.2       # [P] fraction around dark_lux (enter above +, leave below -)

    # --- Track relevance (spec 10.4) ---
    irrelevant_hold: float = 3.0  # [P] s an engaged, unpassed track may fail the oncoming test before it is dropped

    # --- Packet validation / plausibility (spec 8.1, 11) ---
    max_packet_age: float = 2.0       # [P] s, reject packets older than this
    max_clock_skew: float = 0.5       # [P] s, reject packets stamped this far in the future
    v_max_plausible: float = 70.0     # [P] m/s (~250 km/h)
    jump_slack: float = 30.0          # [P] m, allowed position error on top of v_max * dt
    max_consecutive_rejects: int = 3  # [P] accept after this many jump rejects (avoid lock-out)

    # --- Driver override (spec 9.1) ---
    suspension_s: float = 60.0    # D6: the CAP on a suspension (the whole suspension when suspension_adaptive is False)
    suspension_adaptive: bool = True   # end the suspension when the encounter that was overridden is over
    suspension_floor_s: float = 5.0    # [P] minimum suspension in adaptive mode (anti-flicker)

    def __post_init__(self):
        if self.d_restore <= self.d_min:
            raise ValueError("d_restore must be larger than d_min (hysteresis)")
        if self.n_confirm < 1:
            raise ValueError("n_confirm must be >= 1")
        if self.allowance_floor < 0 or self.suspension_s < 0:
            raise ValueError("times must be non-negative")
