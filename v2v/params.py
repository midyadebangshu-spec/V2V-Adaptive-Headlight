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

    # --- Map layer (spec 7); only used when a road graph is supplied ---
    map_radius: float = 40.0          # [P] m, ways farther than this are not candidates
    map_sigma_pos: float = 6.0        # [P] m, position scatter in the match score (GPS error plus map offset)
    map_sigma_head: float = 25.0      # [P] degrees, heading scatter in the match score
    map_jump_penalty: float = 6.0     # [P] score added for jumping to a way that is not connected to the last one
    map_min_margin: float = 3.0       # [P] score gap to the best other-level candidate needed to trust a match
    map_max_dist: float = 20.0        # [P] m, a match farther than this from its way is not trusted
    map_min_speed: float = 2.0        # [P] m/s, below this GPS course is not used for matching
    # --- Level gate (spec 7.1): map AND physical sensors must agree before a vehicle is ruled out as 'another level' ---
    level_require_physical: bool = True   # False = the map alone may gate (leaves the wrong-layer-tag failure open)
    level_sep_m: float = 4.0          # [P] smoothed height difference at or above this counts as 'separated'
    level_same_m: float = 2.0         # [P] at or below this counts as 'same level'; in between = unsure
    level_window: int = 10            # [P] packets averaged (median) per source
    level_min_samples: int = 5        # [P] a source says nothing until it has this many samples
    level_aoa_max_range_m: float = 150.0  # [P] the antenna angle is only used inside this range (height error grows with range)
    map_confirm: int = 3              # [P] consecutive packets that must say 'grade separated' before the track is gated

    def __post_init__(self):
        if self.d_restore <= self.d_min:
            raise ValueError("d_restore must be larger than d_min (hysteresis)")
        if self.n_confirm < 1:
            raise ValueError("n_confirm must be >= 1")
        if self.allowance_floor < 0 or self.suspension_s < 0:
            raise ValueError("times must be non-negative")
