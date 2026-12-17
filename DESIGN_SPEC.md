# V2V Adaptive Headlight System — Design Specification

Version 0.1 · 15 Dec 2026 · Author: Deb M
Entry: Road Safety Hackathon 2027 (CoERS, IIT Madras), Theme 1 — Safer Speeds on Rural Roads and Highways (night visibility). Submission closes 20 Dec 2026.

All numeric values marked **[P]** are placeholders to be tuned in simulation, not validated figures. Items marked **[VERIFY]** are claims from memory that must be checked against a source before they appear in the submission.

---

## 1. Purpose and scope

Prevent headlight glare between oncoming vehicles on night roads. Each vehicle broadcasts its state; each vehicle independently decides to suppress its own high beam when an oncoming vehicle is close, and to release it after the vehicles have passed.

**In scope (proof of concept)**
- Python simulation: SUMO for traffic (via TraCI), our own code for packets, map logic, trigger and beam state machine.
- OEM-fitted model: new vehicles with CAN access to speed, yaw rate, beam state, ambient light.
- OSM-based road context (road geometry, oncoming vs parallel, curvature); DEM-based terrain.
- Realism: GPS noise, wheel-speed error, packet loss, latency, radio range, map error.

**Out of scope for the PoC (roadmap)**
- Retrofit kit for older vehicles (needs a relay/changeover driver; H4 single-bulb vehicles need a high/low changeover, not just a cut-off; lamp current about 5 A per side).
- Camera or sensor fallback for unequipped vehicles.
- Two-wheelers, cyclists, pedestrians, tractors.
- Hardware bench test (optional ESP32 extra if time allows; not required).
- Signed messages and certificate infrastructure (designed for, not built).

**Adoption pathway (pitch framing):** pilot fleets (trucks, buses) → OEM option → standard (lighting-installation standards, ARAI/BIS) → mandate, with a retrofit phase for the existing fleet. ABS is the analogy. **[VERIFY]** the ABS mandate dates, AIS-140 (vehicle location devices on public service vehicles) and the UN lighting regulations (R48 and adaptive-beam ones) before citing.

**Key weakness to state openly:** unlike ABS, benefit is not self-contained. An equipped vehicle only prevents glare when the oncoming vehicle is also equipped. The simulation therefore includes a penetration-rate sweep (§12).

## 2. Decisions log

| # | Decision | Source |
|---|----------|--------|
| D1 | OEM-first deployment; retrofit is a roadmap phase | Deb |
| D2 | Veto-only: system can only suppress high beam, never turn it on. Output = driver requests high AND NOT veto | Recommended, consistent with override rule |
| D3 | Speed from vehicle (wheel speed / CAN), not dashboard value; GPS Doppler as fallback | Deb |
| D4 | Heading from GPS course fused with yaw rate and map-matched road heading | Recommended |
| D5 | OSM for road, turn and terrain context; DEM for elevation (OSM has no real terrain) | Deb |
| D6 | Driver always wins. After an override the system is suspended. **Revised 16 Dec (approved by Deb): the suspension is calculated from the overridden encounter, not a fixed 60 s** (floor 5 s [P], cap 60 s); see 9.1. Fixed 60 s kept as a selectable mode and swept for comparison | Deb |
| D7 | Release rule: while packets arrive, release on MEASURED evidence (vehicle seen to pass, then measured separation ≥ `gap_needed`, floor 1 s after crossing). The estimated crossing time + allowance is a FALLBACK used only when packets are lost | Deb (revised) |
| D8 | Allowance is speed-scaled with a 1 s floor | Deb |
| D9 | Product design (17 Dec): a **retrofit kit in two parts**, the roadmap phase of D1. A roof pod at the front of the roof (antennas, light sensor, barometer) and an in-car control unit near the headlight circuit (processor, CAN interface, beam-veto relay), joined by one cable. The relay is closed when unpowered, so a dead unit or a lost pod leaves the driver in control (fail-safe, section 11) | Deb |
| D10 | Roof pod antennas: two separate 5.9 GHz antennas stacked vertically (the AG15's two C-V2X ports, spacing about half a wavelength) plus one GNSS antenna. Fallback if the angle source cannot work: a three-cable C-V2X/GNSS dome (Mobile Mark SMWG-313, unverified) | Deb |
| D11 | Separate u-blox NEO-M9N dropped: the AG15 has GNSS built in. README parts table and deck still list it and need updating | Deb |
| D12 | The AG15 sits in the roof pod, next to its antennas, so the 5.9 GHz signal does not run through a long coax cable; the cable to the control unit carries power and a data link only. Revises D9's split, which had the pod holding only antennas and sensors. Cable-loss reasoning is general engineering practice, not measured here | Claude proposed; Deb confirmed 17 Dec |
| D13 | Roof pod mounting: adhesive and magnets (no drilling the roof). Magnet pockets in the base plate; adhesive gasket or foam pad between base and roof. Whether the roof is steel (magnetic) or aluminium/composite, and how magnets affect the paint, are [VERIFY] | Deb |
| D14 | Control unit: a fresh case sized to the parts (replaces reuse of the 100 x 100 x 52 mm tray) | Deb |
| D15 | Antennas chosen (17 Dec): two Taoglas DCP.5900.12.4.A.02 5.9 GHz patches (RHCP, 12 x 12 x 4 mm, pin-fed) and one Taoglas AGGBP.SLS.25A.07.0060A active GNSS patch (60 mm U.FL cable). Open: patches are tuned for a 70 x 70 mm ground plane; GNSS bias supply; circular versus linear polarisation | Deb |

## 3. System architecture

Each vehicle runs the same module, symmetric.

```
Sensors ─► Own-state estimator ─► Packet builder ─► Radio TX
Radio RX ─► Track manager ─► Map matcher ─► Trigger ─► Beam state machine ─► Beam output
                                              ▲                 ▲
                                    OSM tile + DEM        Driver request, override, ambient light
```

The core logic (estimator, tracker, trigger, state machine) must not depend on SUMO so it can be unit-tested directly. SUMO supplies ground truth; a sensor-model layer turns it into noisy module inputs.

## 4. Inputs

| Input | Source (OEM vehicle) | Used for |
|-------|----------------------|----------|
| Position, GPS course, GPS speed, GPS time | GNSS receiver | Packet, relative geometry, timestamps |
| Vehicle speed | Wheel speed via CAN (raw, not dashboard; dashboards over-read by design) | Own speed gate, dead reckoning, closing speed |
| Yaw rate | CAN or IMU | Heading estimate in curves, dead reckoning |
| Actual beam state | CAN / lamp sense | Packet field, glare metric |
| Driver high-beam request | Stalk switch | Veto logic, override detection |
| Ambient light | Light sensor | Darkness gate |
| Map | Offline OSM tile + DEM | Road context |

If wheel speed is unavailable, fall back to GPS Doppler speed and set the speed-source flag in the packet. Distance accuracy is limited by GPS position, not speed; better speed mainly improves time-to-crossing and inter-packet prediction.

## 5. Packet format

Modelled on the SAE J2735 Basic Safety Message / ETSI CAM style. **[VERIFY]** choice of radio (ITS-G5 vs C-V2X PC5) and the spectrum status in India before claiming anything.

Broadcast at 5–10 Hz [P], no pairing, no connection.

| Field | Notes |
|-------|-------|
| Rotating vehicle ID | Pseudonym; rotation interval [P] |
| Timestamp | GPS time |
| Latitude, longitude | |
| Elevation | Optional |
| Speed | Vehicle speed; speed-source flag (wheel/GPS) |
| Heading | Fused estimate |
| Yaw rate | |
| Beam state | Sensed actual state (not intended) |
| Vehicle class / height | For glare model (trucks sit higher) |
| Signature | Future work; field reserved |

## 6. Own-state estimation

- Fuse GPS position/course with wheel speed and yaw rate (simple filter, e.g. EKF or complementary filter).
- Dead-reckon between GPS fixes.
- At low speed GPS course is unreliable: below `v_heading_min` [P] trust yaw-rate and map heading instead.

## 7. Map layer (OSM + DEM)

- Offline map tile around the vehicle; SUMO imports the same OSM extract (`netconvert --osm-files`) so simulation and module share a road model.
- **Map matching:** snap own fix to a way and direction, with a confidence value.
- **What the map provides:**
  - **Oncoming vs parallel:** same way, opposite direction = oncoming; different way = not (parallel road, divided carriageway).
  - **Path distance:** distance along the road, not Euclidean. Straight-line distance understates separation on curves.
  - **Curvature:** whether the beam can actually point at the other driver around a bend.
  - **Terrain (DEM, e.g. SRTM ~30 m, few metres vertical error):** crest and dip detection; coarse only. State this limitation.
- **Median / no median:** glare crosses a median, and many rural roads have none. Treat lateral offset as a tunable parameter, not an automatic exclusion.
- **Fallback:** if map matching confidence is below `map_conf_min` [P] or no way is found, use the geometric trigger (relative position in the own-vehicle frame).
- **Licence:** OSM data is ODbL; attribute in README.
- **Known risks:** missing/mistagged/offset ways on rural Indian roads; matching errors at junctions and closely spaced parallel roads. The simulation must inject these (§11).

## 8. Tracking and trigger

### 8.1 Track manager
- One track per received pseudonym, updated per packet; stale tracks expire after `packet_timeout` [P].
- Extrapolate each track between packets using its speed, heading and yaw rate.
- Handle clock offsets via packet timestamps.
- **Validate every packet before it touches a track** (all thresholds [P]): reject if older than `max_packet_age` (2 s), stamped more than `max_clock_skew` (0.5 s) in the future, speed above `v_max_plausible` (70 m/s), timestamp not newer than the track's latest (replay, duplicate, reordering), or position jump larger than `v_max_plausible × dt + jump_slack`. After `max_consecutive_rejects` jump rejections the packet is accepted anyway to avoid lock-out. Rejections are counted per reason. This is a first line of defence, not signed-message security (future work).

### 8.2 Relative geometry
Work in the own-vehicle frame. With relative position **r** and relative velocity **v**:

- Closing speed `v_close = −(r · v) / |r|`
- Time to closest approach (crossing) `t_cross = −(r · v) / |v|²`
- Path-distance variant when map-matched: `t_cross = path_distance / v_close`

### 8.3 Oncoming test (all must pass)
The geometric fallback uses the **predicted closest approach**: both vehicles are stepped forward along constant-speed, constant-yaw-rate arcs (step 0.25 s, horizon `2 × range / closing speed`, between 3 and 20 s). Using this instead of the instantaneous lateral offset and heading difference lets two vehicles on a bend be recognised. Measured with a simulated circular road, dips now come about 5 s before crossing at radii from 150 m to 5000 m; the earlier instantaneous test dipped only 1.8 s ahead at R = 150 m.
1. Predicted heading difference at the closest approach within 180° ± `θ_onc` [P].
2. Same way, opposite direction (map), or predicted miss distance ≤ `lat_max` [P] (fallback). A road 60 m away is still ignored.
3. Target is ahead (not behind, not same direction).
4. `v_close > v_close_min` [P] (approaching, not parallel/stationary).
5. Terrain: no crest blocking is informational only; V2V works beyond line of sight, so dip may occur earlier than line of sight. Report the effect, do not suppress.

### 8.4 Gates (system inactive, `GATED_OFF`)
- **Soft gates**, each with hysteresis so noise near a threshold does not flicker the system:
  - Ambient light: gate closes above `dark_lux × (1 + light_hyst)`, reopens below `dark_lux × (1 − light_hyst)` [P].
  - Own speed: gate closes below `v_min`, reopens at `v_min + v_hyst` [P]. **Exception (16 Dec): the speed gate is lifted while an oncoming or facing vehicle is within `d_min`.** A stopped or crawling car with a vehicle facing it at 150 m is blinded and blinds, so the veto is justified; the gate still applies when nothing faces us (towns, queues). The daylight gate has no exception.
- **Hard gates (fail-safe):** GPS invalid or module fault: the module passes the driver's control straight through.
- **Encounter latch:** soft gates never lift the veto while an encounter is engaged. A speed drop or a lit patch of road must not put high beam onto an oncoming driver. (Found in testing: without the latch, slowing below 40 km/h mid-encounter passed high beam straight through, and noisy lux gave 165 state changes in one encounter.)
- Hard gates keep the engagement memory, so a short glitch costs one step of pass-through but no re-confirmation delay.
- **Decided (16 Dec):** with no facing vehicle within `d_min`, the low-speed gate passes the driver's control through (the original overview's "keeps low beam at low speed" would be a veto and was not adopted). Caveat for hardware: GPS course is unreliable at a standstill, so a real module must hold the last heading or use a compass; the simulation does not model this.

### 8.5 Dip trigger
Dip when a confirmed oncoming track satisfies:

`t_cross ≤ T_dip` [P ≈ 5 s] **or** `range ≤ D_dip` where `D_dip = max(D_min [P = 150 m, raised from 100 m on 16 Dec], v_close × T_dip)`, capped by radio range. A **standoff** (closing speed about zero, facing, in our lane corridor, inside `D_min`) also counts as oncoming (`is_facing_slow`): it still blinds us. Head-on encounters at highway speed are unaffected (they dip at about 200 m by the time rule)

Confirmation: `N_confirm` [P = 2] consecutive packets, to reduce GPS-jitter false triggers (trade-off: adds latency; to be quantified).

## 9. Beam state machine

States: `GATED_OFF`, `HIGH_ALLOWED`, `DIPPED`, `SUSPENDED`.

```
GATED_OFF ◄──────────── gate conditions met (light, speed, fault)
    │ gates clear
    ▼
HIGH_ALLOWED ── trigger fires & driver requests high ──► DIPPED
    ▲                                                      │
    └────────── release conditions (§10) ──────────────────┘

DIPPED ── driver override ──► SUSPENDED (60 s) ── timer ends ──► HIGH_ALLOWED
HIGH_ALLOWED ── driver override ──► SUSPENDED   (override only makes sense while vetoing)
```

Output = `driver_request_high AND state != DIPPED` (D2). If the driver has selected low, the module does nothing.

### 9.1 Override and suspension (D6)
- **Override** = deliberate driver action to get high beam while the system is holding it dipped (e.g. cycling the high-beam switch or a dedicated button). **Open HMI detail:** exact gesture to be fixed; veto-only means the switch is already in the high position during a veto.
- **Flash-to-pass** (momentary high while on low) is *not* an override and does not start the timer.
- Driver always wins; override is logged as a glare risk.
- During `SUSPENDED`: no veto, but the module **keeps broadcasting** with the true beam state, so the other vehicle's module can still dip.
- Timer restarts on any new override. An override is the **rising edge** of the gesture; holding it down counts once (a 5 s hold gives 60 s of suspension, not 65 s).
- On expiry mid-encounter: if an oncoming track is inside `D_dip`, go to `DIPPED` immediately. [Alternative to evaluate: wait until the encounter ends.]
- An indicator shows "system suspended" and the remaining time.
- **Adaptive suspension (default, 16 Dec).** The driver overrides one encounter, so the suspension is tied to it. At the override the module records the vehicles ahead. The system stays suspended until each of them has passed, is no longer approaching in our corridor for `irrelevant_hold`, or has been silent longer than `max_extrapolate`. It is held at least `suspension_floor_s` [P = 5 s] against flicker and at most `suspension_s` (60 s). **A vehicle that was not tracked at override time re-engages the system at once** (event `suspension_end: new_vehicle`). Limitations: a vehicle whose pseudonym rotates during the suspension looks new (rotation is every 300 s, so rare); on a bend a recorded vehicle can fail the corridor test and the system may re-dip for a car the driver deliberately overrode (annoyance, not a glare hazard).
- Fixed-clock mode (`suspension_adaptive = False`, suspension = `suspension_s`) is kept for the sweep comparison. 60 s at 100 km/h is about 1.7 km: any oncoming vehicle in that window gets full glare.

## 10. Release rule (D7, D8)

There are two release paths, chosen per track by whether packets are still arriving.

### 10.1 Primary: measured evidence (packets arriving)
A track is clear only when **all** hold:
1. **Passed:** the vehicle has been seen to pass: range opening and the vehicle now behind us.
2. **Floor:** at least `allowance_floor` (1.0 s) has elapsed since the estimated closest approach (covers GPS error at the crossing).
3. **Separation:** the **measured** range has reached `gap_needed` [P ≈ 50 m].

**Why hold after the pass at all (corrected).** An earlier draft said the hold protects the passed vehicle's mirrors. That is wrong for oncoming vehicles: after the pass each vehicle's beam points away from the other, so a high beam does not light the other's mirrors (that only happens for a follower travelling the same way). The real reasons are (a) uncertainty about the crossing instant (GPS error of a few metres), (b) side spill from a high beam at very short lateral distance during the pass, and (c) avoiding rapid re-dipping. The hold costs visibility, so `gap_needed` should be tuned down once a side-spill model exists. **Open item:** the simulation's geometric cone model cannot justify any post-pass gap (it always shows zero post-pass glare), so a photometric side-spill model with a cited source is needed to set this value.

No timer can release an unpassed track while its packets arrive. If the oncoming vehicle brakes or stops before crossing, it is never "passed" and we stay dipped. Early release is the harmful error (glare); late release only costs visibility.

### 10.2 Fallback: crossing-time estimate (packets lost)
On every packet each track also keeps an estimate:

`release_time = now + t_cross + allowance`, with `allowance = max(1.0 s, gap_needed / v_rel)`

This is used **only** when the track goes silent (no packet for `packet_timeout`). The module stays dipped, dead-reckons, and releases at `release_time`, with extrapolation capped at `max_extrapolate` [P]. Once the vehicle has been seen to pass, the estimate is frozen (the crossing is a fixed point in time).

`v_rel` is the magnitude of the relative velocity, not the range rate. The range rate falls to zero at closest approach when there is any lateral offset, which would wrongly inflate the allowance (found in testing). `v_rel` is floored at `v_close_min`.

### 10.3 Relevance valve and backstop (unpassed tracks)
A track that stops being oncoming **without ever passing** must not hold the veto forever (U-turn, turn-off, lock-step on a parallel road). While its packets arrive, an engaged unpassed track is dropped when it has continuously failed the oncoming test for `irrelevant_hold` [P ≈ 3 s]. A vehicle we are genuinely closing on, including a stopped one ahead, keeps passing the test and keeps the veto.
Backstop: a track diverging without crossing, with range above `max(D_restore, D_dip)` and opening, is released after `hold_time`. `D_restore` is floored at the dynamic dip range so the hysteresis holds at high closing speeds.

### 10.4 Common rules
- Release needs **every** engaged track to be clear (new tracks extend the hold).
- The driver must not have overridden.
- In a normal constant-speed pass the two paths give about the same release time. They differ when speeds change after the pass: measured separation adapts, the estimate cannot.

**Backstop:** if the track diverges (turns off, leaves the road) without crossing, release when range > `D_restore` [P] and opening, for `hold_time` [P 1–2 s].

## 11. Fail-safes

| Condition | Behaviour |
|-----------|-----------|
| Module fault, power loss, GPS invalid | Pass-through: driver controls the beam as in a car without the system. Never forces high beam on |
| Tracked vehicle goes silent while inside `D_dip` | Stay dipped; release by dead-reckoned timer, capped |
| Tracked vehicle stops being oncoming without passing | Veto dropped after `irrelevant_hold` (10.3) |
| Soft gate closes mid-encounter | Encounter latch: veto stays until the encounter ends (8.4) |
| No vehicles nearby, no packets | Normal. Silence is not a fault when no track exists |
| Map matching fails | Geometric trigger fallback |
| Driver override | Always honoured |
| Spoofed, replayed, stale or implausible packet | Rejected by the validation in 8.1 (age, order, speed, position jump); counted per reason. Rate-limiting dips and signed messages are future work |

## 12. Simulation design

**Stack:** SUMO + TraCI (pip: `eclipse-sumo`, `traci`), Python, one repository, runnable by judges.

**Implemented so far (`sim/`, `analysis/`):**
- `sim/scenarios.py` builds networks from code (left-hand traffic, one lane each way): `straight` and `curve` (300 m radius bend). No SUMO binaries in git.
- `sim/runner.py` drives SUMO through TraCI, one `BeamController` per equipped vehicle, noisy sensors, a lossy radio channel, a driver model, and records a trace plus the controllers' decision logs. `gui=True` colours vehicles by beam state, draws beam cones, keeps the vehicles in frame and can save screenshots.
- `sim/models.py`: correlated GPS error (Gauss-Markov, 30 s correlation, not white), heading error that grows at low speed, per-vehicle wheel-speed scale error and yaw bias, packet loss rising near the range edge, latency and jitter, blackout windows.
- `analysis/metrics.py`, `analysis/plots.py`, and the CLI `python -m sim.run --scenario straight --compare --plot output/straight.png`.
- Decision log: every dip (with the module's own range, closing speed, predicted time to closest approach and miss distance), every release with its path (`measured`, `relevance`, `backstop`, `fallback_timer`, `extrapolation_cap`), state changes, overrides and rejected packets.
- Same seed gives an identical trace; a different seed differs.

**First results (seed 0, perfect-looking straight road, sensors and channel at default placeholder settings).** Both vehicles dip at about 200 m and release about 1.3 s after the pass (`measured`). 50 % packet loss still gives a correct dip with no early release. On the curve the dip comes at about 144 m with no glare. **These numbers depend on placeholder parameters and a geometric glare proxy; they are not results to present.**

**The glare headline is circular unless the glare range is cited.** The proxy counts glare inside a cone out to `glare_range_m` (placeholder 400 m). The system dips at about 200 m, so against a 400 m glare range it removes about half the glare, and against a 200 m range all of it. The metrics always print glare against a sweep of assumed glare ranges (100 to 400 m). Setting the dip distance requires a cited glare threshold (open item).

**Dense traffic and the penetration sweep (built).**
- `traffic` scenario: a busy two-way road (default 24 vehicles, random departures, mixed speeds 16 to 24 m/s). Faster vehicles catch slower ones and follow them, so there are platoons and same-direction pairs as well as about 144 oncoming encounters per run.
- The traffic is generated from the seed and is identical whatever the beams do, so each penetration level is compared with the same seed's no-system baseline (paired). Equipment is nested and per vehicle: a vehicle equipped at penetration p is also equipped at any higher p, and keeps the same sensor noise.
- `python -m sim.sweep --seeds 10 --workers 3 --out output/penetration` runs baseline plus penetration 10, 25, 50, 75, 100 %, prints tables (mean with 95 % Student-t confidence interval) and writes a plot and JSON.
- **Why glare reduction grows like p squared, not p.** An equipped vehicle only learns about oncoming vehicles that are also equipped. A pair where only one vehicle has the module gets no timely dip at all. Equipping one vehicle does not protect the other driver. This is the network-effect weakness stated in section 1, now measured; it must lead the limitations and the roadmap (camera or sensor fallback, mandate).

**Penetration sweep results (10 seeds per level, 60 runs, simulation only, placeholder glare model).** Glare reduction against the same seed's no-system baseline, mean with 95 % confidence interval:

| Equipped share | Encounters with both vehicles equipped | Correct dips | Glare reduction, assumed 200 m range | Glare reduction, assumed 400 m range |
|---|---|---|---|---|
| 10 % | 1 % ± 1 | 1 % | 1 % ± 1 | 0 % ± 0 |
| 25 % | 5 % ± 4 | 5 % | 7 % ± 5 | 3 % ± 2 |
| 50 % | 24 % ± 7 | 24 % | 27 % ± 9 | 13 % ± 5 |
| 75 % | 55 % ± 11 | 55 % | 52 % ± 11 | 29 % ± 6 |
| 100 % | 100 % | 100 % | 95 % ± 1 | 63 % ± 5 |

- The share of encounters where both vehicles are equipped follows p squared (1, 6, 25, 56, 100 %), and glare reduction follows it closely. Half the fleet equipped removes only about a quarter of the glare.
- No early release in any of the 60 runs, with the corrected (non-vacuous) metric.
- Cost: unjustified veto time (low beam with no oncoming vehicle ahead) is about 70 s per run at full equipment (95 % CI ± 13 s), mostly the release lag after each pass and platoons.
- The two glare columns differ because the system dips at about 180 m on average. Whether 95 % or 63 % is the honest headline depends on a cited glare range, which is still an open item. Quote both, with the assumption.
- Reproduce: `python -m sim.sweep --seeds 10 --workers 3 --out output/penetration` (about 10 minutes).

**Metrics rewritten (vectorised, decision-log based).** Glare is now victim-seconds (a victim glared by two sources at once counts once). Encounters are opposite-direction pairs only (followers are excluded). Per pair, dip time, release time and release path come from the module's own decision log joined to simulator truth, via a pseudonym-to-true-ID map kept for metrics only. A new `track_clear` event records when each track stopped needing the veto, so release lag is per partner and is not inflated by other vehicles still holding the beam.
- **Bug fixed:** the first metrics version could never report an early release (it searched back from the crossing and stopped at the first high-beam step, so a premature release showed up as "never dipped"). My earlier "early releases = 0" test assertions were therefore vacuous for the integration runs. The new version is tested with a hand-built trace that must be flagged.
- New: unjustified veto time (low beam forced while no oncoming vehicle is ahead within the glare range), the visibility cost of the system.

**Performance.** One traffic run takes about 5 to 12 s. Changes that made this possible: closed-form vectorised curve prediction, lazy prediction (only computed when the cheap tests pass), a per-step cache of relative geometry in the controller, and TraCI subscriptions (one round trip per step instead of three per vehicle).

**Scenario suite (built): `python -m sim.suite`.** 23 cases (17 on 16 Dec, 6 map cases added 16 Dec), each run with the system and with nobody equipped on the same seed. A case is an *expectation* (the design promises it; FAIL if broken) or a *limitation* (a known failure; the check asserts it still reproduces, so a reported limitation cannot quietly vanish). Result of the last run (after the 16 Dec fixes): 17 expectations PASS, 6 limitations reproduced, no early release anywhere. Glare is victim-seconds within an assumed 200 m range (placeholder).

| Case | Result | Notes |
|---|---|---|
| Head-on, curve, median 10 m, accelerating oncoming, overtake with oncoming, 50 % packet loss | PASS | glare 0 to 0.4 s against 3.6 to 12.9 s baseline |
| Parallel road 50 m, same direction | PASS | no dip (must not) |
| **Oncoming vehicle brakes to a stop** (fixed 16 Dec) | PASS | glare 5.1 s against 17.8 s baseline (was 13.8 s). The stopped vehicle's speed gate is lifted by the facing vehicle; both dip. The remaining glare is the time before the 150 m dip distance, when closing speed is low |
| **Both vehicles stopped 120 m apart, facing** (fixed 16 Dec) | PASS | glare 6.0 s against 68.4 s baseline (was no dip at all): both dip below 150 m |
| Turn-off at a junction | PASS | veto held 8.5 s then released; does not stick |
| Link lost after the dip | PASS | released by the fallback timer, not early |
| Replayed packets, packets claiming 150 m/s | PASS | rejected, counted, no dip, encounter still handled |
| **Link down for the whole approach** | LIMITATION | no dip, glare equals baseline. Unavoidable without a second sensor |
| **Consistent phantom oncoming car (spoof)** | LIMITATION | one forced dip, 6 s of low beam, then released. A kinematically consistent fake is indistinguishable from a real car |
| **Phantom that never moves (spoof)** | LIMITATION | forced dip, cleared 1.2 s after the attacker stopped. Not rejected: the validation has no speed-versus-displacement consistency check |

Consequences, for the report and the open items: (1) slow and standoff encounters were fixed on 16 Dec by raising `D_min` to 150 m and lifting the speed gate for a facing vehicle (cost: slightly earlier dips when closing slowly; penetration-sweep numbers are unchanged because highway-speed head-on dips are set by the time rule); (2) veto-only bounds the harm of spoofing to lost visibility, never to glare, and the driver override is the escape; (3) a speed-versus-displacement consistency check would reject the static phantom but was not added, because with 5 m GPS noise over a 0.1 s packet gap it would risk rejecting real vehicles (not evaluated); signed messages remain future work.

**Override-suspension sweep (built): `python -m sim.suite --override-sweep`.** Traffic scenario, everybody equipped, 8 seeds, mean ±95 % CI, baseline glare without the system 824 ±30 s. The driver model is a deliberate STRESS CASE: a driver who sits on an unjustified veto (low beam, nobody oncoming within 400 m) presses the override after about 1 s [P] (3 s patience never overrides: the longest such veto is 1.7 s). Glare is victim-seconds within an assumed 200 m range (placeholder).

| Drivers | Suspension | Glare | Reduction | Unjustified veto | Overrides per run |
|---|---|---|---|---|---|
| Never override | n/a | 43 ±9 s | 95 % ±1 | 71 ±15 s | 0 |
| Impatient | fixed 0 s | 43 ±9 s | 95 % ±1 | 49 ±10 s | 51 ±10 |
| Impatient | fixed 10 s | 77 ±22 s | 91 % ±3 | 49 ±10 s | 51 ±10 |
| Impatient | fixed 30 s | 298 ±127 s | 64 % ±16 | 38 ±8 s | 39 ±7 |
| Impatient | fixed 60 s | 400 ±196 s | 51 % ±25 | 27 ±4 s | 27 ±4 |
| Impatient | **adaptive (floor 5 s, cap 60 s)** | 56 ±16 s | 93 % ±2 | 48 ±10 s | 50 ±10 |

Reading: a fixed 60 s suspension halves the glare benefit for this driver, because the system is off when the next vehicle arrives (the limitation in section 18). The adaptive rule keeps 93 % of the benefit and the same low-beam time saved as a fixed 10 s suspension; the two are not statistically distinguishable here (confidence intervals overlap), so do not claim adaptive beats a short fixed time. **What this sweep cannot show:** all its overrides are made with nobody oncoming, so the adaptive rule's main purpose (staying off through the one overridden encounter) is not exercised; that is covered only by unit tests (`tests/test_slow_and_suspension.py`). The 1 s patience is a placeholder, not a measured human. The "glare from overridden sources" figure in the JSON is at a 400 m range, unlike the 200 m glare column.

**Map layer, level 1 (built 16 Dec).** `data/osm/` holds four road-only extracts near Chennai (`tools/fetch_osm.py`, logged in `SOURCES.md`). `sim/osmnet.py` turns an extract into a SUMO network (netconvert, left-hand traffic) and into a plain JSON road graph in the same metre coordinates (a projection checked against SUMO's junctions to 1 cm). `v2v/roadmap.py` (no SUMO) holds the graph, a stateful matcher and the grade-separation test; `BeamController(roadmap=...)` uses it only to rule out a vehicle that the map is confident is on another, unconnected level (flyover over road), after `map_confirm` packets in a row. Nothing else changes: doubt, no map, no way nearby or an unmatched heading all leave the geometric rule in charge, and the map can only remove a dip, never add one. Levels come from the OSM `layer` tag, else `bridge` (+1) or `tunnel` (-1) **[VERIFY: heuristic; rural Indian data often lacks layers]**.

How the matcher decides: score = (distance / `map_sigma_pos`)^2 + (heading difference / `map_sigma_head`)^2 per way, plus `map_jump_penalty` for a way not connected to the last one (continuity). Confidence is the score gap to the best way on a *different* level, computed WITHOUT the continuity penalty so a wrong, sticky match cannot look certain. One-way roads are separated by heading even when they are a few metres apart; a two-way road under a flyover is not.

| Case (suite) | Result | What it shows |
|---|---|---|
| `flyover_map` | PASS | synthetic flyover 8 m from an opposite-direction road: no dip with the map |
| `flyover_no_map` | LIMITATION | the same layout without a map: false dip (harmless direction) |
| `divided_with_map` | PASS | same layout, both roads on the ground: still dips |
| `flyover_map_off_10m` | PASS | the module's map shifted 10 m: still no false dip. A sweep (4 seeds) held to a 15 m shift; at 25 m (larger than the road spacing) it gated erratically or fell back to dipping |
| `map_wrong_layer_tag` | LIMITATION | a divided carriageway tagged as a flyover: the module trusts the map and does not dip. **This is the dangerous failure** |
| `osm_flyover_real` | LIMITATION | the real Perungalathur flyover about 8 m from a two-way road: map unsure, geometry dips |

Honest limits of these results: the synthetic cases use one-way roads, which is why heading separates them at 5 to 18 m; the only real stacked pair that could be driven with a proper approach is the two-way case, where it does not work. Searching the other stacked pairs in the Vandalur extract, most are 20 m or more apart in plan (outside the geometric rule anyway) or start next to the crossing so a vehicle has no approach. A wrong layer tag is the map's version of a spoof; the combined level gate below is the mitigation.

**Combined level gate (built 16 Dec).** A vehicle is ruled out as being on another level only if the MAP says it is grade-separated AND at least one PHYSICAL source confirms it, and no source says 'same level' (`v2v/levelgate.py`, `level_require_physical`, default on). Physical sources, both optional: (1) a barometric height carried in the existing `Packet.elevation_m` field (own reading subtracted; per-unit offsets are not removed); (2) the elevation angle of the incoming signal from a vertically spaced antenna pair (phase difference over a spacing of about half a wavelength; height difference = ground range x tan(angle), used only inside `level_aoa_max_range_m`, 150 m [P]). Each source takes the median of its last `level_window` samples and answers separated (>= `level_sep_m`, 4 m [P]), level (<= `level_same_m`, 2 m [P]) or unknown. Any 'level' vote blocks the gate; two sources that disagree on above/below do not confirm. Doubt always resolves to the geometric rule (a dip). Without the physical sources the module does not trust the map alone (set `level_require_physical=False` to allow it). The map-only mode is kept for the comparison.

Simulated sensors (`sim/models.py`, all errors placeholders [P], no radio propagation): barometer = true height + per-unit offset + AR(1) drift + noise; angle = true angle + AR(1) 'multipath' error + AR(1) residual pitch + noise. True heights come from the scenario's edge levels (`Scenario.edge_levels`, `level_height_m` 7 m [P] [VERIFY]). The glare metric and the encounter list now ignore pairs whose TRUE heights differ by 3 m or more (`level_separated_m` [P]). `python -m sim.levelsweep` (20 seeds per cell) gives, for a true flyover and for a divided road tagged wrongly as a flyover: map alone removes 100 % of false dips and misses 100 % of the needed dips under a wrong tag; map + barometer misses 0 % / 15 % / 55 % at offset sd 0.5 / 1.5 / 3.0 m (45 to 65 % with 30 % faulty units); map + barometer + angle misses 0 of 20 everywhere (also with 30 % faulty barometers) but confirms only 45 to 65 % of the true flyovers (the rest keep the harmless false dip); the angle alone never confirms. When the angle overturns a wrong map the dip comes late (about 124 m instead of 200 m in the one seed measured; the 100 m requirement still holds). These numbers show how much error the rule tolerates, not what hardware achieves.

Open hardware risks for the angle sensor **[VERIFY]**: it needs two coherent receive chains (ordinary V2X modules do not expose phase), ground-bounce multipath is the main error, car-body distortion needs per-installation calibration, and body pitch needs an IMU.

**Not yet built:** hill crest, swerve, map-based path distance and curvature (level 2), a map-error sweep over the real extracts (level 3), heading from the map at standstill.

**Sensor and channel models (all parameterised and seeded):**
- **GPS:** position noise a few metres; course error larger at low speed.
- **Vehicle speed:** wheel-speed scale error 1–3 %; compare with GPS Doppler noise.
- **Yaw rate:** noise and bias.
- **Channel:** update rate 1–10 Hz, packet loss, latency, limited radio range, congestion under load.
- **Map error:** position offset, missing ways, wrong tags, wrong direction. Without this the simulation flatters the design because the module's map equals the simulator's truth.
- **Actuation:** relay/lamp delay.
- **Driver model:** requests high beam in the dark when no vehicle is near; baseline (no system) dip behaviour as a distribution, taken from a cited source, not assumed **[open item]**; override behaviour.

**Penetration sweep:** 10, 25, 50, 75, 100 % of vehicles equipped (see above); glare reduction is plotted against penetration with the p and p squared reference curves. Unequipped vehicles are invisible to the system.

**Statistics:** Monte Carlo with multiple seeds; report means and confidence intervals; sensitivity to key parameters.

## 13. Metrics

| Metric | Meaning |
|--------|---------|
| Glare exposure | Time (and integrated illuminance) an oncoming driver's eye receives above threshold from another vehicle's high beam |
| Glare proxy model | Illuminance at the eye `E = I(θ) / d²`, intensity falling with angle off the beam axis; threshold and intensity pattern to be taken from a cited source **[open item]**. Vehicle height matters (trucks) |
| Correct-dip rate | Share of encounters where both vehicles dipped in time |
| False-dip time | Time on low beam when no real oncoming vehicle justified it (hill, parallel road, median). Cost of a false dip is lost visibility |
| Flicker count | Beam changes per encounter |
| Dip distance achieved | Distance at which each vehicle dipped |
| Crossing-time error | Predicted vs true crossing time (simulator knows the truth) |
| Early-release count | Releases while the other vehicle was still approaching |
| Post-pass glare | Glare after the pass. With the geometric cone model this is always zero for oncoming pairs (beams point away); a side-spill model is needed to make it meaningful |
| Visibility lost to late release | Time on low beam after the other vehicle had safely passed |
| Unjustified veto time | Low beam forced while no oncoming vehicle is ahead within the glare range (visibility cost of the system, includes the release lag) |
| Override-caused glare | Glare during `SUSPENDED`, reported separately |
| Fail-safe response | Time to low beam after packets stop |
| Actuation latency | Decision to beam change |

## 14. Scenario matrix

Each scenario is run with and without the system, and across GPS-noise, packet-loss and map-error settings.

1. Straight road, two vehicles
2. Curve
3. Parallel road
4. Divided road with median; and road with no median
5. Same direction ahead (must not dip)
6. Overtake
7. Dense traffic and platoons (multiple tracks, target selection, channel load)
8. Signal dropout
9. Other vehicle brakes or stops before crossing
10. Other vehicle turns off at a junction
11. Vehicle swerves or accelerates as it passes
12. Hill crest
13. Spoofed packet
14. Driver override, with suspension sweep 0/10/30/60 s
15. Penetration sweep
16. Map error: missing way, offset, wrong direction

## 15. Parameters (all [P] until tuned)

| Parameter | Starting value |
|-----------|----------------|
| `T_dip` | ~5 s |
| `D_min` | 150 m (raised from 100 m) |
| `D_restore` | ~150–200 m, larger than dip distance |
| `N_confirm` | 2 packets |
| `θ_onc` | 30° (applied to the predicted heading difference) |
| `lat_max` | 20 m (applied to the predicted miss distance) |
| `v_close_min` | to set |
| `v_min` (own speed gate) | to set |
| `dark_threshold` | to set |
| `gap_needed` | ~50 m |
| Allowance floor | 1.0 s (decided) |
| `hold_time` | 1–2 s |
| `packet_timeout` | to set |
| `max_extrapolate` | to set |
| `map_conf_min` | replaced by `map_min_margin` 3 and `map_max_dist` 20 m (score units / metres) [P] |
| `map_radius`, `map_sigma_pos`, `map_sigma_head`, `map_jump_penalty`, `map_confirm`, `map_min_speed` | 40 m, 6 m, 25 deg, 6, 3 packets, 2 m/s [P] |
| `level_require_physical`, `level_sep_m`, `level_same_m`, `level_window`, `level_min_samples`, `level_aoa_max_range_m` | on, 4 m, 2 m, 10, 5 packets, 150 m [P] |
| Suspension | 60 s (swept) |
| `v_hyst`, `light_hyst` | 2 m/s, 20 % |
| `irrelevant_hold` | 3 s |
| `max_packet_age`, `max_clock_skew` | 2 s, 0.5 s |
| `v_max_plausible`, `jump_slack`, `max_consecutive_rejects` | 70 m/s, 30 m, 3 |
| Update rate | 5–10 Hz |

Note: at 1 Hz, two vehicles closing at a combined 120 km/h move about 33 m between updates, hence 5–10 Hz plus prediction.

## 16. Repository layout

```
v2v-dipper/
  v2v/        packet.py, geometry.py, mapmatch.py, tracker.py, trigger.py, beam_fsm.py, channel.py, sensors.py
  sim/        networks (OSM-derived), routes per scenario, runner.py (TraCI loop)
  analysis/   metrics.py, glare.py, plots.py
  tests/      FSM, geometry, CPA, release rule (no SUMO required)
  README.md   problem, how it works, setup and run, components and cost, results including failures, demo and pitch links, team roles
```

## 17. Build order and schedule

Today is 15 Dec; submission closes 20 Dec.

| Dates | Work |
|-------|------|
| 15–16 Dec | Register on Unstop; idea submission; packet, geometry, CPA, beam state machine with unit tests |
| 17–18 Dec | SUMO scenarios (OSM import), sensor/channel/map-error models, metrics runs |
| 19 Dec | Demo video (≤ 2 min, runs from the repository), README, deck (≤ 10 slides) |
| 20 Dec | Submit early in the day |

If time is short, cut in this order: hardware bench test, DEM terrain detail, spoofing scenario. Keep: core logic, penetration sweep, override sweep, failure reporting.

## 18. Limitations to report honestly

- Both vehicles need the module; benefit grows with penetration. No benefit for unequipped vehicles, two-wheelers, cyclists, pedestrians, tractors.
- GPS position error of a few metres: enough for ≥ 100 m dip distances, not lane-level decisions.
- OSM quality varies on rural Indian roads; DEM is coarse. A wrong or missing `layer`/`bridge` tag either leaves a false dip (missing) or removes a needed dip (wrong); the second is the dangerous one (suite case `map_wrong_layer_tag`).
- Simulation is not the road: real GPS, radio and optics behaviour needs hardware testing.
- Glare metric is a modelled proxy.
- The curve prediction assumes constant speed and yaw rate; a road that changes curvature inside the prediction horizon, or noisy yaw-rate data, will degrade it. Tested only on circular arcs with perfect yaw rate.
- Noise robustness has been tested only on a straight road with independent Gaussian noise; real GPS error is correlated and biased.
- - A false dip costs visibility; a 60 s suspension leaves the system off exactly when a second vehicle may arrive.
- Security: unsigned packets can be spoofed (forced dips) and fixed IDs allow tracking; rotating IDs and signed messages are future work.
- Fog, rain, dust and street lighting change whether high beam is useful; the ambient-light gate alone does not cover them.
- Functional safety: a lighting function should have a hazard analysis (hazard: false dip or failure to restore; mitigations: driver override, pass-through fail-safe). A one-paragraph treatment goes in the pitch.

## 19. Open items

- [ ] Cited source for India night-crash and glare figures (Problem section)
- [ ] Cited source for baseline driver dip behaviour and glare thresholds / beam intensity pattern
- [ ] Per-part cost for the README: prototype reference prices added 16 Dec (search-result snapshots, not re-checked on the pages); headlamp output, power input and enclosure still unpriced; choose the actual parts
- [ ] Verify: ABS mandate dates, AIS-140, UN lighting regulations, radio standard and spectrum in India
- [ ] Fix the override gesture (HMI)
- [ ] Decide: on suspension expiry mid-encounter, dip immediately or wait for the encounter to end
- [ ] Tune `suspension_floor_s` and `d_min` (150 m) and check the real-driver override behaviour (no source yet)
- [ ] Level gate: measure real barometer offsets and vertical-pair angle accuracy on hardware (all sensor errors are placeholders); confirm the deck-to-road height difference (7 m assumed); map: verify the bridge/tunnel level heuristic against Indian OSM practice; ODbL share-alike scope for results [VERIFY]
- [ ] **Does the AG15 report per-port phase (or anything the vertical-pair angle can be derived from)?** Not found in public documents; needs the Quectel AT command manual or a support query. If not, the angle source cannot work with this module and the level gate falls back to map + barometer (sweep results: 0/15/55 % missed at offset sd 0.5/1.5/3.0 m) [VERIFY]
- [ ] Hardware: AG15 antenna port count (3: two C-V2X, one GNSS) is from the V1.1 specification sheet; a later datasheet copy words it differently. Check the current datasheet [VERIFY]
- [ ] Hardware: 5.9 GHz half-wavelength spacing (about 2.5 cm) is my own calculation; the band for India is [VERIFY]
- [ ] Hardware: the pod-to-control-unit data link is undecided (USB, UART or CAN over a few metres). Light sensor and barometer use I2C, which is unreliable over a long cable, so the pod may need a small microcontroller that reads them and forwards the values [VERIFY]
- [ ] Hardware: block-model sizes marked ASSUMED in `hardware/cad/layout_spec.py` (ESP32 height, CAN module, converter, relay, terminal block, antennas, patch, sensor boards) must be replaced with datasheet values; the tray interior (96 x 96 x 48 mm) was estimated, not extracted from the FreeCAD file
- [ ] Hardware (D15): the DCP.5900 datasheet's gain and efficiency figures disagree with each other (cover 5.89 dBi / >75 %, table 5.1 dBi / 55 %); the pod board is 80 x 48 mm, not the 70 x 70 mm square plane the patch is tuned for; the GNSS antenna is active (a bias tee is on the pod schematic, which parts to fit depends on whether the AG15 gives bias); RHCP patch against vertically polarised V2X is a possible 3 dB loss. All [VERIFY]
- [ ] Hardware: the lower antenna of the vertical pair sits about 15 mm above the roof sheet, which will affect its pattern; check by test or electromagnetic simulation before trusting the angle source [VERIFY]
- [ ] Product design: pod sealing and temperature ratings, mounting method and cable route are not specified yet; do not quote an IP rating or temperature range until parts are chosen [VERIFY]
- [ ] Hardware note: GPS course at standstill is unreliable; the standoff fix needs a held heading or compass on the real module
- [ ] Decide whether to add a speed-versus-displacement consistency check against static phantoms (risk of false rejects under GPS noise, not yet evaluated)
- [ ] Tune all [P] parameters in simulation
- [ ] Confirm solo or team, for README roles
- [ ] Confirm SUMO installation (`sumo --version`)
