<p align="center"><picture><source media="(prefers-color-scheme: dark)" srcset="assets/logo-symbol-white.svg"><img src="assets/logo-symbol-black.svg" alt="V2V Adaptive Headlight System logo: two headlamps dipping their beams, linked by a wireless signal" width="200"></picture></p>

# V2V Adaptive Headlight System

A proof of concept for **Road Safety Hackathon 2027 (CoERS, IIT Madras), Theme 1: Safer Speeds on Rural Roads and Highways (night visibility)**.

Each vehicle broadcasts its position, speed, heading and beam state. Each vehicle then decides, on its own, to **suppress its own high beam** when an oncoming vehicle is close, and to hand it back after the two have passed. The driver never has to remember to dip, and never loses the right to override.

> **This is a simulation.** All results come from a SUMO traffic simulation with our own V2V and beam logic. Real GPS, radio and optics behaviour has **not** been tested, and every tunable number is a placeholder until tuned. Read [RESULTS.md](RESULTS.md) for the numbers and their caveats before quoting any of them.

**The hardware design** (a roof pod and a control unit; design stage, nothing built or tested; sizes partly assumed, AG15 radio not modelled):

<p align="center"><img src="hardware/images/modules_overview.png" alt="Render of the two modules: the control unit case and the roof pod with a transparent shell" width="760"></p>

## Problem

High-beam glare from oncoming vehicles on unlit rural roads blinds drivers at the moment they most need to see. Drivers often forget or decline to dip. *Night-crash and glare statistics for India: to be added with citations. [VERIFY]* We have not put any figure here because we have not yet checked a source.

## How it works

```
 own sensors (wheel speed, yaw rate, GPS, beam state, ambient light)        other vehicles' packets
              |                                                                    |
              v                                                                    v
        own-state estimate  ------------>  track manager (validate, order, age) ---+
                                                     |
                                   relative geometry + predicted closest approach
                                                     |
                          oncoming test  ->  dip trigger  ->  beam state machine
                                                     |
                      output high beam  =  driver requests high  AND NOT veto
```

- **Veto only.** The system can only suppress a high beam, never turn one on. Output = driver requests high AND NOT veto.
- **Driver always wins.** An override suspends the system until the overridden encounter is over (at least 5 s, at most 60 s). A vehicle the system had not seen at that moment re-engages it at once. While suspended it still broadcasts the true beam state.
- **Fail-safe is pass-through.** Module fault, power loss or invalid GPS: the driver controls the beam as in a car without the system.
- **Curve-aware trigger.** It predicts the closest approach along each vehicle's arc (constant speed and yaw rate), so two cars on a bend are recognised. A vehicle dips at about 5 s before the crossing, or within 150 m when closing slowly, including a standoff between stopped cars.
- **Release on evidence, not on a timer.** While packets arrive, the beam is released only when the other vehicle has been *seen to pass*, a second has gone by, and the measured separation is at least 50 m. The crossing-time estimate plus an allowance is only the fallback when packets are lost. A track that stops being oncoming without passing (a turn-off, say) is dropped after 3 s, so the veto cannot stick.
- **Packets are validated** (age, order, speed, position jump) before they touch a track, so a stale or replayed packet cannot move a track backwards.
- **Vehicle speed, not dashboard speed.** Wheel speed first, GPS Doppler as a fallback.

### The decision, step by step

1. **Own state.** Wheel speed, yaw rate, GPS position and course, beam state and ambient light.
2. **Packets in.** Each received packet is checked (age, order, plausible speed and position jump) and then updates that vehicle's track.
3. **Oncoming test.** Both vehicles are stepped forward along constant-speed, constant-yaw-rate arcs to find the predicted closest approach. The other vehicle counts as oncoming if its heading is within 30 degrees of opposite, the predicted miss distance is under 20 m, it is ahead, and it is closing faster than 2 m/s. A stopped car facing us inside 150 m also counts (standoff).
4. **Dip trigger.** Dip when the predicted crossing is within 5 s, or the range is within the larger of 150 m and closing speed times 5 s (capped by radio range), confirmed by 2 packets in a row. All numbers are placeholders [P] in `v2v/params.py`.
5. **Gates.** The system is off in daylight (ambient light above about 50 lux, with hysteresis) and below 40 km/h unless a vehicle faces us within 150 m. Once an encounter is engaged, these soft gates never lift the veto. Module fault or invalid GPS passes the driver's control straight through.
6. **State machine.** `GATED_OFF`, `HIGH_ALLOWED`, `DIPPED`, `SUSPENDED`. Output is high beam only if the driver requests it and the state is not `DIPPED`. A driver override moves `DIPPED` to `SUSPENDED` until the encounter is over (5 to 60 s).
7. **Release.** Per vehicle, only on measured evidence (seen to pass, 1 s after crossing, at least 50 m apart). The crossing-time estimate is the fallback when packets are lost, with capped extrapolation. A track that stops being oncoming without passing is dropped after 3 s.
8. **Decision log.** Every dip, release, override, gate and rejected packet is logged by the controller, and the metrics join that log to simulator truth.

### Flyovers and the map

Position alone cannot tell a flyover from the road beneath it, so two cars on different levels look like a head-on pair. Two optional layers address this, and both can only remove a dip, never add one.

- **Map layer** (`v2v/roadmap.py`, `sim/osmnet.py`). OpenStreetMap roads are loaded as a graph. A stateful matcher places each vehicle on a way (position, heading and continuity with the last match) and reports whether the two vehicles are on unconnected ways at different levels (OSM `layer`, `bridge` or `tunnel` tags). The map must be confident (a clear score gap to the best way on another level) for 3 packets in a row; otherwise the geometric rule decides.
- **Level gate** (`v2v/levelgate.py`). A vehicle is ruled out as being on another level only if the map says so **and** a physical source confirms it, and no source says "same level". The sources are a barometric height difference (the sender's reading rides in the packet's `elevation_m`, the receiver subtracts its own) and the elevation angle of the signal from a vertically spaced antenna pair (height difference = ground range x tan of the angle, used inside 150 m). Each source takes the median of its last 10 samples and answers separated (4 m or more), level (2 m or less) or unknown. Any doubt resolves to a dip, the harmless direction.

The sensor models in the simulator (barometer offset and drift, antenna-angle multipath and pitch error) are placeholders. See the level sweep in [RESULTS.md](RESULTS.md).

### How it is measured

- **Glare exposure** is a geometric proxy: a high beam glares a driver inside its cone, within an assumed glare range, facing it. It is not photometric, so results are always shown across a sweep of ranges. Pairs on different levels are not counted.
- **Early release** (the harmful error) means the beam was actually released while the other vehicle was still approaching. A hand-built trace test must flag one, because an earlier version of the metric could never fire.
- **Unjustified veto time** is the visibility cost: low beam forced with nobody oncoming ahead.
- Also reported: correct-dip rate, dip distance, release lag, flicker, and glare from overridden sources.

The full design, state machine, parameters and open items are in [DESIGN_SPEC.md](DESIGN_SPEC.md), which is the source of truth.

## Packet

| Field | Meaning |
|---|---|
| ID | rotating pseudonym (changes every 300 s) |
| timestamp | sender time |
| lat, lon | GPS position |
| speed | wheel speed (GPS Doppler fallback) |
| heading, yaw rate | GPS course and yaw rate |
| beam state | the **sensed** beam state, not the intended one |
| height (`elevation_m`) | optional barometric height, used only for the level gate; per-unit offset is not removed |

Sent at 10 Hz (a placeholder value). Messages are not signed (see limitations).

## Setup

Tested on Linux with Python 3.12. SUMO is installed from PyPI, so nothing is installed system-wide.

```bash
python3 -m venv .venv
./.venv/bin/pip install -r requirements.txt
./.venv/bin/python -m pytest -q          # about 146 tests; the SUMO ones take a few minutes
```

## Run

```bash
# One scenario, system versus nobody equipped, with a plot
./.venv/bin/python -m sim.run --scenario straight --compare --plot output/straight.png

# Scenarios for sim.run: straight, curve, traffic, parallel, same_direction, overtake, turnoff
# (the braking, standoff and spoofing cases need options and run through sim.suite)
# Watch it in the SUMO GUI (needs a display): beams drawn as cones, vehicles coloured by beam state
./.venv/bin/python -m sim.run --scenario straight --gui

# Watch the 25 cases in the SUMO GUI (needs a display). One run per case (system on, seed 0), one after
# another; the window closes between cases and there is no pass/fail check (that is the plain suite below).
./.venv/bin/python -m sim.suite --list                 # the 25 case names
./.venv/bin/python -m sim.suite --gui all              # every case, in order
./.venv/bin/python -m sim.suite --gui curve            # one case, by name
./.venv/bin/python -m sim.suite --gui curve --delay 400   # slower: milliseconds per step (default 150)

# All 25 cases with pass/fail expectations (a few minutes)
./.venv/bin/python -m sim.suite

# Glare reduction against the share of equipped vehicles, with confidence intervals (about 10 min)
./.venv/bin/python -m sim.sweep --seeds 10 --workers 3 --out output/penetration

# Override-suspension sweep (about 20 min)
./.venv/bin/python -m sim.suite --override-sweep --seeds 8 --workers 3

# Level gate sweep: flyover versus wrong layer tag, by sensor set (about 3 min each)
./.venv/bin/python -m sim.levelsweep --seeds 20 --workers 3 --out output/level_sweep.json
./.venv/bin/python -m sim.levelsweep --seeds 20 --workers 3 --bad 0.3 --out output/level_sweep_bad.json

# Rebuild RESULTS.md from the saved data (copy the JSON from output/ to results/data/ first)
./.venv/bin/python -m analysis.make_results
```

Every random model (GPS noise, packet loss, equipment, driver) takes an explicit seed, so a run is reproducible.

## Results in brief

Simulation only, placeholder glare model. Details, tables and the assumed glare ranges are in [RESULTS.md](RESULTS.md).

- **Head-on, curve, median, overtake, accelerating or braking oncoming car, stopped standoff, 50 % packet loss, turn-off:** the system removes most or all of the modelled glare, with no early release in any run.
- **Benefit needs both vehicles equipped.** In dense traffic, glare reduction grows roughly like the square of the equipped share: about 27 % at half equipped and about 95 % at full equipment (assuming a 200 m glare range; 13 % and 63 % at 400 m). Equipping one vehicle does not protect the other driver.
- **Cost:** about 70 s per run of low beam with nobody oncoming ahead (24 vehicles on 2.5 km), mostly the release delay after each pass.

### Where it fails (also in RESULTS.md)

- **No link, no dip.** If the radio link is down for the whole approach, nothing dips.
- **Unequipped vehicles are invisible.** There is no benefit against old cars, two-wheelers, cyclists, pedestrians or tractors.
- **Spoofing.** A fake but consistent oncoming car forces a dip (lost visibility, never glare). Messages are not signed.
- **Placeholder glare model.** It is geometric, not photometric. The baseline driver never dips, so reductions are upper bounds.
- **Flyovers need a map, and the map can be wrong.** Position alone cannot tell a flyover from the road under it, so without a map the module dips for a car it cannot dazzle (a false dip, the harmless direction). The module only ignores a vehicle when the map says it is on another level AND a barometric height difference or the elevation angle of its signal (vertically spaced antenna pair) confirms it, and any "same level" reading blocks that. In simulation (placeholder sensor errors, 20 seeds per cell) a wrong layer tag on a divided road removed the needed dip in 100 % of runs with the map alone, 15 % with map plus barometer at a 1.5 m offset, and 0 of 20 with map plus barometer plus angle, at the price of confirming only about half to two thirds of true flyovers (the rest keep the harmless false dip). Real barometers and a real antenna pair are not tested yet, and a real flyover only 8 m from a two-way road still gets a false dip.
- **Not modelled yet:** hill crests, swerving, fog and rain; map-based path distance and curvature.

## Repository layout

```
v2v/         core logic, no SUMO: params, packet, geometry, trigger, tracker, beam_fsm, roadmap (map matching), levelgate (level fusion)
sim/         SUMO and TraCI only: scenarios, runner, sensor/channel/driver models, suite, sweep, levelsweep, osmnet (OSM to SUMO and road graph)
tools/       fetch_osm.py: downloads small road extracts
data/osm/    OpenStreetMap extracts (four sections near Chennai) and SOURCES.md
analysis/    metrics (glare, encounters, early releases), plots, RESULTS.md generator
tests/       unit tests for the core (no SUMO) and integration tests (SUMO)
results/     saved result data and plots used by RESULTS.md
hardware/    product design (design stage): enclosures, block-model layout, fit check, sources of third-party CAD
DESIGN_SPEC.md   source of truth for design, parameters, metrics, open items
RESULTS.md       generated results page
```

Core logic in `v2v/` takes plain inputs and returns decisions, so it can be unit-tested and reused on a microcontroller-class target later.

## Components and cost

Prices below are **single-unit retail list prices for prototype reference parts**, taken from web search results on 16 Dec 2026 (the pages were not opened and re-checked). They exclude shipping and tax, are in the currency each seller uses, and change often. They are **not** a production bill of materials and say nothing about cost at volume. We have not chosen these exact parts; they show what a prototype of each function costs.

| Function | Reference part | List price (16 Dec 2026) | Source |
|---|---|---|---|
| Processor | Espressif ESP32-S3-DevKitC-1 (N32R8V variant) | US$17.00 | [Digi-Key](https://www.digikey.com/en/products/detail/espressif-systems/ESP32-S3-DEVKITC-1-N32R8V/15970965) |
| V2V radio (5.9 GHz) and GNSS | Quectel AG15 C-V2X module, module only; it has GNSS built in, so no separate receiver | US$269.00 (reseller; stock status uncertain) | [4gltemall](https://www.4gltemall.com/quectel-ag15.html) |
| Vehicle interface | MCP2515 + TJA1050 CAN module | 150 to 250 INR (India, ex tax) | [IndiaMART](https://m.indiamart.com/proddetail/mcp2515-can-bus-module-with-tja1050-transceiver-13987382830.html) |
| Ambient light sensor | Adafruit VEML7700 breakout | US$4.95 | [Mouser](https://www.mouser.com/ProductDetail/485-4162) |
| Antennas | two Taoglas DCP.5900.12.4.A.02 (5.9 GHz patch) plus one Taoglas AGGBP.SLS.25A.07.0060A (active GNSS patch) | not priced yet | [DCP datasheet](https://www.taoglas.com/datasheets/DCP.5900.12.4.A.02.pdf), [GNSS datasheet](https://www.taoglas.com/datasheets/AGGBP.SLS.25A.07.0060A.pdf) |
| Barometer | not chosen yet | not sourced | |
| Headlamp control output | beam-veto relay, depends on the vehicle's lamp circuit | not sourced | |
| Power input and protection | not specified yet | not sourced | |
| Enclosures | roof pod and control unit case, 3D-printed, magnets and adhesive for the pod (CAD in `hardware/cad/`, sizes partly assumed) | not sourced | |

What the numbers do and do not say:
- The listed US-dollar parts add up to US$290.95, and about 92 % of that is the radio module. Adding the Indian-rupee CAN part gives no meaningful total because the currencies differ.
- The radio standard and spectrum in India are **[VERIFY]**, so the radio line is a stand-in. The ESP32 board has no 5.9 GHz radio; it is listed only as the processor.
- The AG15 has GNSS built in, so a separate GNSS receiver was dropped from the list (decision D11). Antennas, barometer, relay and power parts are not priced yet.
- The hardware design (`hardware/`) now uses the bare ESP32-S3-WROOM-1 module and the TJA1051 CAN transceiver on its own board, not the dev board and the MCP2515 module priced above. Those prices are for the prototype parts and are **not** the cost of the new design; the new parts are not priced yet.

The proof of concept is OEM-first (new cars, like the ABS mandate path). A retrofit kit for older cars and a camera fallback for unequipped vehicles are roadmap phases. The radio standard and spectrum in India are **[VERIFY]**.

## Hardware design (design stage)

The product is a **retrofit kit in two parts**, joined by one cable (decisions D9 to D14 in `DESIGN_SPEC.md`). Nothing has been built or tested on a vehicle.

- **Roof pod**, at the front of the roof: the Quectel AG15 radio, two vertically stacked 5.9 GHz antennas (the pair that gives the elevation angle for the level gate), a GNSS antenna, a light sensor and a barometer. It is held by adhesive and magnets, with no drilling.
- **Control unit**, inside the car near the headlight circuit: processor, CAN interface, power conversion and a beam-veto relay that is closed when unpowered, so a dead unit leaves the driver in control.

Renders of the two routed boards (KiCad 10; a **design**, not built boards; the AG15 and the antennas have no 3D model and are not drawn):

| | |
|---|---|
| ![Control unit, top](hardware/images/control_unit_top.png) | ![Control unit, 3D view](hardware/images/control_unit_3d.png) |
| Control unit, top (116 x 86 mm) | Control unit, 3D view |
| ![Pod board, top](hardware/images/pod_top.png) | ![Pod board, bottom](hardware/images/pod_bottom.png) |
| Pod board, top (80 x 48 mm) | Pod board, bottom (AG15 placeholder footprint) |

`hardware/README.md` lists the files, the file formats (STEP, STL, KiCad, Gerber), the fit check and what is still assumed. Many sizes are placeholders, magnets only work on a steel roof, and no sealing or temperature rating is claimed. Open: whether the AG15 can report the phase difference between its two antenna ports, which the elevation-angle source needs (without it the level gate falls back to map plus barometer).

## Roadmap

OEM option on new cars, then pilot fleets, then lighting standards, then a mandate with a retrofit phase for existing cars. Signed messages, camera fallback, photometric glare model with a cited intensity pattern, path-distance and curvature from the map, map-error sweeps on the real extracts, and a hardware bench test come next. ABS mandate dates, AIS-140 and the UN lighting regulations are **[VERIFY]** before they are cited.

## Demo and pitch

Demo video and slides (Google Drive folder): <https://drive.google.com/drive/folders/1E3ceQtn2oKtvhZHYZzOO0uy6U-KHUriA>

The slides are also in this repository as [PDF](docs/V2V_Adaptive_Headlight_Deck.pdf) and [PowerPoint](docs/V2V_Adaptive_Headlight_Deck.pptx).

## Team

College of Engineering and Management, Kolaghat. Both members are in the 2nd year of the CSE department.

| Name | Contact |
|---|---|
| Debangshu Midya | midyadebangshu@gmail.com |
| Sanket Ghorai | Sanketghorai7@gmail.com |

## Honesty notes

Simulation results are not road results. Numbers marked [P] in the spec and code are placeholders. Claims we have not verified are marked **[VERIFY]**, and the open items are listed in `DESIGN_SPEC.md`.

## Licence and data

Licence: proprietary, all rights reserved. The code and documents may be viewed and run by the Road Safety Hackathon 2027 organisers and judges to evaluate this submission; no other use is permitted without written permission. See [LICENSE](LICENSE). Third-party files keep their own licences (see `hardware/cad_sources/SOURCES.md`). SUMO is installed from PyPI under its own licence.

**Map data:** contains information from OpenStreetMap, (c) OpenStreetMap contributors, available under the Open Database Licence (https://www.openstreetmap.org/copyright). The extracts in `data/osm/` and the road graphs and networks derived from them carry that licence; whether the ODbL share-alike terms reach our simulation results is **[VERIFY]**. The download log is `data/osm/SOURCES.md`.
