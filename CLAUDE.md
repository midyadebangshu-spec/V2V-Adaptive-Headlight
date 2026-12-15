# CLAUDE.md

## Project

V2V adaptive headlight dipper: a proof-of-concept Python simulation (SUMO + TraCI, our own V2V and beam logic) for Road Safety Hackathon 2027 (CoERS, IIT Madras), Theme 1. Submission closes **20 Dec 2026**.

**`DESIGN_SPEC.md` is the source of truth** for design decisions, state machine, parameters, metrics and scenarios. Read it before changing behaviour. If code and spec disagree, flag it and update the spec deliberately; do not drift silently.

## Status

Spec written. Core logic in `v2v/` is built and unit-tested (`params`, `packet`, `geometry`, `trigger`, `tracker`, `beam_fsm`, with a decision log in `controller.events`). The SUMO runner works: `sim/` (scenarios `straight` and `curve`, TraCI runner, sensor/channel/driver models) and `analysis/` (metrics, plots). The `traffic` scenario and the penetration sweep (`python -m sim.sweep`) are built. The scenario suite (`python -m sim.suite`: parallel, median, same-direction, overtake, braking, standoff, turn-off, dropout, spoofing) and the override sweep (`python -m sim.suite --override-sweep`) are built. Not built yet: map-error model, hill/swerve scenarios, OSM map matching, photometric glare model, `README.md`.

Run a comparison: `./.venv/bin/python -m sim.run --scenario straight --compare --plot output/straight.png` (add `--gui` to watch; `output/` is git-ignored).

Environment: virtual env at `.venv` (SUMO 1.29.0 via pip). Run tests with `./.venv/bin/python -m pytest -q` (about 96 tests; the SUMO integration tests and the Monte Carlo noise tests are the slow ones, a few minutes in total; do not run them while a sweep is using the CPU).
`sumo-gui` must be launched as a separate process with `--start` and an explicit `--remote-port`, then connected with `traci.init(port)`; `traci.start([... "sumo-gui" ...])` hangs.

## Design rules that must hold

- **Veto-only.** The system may only suppress high beam, never turn it on. Output = driver requests high AND NOT veto.
- **Driver always wins.** An override suspends the system until the overridden encounter is over (adaptive: floor 5 s, cap 60 s; a vehicle not tracked at override time re-engages it at once). A fixed 60 s clock is a selectable mode. While suspended, keep broadcasting the true beam state.
- **Fail-safe is pass-through.** Module fault, power loss or invalid GPS means the driver controls the beam as in a car without the system.
- **Soft gates (daylight, low speed) never lift the veto mid-encounter** and have hysteresis; hard gates (fault, no GPS) pass through but keep engagement memory.
- **Validate packets** (age, order, plausibility) before they touch a track; a stale or replayed packet must never regress a track.
- **A track that stops being oncoming without passing is dropped** after `irrelevant_hold`; the veto must not stick forever.
- **Early release is the harmful error.** While packets arrive, release only on measured evidence for every tracked vehicle: seen to pass, 1 s floor after crossing, and measured separation ≥ `gap_needed`. The crossing-time estimate + allowance is only a fallback for lost packets, with capped extrapolation.
- **Packets carry the sensed beam state**, not the intended one.
- **Vehicle speed, not dashboard speed.** Wheel speed first, GPS Doppler as fallback.

## Code conventions

- Core logic in `v2v/` must **not import SUMO or TraCI**. It takes plain inputs and returns decisions, so it is unit-testable. Only `sim/` touches SUMO.
- Every random model (GPS, speed, channel, map error) takes an explicit seed. Runs must be reproducible.
- All tunable numbers live in one parameters module, not inline. Values marked `[P]` in the spec are placeholders, not validated figures; keep them labelled that way in code comments.
- Python only. Prefer the standard library plus numpy/matplotlib; add dependencies sparingly because judges must be able to rerun everything from the repo.
- Add unit tests for any change to geometry, time-to-crossing, the state machine or the release rule.

## Simulation

- Headless `sumo` for Monte Carlo and metric runs; `sumo-gui` only for scenarios recorded for the demo.
- GUI: colour vehicles by beam state, draw beam cones and radio range as polygons via TraCI. No night look is wanted.
- Inject sensor, channel and **map errors**; a perfect map flatters the design.
- Include the penetration-rate sweep and the override-suspension sweep (0/10/30/60 s).

- The glare metric is a **geometric proxy with placeholder numbers**. Never quote a glare reduction without stating the assumed glare range (the metrics print a sweep). After an oncoming pass the beams point away from each other, so a post-pass hold is not about mirror glare.

- Metrics use the module's decision log joined to simulator truth. An **early release** means the beam was actually released while the partner was still approaching; keep a hand-built trace test that must flag one, because an earlier version of the metric could never fire.
- Glare reduction grows roughly like p squared with penetration (both vehicles must be equipped). Never present a single-penetration number without saying so.
- Do not launch background jobs with `&` inside a background command: the wrapper exits at once and the job is silently orphaned.

## Honesty rules (hackathon requirement)

- Never invent statistics, costs, standards or regulation details. Mark unverified claims **[VERIFY]** and keep the open-items list in the spec up to date.
- Report failure cases and limitations with the results, not only the wins.
- Simulation results are not road results; say so wherever results are presented.

## Working with the user

- The user is the project owner (Deb M). Decisions already made are in the spec's decisions log; do not reopen them without a reason.
- Do not commit unless asked.
