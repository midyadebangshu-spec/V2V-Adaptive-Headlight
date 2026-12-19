# Hardware: two-part retrofit module (design stage)

Decisions D9 to D14 in `DESIGN_SPEC.md`. Simulation and design stage only: nothing here has been built or tested on a vehicle.

| Part | Contents | Mounting |
|---|---|---|
| Roof pod | Quectel AG15 radio, two stacked 5.9 GHz antennas, GNSS antenna, light sensor, barometer | Adhesive gasket plus four magnets in the base plate (D13) |
| Control unit | ESP32-S3-WROOM-1 module on its own board, CAN transceiver, 12 V to 5 V buck, 3.3 V LDO, terminals, beam-veto relay | Two tabs (screws or cable ties), inside the car near the headlight circuit |

One cable joins them (power plus a data link, undecided). The relay is closed when unpowered, so a dead unit or a lost pod leaves the driver in control.

See also [INSTALLATION.md](INSTALLATION.md) for the draft fitting sheet.

## Pictures

Renders made from the routed boards with `kicad-cli pcb render` (KiCad 10). They show a **design**, not a built board. Parts without a 3D model (the AG15 radio, the two 5.9 GHz patch antennas and the GNSS antenna) are not drawn, so the pod board looks emptier than the real one would.

| | |
|---|---|
| ![Control unit, top](images/control_unit_top.png) | ![Control unit, 3D view](images/control_unit_3d.png) |
| Control unit, top view (116 x 86 mm) | Control unit, 3D view |
| ![Pod board, top](images/pod_top.png) | ![Pod board, bottom](images/pod_bottom.png) |
| Pod board, top (80 x 48 mm) | Pod board, bottom (the AG15 placeholder footprint has no 3D model) |

Renders of the assembly (made by `cad/dump_assembly_mesh.py` and `cad/render_modules.py` from `cad/V2V_assembly.FCStd`). Colours are illustrative, the AG15 radio is not modelled, and the case sizes are partly assumed.

![The two modules side by side](images/modules_overview.png)

![Control unit case: tray, board, lid](images/control_unit_case.png)

![Roof pod with the shell drawn transparent](images/pod_case.png)

## File formats

| What | Files | Format |
|---|---|---|
| Schematics | `kicad/*.kicad_sch`, `kicad/*.pdf` | KiCad 10 native (open, text), PDF export |
| Boards | `kicad/*.kicad_pcb` | KiCad 10 native, routed |
| Boards in 3D | `kicad/control_unit_board.step`, `kicad/pod_board.step` | **STEP** |
| Cases and assembly (3D) | `cad/V2V_enclosures.step`, `cad/V2V_assembly.step` | **STEP** |
| Case parts for printing | `cad/*.stl` | **STL** |
| Case source models | `cad/*.FCStd` | FreeCAD native |
| Manufacturing data | `fab/<board>/` (Gerbers, drill, positions, BOM) | standard Gerber and Excellon formats; **not a release**, see `fab/README.md` |

STEP and STL open in most CAD tools (FreeCAD, Fusion, SolidWorks, Onshape, KiCad's 3D viewer). The AG15 and antennas are placeholders in the STEP files; the case sizes are assumptions (see below).

## Files

`kicad/` (boards, made with KiCad 10):
- `control_unit.kicad_sch/.kicad_pcb`, `pod.kicad_sch/.kicad_pcb`: schematic and routed board for each part; `*.pdf` are schematic exports, `erc_*.rpt` and `drc_*.rpt` the check reports.
- `control_unit.py`, `pod.py`, `kigen.py`: generate the schematics (needs `pip install kiutils`).
- `tidy_silk.py` (silkscreen), `make_fab.sh` (Gerbers, drills, positions and BOM into `../fab/<board>/`; not a release, see below).
- `build_boards.py`, `route_prep.py`, `route_finish.py`, `make_boards.sh`: netlist to real footprints, placement, Freerouting, ground pours, DRC, 3D export. Freerouting 2.6.0 is not in the repo (GPL; the CLI bundle `freerouting-cli-2.6.0-linux-x64.tar.gz`, 23,049,014 bytes, sha256 `dafccebde17577c6752e755eaba40504a6b37df03842b57be8b1bc9d17132445`, from the v2.6.0 release at github.com/freerouting/freerouting, was used because the jar needs Java 25); point `FR` at its CLI. `make_boards.sh` rebuilds both boards; for the pod alone set `V2V_ONLY=pod` for `build_boards.py`, so the routed control unit is not overwritten.
- `V2V_Parts.pretty/`: the only invented footprint, an AG15 placeholder (see below).
- `control_unit_board.step`, `pod_board.step`: the boards with KiCad's 3D component models, used by the fit check.

`cad/` (cases, FreeCAD, run with `freecad.cmd -c "exec(open('<path>').read())"`; the snap FreeCAD only reads files outside hidden folders under your home directory):
- `layout_spec.py`: case, board and fixing sizes, each marked sourced or ASSUMED.
- `build_enclosures_fc.py`: tray, lid, pod shell and base, with standoffs, posts and wall ports; writes `V2V_enclosures.FCStd/.step` and `.stl` files.
- `fit_boards_fc.py`: puts the real boards into the cases, tests every component solid against the case, reports lid clearance, and writes `V2V_assembly.FCStd/.step`.

`video/`:
- `V2V_hardware_design_walkthrough.mp4`: a supplementary walkthrough of the hardware design (2:24, 1920 x 1080). It is **not** the demo video (that is in the Drive folder linked from the main README). **It shows a design only: nothing is built or tested, the AG15 is a placeholder, and the night-road scene is simulation.** Its last section lists what is still open.

## What is real and what is not

- **Real:** footprints and 3D models for the ESP32-S3-WROOM-1, CAN transceiver, buck regulator, LDO, barometer, relay (Omron G5LE class), screw terminals, pin headers, buttons, capacitors, inductor, diodes and U.FL connectors come from KiCad's standard libraries. Board outlines, hole positions and the case ports follow from them.
- **Not real:** the **AG15** has no public footprint or 3D model, so `V2V_Parts.pretty/AG15_PLACEHOLDER` has an outline of 28.0 x 32.0 mm (reseller drawing) and an **invented** row of nine pads, with no 3D model. The **VEML7700** is a four-pin header standing in for a breakout. The **antenna** 3D shapes are plain boxes (Taoglas gives no 3D model in the datasheets I read; their sizes are from the datasheets). The 5.9 GHz and GNSS **RF nets are left unrouted on purpose**: a 50 ohm feed needs the real AG15 pad layout and a stack-up, and the DRC reports those three connections as unconnected.
- **Case sizes** (wall thickness, standoffs, posts, screw heads, light pipe) are my assumptions.

## Antennas (chosen 17 Dec)

| | 5.9 GHz, two of them | GNSS, one |
|---|---|---|
| Part | Taoglas DCP.5900.12.4.A.02 | Taoglas AGGBP.SLS.25A.07.0060A |
| Type | passive ceramic patch, RHCP, 50 ohm, 5850 to 5925 MHz | active patch with SAW, 13.1 to 13.8 dB LNA (+/-1), noise figure 2.0 to 2.5 dB, 1.8 to 5 V, 3 to 24.5 mA typical |
| Size | 12 x 12 x 4 mm, 2.1 g, feed pin 0.85 mm x 2.4 mm | 25.1 x 25.1 x 8.6 mm including shield case, 13 g |
| Connection | pin through a 1 mm hole in the board; feed line on the other face | 60 mm coax, U.FL (IPEX MHF1) plug into the pod's U.FL socket |
| Mounting | double-sided adhesive on the ground plane | not stated; adhesive under the roof of the shell (assumed) [VERIFY] |
| Datasheet | SPE-15-8-071-F | SPE-19-8-081-B |

Both datasheets are from taoglas.com. What they mean for this design:
- **The DCP datasheet disagrees with itself.** The cover says peak gain 5.89 dBi and efficiency above 75 %; the specification table says 5.1 dBi, 55 % and an average gain of -2.6 dB; the plotted curves show about 6 dBi and 80 to 90 % across the band. All are measured on a 70 x 70 mm ground plane. I have not used any of these numbers in the simulation; ask Taoglas which is right.
- **Ground plane.** The patch is tuned for its centre on a square 70 x 70 mm ground plane, and Taoglas says an off-centre position or a different plane needs a custom-tuned part (NRE and MOQ). The pod board is 80 x 48 mm with the feed pins at x = 48 (centre of the pair at y = 24), so expect detuning and a distorted pattern. Whether it works is not known without an electromagnetic simulation or a network-analyser measurement [VERIFY].
- **Polarisation.** The patch is right-hand circular. V2X radios commonly use vertically polarised antennas [VERIFY]; a circular antenna receiving a linear signal loses about 3 dB in theory.
- **Spacing.** The feed pins are 25.4 mm apart (half a wavelength at 5.9 GHz), top and bottom. Whether the AG15 reports per-port phase is still open (D14).
- **Footprint.** `V2V_Parts.pretty/DCP_5900_12_4_A_02` is made by hand from the datasheet drawings: 1 mm hole, 2.5 mm pad, 3.0 mm pour keep-out on the patch side and 3.5 mm on the line side (rule areas in the board). The pin sits 0.7 mm off the body centre as read from the drawing; the tolerance is not stated [VERIFY before ordering boards].
- **GNSS bias.** The GNSS antenna is active and needs 1.8 to 5 V on the same coax. The pod now has a bias tee: a DC-block capacitor in the line, a 47 nH choke and a 0 ohm link from 3.3 V. Fit all three (100 pF block) if the AG15 gives no antenna bias; if it does, fit the block as 0 ohm and leave the choke and link off. Which applies is unknown to me [VERIFY], and so is the choke's self-resonance above 1.6 GHz.
- **GNSS bands.** The datasheet ticks GPS L1, GLONASS L1, Galileo E1, BeiDou B1 and SBAS; L5 is not ticked, so NavIC L5 would not be received [VERIFY whether the AG15 supports it].
- **Cable.** The 60 mm (+/-3) cable reaches the socket easily: the straight distance from the antenna to the socket is under 25 mm in the CAD.

## Not decided or not checked

- Pod-to-control-unit data link; I2C sensors over a long cable may need a small microcontroller in the pod.
- Whether the roof is steel or not, and magnet effect on paint; magnet holding force is not calculated.
- Sealing, temperature and UV ratings; the print material for a sun-heated roof pod. No rating is claimed.
- Effect of the roof sheet on the lower antenna of the vertical pair.
- The `cad_sources` files are marked "Proprietary" in the drawing; keep them out of the public repository until the terms are checked.

## Schematics (`kicad/`, design stage)

Two KiCad 10 schematics, generated by `control_unit.py` and `pod.py` (helper `kigen.py`, needs `pip install kiutils` and the `KICAD_SYMBOLS` environment variable pointing at KiCad's symbol folder). Parts are joined by net labels, not drawn wires, so the sheets are a connection list more than a pretty drawing. PDFs are exported next to them; ERC reports are `erc_*.rpt`.

- **Control unit:** 12 V input with fuse, reverse-polarity diode and TVS; 5 V buck and 3.3 V LDO; ESP32-S3-WROOM-1 module with reset, boot and programming header; CAN transceiver on the ESP32 CAN controller; beam-veto relay wired so the contact is closed with no power; beam-state sense dividers; pod cable; status LED.
- **Roof pod:** cable connector, 3.3 V regulator, AG15 block, two 5.9 GHz patch footprints (feed pin only), one U.FL socket for the GNSS cable, barometer, light sensor, I2C pull-ups.

What the ERC result does and does not mean:
- Control unit: ERC finds nothing (0 violations).
- Pod: 9 findings, all expected. AG15 supply, PWRKEY and RESET are not designed yet; the I2C bus has no driver on this sheet because the control unit is a separate sheet; the library `V2V_BLOCK` is embedded, not installed.
- **A clean ERC does not mean the circuit works.** Nothing was simulated or built.
- The AG15 and VEML7700 are block symbols with placeholder pin numbers (the VEML7700 footprint is a plain header). Quectel's hardware design guide is behind a login. Replace them before drawing a board.
- Values marked TBD, [P] or [VERIFY] are placeholders. In particular: converter and diode ratings, relay contact rating, whether the relay can break the high-beam line at all (car dependent), ESP32 CAN controller use, and the pod data link.
- CAN pins, the ESP32 pin assignment and the I2C pins are my choices, not checked against the ESP32-S3 datasheet [VERIFY].
- No PCB layout exists yet.

## Boards (`kicad/*.kicad_pcb`)

Two-layer boards made from the schematics' netlists. Placement is scripted: the large parts have fixed poses, small parts are placed next to the part they connect to most. Routing is by Freerouting; both boards have a ground pour on both layers.

| | Control unit | Roof pod |
|---|---|---|
| Size | 116 x 86 mm, corner notches around the case posts, four M3 holes | 80 x 48 x 1.6 mm (widened from 64 mm, see below), four 2.7 mm holes |
| Routed | all connections | all except the three RF nets |
| KiCad DRC | no electrical errors; 16 silkscreen-over-copper and 15 silkscreen-overlap warnings | 5 unconnected (the RF nets, including the antenna side of the GNSS bias tee); 13 silkscreen-over-copper, 2 silkscreen-overlap warnings |
| Rules used | 0.2 mm tracks, 0.15 mm clearance, 0.5/0.25 mm vias; 0.8 mm for 12 V, 5 V, the switching node and the headlight lines HB_IN and HB_OUT | same; 0.8 mm for the pod supply |

Fit in the case (`fit_boards_fc.py`, real component solids): no component touches the tray, lid, shell or base; the tallest control-unit part sits 3.3 mm under the lid; no collision with the screw heads, the light pipe, the two patch antennas (12 x 12 x 4 mm boxes), the GNSS antenna (25.1 x 25.1 x 8.6 mm box) or the light sensor. The pod fit used the new 80 mm board.

Findings that changed the design:
- Seen from above, the real board is a mirror image of my earlier block layout, so the terminals face the **-Y wall** and the pod header the -X wall; the case ports moved to match.
- The relay footprint is 17.1 x 23.1 mm; my earlier 21 x 16 guess was wrong, it still fits.
- The first placement put the reset button inside the ESP32 antenna keep-out; the router would not finish until it was moved.
- With the real antennas the pod board had to change: the patches need their feed pin through a hole in the board and the feed line on the opposite face, so the AG15 moved to the back face. On the old 64 x 48 mm board the AG15 (28.6 x 32.6 mm), two patches and two headers did not fit without putting header pins under the AG15, so the board is now 80 x 48 mm (the shell interior is 86 mm wide). Posts, screw holes and the rear cable exit follow from `layout_spec.py`.
- The pod header now faces +X so its cable leaves through the rear (+X) exit in the shell.
- The control-unit tray script had no cut for the three ports on the -Y wall; that is fixed and the cases rebuilt.

What this does not show:
- **Nothing has been fabricated, powered or tested.** A clean DRC only checks KiCad's rules against my assumed limits (0.15 mm clearance and 0.2 mm tracks; check against the real board house [VERIFY]).
- Track widths: 0.8 mm for the 12 V, 5 V and headlight (HB_IN, HB_OUT) tracks. By the IPC-2221 external-layer formula (1 oz copper, 10 K rise) 0.8 mm carries about 2 A; that is a design assumption, not a measured rating, and the real current on the headlight line is unknown [VERIFY per car]. The relay coil line is 0.2 mm (tens of milliamps). Copper weight and the fuse rating were not checked against each other.
- ESD, EMC, creepage and clearance for 12 V automotive transients were not checked.
- The ESP32 pin assignment, CAN controller use and relay pin roles come from my reading of the KiCad symbols [VERIFY against the Espressif and Omron datasheets].
- Silkscreen: references are 0.8 mm and mounting-hole labels hidden (`tidy_silk.py`); KiCad still warns about silkscreen over pads, which the board house clips. Not checked on a real print.
- Terminal and header orientation was not checked against real wire-entry direction.
