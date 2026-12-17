#!/usr/bin/env bash
# Rebuild both boards from the schematics: netlist -> real footprints and placement -> Freerouting -> ground pours -> DRC -> 3D STEP.
# Needs: KiCad 10 flatpak, kiutils (schematic generator), the Freerouting CLI 2.6.0 (set FR to its path), KICAD_SYMBOLS for the generators.
set -euo pipefail
cd "$(dirname "$0")"
KC="flatpak run --command=kicad-cli org.kicad.KiCad"; KP="flatpak run --env=V2V_FPDIR=/app/extensions/Library/footprints --command=python3 org.kicad.KiCad"
FR=${FR:?set FR to the freerouting-cli binary}
python control_unit.py && python pod.py && python libtables.py control_unit.kicad_sch pod.kicad_sch
for s in control_unit pod; do $KC sch export netlist --format kicadxml $s.kicad_sch -o $s.xml; done
$KP build_boards.py                      # real footprints, nets, placement
$KP route_prep.py control_unit pod       # writes the Specctra DSN files
timeout 300 $FR -de pod.dsn -do pod.ses -mp 40 -mt 3
timeout 900 $FR -de control_unit.dsn -do control_unit.ses -mp 25 -mt 3     # the optimiser can take 10+ minutes
$KP route_finish.py control_unit pod     # imports routes, removes the RF nets on purpose, adds GND pours
for s in control_unit pod; do
  cp $s.kicad_pro ${s}_routed.kicad_pro
  $KC pcb drc ${s}_routed.kicad_pcb -o drc_$s.rpt --severity-all --all-track-errors
  $KC pcb export step ${s}_routed.kicad_pcb -o ${s}_board.step --subst-models --no-dnp --force
done
