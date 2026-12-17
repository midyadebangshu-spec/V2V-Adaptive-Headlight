#!/usr/bin/env bash
# Fabrication outputs for finished boards: Gerbers, drill files, pick-and-place positions, BOM (written to ../fab/<board>/).
# NOT a release: the AG15 footprint is a placeholder, RF nets are unrouted, and fab limits are unconfirmed. See ../README.md.
set -euo pipefail
cd "$(dirname "$0")"
KC="flatpak run --command=kicad-cli org.kicad.KiCad"
for s in "$@"; do
  o=../fab/$s; rm -rf "$o"; mkdir -p "$o"
  $KC pcb export gerbers $s.kicad_pcb -o "$o/" --layers F.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts >/dev/null
  $KC pcb export drill $s.kicad_pcb -o "$o/" --format excellon --generate-map --map-format pdf >/dev/null
  $KC pcb export pos $s.kicad_pcb -o "$o/$s-positions.csv" --format csv --units mm >/dev/null
  $KC sch export bom $s.kicad_sch -o "$o/$s-bom.csv" --fields 'Reference,Value,Footprint,${QUANTITY}' --group-by Value,Footprint --ref-range-delimiter "" >/dev/null
  echo "$s: $(ls "$o" | wc -l) files"
done
