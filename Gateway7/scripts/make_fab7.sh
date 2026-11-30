#!/bin/sh
# JLC fabrication + assembly outputs for rev C1: Gerbers/drill zip, BOM and CPL (all SMD parts on the BOTTOM side).
set -e
cd "$(dirname "$0")/.."
K=/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli
PY=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3
N=DTM4CanGateway7
OUT=fab/gerbers_rC1
rm -rf "$OUT" && mkdir -p "$OUT"
$K pcb export gerbers --layers F.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,Edge.Cuts \
   --subtract-soldermask --no-x2 --use-drill-file-origin -o "$OUT/" $N.kicad_pcb >/dev/null 2>&1
$K pcb export drill --format excellon --excellon-separate-th --excellon-units mm --drill-origin absolute \
   -o "$OUT/" $N.kicad_pcb >/dev/null 2>&1
(cd "$OUT" && rm -f ../${N}_rC1_JLC.zip && zip -q ../${N}_rC1_JLC.zip *)
$K pcb export pos --side back --format csv --units mm -o /tmp/gw7_pos.csv $N.kicad_pcb >/dev/null 2>&1
$PY scripts/bom_cpl7.py /tmp/gw7_pos.csv
$PY scripts/pin1_map.py
ls -la fab
