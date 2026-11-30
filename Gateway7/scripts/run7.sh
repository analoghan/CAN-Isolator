#!/bin/sh
# Rebuilds the rev C1 board: place + pre-route -> routing -> pours/stitching -> checks.
#
#   ./run7.sh                          use the saved routing (gw7.ses): gives the rev C1 board
#   FR=/folder ./run7.sh --reroute     autoroute again with freerouting-1.9.0.jar from that folder (needs Java).
#                                      Gives a DIFFERENT board each time. Kept as gw7_new.ses, gw7.ses isn't touched.
#
# OVERWRITES ../DTM4CanGateway7.kicad_pcb, including edits made in KiCad. The old board is kept
# as ../DTM4CanGateway7.kicad_pcb.<date>.bak. Close the board in KiCad first.
# Exits with an error if the result has DRC errors, unconnected items or schematic mismatches.
set -eu
cd "$(dirname "$0")"
KICAD=${KICAD:-/Applications/KiCad/KiCad.app/Contents}
PY=$KICAD/Frameworks/Python.framework/Versions/Current/bin/python3
PCB=../DTM4CanGateway7.kicad_pcb
case "${1:-}" in
  "") REROUTE=0 ;;
  --reroute) REROUTE=1; : "${FR:?set FR to the folder that holds freerouting-1.9.0.jar}"
             [ -f "$FR/freerouting-1.9.0.jar" ] || { echo "no freerouting-1.9.0.jar in $FR"; exit 1; } ;;
  *) echo "usage: run7.sh [--reroute]"; exit 2 ;;
esac
[ -x "$PY" ] || { echo "KiCad's Python not found at $PY"; exit 1; }
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
BAK="$PCB.$(date +%Y%m%d-%H%M%S).bak"
cp -p "$PCB" "$BAK"; echo "old board kept as $BAK"
fail() { cp -p "$BAK" "$PCB"; echo "FAILED: $1. The old board was put back."; cat "$2" | tail -15; exit 1; }

"$PY" gen_pcb7.py dsn "$T/gw7.dsn" >"$T/log" 2>&1 || fail "gen_pcb7.py" "$T/log"
SES=gw7.ses
if [ $REROUTE = 1 ]; then
  (cd "$T" && java -jar "$FR/freerouting-1.9.0.jar" -de gw7.dsn -do gw7.ses -mp "${MP:-40}" -inc GND -da >fr.log 2>&1) || fail "Freerouting" "$T/fr.log"
  [ -s "$T/gw7.ses" ] || fail "Freerouting made no session" "$T/fr.log"
  cp "$T/gw7.ses" gw7_new.ses; SES=gw7_new.ses
fi
"$PY" finish_pcb7.py "$SES" >"$T/log" 2>&1 || fail "finish_pcb7.py" "$T/log"
grep -E "^(SES|stitching|GND link)|unlinked" "$T/log" || true
"$KICAD/MacOS/kicad-cli" pcb drc --schematic-parity --format json -o "$T/drc.json" "$PCB" >"$T/log" 2>&1 || fail "DRC didn't run" "$T/log"
"$PY" - "$T/drc.json" <<'PYEND'
import json, sys
d = json.load(open(sys.argv[1]))
err = [v for v in d['violations'] if v['severity'] == 'error']
bad = err + d['unconnected_items'] + d['schematic_parity']
print('DRC: %d errors, %d unconnected, %d schematic mismatches, %d warnings'
      % (len(err), len(d['unconnected_items']), len(d['schematic_parity']), len(d['violations']) - len(err)))
for v in bad: print('  ', v['description'])
sys.exit(1 if bad else 0)
PYEND
