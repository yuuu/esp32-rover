#!/bin/sh
# Regenerate main.kicad_sch / main.kicad_pcb from gen/parts.py, then run ERC and DRC.
# Uses the KiCad 10 Docker image; reports go to gen/out/.
set -e
cd "$(dirname "$0")/.."
mkdir -p gen/out
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -v "$PWD":/pcb -w /pcb kicad/kicad:10.0 sh -c '
  mkdir -p /tmp/.config/kicad/10.0 && cp /usr/share/kicad/template/*-lib-table /tmp/.config/kicad/10.0/ &&
  python3 gen/build.py sch &&
  kicad-cli sch upgrade main.kicad_sch >/dev/null &&
  kicad-cli sch export netlist --format kicadsexpr -o gen/out/main.net main.kicad_sch >/dev/null &&
  python3 gen/build.py pcb &&
  kicad-cli sch erc --severity-all -o gen/out/erc.rpt main.kicad_sch | tail -2;
  kicad-cli pcb drc --schematic-parity --refill-zones --save-board --severity-all -o gen/out/drc.rpt main.kicad_pcb | tail -3;
  python3 gen/build.py jlc &&
  kicad-cli sch export pdf -o gen/out/main-schematic.pdf main.kicad_sch >/dev/null &&
  kicad-cli pcb export svg --mode-single --layers F.Cu,F.Silkscreen,F.Fab,Edge.Cuts,F.Courtyard --fit-page-to-board -o gen/out/main-pcb-top.svg main.kicad_pcb >/dev/null'
