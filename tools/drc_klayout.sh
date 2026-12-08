#!/usr/bin/env bash
# Design-rule check of a routed fastpnr DEF with IHP's own KLayout DRC deck (in the OpenLane 2
# docker image): the DEF is turned into GDS with the real standard-cell layouts, then checked.
# Prints the number of violations per rule. Metal density rules are listed separately: they
# need metal fill, which no flow step adds yet.
#
# usage: tools/drc_klayout.sh <routed.def>
#        DRC_MODE=tiling DRC_THREADS=4 for a large layout (deep mode can run out of memory)
#        DRC_WINDOW=x0,y0,x1,y1 (um) checks only that window of the layout, in seconds instead of
#        minutes: the layout is clipped there, and violations within 1 um of the window's edge
#        (where the clip cuts shapes) are left out
set -euo pipefail

DEF=$(realpath "$1")
IMAGE=${OPENLANE_IMAGE:-ghcr.io/efabless/openlane2:2.3.10}
PDK_DIR=${PDK_ROOT:-$HOME/ttsetup/pdk}
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
cp "$DEF" "$TMP/in.def"
TOP=$(awk '/^DESIGN /{print $2; exit}' "$DEF")

SRAMS=$( (grep -oE 'RM_IHPSG13_[A-Za-z0-9_]+' "$DEF" || true) | sort -u | tr '\n' ' ')
cat > "$TMP/def2gds.py" <<EOF
import pya
ref = '/pdk/ihp-sg13cmos5l/libs.ref'
opt = pya.LoadLayoutOptions()
cfg = opt.lefdef_config
cfg.map_file = '/pdk/ihp-sg13cmos5l/libs.tech/klayout/tech/sg13cmos5l.map'
lefs = [ref + '/sg13cmos5l_stdcell/lef/sg13cmos5l_tech.lef', ref + '/sg13cmos5l_stdcell/lef/sg13cmos5l_stdcell.lef']
gds = [ref + '/sg13cmos5l_stdcell/gds/sg13cmos5l_stdcell.gds']
for m in "$SRAMS".split():
    lefs.append(ref + '/sg13cmos5l_sram/lef/' + m + '.lef')
    gds.append(ref + '/sg13cmos5l_sram/gds/' + m + '.gds')
cfg.lef_files = lefs
cfg.macro_layout_files = gds
cfg.macro_resolution_mode = 2
cfg.read_lef_with_def = False
layout = pya.Layout()
layout.read('/w/in.def', opt)
layout.write('/w/out.gds')
window = "${DRC_WINDOW:-}"
if window:
    x0, y0, x1, y1 = [float(v) for v in window.split(',')]
    top = layout.top_cell()
    box = pya.DBox(x0, y0, x1, y1).to_itype(layout.dbu)
    clip = layout.clip(top.cell_index(), box)
    layout.rename_cell(clip, 'DRC_WINDOW')
    o = pya.SaveLayoutOptions()
    o.add_cell(clip)
    layout.write('/w/window.gds', o)
EOF
GDS=/w/out.gds
if [ -n "${DRC_WINDOW:-}" ]; then GDS=/w/window.gds; TOP=DRC_WINDOW; fi
# deep (hierarchical, the default) or tiling (500 um tiles on DRC_THREADS threads: far less
# memory on a large tile, such as a Tiny Tapeout 8x4)
MODE=${DRC_MODE:-deep}
THREADS=${DRC_THREADS:-$(nproc)}
docker run --rm -v "$TMP:/w" -v "$PDK_DIR:/pdk:ro" "$IMAGE" bash -c "
  klayout -b -r /w/def2gds.py > /w/convert.log 2>&1 &&
  klayout -b -r /pdk/ihp-sg13cmos5l/libs.tech/klayout/tech/drc/ihp-sg13cmos5l.drc -rd input=$GDS -rd topcell=$TOP -rd report=/w/drc.lyrdb -rd run_mode=$MODE -rd threads=$THREADS > /w/drc.log 2>&1" || {
    tail -20 "$TMP/convert.log" "$TMP/drc.log" 2>/dev/null; exit 2; }
[ -n "${DRC_KEEP:-}" ] && cp "$TMP/drc.lyrdb" "$TMP/out.gds" "$DRC_KEEP"/
python3 - "$TMP/drc.lyrdb" "${DRC_WINDOW:-}" <<'PY'
import re, sys, xml.etree.ElementTree as ET
from collections import Counter
root = ET.parse(sys.argv[1]).getroot()
window = [float(v) for v in sys.argv[2].split(',')] if len(sys.argv) > 2 and sys.argv[2] else None

def inside(item):
    # with a window: keep a violation only if one of its points is more than 1 um from the edge
    if not window:
        return True
    x0, y0, x1, y1 = window
    pts = re.findall(r'(-?[0-9.]+),(-?[0-9.]+)', ' '.join(v.text or '' for v in item.iter('value')))
    return any(x0 + 1 < float(x) < x1 - 1 and y0 + 1 < float(y) < y1 - 1 for x, y in pts)

c = Counter(item.findtext('category').strip("'") for item in root.iter('item') if inside(item))
if window:
    print(f"window {sys.argv[2]} um")
density = {k: v for k, v in c.items() if 'density' in k.lower() or k.lower().startswith(('m1.j', 'm2.j', 'm3.j', 'm4.j', 'tm1.c', 'tm1.d')) or '.j' in k.lower()}
rules = {k: v for k, v in c.items() if k not in density}
print(f"DRC violations (excluding metal density): {sum(rules.values())}")
for k, v in sorted(rules.items(), key=lambda kv: -kv[1]):
    print(f"  {k}: {v}")
if density:
    print(f"metal density rules (need fill): {', '.join(f'{k} {v}' for k, v in sorted(density.items()))}")
PY
