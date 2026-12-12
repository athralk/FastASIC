#!/usr/bin/env bash
# Single-command FastASIC RTL -> Routed DEF -> SPEF -> Post-Route STA -> GDS + KLayout view.
#
# Usage:
#   FastASIC/tools/fastflow.sh <config.json | design.v> [options]
#     --top MODULE       top module (default: JSON design name or Verilog filename)
#     --no-png           write GDS without rendering the two previews
#     --map area|delay   mapping goal (default: delay)
#     --out DIR          output directory (default: /tmp/fastflow_<design>)
#     --threads N        detailed-route threads (default: 8)
#     --open             open rendered PNGs (or KLayout GUI if installed)
#     --drc              also run IHP KLayout maximal DRC
#     --lvs              also run IHP KLayout LVS
#     --tt-template DEF  override Tiny Tapeout template DEF
#     --min-layer LAYER  minimum global-route layer (default: Metal1)
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
WORKSPACE=$(cd "$ROOT/.." && pwd)
PDK_DIR=${PDK_ROOT:-$HOME/ttsetup/pdk}
export OPENLANE_IMAGE=${OPENLANE_IMAGE:-ghcr.io/librelane/librelane:3.1.0.dev4}
export LIBRELANE_IMAGE=${LIBRELANE_IMAGE:-$OPENLANE_IMAGE}

INPUT=""
MAP=delay
OUT=""
THREADS=8
OPEN=0
RENDER=1
TOP_OVERRIDE=""
DO_DRC=0
DO_LVS=0
TT_TEMPLATE=""
MIN_LAYER=Metal1

while [ $# -gt 0 ]; do
    case "$1" in
        --top) TOP_OVERRIDE=$2; shift 2 ;;
        --no-png) RENDER=0; shift ;;
        --map) MAP=$2; shift 2 ;;
        --out) OUT=$2; shift 2 ;;
        --threads|-j) THREADS=$2; shift 2 ;;
        --open) OPEN=1; shift ;;
        --drc) DO_DRC=1; shift ;;
        --lvs) DO_LVS=1; shift ;;
        --tt-template) TT_TEMPLATE=$2; shift 2 ;;
        --min-layer) MIN_LAYER=$2; shift 2 ;;
        -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
        -*) echo "unknown option: $1" >&2; exit 2 ;;
        *) INPUT=$(realpath "$1"); shift ;;
    esac
done
[ -n "$INPUT" ] || { sed -n '2,15p' "$0"; exit 2; }

# Avoid starting a Python interpreter for each timestamp when date supports %N.
if [[ $(date +%s%N) =~ ^[0-9]{19}$ ]]; then
    now_ms() { echo "$(( $(date +%s%N) / 1000000 ))"; }
else
    now_ms() { python3 -c 'import time; print(time.monotonic_ns() // 1000000)'; }
fi
fmt_ms() {
    if (( $1 < 1000 )); then printf '%d ms' "$1"
    else printf '%d.%02d s' "$(( ($1 + 5) / 1000 ))" "$(( ($1 + 5) / 10 % 100 ))"
    fi
}

TOP=""
PERIOD_PS=10000
DEFINES=()
INC_DIRS=()
RTL_FILES=()
MACRO_FILE=""
ADJUST=0.3
MAX_LAYER=Metal4

if [[ "$INPUT" == *.json ]]; then
    CFG_DIR=$(dirname "$INPUT")
    MACRO_FILE="$INPUT"
    INC_DIRS+=("$CFG_DIR")
    CONFIG=$(python3 - "$INPUT" "$CFG_DIR" "$WORKSPACE" <<'PY'
import json, os, shlex, sys, glob
cfg_path, cfg_dir, ws = sys.argv[1:4]
c = json.load(open(cfg_path))
top = c.get("DESIGN_NAME", os.path.splitext(os.path.basename(cfg_path))[0])
period_ns = float(c.get("CLOCK_PERIOD", 10.0))
period_ps = int(round(period_ns * 1000.0))
defs = c.get("VERILOG_DEFINES", [])
vfiles = []
for f in c.get("VERILOG_FILES", []):
    f = f.replace("dir::", cfg_dir + "/")
    vfiles.append(os.path.abspath(f))
adj = c.get("GRT_ADJUSTMENT", 0.15)
max_l = c.get("RT_MAX_LAYER", "Metal4")
die = c.get("DIE_AREA", [])
tt_def = ""
if len(die) == 4:
    w, h = float(die[2]) - float(die[0]), float(die[3]) - float(die[1])
    # Match against Tiny Tapeout IHP templates by die dimensions
    tt_dir = os.path.join(ws, "proto_emu/tt/tech/ihp-sg13cmos5l/def")
    for cand in sorted(glob.glob(os.path.join(tt_dir, "tt_block_*_pgvdd.def"))):
        txt = open(cand).read()
        import re
        m = re.search(r"DIEAREA\s+\(\s*0\s+0\s*\)\s+\(\s*(\d+)\s+(\d+)\s*\)", txt)
        if m:
            cw, ch = int(m.group(1)) / 1000.0, int(m.group(2)) / 1000.0
            if abs(cw - w) < 2.0 and abs(ch - h) < 2.0:
                tt_def = cand
                break
print(f"TOP={shlex.quote(top)}")
print(f"PERIOD_PS={period_ps}")
print(f"ADJUST={shlex.quote(str(adj))}")
print(f"MAX_LAYER={shlex.quote(max_l)}")
print(f"AUTO_TT_TEMPLATE={shlex.quote(tt_def)}")
print("DEFINES=(" + " ".join(shlex.quote(d) for d in defs) + ")")
print("RTL_FILES=(" + " ".join(shlex.quote(f) for f in vfiles) + ")")
PY
)
    eval "$CONFIG"
    [ -z "$TT_TEMPLATE" ] && [ -n "${AUTO_TT_TEMPLATE:-}" ] && TT_TEMPLATE="$AUTO_TT_TEMPLATE"
else
    TOP=$(basename "$INPUT" .v)
    INC_DIRS+=("$(dirname "$INPUT")")
    RTL_FILES=("$INPUT")
fi

[ -z "$TOP_OVERRIDE" ] || TOP="$TOP_OVERRIDE"
[ -n "$OUT" ] || OUT="/tmp/fastflow_${TOP}"
mkdir -p "$OUT"

BUNDLE="$OUT/${TOP}_rtl.v"
cat "${RTL_FILES[@]}" > "$BUNDLE"

FA_ARGS=(-q --top "$TOP" --map "$MAP" --equiv-method none --period "$PERIOD_PS" -o "$OUT/${TOP}.cells.v")
for d in "${DEFINES[@]:-}"; do [ -n "$d" ] && FA_ARGS+=("-D$d"); done
for inc in "${INC_DIRS[@]:-}"; do [ -n "$inc" ] && FA_ARGS+=(-I "$inc"); done
FA_ARGS+=("$BUNDLE")

T_ALL0=$(now_ms)

echo "==> [1/4] FastASIC synthesis (--map $MAP, target ${PERIOD_PS} ps)"
T0=$T_ALL0
"$ROOT/FastASIC" "${FA_ARGS[@]}" | tee "$OUT/synth.log" | awk '/Cells:|Area:|Rule resizer|Clock tree|Hold repair|SRAM inference/'
T_SYN=$(( $(now_ms) - T0 ))

PNR_ARGS=(-adjust "$ADJUST" -layers "$MIN_LAYER" "$MAX_LAYER" -droute -j "$THREADS"
          -spef "$OUT/${TOP}.spef" -o "$OUT/${TOP}.routed.def")
[ -n "$TT_TEMPLATE" ] && PNR_ARGS+=(-tt-template "$TT_TEMPLATE")
[ -n "$MACRO_FILE" ] && PNR_ARGS+=(-macro-file "$MACRO_FILE")
PNR_ARGS+=("$OUT/${TOP}.cells.v")

echo "==> [2/4] fastpnr floorplan + place + PDN + detailed route (-j $THREADS)"
T0=$(now_ms)
"$ROOT/fastpnr" "${PNR_ARGS[@]}" | tee "$OUT/fastpnr.log" | awk '/Die|Placement|Detailed|Antenna|Time|Note|Check failed/'
T_PNR=$(( $(now_ms) - T0 ))

echo "==> [3/4] lsta post-route timing (slow corner + SPEF)"
T0=$(now_ms)
"$ROOT/lsta" -q -corner slow -period "$PERIOD_PS" -spef "$OUT/${TOP}.spef" "$OUT/${TOP}.cells.v" \
    | tee "$OUT/sta.log" | awk '/Design:|Clock:|setup|hold|Minimum period|Design rules:/'
T_STA=$(( $(now_ms) - T0 ))

GDS_STAGE="GDS"
OUTPUTS="gds,routed.def,spef"
KLAYOUT_IMPORTS="import klayout.db"
if [ "$RENDER" -eq 1 ]; then
    GDS_STAGE="GDS+PNG"
    OUTPUTS="gds,png,zoom.png,routed.def,spef"
    KLAYOUT_IMPORTS+=", klayout.lay"
fi
echo "==> [4/4] KLayout $GDS_STAGE"
T0=$(now_ms)
KLAYOUT_PY="$HOME/ttsetup/venv/bin/python3"
if [ -x "$KLAYOUT_PY" ] && "$KLAYOUT_PY" -c "$KLAYOUT_IMPORTS" 2>/dev/null; then
    "$KLAYOUT_PY" "$ROOT/tools/fastflow_gds.py" "$PDK_DIR" "$OUT/$TOP" "$RENDER" "$THREADS"
else
    GDS_ARGS=("$OUT/$TOP.routed.def" "$OUT")
    [ "$RENDER" -eq 1 ] || GDS_ARGS+=(--no-png)
    bash "$ROOT/tools/gds_klayout.sh" "${GDS_ARGS[@]}"
    mv -f "$OUT/$TOP.routed.gds" "$OUT/$TOP.gds"
    if [ "$RENDER" -eq 1 ]; then
        mv -f "$OUT/$TOP.routed.png" "$OUT/$TOP.png"
        mv -f "$OUT/$TOP.routed.zoom.png" "$OUT/$TOP.zoom.png"
    fi
fi
T_END=$(now_ms)
T_GDS=$(( T_END - T0 ))
T_ALL=$(( T_END - T_ALL0 ))

if [ "$DO_DRC" -eq 1 ]; then
    echo "==> [Signoff] IHP KLayout DRC"
    bash "$ROOT/tools/drc_klayout.sh" "$OUT/${TOP}.routed.def"
fi
if [ "$DO_LVS" -eq 1 ]; then
    echo "==> [Signoff] IHP KLayout LVS"
    bash "$ROOT/tools/lvs_klayout.sh" "$OUT/${TOP}.routed.def"
fi

echo ""
echo "=== FastASIC Flow Summary ($TOP) ==="
echo "  Synthesis : $(fmt_ms $T_SYN)"
echo "  P&R+SPEF  : $(fmt_ms $T_PNR)"
echo "  STA       : $(fmt_ms $T_STA)"
printf '  %-10s: %s\n' "$GDS_STAGE" "$(fmt_ms "$T_GDS")"
echo "  TOTAL     : $(fmt_ms $T_ALL)"
echo "  Outputs   : $OUT/$TOP.{$OUTPUTS}"

if [ "$OPEN" -eq 1 ]; then
    if [ -x "/Applications/klayout.app/Contents/MacOS/klayout" ]; then
        /Applications/klayout.app/Contents/MacOS/klayout \
            -l "$PDK_DIR/ihp-sg13cmos5l/libs.tech/klayout/tech/sg13cmos5l.lyp" \
            "$OUT/${TOP}.gds" &
    elif command -v open >/dev/null 2>&1; then
        if [ "$RENDER" -eq 1 ]; then open "$OUT/$TOP.png" "$OUT/$TOP.zoom.png"
        else open "$OUT/$TOP.gds"
        fi
    fi
fi
