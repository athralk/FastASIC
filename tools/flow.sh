#!/usr/bin/env bash
# RTL to GDS in one command: FastASIC synthesis -> fastpnr (floorplan, placement, clock tree,
# hold repair, routing, antenna, extraction) -> GDS with the real cell layouts, and optionally
# IHP's KLayout DRC and LVS. Every step's output goes live to the terminal, with a timestamp,
# and to <out>/flow.log; each step also keeps its own log.
#
# usage: tools/flow.sh <design.v> [options]
#   --top MODULE      top module (default: the one no other module instantiates)
#   -I DIR            `include directory (repeatable)
#   --sdc FILE        timing constraints: enables -cts and -fix-hold (clock tree, useful skew,
#                     hold repair) and timing at the fast, typ and slow corners
#   --util U          standard-cell utilization when the die is sized from the cells (default 0.5)
#   --die W H         fixed die size in um
#   --tt-def FILE     a Tiny Tapeout tile template instead of a sized die
#   -j N              detailed-routing threads (default 4)
#   --synth yosys     synthesise with Yosys + ABC instead of FastASIC (needs --top)
#   --drc, --lvs      run IHP's KLayout DRC / LVS on the result (DRC_MODE etc. pass through)
#   --out DIR         output folder (default runs/<design name>)
set -euo pipefail
cd "$(dirname "$0")/.."

SYNTH=fastasic; SRC=""; TOP=""; SDC=""; UTIL=""; DIE=""; TT=""; JOBS=4; DRC=0; LVS=0; OUT=""
INC=()
while [ $# -gt 0 ]; do
    case "$1" in
        --top) TOP=$2; shift 2 ;;
        -I) INC+=(-I "$2"); shift 2 ;;
        --sdc) SDC=$(realpath "$2"); shift 2 ;;
        --util) UTIL=$2; shift 2 ;;
        --die) DIE="$2 $3"; shift 3 ;;
        --tt-def) TT=$(realpath "$2"); shift 2 ;;
        -j) JOBS=$2; shift 2 ;;
        --synth) SYNTH=$2; shift 2 ;;
        --drc) DRC=1; shift ;;
        --lvs) LVS=1; shift ;;
        --out) OUT=$2; shift 2 ;;
        -*) echo "unknown option $1" >&2; exit 2 ;;
        *) SRC=$(realpath "$1"); shift ;;
    esac
done
[ -n "$SRC" ] || { sed -n '7,19p' "$0"; exit 2; }
NAME=${TOP:-$(basename "$SRC" .v)}
OUT=${OUT:-runs/$NAME}
mkdir -p "$OUT"
LOG="$OUT/flow.log"
: > "$LOG"
T0=$(date +%s)

say() { printf '[flow %5ds] %s\n' $(( $(date +%s) - T0 )) "$*" | tee -a "$LOG"; }
# run a step: its output is shown live, saved to its own log and to flow.log
step() {
    local name=$1; shift
    say "== $name: $*"
    local s=$(date +%s)
    if ! "$@" 2>&1 | tee "$OUT/$name.log" | tee -a "$LOG"; then
        say "== $name FAILED after $(( $(date +%s) - s )) s (see $OUT/$name.log)"; exit 1
    fi
    say "== $name done in $(( $(date +%s) - s )) s"
}

say "design $SRC, top ${TOP:-auto}, output $OUT"
if [ "$SYNTH" = yosys ]; then
    [ -n "$TOP" ] || { echo "--synth yosys needs --top" >&2; exit 2; }
    LIB=${PDK_ROOT:-$HOME/ttsetup/pdk}/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib
    step synth yosys -p "read_verilog ${INC[*]} $SRC; synth -top $TOP -flatten; dfflibmap -liberty $LIB; abc -liberty $LIB;
        opt_clean -purge; hilomap -hicell sg13cmos5l_tiehi L_HI -locell sg13cmos5l_tielo L_LO;
        setundef -zero; opt_clean; stat -liberty $LIB; write_verilog -noattr -noexpr -nohex -nodec $OUT/cells.v"
else
    SYN=(./FastASIC -q --map delay --equiv-method none -o "$OUT/cells.v" "${INC[@]}")
    [ -n "$TOP" ] && SYN+=(--top "$TOP")
    step synth "${SYN[@]}" "$SRC"
fi

PNR=(./fastpnr -droute -j "$JOBS" -o "$OUT/$NAME.def" -spef "$OUT/$NAME.spef" -netlist-out "$OUT/$NAME.final.v")
if [ -n "$TT" ]; then PNR+=(-tt-def "$TT")
elif [ -n "$DIE" ]; then PNR+=(-die $DIE)
elif [ -n "$UTIL" ]; then PNR+=(-util "$UTIL"); fi
[ -n "$SDC" ] && PNR+=(-sdc "$SDC" -cts -fix-hold)
step pnr "${PNR[@]}" "$OUT/cells.v"

step gds tools/gds_klayout.sh "$OUT/$NAME.def" "$OUT"
[ "$DRC" = 1 ] && step drc tools/drc_klayout.sh "$OUT/$NAME.def"
[ "$LVS" = 1 ] && step lvs tools/lvs_klayout.sh "$OUT/$NAME.def"
say "finished: $OUT/$NAME.gds, $OUT/$NAME.png ($(( $(date +%s) - T0 )) s in all)"
