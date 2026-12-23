#!/usr/bin/env bash
# Regression suite:
#   cases/, seq/, hier/, lang/  every design must parse, map and optimize with equivalence intact (exit 0);
#                 lang/ covers the preprocessor, signed arithmetic, shifters, multipliers, casez/casex,
#                 functions / tasks and generate;
#                 seq/ holds sequential designs (registers, memories, always blocks), hier/
#                 multi-module designs (instances, parameter overrides), flattened
#   errors/       malformed designs must be rejected (exit 2) with the message named in
#                 their "// expect-error: ..." header line
#   equiv/pass/   x.a.v and x.b.v must be reported equivalent (exit 0)
#   equiv/fail/   x.a.v and x.b.v must be reported different (exit 1)
#                 both with the SAT prover and with simulation (except "// sat-only" pairs,
#                 whose difference is too rare for random simulation to find)
#   sta/          timing reports must contain the hand-calculated "// expect: ..." lines
#   + the CDCL solver is fuzzed against brute force (sat_fuzz.cpp)
#   + the STA engine is checked against brute-force path enumeration (sta_bruteforce.cpp)
#   + if yosys is installed, every design is formally checked against Yosys (yosys_equiv.sh)
#   + if the IHP sg13cmos5l PDK is installed: hard-macro (SRAM) designs in macro/, SRAM inference
#     in infer/ (co-simulated against the RTL with the PDK's SRAM model, cosim_sram.sh), lsta against
#     OpenSTA golden values (lsta_golden.sh),
#     tree-covering onto real cells (SAT-checked against the RTL), netlist write/read round trip,
#     physical design (fastpnr floorplan, placement and global routing, self-checked;
#     FASTASIC_OPENROAD=1 also hands the floorplans to OpenROAD in docker)
set -u

BIN=${1:-./FastASIC}
DIR=$(cd "$(dirname "$0")" && pwd)
passed=0
failed=0

# check <description> <expected exit code> <expected output substring or ""> <command...>
check() {
    local desc=$1 expected=$2 needle=$3
    shift 3
    local output status
    output=$("$@" 2>&1)
    status=$?
    if [ "$status" -eq "$expected" ] && { [ -z "$needle" ] || grep -qF -- "$needle" <<< "$output"; }; then
        passed=$((passed + 1))
        echo "  ok    $desc"
    else
        failed=$((failed + 1))
        echo "  FAIL  $desc (exit $status, expected $expected${needle:+, output should contain \"$needle\"})"
        tail -n 5 <<< "$output" | sed 's/^/        /'
    fi
}

# The only positive AND uses NAND + INV. Both XOR leaves must retain the
# 3 ps implementation to meet the fastest cover's 10 ps path budget.
map_tmp=$(mktemp)
check "inverter-fed output preserves fanin timing during area recovery" 0 "" \
    bash -c '"$1" -q --map delay --lib "$2/required_time.lib" -o "$3" "$2/required_time.v" &&
             [ "$(grep -c "^  XOR_FAST " "$3")" = 2 ] && ! grep -q "^  XOR_SMALL " "$3"' _ "$BIN" "$DIR/compiler" "$map_tmp"
rm -f "$map_tmp"

echo "Pipeline (parse -> map -> optimize, checked for equivalence):"
check "example.v" 0 "" "$BIN" "$DIR/../example.v"
for f in "$DIR"/cases/*.v "$DIR"/seq/*.v "$DIR"/hier/*.v "$DIR"/lang/*.v; do
    check "$(basename "$f")" 0 "" "$BIN" "$f"
done

echo "Rejected inputs:"
for f in "$DIR"/errors/*.v; do
    needle=$(sed -n 's|^// expect-error: ||p' "$f" | head -n 1)
    check "$(basename "$f")" 2 "$needle" "$BIN" "$f"
done

echo "SAT solver vs brute force (random CNFs, incremental solving with assumptions, pigeonhole):"
if [ -x "$DIR/sat_fuzz" ]; then
    check "sat_fuzz" 0 "solver checks consistent" "$DIR/sat_fuzz"
else
    echo "  skipped (build it with: make tests/sat_fuzz)"
fi

echo "Equivalence checker (SAT proof, the default):"
for a in "$DIR"/equiv/pass/*.a.v; do
    check "equivalent  $(basename "${a%.a.v}")" 0 "PASS (SAT proof" "$BIN" --equiv "$a" "${a%.a.v}.b.v"
done
for a in "$DIR"/equiv/fail/*.a.v; do
    check "different   $(basename "${a%.a.v}")" 1 "FAIL" "$BIN" --equiv "$a" "${a%.a.v}.b.v"
done

check "explicit equivalence cannot skip the proof" 2 "--equiv requires sat or sim" "$BIN" --equiv-method none --equiv "$DIR/equiv/fail/and_vs_or.a.v" "$DIR/equiv/fail/and_vs_or.b.v"

echo "Equivalence checker (simulation):"
for a in "$DIR"/equiv/pass/*.a.v; do
    check "equivalent  $(basename "${a%.a.v}")" 0 "PASS" "$BIN" --equiv-method sim --equiv "$a" "${a%.a.v}.b.v"
done
for a in "$DIR"/equiv/fail/*.a.v; do
    grep -q "sat-only" "$a" && continue
    check "different   $(basename "${a%.a.v}")" 1 "FAIL" "$BIN" --equiv-method sim --equiv "$a" "${a%.a.v}.b.v"
done

echo "Static timing (hand-calculated values from each file's '// expect:' lines):"
for f in "$DIR"/sta/*.v; do
    args=$(sed -n 's|^// sta-args: ||p' "$f" | head -n 1)
    # shellcheck disable=SC2086  # args is a list of options
    output=$("$BIN" -q --sta $args "$f" 2>&1)
    status=$?
    squeezed=$(tr -s ' ' <<< "$output")   # compare numbers, not column alignment
    missing=""
    while IFS= read -r needle; do
        grep -qF -- "$needle" <<< "$squeezed" || missing+="\"$needle\" "
    done < <(sed -n 's|^// expect: ||p' "$f")
    if [ "$status" -eq 0 ] && [ -z "$missing" ]; then
        passed=$((passed + 1))
        echo "  ok    $(basename "$f")"
    else
        failed=$((failed + 1))
        echo "  FAIL  $(basename "$f") (exit $status${missing:+, missing $missing})"
        sed -n '/Static Timing/,$p' <<< "$output" | head -n 20 | sed 's/^/        /'
    fi
done

echo "Static timing vs brute-force path enumeration (arrival and required time at every node):"
if [ -x "$DIR/sta_bruteforce" ]; then
    for f in c17 full_adder mux2 mux4 all_operators alu4 shared_outputs constant_folding use_before_define reductions_logic; do
        check "$f.v" 0 "consistent" "$DIR/sta_bruteforce" "$DIR/cases/$f.v"
    done
else
    echo "  skipped (build it with: make tests/sta_bruteforce)"
fi

echo "SPEF extraction and loaded RC delay (analytic reference circuits):"
if [ -x "$DIR/spef_regression" ]; then
    spef_tmp=$(mktemp)
    check "junctions, vias, physical patches, opens, SDC loads and Liberty corner loads" 0 "checks passed" "$DIR/spef_regression" "$spef_tmp"
    rm -f "$spef_tmp"
else
    echo "  skipped (build it with: make tests/spef_regression)"
fi

echo "Formal cross-check against Yosys (SAT proof that our netlist matches Yosys's reading of the RTL):"
if command -v yosys > /dev/null; then
    for f in "$DIR/../example.v" "$DIR"/cases/*.v "$DIR"/seq/*.v "$DIR"/hier/*.v "$DIR"/lang/*.v; do
        if grep -q "yosys-equiv: skip" "$f"; then echo "  skip  $(basename "$f") (checked by co-simulation)"; continue; fi
        check "$(basename "$f")" 0 "" bash "$DIR/yosys_equiv.sh" "$BIN" "$f"
    done
else
    echo "  skipped (yosys not found)"
fi

PDK_LIB=${PDK_ROOT:-$HOME/ttsetup/pdk}/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib
LSTA=$(dirname "$BIN")/lsta
echo "Gate-level STA (lsta) against OpenSTA golden values:"
if [ -f "$PDK_LIB" ] && [ -x "$LSTA" ]; then
    while IFS= read -r line; do
        case $line in
            *"  ok "*) passed=$((passed + 1)); echo "$line" ;;
            *FAIL*) failed=$((failed + 1)); echo "$line" ;;
        esac
    done < <(bash "$DIR/lsta_golden.sh" "$LSTA")
    check "hold repair needs a fast violation and sufficient slow setup" 0 "checks passed" \
        python3 "$DIR/hold_repair.py" "$BIN" "$LSTA"
    tmpnet=$(mktemp)
    "$LSTA" -q -sdc "$DIR/../bench/sta/propagated.sdc" -cts sg13cmos5l_buf_8 -cts_fanout 6 -write "$tmpnet" "$DIR/../bench/sta/netlists/mul16.v" > /dev/null
    check "netlist write + re-read keeps every slack" 0 "setup         -539.10" "$LSTA" -q -sdc "$DIR/../bench/sta/propagated.sdc" "$tmpnet"
    rm -f "$tmpnet"
else
    echo "  skipped (IHP sg13cmos5l PDK not found at \$PDK_ROOT or ~/ttsetup/pdk)"
fi

echo "Hard macros (IHP SRAMs, found in the PDK by name):"
if [ -f "$PDK_LIB" ]; then
    for f in "$DIR"/macro/*.v; do
        check "$(basename "$f") pipeline" 0 "original vs optimized: PASS" "$BIN" -q "$f"
        check "$(basename "$f") --map (SAT-checked)" 0 "original vs cells: PASS" "$BIN" -q --map area "$f"
        if command -v yosys > /dev/null; then
            check "$(basename "$f") Yosys proof (macro stand-in model)" 0 "" bash "$DIR/yosys_equiv.sh" "$BIN" "$f"
        fi
    done
    for f in "$DIR"/macro/errors/*.v; do
        needle=$(sed -n 's|^// expect-error: ||p' "$f" | head -n 1)
        check "$(basename "$f")" 2 "$needle" "$BIN" "$f"
    done
else
    echo "  skipped (IHP PDK not found)"
fi

echo "Standard cells written in the RTL (kept as they are, like hard macros):"
if [ -f "$PDK_LIB" ]; then
    KC_TMP=$(mktemp -d)
    for m in area delay; do
        check "kept_cells.v --map $m: all 5 cells kept, equivalence checked" 0 "kept 5" bash -c \
            "'$BIN' -q --map $m -o '$KC_TMP/kc_$m.v' '$DIR/stdcells/kept_cells.v' | grep -q 'original vs cells: PASS' && echo kept \$(grep -cE 'sg13cmos5l_dlhq_1 c[0-3] |sg13cmos5l_mux4_1 m ' '$KC_TMP/kc_$m.v')"
    done
    check "kept_cells.v in lsta: timed through the latch (GATE->Q) and the mux" 0 "c3/GATE (sg13cmos5l_dlhq_1)" \
        "$LSTA" -paths 20 "$KC_TMP/kc_delay.v"
    check "kept_cells.v in fastpnr: placed and routed" 0 "0 conflicts, 0 unconnected nets" \
        "$(dirname "$BIN")/fastpnr" -droute -o "$KC_TMP/kc.def" "$KC_TMP/kc_delay.v"
    # Timing exceptions: a 24-deep chain of kept mux4 cells fails at 5 ns; false paths through the
    # muxes and disabled configuration latches exclude it, and the ordinary register path is still timed
    "$BIN" -q --map delay -o "$KC_TMP/chain.v" "$DIR/stdcells/fabric_chain.v" > /dev/null 2>&1
    check "fabric chain without exceptions: setup fails" 0 "slack (VIOLATED)" "$LSTA" -sdc "$DIR/stdcells/fabric_base.sdc" "$KC_TMP/chain.v"
    check "fabric chain with exceptions: 6 endpoint checks excluded, setup met" 0 "excluded, met" bash -c \
        "out=\$('$LSTA' -sdc '$DIR/stdcells/fabric.sdc' -paths 40 '$KC_TMP/chain.v'); grep -q 'Excluded: 6 endpoint checks' <<< \"\$out\" && grep -qE '^  setup +[0-9]' <<< \"\$out\" && grep -q 'Endpoint:   rb\[3\]_reg/D' <<< \"\$out\" && echo 'excluded, met'"
    check "lsta -fix-hold: no delay cells on excluded paths" 0 "4 x sg13cmos5l_dlygate4sd3_1" \
        "$LSTA" -corner fast -sdc "$DIR/stdcells/fabric.sdc" -fix-hold -hold-margin 200 -write "$KC_TMP/chain_fh.v" "$KC_TMP/chain.v"
    check "set_false_path with two -through lists is refused, not guessed" 0 "several -through options is not supported" bash -c \
        "cat '$DIR/stdcells/fabric_base.sdc' > '$KC_TMP/two.sdc' && echo 'set_false_path -through [get_pins fab_mux4_1_0/X] -through [get_pins fab_mux4_1_9/X]' >> '$KC_TMP/two.sdc' && '$LSTA' -sdc '$KC_TMP/two.sdc' '$KC_TMP/chain.v'"
fi

echo "SRAM inference (reg memories -> PDK SRAM macros, checked by co-simulation with IHP's model):"
if [ -f "$PDK_LIB" ]; then
    for f in "$DIR"/infer/*.v; do
        note=$(sed -n 's|^// expect-note: ||p' "$f" | head -n 1)
        check "$(basename "$f") decision" 0 "$note" "$BIN" -q "$f"
        check "$(basename "$f") --map (SAT-checked)" 0 "original vs cells: PASS" "$BIN" -q --map area "$f"
        if command -v iverilog > /dev/null && command -v yosys > /dev/null && grep -q -- "-> RM_" <<< "$note"; then
            check "$(basename "$f") co-simulation vs RTL" 0 "PASS 4000 cycles" bash "$DIR/cosim_sram.sh" "$BIN" "$f"
        fi
    done
    check "ram_1p.v --no-sram-infer keeps flip-flops" 0 "Registers: 8200 flip-flops" "$BIN" -q --no-sram-infer "$DIR/infer/ram_1p.v"
    if command -v iverilog > /dev/null && command -v yosys > /dev/null; then
        export COSIM_MUTATE='s/\.A_REN\([^)]*\)/.A_REN(1'"'"'b1)/'
        check "co-simulation catches a planted bug (read enable forced high)" 1 "FAIL" bash "$DIR/cosim_sram.sh" "$BIN" "$DIR/infer/ram_1p.v"
        unset COSIM_MUTATE
    else
        echo "  co-simulation skipped (needs iverilog and yosys)"
    fi
else
    echo "  skipped (IHP PDK not found)"
fi

echo "Technology mapping onto sg13cmos5l cells (every result SAT-checked against the RTL):"
if [ -f "$PDK_LIB" ]; then
    for f in "$DIR/../example.v" "$DIR"/cases/*.v "$DIR"/seq/*.v "$DIR"/hier/*.v "$DIR"/lang/*.v; do
        for goal in area delay; do
            check "$(basename "$f") --map $goal" 0 "original vs cells: PASS" "$BIN" -q --map $goal "$f"
        done
    done
    check "adder8.v --sta --delay-model nldm" 0 "Summary (ps)" "$BIN" -q --sta --delay-model nldm "$DIR/cases/adder8.v"
    check "counter.v --sta --delay-model nldm (register paths)" 0 "rising edge-triggered flip-flop" "$BIN" -q --sta --delay-model nldm "$DIR/seq/counter.v"
else
    echo "  skipped (IHP sg13cmos5l PDK not found)"
fi

PNR=$(dirname "$BIN")/fastpnr
echo "Physical design (fastpnr: floorplan, placement, global routing; every result self-checked;"
echo "OpenROAD also checks the floorplans with FASTASIC_OPENROAD=1, IHP's DRC and LVS decks the routes with FASTASIC_SIGNOFF=1):"
if [ -f "$PDK_LIB" ] && [ -x "$PNR" ]; then
    check "routed bus bits, timing derates, RC load and mixed-edge clocks" 0 "ideal skew zero" \
        python3 "$DIR/compiler/timing_and_layout.py" --bin "$BIN" --lib "$PDK_LIB"
    FP_TMP=$(mktemp -d)
    check "both clock domains get balanced trees" 0 "Clock tree buffers: 4, high-fanout nets buffered: 0" \
        "$BIN" -q --map delay -o "$FP_TMP/domains.v" "$DIR/seq/clock_domains.v"
    check "buffer names survive a structural Verilog round trip" 0 "80 registers" "$LSTA" -q "$FP_TMP/domains.v"
    check "SPEF requires detailed routing" 2 "-spef requires -droute" \
        "$PNR" -spef "$FP_TMP/invalid.spef" "$DIR/../bench/sta/netlists/acc16.v"
    pdk_lef_dir=$(dirname "$(dirname "$PDK_LIB")")/lef
    check "an inaccessible two-pin net is an open" 1 "1 nets not fully connected" \
        "$PNR" -droute -lef "$pdk_lef_dir/sg13cmos5l_tech.lef" -lef "$pdk_lef_dir/sg13cmos5l_stdcell.lef" \
        -lef "$DIR/pnr/inaccessible.lef" "$DIR/pnr/inaccessible.v"
    check "TT template pins, die boundary and Metal4 supplies" 0 "tile interface verified" \
        python3 "$DIR/pnr/tile_interface.py" "$PNR"
    # a 52k-cell design: 8 copies of mac32 (generated, too large to keep in the repo)
    python3 "$DIR/../tools/replicate_netlist.py" "$DIR/../bench/sta/netlists/mac32.v" 8 > "$FP_TMP/mac32_x8.v"
    for f in "$DIR"/../bench/sta/netlists/*.v "$FP_TMP/mac32_x8.v"; do
        check "$(basename "$f"): placed legally, routed without overflow" 0 "2D overflow 0" "$PNR" -o "$FP_TMP/$(basename "$f" .v).def" "$f"
    done
    for f in "$DIR"/../bench/sta/netlists/mul16.v "$DIR"/../bench/sta/netlists/sram_buffer.v "$DIR"/../bench/sta/netlists/fifo_2p.v; do
        check "$(basename "$f"): floorplan only" 0 "Power grid" "$PNR" -no-place -o "$FP_TMP/$(basename "$f" .v).fp.def" "$f"
    done
    for f in "$DIR"/cases/alu4.v "$DIR"/seq/counter.v "$DIR"/lang/multipliers.v; do
        "$BIN" -q --map area -o "$FP_TMP/$(basename "$f" .v).cells.v" "$f" > /dev/null 2>&1
        check "$(basename "$f"): synthesized, then placed and routed" 0 "2D overflow 0" "$PNR" -o "$FP_TMP/$(basename "$f" .v).def" "$FP_TMP/$(basename "$f" .v).cells.v"
    done
    for f in "$DIR"/lang/shifters.v "$DIR"/../bench/arith/mul8.v; do
        "$BIN" -q --map area -o "$FP_TMP/$(basename "$f" .v).dr.cells.v" "$f" > /dev/null 2>&1
        check "$(basename "$f"): detailed routing, no conflicts or opens" 0 "0 conflicts, 0 unconnected nets, 0 pins without access" "$PNR" -droute -o "$FP_TMP/$(basename "$f" .v).routed.def" "$FP_TMP/$(basename "$f" .v).dr.cells.v"
    done
    for d in acc16 add64 mul16 sram_buffer fifo_2p; do
        check "$d.v: detailed routing, every pin reached (SRAM escapes too), no conflicts or opens" 0 "0 conflicts, 0 unconnected nets, 0 pins without access" \
            "$PNR" -droute -o "$FP_TMP/$d.routed.def" "$DIR/../bench/sta/netlists/$d.v"
    done
    check "mul16.v: multithreaded -j 4 detailed routing + SPEF export + lsta -spef" 0 "Fmax" \
        bash -c "'$PNR' -q -droute -j 4 -o '$FP_TMP/mul16_mt.def' -spef '$FP_TMP/mul16_mt.spef' '$DIR/../bench/sta/netlists/mul16.v' && '$LSTA' -q -corner slow -sdc '$DIR/../bench/sta/default.sdc' -spef '$FP_TMP/mul16_mt.spef' '$DIR/../bench/sta/netlists/mul16.v'"
    for d in add64 mul16; do
        check "$d.v: detailed routing on 4 threads, no conflicts or opens" 0 "0 conflicts, 0 unconnected nets, 0 pins without access" \
            "$PNR" -droute -j 4 -o "$FP_TMP/$d.mt.routed.def" "$DIR/../bench/sta/netlists/$d.v"
    done
    # A congested design that needs many rip-up rounds: it stops converging when the rip-up order is
    # wrong (all victims removed before any is rerouted), which the small designs above do not show.
    # About 4 minutes, so only with FASTASIC_SLOW=1.
    if [ "${FASTASIC_SLOW:-0}" = 1 ]; then
        "$BIN" -q --map delay --equiv-method sim -o "$FP_TMP/alu_delay.cells.v" "$DIR/../bench/flow/alu.v" > /dev/null 2>&1
        for j in 1 16; do
            check "64-bit ALU (delay mapping): detailed routing on $j thread(s), no conflicts or opens" 0 "0 conflicts, 0 unconnected nets, 0 pins without access" \
                "$PNR" -droute -j $j -o "$FP_TMP/alu_delay.j$j.def" "$FP_TMP/alu_delay.cells.v"
        done
    fi
    if [ "${FASTASIC_SIGNOFF:-0}" = 1 ]; then
        for d in acc16 sram_buffer fifo_2p; do
            check "$d: IHP KLayout DRC deck, 0 violations" 0 "DRC violations (excluding metal density): 0" bash "$DIR/../tools/drc_klayout.sh" "$FP_TMP/$d.routed.def"
            check "$d: IHP KLayout LVS deck matches (SRAM pins probed)" 0 "netlists match" bash "$DIR/../tools/lvs_klayout.sh" "$FP_TMP/$d.routed.def"
        done
        # planted bug: one Via1 removed must be caught
        python3 - "$FP_TMP/acc16.routed.def" "$FP_TMP/acc16.broken.def" <<'PY'
import sys
t = open(sys.argv[1]).read(); i = t.index('\nNETS '); j = t.index('Via1_', i)
open(sys.argv[2], 'w').write(t[:t.rindex('\n', 0, j)] + t[t.index('\n', j):])
PY
        check "LVS catches a planted open (one via removed)" 1 "MISMATCH" bash "$DIR/../tools/lvs_klayout.sh" "$FP_TMP/acc16.broken.def"
    fi
    check "route guides written for every routed net" 0 "Metal3" bash -c "'$PNR' -q -guide '$FP_TMP/mul16.guide' '$DIR/../bench/sta/netlists/mul16.v' && grep -c '^(' '$FP_TMP/mul16.guide' > /dev/null && head -5 '$FP_TMP/mul16.guide'"
    check "tie cells replace constant inputs (fifo_2p)" 0 "86 tie cells added" "$PNR" "$DIR/../bench/sta/netlists/fifo_2p.v"
    check "fixed die too small for the cells" 1 "do not fit in the rows" "$PNR" -die 60 60 "$DIR/../bench/sta/netlists/mul16.v"
    check "fixed die too small for the pins" 1 "not enough room" "$PNR" -die 24 24 "$DIR/../bench/sta/netlists/mul16.v"
    check "fixed die, utilization reported" 0 "Die         250.00 x 250.00 um" "$PNR" -die 250 250 "$DIR/../bench/sta/netlists/mul16.v"
    check "cell without a LEF macro" 1 "unknown cell" "$PNR" "$DIR/pnr/unknown_cell.v"
    # A Tiny Tapeout tile: die, rows, tracks and pins from Tiny Tapeout's 1x1 template, Metal4-only
    # VPWR/VGND stripes, decap fill, antenna check, LEF abstract
    TTDEF="$DIR/../bench/tt/tt_block_1x1_pgvdd.def"
    "$BIN" -q --map delay -o "$FP_TMP/tt.cells.v" "$DIR/../bench/tt/tt_um_fastasic_counter.v" > /dev/null 2>&1
    check "Tiny Tapeout 1x1 tile: routed without conflicts or opens, antenna-clean" 0 "0 violations, 0 nets moved up a layer, 0 diodes inserted (0 re-routes), 0 left" \
        "$PNR" -tt-def "$TTDEF" -droute -o "$FP_TMP/tt.def" -lef-out "$FP_TMP/tt.lef" -netlist-out "$FP_TMP/tt.final.v" "$FP_TMP/tt.cells.v"
    check "Tiny Tapeout tile: every signal pin exactly where the template puts it" 0 "pins identical" bash -c \
        "diff <(awk '/^PINS/,/END PINS/' '$TTDEF' | grep -o 'PLACED ( [0-9]* [0-9]* )') <(awk '/^PINS/,/END PINS/' '$FP_TMP/tt.def' | grep -o 'PLACED ( [0-9]* [0-9]* )') && echo 'pins identical'"
    check "Tiny Tapeout tile LEF: VPWR stripes where LibreLane puts them (first at 11.83 um)" 0 "RECT 11.830 3.560 13.930 151.420" grep -A6 "PIN VPWR" "$FP_TMP/tt.lef"
    check "Tiny Tapeout tile: no TopMetal1 in the power grid" 1 "" grep -q "TopMetal1 [0-9]* + SHAPE STRIPE" "$FP_TMP/tt.def"
    check "Tiny Tapeout tile: decap cells fill the gaps" 0 "sg13cmos5l_decap_8" grep -m1 -o "sg13cmos5l_decap_8" "$FP_TMP/tt.def"
    check "template pin with no port in the netlist" 1 "is not a port of" "$PNR" -tt-def "$TTDEF" "$DIR/../bench/sta/netlists/mul16.v"
    # Three SRAM macros (256x8, 256x16, 512x32) on a 6x2 tile: straps on their power columns, pins escaping upwards
    "$BIN" -q --map delay -o "$FP_TMP/tt_sram.cells.v" "$DIR/../bench/tt/tt_um_fastasic_sram.v" > /dev/null 2>&1
    check "Tiny Tapeout 6x2 tile with 3 SRAM macros: routed without conflicts or opens, antenna-clean" 0 "routed clean" bash -c \
        "'$PNR' -tt-def '$DIR/../bench/tt/tt_block_6x2_pgvdd.def' -droute -o '$FP_TMP/tt_sram.def' '$FP_TMP/tt_sram.cells.v' > '$FP_TMP/tt_sram.log' && grep -q '0 conflicts, 0 unconnected nets' '$FP_TMP/tt_sram.log' && grep -q ', 0 left' '$FP_TMP/tt_sram.log' && grep -c 'RM_IHPSG13_1P_.* FS ;' '$FP_TMP/tt_sram.def' | grep -qx 3 && echo 'routed clean'"
    # The same three on a 3x4 tile, too narrow for one row: two on the bottom edge (pins up), the
    # 512x32 on the top edge clear of the I/O pins (pins down), far from the macros it faces
    check "Tiny Tapeout 3x4 tile, more macros than fit in one row: one on the top edge, routed without conflicts or opens" 0 "top edge ok" bash -c \
        "'$PNR' -j 1 -no-antenna -tt-def '$DIR/../bench/tt/tt_block_3x4_pgvdd.def' -droute -o '$FP_TMP/tt_sram34.def' '$FP_TMP/tt_sram.cells.v' > '$FP_TMP/tt_sram34.log' && grep -q '0 conflicts, 0 unconnected nets' '$FP_TMP/tt_sram34.log' && grep -c 'RM_IHPSG13_1P_.* \(FS\|S\) ;' '$FP_TMP/tt_sram34.def' | grep -qx 2 && grep 'RM_IHPSG13_1P_512x32.* \(N\|FN\) ;' '$FP_TMP/tt_sram34.def' | grep -q 'FIXED ( [0-9]* 514080 )' && echo 'top edge ok'"
    check "antenna repair (limits scaled to 0.2): diodes inserted, re-routed, none left" 0 "repaired" bash -c \
        "FASTPNR_ANTENNA_SCALE=0.2 '$PNR' -tt-def '$TTDEF' -droute -o '$FP_TMP/tt_ant.def' -netlist-out '$FP_TMP/tt_ant.v' '$FP_TMP/tt.cells.v' | grep -E 'Antenna .* [1-9][0-9]* diodes inserted \([1-9] re-routes\), 0 left' && grep -q sg13cmos5l_antennanp '$FP_TMP/tt_ant.v' && echo repaired"
    check "fastpnr -cts -fix-hold: clock tree on the placement, hold met at the fast, typ and slow corners" 0 "hold met" bash -c \
        "'$PNR' -tt-def '$TTDEF' -droute -sdc '$DIR/../bench/tt/tt.sdc' -fix-hold -cts -o '$FP_TMP/tt_holdpnr.def' '$FP_TMP/tt.cells.v' > '$FP_TMP/tt_holdpnr.log' && grep -q 'Hold repair [1-9]' '$FP_TMP/tt_holdpnr.log' && grep -q '0 conflicts, 0 unconnected nets' '$FP_TMP/tt_holdpnr.log' && test \$(grep -cE '^Timing .* hold [0-9]+ ps \(0 failing\)' '$FP_TMP/tt_holdpnr.log') = 3 && echo 'hold met'"
    # a clock far too fast for the counter: timing-driven placement and setup repair must act
    sed 's/^set period .*/set period 1.2/' "$DIR/../bench/tt/tt.sdc" > "$FP_TMP/tight.sdc"
    check "fastpnr setup repair (tight clock): cells sized up and loads buffered, routed clean" 0 "setup repaired" bash -c \
        "'$PNR' -tt-def '$TTDEF' -droute -sdc '$FP_TMP/tight.sdc' -cts -fix-hold -netlist-out '$FP_TMP/tt_setup.v' -o '$FP_TMP/tt_setup.def' '$FP_TMP/tt.cells.v' > '$FP_TMP/tt_setup.log'; grep -qE '^Setup repair .* [1-9][0-9]* cells sized up' '$FP_TMP/tt_setup.log' && grep -q '0 conflicts, 0 unconnected nets' '$FP_TMP/tt_setup.log' && echo 'setup repaired'"
    check "lsta -fix-hold: delay cells fix register hold without breaking setup" 0 "setup violations 0 -> 0" \
        "$LSTA" -q -corner fast -sdc "$DIR/sta/hold_uncertainty.sdc" -fix-hold -write "$FP_TMP/tt_hold.v" "$FP_TMP/tt.cells.v"
    check "hold-fixed netlist: every register endpoint meets hold" 0 "0 failing register endpoints" bash -c \
        "'$LSTA' -q -corner fast -sdc '$DIR/sta/hold_uncertainty.sdc' -endpoints '$FP_TMP/tt_hold.ep' '$FP_TMP/tt_hold.v' > /dev/null && echo \"\$(awk '\$2 == \"hold\" && \$1 ~ /\\// && \$7 < 0' '$FP_TMP/tt_hold.ep' | wc -l) failing register endpoints\""
    if command -v iverilog > /dev/null && command -v yosys > /dev/null; then
        for n in tt.final tt_ant tt_hold tt_setup; do
            check "$n.v (fastpnr / lsta netlist) co-simulated against the RTL" 0 "PASS" \
                env COSIM_NETLIST="$FP_TMP/$n.v" bash "$DIR/cosim.sh" "$BIN" "$DIR/../bench/tt/tt_um_fastasic_counter.v" 2000
        done
    fi
    if [ "${FASTASIC_SIGNOFF:-0}" = 1 ]; then
        check "Tiny Tapeout tile with antenna diodes: IHP KLayout DRC deck, 0 violations" 0 "DRC violations (excluding metal density): 0" bash "$DIR/../tools/drc_klayout.sh" "$FP_TMP/tt_ant.def"
        check "Tiny Tapeout tile with antenna diodes and decaps: IHP KLayout LVS deck matches" 0 "netlists match" bash "$DIR/../tools/lvs_klayout.sh" "$FP_TMP/tt_ant.def"
        "$BIN" -q --map delay -o "$FP_TMP/tt_unused.cells.v" "$DIR/pnr/tt_counter_unused.v" > /dev/null 2>&1
        "$PNR" -q -tt-def "$TTDEF" -droute -o "$FP_TMP/tt_unused.def" "$FP_TMP/tt_unused.cells.v" > /dev/null 2>&1
        check "Tiny Tapeout tile with an unused input and tied outputs: LVS matches" 0 "netlists match" bash "$DIR/../tools/lvs_klayout.sh" "$FP_TMP/tt_unused.def"
    fi
    if [ "${FASTASIC_OPENROAD:-0}" = 1 ]; then
        for d in mul16 sram_buffer fifo_2p; do
            check "OpenROAD accepts $d.fp.def (placement, power grid, global route)" 0 "global_route ok" bash "$DIR/../tools/check_def_openroad.sh" "$FP_TMP/$d.fp.def"
        done
    fi
    rm -rf "$FP_TMP"
else
    echo "  skipped (IHP sg13cmos5l PDK not found)"
fi

echo "Co-simulation against iverilog (RTL operators vs our netlist; exhaustive up to 16 input bits):"
if command -v iverilog > /dev/null && command -v yosys > /dev/null; then
    for f in wide_product constant_width case_labels loop_clobber func_int; do
        check "$f: RTL vs generated gates" 0 "PASS" bash "$DIR/cosim.sh" "$BIN" "$DIR/compiler/$f.v" 384
    done
    for f in "$DIR"/lang/*.v "$DIR"/cases/adder8.v "$DIR"/cases/compare12.v "$DIR"/cases/alu4.v; do
        check "$(basename "$f")" 0 "PASS" bash "$DIR/cosim.sh" "$BIN" "$f" 20000
    done
    for style in brent-kung sklansky kogge-stone; do
        for f in "$DIR"/lang/multipliers.v "$DIR"/lang/signed_math.v "$DIR"/cases/compare12.v; do
            check "$(basename "$f") --adder $style" 0 "PASS" bash "$DIR/cosim.sh" "$BIN" "$f" 20000 --adder "$style"
        done
    done
    # clocked designs: blocking temporaries in branches, registers a reset leaves alone, a bypassed stage,
    # clocks through wires (Hardcaml) on both edges
    for f in "$DIR"/seq/branch_temps.v "$DIR"/seq/blocking_in_clocked.v "$DIR"/seq/clock_alias.v; do
        check "$(basename "$f") (clocked)" 0 "PASS" bash "$DIR/cosim.sh" "$BIN" "$f" 4000
    done
    export COSIM_MUTATE='1,/~\(/s/~\(/(/'
    check "co-simulation catches a planted bug (an inversion removed)" 1 "FAIL" bash "$DIR/cosim.sh" "$BIN" "$DIR/lang/multipliers.v" 20000
    unset COSIM_MUTATE
else
    echo "  skipped (needs iverilog and yosys)"
fi

echo
echo "$passed passed, $failed failed"
[ "$failed" -eq 0 ]
