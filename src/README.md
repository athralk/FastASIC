# How FastASIC works

FastASIC follows the usual ASIC flow. Each step has its own document:

| Step | What happens | Document |
|---|---|---|
| 1. Front end | Verilog text becomes a bit-level gate netlist; large memories become IHP SRAM macros | [README_frontend.md](README_frontend.md) |
| 2. Synthesis | the netlist is optimized and mapped onto real sg13cmos5l cells, with buffering and a clock tree | [README_synthesis.md](README_synthesis.md) |
| 3. Verification | every result is proven equivalent to the Verilog | [README_verification.md](README_verification.md) |
| 4. Timing | setup, hold, clocks and Fmax of a cell netlist, with wire delay after routing, and hold repair | [README_timing.md](README_timing.md) |
| 5. Physical design | floorplan (including Tiny Tapeout tiles with SRAMs), placement, global and detailed routing, antenna repair and extraction; checked with IHP's DRC and LVS decks | [README_physical.md](README_physical.md) |
| Power | dynamic and leakage power | not implemented yet (only total leakage is reported) |

Every command and option of the three programs and the scripts is in [COMMANDS.md](../COMMANDS.md).

**How each component works, algorithm by algorithm** (methods, formulas, pseudocode, limits), from parsing to GDSII: [algorithms/](algorithms/README.md).

## The pipeline

```
Verilog ── preprocessor ── lexer ── parser ── elaborator ─────────────── gate netlist (DAG)
                                                │  registers, hierarchy, memories → SRAMs
                                                ▼
gate netlist ── balancing ── NAND/INV mapping ── optimizer ── cut mapper ── buffering ── sg13cmos5l cell netlist
                       └──────────── SAT equivalence check at every step ────────────┘
                                                                                     ▼
cell netlist (ours, Yosys or OpenLane) + .lib + .sdc (+ .spef) ── lsta ── slack, paths, Fmax; hold repair
cell netlist + LEF ── fastpnr ── floorplan ── placement ── global routing ── detailed routing ── antenna repair
                                                                     └── routed DEF, SPEF, final netlist, LEF abstract
routed DEF ── tools/drc_klayout.sh, tools/lvs_klayout.sh, tools/gds_klayout.sh (IHP's KLayout decks, in docker)
```

## Three programs

- **`FastASIC`** (`main.cpp`) runs the whole pipeline: parse, synthesize, verify, write the netlist, and optionally time it.
- **`lsta`** (`lsta_main.cpp`) only does timing, on any flat gate-level netlist. It can also build a clock tree and repair hold.
- **`fastpnr`** (`fastpnr_main.cpp`) does physical design: floorplan, placement, global and detailed routing, antenna repair and extraction.

## The one idea used everywhere

Every pass works on a directed acyclic graph of logic. Flip-flops and hard macros would make cycles, so the netlist is **cut** at each one:
- a register's output becomes an input of the graph
- its next state becomes an extra output, named `reg$next`
- a macro's input pins become outputs named `inst.pin$in`

The clock and reset are kept separately. Thanks to this, the optimizer, the mapper, the simulator and the SAT checker never need to know about sequential logic.

## Where the code is

Each `src/X.cpp` has its interface in `include/X.hpp`. The interfaces open with a comment on what the file does.

| Step | Files |
|---|---|
| Front end | `file_reader.cpp` (reads a file), `preprocessor.cpp` (`` `define ``, `` `include ``, `` `ifdef ``), `lexer.cpp`, `parser.cpp` (syntax tree, `include/ast.hpp`), `elaborator.cpp` (parameters, hierarchy, registers, memories, SRAM inference) |
| Synthesis | `balance.cpp` (balanced trees of AND/OR/XOR chains), `mapper.cpp` (NAND + inverter form), `optimizer.cpp` (structural hashing, constants, double inversions), `cut_mapper.cpp` (cut enumeration and Boolean matching onto cells, the default), `tech_mapper.cpp` (tree covering, `--mapper tree`), `netlist_builder.cpp` (ports, registers and macros around the mapped logic), `clock_tree.cpp` (balanced clock buffer tree, high-fanout buffering and hold padding), `cell_netlist.cpp` (the cell netlist: read and write Verilog), `verilog_writer.cpp` (NAND + inverter netlist), `netlist_utils.cpp` (names and counts) |
| Verification | `aig.cpp` (and-inverter graphs), `cdcl_solver.cpp` (the SAT solver), `cec.cpp` (equivalence by SAT), `simulator.cpp` (bit-parallel simulation) |
| Timing | `liberty.cpp` (Liberty reader), `sdc.cpp` (constraints), `timer.cpp` (the NLDM timer), `hold_fix.cpp` (hold repair), `spef.cpp` (SPEF writer, reader and Elmore delay), `sta.cpp` and `cell_library.cpp` (the simple R·C model of `FastASIC --sta`) |
| Physical design | `lef.cpp` (LEF reader), `floorplan.cpp` (die, rows, tracks, pins, tie cells, tiles, macro placement, power grid, fillers), `place.cpp` (global placement, legalisation, detailed placement), `groute.cpp` (global routing), `droute.cpp` (detailed routing, pin access, SRAM pin escapes), `antenna.cpp` (antenna check and diodes), `def.cpp` (DEF and LEF abstract writers), `include/progress.hpp` (the live log) |

## Working on FastASIC

**Build and test.** `make` builds the three programs. `make test` runs `tests/run_tests.sh`, which takes about 15 minutes. The output groups the checks by section, and a section is skipped when the tools it needs are missing.

**Rerunning one check.** After a fix, rerun only the checks that failed, not the whole suite. Each check in `tests/run_tests.sh` is one `check "description" exit_code "text the output must contain" command...` line, so you can copy its command and run it by hand.

**Adding a test.**
- **Designs:**
  - A design that must synthesize with equivalence intact goes in `tests/cases`, `seq`, `hier` or `lang`.
  - A design that must be rejected goes in `tests/errors`, with a `// expect-error: ...` first line.
  - An equivalence pair goes in `tests/equiv/pass` or `fail`.
  - These are picked up automatically.
- **Physical design and timing:** checks are explicit lines in `tests/run_tests.sh`.
- **Keep it small:** prefer a few strong checks with short runtimes over many slow ones.

**Long runs.** Keep the output of anything over 10 minutes (DEF, SPEF, logs) in `runs/`. Git ignores that folder.

**Debugging fastpnr.**
- The live log on stderr shows where a run is.
- `FASTPNR_TRACE=1` adds the internal debug output: placement iterations, router search statistics, pin access, failed nets and macro placement candidates.
- The tuning variables are listed in [COMMANDS.md](../COMMANDS.md#environment-variables).

**Checking against the reference tools.** Each step has an independent judge:
- Yosys (`tests/yosys_equiv.sh`) and iverilog (`tests/cosim.sh`) for synthesis
- OpenSTA (`tools/compare_opensta.sh`) for timing
- OpenROAD (`tools/check_def_openroad.sh`, `tools/timing_openroad.sh`) for physical design
- IHP's KLayout decks (`tools/drc_klayout.sh`, `tools/lvs_klayout.sh`) for design rules and connectivity

**Documentation.**
- The main `README.md` has only setup, how to run, benchmarks and licenses.
- How a step works goes in its document here.
- New options go in `COMMANDS.md`.
