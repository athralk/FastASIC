# FastASIC algorithms, from Verilog to GDSII

One page per component: what problem it solves, the method step by step (with the formulas and pseudocode), why that method was chosen, and its limits. The pages follow the flow from Verilog text to a checked GDSII. For how to *run* each step, see [COMMANDS.md](../../COMMANDS.md); for an overview of the pipeline, see [src/README.md](../README.md).

```
Verilog ─► [1] preprocess, lex, parse ─► [2] elaborate (+ [3] arithmetic, [4] SRAMs) ─► gate forest
        ─► [5] balance, NAND/INV, strash ─► [6] cut mapping (or [7] tree) ─► [8] netlist, buffering, clock tree, hold padding
           ([9] Liberty everywhere; [10] SAT + [11] simulation ─► [12] equivalence after every step)
        ─► cells.v ─► [14] timing ([13] quick model; [15] SDC + exceptions; [16] hold repair; [17] SPEF)
        ─► [25] fastpnr: [18] floorplan ─► [19] placement ─► [21] timing-driven + setup repair ─► [20] clock tree + useful skew
                         ─► [16] hold ─► [22] global routing (+ [21] congestion repair) ─► [23] detailed routing ─► [24] antenna
        ─► routed DEF + SPEF ─► [26] GDSII, DRC, LVS
```

## Front end

| # | Page | Methods |
|---|---|---|
| 1 | [Preprocessor, lexer, parser](01_preprocessor_lexer_parser.md) | macro expansion, conditional stack, longest-match scanner, recursive descent, precedence climbing |
| 2 | [Elaborator](02_elaborator.md) | bit-blasting, Verilog width rules, symbolic execution of `always` blocks, mux collapsing, generate unrolling, flattening, clock tracing, dead-logic removal |
| 3 | [Arithmetic](03_arithmetic.md) | ripple and parallel-prefix adders (Brent–Kung, Sklansky, Kogge–Stone), radix-4 Booth + Dadda multipliers, barrel shifters, comparators |
| 4 | [Memories and SRAM inference](04_memories_sram.md) | access-pattern rules, area comparison, SAT proof of one-port safety |

## Synthesis

| # | Page | Methods |
|---|---|---|
| 5 | [Logic optimization](05_logic_optimization.md) | AIG, structural hashing, Huffman-style balancing, NAND/INV rewriting with memoization |
| 6 | [Cut mapping](06_cut_mapping.md) | k-feasible priority cuts, 64-bit truth tables, Boolean matching under permutation and inversion, area flow, exact area recovery, required-time recovery |
| 7 | [Tree mapping](07_tree_mapping.md) | DAGON tree covering, dynamic programming |
| 8 | [Netlist, buffering, clock tree, hold padding](08_netlist_buffering.md) | flip-flop mapping, balanced buffer trees, batched hold padding with bisection, netlist I/O |
| 9 | [Liberty](09_liberty.md) | group/attribute parsing, NLDM bilinear interpolation and extrapolation, slew threshold conversion |

## Verification

| # | Page | Methods |
|---|---|---|
| 10 | [SAT solver](10_sat_solver.md) | CDCL, two watched literals with blockers, first-UIP learning, VSIDS, phase saving, Luby restarts, LBD deletion, assumptions |
| 11 | [Simulation](11_simulation.md) | 64-way bit-parallel simulation, exhaustive and random patterns |
| 12 | [Equivalence checking](12_equivalence.md) | shared AIG, miters, on-demand Tseitin, incremental SAT, SAT sweeping, counterexample replay |

## Timing

| # | Page | Methods |
|---|---|---|
| 13 | [Quick timing (`--sta`)](13_sta_rc_model.md) | fitted R·C gate model, forward/backward slack |
| 14 | [Static timing (lsta)](14_static_timing.md) | NLDM propagation, ideal and propagated clocks, setup/hold/recovery/removal checks, CRPR, derates, Fmax, per-net slack |
| 15 | [Constraints and exceptions](15_constraints_exceptions.md) | Tcl-subset SDC reader, false paths, multicycles, disabled arcs by node blocking and extra passes |
| 16 | [Hold repair](16_hold_repair.md) | delay-cell insertion with setup back-out; before routing with re-placement, after routing with partial re-route |
| 17 | [Extraction and wire delay](17_extraction_spef.md) | RC network from routed metal, π segments, Prim MST estimates, Elmore delay |

## Physical design

| # | Page | Methods |
|---|---|---|
| 18 | [LEF, DEF, floorplan](18_floorplan.md) | tile template, macro placement search with permutations and displacement cost, power grid with via arrays, fillers |
| 19 | [Placement](19_placement.md) | SimPL: bound-to-bound quadratic model, preconditioned conjugate gradient, recursive-bisection spreading, anchors; Abacus legalization; detailed placement |
| 20 | [Clock tree and useful skew](20_cts_useful_skew.md) | recursive bisection by position, difference constraints, Bellman-Ford, Fishburn skew scheduling |
| 21 | [Timing-driven placement and routing, setup and congestion repair](21_timing_and_congestion.md) | net criticality, multiplicative net weighting, batched sizing and load isolation, cell inflation, early stop |
| 22 | [Global routing](22_global_routing.md) | track-based capacity, pattern routing, PathFinder negotiation, A* with bend states, layer assignment |
| 23 | [Detailed routing](23_detailed_routing.md) | correct-by-construction track grid, pin-access patterns per master, SRAM escapes, weighted A*, node negotiation, disjoint parallel waves, sparse workspaces, notch fill |
| 24 | [Antenna](24_antenna.md) | per-layer partial/cumulative ratios with union-find, local layer hops, diodes, partial re-route |
| 25 | [fastpnr flow](25_fastpnr_flow.md) | step order and why, corner re-binding, self-checks, time limit |

## Sign-off

| # | Page | Methods |
|---|---|---|
| 26 | [GDSII, DRC, LVS, flow.sh](26_gds_signoff.md) | DEF + LEF + cell GDS merge, IHP's KLayout DRC (deep, tiling, window) and LVS (CDL from DEF, SRAM pin probing) |

## Not implemented yet

- dynamic and internal power, and IR drop (only total leakage is reported)
- metal fill
- a built-in DRC
- timing-driven *detailed* routing (global routing is timing-driven)
- a hardware divider for variable `/` and `%`
