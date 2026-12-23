# FastASIC command reference

Every command, option and helper script in this repository, with what it does and when to use it. It is meant for developers and for coding agents driving the flow. Setup is in the [README](README.md). How each step works inside is in [`src/`](src/README.md).

All commands are run from the repository root after `make`.

## Contents

- [The three programs](#the-three-programs)
- [Recipes: whole flows](#recipes-whole-flows)
- [FastASIC: synthesis and equivalence](#fastasic-synthesis-and-equivalence)
- [lsta: timing, clock tree, hold repair](#lsta-timing-clock-tree-hold-repair)
- [fastpnr: floorplan, placement, routing](#fastpnr-floorplan-placement-routing)
- [Sign-off scripts (KLayout, OpenROAD)](#sign-off-scripts-klayout-openroad)
- [Comparison and benchmark scripts](#comparison-and-benchmark-scripts)
- [Tests](#tests)
- [Environment variables](#environment-variables)
- [Exit codes](#exit-codes)
- [Things to know](#things-to-know)

## The three programs

| Program | Job | Input | Main output |
|---|---|---|---|
| `./FastASIC` | synthesis, SRAM inference, equivalence checking | RTL Verilog | gate-level netlist of sg13cmos5l cells |
| `./lsta` | static timing, clock tree, hold repair | gate-level netlist (+ SDC, SPEF) | timing report, repaired netlist |
| `./fastpnr` | floorplan, placement, global and detailed routing, antenna repair, extraction | gate-level netlist | routed DEF, SPEF, LEF abstract, final netlist |

Run any of them with no arguments to print its options.

## Recipes: whole flows

### RTL to a routed, checked layout

```bash
./FastASIC -q --map delay -o cells.v design.v
```

```bash
./lsta -corner slow -sdc design.sdc cells.v
```

```bash
./fastpnr -droute -o design.def -spef design.spef -netlist-out final.v cells.v
```

```bash
./lsta -corner slow -sdc design.sdc -spef design.spef final.v
```

```bash
./lsta -corner fast -sdc design.sdc -spef design.spef final.v
```

```bash
tools/drc_klayout.sh design.def
```

```bash
tools/lvs_klayout.sh design.def
```

```bash
tools/gds_klayout.sh design.def
```

1. Synthesis maps the RTL onto cells and proves the result equal to the RTL.
2. Timing before layout (no wires yet).
3. Place and route. `-netlist-out` writes the netlist as it is in the layout, with tie cells and antenna diodes. Time that netlist, not `cells.v`.
4. Setup after routing, at the slow corner.
5. Hold after routing, at the fast corner.
6. Design-rule check with IHP's KLayout deck (docker).
7. Layout against schematic with IHP's KLayout deck (docker).
8. GDS and pictures of the layout (docker).

### A Tiny Tapeout tile

The top module must be named `tt_um_*` and have exactly the Tiny Tapeout ports (`clk`, `rst_n`, `ena`, `ui_in`, `uo_out`, `uio_in`, `uio_out`, `uio_oe`). The template DEF gives the die, rows, tracks and pin positions. Copies for 1x1 and 6x2 are in `bench/tt/`. The rest are in tt-support-tools under `tech/ihp-sg13cmos5l/def/tt_block_<tile>_pgvdd.def`.

```bash
./FastASIC -q --map area --buffer-nets -o cells.v tt_um_example.v
```

```bash
./fastpnr -tt-def bench/tt/tt_block_1x1_pgvdd.def -droute -o tile.def -lef-out tile.lef -spef tile.spef -netlist-out tile.v cells.v
```

What `-tt-def` changes:
- Metal4 VPWR/VGND power stripes, the way Tiny Tapeout's grid has them. There is no TopMetal1, because the tile may not use it.
- Decap cells fill the gaps.
- SRAM macros are placed by connectivity. They go on the bottom edge with pins up, or on the top edge with pins down, clear of the I/O pins. Up to 4 layouts, netlist order included, each get a real global placement, and the shortest wire wins. Power straps lie on the macros' own power columns.
- The summary prints one `Macro` line per SRAM: instance, macro, lower-left corner in µm and orientation. Copy these into LibreLane's `MACROS` config so both flows use the same placement.

Then:
- time `tile.v` with `tile.spef` at the slow and fast corners
- run the DRC and LVS scripts on `tile.def`

Run `tests/cosim.sh` with `COSIM_NETLIST=tile.v` to simulate the final netlist against the RTL (see [Tests](#tests)).

### Repair hold

```bash
./lsta -corner fast -sdc design.sdc -fix-hold -write cells_hold.v cells.v
```

This puts `dlygate4sd3_1` delay cells in front of the flip-flop inputs that fail hold. It takes out any cell that would make setup fail.

**Better: repair hold inside `fastpnr`**, from a netlist without hold cells:

```bash
./fastpnr -tt-def tile.def -droute -sdc design.sdc -cts -fix-hold -o tile.def -netlist-out tile.v cells.v
```

`-cts` first rebuilds the clock tree on the placement (replacing any tree from synthesis) and moves some flip-flops' clocks to fix hold where setup has room (useful skew). Hold repair then runs in two stages:
1. **After placement**, with each wire's delay estimated from where its pins sit. The delay cells are added, and the whole design is placed again, so they are spread like any other cell and routed with everything else. This is where nearly all of them go.
2. **After routing**, with the real wires. Only the few that the estimate missed are added, next to the flip-flop (or SRAM pin) they feed, and only their nets are routed again.

Hold must reach `-hold-margin` (default 50 ps) at the fast corner and 0 at typ and slow, in both stages. Setup is checked at the slow corner. The summary gets one `Timing` line per corner.

Without `-cts` it still works, but the clock tree from synthesis knows nothing of the placement. Its clock arrival times are then far from what the estimate before routing assumes, and many more delay cells end up being added after routing, which is slow on a dense design.

### Keep hand-placed standard cells (an eFPGA fabric)

Write the cells in the RTL by their library names. FastASIC keeps every instance under its own name, and the rest of the design is synthesised around them:

```verilog
sg13cmos5l_dlhq_1 fab_cfg_0_3 (.D(cfg_data[3]), .GATE(cfg_we[0]), .Q(lut0_bit3));   // configuration latch
sg13cmos5l_mux4_1 fab_mux4_1_17 (.A0(a), .A1(b), .A2(c), .A3(d), .S0(s0), .S1(s1), .X(o));
```

```bash
./FastASIC -q --map delay -o cells.v fabric_top.v
```
```bash
grep -c "sg13cmos5l_dlhq_1 fab_cfg_" cells.v
```

The count is every latch you wrote. `lsta` and `fastpnr` read `cells.v` as usual. A latch whose enable comes from logic (not from the clock) gets a data check: D against the enable's falling edge, both launched by the same clock edge. To keep the fabric's internal paths out of timing, add the timing exceptions of the next recipe.

### Keep an eFPGA fabric's internal paths out of timing

A configurable fabric looks to static timing like one long feed-forward path through every routing mux, a path no loaded configuration uses. Exclude it in the SDC, and keep timing everything around it:

```tcl
set_false_path -through [get_pins fab_mux4_1_*/X]
set_false_path -through [get_pins fab_mux2_1_*/X]
set_disable_timing [get_cells fab_cfg_*]     ;# configuration latches are static while running
```

```bash
./lsta -corner slow -sdc chip.sdc -paths 5 cells.v
```

The report says what the exceptions removed, for example `Timing exceptions: set_disable_timing: 3560 cells; 2 false path and 0 multicycle commands. Excluded: 214 endpoint checks with no timed path left, 0 with more slack`. A path that enters or leaves the fabric without passing one of those pins is still timed. The same SDC works for `lsta -fix-hold` (no delay cells on excluded paths), FastASIC `--sdc` (`--sta` and its hold repair), and `fastpnr -sdc` (timing-driven placement, setup repair, hold repair). An exception that matches nothing prints a warning.

### Check that two designs do the same thing

```bash
./FastASIC --equiv first.v second.v
```

It exits with 0 if they are equivalent and 1 if not, and prints an input on which they differ. The designs' registers must have the same names.

## FastASIC: synthesis and equivalence

```
./FastASIC [options] design.v
./FastASIC [--equiv-method sat|sim] --equiv first.v second.v
```

Without `--map`, FastASIC stops at a NAND + inverter netlist. That is useful for checking the front end, but it is not something you can place. **Use `--map` for real cells.**

### Input

| Option | Meaning |
|---|---|
| `--top MODULE` | top module. Default: the module that no other module instantiates. |
| `-DNAME` or `-DNAME=value` | preprocessor define (repeatable) |
| `-I DIR` | `` `include `` search directory (repeatable) |
| `--macro-lib FILE` | Liberty file of a hard macro you instantiate. PDK SRAMs (`RM_IHPSG13_*`) are found by name without this. |
| `--no-sram-infer` | keep `reg` arrays as flip-flops. By default, large memories with a registered read become IHP SRAM macros. |
| *(no option)* standard cells in the RTL | an instance of any sg13cmos5l standard cell (`sg13cmos5l_dlhq_1`, `sg13cmos5l_mux4_1`, ...) is kept as written: a black box with the Liberty's pins, passed to the output netlist untouched, never optimised, merged or remapped, even when its output is unused. The equivalence checks cut at its pins (outputs are free inputs, inputs are checked outputs), as at SRAMs. `--sta`, `lsta` and `fastpnr` time it with its Liberty arcs. |

### Mapping onto cells

| Option | Meaning |
|---|---|
| `--map area` | smallest area. No buffering unless you add `--buffer-nets`. |
| `--map delay` | fastest. Turns buffering on and uses Sklansky adders. |
| `--buffer-nets` | build the clock tree (fanout 24, `buf_4`), buffer nets with fanout over 16, and add hold buffers. On by default with `--map delay`. |
| `--no-buffer` | turn the buffering above off, even with `--map delay` |
| `--mapper cut` | default: cut enumeration with Boolean matching |
| `--mapper tree` | older tree covering |
| `--adder ripple`, `brent-kung`, `sklansky` or `kogge-stone` | adder and comparator structure. Default: `ripple`, or `sklansky` with `--map delay`. |
| `--lib FILE` | standard-cell Liberty file. Default: IHP sg13cmos5l at `--corner`. |
| `--corner typ`, `fast` or `slow` | library corner for mapping and timing. Default: `typ`. |
| `-o FILE` | write the netlist as structural Verilog. With `--map` these are cells, otherwise NAND + inverter. |

### Checks and output

| Option | Meaning |
|---|---|
| `-q`, `--quiet` | print counts and checks only, not the gate trees. **Almost always wanted.** |
| `--equiv-method sat` | default: a SAT proof that every step kept the logic |
| `--equiv-method sim` | random simulation: exhaustive up to 20 inputs, sampled above that. Not a proof, but it finishes on very large multipliers. |
| `--equiv-method none` | skip the internal checks (fastest, for quick iteration) |
| `--equiv` | compare two designs instead of synthesizing one |

### Quick timing inside FastASIC

`lsta` is the full timer. These options give a first look straight after synthesis.

| Option | Meaning |
|---|---|
| `--sta` | time the result |
| `--delay-model nldm` | Liberty tables on the mapped cells. Use this one. |
| `--delay-model rc` | a simple R·C model on the NAND netlist (default) |
| `--delay-model unit` | every gate costs 1 |
| `--sdc FILE` | constraints for `nldm` |
| `--period PS` | clock period when there is no SDC. Default: 10000. |
| `--input-delay PS` | input arrival after the clock edge, when there is no SDC. Default: 0. |
| `--output-delay PS` | output required before the next edge, when there is no SDC. Default: 0. |
| `--load FF` | load on every output, when there is no SDC. Default: 6. |

Example:

```bash
./FastASIC -q --map delay --sta --delay-model nldm --sdc design.sdc -o cells.v design.v
```

## lsta: timing, clock tree, hold repair

```
./lsta [options] netlist.v
```

It reads any flat gate-level netlist: FastASIC's, Yosys's or OpenLane's.

| Option | Meaning |
|---|---|
| `-corner typ`, `fast` or `slow` | IHP cell library for that corner, plus the same corner's library of every PDK SRAM in the netlist. Default: `typ`. Use `slow` for setup and `fast` for hold. |
| `-lib FILE` | a Liberty file (repeatable). Replaces the automatic libraries entirely. |
| `-sdc FILE` | constraints. Without one, lsta puts a clock on the port `clk`, `clock` or `CLK` (or a virtual clock if there is none). Delays are 0, the load is 6 fF and inputs are driven by `buf_4`. |
| `-period PS` | clock period when there is no SDC. Default: 10000. |
| `-spef FILE` | wire parasitics after routing (from `fastpnr -spef` or OpenRCX) |
| `-paths N` | worst paths to print. Default: 1. |
| `-q` | summary only, no path reports |
| `-endpoints FILE` | write the slack of every endpoint, one per line |
| `-cts BUF` | build a balanced clock tree of cell `BUF` (for example `sg13cmos5l_buf_8`) before timing |
| `-cts_fanout N` | maximum sinks per clock buffer. Default: 8. |
| `-fix-hold` | hold repair (see [Repair hold](#repair-hold)) |
| `-hold-margin PS` | hold slack to aim for. Default: 0. |
| `-hold-cell CELL` | delay cell. Default: `sg13cmos5l_dlygate4sd3_1`. |
| `-write FILE` | write the netlist after `-cts` and/or `-fix-hold` |

SDC timing exceptions that lsta (and FastASIC `--sdc`, `fastpnr -sdc`) apply:

| Command | Meaning |
|---|---|
| `set_false_path [-setup\|-hold] [-from L] [-through L] [-to L]` | paths matching every given list are not timed. Without `-to` they are removed everywhere; with `-to` and `-from`/`-through`, only at those endpoints. One `-through` list per command: a sequence of `-through` options is refused with a warning. |
| `set_multicycle_path N [-setup\|-hold] [-from L] [-to L]` | setup (the default) captures N periods after launch, and the hold check moves with it; `-hold M` moves the hold check M periods earlier. Use `N -setup` plus `N-1 -hold` for the usual pair. |
| `set_disable_timing L [-from PIN -to PIN]` | cut the timing arcs inside the cells L (all, or only PIN to PIN), checks included |
| `get_pins`, `get_cells`, `get_nets` | objects by instance, pin (`inst/PIN`) or net name, with `*` and `?` wildcards; `all_registers` gives every sequential cell |

The report gives the following:
- worst and total negative slack for setup and hold
- the worst paths, in OpenSTA's format
- the fastest clock the design can run at
- load times

## fastpnr: floorplan, placement, routing

```
./fastpnr [options] netlist.v
```

By default, `fastpnr` floorplans, places and globally routes. Add `-droute` for real wires. The LEFs (IHP tech + cells, plus every SRAM the netlist uses) and LibreLane's `tracks.info` are found in the PDK automatically.

### Outputs

| Option | Meaning |
|---|---|
| `-o FILE` | DEF: the floorplan and placement, plus wires and vias with `-droute` |
| `-netlist-out FILE` | the final netlist, including the tie cells and antenna diodes it added. Use this one for timing, simulation and LVS. |
| `-spef FILE` | RC parasitics after routing (needs `-droute`) |
| `-lef-out FILE` | the block's LEF abstract: size, pins and obstructions |
| `-guide FILE` | global route guides, in OpenROAD format |
| `-q` | no summary and no live log |

**Live log.** While it runs, `fastpnr` prints one timestamped line to stderr for each stage, each global and detailed routing round, and each antenna repair. During a long pass it also prints a line every 3 seconds. You can follow a long run while it happens:

```
[    0.6 s] global routing: round 4/60, 11 nets rerouted, overflow 0
[    5.8 s] detailed routing: first pass done, 7512 conflicts to negotiate away
[    8.0 s] detailed routing: round 1/80, 2950 nets rerouted, 1135 conflicts left
[   10.7 s] antenna: repair 1, 5 nets climb a layer, 3 diodes added; re-routing 8 nets
[   10.7 s] detailed routing: 7480 nets keep their routes, 9 to route
```

If the conflicts stop falling from round to round, routing is stuck. To keep the log in a file and still watch it, run `./fastpnr ... 2> route.log` in one terminal and `tail -f route.log` in another.

### Floorplan

| Option | Meaning |
|---|---|
| `-tt-def FILE` | a Tiny Tapeout tile from its template DEF (see [A Tiny Tapeout tile](#a-tiny-tapeout-tile)). Overrides the size options below. |
| `-tt-template DEF` | a standard-cell-only Tiny Tapeout tile: die, signal pins and supply names from the tile's interface DEF, Metal4 power stripes only. Needs routing at or below Metal4. Rejects macros (use `-tt-def` for SRAMs). |
| `-macros-in-order` | on a `-tt-def` tile, put the macros side by side in netlist order instead of choosing their places by connectivity |
| `-util U` | cell utilisation from 0 to 1. Default: 0.5. |
| `-aspect A` | core height divided by width. Default: 1. |
| `-die W H` | fixed die size in µm. Overrides `-util`. |
| `-margin UM` | space from the die edge to the core. Default: 10. |
| `-halo UM` | free space around each macro. Default: 10. |
| `-tracks FILE` | routing track file. Default: LibreLane's for sg13cmos5l. |
| `-lef FILE` | LEF file (repeatable). Replaces the automatic LEFs. |

### Power grid

| Option | Meaning |
|---|---|
| `-strap-pitch UM` | pitch of the vertical Metal4 straps. Default: 75. |
| `-top-pitch UM` | pitch of the horizontal TopMetal1 straps. Default: 75. |
| `-no-top-straps` | no TopMetal1. The Metal4 straps join the rails on their own. |
| `-pdn-names P G` | supply net names. Default: `VDD VSS`. `-tt-def` uses `VPWR VGND`. |
| `-no-pdn` | no power grid |
| `-decap` | fill gaps with decap cells first, then filler cells (on with `-tt-def`) |

### Placement

| Option | Meaning |
|---|---|
| `-density D` | target placement density from 0 to 1. Default: 0.6. |
| `-no-detailed` | skip detailed placement (cell swaps after legalisation) |
| `-no-place` | floorplan only, with cells left unplaced |

### Routing

| Option | Meaning |
|---|---|
| `-droute` | detailed routing: every wire and via. Antenna check and repair follow: the failing nets are re-routed to a higher layer near their gates, or get a diode. Only those nets are routed again, for up to 7 rounds. |
| `-no-antenna` | skip the antenna check and repair |
| `-sdc FILE` | after detailed routing, time the design at the fast, typ and slow corners with the extracted wires. The summary gets setup and hold per corner. |
| `-fix-hold` | with `-sdc`: repair hold, first after placement (wires estimated from the placement, then the design is placed again with the delay cells), then after routing for what is left (only those nets are routed again). Setup is kept at the slow corner. Exit code 1 if hold still fails at any corner. |
| `-hold-margin PS` | hold slack `-fix-hold` reaches at the fast corner. Default: 50. At typ and slow it is 0. |
| `-cts` | with `-sdc`: after placement, take out the clock buffers between the clock port and the clock pins and build a new tree on the placement: groups of at most 16 nearby clock pins, a buffer at each group's centre, repeated up to the port. With `-fix-hold`, useful skew too (some flip-flops get a later clock through small pad buffers, as far as setup allows), then delay cells for the rest. |
| `-no-useful-skew` | with `-cts -fix-hold`: a balanced tree only; hold is left to delay cells. |
| `-no-timing-driven` | with `-sdc`: plain wirelength placement and routing. By default, when setup fails at the slow corner with wires estimated from the placement, nets on failing or nearly failing paths pull harder in placement (up to 6 weighted placements, the best kept), and the global router routes them first with fewer detours. When setup passes, nothing changes. |
| `-no-setup-repair` | with `-sdc`: skip setup repair. By default, when setup fails after placement, drivers of failing nets are sized up and loads with plenty of slack are moved behind a buffer, in batches that are kept only if the timing improves; then the design is placed again. |
| `-no-congestion-repair` | keep the first placement even when global routing ends with overflow. By default, cells in over-full gcells count for more area and the design is placed and globally routed again (up to 3 rounds, the least overflow kept). Global routing also stops early when the overflow has fallen less than 3% in 8 rounds, or when at its rate over those rounds it cannot reach zero in the rounds left. Both apply only to an overflow above 0.2% of the gcell edges, and congestion repair runs only above that too: detailed routing absorbs a few. |
| `-macro-place FILE` | reuse the macro placement saved in FILE when it names this netlist's macros. Otherwise choose one and write it to FILE. Pass the same file every run to keep the macros in place between runs. Any file of `Macro` lines from fastpnr's summary works. |
| `-time-limit MIN` | wall-clock budget for the whole run, in minutes. Once it has passed, detailed routing stops where it is (a net not yet re-routed keeps its earlier route; in the first pass, nets not yet routed stay unrouted) and antenna repair is skipped. The layout is still written, and what is left (conflicts, unconnected nets) is reported. For very large or congested designs, so a run always ends with a layout. |
| `-no-route` | stop after placement |
| `-layers L1 L2` | signal layers. Default: `Metal2 Metal4`. |
| `-adjust A` | share of tracks the global router leaves for detailed routing. Default: 0.3. |
| `-gcell N` | global-routing cell size in tracks. Default: 15. |
| `-j N` | detailed-routing threads. Default: 1. More threads help little: on a dense tile with tens of thousands of cells, `-j 8` makes the first detailed route only slightly faster. Each thread's search memory covers only the areas it searches, and the threads share `FASTPNR_WORKSPACE_MB` (default 1536). |

### Reading the summary

- **`Detailed ... 0 conflicts, 0 unconnected nets`** is what you need. A conflict is a short or a spacing error. An unconnected net is an open.
- **`N notches filled`**: same-net gaps narrower than the spacing rule that the router filled with metal (pieces facing each other across a tiny slot). Usually 0.
- **`min-area fixes N (M left)`** is a pessimistic count. Layouts with thousands "left" have passed IHP's DRC with 0 violations. The DRC script has the final word.
- **`Timing-driven placement`** gives setup at the slow corner (wires estimated from the placement) before and after the weighted placements, and which round was kept; `nothing to do` when setup already passed.
- **`Setup repair`** gives the same before and after, the cells sized up and the buffers that took loads off failing nets.
- **`Routing ... N timing-critical nets routed first`**: nets the global router routed first with fewer detours. `stopped: overflow stopped falling` means negotiation gave up early.
- **`Congestion`** gives the global-routing overflow before and after the congestion-driven re-placements.
- **`Clock tree`** gives the clock pins, the tree buffers and levels, the pad buffers useful skew added (and on how many registers), the hold pairs too large for skew alone, and the buffers of the old tree taken out.
- **`Hold repair`** gives the delay cells placed, how many went in before routing and how many after it (with the partial re-routes), and any left out (they broke setup, or had no free spot nearby).
- **`Timing <corner> setup ... hold ...`** gives the worst slack and the failing endpoints per corner, timed with the routed wires (`-sdc`).
- **`Antenna ... 0 left`** means every gate passes the antenna rule. The line also gives the nets moved up a layer, the diodes added, the partial re-routes, and the time the antenna stage took.
- **`Antenna left  net N: gate I/P on Metal3, ratio R (limit L); tried H layer hops, D diodes`**: one line per gate still failing, with what was tried on its net. The live log prints the same line for every failing gate in each antenna round (at most 40 per round).
- **`Check failed: ...`** lines on stderr, with exit code 1, mean the layout is not clean.

## Sign-off scripts (KLayout, OpenROAD)

These need docker with `ghcr.io/efabless/openlane2:2.3.10`. LVS also needs `ghcr.io/librelane/librelane:3.1.0.dev3`.

| Command | What it does |
|---|---|
| `tools/drc_klayout.sh routed.def` | Builds the GDS with the real cell and SRAM layouts and runs IHP's KLayout DRC deck. Prints the violations per rule. Metal density is listed separately (no metal fill yet). On a big tile, set `DRC_MODE=tiling DRC_THREADS=4` to use less memory. `DRC_KEEP=dir` keeps the report and GDS. It takes 15–30 minutes on an 8x4 tile; `DRC_WINDOW=x0,y0,x1,y1` checks one area in seconds. |
| `tools/lvs_klayout.sh routed.def` | IHP's KLayout LVS deck. A match means there are no opens or shorts. SRAMs are black boxes. `LVS_KEEP=dir` keeps the files. |
| `tools/gds_klayout.sh routed.def [out_dir] [--gui]` | Writes `<name>.gds`, a picture of the whole chip and a close-up. `--gui` opens KLayout instead (WSLg or an X display). |
| `tools/timing_openroad.sh routed.def PERIOD_NS [typ\|fast\|slow]` | Extracts with OpenRCX (IHP rules) and times with OpenSTA, as an independent judge. It uses a virtual clock unless you pass `SDC=file`. `KEEP=dir` keeps the log and SPEF. |
| `tools/check_def_openroad.sh floorplan.def [density]` | OpenROAD reads the DEF, places it, and checks the placement, power grid and global routing. |

## Comparison and benchmark scripts

These scripts produce the numbers in the README. Most need yosys and/or docker.

| Command | Compares |
|---|---|
| `tools/benchmark_flow.sh design.v [--map area\|delay] [--period NS] [--top M] [--name N] [--equiv sat\|sim] [--threads N]` | The whole flow against Yosys + ABC and OpenROAD: time, area, DRC, LVS, wire, vias, timing. Output goes to `runs/NAME/`. OpenROAD's routing is reused while the netlist and placement are unchanged. |
| `tools/bench_synth_speed.sh [design.v ...]` | Synthesis time against Yosys + ABC |
| `tools/compare_synth.sh [design.v ...]` | Synthesis area and delay against Yosys + ABC |
| `tools/compare_opensta.sh netlist.v constraints.sdc [corner]` | lsta against OpenSTA at every endpoint. `EXTRA_LIBS="sg13cmos5l_sram/lib/X.lib ..."` adds libraries. |
| `tools/compare_place_openroad.sh cells.v [density]` | Placement wire length and time against OpenROAD |
| `tools/compare_groute_openroad.sh cells.v [adjustment]` | Global routing against FastRoute |
| `tools/compare_droute_openroad.sh cells.v` | Detailed routing against TritonRoute, both checked with IHP's DRC. `OPENROAD_THREADS=N` sets OpenROAD's threads. `KEEP=dir` keeps both layouts. `OURS_DEF`/`OURS_LOG` reuse an earlier fastpnr run. |
| `tools/bench_equiv.sh [timeout_s]` | Equivalence checking against Yosys `sat` and ABC `&cec` |
| `tools/synth_yosys.sh design.v top out.v [lib]` | Yosys + ABC synthesis onto sg13cmos5l, the reference netlist |
| `tools/replicate_netlist.py netlist.v N > big.v` | N copies of a netlist, for size tests |
| `tools/gen_equiv_bench.py [out_dir]` | Generates the design pairs in `bench/equiv/` |
| `tools/fit_rc_from_liberty.py file.lib cell ...` | Fits the simple R·C delay model to Liberty data |

## Tests

| Command | What it does |
|---|---|
| `make test` | The full regression suite (`tests/run_tests.sh`). It takes about 15 minutes. Sections that need yosys, iverilog, the PDK or docker are skipped when those are missing. |
| `FASTASIC_SLOW=1 make test` | Adds the slow checks (about 4 more minutes) |
| `FASTASIC_SIGNOFF=1 make test` | Adds IHP DRC and LVS on the routed test layouts (docker) |
| `FASTASIC_OPENROAD=1 make test` | Adds OpenROAD checks of the floorplans (docker) |
| `tests/cosim.sh ./FastASIC design.v [vectors] [FastASIC options]` | Simulates the RTL and the netlist with iverilog on the same random inputs and compares every output. SRAMs use the PDK's model. `COSIM_NETLIST=file` checks a given netlist (for example `fastpnr -netlist-out`) instead of synthesizing. `COSIM_MUTATE='sed expr'` breaks the netlist on purpose, to check that the check can fail. |
| `tests/cosim_sram.sh ./FastASIC design.v` | Same, and it requires that an SRAM was inferred |
| `tests/yosys_equiv.sh ./FastASIC design.v` | Formal proof against Yosys's reading of the RTL |
| `tests/lsta_golden.sh ./lsta` | lsta's slack against stored OpenSTA values |

The tests are grouped into folders:
- `tests/cases`, `seq`, `hier`, `lang`: designs that must synthesize with equivalence intact
- `errors`: designs that must be rejected with the message in their header
- `equiv/pass` and `equiv/fail`: pairs for the equivalence checker
- `sta`: hand-calculated timing
- `macro` and `infer`: SRAMs
- `pnr`: physical design

## Environment variables

| Variable | Used by | Meaning |
|---|---|---|
| `PDK_ROOT` | all | Folder that contains `ihp-sg13cmos5l`. Default: `~/ttsetup/pdk`. |
| `IVERILOG_DIR` | cosim | Icarus Verilog 12+ for PDK cell models. Default: `~/ttsetup/iverilog/bin`. |
| `OPENLANE_IMAGE` | docker scripts | Default: `ghcr.io/efabless/openlane2:2.3.10` |
| `LIBRELANE_IMAGE` | `lvs_klayout.sh` | Default: `ghcr.io/librelane/librelane:3.1.0.dev3` |
| `OPENROAD_THREADS` | OpenROAD scripts | Default: all cores |
| `DRC_MODE`, `DRC_THREADS`, `DRC_KEEP` | `drc_klayout.sh` | `deep` (default) or `tiling`; the thread count; a folder for the results |
| `DRC_WINDOW` | `drc_klayout.sh` | `x0,y0,x1,y1` in µm: check only that window (the layout is clipped there; violations within 1 µm of the edge are left out). A 40 µm window of an 8x4 tile takes about 20 s instead of half an hour. |
| `LVS_KEEP`, `KEEP`, `SDC` | sign-off scripts | Keep files; constraints for `timing_openroad.sh` |
| `FASTASIC_SLOW`, `FASTASIC_SIGNOFF`, `FASTASIC_OPENROAD` | `make test` | Turn on the extra test sections |
| `FASTPNR_THREADS`, `FASTPNR_ASTAR_WEIGHT`, `FASTPNR_VIA_COST`, `FASTPNR_WRONG_WAY`, `FASTPNR_OTHER_LAYER`, `FASTPNR_ACCESS_PENALTY`, `FASTPNR_TOP_VIA` | `fastpnr` | Detailed-router tuning, for experiments only. The defaults are the tested ones. |
| `FASTPNR_WORKSPACE_MB` | `fastpnr` | Memory the detailed-routing threads may use, in MB. Default: 1536, or half the free memory if that is less. Each thread needs about 14 bytes per grid node, so `-j` is capped to fit. |
| `FASTPNR_ANTENNA_SCALE` | `fastpnr` | Scales the antenna limits (for example 0.2 to force repairs in a test) |
| `FASTPNR_HOP_COST` | `fastpnr` | Antenna layer hop: how much more a failing net's wires on the failing layer and below cost near the failing gate when it is re-routed. Default: 4. 0 means diodes only. |
| `FASTPNR_HOP_RADIUS` | `fastpnr` | Antenna layer hop: how far from the failing gate the extra cost applies, in gcells. Default: 2. |
| `FASTPNR_TRACE_HOLD` | `fastpnr` | For each hold delay cell: the cell it feeds, the spot it aimed for, and where it went. |
| `FASTPNR_TRACE_SEARCH` | `fastpnr` | Each net that needed a search over the whole grid, with its search box. |
| `FASTPNR_TRACE` | `fastpnr` | Debug output: pin access per cell type, search statistics per round, and dumps of nets that fail. It is very verbose. The live log is the normal way to follow a run. |

## Exit codes

| Program | 0 | 1 | 2 |
|---|---|---|---|
| `FastASIC` | success, all checks pass | designs not equivalent, or a synthesis step failed its check | bad options or a Verilog error |
| `lsta` | report written (even with negative slack) | | bad options or input error |
| `fastpnr` | layout clean | a check failed (conflicts, opens, antenna, placement) or an error | bad options |

`lsta` exits with 0 even when timing fails. Read `-endpoints` or the WNS lines to check the timing.

## Things to know

- **Use `-q`** with FastASIC. Without it, FastASIC prints every gate tree.
- **`--map area` does not buffer.** There is no clock tree, no fanout buffering and no hold buffering. On a design with hundreds of flip-flops, this makes routing much slower and hold fail. Add `--buffer-nets`, or use `--map delay`.
- **Time the netlist from `fastpnr -netlist-out`** after routing. `cells.v` lacks the tie cells and diodes, so the names do not match the SPEF.
- **Setup at `-corner slow`, hold at `-corner fast`**, always with your SDC.
- **Standard cells in the RTL are kept exactly**, under their own instance names. Equivalence checks treat them as black boxes (their logic is not proved, only the logic around them), as for SRAMs. `--equiv` between an RTL file and a mapped netlist does not work for such designs.
- **Timing exceptions are applied by node, not by tagging every path.** `-from`/`-through` without `-to` removes those paths everywhere. With `-to`, lsta times the design once more without them, for those endpoints only. So a large SDC with many `-from ... -to` pairs costs a pass each. Path reports for such endpoints show the path of the main pass.
- **SRAMs:** synthesis infers them from `reg` arrays with a registered read. `fastpnr` and `lsta` find their LEF and Liberty files by name. LVS treats them as black boxes.
- **Long runs:** keep the outputs of anything over 10 minutes in `runs/`. That folder is ignored by git.
- **Not done yet:** timing-driven detailed routing, metal fill, hold repair inside `fastpnr`, and FastASIC's own DRC.
