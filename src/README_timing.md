# Step 4: Timing (static timing analysis)

Files: `timer.cpp`, `liberty.cpp`, `sdc.cpp`, `clock_tree.cpp`, `hold_fix.cpp`, `spef.cpp`, `lsta_main.cpp`. The older simple model is in `sta.cpp` and `cell_library.cpp`.

## lsta: the timer (`timer.cpp`)

lsta works on any flat gate-level netlist: our own, Yosys's or OpenLane's. Its results match OpenSTA's to within 0.007 ps, and it runs about 13× faster on large designs.

**Libraries.** `-corner typ|fast|slow` loads IHP's standard-cell library for that corner. It also loads the same corner's Liberty file for every PDK SRAM (`RM_IHPSG13_*`) found in the netlist. The SRAMs' fast corner is characterised at −55 °C, the cells' at −40 °C. `-lib FILE` replaces all of this.

**What it tracks.** For every pin it keeps:
- the rise and fall arrival times, both latest and earliest
- the rise and fall slew

**Delays.** Cell delays come from the library's tables, looked up at the input slew and output load, exactly as OpenSTA does it.

**Checks.**
- flip-flops start paths at their clock pin
- setup and hold at flip-flop inputs
- recovery and removal for asynchronous resets
- output delays at the ports

**Reports.** For every check, the instance that launched its worst path (used by `fastpnr -cts` for useful skew). Worst slack, total negative slack, the worst paths in OpenSTA's format, and the maximum clock frequency.

**Clocks.**
- An ideal clock arrives everywhere at once.
- A propagated clock goes through a real clock tree, which gives clock skew.
- Inverted clocks and falling-edge registers are handled: a rising-to-falling path gets half a clock cycle.
- With propagated clocks, the shared part of the clock tree is not counted twice (CRPR).

**Details that had to match OpenSTA exactly:**
- pin capacitance uses the top of its range for setup and the bottom for hold
- an input's driving cell adds only its load-dependent delay
- resets are not timed as data paths
- slews are converted when a net connects cells whose libraries measure slew differently (the SRAMs use 30–70% thresholds, the standard cells 20–80%)

## Constraints (`sdc.cpp`)

It reads the usual SDC commands:
- clocks: `create_clock`, `set_clock_uncertainty`, `set_clock_transition`, `set_clock_latency`, `set_propagated_clock`
- ports: `set_input_delay`, `set_output_delay`, `set_load`, `set_driving_cell`, `set_input_transition`
- object queries: `get_ports`, `all_inputs`, `all_outputs`, `get_clocks`, `all_clocks`
- Tcl variables and `[expr]`

## Clock tree (`clock_tree.cpp`)

`lsta -cts BUF` builds a balanced tree of clock buffers before timing. No buffer drives more than the given fanout. It doesn't use placement, so the tree balances fanout, not wire length. `fastpnr -cts` rebuilds the tree on the placement, with useful skew: see [README_physical.md](README_physical.md#clock-tree-ctscpp--cts).

## Wire delay after routing (`spef.cpp`, `-spef`)

`lsta -spef design.spef` reads the wire parasitics of a routed layout, from `fastpnr -spef` or from OpenRCX. For each net it keeps the RC network.
- **Loads:** the wire capacitance is added to the load the driver sees.
- **Wire delay:** each sink gets the Elmore delay from the driver to its pin, with the pin capacitances of the corner being timed placed at their nodes.
- **Names:** use the netlist that matches the SPEF. After `fastpnr`, that is its `-netlist-out` netlist, which has the tie cells and antenna diodes.

How `fastpnr` extracts the parasitics is in [README_physical.md](README_physical.md#extraction-spefcpp--spef).

## Hold repair (`hold_fix.cpp`, `-fix-hold`)

`lsta -corner fast -fix-hold -write fixed.v` repairs hold from real timing, the way OpenROAD's `repair_timing -hold` does. Use the fast corner, where hold is tightest, and add `-spef` after routing.

Each round:
1. Time the netlist.
2. Put a `dlygate4sd3_1` (`-hold-cell`) in front of every flip-flop data pin whose hold slack is below `-hold-margin` (default 0 ps).
3. Time it again.
4. A delay cell that makes its own endpoint fail setup, when it passed before, is taken out again, and that pin is left alone.

Output ports are not touched, as in Tiny Tapeout's LibreLane setup (`DESIGN_REPAIR_BUFFER_OUTPUT_PORTS` is 0).

On the Tiny Tapeout counter with a 600 ps hold uncertainty:
- 45 delay cells in 3 rounds fix every register endpoint.
- Setup still passes at the slow corner.
- The netlist co-simulates against the RTL.

**Inside `fastpnr`** (`fastpnr -sdc design.sdc -fix-hold`), the same code runs twice: after placement with wires estimated from the placement, then on the routed design. See [README_physical.md](README_physical.md#timing-and-hold-repair--sdc--fix-hold). There, setup is judged at the slow corner by a second timer (`HoldFixOptions::setup_timer`), not at the fast corner where hold is checked.

This repair is separate from the structural one in synthesis (`--map delay`), which pads short flop-to-flop paths without timing them.

## Not modelled yet

- multiple clocks, false paths and multicycle paths
- latches
- on-chip variation
- power
