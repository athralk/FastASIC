# 8. Building the cell netlist: registers, macros, buffering, clock tree, hold padding

Files: `src/netlist_builder.cpp`, `src/clock_tree.cpp`, `src/cell_netlist.cpp`, `src/verilog_writer.cpp`, `src/main.cpp`.

The mapper produces cells for the combinational logic. This stage puts the design back together: ports, flip-flops, macros, then the electrical fixes that `--map delay` (or `--buffer-nets`) adds.

```
mapped cover ──► ports, flip-flops, macros, kept cells ──► high-fanout buffering ──► clock tree ──► hold padding ──► cells.v
```

## Netlist builder (`netlist_builder.cpp`)

1. **Ports:** one net per input bit. Output bits are connected to the net their logic produces.
2. **Register outputs:** a net named after the register. An output reg's net is its port.
3. **Macros and kept cells:** each SRAM or standard cell written in the RTL is instantiated under its own name. Its input pins connect to the nets of its `inst.PIN$in` roots, and its outputs drive the `inst.PIN` nets. It is marked `keep`: nothing later resizes, merges or removes it.
4. **Flip-flops.** Every sg13cmos5l flip-flop has an active-low asynchronous reset (`RESET_B`):

   | Register | Cell | Wiring |
   |---|---|---|
   | no reset | `dfrbpq_1` | RESET_B tied to 1 |
   | reset to 0, active low | `dfrbpq_1` | RESET_B = rst_n |
   | reset to 1 | `dfrbp_1` | stores the inverted value: D = ¬next, the register output is Q_N |
   | active-high reset | either | an inverter in front of RESET_B |
   | falling-edge clock | either | an inverter in front of CLK |

5. **Inverters are shared:** one per net that needs one, kept in a net → inverted-net map.

## High-fanout buffering (`bufferHighFanoutNets`)

**Problem:** a net driving hundreds of pins (a reset, an enable, a mux select) has a huge capacitance. Its slew becomes nanoseconds, and every gate it feeds becomes slow.

**Method:** every non-clock net with more than 16 loads is rebuilt as a **balanced buffer tree** of `buf_4` cells:

```
while loads > max_fanout:
    groups = ceil(loads / max_fanout)
    split the loads into `groups` contiguous chunks   # contiguous: bits of one bus stay together
    one buffer per chunk drives that chunk; the buffers become the next level's loads
the root net drives the top level
```

Contiguous chunks keep the bits of one word together, so each buffer tends to serve one area of the chip once placed. Clock nets are skipped; they get their own tree.

## Clock tree, before placement (`insertClockTree`)

Every load of the clock port is collected. If there are more than 24, they are rebuilt with the same balanced tree of `buf_8` cells, so every flip-flop is behind the same number of buffers (equal insertion delay, little skew). This tree knows nothing of placement. `fastpnr -cts` replaces it with a tree built on the placed design; see [20_cts_useful_skew.md](20_cts_useful_skew.md).

## Hold padding (`repairFastHoldPaths`)

This runs only when the design has a single clock, no hard macros, and the IHP fast and slow libraries are available.

1. Time the netlist at the **fast** corner (hold is tightest) and at the **slow** corner (setup is tightest), with the SDC.
2. Candidates: register data pins whose hold fails at fast and whose setup slack at slow is positive.
3. **Batch:** put one `dlygate4sd3_1` in front of each candidate, re-time both corners, and keep the batch if hold improved without breaking setup. A rejected batch is split in two and each half is tried, so one setup-limited endpoint cannot veto the rest.
4. Repeat for up to 8 rounds.

Designs with several clock edges or SRAMs skip this step, with a note. Hold is then repaired after placement, in fastpnr ([16_hold_repair.md](16_hold_repair.md)).

## Reading and writing netlists

- **`cell_netlist.cpp`** reads any flat structural Verilog netlist (ours, Yosys's, OpenLane's):
  - a small tokenizer, then module headers in ANSI or classic form
  - instances with named pins, bus pins connected by concatenations (aligned at the LSB), and sized or unsized constants
  - `assign` aliases are merged with union-find. The representative name prefers constants, then input ports, then output ports, then anything else.
  
  It writes the same form back, escaping hierarchical names (`\u_core.acc [3]`).
- **Cell netlist → gate forest** (`cellNetlistToForest`), for the equivalence checks: every cell output becomes its Liberty `function`, parsed with the precedence `!` > `^` > `&` (and juxtaposition) > `|`.
  - Flip-flop outputs are free inputs, and each one's next state comes from the Liberty `ff` group's `next_state`.
  - Macros and kept cells are cut at their pins.
- **`verilog_writer.cpp`** writes the NAND/INV netlist: one wire per gate named after its id, registers as `always` blocks grouped by clock and reset, macros with concatenated bus pins.
