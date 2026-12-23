# 15. Constraints (SDC) and timing exceptions

Files: `src/sdc.cpp`, `include/sdc.hpp`, and the exceptions part of `src/timer.cpp`.

## Reading SDC: a small Tcl interpreter

SDC is Tcl. The reader is a small Tcl subset:
- **Commands** end at a newline or `;`, unless inside `[...]` or `{...}`. `\` continues a line, and `#` starts a comment at the start of a command.
- **Substitution:** `$name` from `set name value`, and `[command ...]` evaluated recursively, so `[expr $period * 0.2]` works. `expr` is a small recursive-descent arithmetic evaluator.
- **Units:** values are in the Liberty library's units and converted to ps and fF.

| Command | Stored as |
|---|---|
| `create_clock -period P [-waveform] [-name] [get_ports clk]` | clock: period, rise and fall edges, source ports (none: a virtual clock) |
| `set_clock_uncertainty`, `set_clock_transition`, `set_clock_latency`, `set_propagated_clock` | per clock |
| `set_input_delay`, `set_output_delay` (`-max`/`-min`, `-clock`) | per port pattern |
| `set_load`, `set_input_transition`, `set_driving_cell` | per port pattern |
| `set_timing_derate -early/-late [-clock/-data] [-cell_delay/-net_delay/-cell_check]` | a factor table [type][clock or data][rise or fall][early or late] |
| `set_false_path`, `set_multicycle_path`, `set_disable_timing` | exceptions (below) |
| `get_ports`, `all_inputs [-no_clocks]`, `all_outputs`, `all_clocks` | port name patterns |
| `get_pins`, `get_cells`, `get_nets`, `all_registers` | patterns tagged `@pin:`, `@cell:`, `@net:`, and `@registers` |

Object lists are kept as glob patterns (`*`, `?`) and matched against the netlist by the timer. A command it does not know is ignored with a warning, never silently.

## Timing exceptions

**Why:** some paths exist in the netlist but never carry a real transition within one cycle:
- configuration paths that are static while the chip runs
- an eFPGA's routing, which no loaded design uses end to end
- slow handshakes that take several cycles

Timing them would report violations that are not real, and make repair tools waste area on them.

| Command | Meaning |
|---|---|
| `set_false_path [-setup\|-hold] [-from L] [-through L] [-to L]` | paths matching every given list are not timed |
| `set_multicycle_path N [-setup\|-hold] [-from L] [-to L]` | setup captures N periods after launch, and the hold check moves with it; `-hold M` moves the hold check M periods earlier |
| `set_disable_timing L [-from pin -to pin]` | the timing arcs inside cells L are cut, checks included |

**How objects become timing nodes:**

| Object | as `-from` | as `-through` | as `-to` |
|---|---|---|---|
| port | the input port | the port | the output port |
| `get_pins inst/PIN` | that pin | that pin | that pin |
| `get_cells pat` | the cell's output pins | its output pins | its pins that have checks (D, reset) |
| `get_nets pat` | the driver pin | the driver pin | the load pins |
| `all_registers` | every sequential cell, as cells | | |

**Method.** A path-tag STA (tracking every exception through every node) is the general solution, but it costs memory and time on every run. Here each exception is applied in the cheapest form that is still exact:

1. **`set_disable_timing`:** the matched instances' arcs are flagged at graph build time, and propagation and checks skip them.
2. **False path without `-to`:** every node in `-from` or `-through` is **blocked**: after its arrival is computed, it is reset to "not reached" for the analyses named (setup → late arrivals, hold → early). Every path through a blocked node is gone, everywhere. This is exact, because all paths through those nodes are false.
3. **False path with only `-to`:** the endpoint checks are dropped.
4. **False path with `-to` and `-from`/`-through`:** only paths from F (or through T) *to Q* are false; other paths into Q are real. An **extra timing pass** blocks F and T, and its results replace the main pass's results at the endpoints in Q only.
5. **Multicycle without `-from`:** the endpoints' required times shift. Setup gets +(N−1)·period; hold gets +(N−1)·period with `-setup` (the hold edge follows), or −M·period with `-hold M`. Several commands on one endpoint add up, so `N -setup` plus `N−1 -hold` gives the usual pair.
6. **Multicycle with `-from`:** two extra passes.
   - Pass A: F blocked. These are the paths not from F, and they are kept as they are.
   - Pass B: every *other* start point blocked. These are the paths from F only, and their required times are shifted.
   
   The endpoints keep both results, and the worse one counts.

The main pass runs **last**, so path reports trace through its arrays. For endpoints replaced by an extra pass, the report shows the main pass's path.

**Counting what was excluded.** When any exception exists, one reference pass runs without them. Comparing the worst slack per endpoint gives the report line:

```
Timing exceptions: set_disable_timing: 2 cells; 1 false path and 0 multicycle commands.
Excluded: 6 endpoint checks with no timed path left, 0 with more slack
```

**Refused, not guessed:**
- **Several `-through` lists in one command** (through A, then through B) are refused with a warning. Treating them as one set would also exclude paths through A that never pass B, and would hide real violations.
- **`-rise_from`, `-fall_to`** and similar options are refused the same way.
- **An exception that matches nothing** prints a warning.

**Where exceptions apply:**
- every lsta analysis, including `-fix-hold`
- FastASIC `--sdc` (`--sta` and its hold padding)
- `fastpnr -sdc`: timing-driven placement, setup repair, clock tree useful skew, and hold repair

Delay *mapping* does not read the SDC. It optimises depth structurally, and cells written in the RTL cut its paths anyway.
