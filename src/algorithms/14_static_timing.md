# 14. Static timing analysis: the NLDM timer (lsta)

Files: `src/timer.cpp`, `src/lsta_main.cpp`. Used by `lsta`, `FastASIC --sta --delay-model nldm`, and inside `fastpnr` for everything timing-driven.

**Problem:** for every register-to-register, input-to-register and register-to-output path, find the latest and earliest arrival of the data. Compare them with the clock, and report setup and hold slack, the worst paths and the fastest usable clock. The delay model is NLDM: Liberty tables indexed by input slew and output load, the model OpenSTA uses for libraries without CCS data. lsta is checked against OpenSTA golden values in the tests.

## 1. The timing graph

- **Nodes:** every port, and every pin of every instance. Each node has two **timing indices**, one for a rising and one for a falling transition.
- **Net arcs:** from the net's driver pin to each load pin. Each has a wire delay: 0 before routing, or the Elmore delay from SPEF after it (see [17_extraction_spef.md](17_extraction_spef.md)).
- **Cell arcs** from the Liberty timing groups:

  | Liberty `timing_type` | Becomes |
  |---|---|
  | `combinational` | a delay arc input → output, with its `timing_sense` (positive, negative, non-unate) |
  | `rising_edge` / `falling_edge` | a launch arc clock pin → Q, used only for the matching clock edge |
  | `setup_*`, `hold_*`, `recovery_*`, `removal_*` | **check** arcs, stored by data pin |
  | `clear` / `preset` | ignored as data paths, as in OpenSTA (`sta_preset_clear_arcs_enabled = 0`): resets are timed by their recovery/removal checks |

- **Order:** a topological order over net and cell arcs (Kahn's algorithm). Registers break every cycle, because their D → Q has no combinational arc.

## 2. Loads

The load of a net is:
- the input capacitances of every pin it drives: the max of the Liberty capacitance range for late analysis, the min for early, separately for rise and fall
- `set_load` on output ports
- the extracted wire capacitance from SPEF, when there is one

## 3. Clocks

- **The clock network:** found by walking forward from the SDC clock source ports through combinational cells (buffers, inverters) to register clock pins. An inverter on the way swaps which edge is seen downstream; the timer tracks this per node.
- **Ideal clock:** every clock pin sees the clock edge plus the SDC latency, with the SDC clock transition as its slew.
- **Propagated clock** (`set_propagated_clock`): the clock is timed through the real tree like data, so each register gets its own arrival. The difference is the **skew**.

## 4. Propagation (forward)

```
for node n in topological order:
    if n is a load pin:   arr(n) = arr(driver) + wire_delay;  slew(n) = combine(slew(driver), wire)
    if n is an output pin:
        for each arc a → n, each input edge, each output edge allowed by the arc's sense:
            d  = table_delay(a, slew(input), load(n))       # NLDM bilinear lookup
            s  = table_slew (a, slew(input), load(n))
            late:  arr_max(n) = max(arr_max(n), arr_max(input) + d·derate_late),  slew_max = max(...)
            early: arr_min(n) = min(arr_min(n), arr_min(input) + d·derate_early), slew_min = min(...)
            remember the predecessor that set each arrival (for path reports)
```

- **Slew over a wire** degrades as `√(slew² + (k·wire_delay)²)`, where k is the library's single-pole factor for its thresholds. Slews are converted when the driver and the load are from different libraries ([09_liberty.md](09_liberty.md)).
- **Inputs** start at their SDC input delay plus the delay and slew of the SDC driving cell, looked up in that cell's tables at the port's load. An input with no input delay is unconstrained and starts no path (as in OpenSTA).
- **Derates** (`set_timing_derate -early/-late`) scale cell delays, net delays and checks, separately for clock and data paths.

## 5. Checks (endpoints)

For each check arc (clock pin c → data pin d) and each data edge:

**Setup** (late data against the next capture edge):

```
capture  = arr_min(c) − ideal_edge + setupEdge(edge, launch edge)
required = capture − setup_time(slew_d, slew_c) − uncertainty_setup + CRPR
slack    = required − arr_max(d)
```

**Hold** (early data against the same edge):

```
required = arr_max(c) − ideal_edge + holdEdge(edge, launch edge) + hold_time + uncertainty_hold − CRPR
slack    = arr_min(d) − required
```

- **Edge choice:** `setupEdge` is the first capture edge after the launch edge; `holdEdge` is the last one at or before it. So a rising-to-falling path gets half a cycle, as it should.
- **CRPR (clock reconvergence pessimism removal):** launch and capture clock paths share the tree down to the point where they split. A shared buffer cannot be both late (for launch) and early (for capture), so its late − early difference is credited back. The common point is found by intersecting the two predecessor chains.
- **Output ports:** their output delay is a check against the clock edge.
- **Latches with a logic enable** (a configuration latch loaded by a register): D is checked against the enable's own falling-edge arrival, both launched by the same clock edge. This is a data-to-data check.
- **Recovery and removal:** the reset pins' checks, timed like setup and hold.

## 6. Results

- **WNS / TNS:** the worst slack per endpoint pin (over its edges and check kinds), then the minimum and the sum of the negative ones, for setup and hold separately.
- **Minimum period:** for each setup path with launch-to-capture window W and slack s, the clock could shrink to `period × (1 − s/W)`. The largest such value over all paths gives Fmax.
- **Paths:** the worst N per check, traced back through the predecessors to the launching clock pin, in OpenSTA's report format.
- **Per-net worst slack** (an internal option): each setup endpoint's worst path is walked back, and every net on it gets the worst slack seen. A walk stops where a node already has an equal or worse slack, so the whole pass is about linear. fastpnr uses this to weight nets in placement and routing.
- **Leakage:** the sum of the cells' `cell_leakage_power`.

## 7. Timing exceptions

`set_false_path`, `set_multicycle_path` and `set_disable_timing` change which paths count. See [15_constraints_exceptions.md](15_constraints_exceptions.md).

## Complexity

Each pass is linear in pins + arcs, fast enough for fastpnr to call it dozens of times per run.
