# 13. Quick timing inside FastASIC (`--sta`, RC and unit models)

Files: `src/sta.cpp`, `src/cell_library.cpp`. Option: `FastASIC --sta [--delay-model rc|unit|nldm]`.

A fast estimate of the critical path, for comparing synthesis choices without leaving FastASIC. `--delay-model nldm` instead maps onto real cells and runs the full timer of [14_static_timing.md](14_static_timing.md). This page is about the two simple models.

## The delay models

| Model | Delay of a gate |
|---|---|
| `unit` | every gate = 1. The result is the logic depth. |
| `rc` (default) | `t = R·C_par + R·C_load`: an intrinsic delay plus an effective drive resistance times the load |

**Where R and C come from.** The NAND2 + INV netlist is timed as if each gate were `nand2_1` or `inv_1`. The constants for each corner (`cell_library.cpp`) were fitted from the IHP Liberty tables by `tools/fit_rc_from_liberty.py`:
1. Take each arc's delay row at the sharpest input slew (19 ps).
2. Fit a straight line, delay = intrinsic + R_eff × C_load.
3. The slope is R_eff (kΩ) and the intercept is R·C_par (ps), since kΩ × fF = ps.

Rise and fall get separate fits, and so does each corner (typ, fast, slow), including its input capacitance.

**Load:** the sum of the input capacitances of every pin the net drives, plus the external load of any output port it reaches (6 fF by default, from the PDK's LibreLane config). Wire capacitance is not modelled here.

## Method: two passes

1. **Forward (arrival):** in topological order, for rise and fall separately. Both cells invert (negative unate), so a rising output comes from a falling input:

   ```
   arr_rise(out) = max over inputs (arr_fall(in)) + delay_rise(gate, load)
   ```

   Inputs switch at their input delay. Constants never switch and start no path.
2. **Backward (required):** from each output's required time (clock period − output delay), in reverse topological order:

   ```
   req(in) = min over gates read (req(out) − delay)
   ```

3. **Slack** = required − arrival at every net. The worst output is the critical path. It is traced back along the fanins that set each arrival.

The report lists every output with its slack, the critical path gate by gate, and the minimum clock period.

## When to use which

- `rc` and `unit`: comparing adder styles or mapping modes in milliseconds.
- `nldm` (or `lsta` on the output netlist): numbers to trust, with real cells, slews and clocks.
