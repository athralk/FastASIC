# 9. The cell library: Liberty reader and table lookup

File: `src/liberty.cpp`, `include/liberty.hpp`.

Liberty (`.lib`) is the foundry's description of every cell: function, pin capacitance, area, leakage, and timing as lookup tables. FastASIC reads it for mapping (functions, area, delay), for timing (everything), and to learn the pins of SRAMs and of standard cells written in the RTL.

## Parsing

Liberty has three kinds of statement:

```
group_name (args) { ... }         cell (sg13cmos5l_nand2_1) { ... }
simple_attribute : value ;        area : 7.2576 ;
complex_attribute (args) ;        index_1 ("0.019, 0.05, 0.1") ;
```

**Method:**
1. A small recursive reader builds a generic tree of groups and attributes. It handles quoted strings, line continuations, unquoted values that run to the `;`, and libraries that leave out the `;` at the end of a line.
2. A second pass interprets the parts it needs:
   - `library` units: time, capacitance and leakage units, converted so that time is in ps and capacitance in fF everywhere
   - `lu_table_template`: which axis is input transition, output load, constrained or related transition
   - `cell`: area, `cell_leakage_power`, the `ff` / `latch` / `memory` groups (marking sequential cells, latches and macros), and `next_state`
   - `pin` and `bus`: direction, capacitance (rise and fall, and `*_capacitance_range` min and max), `function`, `max_capacitance`, `max_transition`, `clock`
   - `timing` groups: `related_pin`, `timing_type` (combinational, rising/falling edge, setup/hold/recovery/removal rising/falling, clear, preset), `timing_sense`, and the tables `cell_rise`, `cell_fall`, `rise_transition`, `fall_transition`, `rise_constraint`, `fall_constraint`
   - slew thresholds and derate, for converting slews between libraries
3. `bus(A_ADDR)` with a `bus_type` becomes one pin per bit (`A_ADDR[0]` …), most significant first, with the bus's attributes as defaults that per-bit `pin` groups may override.

The 1.7 MB sg13cmos5l library loads in about 20 ms.

## NLDM table lookup

A delay or slew table is a grid of values at (index_1[i], index_2[j]). For example, delay at (input slew, output load). The lookup works like OpenSTA's:
1. **Locate:** find the segment `[axis[i], axis[i+1]]` holding x by binary search, clamped to the end segments, and the fraction `t = (x − axis[i]) / (axis[i+1] − axis[i])`.
2. **Bilinear interpolation** between the four corners:

   ```
   v = (1−t)(1−u)·v[i][j] + t(1−u)·v[i+1][j] + (1−t)u·v[i][j+1] + t·u·v[i+1][j+1]
   ```

3. **Outside the table** t (or u) is below 0 or above 1. The same formula then extrapolates linearly along the end segment, as OpenSTA does, instead of clamping to the edge value.

One-dimensional tables use the same lookup with one axis. A scalar table returns its value.

## Slew thresholds between libraries

A library measures slew between two thresholds (for example 20 % and 80 %), and may derate it. When a net connects cells from two libraries (standard cells and SRAMs), the slew is converted by the ratio of their measured fractions, as OpenSTA's `thresholdAdjust` does. Each pin carries its own library's thresholds.
