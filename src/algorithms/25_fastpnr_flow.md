# 25. How fastpnr runs: the order of the physical steps

File: `src/fastpnr_main.cpp`. Every option is in `COMMANDS.md`.

fastpnr is one program from netlist to routed, extracted layout. The order of the steps matters: each one prepares what the next needs. This page is the map; each step has its own page.

```
read LEF (tech, cells, SRAMs) + netlist (+ SDC, three Liberty corners)
 │
 ├─ floorplan: tie cells, die/core or tile template, macro placement search, rows, tracks, pins, PDN   [18]
 ├─ global placement + Abacus legalization + detailed placement                                       [19]
 ├─ timing-driven placement   (only if setup fails at slow with estimated wires)                       [21]
 ├─ setup repair: sizing, load isolation, re-place   (only if setup fails)                             [21]
 ├─ clock tree on the placement + useful skew rounds   (-cts)                                          [20]
 ├─ hold repair before routing: passes of delay cells + re-placement   (-fix-hold)                     [16]
 ├─ fillers (and decap)                                                                                [18]
 ├─ timing-driven routing: net criticality from one more timing run                                    [21]
 ├─ global routing; congestion repair if the overflow is significant                                   [22] [21]
 ├─ detailed routing   (-droute)                                                                       [23]
 ├─ antenna check and repair: hop, diode, partial re-route                                             [24]
 ├─ timing at fast / typ / slow with extracted wires; hold repair after routing + partial re-route     [17] [16]
 └─ outputs: DEF (+ routes), SPEF, final netlist, LEF abstract, guides; summary and checks
```

## Why this order

- **Timing-driven placement before the clock tree:** net weights change where cells go, and the tree must be built where they end up.
- **Setup repair before the clock tree and hold repair:** sizing changes cell widths and loads. Hold repair afterwards must not undo setup, and it checks against the repaired design.
- **The clock tree before hold repair:** with useful skew, the tree fixes much of hold by itself. Only the rest needs delay cells.
- **Hold cells before routing:** they are placed with everything else and routed once, instead of being forced into a finished route.
- **Fillers last before routing:** every re-placement above would invalidate them.
- **Antenna repair after routing,** because violations depend on the real metal. Hold repair after routing re-runs the antenna repair, because a re-route can create new violations.
- **Every re-placement rebuilds the clock tree** with the same pads. The tree always matches the placement.

## Timing inside fastpnr

fastpnr's netlist is bound to cells made from the LEF, which have pins but no timing. To time it:
1. A copy is **re-bound** to a corner's Liberty: pins matched by name, nets unchanged.
2. It is timed with wires estimated from the placement, or extracted after routing.
3. Repairs made on a copy (hold cells, sizing) are **replayed** onto the real netlist: new nets, re-wired pins, and new cells placed in free spots.

The three corners use IHP's `slow_1p08V_125C`, `typ_1p20V_25C` and `fast_1p32V_m40C` libraries. The SRAMs' fast corner is characterised at −55 °C.

## Self-checks and exit codes

- **Placement:** every cell in a row, on the site grid, in the row's orientation, with no overlaps.
- **Routing:** 0 conflicts, every net connected (union-find), every pin reached.
- **Antenna:** no gate left failing.
- **Hold:** met at every corner (with `-fix-hold`).

A failed check prints `Check failed: ...` and sets exit code 1.

## The live log

Every step logs to stderr with a timestamp: placement iterations, each timing-driven and repair round, global routing rounds, detailed routing progress every few seconds, antenna rounds. `FASTPNR_TRACE=1` adds internal debug output.

## Time limit

`-time-limit MIN` bounds the whole run. When it passes, detailed routing stops where it is and antenna repair is skipped, and the layout is still written, with what is left reported. Very large or congested designs therefore always end with a layout.
