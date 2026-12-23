# 18. LEF, DEF and the floorplan: die, rows, tracks, pins, macros, power grid

Files: `src/lef.cpp`, `src/def.cpp`, `src/floorplan.cpp`. Program: `fastpnr`. Step-by-step usage: `src/README_physical.md`.

## LEF reader (`lef.cpp`)

LEF is the physical view of the technology and its cells:
- **tech LEF:** routing and cut layers (direction, pitch, width, spacing tables, R and C, antenna rules) and vias
- **cell LEF:** each cell's outline, pin shapes and obstructions

**Method:** a statement reader (a word stream up to each `;`). Groups (`LAYER`, `VIA`, `MACRO`, `PIN`, `PORT`, `OBS`) are skipped to their matching `END name`, and the parts needed are interpreted:
- **Spacing:** `SPACINGTABLE PARALLELRUNLENGTH` becomes spacing[width row][run-length column]. Qualified spacings (end-of-line, adjacent cuts) are kept for the detailed router.
- **Antenna rules:** `ANTENNAAREARATIO`, `ANTENNACUMAREARATIO`, and the diffusion tables as piecewise-linear points.
- **Shapes:** `RECT` and `POLYGON` (stored as its bounding box). Shapes are stored relative to the cell's lower-left corner, after removing `ORIGIN`.
- **Cut layers without a `WIDTH`** (IHP's Via1–Via3) take the cut size of their first via definition.
- All coordinates are integer DBU (1000 per µm for IHP), so geometry is exact.

A cell's pins can also become a pin-only "library", so fastpnr can read netlists without Liberty.

## DEF writer (`def.cpp`)

It writes DEF, the design's physical state, readable by OpenROAD, KLayout and Magic:
- die area, rows, tracks
- components (cells and macros with position and orientation)
- pins
- the power grid as special nets (wires and vias)
- signal nets, with every routed wire and via under `+ ROUTED`

Names are escaped (`/` is the hierarchy divider in DEF). Wires drawn wider than the layer's default get a non-default rule listing every routing layer, because OpenROAD's reader requires that. It also writes a **LEF abstract** of the whole design (a Tiny Tapeout tile's `.lef`):
- the size
- every pin, with its antenna gate or diffusion area
- each supply strap as a port
- obstructions: exact shapes on the pin and strap layers, and the bounding box of all metal below

## Floorplan (`floorplan.cpp`)

```
tie cells ──► core size ──► macros ──► rows ──► tracks ──► I/O pins ──► power grid ──► (after placement) fillers
```

1. **Tie cells.** Each pin tied to a constant gets its own `tielo`/`tiehi` cell, as OpenROAD's `insert_tiecells` does, because DEF has no constants.
2. **Core size:** cell area / utilization (default 0.5), plus each macro with its halo. The result is snapped to the 0.48 µm site and whole 3.78 µm rows. The origin is on the Metal1 track grid, so rows line up with tracks. It is never smaller than the I/O pins need. A Tiny Tapeout template gives the die, rows, tracks and pins instead.
3. **Rows** alternate N and FS, so neighbouring rows share a power rail, and are cut around the macro halos.
4. **Tracks:** from LibreLane's `tracks.info` (Metal1/Metal3 0.42 µm, Metal2/Metal4 0.48 µm), or the LEF pitch.
5. **I/O pins** (no template): inputs on the left and bottom edges, outputs on the right and top. Each group is split over its two edges in proportion to their room, spread evenly, on every other track when there is space, and kept off the corners.

### Macro placement on a tile: a search over packed rows

A Tiny Tapeout tile has all its I/O pins on the top edge. IHP SRAMs have their signal pins on the bottom edge and their supplies on vertical Metal4 columns, so they are never rotated:
- on the **bottom edge**, a macro is turned over (FS, or S when also mirrored), with its pins facing up into the core
- on the **top edge**, it is upright (N or FN), with its pins facing down, and kept clear of the I/O pins

Legal placements obey these rules:
- macros sit side by side, two halos apart
- a bottom macro and a top macro whose pins face each other are at least a "pin band" of rows apart
- every macro is on the site grid

**The search** (`planTemplateMacros`):
1. **Global placement without the macros:** place the standard cells alone ([19](19_placement.md), global only). This shows where each macro's logic wants to be.
2. **Candidate layouts.** The macros stay **packed** as a row from one end of the bottom edge, with any overflow on the top edge. A compact row leaves the logic compact; free positions would spread it out. The variables are:
   - which macro takes which slot: every order for up to 6 macros, otherwise pairwise swaps from netlist order
   - which end the row starts from
   - each macro's x-mirror (N/FN, FS/S)
3. **Fast estimate** for each layout:
   - the half-perimeter wirelength of the macros' nets: the macro pins plus the bounding box of their other pins as placed
   - plus a displacement cost: the cells global placement put where a macro now sits must move to its free side. This is computed with prefix sums over the cells sorted by x, weighted by their nets.
4. **Real check.** The best few distinct layouts (identical macros make many orders the same) are each placed for real (global placement), along with the netlist order. The one with the lowest wirelength wins, so the choice is never worse than netlist order.

`-macro-place FILE` saves the result and reuses it on later runs.

### Power grid (PDN)

- **Rails:** Metal1 rails along every row boundary, VSS and VDD alternating (boundary k is VSS when even).
- **Straps:** vertical straps (Metal4), VDD and VSS interleaved in pairs, centred on tracks, at a fixed pitch. Spacing uses the widest entry of the spacing table.
- **Top straps:** horizontal straps on the top layer (TopMetal1), except on a Tiny Tapeout tile, where Metal4 is the top of the grid and the chip's TopMetal1 is not ours to use.
- **Vias** wherever the same net crosses: stacks of single-cut vias with cut arrays sized to the overlap under the enclosure rules (as OpenROAD's pdngen writes them). The stack is narrower than the strap, so the tracks under it stay usable.
- **Macros on a tile:** straps run over each SRAM, centred on the macro's own power columns. A strap lying on a column is the connection (as in Ken Pettit's Tiny Tapeout SRAM walkthrough). A column qualifies when it is one supply net, at least a strap wide, and covers the macro's height except for short gaps. The regular straps keep clear of the macros.
- **Repair passes:** a rail that no strap reaches gets its own strap, so no part of the grid floats.

### Fillers and decap (after placement)

Every gap in every row is filled with filler cells, widest first (`fill_8`, `fill_4`, `fill_2`, `fill_1`), so wells and implants stay continuous. This is a greedy cover of each gap, which is optimal for widths that are powers of two. With `-decap`, `decap_8`/`decap_4` go in first.

### Self-check

`checkFloorplan` verifies:
- rows inside the core, on the site grid, and clear of macros
- every pin on a track, inside the die, with its own spot
- macros not overlapping
- no constant connections left

## Free-spot search (shared with repairs)

Cells added after placement (delay cells, antenna diodes, useful-skew pads) need a spot. The row gaps are indexed once. A request takes the nearest gap wide enough, searching the same row first, then rows above and below, out to a few rows. The gap is then marked used.
