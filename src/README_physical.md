# Step 5: Physical design (floorplan → placement → routing)

Files: `lef.cpp`, `floorplan.cpp`, `place.cpp`, `cts.cpp`, `groute.cpp`, `droute.cpp`, `antenna.cpp`, `spef.cpp`, `def.cpp`, `fastpnr_main.cpp`, and `include/progress.hpp` for the live log.
Check scripts: `tools/check_def_openroad.sh`, `tools/compare_place_openroad.sh`, `tools/compare_groute_openroad.sh`, `tools/compare_droute_openroad.sh`, `tools/drc_klayout.sh`, `tools/lvs_klayout.sh`, `tools/gds_klayout.sh`, `tools/timing_openroad.sh`. Every option of `fastpnr` and of these scripts is listed in [COMMANDS.md](../COMMANDS.md).

`fastpnr` turns a gate-level cell netlist into a routed layout. **The floorplan, placement, global routing and detailed routing (`-droute`) are done.** The routed designs pass IHP's own DRC and LVS decks, SRAM designs included.

```
cell netlist + LEF ── floorplan ── placement ── clock tree, hold (-cts, -fix-hold) ── fillers ── global routing ── detailed routing ── antenna repair ── routed DEF
                         │ (a tile: macros placed by connectivity)                                       ├── SPEF
                         └─ Tiny Tapeout template                                                          ├── final netlist
                                                                                                           └── LEF abstract
```

**Live log.** While it runs, `fastpnr` writes one timestamped line to stderr for each event. The summary on stdout still comes at the end, and `-q` turns both off. The events are:
- each stage starting and finishing
- each global-routing round, with the overflow left
- the start of detailed routing's first pass, and a line every 3 seconds while a pass is running
- each detailed-routing round, with the conflicts left
- each antenna round, with every failing gate: net, gate, layer, ratio against the limit, and what was tried on that net
- the clock tree and each round of useful skew

The lines come from `include/progress.hpp`. For example:

```
[    5.8 s] detailed routing: first pass done, 7512 conflicts to negotiate away
[    8.0 s] detailed routing: round 1/80, 2950 nets rerouted, 1135 conflicts left
```

If the conflict count stops falling from round to round, the router is stuck on that region.

## The two file formats

- **LEF** (Library Exchange Format) is the PDK's physical catalogue.
  - The *tech LEF* lists the metal layers with their direction, track pitch, width, spacing, resistance and capacitance, and the vias between them.
  - The *cell LEF* gives every cell's outline, the metal shapes of its pins, and the areas the router must avoid (OBS).
- **DEF** (Design Exchange Format) is the blueprint of one design:
  - the die size and placement rows
  - the routing tracks
  - every cell instance with its position
  - the I/O pins and the power grid
  - later, every routed wire (today: placed cells; global routes go to a separate guide file)

OpenROAD, KLayout and Magic all read DEF, so every stage can be checked by another tool.

## LEF reader (`lef.cpp`)

It reads everything later steps need:
- layers: type, direction, pitch, offset, width, spacing tables, minimum area, via enclosure, R and C
- vias, sites, and cell macros: size, class, pins with shapes and USE, obstructions

All coordinates are integers in database units (1 nm for IHP). Cut layers without a `WIDTH` (IHP's Via1–Via3) take their cut size from the via definitions.

`libraryFromLef` builds the cell list straight from the LEF, so `fastpnr` reads netlists without any Liberty file. Bus pins such as `A_ADDR[0..9]` are grouped back into buses.

## Floorplan (`floorplan.cpp`)

1. **Tie cells.** Pins tied to a constant (`1'b0` / `1'b1`) get a `tielo` / `tiehi` cell each, as OpenROAD's `insert_tiecells` does. DEF has no constants.
2. **Size.** The core area is the cell area divided by the utilization (default 50%), plus each macro with its halo. The core is snapped to the 0.48 µm site grid and to whole 3.78 µm rows. Its origin sits on the Metal1 track grid, so the rows line up with the tracks. `-die W H` fixes the size instead.
   For an IHP Tiny Tapeout digital standard-cell tile, pass `-tt-template path/to/tt_block_3x2_pgvdd.def`. The template supplies the die outline, fixed signal pin rectangles and supply names. Both supplies use near-full-height Metal4 ports over the vertical stripes, with via stacks down to the Metal1 row rails. This mode supports standard cells only. For a tile with SRAM macros, use `-tt-def` (see the Tiny Tapeout section below).
3. **Macros (SRAMs).**
   - They are packed left to right from the top of the core, in N orientation, so their pins (on the bottom edge) face the logic.
   - A 20 µm column of rows is always kept beside them, so the power grid can run past the macros.
   - No cells are placed in a 10 µm halo around each macro.
4. **Rows.** They alternate N and FS, so neighbouring rows share a power rail, and are cut around the macro halos.
5. **Tracks.** They come from LibreLane's `tracks.info` for sg13cmos5l, the same as OpenROAD uses: Metal1/Metal3 every 0.42 µm, Metal2/Metal4 every 0.48 µm. Without that file, the LEF pitches are used.
6. **I/O pins.**
   - Inputs go on the left and bottom edges, outputs on the right and top. Left and right pins are on Metal3, top and bottom pins on Metal2.
   - Each pin sits on a routing track, spread evenly, on every other track when there is room.
   - A pin is the minimum metal width, and long enough for the minimum-area rule.
7. **Power grid (PDN).**
   - Metal1 rails, 0.44 µm wide, run along every row boundary. VSS and VDD alternate.
   - Vertical Metal4 straps, 2.2 µm wide, run every 75 µm, cut around the macros.
   - Horizontal TopMetal1 straps, 3.2 µm wide, run every 75 µm, also over the macros.
   - Vias go wherever the same net crosses. The Metal1 → Metal4 stack is written as three single-cut vias, as OpenROAD's pdngen writes it.
   - TopMetal1 drops vias onto the SRAMs' own Metal4 power pins.
   - Cut arrays respect the cut size, spacing and enclosure rules from the tech LEF.
   - Two repair passes make sure no part of the grid floats. A rail that no strap reaches gets its own strap. A strap segment that no top strap crosses (for example under a macro) gets a top strap.
8. **Decap.** `-decap` fills row gaps with `decap_8` / `decap_4` cells first (decoupling capacitance on the supply, as LibreLane's fill step does), then the filler cells close what is left. Decap cells have transistors, so they stay in the LVS schematic. Fill cells don't.
9. **Self-check** (`checkFloorplan`):
   - rows stay inside the core, on the site grid, and clear of macros
   - the cells fit in the rows
   - every pin is inside the die, on a track, and has its own spot
   - macros don't overlap
   - no constant connections are left

## A Tiny Tapeout tile (`-tt-def`)

`fastpnr -tt-def tt_block_<tile>_pgvdd.def` floorplans a Tiny Tapeout project tile for IHP sg13cmos5l. The templates are in Tiny Tapeout's `tt-support-tools` (`tech/ihp-sg13cmos5l/def/`), and the 1x1 and 6x2 ones are copied in `bench/tt/`.

- **Die, rows, tracks and pins** all come from the template. The pins are matched to the netlist's ports by name, so a `tt_um_*` module with the standard ports gets all 43 pins at exactly the template's spots: Metal4, on the top edge. A template pin with no port (or a port with no pin) is an error.
- **Power grid as LibreLane builds it for Tiny Tapeout:**
  - Metal4 VPWR/VGND stripes only, 2.1 µm wide, a pair every 50 µm.
  - The first VPWR stripe is centred 10 µm into the core, and VGND sits 2 µm beside it. On the 6x4 tile that puts VPWR at 11.83–13.93 µm, the same as the LibreLane submission's LEF.
  - TopMetal1 is left alone: it belongs to the chip-level grid.
  - Every stripe is a port of the VPWR / VGND pin.
  - The Metal1 rails join the stripes through via stacks.
  - The stripes join each other through the rails, as in LibreLane's tile.
  - `-no-top-straps`, `-pdn-names P G` and the strap options give the same grid outside Tiny Tapeout.
- **Decap** is on.
- **SRAM macros** (any of IHP's `RM_IHPSG13_*`, inferred from a registered read or instantiated) are supported; see below.
- `-lef-out FILE` writes the tile's LEF abstract:
  - its size
  - every signal pin with its antenna gate or diffusion area
  - VPWR / VGND with every stripe as a port
  - obstructions: the exact shapes on Metal4 (the pin and stripe layer), and the bounding box of all metal on Metal1–Metal3, as Magic's pin-only abstract does
- `-netlist-out FILE` writes the final netlist (tie cells and antenna diodes included) for gate-level simulation.

**Results:**
- **Counter, 1x1 tile:** 214 cells, routed in 0.3 s with 0 conflicts. IHP's KLayout DRC deck finds 0 violations (metal density aside) and the LVS deck matches. The final netlist co-simulates against the RTL.
- **The Hardcaml 10BASE-T Ethernet design, 6x4 tile** (1289 × 711 µm, the size of its LibreLane submission):
  - 27,805 cells, 4,510 flip-flops, 53% of the rows
  - placed and routed with 0 conflicts and 0 opens in 12 min 45 s on one thread, 1.2 GB
  - 4,030 min-area fixes are still left undone

### SRAM macros on a tile

A tile has no TopMetal1, so a macro's power can only come from the Metal4 stripes. The approach is the one in Ken Pettit's walkthrough of an IHP SRAM on a CMOS5L tile:

- **Placement:** see [Where the macros go](#where-the-macros-go) below. The rows are cut around each macro and its 10 µm halo.
- **Power:**
  - Every IHP SRAM brings its supplies out as vertical Metal4 columns, 2.81 µm wide (4.42 µm on some 2-port macros): `VDD!` and `VSS!` alternating 5.62 µm apart, with `VDDARRAY!` on the `VDD!` columns above the periphery.
  - The regular stripes keep clear of the macros. Over each macro, full-height VPWR/VGND stripe pairs are centred on pairs of its own `VDD!` and `VSS!` columns, at least 25 µm apart. A stripe lying on a column is the connection.
  - The columns are read from each macro's LEF, so every macro of the family is handled the same way.
  - A column qualifies when it carries one net, is at least a stripe wide, and covers the macro's height except for short gaps. The ~6.6 µm gap between `VDD!` and `VDDARRAY!` has no metal in the macro's GDS.
  - Any supply pin still unfed gets a stripe pair of its own, or a note.
  - A stripe runs the full tile height unless it would cross another macro with no column of its own net under it. There it stops, so it can never short to that macro. This happens only when a top-edge macro and a bottom-edge macro overlap in x without their columns lining up (for example, the 3x4 test below: 28 of 52 stripes stop at a macro). The rails keep the grid one net. The power-pin rule (every stripe within 10 µm of the top and bottom edges) is not checked by Tiny Tapeout's precheck for this PDK, and LibreLane builds the submitted GDS from its own power grid.
- **Pin escapes:** each SRAM pin gets a Metal2 stub up from the pin, a Via2 on a Metal3 row just above the macro, and a Metal3 patch to a grid node.
  - The patch reaches out to the nearest node whose Metal4 node above is free. Under a power stripe, or next to the macro's Metal4 obstructions, the node right at the stub has no way out but its own Metal3 row, which neighbouring escapes can close.
  - Global routing puts a macro pin in the gcell just outside the macro, where the escape lands. The gcell inside the macro may have no free track at all at the boundary next to the macro edge.
- **Antenna diodes** for a macro's input pins go in the rows nearest the pin, above the halo.

**Supported macros:** all 30 of IHP's `sg13cmos5l_sram` macros share this layout: 20 one-port, from 64×16 up to 8192×32, and 10 two-port, up to 1024×32. Checked so far:

| Macro | Size (µm) | Where |
|---|---|---|
| `RM_IHPSG13_1P_256x8_c3_bm_bist` | 236.8 × 74.1 | `bench/tt/tt_um_fastasic_sram.v`, 6x2 tile |
| `RM_IHPSG13_1P_256x16_c2_bm_bist` | 236.8 × 118.8 | same |
| `RM_IHPSG13_1P_512x32_c2_bm_bist` | 416.6 × 191.3 | same |
| `RM_IHPSG13_1P_256x32_c2_bm_bist` | 416.6 × 118.8 | the Hardcaml Ethernet design, 8x4 tile |

For each one, a check of every stripe over the macro against the macro's real GDS Metal4 found:
- each stripe touches only supply columns of its own net
- each of `VDD!`, `VDDARRAY!` and `VSS!` is fed

LVS treats the SRAMs as black boxes, so it cannot see this.

#### Where the macros go

Every IHP SRAM has its signal pins on its bottom edge and its supplies on vertical Metal4 columns, so a macro is never rotated by 90°. It sits in one of two places:
- **On the bottom edge of the core, turned over** (FS, or S if it is also mirrored in x), so that its pins face up into the cells.
- **On the top edge, upright** (N, or FN), so that its pins face down. It must stay clear of the Tiny Tapeout I/O pins, whose x span (plus 20 µm on each side) is kept free.

The rules for any two macros:
- They are either side by side with both halos between them, or on opposite edges.
- If they are on opposite edges and overlap in x, their pins face each other across at least 100 µm of rows (`FloorplanOptions::macro_pin_band`). Earlier tries showed that a narrower gap traps the pins of the lower macro: with 40 µm, global routing stalled at 3,140 overflow.

**Netlist order** (`-macros-in-order`, and the fallback):
- The macros go side by side along the bottom edge, from the left, in netlist order.
- Macros that do not fit there go on the top edge, in the bottom row's slots taken from the right, so their power columns line up with the macros below.
- If no slot is wide enough, the macro goes at the first legal position along the top edge from the right end.

**By connectivity** (the default):
1. The standard cells are placed once without the macros (global placement only).
2. `planTemplateMacros` (`floorplan.cpp`) scores packed layouts. It tries every order of the macros for up to 6 of them (pairwise swaps above that), packing from the left or the right end, with each macro's x mirror chosen separately. The score is the wire length of the macros' nets, with each pin at its real position, plus the cells a macro would push aside.
3. Its 3 best distinct layouts, and the netlist-order layout, each get a real global placement. The one with the shortest wire wins.

This costs a few seconds: on a 15,000-cell 8x4 design, each global placement takes about 1 s. The chosen layout appears in the summary as `Macro` lines, with the instance, macro, lower-left corner in µm and orientation, ready to copy into LibreLane's `MACROS` config.

**What it found so far:** on the three test designs, netlist order was already the best. The planner's score cannot see how crowded the cells near the I/O pins get, and the real placements rated its 3 picks 0.7–50% worse:
- On 6x2, putting the 512x32 SRAM under the I/O pins shortens the macro nets but squeezes the logic that talks to the pins.
- On the five-SRAM 8x4 design (all 256x32), the order makes little difference.

A layout where netlist order is clearly bad (a macro wired to the I/O listed last, say) is where connectivity will pay. A better score, one that models how crowded the region near the pins gets, is the next step.

**Still an error:** a macro too tall for the tile, or macros that fit neither edge.

**Results:**
- **Three SRAMs, 6x2 tile:** 661 cells. Routed in 10 s with 0 conflicts, 0 opens and 0 antenna violations left (16 diodes, 1 re-route).
  - IHP's DRC deck: 0 violations.
  - LVS: match, with all 360 SRAM pins probed, 0 opens and 0 shorts.
  - The final netlist co-simulates against the RTL with IHP's SRAM models.
- **Three SRAMs, 3x4 tile** (too narrow for one row): the 256x8 and 256x16 on the bottom edge, and the 512x32 on the top edge, right of the I/O pins and about 380 µm above them. Routed in 15 s with 0 conflicts and 0 opens. Antenna repair leaves 1 violation after 5 rounds, and 2 gates have no room for a diode.
- **The Hardcaml Ethernet design with its frame buffer in one 256×32 SRAM, 8x4 tile:** 5,039 cells, down from 27,805 with flip-flop memories.
  - Placed and routed in 22 s, down from 60 min, with 0 conflicts, 0 opens and 0 antenna violations left.
  - Setup passes at all three corners: Fmax about 85 MHz at the slow corner, against the 60 MHz clock.

## Reusing a macro placement (`-macro-place FILE`)

Choosing macro positions by connectivity tries several candidates with a global placement each. That takes several seconds on a large tile, and a small netlist change can pick a different candidate, which moves everything else too.

With `-macro-place FILE`:
- **If FILE names exactly this netlist's macros** (the same instances and cells), they go where it says and no candidates are tried.
- **Otherwise** (no file yet, a macro missing, a different cell), the placement is chosen as usual and written to FILE, with a note saying why.

Pass the same file on every run, and runs on a netlist that only gained buffers, delay cells or diodes keep their macros in place. The result is repeatable: on the 6x2 tile, two runs with the same file give byte-identical DEFs.

The file uses the same `Macro <instance> <cell> at (x, y) <orient>` lines as fastpnr's summary, so `grep '^Macro' pnr.out > macros.place` also makes one.

## Antenna check and diodes (`antenna.cpp`)

While the chip is made, layer by layer, a wire connected to a gate but not yet to any diffusion collects charge from the plasma etch. Too much metal per unit of gate area breaks the gate oxide.

**The rules** come from the tech LEF:
- Each metal layer allows 200 times the gate area, summed over the layers so far (`ANTENNACUMAREARATIO`).
- Each via layer allows 20 times the gate area on its own (`ANTENNAAREARATIO`).
- Once a driver's diffusion is connected, the `...DIFFAREARATIO` tables allow much more.

**The check** follows OpenROAD's model. For each routing layer L, from the bottom up:
- The gate's piece of its net is the metal connected to it through layers up to L only. That is what exists while L is being etched.
- The ratio on L is that piece's area on L, divided by the gate area of all the gates in the piece.
- The cumulative ratio adds the ratios of the layers below.

The gate and diffusion areas come from the cell LEF.

**The repair** runs after detailed routing, unless `-no-antenna` is given. It is incremental: only the failing nets are routed again, and every other net keeps its wires. Each round:
1. **Layer hop.** A net failing for the first time, on a layer below the top routing layer, is re-routed. Within 2 gcells of the failing gate, its wires on the failing layer and below cost `FASTPNR_HOP_COST` times more (default 4). The net climbs to a higher layer right at the gate, so the piece of metal the gate sees during etching stays short. Away from the gate it routes as usual: lower-layer metal there is not connected to the gate until the higher layer is made, and by then the driver drains the charge.
2. **Diode.** A net that was already hopped and still fails, or that fails on the top layer, gets an `sg13cmos5l_antennanp` diode next to the gate, in the nearest free gap of its own row or a nearby one. The diode is connected to the gate's net, and the fillers are redone.
3. **Partial re-route.** Detailed routing runs again with the earlier routing kept (`DrouteOptions::keep`). Only the failing nets are searched, plus any net whose kept route now crosses a new diode's pin. Negotiation then clears any conflicts as usual, and global routing is not run again.
4. The antenna check after a partial re-route covers only the nets that re-route changed. Untouched nets cannot have changed.
5. The rounds repeat until no gate fails, up to 7 times. They stop early if two rounds in a row make no progress.

On the 6x2 three-SRAM tile, 14 violations are fixed in 2 partial re-routes (10 hops, 8 diodes) in 2.8 s. Before, this took 2 full re-routes and 20 diodes. With limits scaled to 0.3, 60 violations are fixed in 3.3 s.

**Why the hop is local.** A first version made a failing net's lower layers more expensive along its whole length. Each such net then took about 100 times longer to route than a normal net on a dense tile. It also crowded the top layer, which set off long negotiations. Making the cost apply only near the gate fixed both. Tuned on the 6x2 tile:

| hop cost | radius (gcells) | 14 violations | 60 violations (limits x0.3) |
|---|---|---|---|
| 2, whole net | — | 6 diodes, 4.2 s | 41 diodes, 9.9 s |
| 2 | 1 | 12 diodes, 2.6 s | 49 diodes, 3.5 s |
| 4 | 1 | 9 diodes, 3.5 s | 41 diodes, 5.2 s |
| 4 (default) | 2 (default) | 8 diodes, 3.4 s | 39 diodes, 3.3 s |

`FASTPNR_HOP_COST=0` turns the hop off, so it is diodes only. `FASTPNR_HOP_RADIUS` sets the radius in gcells.

`FASTPNR_ANTENNA_SCALE` scales every limit down, to exercise the repair. At 0.2, the counter tile gets 6 diodes, one partial re-route, and 0 violations left.

## Placement (`place.cpp`)

**1. Global placement (SimPL style).** Two placements are kept, and each iteration brings them closer together:
- **Lower bound.** This placement minimises the total squared wire length.
  - Each net uses the bound-to-bound model: every pin connects to the net's two outermost pins, with weights that make the squared length behave like the real half-perimeter.
  - It is a large sparse linear system, solved by conjugate gradient without ever building the matrix (an edge list), warm-started from the last solution.
- **Upper bound.** The same cells spread out so that no region holds more cell area than 60% of its free row area.
  - Each overfilled region grows until it has room.
  - Its cells are then split recursively in proportion to the capacity on each side of a cut, alternating x and y. This is SimPL's look-ahead legalization.
- **Anchors.** Every cell is pulled towards its spread position. The pull grows by 1.3× each iteration, and the loop stops when the two bounds are within 8% of each other, usually after about 25 iterations.
- **Large nets.** Nets with more than 100 pins (clocks, resets) are left out. They would pull everything together.

**2. Legalization (Abacus).**
- Cells are taken from left to right.
- Each one tries the rows near its position, nearest first. In each row it joins the end of the row's clusters of touching cells.
- A cluster sits at the average of its cells' wanted positions, snapped to the site grid, and clusters that collide merge.
- The row with the smallest movement wins.

**3. Detailed placement**, repeated up to 6 times:
- **Optimal region.** Each cell moves into a free gap at the median of its nets' bounding boxes, or swaps with a cell of the same width there.
- **Pair swap.** Two touching neighbours swap when that shortens the wires.
- **Row re-spacing.** Each row is re-packed by the Abacus clustering, with every cell aimed at its optimal interval and the order kept. A row's change is kept only when its wire length drops.
- A move is kept only if the real half-perimeter wire length of the cell's nets goes down. Nets with more than 100 pins are not costed: moving one cell barely changes them.

**Self-check** (`checkPlacement`): every cell is inside a row, on the site grid, in the row's orientation, with no overlaps. OpenROAD's `check_placement` also accepts every placement.

## Global routing (`groute.cpp`)

**Grid.** Gcells are 15 Metal3 tracks (6.3 µm), the same as OpenROAD's FastRoute. Signals use Metal2–Metal4.

**Capacity.**
- An edge between two gcells has as many tracks as cross that boundary.
- A track is lost where the power grid or a macro (its obstructions and pins) covers the crossing point, counting the layer's width and spacing.
- 30% of the rest is held back for detailed routing, like `set_global_routing_layer_adjustment 0.3`.
- On mac32 this gives 32,998 / 37,061 / 31,118 tracks on Metal2 / Metal3 / Metal4. FastRoute counts 32,970 / 37,139 / 30,941.

**Routing**, in 2D, with the capacity of each direction's layers summed:
1. **Pattern routing.** Pins are taken in Prim order. Each pin is joined to the nearest point of the net's tree so far, by the cheaper of the two L shapes.
2. **Negotiated rip-up and reroute (PathFinder).**
   - Edge cost = (1 + history) × (1 + present penalty × overflow). The penalty grows by 1.5× per round, and the history grows on every overflowed edge, so persistent hot spots become expensive.
   - Nets crossing an overflowed edge are ripped up and rerouted by A* maze search.
   - The search starts from the whole tree, so a new pin can join it anywhere. That gives Steiner-like trees.
   - The search area starts small (around the pin and its nearest tree point) and widens only if needed, which keeps nets with 2,000 pins fast.
3. **Layer assignment.**
   - Straight runs go onto a layer of their direction, choosing the least used one that has room.
   - A run that would overflow on every layer is split, and each edge chooses its own layer.
   - Vias are counted at every node, from its lowest layer (including the pin's) to its highest.

**Output:** route guides in OpenROAD's format (`-guide FILE`), ready for a detailed router.

## Detailed routing (`droute.cpp`, `-droute`)

**Correct by construction.** Instead of creating violations and repairing them, the router only builds legal metal:
- **The grid.** Nodes sit where the Metal2/Metal4 tracks (every 0.48 µm) cross the Metal1/Metal3 tracks (every 0.42 µm). Wires run only along tracks, at minimum width, in each layer's direction. The track pitches already give side-by-side spacing.
- **Vias.** Only the PDK's single-cut vias whose pads lie along each layer's direction are used: Via1_XY or Via1_YY, Via2_YX and Via3_XY. So pads on neighbouring tracks never touch.
- **End-of-line spacing.** Two different nets never use neighbouring nodes of the same track. This one rule covers spacing at wire ends and between via pads.
- **Obstacles.** The power grid and macros block every node whose wire or pad would come too close, using the widest-wire spacing.
- **Pins.** Metal around an I/O or macro pin is reserved for that pin's net.

**Standard-cell pin access**, computed once per cell master and orientation (84 masters × 2):
1. **On-grid points** whose Via1 pad lies inside the pin.
2. **If none: off-grid.** A via with its pad inside the pin, placed between two grid rows and/or up to 0.06 µm beside a Metal2 track. That is the most that still keeps spacing to the neighbouring tracks. A Metal2 patch covering the via pad and the node joins it to the track.
   - The node on the other side of the via, which the pad reaches towards, is reserved. Where an obstacle already blocks that node, the real distance from the pad to the obstacle is checked instead.
   - Where another pin reserved the same node, it becomes a *soft* claim that negotiation resolves. A reserved node is never metal, so its neighbours stay free.
3. **Last resort:** a pad that overlaps the pin. It must keep Metal1 spacing from all other shapes, and must not leave a notch against other parts of the same pin.
4. **Compatible set.** The pins of a cell get access points at least a pad height plus spacing apart on any one Metal2 track. Pins with the fewest options choose first (TritonRoute calls this a pin-access pattern).

**SRAM pin escapes.** IHP's SRAM pins are 0.26 µm Metal2 squares on the macro's bottom edge, as little as 0.51 µm apart. That doesn't fit the 0.48 µm tracks, so no on-track wire can reach them legally. Each pin gets an escape instead:
- a Metal2 stub straight down from the pin centre, off-track (stubs 0.51 µm apart keep 0.31 µm spacing)
- a Via2 on a Metal3 row below the macro
- a Metal3 patch along the row to the nearest node, which becomes the pin's terminal

Neighbouring pins take different rows ("levels"), assigned left to right so that no two nets' Metal3 comes within spacing. Metal2 nodes near a stub are blocked for every net.

**Routing.**
- A* search on the 3D grid, from the whole tree of the net built so far, cheap inside the global-route guides and three times as expensive outside them.
- The estimate is weighted ×1.2. On mac32 that halves the search time (17.5 s → 8.4 s) for 0.2% more wire.
- Conflicts are resolved by negotiation (PathFinder): history and present-congestion costs on nodes, ripping up only the conflicting nets.
- **When negotiation stalls for 3 rounds**, every net within 3 nodes of a conflict is ripped up as well, so the neighbours the conflicting nets would have to squeeze past can move too.

**Three choices that keep it fast on dense designs:**
- **Certify the leftovers instead of exact rules everywhere.** The search keeps the cautious rule (no two nets on neighbouring nodes of a track). Only the conflicts left at the end of a round are measured against real geometry:
  - a wire end reaches half a width past its node, a via pad half a pad length
  - a pair whose gap still meets the layer's spacing is accepted: on Metal3 two wire ends, or a pad and a wire end; on Metal2/Metal4 two wire ends

  Easy designs end with no conflicts, so they pay nothing.
- **Short wrong-way jogs.** A hop to the next track on the same layer costs 2.5× its length. It replaces a two-via detour over the other layer: vias drop about 20%, and negotiation needs about half the rounds.
- **Wires as wide as the via pads.** Via2/Via3 bottom pads are 0.21 µm wide against a 0.20 µm minimum wire. Metal2/Metal3 are drawn 0.21 µm wide (a DEF non-default rule), so wires and pads never form 5 nm steps. The spacing still holds: 0.27 µm on Metal2, exactly 0.21 µm on Metal3.

A stalled negotiation also reroutes the nets within a few nodes of each conflict (at most 5) and raises the history cost there, so nets passing through a stuck spot move away. Following global routing's layer choices was tried and added vias, so it is off.

**Finishing.**
- Same-net nodes next to each other are joined.
- Short wire pieces are extended to the minimum-area rule.
- Two pieces of one net on a track that come closer than the spacing (via pads and off-grid patches alike) are bridged at pad width, so no notch is left.
- Then every pair of pieces of one net on a routing layer is checked in both directions: wire ends, wrong-way jogs, via pads and off-grid patches alike. Where two of them face each other across a gap narrower than the layer's spacing, and no single piece already covers the gap, the gap is filled over the span they share. The along-the-track bridging above misses cases like an off-grid pin patch sticking out 0.02 µm past its wire, 0.04 µm below a jog of the same net: IHP's DRC flags that as an `M2.b` notch. The summary's `notches filled` counts these fills; on the test designs it is 0.
- Filler cells close every gap in the rows, keeping the N-wells legal.
- Top-level VDD and VSS pins go on the TopMetal1 straps.

**Checks.**
1. **Our own:** conflicts, plus opens found by union-find over every net.
2. **`tools/drc_klayout.sh`:** the DEF becomes GDS with the real cell and SRAM layouts and goes through **IHP's KLayout DRC deck**.
3. **`tools/lvs_klayout.sh`: IHP's KLayout LVS deck.** It extracts every transistor from the layout and compares the circuit with a schematic built from the DEF and the cells' CDL. A match means no opens and no shorts.
   - The PDK's own SRAM GDS and CDL don't compare clean with this deck even on their own, so SRAMs are black boxes there.
   - Each SRAM pin is instead probed in the extracted metal: it must share a net with another pin of its net, and with no other net.
   - A planted open (one via removed) is caught by both parts.

**Results:**
- **Every synthesized test design routes completely (47 of 47):** 0 conflicts, 0 opens, every pin reached.
- **IHP's DRC deck:** 0 violations on acc16, add64, mul16, mac32, mul8, shifters, alu4, cpu_like, sram_buffer and fifo_2p. Metal density is set aside, since there is no fill yet.
- **IHP's LVS deck:** match on acc16, add64, mul16, mac32, sram_buffer and fifo_2p. The SRAM pins are clean too: 52 and 108 pins probed, no opens or shorts.

Full-flow benchmarks, OpenROAD on 16 threads, are in the main README (`tools/benchmark_flow.sh`). The older one-thread-each comparison below (`tools/compare_droute_openroad.sh`, before the three choices above):

| Design | Time | IHP DRC | Wire | Vias |
|---|---|---|---|---|
| mul16 (1,514 nets) | fastpnr 1.3 s, TritonRoute 251 s: **190× faster** | 0 / 0 | fastpnr +2.0% | fastpnr +24% |
| mac32 (6,556 nets) | fastpnr 8.1 s, TritonRoute 1,116 s (18.6 min): **138× faster** | 0 / 0 | fastpnr +1.3% | fastpnr +24% |

Both layouts are judged by the same IHP KLayout DRC deck, and fastpnr's also passes LVS.
TritonRoute uses fewer vias and slightly less wire. Part of the difference is that it also routes on Metal1. fastpnr never does, so every pin costs a Via1 and every turn a via. Raising our via cost barely changes the count.

**Memory.** Each detailed-routing thread has its own search workspace, about 14 bytes per node, but only for the areas its searches reach: it is allocated in pages of 4,096 nodes on first use. The threads share `FASTPNR_WORKSPACE_MB` (default 1536). A thread over its share drops its pages before its next net, so the thread count no longer depends on the die size. The routes are identical to a full-grid workspace's.

## Clock tree (`cts.cpp`, `-cts`)

Synthesis can build a clock tree (`lsta -cts`), but without placement: its groups of flip-flops are netlist order, so one buffer can drive flip-flops at opposite ends of the tile. The clock then reaches flip-flops at very different times, and an estimate of the wires before routing gets those times wrong. `-cts` rebuilds the tree once the cells are placed.

**The tree.**
1. Starting at the clock port, every buffer on the clock network is taken out. Every other load is a clock pin: a flip-flop's or an SRAM's.
2. The clock pins are split into groups of at most 16 nearby pins. The set is split in two across its wider side, again and again, with the halves sized so that both fill whole groups.
3. Each group gets a `buf_8` at its centre, in the nearest free spot. The buffers are grouped the same way, with `buf_16`s, until the clock port drives at most 16.
4. Every clock pin then sits behind the same number of buffers, so the clock arrives at nearly the same time everywhere.

**Useful skew** (with `-fix-hold`, unless `-no-useful-skew`). This is the idea behind Cadence's clock concurrent optimization: the clock times are chosen from the timing, not just balanced. A flip-flop that receives data too soon (a hold failure) can have its clock come *earlier* than the flip-flop sending the data, if setup has room. That fixes hold without any delay cell.
- **Pads.** A later clock is made with small `buf_2` pad buffers between a leaf buffer and some of its clock pins. The leaf groups depend only on position, so they stay put when the pads change.
- **Constraints.** The three corners are timed with wires estimated from the placement. The timer reports, for every check, which instance launched the worst path into it. A pair launch i → capture j gives one difference constraint on the pad counts p:
  - hold: `p_j − p_i ≤ (hold slack − target) / pad delay + current difference`
  - setup: `p_i − p_j ≤ setup slack / pad delay + current difference`

  Hold uses the fast and typ corners (and slow), setup the slow corner. Each corner uses its own pad delay, from the Liberty tables.
- **Solving.** A system of difference constraints is a shortest-path problem: with y = −p, each constraint is an edge, and Bellman–Ford from a node standing for the ports gives the fewest pads that meet them all, between 0 and 8 per pin. When the constraints conflict, every hold bound is relaxed by the same amount, the smallest that works (a binary search). That maximises the worst hold slack, as in Fishburn's clock skew scheduling. A pair needing more than 8 pads gets 8, and delay cells do the rest.
- **Rounds.** Moving clocks changes which path is the worst into each flip-flop. So the tree is rebuilt and timed again, up to 6 rounds. Every pair measured in any round stays in the system, and the round with the least total hold violation is kept.

Then the hold repair below adds delay cells for what is left.

**Results on the 6x2 three-SRAM tile** (`-sdc -fix-hold`, default margin):

| | Delay cells | Of them after routing | Clock buffers |
|---|---|---|---|
| no `-cts` | 228 | 4 | 2 (from synthesis) |
| `-cts -no-useful-skew` | 218 | 0 | 3 |
| `-cts` | 118 | 0 | 3 + 47 pads |

Before useful skew, hold at the fast corner starts at −410 ps. After it, the worst left for delay cells is −93 ps. Those are mostly the SRAM data inputs: the SRAM holds its inputs long after its clock edge, more than 8 pads can cover. Setup still passes at every corner.

On a dense tile with thousands of flip-flops, the clock built on the placement made the estimate before routing close enough that the repair after routing needed a few dozen delay cells instead of hundreds.

## Timing-driven placement, setup repair and congestion repair (`-sdc`)

Each of these steps measures first and acts only where the measurement says so. A design that meets setup and routes without overflow goes through them unchanged and pays only for one timing run.

**Timing-driven placement.** After the first placement, lsta times the design at the slow corner, with each net's wire estimated from the placement (the same estimate the hold repair uses). Every net then gets the worst setup slack of the endpoints whose worst path runs through it. Nets on failing paths, or within 5% of the period of failing, pull harder in the placer's spring model: the weight grows with how far the net is from meeting timing, and it builds up over the rounds, so a net critical twice pulls harder than one critical once (at most 16 times a plain net). The design is placed again up to six times, the round with the best worst slack is kept, and its weights stay for every later re-placement (for example, after hold repair).

**Setup repair.** With the placement fixed, rounds of two batched fixes run, each timed and kept only when the timing improves:
1. *Sizing:* the drivers of failing nets go one drive strength up (`nand2_1` to `nand2_2`, for example).
2. *Load isolation:* on a failing net, the loads with at least 10% of the period to spare move behind a new buffer, so the driver on the critical path sees less load.

A batch that makes things worse is undone and tried again on the worst quarter only. When a round finds nothing that helps, repair stops. The design is then placed again with the new cells.

**Timing-driven routing.** Just before global routing, the design is timed once more. Nets on failing paths are routed first, the most critical first, and each gcell edge costs them more, so they take fewer detours and other nets give way in the negotiation.

**Congestion repair.** When global routing ends with overflow, the router reports how full each gcell is. Cells in gcells over capacity count for more area when the placer spreads the design, in proportion to how far over the gcell is, so those regions empty out. Cells elsewhere are untouched: there is no design-wide rule. Placement and global routing run again, for up to 3 rounds, and the round with the least overflow is kept. Global routing also stops on its own when the overflow has fallen less than 3% over 8 rounds, or when at its rate over those 8 rounds it cannot reach zero in the rounds left, instead of spending its remaining rounds on a route that will not converge. Both rules, and congestion repair itself, apply only when the overflow is above 0.2% of the gcell edges: a small overflow clears unevenly, and detailed routing absorbs what is left.

**Detailed-routing memory.** Each routing thread's search arrays are allocated in pages of 4,096 nodes, only where its searches go. A thread holds memory for the windows it has routed, not for the whole die. When it holds more than its share of `FASTPNR_WORKSPACE_MB`, it drops its pages before its next net. Routes are identical to the full-grid version (same wire and via count on `alu`), and the thread count no longer depends on the die size.

Results on `alu` (13k cells) with a 20.5 ns clock, `-cts -fix-hold -j 4`, timed after routing at the slow corner:

| Run | Setup at slow | Failing endpoints | Total time |
|---|---|---|---|
| `-no-timing-driven -no-setup-repair` | −6680 ps | 57 | 179 s |
| timing-driven placement and routing | −4491 ps | 49 | 218 s |
| plus setup repair (default) | −1632 ps | 24 | 92 s |

The last run is also the fastest, because the repaired placement was easier to route.

## Timing and hold repair (`-sdc`, `-fix-hold`)

With `-sdc FILE`, after detailed routing and antenna repair, fastpnr times the design at the fast, typ and slow corners with the wires it just routed. With `-fix-hold`, it repairs hold in two stages:
1. **After placement**, with estimated wires (see below). Nearly all the delay cells go in here, and they are routed with everything else in the one full route.
2. **After routing**, with the real wires, for what the estimate missed. Only those nets are routed again.

**Why two stages.** At first the repair ran only after routing. On a dense tile that needed thousands of delay cells, they had to be squeezed into the gaps left between finished wires, and their nets threaded through wires that stayed put. The router could not untangle that: the conflicts stayed above 200,000 round after round. Adding them before routing avoids it.

**Wires before routing** (`writePlacementSpef`). Each net is estimated as a minimum spanning tree over its placed pins (Prim's algorithm, Manhattan distance). Each tree edge gets the average Metal2/Metal3 resistance and capacitance per µm, with the same 1.35 coupling factor as the real extraction. This is the idea behind OpenROAD's `estimate_parasitics -placement`.

**The stage before routing**, repeated until a pass adds nothing (at most 8 passes):
1. Estimate the wires and run one repair pass (below). A large hold gap needs a chain of several delay cells, so one pass is not always enough.
2. Place the whole design again with the delay cells in the netlist. The placer spreads them like any other cell. Placing them next to the pins they feed instead packed them into the rows beside the SRAM pins, and routing there took minutes.

**Timing the routed design.** fastpnr's netlist is bound to cells made from the LEF, which have shapes but no timing. For each corner:
- A copy of the netlist is bound to that corner's Liberty cells, the standard cells plus the SRAMs in the netlist. Pins are matched by name, and nets keep their numbers.
- The current routing is extracted to SPEF in memory.
- lsta's timer runs on the copy with that SPEF.

**One repair pass** (the same code in both stages):
1. Each corner, from fast to typ to slow, runs `fixHoldViolations`, the code behind `lsta -fix-hold`, on the Liberty copy. A `dlygate4sd3_1` goes in front of every data pin whose hold slack is below the target: `-hold-margin` at fast (default 50 ps), 0 at typ and slow. A delay cell that makes setup fail at the **slow** corner is taken out again.
2. The edits are replayed onto fastpnr's netlist: new nets, re-wired flip-flop pins, new delay cells.
3. Each new delay cell goes in the nearest free spot, up to 8 rows away, to the cell at the end of its chain. For an SRAM, that is next to the pin it feeds, not the SRAM's corner, since an SRAM is hundreds of µm wide. A cell with no free spot is left out and its pin reconnected.
4. After routing only: the fillers are redone. Only the nets that gained or lost a pin, and the new nets, are routed again (`DrouteOptions::keep`). Antenna repair then runs on just those nets. These rounds repeat, up to 4 times, until hold is met at every corner.

On the 6x2 three-SRAM tile, synthesised without hold cells, hold starts at −444 / −542 / −754 ps (fast / typ / slow, 95 / 53 / 37 failing endpoints). Most are SRAM data inputs. 228 delay cells bring it to +53 / +190 / +409 ps: 224 before routing and 4 after it. The whole run takes 5.2 s, against 12 s when all the cells were added after routing. Setup still passes at every corner, and the result has 0 conflicts, 0 opens and 0 antenna violations.

A higher target makes the same tile need many more cells, which shows the difference:

| `-hold-margin` | Repair after routing only | Two stages |
|---|---|---|
| 600 ps | 467 cells, 2 re-routes, 14.7 s in all | 492 before routing + 4 after, 4.2 s |
| 2000 ps | still negotiating after 280 s (conflicts swinging between 22 and 2,708) | 1,227 before routing, 0 after, 3.8 s |

**Nets without guides.** The new nets have no global-routing guide, and the cells near an SRAM's pins fill up, so a delay cell can land some way from its pin. Its net's search window is then long and thin, and can be blocked by an obstacle. The router now widens such a window step by step (4 gcells, then 16) before it searches the whole grid. On the 6x2 tile, that took hold repair from 109 s to 5 s, because the 115 full-grid searches went away.

## Extraction (`spef.cpp`, `-spef`)

`fastpnr -droute -spef design.spef` writes the parasitics of the routed wires as IEEE 1481 SPEF, for `lsta -spef` or any other timer.
- **Networks:** each net becomes an RC network. Its nodes are the pin access points, the wire junctions and the via positions.
- **Resistance:** wires use the tech LEF's sheet resistance times length over width. Vias use the LEF via resistance.
- **Capacitance:** the tech LEF's area and edge capacitance, scaled by 1.35 to stand in for coupling between neighbouring wires, which isolated LEF values leave out.
- **Patches:** the metal patches that fill notches between close vias are included.
- **Sinks:** each sink pin is named as `instance:PIN`, so `lsta` can place the corner's pin capacitance at the right node and compute the Elmore delay.

`tests/spef_regression.cpp` checks junctions, vias, patches, open nets and the corner loads on hand-built layouts. Against OpenRCX with IHP's own extraction rules, `tools/timing_openroad.sh` gives an independent judge of the same routed DEF.

## Independent check by OpenROAD

`tools/check_def_openroad.sh design.def` loads our DEF into OpenROAD (docker image `openlane2:2.3.10`) and runs:
1. `read_def`
2. global and detailed placement into our rows, then `check_placement`
3. `check_power_grid` on VDD and VSS: every placed cell must reach the grid
4. `global_route` over our tracks and pins

All four pass on these designs:
- `mul16`: 1,480 cells
- `mac32`: 6,490 cells
- `sram_buffer`: 1P 1024×8 SRAM
- `fifo_2p`: 2P 256×8 SRAM
- `constant_folding` and `old_casez`: 2 cells and 0 cells, the minimum-size core

All 50 designs in the test suite floorplan cleanly under the self-check.

## Results against OpenROAD

Same floorplan for both tools; wire length is measured by the same routine inside OpenROAD. Global routing runs both routers on fastpnr's placement, with the same layers and adjustment.

| Design | Cells (with tie cells) | Placement HPWL vs OpenROAD | Placement time | Routing overflow (ours / FastRoute) | Routed wire vs FastRoute | Routing time |
|---|---|---|---|---|---|---|
| acc16 | 89 | −15.7% | 4 vs 21 ms | 0 / 0 | +0.5% | 0.4 vs 145 ms |
| add64 | 344 | −14.6% | 12 vs 59 ms | 0 / 0 | −0.6% | 2 vs 118 ms |
| mul16 | 1,480 | −6.8% | 123 vs 231 ms | 0 / 0 | −1.6% | 8 vs 199 ms |
| mac32 | 6,490 | −1.5% | 584 vs 1,199 ms | 0 / 0 | −1.9% | 53 vs 492 ms |
| fifo_2p (2P SRAM) | 244 | −4.2% | 12 vs 91 ms | 0 / 0 | −1.6% | 9 vs 126 ms |
| sram_buffer (1P SRAM) | 66 | −46.8% | 1 vs 533 ms | 0 / 0 | −0.4% | 4 vs 147 ms |
| mac32_x8 | 51,920 | −17.8% | 3.8 vs 10.9 s | 0 / 0 | −2.4% | 1.2 vs 3.6 s |

Lower HPWL is not by itself proof of a better layout. Detailed routing (above) and timing decide that.

## Speed

Floorplanning `mac32` (6,490 cells) takes 66 ms in total. Most of that is reading the 1.7 MB cell LEF and the netlist; the floorplan itself takes 0.6 ms.

OpenROAD takes 285 ms in total and 64 ms for the floorplan step itself. Its run does the same work: `initialize_floorplan`, `make_tracks`, `insert_tiecells`, `place_pins` and `pdngen` with the same grid. OpenROAD also has to read the Liberty file, because `insert_tiecells` needs it.

## Next

- Fewer vias: short Metal1 connections inside and between neighbouring cells.
- GPU routing: batches of nets whose bounding boxes do not overlap, one thread block per net. This needs the CUDA toolkit.
- Timing-driven detailed routing: today only global routing orders nets by timing; the detailed router follows its guides.
- A fast design-rule check of fastpnr's own geometry, so IHP's KLayout deck (15–30 min on an 8x4 tile) is needed only for sign-off.
- Antenna repair when a gate has no room for a diode nearby: today that gate is reported and left failing.
- One tie cell shared by nearby pins (today: one per pin, about 1,400 on a design with many unused resets).
- A better score for macro placement on a tile, one that sees how crowded the logic near the I/O pins gets.
- Metal fill for the density rules.
- The min-area fixes still left on large designs (4,030 on the Ethernet tile).
