# 23. Detailed routing: track grid, pin access, negotiated A*, parallel waves, finishing

File: `src/droute.cpp`. Options: `-droute`, `-j N`, `-time-limit`; environment: `FASTPNR_WORKSPACE_MB`, `FASTPNR_ASTAR_WEIGHT`, `FASTPNR_VIA_COST`, …

**Problem:** draw every wire and via, on real tracks, obeying every design rule, with no shorts and no opens, inside the global router's guides.

**Approach: correct by construction.** Instead of drawing freely and repairing DRC violations afterwards (TritonRoute's loop), the router only ever creates legal metal. What is left to negotiate is a small, well-defined set of conflicts.

## 1. The grid

- **Nodes** sit where the vertical-layer tracks (Metal2/Metal4, 0.48 µm) cross the horizontal ones (Metal3, 0.42 µm), on each routing layer.
- **Wires** run only along tracks, in each layer's preferred direction, at minimum width. Metal2 and Metal3 are drawn 0.21 µm, as wide as the via pads, so pads and wires never make 5 nm steps.
- **Vias** are only the PDK's single-cut vias whose pads lie **along** each layer's direction (Via1_XY/Via1_YY, Via2_YX, Via3_XY), so pads on side-by-side tracks keep their spacing.
- **End-of-line rule:** two different nets never use adjacent nodes of the same track. This one rule covers wire-end and pad spacing.
- **Nodes on the die outline** whose wire or via would stick outside are removed.

## 2. Obstacles

Power grid wires and vias, macro obstructions and pins: every node whose wire or via pad (its **envelope**) would come within spacing of them is **blocked**. The spacing used is the widest-wire spacing from the table. Nodes near a pin are reserved for that pin's net: only it may use them. Near pins of two nets, nodes are blocked for both.

## 3. Pin access, once per cell master

TritonRoute recomputes pin access for every instance. Here it is computed **once per (cell master, orientation)** (84 masters × 2), relative to the cell origin, and reused for every instance.

For each pin, the candidate Via1 positions are ranked:
1. **on-grid**, pad entirely inside the pin
2. **off-grid**, pad inside the pin, the via between two grid rows or up to `max_off` beside a Metal2 track. A Metal2 patch joins the pad to the track's node. `max_off` keeps the patch at Metal2 spacing from the next tracks. The node on the far side, which the pad reaches towards, is reserved for this net.
3. **last resort:** a pad overlapping the pin by at least a Metal1 width, which must keep Metal1 spacing from every other shape of the cell and leave no notch

**Compatible sets (pin-access patterns):** two pins' Via1s on one Metal2 track must be at least a pad height plus spacing apart. The pins with the fewest options choose first, which is a greedy most-constrained-first assignment.

**SRAM pin escapes.** IHP's SRAM pins are 0.26 µm squares, 0.51 µm apart, off the 0.48 µm tracks. No on-track wire can reach them legally. Each pin gets:
- a Metal2 stub straight out of the macro edge
- a Via2 onto a Metal3 row outside the macro
- a Metal3 patch to a node, which becomes the terminal

Neighbouring pins use different rows ("levels"), assigned left to right like interval colouring, so no two nets' Metal3 come within spacing. The terminal is chosen where its Metal4 node above is free, so it has a way out.

## 4. Search: A\* inside the guides

Each net is routed pin by pin, in Prim order (precomputed once). A search runs from the **whole tree so far** (every node already in the net) to any terminal of the next pin. The cost of entering node n on layer l:

```
cost(n) = base × g × (1 + history(n)) × (1 + present × conflicts(n))
base:  length to the node, or via_cost (4 pitches) for a via; wrong-way jog: 2.5 × its length
g:     1 inside a guide on its layer, other_layer (1) inside a guide on another layer, outside_guide (3) outside
       × hop_cost near an antenna spot (antenna repair), × access penalty over another net's pin access point
```

The heuristic is the distance to the target pin's bounding box, weighted ×1.2 (**weighted A\***). On mac32 this halves the search for 0.2 % more wire.

**Windows:**
1. the box between the pin and its nearest tree node
2. the guides' box, widened step by step
3. the whole grid, only as a last fallback

**Priority queue:** a reusable 4-ary min-heap. It has better cache behaviour than a binary heap and allocates nothing per search.

## 5. Negotiation: PathFinder on nodes

After the first pass over all nets, **conflicts** are counted: a node used by two nets, or two nets on adjacent nodes of one track. Then, each round:
1. Nets in conflict are ripped up and rerouted. The present penalty grows ×1.5 per round, and history grows on conflicting nodes.
2. **Rip-up as late as possible:** a net's old route is removed just before that net is rerouted. Nets still waiting keep their old routes, whose cost steers the nets routed before them. Removing all victims first lets the first nets take all the freed tracks and the later ones collide again.
3. **When stalled for 3 rounds:** nets within 3–5 nodes of each remaining conflict are rerouted too, and history there is raised, so the neighbours that block a stuck spot can move.
4. **Certification of the leftovers:** the "no adjacent nodes" rule is cautious. Conflicts left at the end of a round are measured against the real geometry (a wire end reaches half a width past its node, a pad half a pad length). A pair whose real gap meets the layer's spacing is accepted. Easy designs end with no conflicts and pay nothing.

Negotiation stops at zero conflicts, after 20 rounds without improvement (`patience`), after 80 rounds, or at the time limit.

## 6. Parallel routing: disjoint spatial waves

With `-j N`:
1. Each net's search box (its guides plus a margin) is computed.
2. Nets are packed into **waves** of mutually disjoint boxes, by first fit.
3. Within a wave, N worker threads route nets concurrently. Their searches cannot touch the same nodes, so no locks are needed on the grid.
4. A net that fails within its box is **deferred** and retried serially, with the whole-grid fallback, after the wave, in wave order. So the result does not depend on which thread finished first.
5. Very large nets and nets with SRAM escapes are routed serially.

**Search memory is sparse.** Each worker's search arrays (distance, parent, visited stamps) are allocated in pages of 4,096 nodes, only where its searches go. A page that was never touched reads as "not seen". When a worker holds more than its share of `FASTPNR_WORKSPACE_MB`, it drops all its pages before its next net, which is safe because the visit stamps treat a fresh page as never seen. So memory follows the windows routed, not the die, and the thread count no longer depends on the die size. Routes are identical to the full-grid version.

## 7. Incremental mode

For repairs (antenna, hold), the previous routing state is kept. A new call reroutes only the listed nets, plus any kept route that a new cell or obstacle now blocks. Every other net takes its old route back as is, and negotiation clears whatever conflicts the changes created.

## 8. Finishing

1. **Join:** same-net nodes next to each other on a track are joined into one run.
2. **Minimum area:** short runs are extended along their track into free nodes until they meet the layer's minimum area.
3. **Notch bridging:** two pieces of one net on a track that come closer than the spacing are bridged at pad width.
4. **General same-net notch fill:** every pair of pieces of one net on a layer (wire ends, jogs, via pads, off-grid patches) is checked in both directions. Where two face each other across a gap narrower than the spacing, and no single piece already covers it, the gap is filled over the span they share.
5. **Output:** wires, vias, and patches (off-grid pin access, SRAM escapes), per net.
6. **Checks:** conflicts, and **opens** by union-find over each net's metal (pins connected through wires and vias).

## 9. Time limit

With `-time-limit`, a pass stops at the deadline. A net not yet rerouted keeps its old route. In the first pass, a net not yet routed stays unrouted and is reported as unconnected. So a run on a design too large to finish always ends with a layout and an honest report.
