# 20. Clock tree synthesis on the placement, with useful skew

File: `src/cts.cpp`, driven from `src/fastpnr_main.cpp`. Options: `fastpnr -cts` (needs `-sdc`), `-no-useful-skew`.

**Problem:** deliver the clock to thousands of flip-flop clock pins at nearly the same time (small **skew**), with clean edges (small slew), and with no buffer driving too much. Synthesis builds a tree without positions ([08](08_netlist_buffering.md)), so one of its buffers can drive flip-flops at opposite ends of the chip. Once cells are placed, the tree is rebuilt where the clock pins actually are.

```
remove old clock buffers ──► collect clock pins ──► leaves by recursive bisection ──► upper levels ──► (useful skew rounds)
```

## 1. Take out the old tree

Starting from the net of the SDC clock's source port, the clock network is walked through every buffer (any cell with `_buf_` in its name). The buffers are deleted. Their instances and placement entries are removed together, and the netlist is renumbered. Every other load reached is a **clock pin**: a flip-flop's CLK, or an SRAM's clock.

## 2. Leaves: recursive bisection by position

The clock pins are split into groups of at most 16 (`max_fanout`), **nearby pins together**:

```
split(points, capacity):
    if |points| ≤ capacity: one group
    sort by x or y, whichever side of the bounding box is wider
    cut so that both halves hold whole groups:  left = ceil(n/2 / cap) × cap points
    recurse on both halves
```

Each group gets a **leaf buffer** (`buf_8`) at its centroid, placed at the nearest free site ([18](18_floorplan.md), free-spot search). It drives the group's pins.

Leaves are formed by **position only**. So when the useful-skew pads change (below), the leaves do not move, and the timing measured in one round stays valid in the next.

## 3. Upper levels

The leaf buffers' input pins are grouped the same way, with a `buf_16` at each centroid, and so on up until the clock port can drive the top level directly. Every clock pin is then behind the same number of buffers, which gives balanced insertion delay. The groups are geometrically tight, which keeps the wire short at each level.

## 4. Useful skew: clock concurrent optimization

**Idea:** a hold violation on a path from launch register i to capture register j can be fixed by:
- slowing the data, with delay cells: costs area and routing
- **delaying the clock at i** relative to j

Here "pads" (small `buf_2` cells) are inserted between a leaf buffer and some of its registers, which gives those registers a later clock. This is the idea of Cadence's CCOpt, in a simple form.

**Variables:** p_r ≥ 0, the number of pads in front of register r (at most `max_pads = 8`). Ports have p = 0.

**Constraints:** for each launch → capture pair measured by the timer, with d the delay of one pad and c the pad counts in place when it was measured:

```
hold  (at every corner, target margin):  h + d (p_i − p_j) ≥ target  →  p_j − p_i ≤ (h − target)/d + c_j − c_i
setup (slow corner):                      s − d (p_i − p_j) ≥ 0       →  p_i − p_j ≤ s/d + c_i − c_j
```

Every constraint has the form `x_a − x_b ≤ w`: a **system of difference constraints**. With y = −p, each becomes an edge b → a of weight w. Then:
- **shortest paths** from a source node give the largest feasible y, which is the **fewest pads**
- **Bellman-Ford** solves it, here queue-based (SPFA), with 0 ≤ p ≤ max_pads as edges to and from the port node
- a **negative cycle** means the constraints conflict: no pad counts satisfy them all

**When they conflict: Fishburn's clock skew scheduling.** Instead of dropping constraints, every hold bound is relaxed evenly by k pads. A **binary search** on k finds the smallest relaxation that is feasible. That maximises the worst hold slack achievable by skew alone. The rest is left to delay cells. Pairs that would need more than `max_pads` are clamped, as far as allowed.

**Rounds.** Moving clocks changes which paths are worst, so:

```
for round 1..6:
    estimate wires from the placement; time at fast, typ and slow
    add the measured constraints to the memory (latest measurement of each pair kept)
    solve; if the pad counts did not change: stop
    rebuild the tree with the new pads
keep the round with the least total hold violation (over the three corners) that has no setup violation
```

The **constraint memory** matters. The bounds above do not depend on the pads, so a pair measured in an earlier round stays valid even after its path stops being the worst. Without it, the solution oscillated between rounds.

## 5. After the tree

The pads and buffers are ordinary placed cells. When the design is placed again (hold repair, congestion repair), the tree is rebuilt on the new positions with the same pads. Hold repair then fixes what skew could not ([16](16_hold_repair.md)).

## Results

On the 6x2 SRAM test tile, the tree plus useful skew halved the delay cells needed (118 instead of 228), and none were left for after routing.
