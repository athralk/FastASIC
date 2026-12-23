# 19. Placement: global (SimPL), legalization (Abacus), detailed

File: `src/place.cpp`. Options: `-density`, `-no-detailed`.

**Problem:** give every standard cell a legal position (in a row, on a site, no overlaps) so that the total wirelength is small, and later timing and routability are good. Macros and I/O pins are fixed.

```
quadratic solve ──► spread (upper bound) ──► anchors ──► … converge ──► Abacus legalization ──► detailed placement
```

## 1. Global placement: SimPL

SimPL (Kim, Lee, Markov) alternates two placements that bound the final one:
- **Lower bound:** minimise **quadratic** wirelength. This is fast (a linear system), but cells overlap freely.
- **Upper bound:** spread the lower bound so that no region holds more cell area than `target_density` (default 0.6) × its free row area. This is close to legal, but its wirelength is higher.

Each iteration pulls the lower bound towards the upper bound with **anchors**. Iterations stop when the two wirelengths agree within 8 % (`stop_gap`), or after 5 iterations without improvement, or after 60.

### Lower bound: bound-to-bound net model + conjugate gradient

Wirelength is approximated per axis as a weighted sum of squared distances. Each net uses the **bound-to-bound (B2B) model**: its two extreme pins (the lowest and highest x) are connected to each other and to every other pin. Each connection has weight

```
w = 2 / (P − 1) / max(|x_a − x_b|, ε) × net_weight
```

where P is the pin count and ε is one site. Dividing by the current distance makes the quadratic cost equal the true half-perimeter at the current positions. Re-linearising every iteration makes the quadratic optimum track HPWL.

This gives one sparse linear system per axis, `A x = b`, where:
- A is the Laplacian of the weighted connections, plus the anchor weights on the diagonal
- b holds the fixed pins' and anchors' pulls

It is solved **matrix-free** by conjugate gradient with a Jacobi (diagonal) preconditioner. It starts from the current positions and stops at a relative residual of 10⁻³ or after 50 iterations. A loose solve is enough because the anchors move every iteration. A tiny anchor on every cell (10⁻⁶ × the average diagonal) keeps the matrix positive definite for cells with no nets.

Pin offsets inside the cell are included, and flipped (FS) rows mirror them. Nets with more than 100 pins (clocks, resets) are left out: one cell cannot move them, and they would pull everything to one point.

### Upper bound: look-ahead legalization by recursive bisection

1. Cover the core with **bins** of about 8 cells each, at least two rows tall. Each bin's capacity is `target_density` × its free row area (row area minus macros and blockages).
2. Find the over-full bins, the most over-full first. Grow a region around each one until its capacity holds its cells.
3. **Recursive bisection** of that region by capacity:
   1. split it along its longer side into two halves of equal capacity
   2. sort its cells by coordinate along that side and give the first half to the first part, by area
   3. recurse until a part is one bin
   4. inside each final part, scale the cells into it, keeping their order
4. Cells keep their relative order, so the spread placement stays close to the lower bound.

### Anchors

Each cell is pulled towards its spread position by a pseudo-net of weight

```
α / max(|x − x_spread|, ε),   α = 0.01 × 1.3^iteration
```

The pull grows every iteration until the lower bound has to look like the upper bound. The final global placement is the last **upper bound** (spread) placement.

### Weights from timing and congestion

- **`net_weight`** multiplies a net's B2B weights (timing-driven placement).
- **`cell_inflation`** makes a cell count for more area when spreading (congestion repair), so crowded regions empty out.

Both are set by fastpnr; see [21_timing_and_congestion.md](21_timing_and_congestion.md).

## 2. Legalization: Abacus

Abacus (Spindler et al.) moves every cell to a legal site with the least total squared displacement:
1. Sort the cells by x.
2. For each cell, try every row segment within reach:
   - **trial-place** the cell at the end of that segment's cell list
   - cells in a segment form **clusters**; a cluster's best position is the weighted mean of its cells' wanted positions, clamped to the segment
   - if the new cell overlaps the last cluster, the two **merge**, and merging repeats leftwards while clusters overlap
   - cost = the squared displacement of the cell after clustering
3. Commit the cell to the cheapest segment.
4. Snap every cluster to the site grid. The final positions come from the clusters.

The average and maximum displacement are reported. They are small when global placement spread well.

## 3. Detailed placement

Greedy passes (6 by default) that keep the placement legal and lower the wirelength (weighted by `net_weight`):
1. **Move to the optimal region.** A cell's optimal x and y are the medians of the bounding boxes of its nets, without the cell itself: the point that minimises its HPWL. The pass tries:
   - a free gap at or next to that spot (the cell's own slot counts as free)
   - a swap with an equal-width cell near the spot
   
   A move is kept if the touched nets' wirelength drops.
2. **Adjacent pairs** that touch: try the other order.
3. **Order-preserving row re-spacing:** each cell is pulled to the middle of its optimal interval, and the row is re-packed with the same clustering as Abacus. The new spacing is kept if the row's wirelength drops.

Nets with more than 100 pins are not costed, because moving one cell barely changes them.

## Quality and speed

`tools/compare_place_openroad.sh` compares the result with OpenROAD's `global_placement` + `detailed_placement` on the same floorplan. Each global iteration is a few conjugate-gradient solves, which are linear in the pins, so placement takes seconds even for tens of thousands of cells.
