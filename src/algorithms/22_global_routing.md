# 22. Global routing: capacity, pattern routing, negotiated A*, layer assignment

File: `src/groute.cpp`. Options: `-adjust`, `-gcell`, `-layers`, `-guide`.

**Problem:** decide roughly where every net goes, as a tree of **gcells** (tiles about 15 tracks wide), so that no gcell boundary carries more wires than it has tracks. The result is a set of **route guides**: corridors the detailed router stays inside. Getting this right first is what makes detailed routing fast and convergent.

```
capacity per gcell edge ──► 2D pattern routes ──► PathFinder rip-up/reroute (A*) ──► layer assignment ──► guides
```

## 1. The grid and its capacity

- **Gcells:** squares of `gcell_tracks` (15) pitches of the first horizontal routing layer above Metal1, which is 6.3 µm on IHP. This is the same size as OpenROAD's FastRoute.
- **Capacity of an edge** between two neighbouring gcells, per layer: the number of that layer's preferred-direction tracks that cross the shared boundary **and are free where they cross it**.
  - For each track, the blocked intervals along it (power straps, macros' obstructions and pins, each expanded by the layer's width and spacing) are found by sorting and merging.
  - A track counts if its crossing point is outside every blocked interval.
- **Derating:** 30 % of each edge's tracks (`-adjust 0.3`) are held back for detailed routing, for pin access and local wiring, like `set_global_routing_layer_adjustment`.
- **2D capacity:** each direction's layers are summed (all horizontal layers on horizontal edges, all vertical layers on vertical ones). Routing happens in 2D, and layers are assigned at the end.

Checked against FastRoute: on mac32 the capacities agree within 0.6 % per layer.

## 2. Nets

Each net's pins are mapped to gcells. A pin of an SRAM on its edge is mapped to the gcell just outside the macro, where its escape reaches ([23](23_detailed_routing.md)). Nets inside one gcell are left to the detailed router.

**Order:** timing-critical nets first, the most critical first ([21](21_timing_and_congestion.md)), then short nets before long ones by bounding-box size.

## 3. Pattern routing

Pins are taken in **Prim order**: start at one pin; each next pin is the one nearest the tree built so far. Each new pin joins the **nearest cell of the tree** by the cheaper of its two L shapes (horizontal-then-vertical, or vertical-then-horizontal), using the current edge costs. An edge the net already uses is not counted twice. The trees are Steiner-like, and this is very fast.

## 4. Negotiated rip-up and reroute: PathFinder

PathFinder (McMurchie & Ebeling, from FPGA routing) lets nets **negotiate** for congested edges. Each edge's cost rises with how over-used it is **now** and how often it **has been**:

```
cost(e) = (1 + history(e)) × (1 + present × max(0, use(e) + 1 − capacity(e))) + crit × 2
present = 0.5 × 1.5^round          history(e) += 1 every round e is over capacity
```

Each round:
1. Mark the over-capacity edges and grow their history.
2. **Victims:** every net using an over-capacity edge, in routing order.
3. For each victim: rip it up, then reroute it with **A\***.

**The A\* search:**
- **Sources:** every cell of the net's tree so far. A new pin can join anywhere, which keeps trees Steiner-like.
- **State:** (cell, arrived horizontally or vertically), so a **bend costs a via** (`via_cost` = 2 edge lengths).
- **Heuristic:** the Manhattan distance to the target pin. This is admissible, because every edge costs at least 1.
- **Windows:** first the box spanned by the pin and its nearest tree cell, plus a margin; then the net's bounding box plus a margin that grows with the round; then the whole grid. Nets with thousands of pins stay fast, because most connections are found in the small window.

Over the rounds the present penalty grows, so nets increasingly avoid over-full edges. History makes **persistent** hot spots expensive, so nets that could go elsewhere do.

**Stopping:**
- at zero overflow
- after 10 rounds without a new best
- after `max_iterations` (60)
- early, when the overflow is significant and has stalled or cannot reach zero in time ([21](21_timing_and_congestion.md))

## 5. Layer assignment

The 2D tree is split into **straight runs**: chains of collinear edges through cells with no pin and no branch.
- Each run goes on the single layer of its direction with the **least use** that fits along the whole run, so a long run has no extra vias.
- If every layer overflows somewhere along the run, it is split, and each edge takes its own least-used layer.
- **Vias** are counted at each node, from its lowest layer (including the pin's) to its highest.

## 6. Output

**Guides:** for each net, gcell-aligned rectangles per layer, in OpenROAD's `.guide` format (`-guide FILE`), so TritonRoute can route from them too. The report gives, per layer, resources, derated capacity, demand, usage and overflow, plus wirelength and vias.

The congestion of each gcell (worst `use/capacity` of its edges) is also returned, for congestion repair.
