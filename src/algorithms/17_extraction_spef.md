# 17. Parasitic extraction and wire delay (SPEF, Elmore)

File: `src/spef.cpp`. Output: `fastpnr -spef`. Input: `lsta -spef`.

**Problem:** after routing, every wire has resistance and capacitance. These slow the driver (more load) and add delay along the wire. Timing must include them. SPEF (IEEE 1481) is the standard file for these parasitics.

## Extraction after routing (`writeSpef`)

For each routed net, its wires, vias and patches become an **RC network**:

1. **Nodes.** Every wire end, via position and pin connection point is quantised to a node key `(layer, x, y)`. All junctions are registered *before* any wire is extracted. A long merged run is then split at every branch and via, instead of being joined by guessed resistors.
2. **Wires.** Each segment between consecutive nodes on a run becomes a resistor and a capacitance:

   ```
   R = R_sheet × length / width                 (RESISTANCE RPERSQ from the tech LEF)
   C = scale × (C_area × length × width + 2 × C_edge × length)   (CAPACITANCE CPERSQDIST, EDGECAPACITANCE)
   ```

   The capacitance is split half and half onto the two end nodes (a π model). Overlapping collinear pieces share their sub-segments, so nothing is counted twice.
3. **Vias:** the cut resistance from the tech LEF (20 Ω for IHP's single-cut vias when the LEF gives none). Via pads add area capacitance.
4. **Patches** (metal filling notches, off-grid pin access): area capacitance, plus a sheet-resistance estimate. A patch only bridges metal that really touches it, so it can never hide an open.
5. **Pins:** connected at their access point. Several access points of one pin are joined through the pin's own metal.
6. **scale = 1.35** stands in for the coupling to neighbouring wires, which the isolated per-layer LEF numbers leave out. It is a fixed factor, not a field solve: `tools/timing_openroad.sh` compares the resulting timing with OpenRCX + OpenSTA on the same routed DEF.

The SPEF names every net and pin exactly as the final netlist (`-netlist-out`) does, so lsta and OpenSTA can read them together.

## Estimation before routing (`writePlacementSpef`)

For timing-driven placement, the clock tree, setup repair and hold repair, the wires do not exist yet. Each net is estimated like OpenROAD's `estimate_parasitics -placement`:
1. Take the placed pin positions (instance pins at their shape centres, ports at their pins).
2. Build **Prim's minimum spanning tree** over them, with Manhattan distance, from the driver. Prim's is O(p²) per net, which is fine because big nets are few.
3. Each tree edge is a wire with the **average R and C per micron of Metal2 and Metal3** (the main signal layers) at minimum width, times the same 1.35.

## Reading SPEF and computing delay (`readSpef`, Elmore)

lsta reads `*D_NET` sections: `*CONN` (the pins), `*CAP` (ground and coupling capacitance; a coupling capacitance is grounded at both ends, the usual conservative choice without crosstalk analysis), and `*RES`.

**Total wire capacitance** is added to the driver's load.

**Wire delay to each load pin: the Elmore delay** on the RC tree rooted at the driver:
1. Build a spanning tree of the RC graph from the driver (resistor networks from routing are trees, or nearly so).
2. Add each load pin's Liberty capacitance at its node, per corner and edge. The pin loads are added before the tree is reduced, so the delay includes them.
3. **Bottom-up:** the downstream capacitance of each node, `C_down(u) = C(u) + Σ C_down(children)`.
4. **Top-down:** `delay(u) = delay(parent) + R(parent, u) × C_down(u)`. With R in Ω and C in fF, this is in units of 10⁻³ ps.

Elmore is the first moment of the impulse response. It is exact for the mean delay and slightly pessimistic for the 50 % point on long wires, which is the safe side. The wire also degrades the slew ([14](14_static_timing.md)). A net that is not a proper tree falls back to a lumped ½ R C estimate.
