# 24. Antenna check and repair

File: `src/antenna.cpp`, driven from `src/fastpnr_main.cpp`. Options: `-no-antenna`; environment: `FASTPNR_HOP_COST`, `FASTPNR_HOP_RADIUS`, `FASTPNR_ANTENNA_SCALE`.

**Problem.** The chip is built layer by layer. While a metal layer is being etched, a wire connected to a transistor gate but not yet to any diffusion collects charge from the plasma. Too much metal per unit of gate area breaks the gate oxide. The tech LEF bounds the ratio metal area / gate area:

| Rule | Applies to | IHP value |
|---|---|---|
| `ANTENNACUMAREARATIO` | metal layers, summed over the layers so far | 200 |
| `ANTENNAAREARATIO` | each cut (via) layer on its own | 20 |
| `...DIFFAREARATIO` tables | once a driver's diffusion is connected | much higher, piecewise linear in the diffusion area |

## The check (OpenROAD's partial / cumulative model)

For each net:
1. **Elements:** the net's metal shapes (wires, via pads, patches), each with its layer, and its pins as shape groups. Via pads are joined to their via.
2. **Pins:** the gate pins (input pins, with the gate area from the cell LEF) and the diffusion pins (outputs, with their diffusion area).
3. **For each routing layer L, from the bottom up:**
   1. Take only what exists while L is being etched: metal on layers up to L, and vias whose top is at most L.
   2. Find the connected **pieces** with union-find over overlapping shapes.
   3. For each piece containing a gate:

      ```
      ratio_L     = metal area on L in the piece / total gate area in the piece
      cut ratio   = cut area on the cut layer below L / gate area
      cumulative  = Σ ratios of layers ≤ L
      limit       = the LEF ratio, or the diffusion table's value if the piece contains a driver's diffusion
      ```

   4. A gate fails on L if a ratio exceeds its limit.

`FASTPNR_ANTENNA_SCALE` scales every limit down, as a test hook. After a partial re-route only the changed nets are checked, because untouched nets cannot have changed.

## The repair: layer hop first, diode second

Each round (up to 8):
1. **Layer hop.** A net failing for the first time, on a layer below the top routing layer, is re-routed. Within 2 gcells of the failing gate, its wires on the failing layer and below cost 4× more. The net then **climbs to a higher layer right at the gate**, so the piece of metal the gate sees while L is etched stays short. Away from the gate it routes as usual: lower metal there joins the gate only once the higher layer exists, and by then the driver's diffusion drains the charge. No cell is added.
2. **Diode.** A net that was already hopped and still fails, or that fails on the top layer, gets an `antennanp` diode (a diffusion that drains the charge). It is placed in the nearest free gap of its own row or a nearby one ([18](18_floorplan.md), free-spot search) and connected to the gate's net. For an SRAM pin, the diode goes in the rows nearest the pin outside the macro's halo. Fillers are redone afterwards.
3. **Partial re-route** ([23](23_detailed_routing.md), incremental mode). Only the failing nets are searched, plus any net whose kept route crosses a new diode's pin. Negotiation clears any conflicts. Global routing is not run again.
4. Repeat until no gate fails, or two rounds in a row make no progress.

**Why the hop is local to the gate.** A first version made the net's lower layers more expensive along its whole length. Each such net then took about 100× longer to route, and the top layer filled up. Applying the cost only near the gate fixed both.

**Reporting.** Each failing gate is logged per round: net, gate, layer, ratio, limit, and the hops and diodes tried. Anything left is listed in the summary as `Antenna left`.
