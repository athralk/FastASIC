# 26. GDSII, DRC and LVS (sign-off), and the one-command flow

Files: `tools/gds_klayout.sh`, `tools/drc_klayout.sh`, `tools/lvs_klayout.sh`, `tools/flow.sh`. They run KLayout from the OpenLane 2 docker image, with IHP's own decks from the PDK.

FastASIC's own steps end at a routed DEF. Turning it into a mask layout and checking it uses the foundry's tools, because sign-off has to be judged by the PDK's decks, not by our own code.

## GDSII (`gds_klayout.sh`)

**Method: DEF + LEF + cell GDS → one GDS.**
1. KLayout's LEF/DEF reader loads the tech LEF, the cell LEF and each SRAM's LEF, then the routed DEF.
   - The layer map (`sg13cmos5l.map`) translates DEF layers to GDS layer/datatype numbers.
   - `macro_resolution_mode = 2` replaces every cell's LEF abstract with its **real layout** from the PDK's GDS (standard cells and SRAMs), so the result has transistors, not boxes.
2. The merged layout is written as `<name>.gds`. This is the GDSII.
3. Two pictures are drawn with IHP's layer colours (the `.lyp` file): the whole chip (`<name>.png`) and a close-up of the centre (`<name>.zoom.png`). `--gui` opens the layout in KLayout instead.

## DRC (`drc_klayout.sh`)

1. The GDS is built as above.
2. **IHP's KLayout DRC deck** (`ihp-sg13cmos5l.drc`) runs on it: width, spacing, enclosure, area, notch, density, and the rest of the PDK's rules.
   - `DRC_MODE=deep` (the default) is hierarchical.
   - `DRC_MODE=tiling` cuts the layout into 500 µm tiles on `DRC_THREADS` threads. This uses far less memory on a large tile.
3. **Window mode** (`DRC_WINDOW=x0,y0,x1,y1`): the layout is clipped to that box, and only the clip is checked. That takes seconds instead of half an hour. Violations within 1 µm of the clip edge are dropped, because the clip itself cuts shapes there.
4. The report (`.lyrdb`, XML) is summarised per rule. Metal density rules are listed separately: they need metal fill, which no step adds yet.

## LVS (`lvs_klayout.sh`)

**Question:** does the layout's extracted circuit match the intended netlist, with no opens and no shorts?

1. **Layout:** the GDS as above.
2. **Schematic:** written from the DEF itself, as a SPICE/CDL netlist: one subcircuit call per component with its pins' nets, and every cell expanded to transistors from the PDK's CDL.
   - Fillers have no devices and are skipped. Decap cells have devices and stay.
   - CDL bus pins `<k>` are mapped to `[k]`.
3. **IHP's KLayout LVS deck** extracts every device and net from the layout and compares the two circuits by graph matching. `Netlists match` means equal topology: same devices, same connections.
4. **SRAMs are black boxes.** The PDK's own SRAM GDS and CDL do not compare clean with this deck even on their own. So:
   - the layout keeps only their LEF pins, and the schematic has an empty subcircuit with the same pins
   - each SRAM pin is then **probed** in the extracted metal: it must share a net with another pin of its own net, and with no other net
5. **Self-test:** a layout with one via removed must fail. The test suite plants exactly that.

## The one-command flow (`flow.sh`)

```
tools/flow.sh design.v [--top T] [-I DIR] [--sdc F] [--util U | --die W H | --tt-def F] [-j N] [--synth yosys] [--drc] [--lvs] [--out DIR]
```

Steps:
1. **Synthesis:**
   - FastASIC: `--map delay --equiv-method none`, since equivalence is checked in the test suite rather than on every run
   - or Yosys + ABC with `--synth yosys`
2. **fastpnr** with `-droute -j N`, the SPEF and the final netlist. With `--sdc` it also runs `-cts -fix-hold`, and timing at three corners.
3. **GDS** via `gds_klayout.sh`.
4. Optional **DRC** and **LVS**.

Every step's output goes live to the terminal with a `[flow Ns]` timestamp, and to `<out>/flow.log`. Each step also keeps its own log.

## What is not done yet

- Metal fill, for the density rules.
- A fast built-in DRC, so that KLayout's 15–30 minutes are needed only for final sign-off.
- Power analysis beyond total leakage: switching and internal power, IR drop.
