# 16. Hold repair

Files: `src/hold_fix.cpp` (lsta `-fix-hold`, and the engine fastpnr uses), `src/fastpnr_main.cpp` (`holdPass`, before and after routing), `src/clock_tree.cpp` (the synthesis-time padding of [08](08_netlist_buffering.md)).

**Problem:** a hold violation means new data reaches a flip-flop too soon after the clock edge. The data path is too fast compared with the clock's arrival at the capturing register. Unlike setup, a slower clock does not fix it. The only cures are a slower data path (delay cells) or an earlier capture clock ([useful skew](20_cts_useful_skew.md)).

## The engine (`hold_fix.cpp`), as OpenROAD's `repair_timing -hold`

```
repeat up to max_rounds:
    time the netlist (hold corner, usually fast; with SPEF after routing)
    failing = data pins with hold slack < margin
    if none: done
    for each failing pin: insert one delay cell (dlygate4sd3_1) in front of it
    re-time: for each new cell, if its endpoint now fails setup (and passed before):
        take it out again, and leave that pin alone from now on
```

**Placement in the netlist.** The delay cell goes on the **pin**, not on the net: a new net between the original net and that one register input. So other loads of the same net are not slowed.

**Setup is judged at the setup corner.** The hold check runs at fast, but setup is tightest at slow. A setup timer (the slow corner) can be passed in, and it decides which cells are backed out.

**Several cells per pin.** A large hold gap needs a chain. Each round adds at most one cell per pin, so a pin can get several over the rounds.

**Exceptions:** false paths and multicycles apply through the timer, so excluded paths get no delay cells ([15](15_constraints_exceptions.md)).

## In fastpnr: three stages

fastpnr cannot just add cells to a netlist: they must be placed, and routed with everything else. It repairs in three places:

1. **Before routing, on estimated wires.** After placement (and the clock tree), wires are estimated from the placement ([17](17_extraction_spef.md), placement SPEF). Then:
   1. Each corner's copy of the netlist is bound to that corner's Liberty: fast with the hold margin, then typ and slow at 0.
   2. The engine runs on it.
   3. The changes are **replayed** onto fastpnr's netlist: new nets, re-wired pins, and each new delay cell placed next to the cell it feeds (a free spot within 8 rows).
   4. **The whole design is placed again** with the delay cells in it. The placer then spreads them like any other cell, instead of packing them all beside the pins they feed.
   
   Passes repeat until a pass adds nothing, for at most 8 passes. A pass that adds under 1 % of what the first pass added is the tail: those few cells are placed, but the design is not placed again for them.
2. **After routing, with the real wires.** The routed design is extracted and timed at all three corners, and the engine runs again on the remainder. The changed nets are re-routed **incrementally**: every other net keeps its route ([23](23_detailed_routing.md), incremental mode). This repeats for up to 4 rounds.
3. **Antenna repair** runs after each re-route, because a re-route can create antenna violations ([24](24_antenna.md)).

**Why mostly before routing:** fixing hold only after routing means adding thousands of cells into a finished route, and the router then fights the conflicts they create. Doing most of the work before routing, and placing the cells properly, leaves only a few for after routing.

The summary reports the cells placed before and after routing, those backed out because they broke setup, and those with no room nearby.
