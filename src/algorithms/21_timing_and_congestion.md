# 21. Timing-driven placement and routing, setup repair, congestion repair

File: `src/fastpnr_main.cpp` (the loops), with hooks in `src/place.cpp` (`net_weight`, `cell_inflation`), `src/groute.cpp` (`net_criticality`, early stop) and `src/timer.cpp` (per-net slack). Options: `-no-timing-driven`, `-no-setup-repair`, `-no-congestion-repair`.

**Principle: measure first, act only where measured.** Each step times (or routes) the design. If there is nothing to fix, it does nothing, so a design that already meets timing and routes cleanly pays almost nothing. The fixes are local to what was measured: no design-wide rule is applied blindly.

## Per-net slack

All of these need to know how critical each net is. The timer ([14](14_static_timing.md)) walks each setup endpoint's worst path back to its start point and records, for every net on it, the worst slack of any endpoint whose worst path uses it. A walk stops at a node already marked with an equal or worse slack, because the rest of its path has already been recorded. The whole pass is about linear.

**Criticality** of a net with slack s, for a clock period T:

```
near = 0.05 T                         # paths within 5 % of failing count as critical
crit = clamp((near − s) / (near − WNS), 0, 1)      # 0: relaxed, 1: on the worst path
```

## Timing-driven placement

```
place; time at slow with wires estimated from the placement
if setup passes: stop
weight = 1 for every net
for round 1..6 (stop after 2 rounds without a better WNS):
    for each net with slack < near:  weight ×= 1 + 2·crit²   (at most 16)
    place again with these weights; time again
keep the round with the best WNS (TNS breaks ties), and its weights for every later placement
```

- **Why multiplicative:** a net that is critical in several rounds pulls harder each time, while a net critical only once stays mild. This is the "net weighting with history" idea from timing-driven analytical placers.
- **Why keep the best round:** a full re-placement is somewhat chaotic, so the WNS can go up or down between rounds.
- **On a 13k-cell ALU at 20.5 ns:** WNS at placement went from −6.3 ns to −3.9 ns, and TNS halved.

## Setup repair

Rounds of two batched fixes, each kept only if timing improves:
1. **Sizing:** the driver of every failing net goes one drive strength up (`nand2_1` → `nand2_2`). The family is the cell name without its `_N` suffix, among cells present in both the LEF and the slow Liberty. Delay cells and kept cells are not sized.
2. **Load isolation:** on a failing net, the loads that have at least 10 % of the period to spare (judged by their own worst slack) move behind a new `buf_2` (or `buf_4` for more than 8 loads), placed at their centroid. The driver on the critical path then sees less capacitance.

```
batch = all candidates; apply; re-time
if better (TNS up and WNS not worse, or WNS up and TNS within 2 %): keep
else: undo; try the worst quarter only; keep or undo
```

Repair stops when a round keeps nothing, or after 12 rounds. Then the design is placed again, which legalises the bigger cells and the new buffers.

**Why batches:** fixing one path at a time with a re-time after each (as OpenROAD's `repair_timing` does) costs a timing run per fix. A batch with a fall-back to the worst quarter takes a handful of timing runs per round, however large the design.

On the 13k-cell ALU, the slow-corner WNS before routing went from −3.9 ns to −1.4 ns: 563 cells sized up and 235 isolation buffers.

## Timing-driven global routing

Just before global routing the design is timed once more, and each net's criticality (floored at 0.05 for any critical net) is passed to the router ([22](22_global_routing.md)):
- **order:** critical nets are routed first, the most critical first, so they get the direct routes
- **cost:** each gcell edge costs a critical net `crit × 2` more, so it takes fewer detours, and other nets give way in the negotiation

## Combined result

On the ALU, measured after routing at the slow corner:

| Run | WNS | Failing endpoints | Run time |
|---|---|---|---|
| none of the above | −6680 ps | 57 | 179 s |
| timing-driven placement and routing | −4491 ps | 49 | 218 s |
| plus setup repair | **−1632 ps** | **24** | **92 s** |

The last run is also the fastest, because its placement was easier to route.

## Congestion repair

After global routing, each gcell's congestion is the worst `use / capacity` of its four edges. If the overflow is above 0.2 % of the gcell edges:

```
for round 1..3:
    for each cell in a gcell with congestion r > 1:
        inflation ×= 1 + min(1, 2(r − 1))          (at most 3)
    place again (inflated cells count for more area when spreading); rebuild the clock tree; refill
    global route again
    if overflow did not drop: undo this round and stop
```

- **Why inflation:** the spreader then gives crowded regions fewer cells, while the rest of the design keeps its placement. This is the measured, local form of "routability-driven placement", with no assumption about what kind of logic is congested.
- **The 0.2 % threshold:** a small overflow clears unevenly in negotiation, and detailed routing absorbs it. Re-placing a whole design for a dozen overflows costs more than it saves.

## The early stop in global routing

Negotiation stops early when the overflow is significant (more than 0.2 % of the edges) and either:
- it fell less than 3 % over the last 8 rounds (stalled), or
- at its rate over those 8 rounds, it cannot reach zero in the rounds left (hopeless)

Congestion repair (or the detailed router) then takes over, instead of spending up to an hour on rounds that cannot converge.
