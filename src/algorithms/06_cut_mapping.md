# 6. Technology mapping by cuts and Boolean matching (the default mapper)

File: `src/cut_mapper.cpp`. Options: `--map area|delay`, `--mapper cut` (default).

**Problem:** cover the logic with real sg13cmos5l cells (`nand2_1`, `a21oi_1`, `xnor2_1`, `mux2_1`, ...) so that total area (or delay) is as small as possible, while computing exactly the same function. This is the approach of ABC's `amap`/`&nf` mappers.

```
AIG ──► k-feasible cuts with truth tables ──► Boolean matching against every cell ──►
dynamic programming (area flow or arrival) ──► area recovery ──► cover ──► cell netlist
```

## 1. Cuts

A **cut** of node n is a set of nodes (its **leaves**) such that every path from the inputs to n passes through a leaf. So n is a function of the leaves alone. A cut is **k-feasible** if it has at most k leaves. Here k = 6 (`kMaxLeaves`), because every sg13cmos5l logic cell has at most 6 inputs (`mux4_1`).

**Enumeration, bottom-up in topological order:**

```
cuts(input) = { {input} }
cuts(n = a AND b) = { {n} } ∪ { A ∪ B : A ∈ cuts(a), B ∈ cuts(b), |A ∪ B| ≤ 6 }
```

**Truth tables.** Each cut carries n's truth table over its leaves, as a 64-bit word (2⁶ = 64 rows). A 6-input table fits exactly in one `uint64_t`. Combining two cuts:
1. **Expand** each child's table onto the merged leaf list. This is a bit permutation; leaves are kept sorted, so it is a merge.
2. Apply the edge inversions (XOR with all-ones).
3. AND the two tables.
4. **Minimise:** drop leaves the function does not depend on. For each variable v, compare the table's two halves where v = 0 and v = 1.

**Priority cuts.** A node can have thousands of cuts. Only the best 8 (`kPriorityCuts`) by cost are kept, plus the trivial cut {n} for the node's readers to use. This is the priority-cut method of Mishchenko et al. It bounds memory and time with almost no loss in quality.

## 2. Boolean matching

**Library preprocessing, done once:**
1. Each cell's Liberty function (`"!(A1&A2 | B1)"`) is compiled into a tiny stack program.
2. The program is evaluated on truth tables: variable i is the standard 64-bit pattern of input i. This gives the cell's own table in one pass.
3. For **every input permutation and every input inversion**, the permuted table is computed and stored in a hash map: `(leaf count, truth table) → cells, with the pin order and inversions`.
4. For each function, only the **smallest** cell and the **fastest** cell are kept.

**Match:** a cut matches a cell when their tables are equal. This is **functional** matching. It does not matter how the logic happens to be built in the AIG. A full adder's carry written as `ab | c(a ^ b)` or as a majority vote matches the same cell. Leaf inversions that the cell does not absorb are paid for with inverters.

**Typical delay of a cell**, used in delay mode: its worst arc in the Liberty tables at a 60 ps input slew, driving about 6 fF (two average inputs).

## 3. Choosing the cover: dynamic programming

For every node and **both polarities** (n and ¬n), the mapper keeps the best way to produce it:

```
best[n][p] = min over cuts c of n, over cells m matching c (in polarity p):
             cost(m) + Σ over leaves l of best[l][polarity needed at l]
```

If one polarity has no direct match, it is the other polarity plus an inverter (`relaxInverter`).

**Area mode: area flow.** Shared logic would be counted once per reader by plain area sums, so its cost is split among its readers:

```
areaflow(n) = (area(cell) + Σ areaflow(leaves)) / fanout_estimate(n)
```

**Delay mode: arrival time.**

```
arrival(n) = delay(cell) + max over leaves arrival(leaf)
```

Area breaks ties.

## 4. Area recovery

The first cover uses estimated fanouts. Three more passes improve it:
1. **Real fanouts:** the cover is recomputed with each node's actual number of readers in the chosen cover.
2. **Exact area recovery (reference counting):** for each node of the cover, in topological order:
   1. temporarily *dereference* its current implementation. Every leaf whose reference count drops to 0 is freed recursively, and the freed area is summed.
   2. try each alternative, *referencing* it. Count the area that comes into existence: leaves already used by others cost nothing.
   3. keep the alternative that adds the least area.
   
   This is ABC's "exact local area", and it removes most of the duplication that area flow leaves.
3. **Delay mode:**
   1. compute the cover's critical arrival time (the target)
   2. propagate **required times** backwards: `required(leaf) = required(n) − delay(cell)`
   3. run exact area recovery, accepting only alternatives that still meet each node's required time
   
   The critical path keeps its fast cells, and everything with slack gets small ones.

## 5. From cover to cells

The netlist builder walks the cover from the outputs. It instantiates each chosen cell with its pins connected to the leaves' nets (following the stored permutation), and adds inverters where a leaf is needed in the other polarity. Shared inverters are created once per net. See [08_netlist_buffering.md](08_netlist_buffering.md).

## Complexity and results

The run time is linear in the AIG size × the number of cuts per node (≤ 9) × the matches per cut. Every mapping is proved equivalent to the RTL by SAT (or by simulation with `--equiv-method sim`).
