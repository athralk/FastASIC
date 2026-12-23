# 5. Logic representation and optimization: gate forest, AIG, balancing, NAND/INV, strash

Files: `include/gate_forest.hpp`, `src/aig.cpp`, `src/balance.cpp`, `src/mapper.cpp`, `src/optimizer.cpp`, `src/netlist_utils.cpp`.

After elaboration the design is a gate forest (a DAG of single-bit gates, cut at registers and macros). This stage reshapes it before technology mapping. FastASIC checks each step against the elaborated design with SAT; see [12_equivalence.md](12_equivalence.md).

```
gate forest ──► balancing ──► NAND2 + INV form ──► optimizer (strash, constants, inversions) ──► AIG ──► cut mapper
```

## The two representations

**Gate forest** (`GateNode` objects with shared pointers): gates of any type (AND, OR, XOR, NOT, NAND, NOR, XNOR, BUF, constants), plus `INPUT`, `OUTPUT` and `ASSIGN` nodes that carry names. This is easy to build and keeps net names for the output netlist.

**And-Inverter Graph (AIG)** (`aig.cpp`), the form ABC and most formal tools use:
- every node is a 2-input AND
- inversion is a flag on an edge, so NOT gates are free
- an edge is a **literal** `2 × node + complemented`; literal 0 is false and literal 1 is true
- nodes live in one array, and a node's fanins always have smaller indices, so index order is a topological order and any pass is a linear scan

**Structural hashing.** Building a node first looks up `(min(a, b), max(a, b))` in a hash table and returns the existing node if there is one. It also simplifies on the spot:
- `a & 0 = 0`, `a & 1 = a`
- `a & a = a`, `a & ¬a = 0`

So two identical sub-circuits are always one node. When both designs of an equivalence check are put into one AIG, their shared logic merges without any proof.

XOR costs three AND nodes: `a ^ b = ¬(a & b) & ¬(¬a & ¬b)`.

## Balancing (`balance.cpp`)

**Problem.** Source code often writes `x0 ^ x1 ^ x2 ^ ... ^ x21`. Parsed left to right, that is a chain 21 gates deep.

**Method:** for each maximal chain of one associative gate type (AND, OR or XOR) whose inner gates have no other readers:
1. Collect its operands.
2. Put them in a min-heap keyed by **logic depth**.
3. Repeatedly pop the two shallowest, combine them with one gate, and push the result back with depth `max + 1`. This is Huffman's algorithm with depth as the weight.

**Result:** the depth becomes the minimum possible given the operands' arrival depths (⌈log₂ n⌉ when they all arrive together). The gate count is unchanged. A 22-input XOR goes from 21 levels to 5. Gates read by something else are not merged into a chain, so no logic is duplicated. ABC's `balance` does the same on AIGs.

## NAND2 + INV form (`mapper.cpp`)

Every gate is rewritten with 2-input NANDs and inverters:

| Gate | Rewrite |
|---|---|
| AND(a, b) | NOT(NAND(a, b)) |
| OR(a, b) | NAND(NOT a, NOT b) (De Morgan) |
| NOR, XNOR | NOT of OR, XOR |
| XOR(a, b) | t = NAND(a, b); NAND(NAND(a, t), NAND(b, t)): 4 NANDs, the textbook form |
| BUF | a wire |
| wide gates | trees of 2-input ones |

Results are **memoized per source node**, so shared logic stays shared. Without this, every reconvergent path would duplicate its whole fanin cone, which grows exponentially. `-o` without `--map` writes this netlist.

## Optimizer (`optimizer.cpp`)

One pass over the netlist in topological order, rebuilding every gate through a structural hash table:
- **Structural hashing (strash):** NAND(a, b) and NAND(b, a) hash the same, because commutative fanins are sorted by id. Identical logic feeding different outputs is shared.
- **Constant propagation:** NAND(x, 0) = 1, NAND(x, 1) = NOT x, NOT(const) = const.
- **Double inversion:** NOT(NOT x) = x.
- **Complement patterns:** NAND(x, NOT x) = 1.
- **Wires and buffers** used as fanins are looked through.

**Determinism.** The operands are optimised in a fixed order, because that order decides their ids, the ids decide the fanin order, and the fanin order decides which NAND pin each signal uses. The output is identical from run to run, whatever the compiler does with argument evaluation order.

Output roots keep their identity (an `OUTPUT` node with the port's name), even when their logic is shared with another output.

## Utilities (`netlist_utils.cpp`)

- **Combinational loop check:** a depth-first search that marks nodes "on stack". Reaching a node still on the stack means a loop.
- **Gate counts by type:** for the reports.

## Why not more optimization?

The cut mapper ([06_cut_mapping.md](06_cut_mapping.md)) matches by **function**, not structure. It sees through most of what heavier rewriting (ABC's `rewrite`, `refactor`) would find locally. So this stage stays light and fast. It runs in milliseconds on 100k-gate designs.
