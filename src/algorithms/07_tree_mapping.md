# 7. Technology mapping by tree covering (`--mapper tree`)

File: `src/tech_mapper.cpp`.

This is the older mapper, kept as a reference and for teaching. It is Keutzer's DAGON algorithm, the one taught in Cornell ECE 6745. The default [cut mapper](06_cut_mapping.md) gives smaller results, because it matches by function instead of structure.

## Idea

- **Subject graph:** the optimised NAND2 + INV netlist from [05](05_logic_optimization.md).
- **Patterns:** every library cell is described as a small NAND2/INV tree. For example:

| Cell | Pattern |
|---|---|
| `inv_1` | INV(a) |
| `nand2_1` | NAND(a, b) |
| `and2_1` | INV(NAND(a, b)) |
| `nor2_1` | INV(NAND(INV a, INV b)) |
| `a21oi_1` | INV(NAND(NAND(a1, a2), INV b1)) |
| `mux2_1` | NAND(NAND(INV s, a0), NAND(s, a1)) |
| `xor2_1` | NAND(NAND(a, n), NAND(b, n)) with n = NAND(a, b) |
| `nor3_1` | NAND(INV a, INV(NAND(INV b, INV c))) |

There are 22 patterns in all: inverters, NAND/NOR/AND/OR from 2 to 4 inputs, AOI/OAI, XOR, XNOR, MUX2, and the `b` cells with an inverted input.

## Method

1. **Split the DAG into trees.** A node read by several gates is a **tree root**: it is mapped on its own, and a pattern may not swallow it. Otherwise its logic would be duplicated into every reader. The exception is the shared NAND inside the XOR pattern, which is part of the cell.
2. **Match** every pattern at every node. Walk the pattern and the subject graph together. A pattern leaf binds to whatever subject node is there, and `INV(x)` in a pattern also matches an inverter node.
3. **Dynamic programming, bottom-up:**

   ```
   cost(n) = min over patterns P matching at n:  cost(P's cell) + Σ cost(leaves of P)
   ```

   - **Area mode:** the cost is cell area.
   - **Delay mode:** the cost is the arrival time, `delay(cell) + max arrival(leaves)`, with area as the tie-breaker. A cell's delay is its worst Liberty arc at a 60 ps input slew driving about 6 fF.
4. **Inverter duplication.** A pattern may absorb a shared inverter: the cell builds its own inversion, and the shared inverter is only instantiated if some other gate still uses it.
5. **Cover from the outputs:** follow the best choice from each root down to its leaves, and instantiate the cells.

## Limits

Tree covering is optimal *within each tree*. But:
- It cannot see across tree boundaries, so a cell that would span a shared node is never used.
- It matches **structure**, so the same function built differently is missed.

The cut mapper has neither limit, which is why it is the default.
