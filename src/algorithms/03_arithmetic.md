# 3. Arithmetic: adders, multipliers, dividers, shifters, comparators

File: `src/elaborator.cpp` (the gate-building section). Chosen with `--adder` and `--map delay`.

Arithmetic is built as gates directly in the elaborator, not left for a later pass. Each operator has a fixed structure that is known to be good, and the mapper then picks cells for it.

## Addition and subtraction

**`a - b`** is built as `a + ~b + 1`: invert b and use the carry-in. **Multi-operand sums** (`a + b + c + d`) are flattened. A 1-bit term becomes the carry-in of the first adder instead of costing a second carry chain (as Yosys's `alumacc` does). A signed 1-bit term is not used this way, because it would need sign extension.

Four adder structures (`--adder`):

| Adder | Depth (n bits) | Gates | Method |
|---|---|---|---|
| **ripple** (default with `--map area`) | n | ~5n | a chain of full adders: `s = a ^ b ^ c`, `c' = ab | c(a ^ b)` |
| **Brent–Kung** | 2 log₂ n | ~10n | prefix tree up, then down |
| **Sklansky** (default with `--map delay`) | log₂ n | ~(n/2) log₂ n | divide and conquer: each half's prefix, then the upper half combines with the lower half's last group |
| **Kogge–Stone** | log₂ n | ~n log₂ n | every level combines position i with i − 2^k |

**Parallel prefix in general.** Each bit position gives a generate `g = a & b` and a propagate `p = a ^ b`. The carry into position i+1 is the "group generate" of positions 0..i, computed with the associative operator

```
(g, p) ∘ (g', p') = (g | p & g',  p & p')
```

Because ∘ is associative, all n prefixes can be computed in log₂ n levels, in different shapes (the three trees above trade depth for gate count and fanout). The sum bit is `s_i = p_i ^ G_{i-1}`. The carry-in, if there is one, enters as position −1.

## Comparisons

- **`a == b`:** XNOR per bit, then a balanced AND tree.
- **Unsigned `a >= b`:** the carry out of `a + ~b + 1`. Only the carry is built, as a balanced reduction of the (g, p) pairs (log depth), not a full adder.
- **Signed comparisons:** flip both sign bits, then compare unsigned. This maps two's complement order onto unsigned order.
- `<`, `>` and `<=` are built from the same carry, with the operands swapped or the result inverted.

## Multiplication: Booth + Dadda + final adder

`a * b` modulo 2^width is built in four steps:

1. **Trim extension bits.** Operand bits that only repeat the sign bit (or are zero extension) carry no information and are dropped. So a 16 × 16 multiply in a 32-bit context costs a 16 × 16 multiplier, not 32 × 32.
2. **Radix-4 (modified) Booth recoding.** The multiplier b is read 3 bits at a time, overlapping by one: (b₂ᵢ₊₁, b₂ᵢ, b₂ᵢ₋₁). Each triple selects one of {0, ±a, ±2a}. This halves the number of partial-product rows (n/2 + 1 instead of n). A negative selection is the inverted row plus a 1 added in its lowest column. Every row's sign extension is replaced by inverting its sign bit and adding one constant row (the standard "sign extension prevention" trick), so no row is wider than needed.
3. **Constant folding of the constant row.** Constant ones in a column are paired and carried into the next column without any adder.
4. **Dadda tree.** The columns of partial-product bits are reduced to at most two rows. Dadda's sequence of target heights is d = 2, 3, 4, 6, 9, 13, 19, … (each is ⌊1.5 × previous⌋). At each stage, every column taller than the next d gets exactly enough full adders (3 bits → 2) and half adders (2 → 2) to come down to d. Dadda uses the fewest adders among Wallace-style trees.
5. **Final adder.** The last two rows are added by the chosen carry-propagate adder (`--adder`).

## Division and modulo

- **By a power of two (unsigned):** `a / 2^k` is a right shift, and `a % 2^k` is the low k bits. These cost no gates.
- **Between constants** (parameters, widths, loop bounds): computed exactly at elaboration time. The method is long division from the high bits down, using only the divisor's significant bits: subtract it wherever it fits, and set the quotient bit. Signed operands are made positive first and the signs fixed afterwards. Dividing by zero is an error.
- **Anything else** (a variable divisor, or a signed dividend over a power of two): there is no divider circuit yet. It is reported as `'/' is only supported between constants, or unsigned by a power of two`. Write the divider explicitly (for example a sequential one) if the design needs it.

## Shifts

**Variable shift: logarithmic barrel shifter.** Stage k shifts by 2^k when bit k of the amount is set, through one row of 2:1 muxes. An n-bit shift by an m-bit amount costs m stages of n muxes. Bits shifted in are 0, or the sign bit for `>>>` on a signed value. An amount larger than the width gives 0 (or all sign bits).

**Constant shift:** rewiring, no gates.

## Why it is done here

Building arithmetic in the elaborator gives the later passes known-good structures. The cut mapper then finds full-adder and XOR cells inside them by matching truth tables. The SAT checker proves every result equivalent, and so does Yosys in the tests, against its own reading of the RTL. Multipliers are too hard for SAT; for them the tests use exhaustive co-simulation (iverilog), and FastASIC's own check falls back to SAT sweeping (see [12_equivalence.md](12_equivalence.md)).
