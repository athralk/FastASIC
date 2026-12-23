# 2. Elaborator: from syntax tree to a bit-level gate netlist

File: `src/elaborator.cpp`. Output types: `include/gate_forest.hpp`.

The elaborator works out what the Verilog means. Its output is a **gate forest**: a directed acyclic graph (DAG) where:
- every node is one single-bit gate (AND, OR, XOR, NOT, MUX built from these, constants, inputs)
- every root is an output bit, the next state of a register, or an input pin of a hard macro

Everything after this point only ever sees single-bit gates.

```
Module trees ──► parameters ──► generate unrolled ──► nets declared ──► assigns, always blocks,
instances (recursive) ──► SRAM inference ──► clock/reset tracing ──► dead-logic removal ──► Design
```

## The representation: cut at every register

A flip-flop would make the graph cyclic. So the netlist is **cut** at every register:
- its output Q becomes an `INPUT` node with the register's name (`acc[3]`)
- its next state D becomes an extra root, `acc[3]$next`
- the clock and the asynchronous reset are stored beside the graph, not in it

Hard macros (SRAMs, and standard cells written in the RTL) are cut the same way:
- each output pin bit is an input node `inst.PIN`
- each input pin bit is a root `inst.PIN$in`

Thanks to this, every later pass (optimizer, mapper, simulator, SAT checker) works on pure combinational logic.

## Step by step

### 1. Parameters and constant expressions

Parameters are evaluated in declaration order, with any `#(...)` override of the instance. A constant expression (a range `[W-1:0]`, an index, a shift amount, a `for` bound) is evaluated by the same expression code as logic, then required to come out as constants. So any operator works in a constant expression, including functions called on parameters.

Signed and integer parameters are 32-bit signed unless sized. A parameter select with a variable index (`KEY[8*i +: 8]` inside a loop) evaluates the parameter as a constant wire.

### 2. Generate blocks are unrolled first

`generate for/if/case` is expanded into ordinary items before anything else is elaborated:
- a `for` runs with the genvar bound to each value
- an `if`/`case` keeps only the chosen branch

Names inside get the scope prefix (`stage[3].sum`), as Yosys names them. After this step the module is flat Verilog with no generate left.

### 3. Nets and bit-blasting

Every `wire`, `reg` and port becomes a vector of bit nodes. Bits are stored by position: bit 0 is the least significant, whether the declaration is `[7:0]` or `[0:7]`. An index is turned into a position through the declared range, so `x[0]` of a `[0:7]` vector is position 7.

### 4. Expressions to gates: Verilog's width rules

This is the part that most often goes wrong in synthesis tools, so it follows the standard (IEEE 1364-2005 §5.4) exactly:
1. **Self-determined width:** each expression has a natural width (table 5-22). `a + b` is the larger operand, a comparison is 1 bit, `{a, b}` is the sum of the widths.
2. **Context width:** in an assignment, the operands of arithmetic and bitwise operators are first extended to the width of the whole context, then the operation is built. This is why `assign {carry, sum} = a + b;` keeps the carry.
3. **Signedness:** an expression is signed only if every operand is signed. Signed operands are sign-extended, comparisons become signed, and `>>>` shifts in the sign bit.
4. Comparison operands are sized to each other, not to the context.

Gates are built with light constant folding (`x & 0 = 0`, `x | 1 = 1`, `x ^ x = 0`), so the netlist starts small. Wide AND, OR and XOR reductions are built as balanced trees.

Arithmetic (`+`, `-`, `*`, `/`, `%`, shifts, comparisons) has its own document: [03_arithmetic.md](03_arithmetic.md).

### 5. Variable selects

| Construct | Method |
|---|---|
| `x[i]`, i variable (read) | a decoder `i == k` for every legal k, then an OR of `(i == k) & x[k]`. An index outside the range reads 0. |
| `x[base +: W]` (read) | the same, one candidate window per legal base |
| `mem[i]` (read) | the same, one candidate word per address |
| `x[i] = v` (write) | for every bit k: `x[k] = (i == k) ? v : x[k]` |
| `x[base +: W] = v` (write) | each candidate window writes its bits under `base == value`. A window partly outside the range writes only the bits inside it. |

### 6. `always` blocks: symbolic execution

An `always` block is not turned into gates statement by statement. It is **run symbolically**. An environment maps each variable to the gate node holding its current value, and the statements update that map:

| Statement | Effect on the environment |
|---|---|
| `x = e` (blocking) | `env[x] = gates(e)`, so later statements read the new value |
| `x <= e` (non-blocking) | recorded and applied at the end of the block, so later statements read the old value |
| `if (c) A else B` | run A on a copy of env, run B on another copy, then merge: `env[x] = c ? envA[x] : envB[x]` for every x that differs |
| `case (s)` | every item becomes a condition `s == label` (`casez`/`casex` ignore `?`/`z`/`x` bits). The items become a priority chain of muxes in source order, and `default` matches last. |
| `for` | unrolled: the loop variable is a constant in each iteration |
| function or task call | the body is run the same way with the arguments bound (inlined). Locals shadow module signals during the call. |

**Mux collapsing.** Nested ifs that share a fallback branch are merged into one mux with an AND-ed condition. For example, `c ? (d ? x : f) : f` becomes `(c & d) ? x : f`. A long enable chain on a register then costs one mux, not one per level.

**Combinational block** (`always @*`): a variable assigned on some paths but not others would need a latch. It is reported as an error, with the variable's name. The exception is a block's own named-block temporaries, which nothing reads after the block.

**Clocked block** (`always @(posedge clk or negedge rst_n)`):
- **Reset:** an asynchronous reset is recognised from the usual shape, an `if (!rst_n)` or `if (rst)` at the top of the block whose polarity matches the edge in the sensitivity list. The values in that branch become the registers' reset values, which must be constants.
- **Unassigned paths:** a register not assigned on some path keeps its value. Its initial env value is its own Q.
- **No reset value:** a register the reset branch does not assign has no reset. It keeps its value while reset is active, as in Yosys.

**`initial` blocks:**
- When nothing else writes their targets, they are constants: a ROM table, elaborated like a combinational block.
- When they set registers that are written elsewhere, they only give FPGA power-up values. These are ignored with a note, because an ASIC flip-flop has no power-up value.

### 7. Hierarchy: flattening

Each instance is elaborated recursively, with its own parameter overrides and the prefix `instance.`:
- its input ports become nets driven by the parent's connection expressions
- its output ports drive the parent's nets

The result is one flat netlist with names like `u_core.u_alu.sum[3]` (Yosys's convention). A module instantiating itself is an error.

An instance of a module that is defined nowhere is looked up:
- among the PDK's SRAM macros (`RM_IHPSG13_*`), loaded from their Liberty files
- among the sg13cmos5l standard cells

Either kind becomes a black box with the Liberty's pins. It is cut as described at the top and kept untouched to the end. Anything else is `unknown module`.

### 8. Memories

Small memories become flip-flops plus read multiplexers. Large ones may become SRAM macros; see [04_memories_sram.md](04_memories_sram.md).

### 9. Clock and reset tracing

Every live register's clock and reset must come straight from a top-level input. The tracer follows:
- instance ports upwards
- plain 1-bit wires, including Hardcaml's `assign _77 = clk;`

A clock derived through logic (a gated or divided clock) is rejected, because the rest of the flow assumes a clean clock net.

### 10. Dead logic removal

Starting from the outputs (and macro inputs), the elaborator marks every register that can reach them, directly or through other registers. It keeps going until nothing new is reached (a fixed point). Unmarked registers are deleted with their logic, as Yosys's `opt_clean` does. The clock check runs only on live registers. So a pipeline stage that a parameter bypasses can have any clock.

## Checks

The elaborator reports the following as errors, each with the line number:
- undeclared names
- several drivers on one bit
- an output never driven
- an instance input left unconnected
- a combinational loop (found by DFS: reaching a node still on the stack)
- a latch in a combinational block
- a derived clock
- a width or memory size over the limits (`kMaxWidth`, and 2^24 bits for one memory)
