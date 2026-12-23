# 4. Memories and SRAM inference

File: `src/elaborator.cpp` (`inferSrams`, `resolveSrams`). Options: `--no-sram-infer`, `--macro-lib`.

A Verilog memory `reg [W-1:0] mem [0:N-1]` can become either:
- **flip-flops**: N × W registers, a decoder per write and a multiplexer tree per read
- **an IHP SRAM macro** (`RM_IHPSG13_1P_*` one-port or `RM_IHPSG13_2P_*` two-port): one hard block with its own layout and timing

A large memory is far smaller as an SRAM: a 256 × 32 macro (416.64 × 118.78 µm, about 49,500 µm²) is about 8× smaller than its 8,192 flip-flops (about 49 µm² each). But an SRAM behaves differently: its read data appears one clock after the address, and a one-port SRAM cannot read and write in the same cycle. So FastASIC only swaps when it can show the behaviour stays the same.

## Step 1: is an SRAM smaller?

The flip-flop cost is `N × W × area(dfrbpq_1)`. Among the PDK's macros for the corner, it picks the smallest one with:
- at least N words and at least W bits
- area below that flip-flop cost

This is done separately for one-port and two-port macros. If none qualifies, the memory stays as flip-flops, with a note saying why.

## Step 2: is the memory used the way an SRAM works?

It scans every `always` block for the memory's accesses. All of these must hold, otherwise the memory stays as flip-flops with the reason printed:

| Rule | Why |
|---|---|
| exactly one write, a whole-word non-blocking `mem[addr] <= d`, not inside a loop | an SRAM port writes one whole word per cycle |
| exactly one read, a non-blocking `q <= mem[raddr]` into a register exactly one word wide | an SRAM's read data comes out registered. Its output **is** that register. |
| both in rising-edge blocks on the same clock, without a reset | the macro has one clock edge and no reset on its data |
| no other use of the memory (no asynchronous read, `assign x = mem[i]`) | that would need the data in the same cycle |
| addresses that cannot point past the last word, when N is not a power of two | the SRAM would wrap where the RTL reads 0 |

## Step 3: one port or two?

A one-port SRAM shares its address between the read and the write. With both enables high it **writes through**: the read returns the new data. The RTL `q <= mem[a]` returns the **old** data. So one port is only correct if the read and the write never happen in the same cycle.

This is proven, not assumed. The read condition `rcond` and the write condition `wcond` are gate nodes (from the symbolic execution of the blocks). The SAT-based equivalence checker ([12_equivalence.md](12_equivalence.md)) proves `wcond & rcond ≡ 0`.
- **Proven, and both use the same address:** a one-port macro, with `MEN = wcond | rcond` and `WEN = wcond`.
- **Otherwise:** a two-port macro. The write goes on port A, the read on port B. On a same-address collision it returns the old data, as the PDK's model does.
- **No two-port macro fits:** an error explaining the collision.

## Step 4: wiring the macro

The macro becomes a black-box instance named after the memory:
- **Address, data and enable pins** are driven by the gates that drove the RTL's write and read. The address is zero-extended to the macro's width.
- **Unused bits** (a 24-bit word in a 32-bit macro) are tied off.
- **The read register's Q bits** become the macro's output pins. The register itself disappears.
- **Pins with fixed values:** clocks are tied to the memory's clock, `DLY` to 1, and BIST pins to 0.

Like every macro, it cuts the netlist (outputs are inputs of the logic graph, inputs are roots), so synthesis and equivalence checking work around it.

## Checking it

`tests/infer/` has memories of each kind. Each one is co-simulated (iverilog, `tests/cosim_sram.sh`) using IHP's own functional model of the SRAM. A planted bug (the read enable forced high) must fail. Yosys's proof in `tests/yosys_equiv.sh` uses a stand-in model of the macro, so the wiring around it is checked too.
