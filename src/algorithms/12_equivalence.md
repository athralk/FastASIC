# 12. Combinational equivalence checking (CEC)

File: `src/cec.cpp`. Uses [the AIG](05_logic_optimization.md), [the SAT solver](10_sat_solver.md) and [simulation](11_simulation.md).

**Problem:** prove that two designs compute the same function for every input, or find an input where they differ. FastASIC runs this after every synthesis step ("original vs mapped", "original vs optimized", "original vs cells"). `--equiv a.v b.v` compares two designs.

Because both designs are cut at registers and macros, the question is combinational:
- registers are matched **by name**: register r's output is the same input on both sides, and r's next state is an output to compare
- clocks and resets are compared separately, as data (same clock, same edge, same reset and reset value)
- macros and kept cells are matched by instance name, and their pins are compared like registers

## Method

```
1. build one AIG with both designs (inputs shared by name)          → identical logic merges
2. random simulation, 1024 patterns                                 → most differences found here
3. per output pair, smallest cone first: SAT "can x ≠ y?" with a small conflict budget
       proven equal → add x ↔ y as clauses (helps the next pairs)
       counterexample → replay in the simulator, report
       budget exceeded → step 4
4. SAT sweeping on the hard cones, then prove those pairs without a budget
```

### 1. One shared AIG

Both designs go into **one** structurally hashed AIG. Inputs with the same name become the same node. So every piece of logic built the same way in both designs becomes the *same node*, and its equality needs no proof at all. After a light synthesis step, most outputs are literally the same literal ("17 structural" in the report).

### 2. Simulation first

1,024 random patterns are run on the AIG. Any output pair that differs on some pattern is a real difference. It is confirmed by replay and reported without SAT.

### 3. Miter questions with incremental SAT

For each remaining pair (x, y): is `x XOR y = 1` satisfiable?
- **Tseitin encoding on demand:** an AIG node n = a ∧ b becomes three clauses, (¬n ∨ a), (¬n ∨ b), (n ∨ ¬a ∨ ¬b), added the first time any question needs n. The solver only ever sees the **cones of influence** of the outputs asked about.
- **One incremental solver for all questions:** each miter is asked under an assumption, so the clauses learned for one output stay and help the others.
- **Smallest cones first:** small outputs are proven first. Each proven pair is added back as `x ↔ y`, so bigger outputs built on top of them reuse the result.
- **Budget:** each question first gets a small conflict limit. That is enough for nearly every design.

### 4. SAT sweeping for the hard ones

Two differently built multipliers are hopeless for plain SAT: there is no internal structure in common to reason about. **SAT sweeping** (fraiging) creates that structure:
1. Simulate and record each internal node's 64-bit signature.
2. Group nodes whose signatures are equal or complementary. These are candidate equivalences.
3. Bottom-up, prove each candidate pair with a small budget. Every proven pair is merged: added as clauses.
4. The output proofs then only have to cross small gaps between already-merged points.

A mapped 16 × 16 multiplier checks in under half a second this way, instead of a minute. Pairs that still resist are proven without a budget.

### 5. Counterexamples are checked

A SAT model gives input values. Inputs outside every encoded cone are free and set to 0. The pattern is replayed on **both original gate netlists** with the simulator, and must make them differ. So a bug in the encoding cannot produce a false "not equivalent".

## Output

`PASS (SAT proof, 172 outputs: 169 structural, 3 by SAT, 0 internal merged, 24 AIG ANDs, 16 conflicts, 0.4 ms)`:
- **structural:** outputs that were the same AIG literal
- **by SAT:** outputs proven by the solver
- **internal merged:** pairs found by sweeping
- **conflicts:** the solver's total work

## Uses beyond synthesis

The elaborator uses the same checker to prove that an SRAM's read and write never happen together ([04_memories_sram.md](04_memories_sram.md)).

## Independent checks

In the tests, Yosys proves our netlists against *its own* reading of the RTL (`tests/yosys_equiv.sh`). This guards against a shared misunderstanding of Verilog, which no self-check can catch. iverilog co-simulation covers multipliers and SRAMs (`tests/cosim.sh`).
