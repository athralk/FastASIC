# 11. Bit-parallel logic simulation

Files: `src/simulator.cpp`, `src/aig.cpp` (`simulateAig`).

**Problem:** evaluate a netlist on many input patterns quickly. It is used to find differences between two designs before any SAT call, to confirm every SAT counterexample, and for `--equiv-method sim`.

## Method: 64 patterns per pass

Every net carries a 64-bit word. Bit i of every word belongs to pattern i, so one pass over the netlist evaluates 64 patterns with ordinary bitwise instructions:

```
AND: w = a & b      OR: w = a | b      XOR: w = a ^ b      NOT: w = ~a
```

Gates are evaluated in **topological order**, so each gate's fanins are ready when it is reached. On an AIG, the order is simply index order, and an edge's inversion is an XOR with all-ones.

## Pattern generation

- **Exhaustive (up to 20 inputs):** pattern number p = word × 64 + bit. Input i < 6 takes bit i of p. That is the same fixed mask in every word: 0xAAAA…, 0xCCCC…, 0xF0F0…, and so on. Inputs ≥ 6 are constant within a word and change from word to word. 2²⁰ patterns take 16,384 passes.
- **Random (more inputs):** each input gets random 64-bit words from a fixed-seed generator, so runs are reproducible. The equivalence checker starts with 16 words, which is 1,024 patterns.

## Comparing two netlists

1. Both designs are driven with the **union** of their inputs. An input that one side ignores is still a free variable.
2. Outputs are matched by name, and `out_a ^ out_b` is computed per word.
3. The first set bit is the first failing pattern. It is reported as a counterexample: the input values and both outputs.

## In the flow

- `--equiv-method sim` uses simulation instead of SAT. It is exhaustive (a proof) up to 20 inputs and sampled above that. It finishes on large multipliers where SAT struggles.
- The SAT checker runs a short random simulation first. Most real bugs show up there, with no SAT call at all.
- Every SAT counterexample is **replayed** on the original gate netlists. A disagreement would be a bug in the checker, and it is reported as an error, never as a wrong answer.
