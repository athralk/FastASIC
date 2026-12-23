# 10. The SAT solver (CDCL)

Files: `src/cdcl_solver.cpp`, `include/sat_solver.hpp`. Tested against brute force by `tests/sat_fuzz.cpp`.

**Problem:** given a Boolean formula in conjunctive normal form (an AND of clauses, each an OR of literals), find an assignment that makes it true, or prove there is none. Equivalence checking and SRAM port inference both reduce to this.

The solver is a **conflict-driven clause learning** (CDCL) solver in the style of MiniSat and Glucose. It sits behind the IPASIR interface, the SAT competition's standard incremental API (`add`, `assume`, `solve`, `val`, `failed`). So CaDiCaL or MiniSat could be dropped in behind the same calls.

## The main loop

```
loop:
    conflict = propagate()                     # unit propagation
    if conflict:
        if at decision level 0: return UNSAT
        learned, level = analyze(conflict)     # first-UIP clause
        backjump to level; add learned; assert its UIP literal
        bump activities; maybe restart; maybe reduce the learned clauses
    else:
        if every variable is assigned: return SAT
        pick a variable (VSIDS) and a value (saved phase); new decision level
```

## Data structures

- **Literals** are `2 × var + negated`, so negation is `x ^ 1` and a literal indexes arrays directly.
- **All clauses live in one contiguous `uint32_t` arena:** `[size][lbd << 2 | deleted << 1 | learned][literals...]`. Clauses are referenced by offset. This is cache friendly, with no per-clause allocation.
- **Two watched literals per clause.** A clause only needs attention when one of its two watched literals becomes false. Each watch also caches a **blocker** literal: if the blocker is true, the clause is satisfied and is skipped without touching its memory. **Binary clauses** are stored only in the watch lists and never touch the arena.

## Unit propagation

For each newly false literal ¬x, walk the watch list of x:
1. If the blocker is true, skip the clause.
2. Otherwise keep the false literal in position 1, then look for another literal that is not false to watch instead.
3. If there is none, the clause is **unit**: the other watch is forced true, with this clause as its reason. If that watch is already false, the clause is a **conflict**.

## Conflict analysis: first UIP

Starting from the conflicting clause, resolve with the reasons of the current level's literals, most recently assigned first. Stop when exactly one literal of the current decision level remains: the **first unique implication point**. The learned clause is that literal plus the earlier-level literals collected along the way.

**Clause minimization:** a literal is dropped if its reason's other literals are all already in the clause. That makes it implied by them.

**Backjump** to the second-highest decision level in the learned clause, which is often many levels up. The clause is then unit there and asserts the UIP literal.

## Heuristics

| Heuristic | Method |
|---|---|
| **VSIDS branching** | every variable in a learned clause gets its activity bumped. Activities decay by ×0.95 per conflict, implemented by growing the bump instead (and rescaling at 10¹⁰⁰). A binary max-heap keyed on activity gives the next decision variable. |
| **Phase saving** | a variable is decided to the value it last had, so search returns to the area it was exploring |
| **Luby restarts** | restart intervals follow the Luby sequence 1 1 2 1 1 2 4 1 1 2 1 1 2 4 8 … × a base. This is provably within a log factor of the best fixed schedule. Learned clauses survive restarts. |
| **LBD clause deletion** | a learned clause's LBD ("glue") is the number of distinct decision levels in it, and low LBD clauses are the useful ones (Glucose). Every 2000 + 300·k conflicts, the worse half of the learned clauses is deleted. Clauses with LBD ≤ 2 are kept forever. |
| **Level-0 simplification** | at a reduction, clauses satisfied at level 0 are removed, false literals are stripped, and the arena is compacted |

## Incremental solving with assumptions

`assume(l)` makes l true for the next `solve()` only. The assumptions are decided first, one per decision level. If one comes out false, **failed-assumption analysis** walks its reasons back to the assumptions that forced it (`failed(l)`). Learned clauses stay valid between calls, because they never depend on assumptions. One solver can then answer thousands of related questions ("can output k differ?") and reuse everything learned. The equivalence checker does exactly this.

A conflict limit per call returns UNKNOWN when exceeded. The equivalence checker uses it to spend little time on hard questions first.
