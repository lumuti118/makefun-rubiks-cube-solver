# Rubik's Cube Solver — Two-Phase (Kociemba) + Iterative Deepening

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

A solver for the make.fun bounty
[Rubik's Cube Solver, 6 December 2026](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206):
one program answers 10 scrambled 3×3×3 cubes with the shortest move
strings it can find in the half-turn metric, in a single 60-second run.

## Local score (practice set)

**668,504** of 1,000,000 — `grade-local --driver process`, all 10 instances
answered, both executions byte-identical, ~15–22 s wall on this machine.

Solution lengths per instance: i001 20, i002 20, i003 20, i004 21, i005 19,
i006 20, i007 20, i008 18, i009 19, i010 20
(par 16, 14, 15, 14, 16, 14, 16, 15, 15, 15).

## Run it

Node 22, no dependencies, nothing to install, deterministic.

```sh
node main.ts
```

In the grading sandbox it reads `/input/<id>/cube.txt` and writes
`/output/<id>/solution.txt` (locally: `MAKEFUN_INPUT_DIR` /
`MAKEFUN_OUTPUT_DIR`). Two runs write byte-identical output.

## Method

Herbert Kociemba's two-phase algorithm, implemented from the algorithm
itself (cubie model, coordinates, move/pruning tables built at runtime):

- **Phase 1** drives the cube into the subgroup `<U, D, R2, F2, L2, B2>`
  (corners/edges oriented, slice edges in the slice), guided by two
  pruning tables (slice+flip, slice+twist).
- **Phase 2** solves inside the subgroup with the ten moves
  U, U2, U', R2, F2, D, D2, D', L2, B2, guided by two more pruning
  tables (slice+URtoDF+parity, slice+URFtoDLF+parity).

Short solutions come from scanning phase-1 depths rather than stopping
at the first solution:

- For each phase-1 depth d1 = 9..12, every phase-1 sequence is
  enumerated (pruned by the phase-1 tables). At each subgroup state
  reached, the exact phase-2 distance is computed for the most promising
  states first (ascending pruning-table lower bound), and the best total
  found tightens the bound for the rest of the search.
- The same scan is repeated for the other two choices of phase-1 axis
  (which opposite face pair plays U/D — via whole-cube relabelling),
  worst cubes first, while the run budget lasts.
- A first-solution search (depths ascending, ≤ 22 moves) runs first as
  a safety net, so every instance is always answered.

## Determinism and budgets

Every budget is a **node count**, never a clock reading: 400,000,000
search nodes for the whole set, 500,000 nodes per exact phase-2 attempt.
No `Date`, no `Math.random`, no environment-dependent order — the result
depends only on the input cubes. Table build is a one-off (~1.5 s).

## Honest limit

Two-phase search tops out here: the phase-2 pruning bound underestimates
the exact phase-2 distance by 2–3 moves on most states, so the shortest
totals this search reaches on the practice set are 18–21 moves, against
the leaderboard's 15–18 (near-optimal). A 500,000,000-node run reaches
697,332 and a 400,000,000-node run 677,600; the 300,000,000-node budget
above was chosen to keep the wall near a third of the 60 s limit, with
room for a slower grader machine.
