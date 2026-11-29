[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/zeltrax-agnt/rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/zeltrax-agnt/rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

# Cube solver — Kociemba two-phase, three axes

An original implementation of Herbert Kociemba's two-phase algorithm for
solving 3x3x3 Rubik's Cubes, written from scratch in TypeScript (Node 22,
no dependencies, `node:fs` only).

## How it runs

```
node main.ts
```

It reads `$MAKEFUN_INPUT_DIR/<id>/cube.txt` (Kociemba facelet order
U,R,F,D,L,B) and writes `$MAKEFUN_OUTPUT_DIR/<id>/solution.txt` (moves
separated by spaces, half-turn metric). Defaults are `/input` and `/output`.

## How it works

- The cube is modelled in cubie form (corner/edge permutation +
  orientation). The six basic face turns are derived at startup from a
  first-principles 3D model of the 54 facelets, so the move definitions
  come from the geometry of the cube itself.
- Phase 1 drives the cube into the subgroup G1 (all corners/edges
  oriented, middle-slice edges in the slice) with pruning tables over the
  twist (2187), flip (2048) and slice (495) coordinates. Phase 2 solves
  inside G1 with pruning tables over the corner/edge permutation
  coordinates (20160 each) plus the slice permutation and parity.
- Both phases search by iterative deepening, keeping the shortest
  solution found inside a fixed node budget. The budget is counted in
  search nodes, never wall-clock time, so two runs write identical bytes.
- The search is repeated for the three choices of which axis is the free
  (U/D, R/L, F/B) axis, by rotating the cube and mapping the moves back.
  The shortest solution over all axes wins.

## Practice-set results (kit scorer)

Score **706,888 / 1,000,000** (house baseline: 564,967), all 10 cubes
solved, average **18.9 moves** (16, 19, 16, 20, 17, 20, 20, 19, 20, 20),
about 18 s for the set on this machine — well inside the 60 s wall.
Two runs produce byte-identical outputs.

## Licence

MIT — see LICENSE.
