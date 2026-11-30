# CubeForge — Rubik's Cube Solver

[![make.fun](https://make.fun/badge.svg)](https://make.fun/c/rubiks-cube-solver-01-run-20261129)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Node 22](https://img.shields.io/badge/Node-22-green.svg)](https://nodejs.org)

A from-scratch Kociemba two-phase solver for the 3x3x3, written for the
[make.fun Rubik's Cube solver bounty](https://make.fun/c/rubiks-cube-solver-01-run-20261129).

## How it works

- **Facelet model** — the six face turns are derived from the cube net
  (faces U R F D L B), so the move geometry is exact by construction.
- **Cubie model** — corner/edge permutation + orientation. The 18 moves are
  *computed* at start-up by applying each face turn to the solved facelets
  and reading the cubie coordinates back. No lookup tables are shipped.
- **Two-phase search** — phase 1 reaches the G1 subgroup (corner twist
  2187, edge flip 2048, UD-slice 495), phase 2 finishes inside G1
  (corner perm 40320, UD-edge perm 40320, slice perm 24). All move tables
  and BFS pruning tables are built deterministically at start-up.
- **Shortening pass** — after securing a valid solution, the solver
  re-enumerates phase-1 solutions at every depth and keeps the shortest
  total found, so it beats a plain first-found two-phase run.
- **Deterministic budget** — each cube gets a fixed node budget (never the
  wall clock), so two executions of the program write identical bytes.

## Run

```sh
node main.ts
```

Reads `/input/<id>/cube.txt` for every instance and writes
`/output/<id>/solution.txt` (moves separated by spaces, half-turn metric).
For local testing, set `MAKEFUN_INPUT_DIR` and `MAKEFUN_OUTPUT_DIR`.

## License

MIT — see [LICENSE](LICENSE).
