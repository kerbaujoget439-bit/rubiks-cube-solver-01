[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/kerbaujoget439-bit/rubiks-cube-solver-01/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/kerbaujoget439-bit/rubiks-cube-solver-01/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

# Rubik's Cube Solver

An original two-phase Rubik's Cube solver, built for [make.fun's "Build the best Rubik's Cube solver, 6 December 2026" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206).

`main.ts` (Node 22, stdlib only) reads the 10 scrambled cubes from `/input/<id>/cube.txt` and writes a short solving move sequence for each to `/output/<id>/solution.txt`, inside one 60-second run.

## How it works

Herbert Kociemba's two-phase method, implemented from scratch:

- **Phase 1** drives the cube into the subgroup G1 (corners and edges oriented, UD-slice edges in the slice) using twist/flip/slice coordinates.
- **Phase 2** finishes inside G1 using corner/edge permutation coordinates.
- The search is a **branch-and-bound** over the phase-1 tree: one exploration keeps the shortest total solution found and prunes any branch that cannot beat it.
- Pruning uses BFS distance tables: single-coordinate tables plus **pairwise combined tables** (twist x flip, flip x slice, twist x slice, corner-perm x slice-perm, edge-perm x slice-perm), which capture the interactions the single tables miss.
- Work is budgeted by **node count, never by the clock**, so two runs write byte-identical output.

On the practice set it averages about 20 moves per cube (par 14–16), scoring roughly 660,000 of 1,000,000 — well above the house baseline's 585,405.

## Run locally

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## License

MIT — see [LICENSE](LICENSE).
