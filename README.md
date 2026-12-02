# Rubik's Cube solver v1

[![Bounty](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![Rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/sintajojoo/rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![Reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/sintajojoo/rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

Entry for the [make.fun bounty "Build the best Rubik's Cube solver, 29 November 2026"](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129).

## What it is

A single `main.ts` (Node 22, no dependencies) that solves ten scrambled 3x3x3 cubes per run: a deepened two-phase Kociemba solver with node-budgeted search (never the wall clock), so two executions write byte-identical answers.

## Result on the practice set (kit's official `grade-local`)

- **Score: 605,335** (10/10 instances answered, all valid, passed, ranked, prize-eligible)
- Average solution length: **20.8 moves** (half-turn metric), ~3.7–3.9 s of the 60 s budget
- House baseline (two-phase 1.0.0): 564,967 — this entry is **+7.1%** above it

## How to run

```sh
node main.ts   # reads /input/<id>/cube.txt, writes /output/<id>/solution.txt
```

## License

MIT — see [LICENSE](LICENSE).
