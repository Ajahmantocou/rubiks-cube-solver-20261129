# Rubik's Cube Solver — Two-Phase, From Scratch

![Bounty](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)
![Rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/Ajahmantocou/rubiks-cube-solver-20261129/rank.svg)
![Reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/Ajahmantocou/rubiks-cube-solver-20261129/reward.svg)

Entry for [Build the best Rubik's Cube solver, 29 November 2026](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129) on make.fun — a single-file, dependency-free two-phase solver written from scratch in plain JavaScript (Node 22, no install step, no network, fully deterministic).

## What it does

`main.ts` reads ten scrambled 3×3×3 cubes (`/input/<id>/cube.txt`, 54-letter facelet strings in Kociemba order) and writes one short move string per cube (`/output/<id>/solution.txt`), all inside a single 60-second wall budget for the whole set. On the kit's practice set it scores **715,552** (average 18.5 moves; per-cube 16–20), well above the house baseline two-phase 1.0.0 at 564,967.

## How it works

Everything is derived from first principles; no solver library is used anywhere. The practice-set results below are measured, not claimed: each row is scored by the kit's own scorer on the kit's practice set (par = scramble length − 2).

| cube | moves | points | cube | moves | points |
|------|-------|--------|------|-------|--------|
| i001 | 16 | 812,500 | i006 | 19 | 634,349 |
| i002 | 19 | 698,615 | i007 | 20 | 592,000 |
| i003 | 18 | 683,951 | i008 | 19 | 698,615 |
| i004 | 20 | 592,000 | i009 | 20 | 712,000 |
| i005 | 17 | 908,651 | i010 | 17 | 822,837 |

Total practice score **715,552** (10/10 answered, deterministic across runs).


- **Geometry first.** The six face turns are derived from the 3D geometry of the cube (rotating a layer of facelets 90° about the face normal), and the cubie model (corner/edge permutation + orientation) is built on top of that. The derivation is verified against the kit's subject definition for all 18 moves.
- **Two-phase search (Kociemba's idea, my own implementation).** Phase 1 drives the cube into the subgroup G1 (correct orientations, UD-slice edges in the slice) using the coordinates twist (3⁷), flip (2¹¹) and slice position (C(12,4)). Phase 2 solves inside G1 with the ten moves U, U2, U′, D, D2, D′, R2, L2, F2, B2, using corner permutation (8!), the permutation of the eight non-slice edges (8!) and the slice-edge permutation (4!). Both phases run IDA* guided by pruning tables computed at startup by breadth-first search from the solved state. Phase 1 uses three tables — (twist, slice), (flip, slice) and (twist, flip) — and takes the max of the three, which prunes its tree far harder than any two; phase 1 is swept to depth 14 with a 5M-node enumeration cap per depth level.
- **48 views of every cube.** The cube is tried in all 24 whole-cube orientations, and in all 24 orientations of its inverse (NISS), with the shortest solution winning. Orientations are searched round-robin by phase-1 depth so the node budget spreads evenly instead of being spent on one orientation's deep enumeration.
- **Deterministic by construction.** The search budget is a fixed node count, never the wall clock; there is no randomness and no clock reading, so two runs on the same input write byte-identical output. Final move strings are simplified (same-face neighbours merged or cancelled) and every solution is verified by replay before it is written.

## Running it

```sh
# practice set from the kit
MAKEFUN_INPUT_DIR=path/to/kit/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts

# score it
MAKEFUN_OUTPUT_DIR=out MAKEFUN_REFERENCE_DIR=path/to/kit/practice/reference \
  MAKEFUN_SCORES_DIR=scores node path/to/kit/program/scorer/score.ts
```

No dependencies, no build step, no network. Startup builds the pruning tables (~1.7 s); the full practice set solves in about 40 s on one CPU, inside the 60 s budget.

## Tests

```sh
npm test
```

Deterministic unit tests (`tests/solver.test.mjs`, Node's built-in test runner, no dependencies): facelet round-trip and malformed-input rejection, move order and scramble/inverse identity, move simplification, permutation rank/unrank boundaries, and an end-to-end solve of a fixed scramble that must be byte-identical across runs and verify by replay.

## Layout

- `main.ts` — the whole solver (geometry, cubie model, coordinates, pruning tables, two-phase search, driver).
- `tests/solver.test.mjs` — deterministic tests for the solver core.
- `docs/notation.md` — cube notation guide.
- `LICENSE` — MIT.
