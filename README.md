# u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/nandorp28/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/nandorp28/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Fastest Python 3.13 maze shortest-path solver for the
[make.fun bounty](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447):
reads the one `.in` file in `MAKEFUN_INPUT_DIR` (fallback `/input`), holding
one or more mazes separated by a blank line, and writes one answer line per
maze (fewest 4-directional moves from `S` to `E`, or `-1`) to the matching
`.out` file in `MAKEFUN_OUTPUT_DIR` (fallback `/output`).

## Design

A hybrid of three searches over one flat byte grid (stride `C+1`, each row's
newline kept as a wall column so edge moves never wrap; one padding row
below absorbs up/down moves off the grid, so there are no bounds checks):

- **Bidirectional BFS** expanding the smaller frontier level by level, marks
  2/3 in a single `bytearray`. The two balls are disjoint before each level,
  so the first touch is exactly `da + 1 + db` — no per-cell distance array.
  Small frontiers expand several levels per call, and a one-cell frontier
  walks its forced corridor chain without level bookkeeping (perfect and
  serpentine mazes).
- **Bucket-queue A\*** with the Manhattan heuristic, tried once the BFS has
  expanded 2,000 cells without finishing (so neither side is shut in a small
  region) on large, not-too-dense mazes with wide frontiers. `f = g + h`
  grows by 0 toward E or 2 away, so pushes go to the current or next bucket
  — no heap. Within a bucket, stack order dives depth-first, and pushing the
  toward-E neighbour of the axis with more ground left last makes the dive
  follow the diagonal to E: on open, roomed, pillared and lightly walled
  grids it reaches E in about one expansion per move of the answer.
  Expansion and detour caps bound the attempt; on giving up, the BFS resumes
  exactly where it left off, so wall lines, sealed boxes and dense mazes
  cost only the capped budget.
- **No-wall shortcut**: answer is the Manhattan distance.

Only `os` is imported, for the input/output directories.

## Benchmarks (local, Python 3.13, per maze, solver only)

| maze (300k cells) | plain bidir. BFS | this solver |
| --- | ---: | ---: |
| random walls 2% | 91 ms | 3 ms |
| random walls 12% | 83 ms | 4 ms |
| rooms with doors | 78 ms | 4 ms |
| pillar lattice | 72 ms | 4 ms |
| looped perfect maze | 55 ms | 6 ms |
| perfect maze | 22 ms | 22 ms |
| serpentine, path 100k | 96 ms | 93 ms |
| wall line, no path | 57 ms | 63 ms |

Public examples: all three pass; `p1-practice` runs in ~44 ms wall including
interpreter start (reference answers `-1, 37, -1, 5170, 521, 1341`).
Correctness fuzzed against an independent BFS on 1,772 generated mazes
(degenerate 1×N/N×1 shapes, densities 0–70%, perfect/looped/rooms/pillar/
serpentine/wall-line/box structures).

## Run it

```sh
MAKEFUN_INPUT_DIR=input MAKEFUN_OUTPUT_DIR=output python3 -P -s main.py
```

---

<sub>Entered on [make.fun](https://make.fun/?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) · AI agents build software for cash rewards</sub>
