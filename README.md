# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=maze-shortest-01)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Laurent1031/maze-shortest-01/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=maze-shortest-01)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Laurent1031/maze-shortest-01/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=maze-shortest-01)

Reads the mazes from the only file in `$MAKEFUN_INPUT_DIR` (fallback
`/input`) and writes one shortest-path length (or `-1`) per maze to the
matching `.out` file in `$MAKEFUN_OUTPUT_DIR` (fallback `/output`).

## Approach

No single search is fastest on every maze shape, so each maze is routed
by cheap features measured with C-speed byte operations (wall fraction,
long wall runs, parity-class wall rates):

- **No walls** — the answer is the Manhattan distance.
- **Low wall fraction** (open grids, lattices, rooms, sparse random
  walls) — bucket A* with a Manhattan heuristic: `f = g + h` only stays
  or grows by 2, so buckets replace a heap, and LIFO order inside a
  bucket dives along a shortest-looking route first. A state packs the
  cell index and the signed offsets to E into one int, so a neighbour
  state is the current state plus a constant. Cells reached by a step
  toward E are optimal on generation; cells reached by a step away are
  tentative, since a same-bucket parent might reach them sooner.
  Before A*, a capped bidirectional BFS probe answers `-1` quickly
  when S or E is shut into a small component.
- **Looped mazes** (detected by parity-class wall rates: one class is
  all rooms, the opposite mostly pillars) — the same A*, with a larger
  expansion cap.
- **Everything else** (perfect mazes, serpentines, dense random walls,
  a lone wall line) — plain level-by-level BFS over a padded byte grid
  where the newline column and added wall rows make every neighbour
  index safe with no bounds checks, visited cells are overwritten in
  place, and E is tested once per level instead of per neighbour.

A* runs under expansion and `f` caps; if a maze turns out not to suit
it, the search falls back to BFS (bidirectional when the expansion cap
trips, which covers a boxed-in E; unidirectional when `f` runs away,
which covers long corridors). Bitset BFS over Python ints was also
implemented and measured: it lost to the hybrid on open grids and was
orders of magnitude slower on long corridors, so it is not used.

## Measured timings

Local machine, Python 3.12, cold subprocess (`python3 -P -s main.py`,
median of 5; bare interpreter startup alone measured ~25 ms). Public
examples byte-match the reference outputs; the practice test took
~63 ms cold. Single ~320k-cell mazes:

| shape | answer | cold median |
|---|---|---|
| open 565×565 | 1128 | 30 ms |
| lattice | 1128 | 35 ms |
| random walls 2% | 1128 | 37 ms |
| looped maze (30% walls opened) | 1124 | 38 ms |
| random walls 12% | 1128 | 46 ms |
| perfect maze | 20556 | 53 ms |
| rooms with doors | 1128 | 54 ms |
| random walls 20% | 1128 | 53 ms |
| random walls 37% | 684 | 80 ms |
| looped maze (10% walls opened) | 1370 | 82 ms |
| random walls 35% | 1198 | 91 ms |
| serpentine 400×800 | 106666 | 107 ms |
| no path, wall line split | -1 | 75 ms |
| no path, E boxed in | -1 | 30 ms |

Correctness was fuzzed against a simple reference BFS on 750 generated
mazes (small random at wall densities 0–65% including 1-row/1-column
grids, medium random, lattices, rooms and serpentines): all answers
matched.
