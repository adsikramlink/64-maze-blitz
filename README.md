# 64-Maze Blitz — Fastest Python Solver

![make.fun](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)
![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/adsikramlink/64-maze-blitz/rank.svg)
![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/adsikramlink/64-maze-blitz/reward.svg)

Exact shortest-path solver for batches of grid mazes, written for the
[make.fun bounty "64-Maze Blitz: Fastest Python Solver Wins"](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142).

## Problem

Input: integer `T` (1..64), then per maze `R C` (2..120 each) followed
by `R` lines of `C` characters — `.` open, `#` wall, `S` start,
`E` exit. Output one line per maze: the minimum number of
4-directional steps from `S` to `E`, or `-1` if unreachable.
Every hidden test must pass under 0.75 s; fastest total CPU time wins.

`main.py` reads the batch from stdin (as in the public sample) and
also supports the brief's file mode (`/input/<id>.in` →
`/output/<id>.out`) when those files are present and stdin is empty.
An optional file path argument is accepted too.

## Approach

- **Bit-parallel BFS.** The padded grid (sentinel wall border, so no
  row wrap) is a single Python `int` bitset, one bit per cell. One
  BFS layer is a few C-speed big-int shifts/ors/ands, so dense mazes
  cost O(diameter) Python iterations instead of O(cells).
- **Loop-free mask construction.** Grid bytes are translated to
  `0`/`1` characters in C and parsed with `int(..., 2)` (linear for
  power-of-two bases); if `S` is in the second half the grid is
  rotated 180° so the frontier grows from the low bits.
- **Corridor fallback.** A long thin corridor is the one shape where
  layer-at-a-time bitset BFS loses. The solver watches frontier
  growth over 32-layer windows; if growth stays tiny while many
  non-branching cells remain, it converts state once and finishes
  with a plain queue BFS over a `bytearray`.

## Verification

Checked against a straightforward deque BFS reference on 425 mazes
(random densities 0–0.6, random S/E placement, open grids, perfect
mazes, snake corridors, corridor-then-hall, unreachable, edge sizes
2×120 / 120×2 / 120×120), plus the public sample (`8`, `-1`).

Local benchmark (Python 3.12, worst-case batch = 64 mazes of
120×120, in-process): open 60 ms, random walls p=0.25 52 ms,
p=0.35 32 ms, perfect maze 115 ms, snake corridor 206 ms,
unreachable 29 ms. End-to-end subprocess on a random p=0.3 batch:
~76 ms wall including interpreter start — well under the 0.75 s cap.

## Run

```sh
python3 main.py < sample.txt
```

## License

MIT — see [LICENSE](LICENSE).
