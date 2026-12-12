#!/usr/bin/env python3
"""64-Maze Blitz: exact shortest path (S -> E) for a batch of grid mazes.

Input (stdin, or /input/<id>.in files):
    T                  number of mazes, 1..64
    R C                rows/cols of one maze, 2..120 each
    R lines of C chars: '.' open, '#' wall, 'S' start, 'E' exit
Output: one line per maze, the minimum number of 4-directional
steps from S to E, or -1 when E is unreachable.

Method
------
Bit-parallel BFS.  The whole padded grid is one Python int used as a
bitset (one bit per cell, a sentinel wall border prevents row wrap).
One BFS layer is a handful of C-speed big-int shifts/ors/ands:

    frontier = ((f << 1) | (f >> 1) | (f << W) | (f >> W)) & avail

so a dense/open maze costs O(diameter) Python iterations instead of
O(cells).  The open-cell mask is built without a per-cell Python loop:
the padded grid bytes are translated to '0'/'1' characters in C,
reversed (so cell i becomes bit i) and parsed with int(..., 2),
which is linear for power-of-two bases.

A long thin corridor is the one shape where layer-at-a-time bitset
BFS loses (many layers, ~1 new cell per layer), so the solver watches
the frontier growth over 32-layer windows.  If growth stays tiny
while many cells remain -- and the remaining cells are not mostly
branching cells, which would mean the maze is about to open up --
it converts the state once and finishes with a plain queue BFS over
a bytearray, which is cheaper per corridor cell.
"""

import os
import sys

# '.' -> '1', '#' -> '0', 'S' -> '1', 'E' -> '1'
_TO_BITS = bytes.maketrans(b".#SE", b"1011")

# Lazily built: byte value -> its 8 bits as 0/1 bytes (LSB first),
# used only when converting bitset state to a bytearray for queue BFS.
_EXPAND = None


def _queue_finish(avail, frontier, dist, target, width, ncells):
    """Finish BFS with a queue. `avail` = unvisited open cells,
    `frontier` = cells at distance `dist` (already visited)."""
    global _EXPAND
    if _EXPAND is None:
        _EXPAND = tuple(
            bytes((b >> i) & 1 for i in range(8)) for b in range(256)
        )
    # Blocked = walls + visited = complement of avail within the grid.
    blocked_mask = ((1 << ncells) - 1) ^ avail
    blocked = bytearray(
        b"".join(_EXPAND[b] for b in blocked_mask.to_bytes((ncells + 7) // 8, "little"))[:ncells]
    )
    queue = []
    f = frontier
    while f:
        lsb = f & -f
        queue.append(lsb.bit_length() - 1)
        f ^= lsb
    while queue:
        dist += 1
        nxt = []
        append = nxt.append
        for pos in queue:
            nb = pos - 1
            if not blocked[nb]:
                if nb == target:
                    return dist
                blocked[nb] = 1
                append(nb)
            nb = pos + 1
            if not blocked[nb]:
                if nb == target:
                    return dist
                blocked[nb] = 1
                append(nb)
            nb = pos - width
            if not blocked[nb]:
                if nb == target:
                    return dist
                blocked[nb] = 1
                append(nb)
            nb = pos + width
            if not blocked[nb]:
                if nb == target:
                    return dist
                blocked[nb] = 1
                append(nb)
        queue = nxt
    return -1


def _mostly_branching(avail, width):
    """True if >1/4 of unvisited open cells have >=3 open neighbours,
    i.e. the maze is open/branchy and the bitset frontier is about to
    grow, so switching to a queue would be a mistake."""
    a = (avail << 1) & avail
    b = (avail >> 1) & avail
    c = (avail << width) & avail
    d = (avail >> width) & avail
    branching = (a & b & c) | (a & b & d) | (a & c & d) | (b & c & d)
    return branching.bit_count() * 4 > avail.bit_count()


def _solve_one(rows, cols, grid_rows):
    width = cols + 2
    sentinel = b"#" * width
    padded = b"".join(
        [sentinel] + [b"#" + row + b"#" for row in grid_rows] + [sentinel]
    )
    start = padded.find(83)   # 'S'
    target = padded.find(69)  # 'E'
    if start < 0 or target < 0:
        return -1
    ncells = len(padded)
    # Bit i of avail == cell i is open and unvisited.  Reversing the
    # '0'/'1' byte string makes the first cell the least significant
    # bit after int(..., 2) parses it most-significant first.
    # If S sits in the second half, rotate the grid 180 degrees
    # instead (adjacency is unchanged): the frontier then grows from
    # the low bits, so early big-int ops work on shorter ints, and
    # the reversal above is not needed.
    if start * 2 > ncells:
        avail = int(padded.translate(_TO_BITS), 2)
        start = ncells - 1 - start
        target = ncells - 1 - target
    else:
        avail = int(padded.translate(_TO_BITS)[::-1], 2)
    avail ^= 1 << start
    frontier = 1 << start
    target_bit = 1 << target
    dist = 0
    # Switch to queue BFS only if a 32-layer window adds on average
    # fewer than this many cells per layer.  The threshold grows with
    # grid area because a bitset layer costs O(area) word operations
    # in C, while a queue step costs O(1) Python work per cell.
    corridor_limit = 32 * max(2, ncells // 3000)
    prev_remaining = avail.bit_count()
    window = 0
    while frontier:
        dist += 1
        frontier = (
            (frontier << 1) | (frontier >> 1)
            | (frontier << width) | (frontier >> width)
        ) & avail
        if not frontier:
            return -1
        if frontier & target_bit:
            return dist
        avail ^= frontier
        window += 1
        if window == 32:
            window = 0
            remaining = avail.bit_count()
            if (
                remaining > 1200
                and prev_remaining - remaining < corridor_limit
                and not _mostly_branching(avail, width)
            ):
                return _queue_finish(
                    avail, frontier, dist, target, width, ncells
                )
            prev_remaining = remaining
    return -1


def solve_batch(data):
    """Solve one batch (bytes) and return the output text."""
    tokens = data.split()
    if not tokens:
        return ""
    # Tolerate a single maze given without the leading T.
    if len(tokens) >= 3:
        r0 = int(tokens[0])
        c0 = int(tokens[1])
        if 2 <= r0 <= 120 and 2 <= c0 <= 120 and len(tokens) == 2 + r0:
            return "%d\n" % _solve_one(r0, c0, tokens[2:])
    total = int(tokens[0])
    idx = 1
    out = []
    for _ in range(total):
        if idx + 1 >= len(tokens):
            break
        rows = int(tokens[idx])
        cols = int(tokens[idx + 1])
        idx += 2
        out.append(str(_solve_one(rows, cols, tokens[idx:idx + rows])))
        idx += rows
    return "\n".join(out) + "\n" if out else ""


def main(argv):
    if len(argv) > 1:
        with open(argv[1], "rb") as fh:
            result = solve_batch(fh.read())
        if len(argv) > 2:
            with open(argv[2], "w") as fh:
                fh.write(result)
        else:
            sys.stdout.write(result)
        return
    try:
        names = [n for n in os.listdir("/input") if n.endswith(".in")]
    except OSError:
        names = []
    if not names:
        sys.stdout.write(solve_batch(sys.stdin.buffer.read()))
        return
    # Both routes exist: piped stdin (the documented sample mode)
    # wins when it already carries data, without blocking on an
    # idle pipe; an empty/idle stdin means the brief's file mode:
    # /input/<id>.in -> /output/<id>.out.
    try:
        import select

        ready, _, _ = select.select([0], [], [], 0)
    except (OSError, ValueError):
        ready = True
    if ready:
        data = sys.stdin.buffer.read()
        if data.strip():
            sys.stdout.write(solve_batch(data))
            return
    os.makedirs("/output", exist_ok=True)
    for name in sorted(names):
        with open(os.path.join("/input", name), "rb") as fh:
            result = solve_batch(fh.read())
        with open(os.path.join("/output", name[:-3] + ".out"), "w") as fh:
            fh.write(result)


if __name__ == "__main__":
    main(sys.argv)
