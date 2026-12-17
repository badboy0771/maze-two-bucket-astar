"""Fastest maze shortest-path solver.

Three exact searches over one flat grid representation, chosen per maze
by size and wall density.  The input bytes are translated in C: open
cells ('.', 'S', 'E') become 0 and everything else ('#', the newline at
each row end) becomes 1, so the newline column is itself a wall and no
left/right bounds checks are needed; a padded wall row above and below
removes the up/down bounds checks too.

Sparse mazes run A* with the Manhattan heuristic.  On a unit-cost grid
a step changes that heuristic by exactly one, so every generated cell
lands in the current f bucket or the next one (f + 2): two lists used
as stacks replace a heap, and the depth-first tie-breaking walks almost
straight to E through open rooms, lattices and lightly walled grids.
An expansion cap guards the cases the heuristic cannot see (a wall
line across an otherwise open grid): past the cap the maze falls back
to plain breadth-first search, which only ever sweeps S's own region.

Dense mazes run bidirectional breadth-first search that always expands
the smaller frontier, so a trapped start or a tiny unreachable region
is exhausted without sweeping the whole grid.  A signed distance list
(positive from S, negative from E, offset so the starts differ) makes
the exact meeting distance available the first time the searches touch,
however unevenly the frontiers have advanced.  Small mazes skip the
bookkeeping and run plain breadth-first search.
"""

import os
import sys

# '.' -> 0, 'S' -> 0, 'E' -> 0, every other byte -> 1 (wall).
_TABLE = bytes(0 if b in (46, 69, 83) else 1 for b in range(256))


def _bidirectional(chunk):
    """Bidirectional BFS expanding the smaller frontier (dense mazes)."""
    nl = chunk.find(b"\n")
    stride = (nl if nl >= 0 else len(chunk)) + 1
    grid = bytearray(b"\x01" * stride)
    grid += chunk.translate(_TABLE)
    grid += b"\x01" * stride
    start = chunk.find(b"S") + stride
    goal = chunk.find(b"E") + stride
    # One list is both grid and distances: 1 wall, 0 unreached,
    # depth + 2 from S, -(depth + 2) from E.
    d = list(grid)
    d[start] = 2
    d[goal] = -2
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0
    g = d
    w = stride
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            nxt = []
            append = nxt.append
            nd = depth_a + 3
            for cell in front_a:
                nb = cell - w
                v = g[nb]
                if not v:
                    g[nb] = nd
                    append(nb)
                elif v < 0:
                    return depth_a - v - 1
                nb = cell + w
                v = g[nb]
                if not v:
                    g[nb] = nd
                    append(nb)
                elif v < 0:
                    return depth_a - v - 1
                nb = cell - 1
                v = g[nb]
                if not v:
                    g[nb] = nd
                    append(nb)
                elif v < 0:
                    return depth_a - v - 1
                nb = cell + 1
                v = g[nb]
                if not v:
                    g[nb] = nd
                    append(nb)
                elif v < 0:
                    return depth_a - v - 1
            front_a = nxt
            depth_a += 1
        else:
            nxt = []
            append = nxt.append
            nd = -depth_b - 3
            for cell in front_b:
                nb = cell - w
                v = g[nb]
                if not v:
                    g[nb] = nd
                    append(nb)
                elif v > 1:
                    return depth_b + v - 1
                nb = cell + w
                v = g[nb]
                if not v:
                    g[nb] = nd
                    append(nb)
                elif v > 1:
                    return depth_b + v - 1
                nb = cell - 1
                v = g[nb]
                if not v:
                    g[nb] = nd
                    append(nb)
                elif v > 1:
                    return depth_b + v - 1
                nb = cell + 1
                v = g[nb]
                if not v:
                    g[nb] = nd
                    append(nb)
                elif v > 1:
                    return depth_b + v - 1
            front_b = nxt
            depth_b += 1
    return -1


def _plain(chunk):
    """Plain level-by-level BFS from S (small mazes, A* fallback)."""
    nl = chunk.find(b"\n")
    stride = (nl if nl >= 0 else len(chunk)) + 1
    grid = bytearray(b"\x01" * stride)
    grid += chunk.translate(_TABLE)
    grid += b"\x01" * stride
    start = chunk.find(b"S") + stride
    goal = chunk.find(b"E") + stride
    grid[start] = 2
    front = [start]
    depth = 0
    g = grid
    w = stride
    while front:
        nxt = []
        append = nxt.append
        for cell in front:
            nb = cell - w
            if not g[nb]:
                if nb == goal:
                    return depth + 1
                g[nb] = 2
                append(nb)
            nb = cell + w
            if not g[nb]:
                if nb == goal:
                    return depth + 1
                g[nb] = 2
                append(nb)
            nb = cell - 1
            if not g[nb]:
                if nb == goal:
                    return depth + 1
                g[nb] = 2
                append(nb)
            nb = cell + 1
            if not g[nb]:
                if nb == goal:
                    return depth + 1
                g[nb] = 2
                append(nb)
        front = nxt
        depth += 1
    return -1


def _astar(chunk, cap):
    """A* with Manhattan heuristic and two f-buckets; None past the cap.

    Queue items pack the cell index and the signed row/column offsets
    to E into one int, so a neighbour's item is the parent's plus a
    constant.  The distance list doubles as the grid: 1 is a wall, 0
    is unreached, g + 2 is a generated cell, and its negation marks a
    closed cell.  A step toward E keeps f, a step away raises f by 2,
    hence exactly two buckets.
    """
    nl = chunk.find(b"\n")
    w = (nl if nl >= 0 else len(chunk)) + 1
    grid = bytearray(b"\x01" * w)
    grid += chunk.translate(_TABLE)
    grid += b"\x01" * w
    d = list(grid)
    start = chunk.find(b"S") + w
    goal = chunk.find(b"E") + w
    sr, sc = divmod(start, w)
    er, ec = divmod(goal, w)
    dr0 = er - sr
    dc0 = ec - sc
    f = abs(dr0) + abs(dc0)
    d[start] = 2
    cur = [(start << 24) | ((dr0 + 2048) << 12) | (dc0 + 2048)]
    nxt = []
    up_off = -(w << 24) + 4096
    down_off = (w << 24) - 4096
    left_off = -(1 << 24) + 1
    right_off = (1 << 24) - 1
    expansions = 0
    while cur:
        cur_append = cur.append
        nxt_append = nxt.append
        while cur:
            item = cur.pop()
            cell = item >> 24
            dv = d[cell]
            if dv < 0:
                continue
            if cell == goal:
                return f
            d[cell] = -dv
            expansions += 1
            if expansions > cap:
                return None
            dr = ((item >> 12) & 4095) - 2048
            dc = (item & 4095) - 2048
            ngv = dv + 1
            nb = cell - w
            v = d[nb]
            if not v or ngv < v:
                d[nb] = ngv
                if dr < 0:
                    cur_append(item + up_off)
                else:
                    nxt_append(item + up_off)
            nb = cell + w
            v = d[nb]
            if not v or ngv < v:
                d[nb] = ngv
                if dr > 0:
                    cur_append(item + down_off)
                else:
                    nxt_append(item + down_off)
            nb = cell - 1
            v = d[nb]
            if not v or ngv < v:
                d[nb] = ngv
                if dc < 0:
                    cur_append(item + left_off)
                else:
                    nxt_append(item + left_off)
            nb = cell + 1
            v = d[nb]
            if not v or ngv < v:
                d[nb] = ngv
                if dc > 0:
                    cur_append(item + right_off)
                else:
                    nxt_append(item + right_off)
        cur, nxt = nxt, []
        f += 2
    return -1


def solve(chunk):
    """Shortest S->E distance in one maze (bytes, rows joined by LF)."""
    size = len(chunk)
    if size <= 2000:
        return _plain(chunk)
    if chunk.count(b"#") * 100 < 42 * size:
        answer = _astar(chunk, 12000 + size // 16)
        if answer is not None:
            return answer
        return _plain(chunk)
    return _bidirectional(chunk)


def run(data):
    """Answer every maze in the file bytes, one line per maze."""
    if data.endswith(b"\n"):
        data = data[:-1]
    if not data:
        return b""
    return b"\n".join(str(solve(chunk)).encode()
                       for chunk in data.split(b"\n\n")) + b"\n"


def main():
    argv = sys.argv
    if len(argv) > 1:
        with open(argv[1], "rb") as fh:
            sys.stdout.buffer.write(run(fh.read()))
        return
    try:
        names = os.listdir("/input")
    except OSError:
        names = []
    if names:
        name = names[0]
        with open("/input/" + name, "rb") as fh:
            out = run(fh.read())
        path = "/output/" + name.rsplit(".", 1)[0] + ".out"
        with open(path, "wb") as fh:
            fh.write(out)
        os.chmod(path, 0o644)
    else:
        sys.stdout.buffer.write(run(sys.stdin.buffer.read()))


if __name__ == "__main__":
    main()
