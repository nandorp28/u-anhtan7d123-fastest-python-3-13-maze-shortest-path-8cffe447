import os

# Byte translation of a maze, keeping each row's newline in the flat grid
# so the stride is C+1 and the last column acts as wall: left and right
# moves at a row edge land on that column and never wrap.  '#' and '\n'
# become 1 (wall), everything else 0; the BFS marks visited cells 2 (from
# S) and 3 (from E) in the same bytearray.
_TABLE = bytes(1 if i in (10, 35) else 0 for i in range(256))


def _expand(frontier, nxt, grid, stride, mark, other, dist, other_dist):
    """Expand BFS levels while the frontier stays small.

    The two visited balls are disjoint before each level (otherwise an
    earlier level would have touched), so the first touch completes a
    shortest path of dist + 1 + other_dist moves and no per-cell distance
    array is needed.  Expanding several levels per call keeps corridor and
    perfect mazes, whose frontiers are a handful of cells over tens of
    thousands of levels, out of the caller's loop.  Returns (answer,
    frontier, nxt, dist, expanded) with answer None to keep searching, the
    path length on a touch, or -1 if this side's component is exhausted.
    """
    g = grid
    w = stride
    expanded = 0
    while frontier and (len(frontier) <= 16 or expanded == 0):
        append = nxt.append
        expanded += len(frontier)
        for u in frontier:
            n = u - 1
            x = g[n]
            if not x:
                g[n] = mark
                append(n)
            elif x == other:
                return dist + other_dist + 1, frontier, nxt, dist, expanded
            n = u + 1
            x = g[n]
            if not x:
                g[n] = mark
                append(n)
            elif x == other:
                return dist + other_dist + 1, frontier, nxt, dist, expanded
            n = u - w
            x = g[n]
            if not x:
                g[n] = mark
                append(n)
            elif x == other:
                return dist + other_dist + 1, frontier, nxt, dist, expanded
            n = u + w
            x = g[n]
            if not x:
                g[n] = mark
                append(n)
            elif x == other:
                return dist + other_dist + 1, frontier, nxt, dist, expanded
        frontier, nxt = nxt, frontier
        nxt.clear()
        dist += 1
        if expanded >= 4096:
            break
    if not frontier:
        return -1, frontier, nxt, dist, expanded
    return None, frontier, nxt, dist, expanded


def _walk(u, grid, stride, mark, other, limit):
    """Follow a forced chain from a one-cell frontier.

    Every S-E path must leave the visited ball through this frontier, so
    while each step offers exactly one open neighbour the walk is forced
    and can skip level bookkeeping.  Returns (kind, frontier, steps):
    'meet' touches the other ball after steps+1 moves, 'dead' exhausts the
    component, 'branch' claims the open neighbours as the next frontier
    (distance steps+1 further), 'limit' stops with frontier [u] at
    distance steps further so the other side gets a turn.
    """
    g = grid
    w = stride
    steps = 0
    while steps < limit:
        cnt = 0
        nxt = -1
        n = u - 1
        x = g[n]
        if not x:
            cnt += 1
            nxt = n
        elif x == other:
            return "meet", None, steps
        n = u + 1
        x = g[n]
        if not x:
            cnt += 1
            nxt = n
        elif x == other:
            return "meet", None, steps
        n = u - w
        x = g[n]
        if not x:
            cnt += 1
            nxt = n
        elif x == other:
            return "meet", None, steps
        n = u + w
        x = g[n]
        if not x:
            cnt += 1
            nxt = n
        elif x == other:
            return "meet", None, steps
        if cnt == 0:
            return "dead", None, steps
        if cnt > 1:
            frontier = []
            for n in (u - 1, u + 1, u - w, u + w):
                if not g[n]:
                    g[n] = mark
                    frontier.append(n)
            return "branch", frontier, steps
        g[nxt] = mark
        u = nxt
        steps += 1
    return "limit", [u], steps


def _astar(maze, stride, s, e, er, ec, cap):
    """Bucket-queue A* from S with the Manhattan heuristic.

    f = g + h only ever grows by 0 (a move toward E) or 2 (a move away),
    so pushes go to the current bucket or the next one and no heap is
    needed.  Within a bucket the stack order dives depth-first; pushing
    the toward-E neighbour of the axis with more ground left to cover
    last makes the dive follow the diagonal to E, which on open, roomed,
    pillared and lightly walled grids reaches E after about one expansion
    per move of the answer.  Returns the answer, -1 if E is unreachable,
    or None if the expansion cap or the detour cap (f beyond Manhattan
    plus 192) is hit first, in which case the caller falls back to BFS.
    """
    grid = bytearray(maze.translate(_TABLE))
    grid += b"\x01" * stride
    dist = [0] * len(grid)  # distance from S plus 1 once reached
    dist[s] = 1
    w = stride
    g = grid
    buckets = [[] for _ in range(99)]
    buckets[0].append(s)
    cur = 0
    expansions = 0
    while cur <= 96:
        bucket = buckets[cur]
        nxt = buckets[cur + 1]
        if not bucket and not nxt:
            return -1
        append_cur = bucket.append
        append_nxt = nxt.append
        pop = bucket.pop
        while bucket:
            u = pop()
            if u == e:
                return dist[u] - 1
            expansions += 1
            if expansions > cap:
                return None
            gu1 = dist[u] + 1
            r, c = divmod(u, w)
            dr = er - r
            dc = ec - c
            if dc >= 0:
                th = u + 1
                ah = u - 1
                th_toward = dc > 0
            else:
                th = u - 1
                ah = u + 1
                th_toward = True
            if dr >= 0:
                tv = u + w
                av = u - w
                tv_toward = dr > 0
            else:
                tv = u - w
                av = u + w
                tv_toward = True
            if not g[ah] and (not dist[ah] or dist[ah] > gu1):
                dist[ah] = gu1
                append_nxt(ah)
            if not g[av] and (not dist[av] or dist[av] > gu1):
                dist[av] = gu1
                append_nxt(av)
            if abs(dr) >= abs(dc):
                if not g[th] and (not dist[th] or dist[th] > gu1):
                    dist[th] = gu1
                    if th_toward:
                        append_cur(th)
                    else:
                        append_nxt(th)
                if not g[tv] and (not dist[tv] or dist[tv] > gu1):
                    dist[tv] = gu1
                    if tv_toward:
                        append_cur(tv)
                    else:
                        append_nxt(tv)
            else:
                if not g[tv] and (not dist[tv] or dist[tv] > gu1):
                    dist[tv] = gu1
                    if tv_toward:
                        append_cur(tv)
                    else:
                        append_nxt(tv)
                if not g[th] and (not dist[th] or dist[th] > gu1):
                    dist[th] = gu1
                    if th_toward:
                        append_cur(th)
                    else:
                        append_nxt(th)
        cur += 1
    return None


def _solve(maze):
    if maze[-1] != 10:  # every piece but the last lacks the final LF
        maze += b"\n"
    stride = maze.find(b"\n") + 1
    s = maze.find(b"S")
    e = maze.find(b"E")
    sr, sc = divmod(s, stride)
    er, ec = divmod(e, stride)
    manhattan = abs(sr - er) + abs(sc - ec)
    if b"#" not in maze:
        return manhattan
    cells = (len(maze) // stride) * (stride - 1)
    grid = bytearray(maze.translate(_TABLE))
    # One padding row of wall below the grid: down moves from the last row
    # land on it, and up moves from the first row wrap (negative index)
    # into it, so no bounds checks are needed anywhere.
    grid += b"\x01" * stride
    grid[s] = 2
    grid[e] = 3
    fa = [s]
    fb = [e]
    na = []
    nb = []
    da = 0
    db = 0
    expanded = 0
    last_walk = 0
    tried_astar = False
    while fa and fb:
        if not tried_astar and expanded >= 2000:
            # The bidirectional search has not finished quickly, so neither
            # side is shut in a small region.  On a large, not-too-dense
            # maze whose frontiers are wide (no corridor or perfect maze),
            # try the diagonal A* dive with a capped budget; if it gives
            # up, resume this BFS exactly where it left off.  The cap is
            # tighter at very low wall density, where a wall line or a
            # sealed box around E makes A* explore a whole region while
            # the BFS finishes from the small side.
            tried_astar = True
            walls = maze.count(b"#")
            if (walls * 100 <= 42 * cells and cells >= 4000
                    and manhattan >= 30 and min(len(fa), len(fb)) >= 20):
                if walls * 100 < 3 * cells:
                    cap = (5 * manhattan) // 2 + 300
                else:
                    cap = max((7 * manhattan) // 2, 3000) + 500
                ans = _astar(maze, stride, s, e, er, ec,
                             min(cap, cells // 4))
                if ans is not None:
                    return ans
        if len(fa) == 1 and (len(fb) > 1 or last_walk != 2):
            kind, frontier, steps = _walk(fa[0], grid, stride, 2, 3, 2048)
            last_walk = 2
            expanded += steps
            if kind == "meet":
                return da + steps + 1 + db
            if kind == "dead":
                return -1
            fa = frontier
            da += steps + (1 if kind == "branch" else 0)
        elif len(fb) == 1 and (len(fa) > 1 or last_walk != 3):
            kind, frontier, steps = _walk(fb[0], grid, stride, 3, 2, 2048)
            last_walk = 3
            expanded += steps
            if kind == "meet":
                return da + db + steps + 1
            if kind == "dead":
                return -1
            fb = frontier
            db += steps + (1 if kind == "branch" else 0)
        elif len(fa) <= len(fb):
            ans, fa, na, da, exp = _expand(fa, na, grid, stride, 2, 3, da, db)
            expanded += exp
            if ans is not None:
                return ans
        else:
            ans, fb, nb, db, exp = _expand(fb, nb, grid, stride, 3, 2, db, da)
            expanded += exp
            if ans is not None:
                return ans
    return -1


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as f:
        data = f.read()
    answers = [_solve(maze) for maze in data.split(b"\n\n")]
    stem = name[:-3] if name.endswith(".in") else name
    with open(os.path.join(out_dir, stem + ".out"), "wb") as f:
        f.write(("\n".join(map(str, answers)) + "\n").encode())


main()
