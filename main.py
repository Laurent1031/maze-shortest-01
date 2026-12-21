import os

# Translate maze bytes to a padded byte grid: walls and the newline at each
# row end become '#'(35); open cells, S and E become '.'(46).  With a wall
# row added above and below, every neighbour index x-1, x+1, x-W, x+W is
# in bounds and moves never wrap: the newline column blocks row ends.
_TR = bytes.maketrans(b"#\n.SE", b"##...")


def _grid(data, W):
    g = bytearray(b"#" * W)
    g += data.translate(_TR)
    g += b"#" * W
    return g


def solve_uni(data, W, s, e):
    """Level-by-level BFS from S; visited cells are overwritten with '#'."""
    g = _grid(data, W)
    g[s] = 35
    front = [s]
    d = 0
    while front:
        d += 1
        nxt = []
        ap = nxt.append
        for x in front:
            n = x - 1
            if g[n] != 35:
                g[n] = 35
                ap(n)
            n = x + 1
            if g[n] != 35:
                g[n] = 35
                ap(n)
            n = x - W
            if g[n] != 35:
                g[n] = 35
                ap(n)
            n = x + W
            if g[n] != 35:
                g[n] = 35
                ap(n)
        if g[e] == 35:
            return d
        front = nxt
    return -1


def solve_bi(data, W, s, e, cap=None):
    """Bidirectional level BFS, expanding the smaller frontier.

    Both visited sets are exact distance balls, so the first time an
    expansion touches the other side's visited set, da + db (after the
    expansion) is the shortest path length, whatever order levels were
    expanded in.  With cap set, returns None once more than cap cells
    have been expanded (a probe for a tiny component on either side).
    """
    g = _grid(data, W)
    g[s] = 1
    g[e] = 2
    fa = [s]
    fb = [e]
    da = db = 0
    exp = 0
    while fa and fb:
        if cap is not None and exp > cap:
            return None
        if len(fa) <= len(fb):
            da += 1
            exp += len(fa)
            nxt = []
            ap = nxt.append
            for x in fa:
                n = x - 1
                v = g[n]
                if v != 35 and v != 1:
                    if v == 2:
                        return da + db
                    g[n] = 1
                    ap(n)
                n = x + 1
                v = g[n]
                if v != 35 and v != 1:
                    if v == 2:
                        return da + db
                    g[n] = 1
                    ap(n)
                n = x - W
                v = g[n]
                if v != 35 and v != 1:
                    if v == 2:
                        return da + db
                    g[n] = 1
                    ap(n)
                n = x + W
                v = g[n]
                if v != 35 and v != 1:
                    if v == 2:
                        return da + db
                    g[n] = 1
                    ap(n)
            fa = nxt
        else:
            db += 1
            exp += len(fb)
            nxt = []
            ap = nxt.append
            for x in fb:
                n = x - 1
                v = g[n]
                if v != 35 and v != 2:
                    if v == 1:
                        return da + db
                    g[n] = 2
                    ap(n)
                n = x + 1
                v = g[n]
                if v != 35 and v != 2:
                    if v == 1:
                        return da + db
                    g[n] = 2
                    ap(n)
                n = x - W
                v = g[n]
                if v != 35 and v != 2:
                    if v == 1:
                        return da + db
                    g[n] = 2
                    ap(n)
                n = x + W
                v = g[n]
                if v != 35 and v != 2:
                    if v == 1:
                        return da + db
                    g[n] = 2
                    ap(n)
            fb = nxt
    return -1


def solve_astar(data, W, s, e, dx, dy, d0, cap, fcap):
    """Bucket A* with Manhattan heuristic (Dial's algorithm).

    f = g + h only ever stays or grows by 2, so buckets indexed by
    (f - d0) // 2 replace a heap; LIFO order inside a bucket makes the
    search dive along a shortest-looking route first.  A state packs
    position and the signed offsets to E into one int, so a neighbour
    state is the current state plus a constant.  Cells reached by a
    step toward E are optimal on generation (marked 64); cells reached
    by a step away are tentative (63), because a same-bucket parent
    might still reach them one bucket sooner.  Returns -2 if f passes
    fcap, -3 if expansions pass cap (caller falls back to BFS).
    """
    g = _grid(data, W)
    g[s] = 64
    buckets = [[(s << 24) | ((dx + 2048) << 12) | (dy + 2048)]]
    bi = 0
    f = d0
    exp = 0
    dr = (1 << 24) - (1 << 12)
    dl = -dr
    dd = (W << 24) - 1
    du = -dd
    while bi < len(buckets):
        if f > fcap:
            return -2
        bucket = buckets[bi]
        nxt = buckets[bi + 1] if bi + 1 < len(buckets) else None
        ap = bucket.append
        pop = bucket.pop
        while bucket:
            # Cap check per chunk of pops, not per expansion: the
            # per-node counter and compare cost a few percent here.
            chunk = 1024 if len(bucket) > 1024 else len(bucket)
            exp += chunk
            if exp > cap:
                return -3
            for _ in range(chunk):
                ent = pop()
                x = ent >> 24
                if g[x] == 35:
                    continue
                g[x] = 35
                dxf = (ent >> 12) & 4095
                dyf = ent & 4095
                n = x + 1
                v = g[n]
                if dxf > 2048:
                    if v != 35 and v != 64:
                        if n == e:
                            return f
                        g[n] = 64
                        ap(ent + dr)
                elif v == 46:
                    g[n] = 63
                    if nxt is None:
                        nxt = []
                        buckets.append(nxt)
                    nxt.append(ent + dr)
                n = x - 1
                v = g[n]
                if dxf < 2048:
                    if v != 35 and v != 64:
                        if n == e:
                            return f
                        g[n] = 64
                        ap(ent + dl)
                elif v == 46:
                    g[n] = 63
                    if nxt is None:
                        nxt = []
                        buckets.append(nxt)
                    nxt.append(ent + dl)
                n = x + W
                v = g[n]
                if dyf > 2048:
                    if v != 35 and v != 64:
                        if n == e:
                            return f
                        g[n] = 64
                        ap(ent + dd)
                elif v == 46:
                    g[n] = 63
                    if nxt is None:
                        nxt = []
                        buckets.append(nxt)
                    nxt.append(ent + dd)
                n = x - W
                v = g[n]
                if dyf < 2048:
                    if v != 35 and v != 64:
                        if n == e:
                            return f
                        g[n] = 64
                        ap(ent + du)
                elif v == 46:
                    g[n] = 63
                    if nxt is None:
                        nxt = []
                        buckets.append(nxt)
                    nxt.append(ent + du)
        bi += 1
        f += 2
    return -1


def looped_like(data, W, C, R):
    """True for perfect/looped-maze structure, from parity-class wall rates.

    In such mazes one (row, col) parity class is all rooms (no walls) and
    the opposite class is mostly pillars, while random walls, serpentines
    and lattices have near-uniform or differently patterned classes.
    Rows are sampled at hash-spread indices to avoid aliasing with the
    maze's own period.
    """
    cnt = [[0, 0], [0, 0]]
    tot = [[0, 0], [0, 0]]
    for i in range(32 if R > 32 else R):
        ri = ((i * 2654435761) >> 16) % R
        row = data[ri * W:ri * W + C]
        rp = ri & 1
        seg = row[0::2]
        cnt[rp][0] += seg.count(35)
        tot[rp][0] += len(seg)
        seg = row[1::2]
        cnt[rp][1] += seg.count(35)
        tot[rp][1] += len(seg)
    rates = [cnt[r][c] / tot[r][c] if tot[r][c] else 0.0
             for r in (0, 1) for c in (0, 1)]
    return min(rates) < 0.03 and max(rates) > 0.55


def sampled_wf(data, W, C, R):
    """Wall fraction estimated from 64 hash-spread rows.

    A full data.count(b"#") scan costs 1-2 ms on a 320k-cell maze,
    several percent of the whole solve; the estimate is within
    about 0.016 of exact on structured shapes, and the caller falls
    back to the exact count near every routing threshold.
    """
    cnt = 0
    n = 64 if R > 64 else R
    for i in range(n):
        ri = ((i * 2654435761) >> 16) % R
        cnt += data[ri * W:ri * W + C].count(35)
    return cnt / (n * C) if n and C else 0.0


def solve_maze(data):
    nl = data.find(b"\n")
    C = nl if nl >= 0 else len(data)
    W = C + 1
    R = (len(data) + 1) // W if nl >= 0 else 1
    N = R * C
    sp = data.find(b"S")
    ep = data.find(b"E")
    sr, sc = divmod(sp, W)
    er, ec = divmod(ep, W)
    dx = ec - sc
    dy = er - sr
    d0 = abs(dx) + abs(dy)
    if d0 == 1:
        return 1
    s = sp + W
    e = ep + W
    if N <= 6000 or R <= 3 or C <= 3:
        if data.count(b"#") == 0:
            return d0
        return solve_uni(data, W, s, e)
    wf = sampled_wf(data, W, C, R)
    if wf < 0.02 or abs(wf - 0.05) < 0.025 or abs(wf - 0.12) < 0.025 \
            or abs(wf - 0.27) < 0.025 or abs(wf - 0.41) < 0.025:
        walls = data.count(b"#")
        if walls == 0:
            return d0
        wf = walls / N
    fcap = d0 + (d0 // 2 if d0 > 1600 else 800)
    if wf >= 0.12 and data.count(b"#" * 24) > N // 800:
        # Long unbroken wall rows: a serpentine.  Its path is most of the
        # grid, so plain BFS beats any guided search; skip the probe too.
        return solve_uni(data, W, s, e)
    if wf < 0.27:
        # Probe first: a shut-in S or E exhausts its small component and
        # answers -1 (or a short path) before A* can waste time on it.
        r = solve_bi(data, W, s, e, cap=min(3000, max(2000, N // 96)))
        if r is not None:
            return r
        if wf < 0.005:
            # A lone wall line / staircase / diagonal: plain BFS explores
            # only S's side, A* and bidirectional both explore far more.
            return solve_uni(data, W, s, e)
        cap = max(9000, 12 * d0) if wf < 0.05 else max(18000, 38 * d0)
        r = solve_astar(data, W, s, e, dx, dy, d0, cap, fcap)
        if r >= -1:
            return r
        if r == -2:
            return solve_uni(data, W, s, e)
        return solve_bi(data, W, s, e)
    if wf <= 0.41 and looped_like(data, W, C, R):
        r = solve_astar(data, W, s, e, dx, dy, d0, max(40000, N // 4), fcap)
        if r >= -1:
            return r
        return solve_uni(data, W, s, e)
    return solve_uni(data, W, s, e)


def main():
    indir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    outdir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = None
    for fn in os.listdir(indir):
        if fn.endswith(".in"):
            name = fn
            break
    if name is None:
        name = os.listdir(indir)[0]
    with open(os.path.join(indir, name), "rb") as fh:
        data = fh.read()
    answers = [str(solve_maze(chunk)) for chunk in data.split(b"\n\n") if chunk]
    outname = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(outdir, outname), "wb") as fh:
        fh.write(("\n".join(answers) + "\n").encode())


main()
