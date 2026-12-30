"""3D grid search: A* (and weighted A*) and D* Lite on a 26-connected grid (pure python/numpy).

Cells are addressed by flat indices in a 1-cell padded array so neighbour access needs no bounds checks (the pad is blocked).
A move is allowed only if both end cells AND every cell the move 'touches' (all non-empty sub-moves: no squeezing diagonally between obstacle corners)
are free. Move cost = Euclidean step length x traversal cost of the cell entered; the heuristic is the Euclidean distance (admissible: cost >= 1)."""
import heapq
import itertools
import math

import numpy as np

INF = float('inf')


class _Topology:
    def __init__(self, shape):
        nx, ny, nz = shape
        self.shape = shape
        self.sz = 1
        self.sy = nz + 2
        self.sx = (ny + 2) * (nz + 2)
        self.n = (nx + 2) * (ny + 2) * (nz + 2)
        offs = [d for d in itertools.product((-1, 0, 1), repeat=3) if d != (0, 0, 0)]
        self.moves = []                                   # (flat delta, length_in_cells, tuple of required sub-deltas)
        for d in offs:
            sub = []
            for s in itertools.product(*[(0, d[i]) if d[i] else (0,) for i in range(3)]):
                if s != (0, 0, 0) and s != d:
                    sub.append(s[0] * self.sx + s[1] * self.sy + s[2])
            self.moves.append((d[0] * self.sx + d[1] * self.sy + d[2], math.sqrt(sum(v * v for v in d)), tuple(sub)))
        self.deltas = [m[0] for m in self.moves]

    def flat(self, c):
        return (c[0] + 1) * self.sx + (c[1] + 1) * self.sy + (c[2] + 1)

    def cell(self, i):
        x, r = divmod(i, self.sx); y, z = divmod(r, self.sy)
        return (x - 1, y - 1, z - 1)


def _padded(blocked, cost):
    shp = tuple(s + 2 for s in blocked.shape)
    pb = np.ones(shp, bool); pb[1:-1, 1:-1, 1:-1] = blocked
    pc = np.ones(shp, np.float32); pc[1:-1, 1:-1, 1:-1] = cost
    return pb.ravel().tolist(), pc.ravel().tolist()


class Searcher:
    """Holds a padded copy of the grid; use astar() or DStarLite(...)."""
    def __init__(self, grid):
        self.grid, self.topo = grid, _Topology(grid.blocked.shape)
        self.res = grid.res
        self.blocked, self.cost = _padded(grid.blocked, grid.cost)

    def passable(self, u, delta, subs):
        v = u + delta
        if self.blocked[v]:
            return False
        for s in subs:
            if self.blocked[u + s]:
                return False
        return True


def astar(srch: Searcher, start, goal, weight=1.0, max_expansions=400_000):
    """start/goal: cell tuples. Returns (list of cells or None, expanded)."""
    t = srch.topo; blocked, cost, res = srch.blocked, srch.cost, srch.res
    s, g = t.flat(start), t.flat(goal)
    if blocked[s] or blocked[g]:
        return None, 0
    gx, gy, gz = goal
    sx_, sy_, sz_ = t.sx, t.sy, 1
    gs = {s: 0.0}; came = {}; closed = set()
    def h(i):
        x, r = divmod(i, sx_); y, z = divmod(r, sy_)
        return math.sqrt((x - 1 - gx) ** 2 + (y - 1 - gy) ** 2 + (z - 1 - gz) ** 2) * res
    heap = [(weight * h(s), 0.0, s)]; exp = 0
    moves = [(d, L * res, sub) for d, L, sub in t.moves]
    while heap:
        f, gc, u = heapq.heappop(heap)
        if u in closed:
            continue
        closed.add(u); exp += 1
        if u == g:
            path = [u]
            while path[-1] in came:
                path.append(came[path[-1]])
            return [t.cell(i) for i in reversed(path)], exp
        if exp > max_expansions:
            return None, exp
        for d, step, sub in moves:
            v = u + d
            if blocked[v] or v in closed:
                continue
            ok = True
            for q in sub:
                if blocked[u + q]:
                    ok = False; break
            if not ok:
                continue
            ng = gc + step * cost[v]
            if ng < gs.get(v, INF):
                gs[v] = ng; came[v] = u
                heapq.heappush(heap, (ng + weight * h(v), ng, v))
    return None, exp


class DStarLite:
    """Incremental D* Lite (Koenig & Likhachev). Search runs backwards from the goal, so the vehicle (start) can move and map changes are folded in
    with update_cells() instead of replanning from scratch."""
    def __init__(self, srch: Searcher, start, goal):
        self.s, self.t = srch, srch.topo
        self.res = srch.res
        self.goal_c = goal
        self.start = self.t.flat(start); self.last = self.start; self.goal = self.t.flat(goal)
        n = self.t.n
        self.g = [INF] * n; self.rhs = [INF] * n
        self.km = 0.0; self.heap = []; self.inq = {}
        self.expanded = 0
        self.rhs[self.goal] = 0.0
        self._insert(self.goal)

    def _h(self, a, b):
        t = self.t
        xa, ra = divmod(a, t.sx); ya, za = divmod(ra, t.sy)
        xb, rb = divmod(b, t.sx); yb, zb = divmod(rb, t.sy)
        return math.sqrt((xa - xb) ** 2 + (ya - yb) ** 2 + (za - zb) ** 2) * self.res

    def _key(self, u):
        m = min(self.g[u], self.rhs[u])
        return (m + self._h(self.start, u) + self.km, m)

    def _insert(self, u):
        k = self._key(u); self.inq[u] = k; heapq.heappush(self.heap, (k[0], k[1], u))

    def _top(self):
        while self.heap:
            k0, k1, u = self.heap[0]
            if self.inq.get(u) == (k0, k1):
                return (k0, k1), u
            heapq.heappop(self.heap)
        return (INF, INF), None

    def _cost_to(self, u, delta, step, subs):
        """cost of moving u -> u+delta, INF if not allowed."""
        s = self.s
        if not s.passable(u, delta, subs):
            return INF
        return step * s.cost[u + delta]

    def _update(self, u):
        if u != self.goal:
            if self.s.blocked[u]:
                self.rhs[u] = INF
            else:
                best = INF; res = self.res; g = self.g
                for d, L, sub in self.t.moves:
                    gv = g[u + d]
                    if gv == INF:
                        continue
                    c = self._cost_to(u, d, L * res, sub)
                    if c + gv < best:
                        best = c + gv
                self.rhs[u] = best
        self.inq.pop(u, None)
        if self.g[u] != self.rhs[u]:
            self._insert(u)

    def compute(self, max_expansions=400_000):
        n0 = self.expanded
        while True:
            (k0, k1), u = self._top()
            ks = self._key(self.start)
            if not ((k0, k1) < ks or self.rhs[self.start] != self.g[self.start]):
                break
            if u is None:
                break
            self.expanded += 1
            if self.expanded - n0 > max_expansions:
                return False
            knew = self._key(u)
            if (k0, k1) < knew:
                self.inq[u] = knew; heapq.heappush(self.heap, (knew[0], knew[1], u)); continue
            heapq.heappop(self.heap); self.inq.pop(u, None)
            if self.g[u] > self.rhs[u]:
                self.g[u] = self.rhs[u]
                for d, _, _ in self.t.moves:
                    self._update(u + d)
            else:
                self.g[u] = INF
                self._update(u)
                for d, _, _ in self.t.moves:
                    self._update(u + d)
        return self.g[self.start] < INF or self.rhs[self.start] < INF

    def path(self):
        """Greedy descent from start. Returns list of cells or None."""
        if self.rhs[self.start] == INF and self.g[self.start] == INF:
            return None
        t, out, u = self.t, [self.start], self.start
        seen = {u}
        for _ in range(t.n):
            if u == self.goal:
                return [t.cell(i) for i in out]
            best, bv = INF, None
            for d, L, sub in t.moves:
                v = u + d
                if self.g[v] == INF:
                    continue
                c = self._cost_to(u, d, L * self.res, sub)
                if c + self.g[v] < best:
                    best, bv = c + self.g[v], v
            if bv is None or bv in seen:
                return None
            out.append(bv); seen.add(bv); u = bv
        return None

    def move_start(self, new_start):
        """The vehicle moved to cell new_start: shift km and keep the search."""
        ns = self.t.flat(new_start)
        self.km += self._h(self.last, ns); self.last = ns; self.start = ns

    def update_cells(self, cells):
        """Cells whose blocked state/cost changed (cell tuples; the Searcher's arrays must already be updated)."""
        t = self.t
        touched = set()
        for c in cells:
            f = t.flat(c)
            for dx in (-2, -1, 0, 1, 2):
                for dy in (-2, -1, 0, 1, 2):
                    for dz in (-2, -1, 0, 1, 2):
                        touched.add(f + dx * t.sx + dy * t.sy + dz)
        n = t.n
        for u in touched:
            if 0 <= u < n:
                self._update(u)
