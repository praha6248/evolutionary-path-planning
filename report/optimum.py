"""Porownanie AG z rozwiazaniami referencyjnymi na mapie maps/map1.txt.

1. Graf widocznosci (dokladne optimum w przestrzeni ciaglej): wierzcholki to
   narozniki komorek-przeszkod, krawedz istnieje, gdy odcinek nie przechodzi
   przez wnetrze zadnej komorki-przeszkody. Najkrotsza droga: Dijkstra.
2. A* na siatce 8-sasiedztwa (srodki komorek) - klasyczna metoda grafowa.

Uruchomienie (z katalogu projektu):
    .venv/Scripts/python.exe report/optimum.py
"""
import heapq
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent


def load_map(path):
    grid, start, goal = [], None, None
    for line in path.read_text().splitlines():
        if not line:
            continue
        if set(line) <= {".", "#"}:
            grid.append([c == "#" for c in line])
        else:
            key, *vals = line.split()
            if key.startswith("#"):
                continue
            if key == "start":
                start = tuple(map(float, vals))
            elif key == "goal":
                goal = tuple(map(float, vals))
    return np.array(grid), start, goal


def seg_hits_cell(p, q, cx, cy, cw=1, ch=1):
    """Czy odcinek p-q przechodzi przez WNETRZE prostokata [cx,cx+cw]x[cy,cy+ch]
    (Liang-Barsky z otwartymi granicami)."""
    t0, t1 = 0.0, 1.0
    dx, dy = q[0] - p[0], q[1] - p[1]
    for pk, qk in ((-dx, p[0] - cx), (dx, cx + cw - p[0]), (-dy, p[1] - cy), (dy, cy + ch - p[1])):
        if pk == 0:
            if qk <= 0:
                return False
        else:
            t = qk / pk
            if pk < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
    return t1 - t0 > 1e-9


def visible(p, q, cells):
    for rect in cells:
        if seg_hits_cell(p, q, *rect):
            return False
    return True


def visibility_optimum(grid, start, goal):
    h, w = grid.shape
    cells = [(x, y) for y in range(h) for x in range(w) if grid[y, x]]
    # wierzcholki: narozniki przeszkod wypukle (sasiaduja z dokladnie 1 komorka-przeszkoda)
    occ = lambda x, y: 0 <= x < w and 0 <= y < h and grid[y, x]
    # pary sasiednich komorek 2x1 i 1x2: bez nich odcinek moglby biec po wspolnej
    # krawedzi dwoch komorek, czyli srodkiem sciany
    cells += [(x, y, 2, 1) for x, y in cells[:] if occ(x + 1, y)]
    cells += [(c[0], c[1], 1, 2) for c in cells[:] if len(c) == 2 and occ(c[0], c[1] + 1)]
    corners = []
    for y in range(h + 1):
        for x in range(w + 1):
            n = sum(occ(x + a, y + b) for a in (-1, 0) for b in (-1, 0))
            if n == 1 and 0 < x < w and 0 < y < h:
                corners.append((float(x), float(y)))
    nodes = [start] + corners + [goal]
    dist = {0: 0.0}
    prev = {}
    pq = [(0.0, 0)]
    done = set()
    while pq:
        d, i = heapq.heappop(pq)
        if i in done:
            continue
        done.add(i)
        if i == len(nodes) - 1:
            break
        for j in range(len(nodes)):
            if j in done:
                continue
            nd = d + math.dist(nodes[i], nodes[j])
            if nd < dist.get(j, math.inf) and visible(nodes[i], nodes[j], cells):
                dist[j] = nd
                prev[j] = i
                heapq.heappush(pq, (nd, j))
    k, path = len(nodes) - 1, []
    while k != 0:
        path.append(nodes[k])
        k = prev[k]
    path.append(nodes[0])
    return path[::-1], dist[len(nodes) - 1]


def astar(grid, start, goal):
    h, w = grid.shape
    s = (int(start[0]), int(start[1]))
    g = (int(goal[0]), int(goal[1]))
    heur = lambda c: math.dist(c, g)
    best = {s: 0.0}
    prev = {}
    pq = [(heur(s), 0.0, s)]
    expanded = 0
    while pq:
        _, d, c = heapq.heappop(pq)
        if d > best[c]:
            continue
        expanded += 1
        if c == g:
            break
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == dy == 0:
                    continue
                n = (c[0] + dx, c[1] + dy)
                if not (0 <= n[0] < w and 0 <= n[1] < h) or grid[n[1], n[0]]:
                    continue
                # bez scinania naroznikow przeszkod
                if dx and dy and (grid[c[1], n[0]] or grid[n[1], c[0]]):
                    continue
                nd = d + math.hypot(dx, dy)
                if nd < best.get(n, math.inf):
                    best[n] = nd
                    prev[n] = c
                    heapq.heappush(pq, (nd + heur(n), nd, n))
    path, c = [], g
    while c != s:
        path.append((c[0] + 0.5, c[1] + 0.5))
        c = prev[c]
    path.append((s[0] + 0.5, s[1] + 0.5))
    return path[::-1], best[g], expanded


def main():
    grid, start, goal = load_map(ROOT / "maps" / "map1.txt")
    vpath, vlen = visibility_optimum(grid, start, goal)
    apath, alen, expanded = astar(grid, start, goal)
    sys.path.insert(0, str(ROOT / "python"))
    import robot_ga
    m = robot_ga.Map(str(ROOT / "maps" / "map1.txt"))
    ga = [tuple(map(float, p)) for p in robot_ga.run(m, seed=1)["best_path"]]
    galen = sum(math.dist(a, b) for a, b in zip(ga, ga[1:]))

    res = {"visibility": {"length": vlen, "path": vpath},
           "astar": {"length": alen, "expanded": expanded, "n_cells": len(apath)},
           "ga_seed1": galen}
    print(json.dumps(res, indent=1))
    (Path(__file__).parent / "optimum.json").write_text(json.dumps(res, indent=1))

    fig, ax = plt.subplots(figsize=(6.4, 4.0))
    ax.imshow(grid, cmap="Greys", extent=(0, grid.shape[1], grid.shape[0], 0), vmin=0, vmax=1.6)
    for path, style, lab in ((apath, ":", f"A* 8-sąsiedztwo ({alen:.2f})"),
                             (vpath, "-", f"graf widoczności – optimum ({vlen:.2f})"),
                             (ga, "--", f"AG, ziarno 1 ({galen:.2f})")):
        xs, ys = zip(*path)
        ax.plot(xs, ys, style, lw=1.8, label=lab)
    ax.plot(*start, "go", ms=7)
    ax.plot(*goal, "r*", ms=11)
    ax.set_xlim(0, grid.shape[1])
    ax.set_ylim(grid.shape[0], 0)
    ax.set_aspect("equal")
    ax.legend(loc="lower right", fontsize=7.5)
    fig.tight_layout()
    fig.savefig(Path(__file__).parent / "img" / "optimum.png", dpi=160)


if __name__ == "__main__":
    main()
