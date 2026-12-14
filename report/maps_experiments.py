"""Serie 30 uruchomien na mapach map1-map6 i porownanie z optimum oraz A*.

    .venv/Scripts/python.exe report/maps_experiments.py      (z katalogu projektu)
"""
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(HERE))

import robot_ga  # noqa: E402
from optimum import astar, load_map, visibility_optimum  # noqa: E402

CONFIGS = {
    "baza": dict(pop_size=100, generations=300, max_path=8),
    "mocna": dict(pop_size=300, generations=1000, max_path=16),
}

out, plots = {}, []
for i in range(1, 7):
    path = ROOT / "maps" / f"map{i}.txt"
    grid, start, goal = load_map(path)
    vpath, vlen = visibility_optimum(grid, start, goal)
    _, alen, _ = astar(grid, start, goal)
    res = {"optimum": vlen, "optimum_points": len(vpath) - 2, "astar": alen}
    m = robot_ga.Map(str(path))
    for name, cfg in CONFIGS.items():
        runs = robot_ga.run_series(m, seeds=range(30), **cfg)
        d = robot_ga.summarize(runs)
        ok = [r for r in runs if r["best_collision"] == 0.0]
        d["median"] = float(np.median([r["best_value"] for r in runs]))
        d["best_free"] = min((r["best_value"] for r in ok), default=None)
        d["median_free"] = float(np.median([r["best_value"] for r in ok])) if ok else None
        res[name] = d
        # do rysunku: najlepsza sciezka konfiguracji mocniejszej
        if name == "mocna":
            best = min(ok or runs, key=lambda r: r["best_value"])
            plots.append((i, grid, start, goal, vpath, vlen, np.asarray(best["best_path"]),
                          best["best_value"], best["best_collision"]))
    out[f"map{i}"] = res
    print(f"map{i}", json.dumps(res), flush=True)

(HERE / "maps.json").write_text(json.dumps(out, indent=1))

fig, axes = plt.subplots(3, 2, figsize=(10, 10.6))
for ax, (i, grid, start, goal, vpath, vlen, gpath, gval, gcol) in zip(axes.flat, plots):
    ax.imshow(grid, cmap="Greys", extent=(0, grid.shape[1], grid.shape[0], 0), vmin=0, vmax=1.6)
    ax.plot(*zip(*vpath), "-", color="tab:orange", lw=2, label=f"optimum {vlen:.2f}")
    note = "" if gcol == 0 else " (kolizja)"
    ax.plot(gpath[:, 0], gpath[:, 1], "--", color="tab:green", lw=1.8,
            label=f"AG {gval:.2f}{note}")
    ax.plot(*start, "go", ms=7)
    ax.plot(*goal, "r*", ms=11)
    ax.set_title(f"map{i}", fontsize=10)
    ax.set_xlim(0, grid.shape[1])
    ax.set_ylim(grid.shape[0], 0)
    ax.set_aspect("equal")
    ax.legend(loc="lower right", fontsize=8)
fig.tight_layout()
fig.savefig(HERE / "img" / "maps.png", dpi=160)
