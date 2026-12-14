"""Eksperymenty do raportu: serie 30 uruchomien dla roznych parametrow (zapis do report/experiments.json)."""
import json
import numpy as np
import robot_ga

m = robot_ga.Map("maps/map1.txt")
configs = {
    "baza (domyslne)": {},
    "mutation_prob=0.005": {"mutation_prob": 0.005},
    "mutation_prob=0.01": {"mutation_prob": 0.01},
    "mutation_prob=0.08": {"mutation_prob": 0.08},
    "bits=8": {"bits": 8},
    "pop_size=50": {"pop_size": 50},
    "pop_size=200": {"pop_size": 200},
    "elite=0": {"elite": 0},
    "crossover_prob=0.0": {"crossover_prob": 0.0},
    "collision_penalty=10": {"collision_penalty": 10.0},
}
out = {}
for name, kw in configs.items():
    s = robot_ga.run_series(m, seeds=range(30), generations=300, max_path=8, **kw)
    d = robot_ga.summarize(s)
    d["median"] = float(np.median([r["best_value"] for r in s]))
    out[name] = d
    print(name, {k: round(v, 3) for k, v in d.items()})
json.dump(out, open("report/experiments.json", "w"), indent=1)

# --- wykres pudelkowy (wartosc funkcji celu najlepszego osobnika, skala log) ---
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

data, labels = [], []
for name, kw in configs.items():
    s = robot_ga.run_series(m, seeds=range(30), generations=300, max_path=8, **kw)
    data.append([r["best_value"] for r in s])
    labels.append(name.replace(" (domyslne)", ""))
fig, ax = plt.subplots(figsize=(9, 4.6))
ax.boxplot(data, vert=True, showfliers=True)
ax.set_xticks(range(1, len(labels) + 1))
ax.set_xticklabels(labels, rotation=30, ha="right", fontsize=8)
ax.set_yscale("log")
ax.set_ylabel("najlepsza wartosc funkcji celu")
ax.grid(alpha=0.3, axis="y")
fig.tight_layout()
fig.savefig("report/img/boxplot.png", dpi=170)
