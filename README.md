# Evolutionary Algorithm — Mobile Robot Path Planning

[![CI](https://github.com/praha6248/evolutionary-path-planning/actions/workflows/ci.yml/badge.svg)](https://github.com/praha6248/evolutionary-path-planning/actions/workflows/ci.yml)
![C++17](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-pybind11-3776AB?logo=python&logoColor=white)

🇵🇱 [Wersja polska](README.pl.md)

A genetic algorithm that plans a path for a mobile robot on a 2D occupancy-grid map.
A path is a sequence of waypoints in Cartesian coordinates (x, y); the objective function
combines path length with a penalty for every unit of length that passes through an obstacle.

The core is written in C++17 and exposed to Python through **pybind11**, so experiments,
parameter sweeps and plots can be run from Python without recompiling.

## Evolutionary cycle

Following the classic GA scheme (`Population::next_generation`):

| Step | Function | Description |
|---|---|---|
| Populacja osobników | konstruktor `Population` | `pop_size` osobników, każdy to losowa liczba (0…`max_path`) losowych punktów na mapie |
| Funkcja celu → stopień przystosowania | `Population::evaluate`, `Goal_function::value` | wartość = długość + `collision_penalty` × długość w przeszkodach; przystosowanie = 1 / (1 + wartość) |
| Selekcja | `Population::selection` | ruletka: prawdopodobieństwo wyboru proporcjonalne do przystosowania |
| Operacje genetyczne | `Population::genetic_operations` | krzyżowanie dwupunktowe (`crossover`) i mutacja (`mutation`) |
| Podstawienie | `Population::replacement` | potomkowie zastępują populację; `elite` najlepszych starych osobników zastępuje najgorszych potomków |

An individual stores only the intermediate waypoints. Start and goal are shared by all
individuals and are attached when the objective is evaluated.

**Kodowanie:** kod Graya. Gen (punkt) to `2 * bits` bitów: najpierw współrzędna x,
potem y. Genotyp dekoduje się do punktu dopiero przy ocenie.

**Mutacja:** każdy bit z prawdopodobieństwem `mutation_prob` jest negowany.
Rzadziej dodawany jest nowy punkt (`insert_prob`, rozrzut `insert_sigma`) albo
usuwany istniejący (`delete_prob`), żeby zmieniała się też długość chromosomu.

**Krzyżowanie:** dwupunktowe na łańcuchu bitów. Geny cięcia są losowane osobno
w każdym rodzicu, numery bitów są wspólne, więc dzieci mogą mieć inną liczbę
punktów niż rodzice (najwyżej `max_path`).

Parametry są w strukturze `Parameters` (`inc/population.hpp`), domyślne wartości
to m.in. `bits=10` i `mutation_prob=0.02`. Można je zmieniać z Pythona bez rekompilacji.

## Project layout

```
inc/point.h, src/point.cpp                   punkt (xp, yp)
inc/map.hpp, src/map.cpp                     mapa z przeszkodami, kolizje odcinka
inc/goal_function.hpp, src/goal_function.cpp funkcja celu
inc/population.hpp, src/population.cpp       populacja i cykl AG
src/main.cpp                                 program terminalowy, zapis CSV
bindings/module.cpp                          moduł Pythona (pybind11)
python/robot_ga/                             pakiet Pythona: experiments.py, plots.py
python/example.py                            przykład użycia biblioteki
maps/map1.txt ... map6.txt                   mapy testowe (map5, map6: labirynty)
report/                                      raport i skrypty eksperymentów
plot.py                                      wykresy z plików CSV programu terminalowego
```

## Setup (once)

```bash
sudo apt install build-essential cmake python3-dev python3-venv
python3 -m venv .venv
source .venv/bin/activate              # in every new terminal
pip install pybind11 scikit-build-core numpy matplotlib
```

## Python library

Development build (the module is placed in `python/robot_ga/`):

```bash
cmake -S . -B build -Dpybind11_DIR=$(python -m pybind11 --cmakedir)
cmake --build build                    # after every C++ change
PYTHONPATH=python python python/example.py
```

Or install it as a package (`import robot_ga` then works from anywhere; reinstall after
C++ changes):

```bash
pip install .
```

Usage:

```python
import robot_ga
from robot_ga import plots

m = robot_ga.Map("maps/map1.txt")

# single run; algorithm parameters as in Parameters, e.g. mutation_prob, pop_size
r = robot_ga.run(m, generations=300, max_path=8, seed=1,
                 mutation_prob=0.04, snapshot_every=50)
print(r["best_value"], r["best_collision"], r["time_s"])

plots.plot_path(m, r["best_path"])
plots.plot_convergence(r["history"])
plots.plot_snapshots(m, r["snapshots"])
plots.animate(m, r["snapshots"]).save("results/evolution.gif", writer="pillow")

# 30 runs + statistics (best, mean, worst, std, share of collision-free paths)
series = robot_ga.run_series(m, seeds=range(30), generations=300)
print(robot_ga.summarize(series))

# step by step, directly on the Population class
pop = robot_ga.Population(m, max_path=8, seed=1,
                          params=robot_ga.make_parameters(pop_size=200))
for g in range(100):
    pop.next_generation()        # selection -> genetic operators -> replacement
print(pop.best_value(), pop.best_path())
plots.plot_population(m, pop.individuals())
```

| Item | Description |
|---|---|
| `Map(plik)` | `width`, `height`, `start`, `goal`, `grid` (numpy), `is_free(x, y)`, `collision_length(...)` |
| `Parameters` / `make_parameters(**kw)` | `pop_size`, `crossover_prob`, `mutation_prob`, `bits`, `insert_sigma`, `insert_prob`, `delete_prob`, `elite`, `collision_penalty` |
| `Population(map, max_path, seed, params)` | `next_generation()`, `run(n)`, `best_path()`, `best_value()`, `mean_value()`, `best_collision()`, `individuals()`, `goal_values()`, `fitness()` |
| `goal_value(path, map, penalty)` | (value, length, collision) for any full path of shape `(n, 2)` |
| `run`, `run_series`, `summarize` | experiments and statistics |
| `plots.*` | `plot_map`, `plot_path`, `plot_convergence`, `plot_population`, `plot_snapshots`, `animate` |

## Command-line program

```bash
cmake --build build

./build/robot_ga [map] [generations] [max_points] [seed]
./build/robot_ga maps/map1.txt 300 8 1

python3 plot.py maps/map1.txt
```

The program writes `results/best_path.csv` and `results/history.csv`; `plot.py` turns them
into `results/best_path.png` (map with the path) and `results/convergence.png` (best and mean
objective value per generation). Run it from the project root.

## Tests

```bash
# C++ unit tests (GoogleTest is fetched automatically by CMake)
cmake -S . -B build -DROBOT_GA_BUILD_PYTHON=OFF -DROBOT_GA_BUILD_TESTS=ON
cmake --build build
ctest --test-dir build --output-on-failure

# Python package tests
pip install . pytest
pytest tests/test_python.py
```

The tests cover map parsing and validation, segment–obstacle collision length, the objective
function, determinism for a fixed seed, elitism (the best value never gets worse), validity of
individuals after many generations, and that the GA finds a collision-free detour around a wall.
GitHub Actions runs them on every push with GCC and Clang.

## Map format

```
# comment (only before the size line)
size 60 40
start 5.5 20.5
goal 55.5 20.5
....##....      <- 40 rows of 60 characters: '.' free, '#' obstacle
```

Coordinates: x to the right, y down; cell (cx, cy) covers [cx, cx+1) × [cy, cy+1).
Everything outside the map counts as an obstacle.
