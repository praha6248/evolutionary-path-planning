"""Labirynty z kilkoma mozliwymi drogami: maps/map5.txt i maps/map6.txt.

Skrypt liczy tez dlugosc najkrotszej sciezki dla KAZDEJ z drog (pozostale
przejscia sa na czas obliczen zamurowane) i zapisuje je w report/mazes.json.
"""
import itertools
import json
from pathlib import Path

from make_maps import write
from optimum import load_map, visibility_optimum

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent

# map5: trzy korytarze (gorny, srodkowy, dolny) rozdzielone dwiema "wyspami";
# w kazdym korytarzu sciany wymuszajace slalom. Prostokat: (x0, x1, y0, y1).
ISLANDS = [(10, 50, 12, 14), (10, 50, 26, 28)]
INNER = [(20, 22, 0, 8), (36, 38, 4, 12),          # gorny
         (22, 24, 14, 22), (36, 38, 18, 26),       # srodkowy
         (16, 18, 28, 36), (30, 32, 32, 40), (43, 45, 28, 36)]     # dolny
# zatyczki zamykajace wejscie do korytarza (tylko do liczenia dlugosci drog)
PLUGS5 = {"gorna": (10, 11, 0, 12), "srodkowa": (10, 11, 14, 26), "dolna": (10, 11, 28, 40)}

# map6: trzy sciany, w kazdej dwoje drzwi -> 2*2*2 = 8 drog
WALLS_X = [(15, 17), (30, 32), (45, 47)]
DOORS = [[(4, 7), (31, 34)], [(17, 20), (36, 39)], [(8, 11), (27, 30)]]
STUBS = [(7, 9, 10, 30), (22, 24, 0, 24), (37, 39, 16, 40), (52, 54, 10, 26)]


def walls6(closed=()):
    rects = []
    for i, ((x0, x1), doors) in enumerate(zip(WALLS_X, DOORS)):
        y = 0
        for j, (a, b) in enumerate(doors):
            if (i, j) in closed:
                continue
            rects.append((x0, x1, y, a))
            y = b
        rects.append((x0, x1, y, 40))
    return rects + STUBS


def shortest(name):
    grid, start, goal = load_map(ROOT / "maps" / name)
    return visibility_optimum(grid, start, goal)[1]


def main():
    out = {"map5": {}, "map6": {}}
    start5, goal5 = (3.5, 20.5), (56.5, 20.5)
    for route in PLUGS5:
        closed = [r for k, r in PLUGS5.items() if k != route]
        write("tmp.txt", "tmp", start5, goal5, ISLANDS + INNER + closed)
        out["map5"][route] = shortest("tmp.txt")
    start6, goal6 = (3.5, 20.5), (57.5, 20.5)
    for choice in itertools.product((0, 1), repeat=3):
        closed = {(i, 1 - c) for i, c in enumerate(choice)}
        write("tmp.txt", "tmp", start6, goal6, walls6(closed))
        out["map6"]["-".join("gora" if c == 0 else "dol" for c in choice)] = shortest("tmp.txt")
    (ROOT / "maps" / "tmp.txt").unlink()
    write("map5.txt", "Labirynt: trzy korytarze", start5, goal5, ISLANDS + INNER)
    write("map6.txt", "Labirynt: trzy sciany po dwoje drzwi, 8 drog", start6, goal6, walls6())
    (HERE / "mazes.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
