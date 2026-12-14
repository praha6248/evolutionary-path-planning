"""Generuje trudniejsze mapy testowe maps/map2.txt ... map4.txt (60 x 40)."""
from pathlib import Path

W, H = 60, 40
ROOT = Path(__file__).resolve().parent.parent


def write(name, title, start, goal, rects):
    g = [["."] * W for _ in range(H)]
    for x0, x1, y0, y1 in rects:              # komorki [x0, x1) x [y0, y1)
        for y in range(y0, y1):
            for x in range(x0, x1):
                g[y][x] = "#"
    head = [f"# {title}", "# '.' wolne, '#' przeszkoda; x w prawo, y w dol",
            f"size {W} {H}", f"start {start[0]} {start[1]}", f"goal {goal[0]} {goal[1]}"]
    (ROOT / "maps" / name).write_text("\n".join(head + ["".join(r) for r in g]) + "\n")


def main():
    # slalom: cztery sciany na przemian od gory i od dolu
    write("map2.txt", "Slalom: cztery sciany", (3.5, 20.5), (56.5, 20.5),
          [(10, 13, 0, 30), (22, 25, 10, 40), (34, 37, 0, 30), (46, 49, 10, 40)])

    # waskie przejscia: trzy pelne sciany z otworami o szerokosci 3 komorek
    write("map3.txt", "Waskie przejscia: trzy sciany z otworami", (4.5, 20.5), (55.5, 20.5),
          [(15, 17, 0, 5), (15, 17, 8, 40),
           (30, 32, 0, 32), (30, 32, 35, 40),
           (45, 47, 0, 10), (45, 47, 13, 40)])

    # pulapka: kieszen w ksztalcie litery U otwarta w strone startu
    write("map4.txt", "Pulapka w ksztalcie U", (5.5, 20.5), (54.5, 20.5),
          [(40, 43, 8, 33), (20, 40, 8, 11), (20, 40, 30, 33)])


if __name__ == "__main__":
    main()
