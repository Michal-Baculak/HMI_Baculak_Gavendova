"""Convert the Kobuki simulator world (priestor.txt, walls in cm) to the
occupancy-grid format used by AMCL and the HMI (see mapa.txt).

Output header: "offsetX offsetY res res" where res is cells per millimetre
(0.02 -> 50 mm cells). Row 0 is the top of the map (largest y), so a world
point (x, y) in mm lies in column floor(x*res) and row H-1-floor(y*res).

Usage: python priestor_to_map.py priestor.txt simulator.txt
"""
import math
import re
import sys

CELL_MM = 50.0
RES = 1.0 / CELL_MM


def read_walls(path):
    walls = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            pts = re.findall(r"\[([-\d.]+),([-\d.]+)\]", line.split("//")[0])
            if pts:
                walls.append([(float(x) * 10.0, float(y) * 10.0) for x, y in pts])
    return walls


def main(src, dst):
    walls = read_walls(src)
    max_x = max(x for w in walls for x, _ in w)
    max_y = max(y for w in walls for _, y in w)
    width = int(math.floor(max_x * RES)) + 1
    height = int(math.floor(max_y * RES)) + 1
    grid = [[0] * width for _ in range(height)]

    def mark(x, y):
        c = min(max(int(math.floor(x * RES)), 0), width - 1)
        r = min(max(height - 1 - int(math.floor(y * RES)), 0), height - 1)
        grid[r][c] = 1

    for wall in walls:
        closed = wall + [wall[0]]
        for (x1, y1), (x2, y2) in zip(closed, closed[1:]):
            steps = max(1, int(math.hypot(x2 - x1, y2 - y1) / (CELL_MM / 4)))
            for s in range(steps + 1):
                t = s / steps
                mark(x1 + (x2 - x1) * t, y1 + (y2 - y1) * t)

    with open(dst, "w", encoding="ascii", newline="\n") as f:
        f.write(f"0 0 {RES:.3f} {RES:.3f}\n")
        for row in grid:
            f.write("".join(str(v) for v in row) + "\n")
    print(f"{dst}: {width}x{height} cells of {CELL_MM:.0f} mm")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
