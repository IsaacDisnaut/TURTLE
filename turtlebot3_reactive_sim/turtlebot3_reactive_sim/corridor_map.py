"""Generate the Nav2 occupancy map that matches worlds/corridor.sdf.

Map frame == Gazebo world frame. Interior x: 0..length, y: -width/2..width/2,
walls `wall` thick just outside the interior; outside the walls is unknown.

    ros2 run turtlebot3_reactive_sim make_corridor_map --out maps/corridor
"""

import argparse
import os

FREE, OCCUPIED, UNKNOWN = 254, 0, 205


def make_grid(length=10.0, width=2.0, wall=0.1, margin=0.5, res=0.05):
    """Return (rows, origin, res). rows[0] is the TOP image row (max y)."""
    x0, y0 = -wall - margin, -width / 2 - wall - margin
    nx = int(round((length + 2 * (wall + margin)) / res))
    ny = int(round((width + 2 * (wall + margin)) / res))
    eps = 1e-9
    grid = []
    for j in range(ny):                       # j=0 -> lowest y
        y = y0 + (j + 0.5) * res
        row = []
        for i in range(nx):
            x = x0 + (i + 0.5) * res
            inside = 0 - eps <= x <= length + eps and -width / 2 - eps <= y <= width / 2 + eps
            in_walls = (-wall - eps <= x <= length + wall + eps
                        and -width / 2 - wall - eps <= y <= width / 2 + wall + eps)
            row.append(FREE if inside else OCCUPIED if in_walls else UNKNOWN)
        grid.append(row)
    grid.reverse()                            # PGM is stored top row first
    return grid, (x0, y0), res


def write_map(out_base, **kw):
    grid, (x0, y0), res = make_grid(**kw)
    h, w = len(grid), len(grid[0])
    with open(out_base + '.pgm', 'wb') as f:
        f.write(f'P5\n# turtlebot3_reactive_sim corridor\n{w} {h}\n255\n'.encode())
        f.write(bytes(v for row in grid for v in row))
    with open(out_base + '.yaml', 'w') as f:
        f.write(
            f'image: {os.path.basename(out_base)}.pgm\n'
            f'mode: trinary\n'
            f'resolution: {res}\n'
            f'origin: [{x0:.3f}, {y0:.3f}, 0.0]\n'
            f'negate: 0\n'
            f'occupied_thresh: 0.65\n'
            f'free_thresh: 0.25\n')
    return w, h


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', default='corridor', help='output path without extension')
    ap.add_argument('--length', type=float, default=10.0)
    ap.add_argument('--width', type=float, default=2.0)
    ap.add_argument('--wall', type=float, default=0.1)
    ap.add_argument('--res', type=float, default=0.05)
    a = ap.parse_args()
    w, h = write_map(a.out, length=a.length, width=a.width, wall=a.wall, res=a.res)
    print(f'wrote {a.out}.pgm ({w}x{h}) and {a.out}.yaml')


if __name__ == '__main__':
    main()
