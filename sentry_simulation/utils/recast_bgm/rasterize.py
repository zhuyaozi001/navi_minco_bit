#!/usr/bin/env python3
"""Rasterize recast navmesh (walkable, reachability-pruned) to rmuc_2027 pgm."""
import json
import numpy as np
import cv2

RES = 0.05
W, H = 583, 324           # match existing rmuc_2027.yaml (origin [0,0,0])
SPAWN = (22.0, 6.0)

# keepout overrides (world coords, user-annotated)
OVERRIDE_BLOCK = [
    (1.7, 4.0, 7.3, 9.9),    # B1
    (2.2, 2.8, 2.9, 5.3),    # B2
    (10.8, 12.5, 11.1, 12.3),# B3
    (15.9, 17.5, 3.4, 4.6),  # B4
    (22.9, 25.8, 6.0, 8.9),  # B5
]
OVERRIDE_BLOCK_FULL = [
    (19.05, 23.0, 13.15, 15.65),  # NE corner region
    (5.2, 9.4, 0.0, 2.6),         # SW bottom strip
]

def world_to_px(wx, wy):
    col = int(wx / RES)
    row = H - 1 - int(wy / RES)
    return row, col

def main():
    with open('/tmp/recast_bgm/navmesh.json') as f:
        data = json.load(f)
    pos = np.array(data['positions'], dtype=np.float64).reshape(-1, 3)
    idx = np.array(data['indices'], dtype=np.int64).reshape(-1, 3)
    # recast -> ros: wx = rx, wy = -rz, wz = ry
    wx = pos[:, 0]
    wy = -pos[:, 2]

    grid = np.zeros((H, W), dtype=np.uint8)  # 0 = blocked, 255 = free
    for tri in idx:
        pts = np.empty((3, 2), dtype=np.int32)
        for k in range(3):
            r, c = world_to_px(wx[tri[k]], wy[tri[k]])
            pts[k] = (c, r)
        if (pts[:, 0].min() >= W or pts[:, 0].max() < 0 or
                pts[:, 1].min() >= H or pts[:, 1].max() < 0):
            continue
        cv2.fillConvexPoly(grid, pts, 255)

    free_before = int((grid == 255).sum())
    print(f'free cells from navmesh: {free_before} ({free_before*RES*RES:.1f} m^2)')

    # keepout overrides
    for (x0, x1, y0, y1) in OVERRIDE_BLOCK + OVERRIDE_BLOCK_FULL:
        r0, c0 = world_to_px(x0, y1)
        r1, c1 = world_to_px(x1, y0)
        grid[max(r0, 0):r1 + 1, max(c0, 0):c1 + 1] = 0

    # final BFS from spawn to drop keepout-disconnected islands
    sr, sc = world_to_px(*SPAWN)
    assert grid[sr, sc] == 255, f'spawn cell not free at {SPAWN}'
    mask = np.zeros((H + 2, W + 2), dtype=np.uint8)
    ff = grid.copy()
    cv2.floodFill(ff, mask, (sc, sr), 128)
    islands = int((ff == 255).sum())
    ff[ff == 255] = 0
    ff[ff == 128] = 255
    grid = ff
    free_after = int((grid == 255).sum())
    print(f'free after keepouts+BFS: {free_after} ({free_after*RES*RES:.1f} m^2), islands dropped: {islands}')

    # probes: (name, x, y, expect)
    probes = [
        ('spawn',            22.0, 6.0,  1),
        ('tunnel_S_inside',   9.5, 2.75, 1),
        ('tunnel_S_frame',    8.81, 2.75, 1),  # STL has no frame panel here; open floor
        ('tunnel_N_inside',  18.5, 13.25, 1),
        ('portal_S',          9.3, 3.9,  1),
        ('portal_N',         18.7, 12.1, 1),
        ('tower_S',          10.85, 4.1, 0),
        ('tower_N',          17.15, 11.9, 0),
        ('hex_tower_W',       2.3, 8.0,  0),
        ('hex_tower_E',      25.6, 8.0,  0),
        ('center_tower',     14.0, 8.0,  0),
        ('B3_block',         11.2, 11.7, 0),
        ('B4_block',         16.5, 4.0,  0),
        ('central_ring',     14.0, 4.0,  1),
        ('base_pocket_SW',    0.9, 1.5,  1),  # east of pocket lip (0.15 step) = main floor
        ('base_pocket_wedge', 0.6, 1.5,  0),  # pocket ramp itself: enclosed by 0.15 step + base wall
        ('right_half',       24.0, 5.0,  1),
        ('left_floor',        5.0, 5.0,  1),
        ('NE_corner',        21.0, 14.5, 0),
        ('SW_strip',          7.0, 1.3,  0),
    ]
    ok = True
    for name, x, y, expect in probes:
        r, c = world_to_px(x, y)
        if not (0 <= r < H and 0 <= c < W):
            print(f'  {name:16s} ({x},{y}) OUT OF GRID')
            ok = False
            continue
        got = 1 if grid[r, c] == 255 else 0
        flag = 'OK ' if got == expect else 'FAIL'
        if got != expect:
            ok = False
        print(f'  {flag} {name:16s} ({x:5.2f},{y:5.2f}) expect={"free" if expect else "occ"} got={"free" if got else "occ"}')
    print('ALL PROBES PASS' if ok else 'SOME PROBES FAILED')

    out = np.where(grid == 255, 254, 0).astype(np.uint8)
    cv2.imwrite('/tmp/rmuc_2027_recast.pgm', out)
    print('written /tmp/rmuc_2027_recast.pgm')

if __name__ == '__main__':
    main()
