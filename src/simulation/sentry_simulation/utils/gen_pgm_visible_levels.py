#!/usr/bin/env python3
"""Generate rmuc_2027.pgm from visible-surface levels + level-aware flood (2026-11-18).

语义与在线 ROGMap 一致的核心观察: 在线雷达只能看到"从上方/侧面可见的表面",
看不到实心结构内部的地面。因此离线生成也必须只取可见表面, 否则:
  - 实心块内部地面被当成可站层(假洞腔);
  - 场地底壳把每个柱的高度差抬高, 平地也被判成墙。
规则(与 ROGMap projection 的薄表面/墙/洞腔三分类对应):
  1. 每柱从上方看第一个朝上(nz>0.85)的面 = 可驾驶面(薄表面/坡面/台面)。
  2. 若柱内存在朝下(nz<-0.85)的顶板下表面 U, 其下方净空到某个朝上面 F
     且 U-F >= CAR_H, 则 F 也是可驾驶面(洞腔地板)。
  3. 从出生点做分层可达性洪泛, 相邻格 |ΔL| <= CLIMB(0.15m, 不可爬台阶)。
  4. 洪泛到不了的格子(含高墙顶/实心块顶/结构内部) = 黑; 无几何格 = 白(场外)。
无采样噪声(逐柱精确求交), 无 OVERRIDE 禁行矩形(用户 2026-11-18 明确删掉)。
"""
import os
import time
from collections import defaultdict, deque

import numpy as np
from PIL import Image
from scipy import ndimage

BASE = '/home/gwood/bit_ws_mnt/src/simulation/sentry_simulation'
TRI_PATH = '/tmp/rmuc2027_tri.npy'
OUT = '/tmp/rmuc_2027_visible.pgm'
MESH = np.array([9.876033782958984, 3.7196600437164307, -1.6174602031707764])
RES = 0.05
W, H = 583, 324
CAR_H = 0.22      # 车高 0.2025m + 余量(净空不足即墙)
CLIMB = 0.15      # 可爬高度(与 ROG surface_height_delta_max 一致)
NZ_DRIVE = 0.85   # 可驾驶面法向(与粒子管线一致)
SPAWN = (22.0, 6.0)
ERODE = 0.30


def main():
    t0 = time.time()
    T = np.load(TRI_PATH) + MESH
    A, B, C = T[:, 0], T[:, 1], T[:, 2]
    v0 = B[:, :2] - A[:, :2]
    v1 = C[:, :2] - A[:, :2]
    den = v0[:, 0] * v1[:, 1] - v1[:, 0] * v0[:, 1]
    valid = np.abs(den) > 1e-12
    n = np.cross(B - A, C - A)
    nl = np.linalg.norm(n, axis=1)
    nl[nl == 0] = 1
    NZ = n[:, 2] / nl
    buckets = defaultdict(list)
    bx0 = np.floor(T[:, :, 0].min(axis=1) / 0.5).astype(int)
    bx1 = np.floor(T[:, :, 0].max(axis=1) / 0.5).astype(int)
    by0 = np.floor(T[:, :, 1].min(axis=1) / 0.5).astype(int)
    by1 = np.floor(T[:, :, 1].max(axis=1) / 0.5).astype(int)
    for i in range(len(T)):
        for bx in range(bx0[i], bx1[i] + 1):
            for by in range(by0[i], by1[i] + 1):
                buckets[(bx, by)].append(i)

    levels = [[None] * W for _ in range(H)]
    for cy in range(H):
        for cx in range(W):
            x = (cx + 0.5) * RES
            y = (cy + 0.5) * RES
            idx = buckets.get((int(x // 0.5), int(y // 0.5)))
            if not idx:
                continue
            idx = np.array(idx)
            a, b, c = A[idx], B[idx], C[idx]
            vv0, vv1, dd, nz, vd = v0[idx], v1[idx], den[idx], NZ[idx], valid[idx]
            v2 = np.array([x, y]) - a[:, :2]
            with np.errstate(divide='ignore', invalid='ignore'):
                u = (v2[:, 0] * vv1[:, 1] - vv1[:, 0] * v2[:, 1]) / dd
                v = (vv0[:, 0] * v2[:, 1] - v2[:, 0] * vv0[:, 1]) / dd
            m = vd & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
            if not m.any():
                continue
            z = a[m, 2] + u[m] * (b[m, 2] - a[m, 2]) + v[m] * (c[m, 2] - a[m, 2])
            nn = nz[m]
            o = np.argsort(-z)  # 从上到下 = 从上方可见的顺序
            z, nn = z[o], nn[o]
            ls = []
            # 1. 最上方第一个朝上可驾驶面
            for k in range(len(z)):
                if nn[k] > NZ_DRIVE:
                    if -0.35 <= z[k] <= 1.6:
                        ls.append(round(float(z[k]), 4))
                    break
            # 2. 洞腔地板: 朝下顶板下表面 U, 下方最近朝上面 F, 净空 U-F>=CAR_H
            for k in range(1, len(z)):
                if nn[k - 1] < -NZ_DRIVE and nn[k] > NZ_DRIVE:
                    U, F = z[k - 1], z[k]
                    if U - F >= CAR_H and -0.35 <= F <= 1.6:
                        ls.append(round(float(F), 4))
            if ls:
                levels[cy][cx] = sorted(set(ls))
    print('levels computed %.1fs' % (time.time() - t0))

    # 分层洪泛
    sc = (int(SPAWN[1] / RES), int(SPAWN[0] / RES))
    seeds = []
    for rad in range(0, 40):
        for dr in range(-rad, rad + 1):
            for dc in range(-rad, rad + 1):
                if max(abs(dr), abs(dc)) != rad:
                    continue
                rr, cc = sc[0] + dr, sc[1] + dc
                if 0 <= rr < H and 0 <= cc < W and levels[rr][cc]:
                    seeds.append((rr, cc))
        if seeds:
            break
    if not seeds:
        raise RuntimeError('spawn 附近无有效可驾驶面')
    visited = set()
    dq = deque()
    for r, c in seeds:
        for L in levels[r][c]:
            visited.add((r, c, L))
            dq.append((r, c, L))
    while dq:
        r, c, L = dq.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if not (0 <= rr < H and 0 <= cc < W):
                continue
            ls = levels[rr][cc]
            if not ls:
                continue
            for L2 in ls:
                if abs(L2 - L) <= CLIMB and (rr, cc, L2) not in visited:
                    visited.add((rr, cc, L2))
                    dq.append((rr, cc, L2))
    free = np.zeros((H, W), bool)
    for r, c, _ in visited:
        free[H - 1 - r, c] = True
    img = np.where(free, 254, 0).astype(np.uint8)
    # 无几何格 = 场外 -> 白(与旧管线一致)
    has_geo = np.array([[levels[cy][cx] is not None for cx in range(W)] for cy in range(H)])
    img[~has_geo[::-1, :]] = 254
    Image.fromarray(img).save(OUT)
    print('written', OUT, 'free:', int((img == 254).sum()), 'occupied:', int((img == 0).sum()))

    free2 = img >= 205
    dist = ndimage.distance_transform_edt(free2) * RES
    trav = dist > ERODE
    lab, n = ndimage.label(trav)

    def cell(x, y):
        return (H - 1 - int(y / RES), int(x / RES))

    sp = lab[cell(*SPAWN)]
    print('0.30m 腐蚀: 分量数', n, 'spawn 分量', int((lab == sp).sum()))
    for pt in [(15.5, 6.4), (18.65, 13.3), (16, 10), (2.5, 8.5), (25.5, 8.5), (17.2, 6.36)]:
        r, c = cell(*pt)
        print('   %s free=%s dist=%.2f 与spawn连通=%s' % (pt, bool(free2[r, c]), dist[r, c],
              bool(lab[r, c] == sp) if trav[r, c] else '-'))


if __name__ == '__main__':
    main()
