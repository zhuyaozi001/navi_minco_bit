#!/usr/bin/env python3
"""Repair rmuc_2027.pgm tunnel openings with exact STL column geometry (2026-11-18).

背景: 旧 pgm(粒子语义+手工标注)把真洞口的白色区域画窄/画死, 全局 SMAC2D
open set exhausted, 车"不敢过洞"。本脚本不重生成全图(会冲掉用户手动禁行区),
只做:
  1. 对 STL 做逐柱精确垂直求交(法向区分地板/顶板), 得到每格候选驾驶层级 L;
     层级有效 <=> 该层上方净空 >= CAR_H(车高 0.2025m + 余量)。
  2. 从出生点做分层可达性洪泛(相邻格 |ΔL| <= CLIMB), 得到物理可通行集合 exact_free。
  3. 仅在"真洞区域"(存在 顶板下表面(法向朝下) + 下方净空 的柱位聚类)内,
     把 exact_free 为真的格子刷白, 其余区域保持旧 pgm 不变。
输出: 覆盖写 rmuc_2027.pgm (先备份到 /tmp), 并打印 0.30m 腐蚀后的连通性检查。
"""
import os
import shutil
import time
from collections import defaultdict, deque

import numpy as np
from PIL import Image
from scipy import ndimage

BASE = '/home/gwood/bit_ws_mnt/src/simulation/sentry_simulation'
STL = os.path.join(BASE, 'resource/models/rmuc_2027/meshes/rmuc_2027.stl')
PGM = os.path.join(BASE, 'maps/rmuc_2027.pgm')
TRI_CACHE = '/tmp/rmuc2027_tri.npy'
MESH = np.array([9.876033782958984, 3.7196600437164307, -1.6174602031707764])
RES = 0.05
W, H = 583, 324
CAR_H = 0.22      # 车高 0.2025m + 余量
CLIMB = 0.15      # 允许爬升(与 ROG surface_height_delta_max 一致)
SPAWN = (22.0, 6.0)
ERODE = 0.30      # 车内切半径

# 用户手动封禁区域(gen_pgm_from_stl.py 的 OVERRIDE_BLOCK / OVERRIDE_BLOCK_FULL,
# 2026-11-15 用户 Gazebo 对照标注): 这些矩形内一律不得打开。
# 首版修复把东西六角塔(B1/B5)内顶板结构误判为"真洞"而掏空, 用户指出"地图更错了"。
KEEP_SEALED = [
    (1.7, 4.0, 7.3, 9.9),     # B1 西六角塔
    (2.2, 2.8, 2.9, 5.3),     # B2 西南结构
    (10.8, 12.5, 11.1, 12.3),  # B3 环西北 0.4m 块
    (15.9, 17.5, 3.4, 4.6),   # B4 环东南 0.4m 块
    (22.9, 25.8, 6.0, 8.9),   # B5 东六角塔
    (19.05, 23.0, 13.15, 15.65),  # 东北角区(整框禁行)
    (5.2, 9.4, 0.0, 2.6),     # 西南底边区(整框禁行)
]


def load_triangles():
    if os.path.exists(TRI_CACHE):
        tri = np.load(TRI_CACHE)
    else:
        import trimesh
        tri = np.array(trimesh.load(STL, force='mesh').triangles, dtype=np.float64)
        np.save(TRI_CACHE, tri)
    return tri + MESH


def build_columns(T):
    """每 0.05m 柱求精确表面列表, 返回有效驾驶层级表 levels[cy][cx]."""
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
            o = np.argsort(z)
            z, nn = z[o], nn[o]
            ls = []
            for k in range(len(z)):
                if nn[k] < 0.85 or z[k] < -0.35 or z[k] > 1.6:
                    continue
                L = z[k]
                above = z[z > L + 0.03]
                void = (above.min() - L) if len(above) else 99.0
                if void >= CAR_H:
                    ls.append(round(float(L), 4))
            if ls:
                levels[cy][cx] = sorted(set(ls))
    return levels


def flood(levels):
    """分层可达性洪泛: 状态=(格, 层级), 相邻格 |ΔL|<=CLIMB 可走."""
    sc = (int(SPAWN[1] / RES), int(SPAWN[0] / RES))
    if not levels[sc[0]][sc[1]]:
        raise RuntimeError('spawn 无有效驾驶层级')
    L0 = min(levels[sc[0]][sc[1]], key=lambda v: abs(v - 0.03))
    visited = {(sc[0], sc[1], L0)}
    dq = deque([(sc[0], sc[1], L0)])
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
    return free


def tunnel_regions(T, levels):
    """真洞 = 存在 [朝上地板 L, 朝下顶板 U] 相邻表面且 U-L>=CAR_H 的柱位聚类."""
    A, B, C = T[:, 0], T[:, 1], T[:, 2]
    n = np.cross(B - A, C - A)
    nl = np.linalg.norm(n, axis=1)
    nl[nl == 0] = 1
    nz = n[:, 2] / nl
    cand = (nz < -0.85) & (T[:, :, 2].min(axis=1) > 0.05) & (T[:, :, 2].max(axis=1) < 1.6)
    idx = np.where(cand)[0]
    pts = set()
    for i in idx:
        t = T[i]
        lo, hi = t[:, :2].min(axis=0), t[:, :2].max(axis=0)
        for x in np.arange(lo[0], hi[0] + 1e-6, 0.1):
            for y in np.arange(lo[1], hi[1] + 1e-6, 0.1):
                pts.add((round(x, 2), round(y, 2)))
        pts.add((round(t[:, 0].mean(), 2), round(t[:, 1].mean(), 2)))
    v0 = B[:, :2] - A[:, :2]
    v1 = C[:, :2] - A[:, :2]
    den = v0[:, 0] * v1[:, 1] - v1[:, 0] * v0[:, 1]
    valid = np.abs(den) > 1e-12
    found = []
    for x, y in pts:
        v2 = np.array([x, y]) - A[:, :2]
        with np.errstate(divide='ignore', invalid='ignore'):
            u = (v2[:, 0] * v1[:, 1] - v1[:, 0] * v2[:, 1]) / den
            v = (v0[:, 0] * v2[:, 1] - v2[:, 0] * v0[:, 1]) / den
        m = valid & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
        if not m.any():
            continue
        z = A[m, 2] + u[m] * (B[m, 2] - A[m, 2]) + v[m] * (C[m, 2] - A[m, 2])
        nn = nz[m]
        o = np.argsort(z)
        z, nn = z[o], nn[o]
        for k in range(1, len(z) - 1):
            if nn[k] < -0.85 and z[k] - z[k - 1] >= 0.18 and -0.05 < z[k - 1] < 0.6 and nn[k - 1] > 0.85:
                found.append((x, y))
                break
    S = {(round(p[0] / 0.1), round(p[1] / 0.1)) for p in found}
    seen, clusters = set(), []
    for k in S:
        if k in seen:
            continue
        q = deque([k])
        seen.add(k)
        comp = []
        while q:
            a = q.popleft()
            comp.append(a)
            for dx in (-2, -1, 0, 1, 2):
                for dy in (-2, -1, 0, 1, 2):
                    b = (a[0] + dx, a[1] + dy)
                    if b in S and b not in seen:
                        seen.add(b)
                        q.append(b)
        if len(comp) >= 15:
            clusters.append(comp)
    mask = np.zeros((H, W), bool)
    for comp in clusters:
        xs = np.array([k[0] for k in comp]) * 0.1
        ys = np.array([k[1] for k in comp]) * 0.1
        c0 = max(0, int((xs.min() - 0.25) / RES))
        c1 = min(W, int((xs.max() + 0.25) / RES) + 1)
        r0 = max(0, H - 1 - int((ys.max() + 0.25) / RES))
        r1 = min(H, H - 1 - int((ys.min() - 0.25) / RES) + 1)
        mask[r0:r1, c0:c1] = True
    return mask


def report(free, tag):
    dist = ndimage.distance_transform_edt(free) * RES
    trav = dist > ERODE
    lab, n = ndimage.label(trav)

    def cell(x, y):
        return (H - 1 - int(y / RES), int(x / RES))

    sp = lab[cell(*SPAWN)]
    print('%s: 0.30m 腐蚀后分量数 %d, spawn 分量 %d 格' % (tag, n, int((lab == sp).sum())))
    for pt in [(15.5, 6.4), (18.56, 13.3), (2.45, 8.0), (16.0, 10.0)]:
        r, c = cell(*pt)
        print('   %s 可站=%s 与spawn连通=%s' % (pt, bool(trav[r, c]),
              bool(lab[r, c] == sp) if trav[r, c] else '-'))


def main():
    t0 = time.time()
    T = load_triangles()
    levels = build_columns(T)
    exact_free = flood(levels)
    print('精确可通行集合 %d 格 (%.1fs)' % (int(exact_free.sum()), time.time() - t0))
    mask = tunnel_regions(T, levels)
    old = np.array(Image.open(PGM)) >= 205
    sealed = np.zeros((H, W), bool)
    for x0, x1, y0, y1 in KEEP_SEALED:
        c0 = max(0, int(x0 / RES))
        c1 = min(W, int(x1 / RES) + 1)
        r0 = max(0, H - 1 - int(y1 / RES))
        r1 = min(H, H - 1 - int(y0 / RES) + 1)
        sealed[r0:r1, c0:c1] = True
    mask &= ~sealed
    new = old | (exact_free & mask)
    report(old, '旧图')
    report(new, '旧图+真洞区域精确打开')
    backup = '/tmp/rmuc_2027.pgm.bak_20261118'
    if not os.path.exists(backup):
        shutil.copy(PGM, backup)
        print('旧图已备份:', backup)
    out = np.where(new, 254, 0).astype(np.uint8)
    Image.fromarray(out).save(PGM)
    print('已写入 %s (新打开 %d 格)' % (PGM, int((new & ~old).sum())))


if __name__ == '__main__':
    main()
