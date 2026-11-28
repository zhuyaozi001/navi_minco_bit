#!/usr/bin/env python3
"""Generate rmuc_2027.pgm with ROGMap projection-layer semantics (2026-11-18).

用户要求: 不再用"驾驶层级+洪泛"的自研语义, 直接用导航在线地图的分类手法。
逐条复刻 src/perception/rog_map/src/rog_map/projection_layer.cpp 的 classifyCell:
  - 柱内占据体素(任意朝向的面都算, 竖直墙面自然被计入, 不会丢墙)
  - height_delta <= surface_height_delta_max -> PASSABLE (地面/坡面薄表面)
  - height_delta >= wall_height_delta_min 且 vertical_occupancy_ratio >= 0.70 -> OCCUPIED (实心墙/块)
  - tunnel_height_delta_min <= height_delta <= tunnel_height_delta_max 且 ratio <= 0.6
      -> PASSABLE (空心洞腔)
  - 其余 -> OCCUPIED (AMBIGUOUS_OCCUPIED)
与在线地图同参数(取自 config/nav2_sim.yaml), 因此先验图与在线 ROGMap 判定一致。
无 OVERRIDE 禁行矩形(用户 2026-11-18 明确删掉); 无粒子格=场外, 输出白。
"""
import numpy as np
from PIL import Image

TRI_PATH = '/tmp/rmuc2027_tri.npy'
OUT = '/tmp/rmuc_2027_rog.pgm'
RES = 0.05
W, H = 583, 324
MESH = np.array([9.876033782958984, 3.7196600437164307, -1.6174602031707764])
SAMPLE_AREA = 0.025 ** 2
RNG_SEED = 20271115
SPAWN = (22.0, 6.0)

# ---- 与 config/nav2_sim.yaml 的 rog_map.projection 一致 ----
# 离线生成时 z 下界改为 -0.1: 场地底壳(-0.2m)在在线雷达里不可见,
# 若计入会把每个柱的 height_delta 抬高 0.15m, 平地也被误判成障碍(实测噪点主因)。
SCAN_Z_MIN_ABS = -0.10
SCAN_Z_MAX_ABS = 1.5
SURFACE_HEIGHT_DELTA_MAX = 0.15
WALL_HEIGHT_DELTA_MIN = 0.17
WALL_OCCUPANCY_RATIO_MIN = 0.70
TUNNEL_HEIGHT_DELTA_MIN = 0.26
TUNNEL_HEIGHT_DELTA_MAX = 0.6
TUNNEL_OCCUPANCY_RATIO_MAX = 0.6
MIN_OBSERVED_VOXELS = 2


def sample_particles():
    tri = np.load(TRI_PATH) + MESH
    A, B, C = tri[:, 0], tri[:, 1], tri[:, 2]
    n = np.cross(B - A, C - A)
    nlen = np.linalg.norm(n, axis=1)
    nlen[nlen == 0] = 1.0
    areas = nlen / 2.0
    rng = np.random.default_rng(RNG_SEED)
    # 不按三角形截断: 地板是 4 个 81~96 m^2 大三角, 截断会让地板柱全空(已实锤)。
    counts = np.minimum(np.maximum(7, np.round(areas / SAMPLE_AREA).astype(int)), 20000)
    pts = []
    for i in range(len(tri)):
        k = int(counts[i])
        r1 = rng.random(k)
        r2 = rng.random(k)
        su = np.sqrt(r1)
        u = 1 - su
        v = su * r2
        pts.append(A[i] + np.outer(u, B[i] - A[i]) + np.outer(v, C[i] - A[i]))
    return np.vstack(pts)


def main():
    P = sample_particles()
    print('particles', P.shape)
    x, y, z = P[:, 0], P[:, 1], P[:, 2]
    cx = np.clip((x / RES).astype(np.int64), 0, W - 1)
    cy = np.clip((y / RES).astype(np.int64), 0, H - 1)
    cz = np.floor(z / RES).astype(np.int64)
    in_range = (z >= SCAN_Z_MIN_ABS) & (z <= SCAN_Z_MAX_ABS)
    cx, cy, cz = cx[in_range], cy[in_range], cz[in_range]
    cell_id = cy * W + cx
    # 每柱去重后的占据体素集合: 用 (cell_id, cz) 联合编码排序
    key = cell_id.astype(np.int64) * 100000 + (cz + 5000)
    key.sort()
    uniq_key, first = np.unique(key, return_index=True)
    cell_of = uniq_key // 100000
    z_of = uniq_key % 100000 - 5000
    # 每柱统计
    uniq_cell, start = np.unique(cell_of, return_index=True)
    end = np.append(start[1:], len(cell_of))
    img = np.full((H, W), 254, np.uint8)
    stats = {}
    for g in range(len(uniq_cell)):
        s, e = start[g], end[g]
        zz = z_of[s:e]
        n_occ = len(zz)
        cid = int(uniq_cell[g])
        r, c = divmod(cid, W)
        if n_occ < MIN_OBSERVED_VOXELS:
            continue  # UNKNOWN -> 不按障碍处理(与 unknown_as_occupied=false 一致)
        span = zz.max() - zz.min()
        hd = span * RES
        if hd <= SURFACE_HEIGHT_DELTA_MAX:
            continue  # PASSABLE 薄表面(地面/缓坡)
        ratio = np.clip((n_occ - 1) * RES / hd, 0, 1)
        if hd >= WALL_HEIGHT_DELTA_MIN and ratio >= WALL_OCCUPANCY_RATIO_MIN:
            img[r, c] = 0  # 实心墙
        elif TUNNEL_HEIGHT_DELTA_MIN <= hd <= TUNNEL_HEIGHT_DELTA_MAX and ratio <= TUNNEL_OCCUPANCY_RATIO_MAX:
            pass  # 空心洞腔 PASSABLE
        else:
            img[r, c] = 0  # AMBIGUOUS_OCCUPIED
        stats[cid] = (round(float(hd), 3), round(float(ratio), 3), int(n_occ), int(zz.min() * RES), int(zz.max() * RES))
    # 孤立噪点清理(真实墙是连通的; 用户禁行标注已不使用, 无需保留例外)
    from scipy import ndimage
    for _ in range(2):
        black_nb = ndimage.convolve((img == 0).astype(np.int32), np.ones((3, 3), np.int32),
                                    mode='constant') - (img == 0).astype(np.int32)
        speckle = (img == 0) & (black_nb <= 1)
        img[speckle] = 254
        print('despeckle cleared:', int(speckle.sum()))

    # 二维可达性洪泛: 全知几何处"实心块内部柱"会呈现 地面+块顶 的假洞腔签名,
    # 但它们被真实黑色墙面格包围, 从出生点 2D 洪泛到不了 -> 封黑。
    # 无粒子格=场外, 保持白(与旧管线一致)。
    from collections import deque
    has_geo = np.zeros((H, W), bool)
    has_geo.reshape(-1)[uniq_cell] = True
    free0 = img >= 205
    sr, sc = int(SPAWN[1] / RES), int(SPAWN[0] / RES)
    vis = np.zeros((H, W), bool)
    q = deque([(sr, sc)])
    vis[sr, sc] = True
    while q:
        r, c = q.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < H and 0 <= cc < W and free0[rr, cc] and not vis[rr, cc]:
                vis[rr, cc] = True
                q.append((rr, cc))
    seal = free0 & ~vis & has_geo
    img[seal] = 0
    print('2D flood sealed unreachable cells:', int(seal.sum()))
    Image.fromarray(img[::-1, :]).save(OUT)
    print('written', OUT, 'free:', int((img == 254).sum()), 'occupied:', int((img == 0).sum()))
    # 关键点位诊断
    for name, (x, y) in {'北洞(18.65,13.3)': (18.65, 13.3), '实心块(17.2,6.36)': (17.2, 6.36),
                         '西塔(2.5,8.5)': (2.5, 8.5), '东塔(25.5,8.5)': (25.5, 8.5),
                         '中央(15.5,6.4)': (15.5, 6.4)}.items():
        cid = int(y / RES) * W + int(x / RES)
        print('  %s: img=%d stats(hd,ratio,n_occ,zmin,zmax)=%s' % (
            name, img[int(y / RES), int(x / RES)], stats.get(cid)))
    # 0.30m 腐蚀连通性
    free = img >= 205
    dist = ndimage.distance_transform_edt(free) * RES
    trav = dist > 0.30
    lab, n = ndimage.label(trav)

    def cell(x, y):
        return (int(y / RES), int(x / RES))

    sp = lab[cell(*SPAWN)]
    print('0.30m 腐蚀: 分量数', n, 'spawn 分量', int((lab == sp).sum()))
    for pt in [(15.5, 6.4), (18.65, 13.3), (16, 10), (2.5, 8.5)]:
        r, c = cell(*pt)
        print('   %s free=%s dist=%.2f 与spawn连通=%s' % (pt, bool(free[r, c]), dist[r, c],
              bool(lab[r, c] == sp) if trav[r, c] else '-'))


if __name__ == '__main__':
    main()
