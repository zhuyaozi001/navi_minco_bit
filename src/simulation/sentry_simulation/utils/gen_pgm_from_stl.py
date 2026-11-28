#!/usr/bin/env python3
"""Generate rmuc_2027.pgm from the collision STL (V, 2026-11-18).

1. 按面积在碰撞网格表面均匀撒点，小三角保底7点，不按三角面截断采样数。
2. 每5cm格聚类朝上驾驶面 (signed nz>0.906，坡度上限25度) 得到高度层L；
   本层以外的碰撞带 (L+0.03,L+0.22) 有粒子时不提供该驾驶层。
3. 近水平顶面、悬空朝下底面和较低地面同时存在且高差在车高量级内时，
   先标记为实体板候选；若它在同一STL实体内与净空足够的洞内驾驶面连续相接，
   则保留为高架通道地板，否则删除。覆盖种子只接受单一实体层和同实体顶板，
   底面与地面相接的普通平台不受影响。
4. 从出生点(22,6)做分层洪泛：跨层先满足 |ΔL|<=0.20，再由 ramp_ok
   区分竖直台阶与连续坡面。实体墙不能因顶面从别处到达而重新刷白。
5. 输出前做一次3x3墙体闭运算：passable->254(白)，其他->0(黑)。
6. 经用户明确授权，按实际顶板投影封死指定无出口洞并连接离散黑格；
   原侧与关于 MAP_CENTER=(14,8) 的中心镜像一起处理，不参与通用分类。
7. 经用户明确授权，清除洞内孤立伪黑格及横墙之间的竖向短黑段；
   横向墙整行和通用分类保持不变。
"""
from pathlib import Path

import numpy as np
import trimesh

MESH_PATH = Path(__file__).resolve().parent.parent / 'resource/models/rmuc_2027/meshes/rmuc_2027.stl'
TRI_PATH = '/tmp/rmuc2027_tri.npy'
OUT = '/tmp/rmuc_2027_regen.pgm'
RES = 0.05
W, H = 583, 324
ORIGIN_X, ORIGIN_Y = 0.0, 0.0
MESH_DX, MESH_DY, MESH_DZ = 9.876033782958984, 3.7196600437164307, -1.617
NZ_DRIVE = 0.906  # 可驾驶面坡度上限25度: 实测场上最陡坡道22度(12/21.5/22.2度三档),
# 再放一点余量到25度; 更陡的(75度塔饰件/竖直墙)一律不是可驾驶面。
BAND_LO = 0.15   # 可爬高度 (ROG surface_height_delta_max)
BAND_HI = 0.22   # 门楣净空: 倾斜雷达碰撞盒实际最高0.2137m+少量余量(原0.26过严)
STEP_MAX = 0.20  # 跨层绝对上限(粗筛); 真正的台阶/坡判别由 ramp_ok 的竖直立面检查完成
SURFACE_JOIN_MAX = 0.01  # 近水平连续面相邻格的高度容差，不是台阶放行阈值
BAND_MIN_POINTS = 1  # 粒子信息不丢: 碰撞带内任意1个粒子即为有效障碍证据
SAMPLE_AREA = 0.01 ** 2  # 每5cm格约25点(原0.025^2仅4点): 用户要求粒子数必须足够, 统计要稳
RNG_SEED = 20271115
SPAWN = (22.0, 6.0)

# 用户 Gazebo 对照标注 (world coords, x0,x1,y0,y1; 变换 img_x=820-45*wy, img_y=65+45*wx)
# 2026-11-18 用户确认: 删除全部 OVERRIDE 禁行/放宽矩形, 纯几何语义出图。
OVERRIDE_FREE = []
OVERRIDE_BLOCK = []
# 用户指定整框禁行 (2026-11-15 三批, "直接加上")
OVERRIDE_BLOCK_FULL = []

# 2026-11-18 用户明确授权的人工修正：指定墙线及其场地中心镜像一起处理。
MAP_CENTER = (14.0, 8.0)
TUNNEL_ROUTE_ENDPOINTS = [
    ((11.0, 14.0), (14.2218, 14.8793)),
    ((17.0, 2.0), (13.7782, 1.1207)),
    ((11.0, 2.7), (9.4293, 2.6575)),
    ((17.0, 13.3), (18.5707, 13.3425)),
]
TUNNEL_STATIC_CLEARANCE = 0.30
BASE_MANUAL_WALL_LINES = [
    ((9.95, 9.95), (12.55, 13.35)),
    ((10.05, 5.45), (10.25, 5.20)),
    ((10.25, 5.20), (10.25, 4.95)),
    ((10.25, 4.95), (10.45, 4.75)),
]
# B 接近路线的 STL 轮高截面：斜墙接水平墙，与既有横墙保持四格厚。
diag_start = (9.541141, 13.411247)
diag_end = (10.132590, 14.358046)
diag_dx = diag_end[0] - diag_start[0]
diag_dy = diag_end[1] - diag_start[1]
diag_len = np.hypot(diag_dx, diag_dy)
for k in range(4):
    offset = k * RES
    BASE_MANUAL_WALL_LINES.append(
        ((10.125, 14.375 + offset), (12.425, 14.375 + offset)))
    BASE_MANUAL_WALL_LINES.append(
        ((diag_start[0] - offset * diag_dy / diag_len,
          diag_start[1] + offset * diag_dx / diag_len),
         (diag_end[0] - offset * diag_dy / diag_len,
          diag_end[1] + offset * diag_dx / diag_len)))
MANUAL_WALL_LINES = BASE_MANUAL_WALL_LINES + [
    ((2 * MAP_CENTER[0] - p0[0], 2 * MAP_CENTER[1] - p0[1]),
     (2 * MAP_CENTER[0] - p1[0], 2 * MAP_CENTER[1] - p1[1]))
    for p0, p1 in BASE_MANUAL_WALL_LINES
]
BASE_DEAD_END_REGIONS = [(10.1, 10.8, 3.2, 3.75)]
MANUAL_DEAD_END_REGIONS = BASE_DEAD_END_REGIONS + [
    (2 * MAP_CENTER[0] - x1, 2 * MAP_CENTER[0] - x0,
     2 * MAP_CENTER[1] - y1, 2 * MAP_CENTER[1] - y0)
    for x0, x1, y0, y1 in BASE_DEAD_END_REGIONS
]
MANUAL_FREE_CELLS = [
    (13.925, 2.225), (14.075, 14.125),
    (13.925, 1.675), (13.925, 1.725), (13.925, 1.775),
    (14.075, 14.175), (14.075, 14.225), (14.075, 14.275), (14.075, 14.325),
    (14.075, 13.625), (14.075, 13.675),
]

tri = np.load(TRI_PATH)
A, B, C = tri[:, 0], tri[:, 1], tri[:, 2]
n = np.cross(B - A, C - A)
nlen = np.linalg.norm(n, axis=1)
nlen[nlen == 0] = 1.0
nz_signed = n[:, 2] / nlen
areas = nlen / 2.0

mesh = trimesh.load(MESH_PATH, force='mesh')
if len(mesh.faces) != len(tri):
    raise RuntimeError('STL 与三角面缓存数量不一致')
components = trimesh.graph.connected_components(
    mesh.face_adjacency, nodes=np.arange(len(mesh.faces)), min_len=1)
component_id = np.empty(len(tri), dtype=np.int32)
for i, faces in enumerate(components):
    component_id[faces] = i
del mesh, components

# ---------- 1. 粒子均匀采样 ----------
rng = np.random.default_rng(RNG_SEED)
counts = np.maximum(1, np.round(areas / SAMPLE_AREA).astype(int))
# 不再按三角形截断到 400: 地板是 4 个 81~96 m^2 大三角(共 354 m^2),
# cap400 只给 1600 点(应得 566k), 地板柱几乎全空 -> 无驾驶层级, 洪泛无法传播。
counts = np.minimum(counts, 2000000)  # 仅防异常巨大三角形的内存上限(不丢粒子)
total = int(counts.sum()) + int((counts < 7).sum()) * 7
print('sampling ~', total, 'particles on', len(tri), 'triangles')
pts_list = []
pdriv_list = []
psteep_list = []
pnz_list = []
pcomponent_list = []
for i in range(len(tri)):
    k = int(counts[i])
    if k < 7:
        # 小三角: 顶点3+边心3+质心1 保底, 保证 z 极值被采到
        vs = np.array([A[i], B[i], C[i], (A[i] + B[i]) / 2, (B[i] + C[i]) / 2,
                       (A[i] + C[i]) / 2, (A[i] + B[i] + C[i]) / 3])
        pts_list.append(vs)
        pdriv_list.append(np.full(7, nz_signed[i] > NZ_DRIVE))
        psteep_list.append(np.full(7, abs(nz_signed[i]) < 0.7))
        pnz_list.append(np.full(7, nz_signed[i], dtype=np.float32))
        pcomponent_list.append(np.full(7, component_id[i], dtype=np.int32))
        counts[i] = 0
        continue
    r1 = rng.random(k)
    r2 = rng.random(k)
    su = np.sqrt(r1)
    u = 1.0 - su
    v = su * r2
    pts_list.append(A[i] + np.outer(u, (B[i] - A[i])) + np.outer(v, (C[i] - A[i])))
    pdriv_list.append(np.full(k, nz_signed[i] > NZ_DRIVE))
    psteep_list.append(np.full(k, abs(nz_signed[i]) < 0.7))
    pnz_list.append(np.full(k, nz_signed[i], dtype=np.float32))
    pcomponent_list.append(np.full(k, component_id[i], dtype=np.int32))
pts = np.vstack(pts_list)
pdriv = np.concatenate(pdriv_list)
psteep = np.concatenate(psteep_list)
pnz = np.concatenate(pnz_list)
pcomponent = np.concatenate(pcomponent_list)
px = pts[:, 0] + MESH_DX
py = pts[:, 1] + MESH_DY
pz = pts[:, 2] + MESH_DZ

# ---------- 2. 按格分组 + 层级语义 ----------
# 打在图幅/场地外的粒子直接丢弃(剪枝保留), 不用 clip 夹到边界格——
# clip 会把场外点堆成边界上的假障碍。
in_bounds = (px >= ORIGIN_X) & (px < ORIGIN_X + W * RES) & (py >= ORIGIN_Y) & (py < ORIGIN_Y + H * RES)
px, py, pz, pdriv, pnz = px[in_bounds], py[in_bounds], pz[in_bounds], pdriv[in_bounds], pnz[in_bounds]
psteep = psteep[in_bounds]
pcomponent = pcomponent[in_bounds]
cxi = ((px - ORIGIN_X) / RES).astype(np.int64)
cyi = ((py - ORIGIN_Y) / RES).astype(np.int64)
cell_id = cyi * W + cxi
order = np.argsort(cell_id, kind='stable')
cell_sorted = cell_id[order]
pz_s = pz[order]
pdriv_s = pdriv[order]
psteep_s = psteep[order]
pnz_s = pnz[order]
pcomponent_s = pcomponent[order]
uniq, start_idx = np.unique(cell_sorted, return_index=True)
end_idx = np.append(start_idx[1:], len(cell_sorted))

levels_strict = [[None]] * (H * W)   # 每格有效层级列表 (碰撞带空)
levels_relaxed = [[None]] * (H * W)  # 放宽碰撞带的有效层级 (红框用)
cell_layers = [None] * (H * W)  # 候选层先保留，连续驾驶面搜索后再决定实体板是否删除
has_any = np.zeros(H * W, bool)
cell_points = np.zeros(H * W, np.int32)  # 每格粒子数(噪点清理用)
steep_z = [None] * (H * W)  # 每格竖直立面(|nz|<0.7)粒子的 z 列表: 台阶/坡判别用

for g in range(len(uniq)):
    s, e = start_idx[g], end_idx[g]
    z = pz_s[s:e]
    dv = pdriv_s[s:e]
    nz = pnz_s[s:e]
    down_mask = nz < -0.7
    down_z = z[down_mask]
    down_components = pcomponent_s[s:e][down_mask]
    cid = int(uniq[g])
    has_any[cid] = True
    cell_points[cid] = e - s
    steep_z[cid] = z[psteep_s[s:e]]
    dz = z[dv]
    if len(dz) == 0:
        continue
    z_order = np.argsort(dz)
    dzs = dz[z_order]
    nzs = nz[dv][z_order]
    components = pcomponent_s[s:e][dv][z_order]
    split = np.where(np.diff(dzs) > 0.10)[0]
    seg_start = 0
    layers = []
    for sp in np.append(split, len(dzs) - 1):
        L = dzs[seg_start:sp + 1].mean()
        zlo, zhi = dzs[seg_start], dzs[sp]
        near_horizontal = nzs[seg_start:sp + 1].mean() > 0.99
        component_ids = tuple(np.unique(components[seg_start:sp + 1]).tolist())
        seg_start = sp + 1
        # 实体板只作为候选标记：悬空底面并不能证明顶面一定是不可踩的墙顶，
        # 它还可能是从洞内连续驶上的高架通道地板。
        lower = dzs[dzs < L - 0.03]
        solid_top = False
        if near_horizontal and len(lower):
            base = lower[-1]
            if L - base <= BAND_HI:
                solid_top = ((down_z > base + 0.02) & (down_z < L - 0.03) &
                             (down_z > L - BAND_HI)).any()
        # 覆盖种子只接受单一实体层，且顶板属于该实体；多实体混合层不能互相证明净空。
        covered_clear = (len(component_ids) == 1 and
                         ((down_z > L + BAND_HI) & (down_z < L + 2.5) &
                          np.isin(down_components, component_ids)).any())
        # 碰撞带 = 本层自身以外的所有粒子(不分朝向), 范围 (L+0.03, L+BAND_HI)。
        # 缓坡顶面/台面本身不算障碍, 但"缓坡/台面下方的地面"会被顶面粒子封掉,
        # 洪泛因而只能走坡面而不能从坡底地面穿入(此前虚线墙的根因)。
        band = (z > L + 0.03) & (z < L + BAND_HI) & ((z < zlo - 1e-6) | (z > zhi + 1e-6))
        above = (z > L + BAND_HI) & (z < L + 2.5)
        layers.append((L, near_horizontal, solid_top, covered_clear, band.any(), above.any(), component_ids))
    cell_layers[cid] = layers

# 从净空足够的洞内近水平驾驶面出发，在同一STL实体的相邻格传播连续面证据。
# 实体约束防止共面但分离的墙板互相豁免；不使用光源坐标或区域作语义特判。
surface_connected = set()
for cid, layers in enumerate(cell_layers):
    if not layers:
        continue
    for li, layer in enumerate(layers):
        if layer[1] and layer[3] and not layer[4]:
            for component in layer[6]:
                surface_connected.add((cid, li, component))
surface_queue = sorted(surface_connected)
qpos = 0
while qpos < len(surface_queue):
    cid, li, component = surface_queue[qpos]
    qpos += 1
    L = cell_layers[cid][li][0]
    r, c = divmod(cid, W)
    for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        rr, cc = r + dr, c + dc
        if not (0 <= rr < H and 0 <= cc < W):
            continue
        nid = rr * W + cc
        neighbors = cell_layers[nid]
        if not neighbors:
            continue
        for nj, other in enumerate(neighbors):
            state = (nid, nj, component)
            if (other[1] and not other[4] and component in other[6]
                    and abs(other[0] - L) <= SURFACE_JOIN_MAX
                    and state not in surface_connected):
                surface_connected.add(state)
                surface_queue.append(state)

solid_top_count = 0
solid_top_restored = 0
for cid, layers in enumerate(cell_layers):
    if not layers:
        continue
    ls, lr = [], []
    for li, layer in enumerate(layers):
        L, _, solid_candidate, _, band, above, component_ids = layer
        solid_top = solid_candidate and not any(
            (cid, li, component) in surface_connected for component in component_ids)
        if solid_candidate and not solid_top:
            solid_top_restored += 1
        if solid_top:
            solid_top_count += 1
        if not solid_top and not band:
            ls.append(L)
        if not solid_top and not above:
            lr.append(L)
    if ls:
        levels_strict[cid] = ls
    if lr:
        levels_relaxed[cid] = lr
print('low solid slab tops restored through continuous covered surfaces:', solid_top_restored)
print('low solid slab tops rejected:', solid_top_count)
has_any = has_any.reshape(H, W)

# 红框掩码: 框内允许放宽层级参与洪泛
red_mask = np.zeros((H, W), bool)
for (x0, x1, y0, y1) in OVERRIDE_FREE:
    c0, c1 = int(x0 / RES), min(int(x1 / RES), W - 1)
    r0, r1 = int(y0 / RES), min(int(y1 / RES), H - 1)
    red_mask[r0:r1 + 1, c0:c1 + 1] = True
levels_used = [levels_relaxed[cid] if red_mask[cid // W, cid % W] and levels_relaxed[cid] != [None]
               else levels_strict[cid] for cid in range(H * W)]

# ---------- 3. 可达性洪泛 ----------
from collections import deque
spawn_c = int(round(SPAWN[0] / RES)) + int(round(SPAWN[1] / RES)) * W
reach = [None] * (H * W)  # 每格可达层级集合
init = levels_used[spawn_c]
if init and init != [None]:
    reach[spawn_c] = list(init)
    q = deque([spawn_c])
else:
    # 出生格无有效层级(采样空洞)时, 从最近的有效格播种, 层级用该格自己的。
    # 旧逻辑回退到底壳 -0.20: 与真实地板 0.048 差 0.248 > STEP_MAX, 洪泛第一步就卡死。
    seed = None
    for rad in range(1, 60):
        for dr in range(-rad, rad + 1):
            for dc in range(-rad, rad + 1):
                if max(abs(dr), abs(dc)) != rad:
                    continue
                rr = spawn_c // W + dr
                cc = spawn_c % W + dc
                if not (0 <= rr < H and 0 <= cc < W):
                    continue
                nl = levels_used[rr * W + cc]
                if nl and nl != [None]:
                    seed = rr * W + cc
                    break
            if seed is not None:
                break
        if seed is not None:
            break
    if seed is None:
        raise RuntimeError('spawn 附近 3m 内没有任何有效驾驶层级, 采样/几何有误')
    reach[seed] = list(levels_used[seed])
    print('spawn 格无有效层级, 改从 (%d,%d) 播种, levels=%s' % (seed // W, seed % W, levels_used[seed]))
    q = deque([seed])
in_q = np.zeros(H * W, bool)
in_q[q[0]] = True
while q:
    cid = q.popleft()
    in_q[cid] = False
    r, c = divmod(cid, W)
    src = reach[cid]
    for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        rr, cc = r + dr, c + dc
        if not (0 <= rr < H and 0 <= cc < W):
            continue
        nid = rr * W + cc
        nl = levels_used[nid]
        if not nl or nl == [None]:
            continue
        cur = reach[nid] or []
        def ramp_ok(s, L):
            # 台阶/坡判别: 跨层之间若存在竖直立面(|nz|<0.7)则是台阶, 禁止;
            # 连续斜面(坡)没有竖直立面, 放行。与高度差大小无关。
            if abs(L - s) > STEP_MAX:
                return False
            if abs(L - s) <= 0.02:
                return True
            lo, hi = min(s, L) + 0.02, max(s, L) - 0.02
            if hi <= lo:
                return True
            for zz in (steep_z[cid], steep_z[nid]):
                if zz is not None and ((zz > lo) & (zz < hi)).any():
                    return False
            return True
        add = [L for L in nl
               if any(ramp_ok(s, L) for s in src) and
               not any(abs(L - x) < 1e-6 for x in cur)]
        if add:
            reach[nid] = cur + add
            if not in_q[nid]:
                q.append(nid)
                in_q[nid] = True

passable = np.array([reach[cid] is not None and len(reach[cid]) > 0 for cid in range(H * W)]).reshape(H, W)
np.save('/tmp/dbg_levels_used.npy', np.array(levels_used, dtype=object), allow_pickle=True)
np.save('/tmp/dbg_reach.npy', np.array(reach, dtype=object), allow_pickle=True)

# ---------- 4. 覆盖层 (封) ----------
force_block = np.zeros((H, W), bool)
for (x0, x1, y0, y1) in OVERRIDE_BLOCK:
    c0, c1 = int(x0 / RES), min(int(x1 / RES), W - 1)
    r0, r1 = int(y0 / RES), min(int(y1 / RES), H - 1)
    force_block[r0:r1 + 1, c0:c1 + 1] = True
for (x0, x1, y0, y1) in OVERRIDE_BLOCK_FULL:
    c0, c1 = int(x0 / RES), min(int(x1 / RES), W - 1)
    r0, r1 = int(y0 / RES), min(int(y1 / RES), H - 1)
    force_block[r0:r1 + 1, c0:c1 + 1] = True
passable &= ~force_block

# ---------- 5. 输出 ----------
img = np.full((H, W), 254, dtype=np.uint8)
img[~passable & (has_any | force_block)] = 0

# 墙体闭运算(只补黑不删黑, 不丢粒子信息):
# 斜墙表面坡度有起伏, 局部较缓的格子会被判成可驾驶, 使连续的墙断成虚线。
# 用 3x3 闭运算(先膨胀后腐蚀)补上 1 格宽的缝, 让墙面连续;
# 洞口宽 ~16 格(0.8m), 不会被误合。
from scipy import ndimage
occ = img == 0
occ = ndimage.binary_closing(occ, structure=np.ones((3, 3)), iterations=1)

# 用户明确指定封死的无出口洞：按其实际朝下顶板三角面的XY投影封禁。
manual = np.zeros_like(occ)
center = (A + B + C) / 3.0
cx = center[:, 0] + MESH_DX
cy = center[:, 1] + MESH_DY
cz = center[:, 2] + MESH_DZ
dead_end = np.zeros(len(tri), dtype=bool)
for x0, x1, y0, y1 in MANUAL_DEAD_END_REGIONS:
    dead_end |= ((nz_signed < -0.85) & (cx > x0) & (cx < x1) &
                 (cy > y0) & (cy < y1) & (cz > 0.18) & (cz < 0.23))
mesh_offset = np.array([MESH_DX, MESH_DY, MESH_DZ])
for i in np.flatnonzero(dead_end):
    t = tri[i] + mesh_offset
    c0, c1 = max(0, int(t[:, 0].min() / RES) - 1), min(W - 1, int(t[:, 0].max() / RES) + 1)
    r0, r1 = max(0, int(t[:, 1].min() / RES) - 1), min(H - 1, int(t[:, 1].max() / RES) + 1)
    xx, yy = np.meshgrid((np.arange(c0, c1 + 1) + 0.5) * RES,
                         (np.arange(r0, r1 + 1) + 0.5) * RES)
    a, b, c = t
    v0, v1 = b[:2] - a[:2], c[:2] - a[:2]
    den = v0[0] * v1[1] - v1[0] * v0[1]
    if abs(den) < 1e-12:
        continue
    vx, vy = xx - a[0], yy - a[1]
    u = (vx * v1[1] - vy * v1[0]) / den
    v = (v0[0] * vy - v0[1] * vx) / den
    manual[r0:r1 + 1, c0:c1 + 1] |= (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
dead_end_cells = int(manual.sum())

def draw_manual_line(p0, p1):
    nstep = int(np.ceil(max(abs(p1[0] - p0[0]), abs(p1[1] - p0[1])) / (RES / 4))) + 1
    previous = None
    for x, y in zip(np.linspace(p0[0], p1[0], nstep), np.linspace(p0[1], p1[1], nstep)):
        c = int(round(x / RES - 0.5))
        r = int(round(y / RES - 0.5))
        if 0 <= r < H and 0 <= c < W:
            manual[r, c] = True
        if previous is not None:
            pr, pc = previous
            if r != pr and c != pc:
                manual[pr, c] = True
        previous = (r, c)

for p0, p1 in MANUAL_WALL_LINES:
    draw_manual_line(p0, p1)
print('manual dead-end seal:', dead_end_cells, 'cells; manual additions:',
      int((manual & ~occ).sum()), 'new black cells')
occ |= manual
manual_free = np.zeros_like(occ)
for x, y in MANUAL_FREE_CELLS:
    c = int(round(x / RES - 0.5))
    r = int(round(y / RES - 0.5))
    manual_free[r, c] = True
print('manual corridor-cell cleanup:', int((manual_free & occ).sum()), 'cells')
occ &= ~manual_free
img = np.where(occ, 0, 254).astype(np.uint8)

with open(OUT, 'wb') as f:
    f.write(f'P5\n{W} {H}\n255\n'.encode())
    f.write(img[::-1, :].tobytes())
print('written', OUT)
print('free:', int((img == 254).sum()), 'occupied:', int((img == 0).sum()),
      'cells with particles:', int(has_any.sum()))

# 洞穴语义层只标连续、已满足静态车辆中心净空的路线；不把点光源边缘或 PGM 黑格重开。
# 每条路线独立搜索，禁止假设人工修订后的 PGM 完全中心对称。
import heapq
import math

static_free = img >= 205
static_distance = ndimage.distance_transform_edt(static_free) * RES
allowed = static_distance >= TUNNEL_STATIC_CLEARANCE - 1e-9

def tunnel_route(start, goal):
    s = (int(start[1] / RES), int(start[0] / RES))
    g = (int(goal[1] / RES), int(goal[0] / RES))
    if not allowed[s] or not allowed[g]:
        raise RuntimeError(f'洞穴路线端点静态净空不足: {start} -> {goal}')
    queue = [(0.0, 0.0, s)]
    costs = {s: 0.0}
    parent = {}
    while queue:
        _, cost, u = heapq.heappop(queue)
        if cost != costs.get(u):
            continue
        if u == g:
            break
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (1, -1),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)):
            v = (u[0] + dr, u[1] + dc)
            if not (0 <= v[0] < H and 0 <= v[1] < W) or not allowed[v]:
                continue
            if dr and dc and (not allowed[u[0] + dr, u[1]] or
                              not allowed[u[0], u[1] + dc]):
                continue
            new_cost = cost + math.hypot(dr, dc) * RES
            if new_cost < costs.get(v, float('inf')):
                costs[v] = new_cost
                parent[v] = u
                heuristic = math.hypot(v[0] - g[0], v[1] - g[1]) * RES
                heapq.heappush(queue, (new_cost + heuristic, new_cost, v))
    if g not in costs:
        raise RuntimeError(f'洞穴路线在静态净空约束下不连通: {start} -> {goal}')
    path = []
    u = g
    while True:
        path.append(u)
        if u == s:
            break
        u = parent[u]
    print('tunnel route', start, '->', goal, 'length', round(costs[g], 3),
          'cells', len(path), 'min_clearance', min(static_distance[p] for p in path))
    return path

tunnel_mask = np.zeros((H, W), bool)
for start, goal in TUNNEL_ROUTE_ENDPOINTS:
    for r, c in tunnel_route(start, goal):
        tunnel_mask[r, c] = True
if np.any(tunnel_mask & occ):
    raise RuntimeError('洞穴路线试图重开 PGM 黑格')
if not tunnel_mask.any():
    raise RuntimeError('洞穴路线为空')

tunnel_img = np.where(tunnel_mask, 254, 0).astype(np.uint8)
tunnel_pgm = OUT.replace('.pgm', '_tunnel.pgm')
with open(tunnel_pgm, 'wb') as f:
    f.write(f'P5\n{W} {H}\n255\n'.encode())
    f.write(tunnel_img[::-1, :].tobytes())
tunnel_yaml = OUT.replace('.pgm', '_tunnel.yaml')
with open(tunnel_yaml, 'w', encoding='utf-8') as f:
    f.write('image: rmuc_2027_tunnel.pgm\nmode: trinary\nresolution: 0.05\n'
            'origin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
print('written', tunnel_pgm, 'and', tunnel_yaml, 'tunnel cells:', int(tunnel_mask.sum()))

# connectivity audit from spawn (22,6); img 数组 row 0 = y0 (写出时才翻转)
from collections import deque as dq
def bfs_report(img):
    Hh, Ww = img.shape
    free = img > 200
    sr, sc = int(round(SPAWN[1] / RES)), int(round(SPAWN[0] / RES))
    vis = np.zeros_like(free, bool)
    qq = dq([(sr, sc)]); vis[sr, sc] = True
    while qq:
        r, c = qq.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < Hh and 0 <= cc < Ww and free[rr, cc] and not vis[rr, cc]:
                vis[rr, cc] = True
                qq.append((rr, cc))
    print(f'BFS from spawn{SPAWN}: reached {vis.sum()}/{free.sum()} = {vis.sum()/free.sum():.1%}')
    for name, (gx, gy) in {'左翼(5,5)': (5.0, 5.0), '中央环(14,4)': (14.0, 4.0),
                           '门洞portal(9.3,3.9)': (9.3, 3.9), '门洞N(18.7,12.1)': (18.7, 12.1),
                           '隧道S(9.4,2.75)': (9.4, 2.75), '隧道N(18.6,13.25)': (18.6, 13.25),
                           '南门塔(10.9,4.0)': (10.9, 4.0), '东六角塔(25.6,8.0)': (25.6, 8.0),
                           '基地内室(0.5,1.4)': (0.5, 1.4)}.items():
        r, c = int(round(gy / RES)), int(round(gx / RES))
        print(f'  {name}: {"reachable" if vis[r, c] else "SEALED"} (cell={"free" if free[r, c] else "occ"})')
bfs_report(img)
