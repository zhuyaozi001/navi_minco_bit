// rmuc_2027 STL -> recast navmesh walkable surface dump
// ROS world coords (x,y,z up) -> recast coords (x, z, -y)  [rotation, preserves winding]
import { readFileSync, writeFileSync } from 'node:fs';
import { init, NavMeshQuery, getNavMeshPositionsAndIndices, floodFillPruneNavMesh } from '@recast-navigation/core';
import { generateTiledNavMesh, mergePositionsAndIndices } from '@recast-navigation/generators';

const STL = '/home/gwood/bit_ws_mnt/src/simulation/sentry_simulation/resource/models/rmuc_2027/meshes/rmuc_2027.stl';
const OFFSET = [9.876033782958984, 3.7196600437164307, -1.6174602031707764];
const OUT = process.argv[2] || '/tmp/recast_bgm/navmesh.json';

const buf = readFileSync(STL);
const triCount = buf.readUInt32LE(80);
console.log('triangles:', triCount);
const rawPos = new Float32Array(triCount * 9);
const rawIdx = new Uint32Array(triCount * 3);
for (let t = 0; t < triCount; t++) {
  const base = 84 + t * 50 + 12; // skip normal
  for (let v = 0; v < 3; v++) {
    const wx = buf.readFloatLE(base + v * 12) + OFFSET[0];
    const wy = buf.readFloatLE(base + v * 12 + 4) + OFFSET[1];
    const wz = buf.readFloatLE(base + v * 12 + 8) + OFFSET[2];
    const o = (t * 3 + v) * 3;
    rawPos[o] = wx;      // recast x = ros x
    rawPos[o + 1] = wz;  // recast y = ros z (up)
    rawPos[o + 2] = -wy; // recast z = -ros y
    rawIdx[t * 3 + v] = t * 3 + v;
  }
}
const [positions, indices] = mergePositionsAndIndices([{ positions: rawPos, indices: rawIdx }]);
console.log('welded verts:', positions.length / 3);

await init();

const config = {
  cs: 0.05,
  ch: 0.01,
  walkableSlopeAngle: 30,
  walkableHeight: 26,   // 0.26 m clearance (chassis top 0.24 + 2cm margin)
  walkableClimb: 9,     // 0.09 m max step (tolerate mesh phantom steps <0.09, pocket lip 0.11 still blocked)
  walkableRadius: 0,
  maxEdgeLen: 0,
  maxSimplificationError: 0.3,
  minRegionArea: 8,
  mergeRegionArea: 20,
  maxVertsPerPoly: 6,
  detailSampleDist: 6,
  detailSampleMaxError: 1,
  tileSize: 64,
};

console.time('generateTiledNavMesh');
const { success, navMesh } = generateTiledNavMesh(positions, indices, config);
console.timeEnd('generateTiledNavMesh');
if (!success) { console.error('navmesh generation failed'); process.exit(1); }

const query = new NavMeshQuery(navMesh);
// spawn (22, 6) in ros -> recast (22, ~0.3, -6)
const { nearestRef, nearestPoint } = query.findNearestPoly({ x: 22, y: 0.3, z: -6 }, { x: 2, y: 2, z: 2 });
console.log('start poly ref:', nearestRef, 'at', nearestPoint);
if (nearestRef) {
  floodFillPruneNavMesh(navMesh, [nearestRef]);
  console.log('flood-fill pruned from spawn');
}

// dump only enabled polys (pruning sets flags=0; getNavMeshPositionsAndIndices dumps all)
const outPos = [];
const outIdx = [];
let enabled = 0, disabled = 0;
for (let ti = 0; ti < navMesh.getMaxTiles(); ti++) {
  const tile = navMesh.getTile(ti);
  if (!tile || !tile.header()) continue;
  const header = tile.header();
  const base = navMesh.getPolyRefBase(tile);
  for (let pi = 0; pi < header.polyCount(); pi++) {
    const ref = base | pi;
    const flags = navMesh.getPolyFlags(ref).flags;
    const poly = tile.polys(pi);
    const nv = poly.vertCount();
    if (!flags) { disabled++; continue; }
    enabled++;
    const vbase = outPos.length / 3;
    for (let vi = 0; vi < nv; vi++) {
      const vi3 = poly.verts(vi) * 3;
      outPos.push(tile.verts(vi3), tile.verts(vi3 + 1), tile.verts(vi3 + 2));
    }
    for (let vi = 1; vi + 1 < nv; vi++) { // convex fan
      outIdx.push(vbase, vbase + vi, vbase + vi + 1);
    }
  }
}
console.log('enabled polys:', enabled, 'disabled:', disabled);
console.log('out verts:', outPos.length / 3, 'tris:', outIdx.length / 3);
writeFileSync(OUT, JSON.stringify({ positions: outPos, indices: outIdx }));
console.log('written', OUT);
