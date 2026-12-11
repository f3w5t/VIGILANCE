/**
 * Continuous road for AI Live Simulation. The legacy road is a fixed 650 m strip centred on x = 0, which the
 * ego outruns in ~10 s at highway speed. Here the strip is 900 m long and follows the ego in whole multiples of
 * ROAD_PERIOD_M (see roadAnchorX in engine/live.ts). Every marking is periodic with that period, so each
 * re-anchor moves the strip by an amount that is visually identical to not moving it: no pop or teleport.
 * Fog (far = 370 m) hides the strip ends. Colours and dimensions deliberately match the legacy makeRoad().
 * Pure three.js scene-graph code with no renderer, so it is unit-tested in Node.
 */
import * as THREE from 'three';
import { ROAD_HALF_LENGTH_M, ROAD_PERIOD_M, roadAnchorX, roadDashCenters } from '../engine/live.ts';

export interface LiveRoadSpec { roadWidth: number; lanes: number }
export interface LiveRoad {
  group: THREE.Group;
  /** Re-anchor to the ego's x. Returns the anchor (always a multiple of ROAD_PERIOD_M). */
  update(egoX: number): number;
  dispose(): void;
}
const SHOULDER_W = 1.25;
const LANE_DASH = { length: 3.2, period: 6 };       // 18 / 6 = 3 -> tiles the 18 m re-anchor step exactly
const CENTER_DASH = { length: 7, period: ROAD_PERIOD_M };

const std = (color: number, roughness: number, metalness = 0.05) => new THREE.MeshStandardMaterial({ color, roughness, metalness });

function box(parent: THREE.Object3D, size: [number, number, number], pos: [number, number, number], material: THREE.Material, cast = false) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(...size), material); m.position.set(...pos); m.castShadow = cast; m.receiveShadow = true; parent.add(m); return m;
}
function dashes(parent: THREE.Object3D, size: [number, number, number], y: number, z: number, period: number, material: THREE.Material) {
  const centers = roadDashCenters(ROAD_HALF_LENGTH_M, period, size[0]);
  const mesh = new THREE.InstancedMesh(new THREE.BoxGeometry(...size), material, centers.length);
  const m = new THREE.Matrix4(); centers.forEach((c, i) => mesh.setMatrixAt(i, m.makeTranslation(c, y, z)));
  mesh.instanceMatrix.needsUpdate = true; mesh.receiveShadow = true; mesh.frustumCulled = false; parent.add(mesh); return mesh;
}

export function buildLiveRoad(spec: LiveRoadSpec): LiveRoad {
  const group = new THREE.Group(); group.name = 'liveRoad';
  const len = ROAD_HALF_LENGTH_M * 2, rw = spec.roadWidth;
  const asphalt = std(0x29343b, 0.92), shoulder = std(0x667077, 0.85), rail = std(0x78848a, 0.45, 0.4);
  const edge = new THREE.MeshBasicMaterial({ color: 0xe8e9e2, transparent: true, opacity: 0.8 });
  const lane = new THREE.MeshBasicMaterial({ color: 0xd5d9d8, transparent: true, opacity: 0.74 });
  const center = std(0xc0c6c8, 0.8);
  const road = new THREE.Mesh(new THREE.PlaneGeometry(len, rw), asphalt); road.rotation.x = -Math.PI / 2; road.position.y = -0.11; road.receiveShadow = true; group.add(road);
  for (const side of [-1, 1]) {
    box(group, [len, 0.18, SHOULDER_W], [0, -0.08, side * (rw / 2 + SHOULDER_W / 2)], shoulder);
    box(group, [len, 0.34, 0.12], [0, 0.42, side * (rw / 2 + SHOULDER_W)], rail, true);
    box(group, [len, 0.012, 0.1], [0, 0.015, side * rw / 2], edge);
  }
  const laneW = rw / spec.lanes;
  for (let i = 1; i < spec.lanes; i++) dashes(group, [LANE_DASH.length, 0.012, 0.12], 0.01, -(-rw / 2 + i * laneW), LANE_DASH.period, lane);
  dashes(group, [CENTER_DASH.length, 0.018, 0.14], 0.012, 0, CENTER_DASH.period, center);
  const geometries = new Set<THREE.BufferGeometry>(), materials = new Set<THREE.Material>();
  group.traverse((o) => { if (o instanceof THREE.Mesh) { geometries.add(o.geometry); materials.add(o.material as THREE.Material); } });
  return {
    group,
    update(egoX: number) { const a = roadAnchorX(egoX); group.position.x = a; return a; },
    dispose() { group.clear(); geometries.forEach((g) => g.dispose()); materials.forEach((m) => m.dispose()); },
  };
}
