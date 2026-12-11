/**
 * Ray-casting against the real Three.js scene, shared by the virtual LiDAR and radar.
 *
 * The only inputs are scene geometry, a ray origin/direction and the ego visual root to exclude. No actor
 * position, velocity, ID or scenario configuration is read here. The nearest non-excluded hit is returned,
 * which gives geometric occlusion for free.
 */
import * as THREE from 'three';
import { MeshBVH, acceleratedRaycast } from 'three-mesh-bvh';

export interface RayHit { distance: number; point: THREE.Vector3; object: THREE.Object3D }
/** A geometry-derived broad-phase bound. It never becomes a reported measurement. */
export interface RaycastCandidate { root: THREE.Object3D; bounds: THREE.Sphere }

export function isExcludedFromSensors(object: THREE.Object3D): boolean {
  let o: THREE.Object3D | null = object;
  while (o) {
    if (o.userData?.excludeFromSensors === true) return true;
    o = o.parent;
  }
  return false;
}

let accelerationInstalled = false;
/**
 * Route Mesh raycasts through three-mesh-bvh. Meshes WITHOUT a bounds tree keep the stock three.js path,
 * so this is safe to install globally. Measured on the project GLBs (17k + 35k triangles, double-sided):
 * one 4096-ray LiDAR scan dropped from ~300 ms to ~10 ms with bit-identical points.
 */
export function installAcceleratedRaycast(): void {
  if (accelerationInstalled) return;
  accelerationInstalled = true;
  THREE.Mesh.prototype.raycast = acceleratedRaycast;
}

/** Build a BVH once per geometry (clones of one GLB share geometry, so this is paid once per asset). */
export function ensureBoundsTrees(root: THREE.Object3D): void {
  installAcceleratedRaycast();
  root.traverse((o) => {
    const mesh = o as THREE.Mesh;
    if (!mesh.isMesh || (mesh as THREE.SkinnedMesh).isSkinnedMesh || (mesh as THREE.InstancedMesh).isInstancedMesh) return;
    const g = mesh.geometry as THREE.BufferGeometry & { boundsTree?: MeshBVH };
    if (g.boundsTree || !g.attributes?.position) return;
    g.boundsTree = new MeshBVH(g);
  });
}

/**
 * Geometry-only broad phase shared by LiDAR and radar. Roots that are excluded (the ego) or hidden are
 * left out entirely, so rays never spend time on the ego's own triangles. Bounds are recomputed per scan
 * because vehicles move between scans.
 */
export function buildBroadPhase(
  roots: readonly THREE.Object3D[] | undefined,
  out: RaycastCandidate[],
  box: THREE.Box3,
): void {
  out.length = 0;
  for (const root of roots ?? []) {
    if (isExcludedFromSensors(root) || !isVisible(root)) continue;
    ensureBoundsTrees(root);
    box.setFromObject(root);
    if (!box.isEmpty()) out.push({ root, bounds: box.getBoundingSphere(new THREE.Sphere()) });
  }
}

function isVisible(object: THREE.Object3D): boolean {
  let o: THREE.Object3D | null = object;
  while (o) {
    if (!o.visible) return false;
    o = o.parent;
  }
  return true;
}

/**
 * Cast one ray. `origin` is a Three.js world position, `direction` a unit Three.js world direction.
 * Returns the nearest valid hit within [near, maxRange], or null for empty space / ego-only intersections.
 */
export function castRay(
  scene: THREE.Scene,
  origin: THREE.Vector3,
  direction: THREE.Vector3,
  maxRange: number,
  raycaster: THREE.Raycaster,
  near = 0.05,
  roots?: THREE.Object3D[],
  candidates?: readonly RaycastCandidate[],
): RayHit | null {
  if (!Number.isFinite(maxRange) || maxRange <= 0) throw new RangeError('Ray max range must be positive.');
  raycaster.set(origin, direction);
  raycaster.near = near;
  raycaster.far = maxRange;
  // The live scene supplies obstacle/vehicle roots. Tests and other callers keep
  // the original complete-scene behaviour by omitting roots.
  // A LiDAR scan can cast thousands of rays at detailed GLB meshes. Broad-phase
  // geometry bounds cheaply reject roots which cannot be hit, then the normal
  // Three.js triangle intersection supplies the exact, real hit.
  if (candidates) {
    // We only ever keep the nearest hit, so ask the BVH for just that (ignored by un-accelerated meshes).
    (raycaster as THREE.Raycaster & { firstHitOnly?: boolean }).firstHitOnly = true;
    let nearest: RayHit | null = null;
    for (const candidate of candidates) {
      if (isExcludedFromSensors(candidate.root) || !isVisible(candidate.root)) continue;
      if (!raycaster.ray.intersectsSphere(candidate.bounds)) continue;
      const hits = raycaster.intersectObject(candidate.root, true);
      for (const hit of hits) {
        if (hit.distance < near || hit.distance > maxRange) continue;
        if (!isVisible(hit.object) || isExcludedFromSensors(hit.object)) continue;
        if (!nearest || hit.distance < nearest.distance) nearest = { distance: hit.distance, point: hit.point.clone(), object: hit.object };
        break;
      }
    }
    return nearest;
  }
  const hits = raycaster.intersectObjects(roots ?? scene.children, true);
  for (const hit of hits) {
    if (hit.distance < near || hit.distance > maxRange) continue;
    if (!isVisible(hit.object)) continue;
    if (isExcludedFromSensors(hit.object)) continue;
    return { distance: hit.distance, point: hit.point.clone(), object: hit.object };
  }
  return null;
}

/** Mark an object and all its descendants as invisible to the virtual sensors (the ego vehicle). */
export function excludeFromSensors(root: THREE.Object3D): void {
  root.traverse((o) => { o.userData.excludeFromSensors = true; });
}

export function clearSensorExclusion(root: THREE.Object3D): void {
  root.traverse((o) => { delete o.userData.excludeFromSensors; });
}
