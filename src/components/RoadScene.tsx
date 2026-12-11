import { useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { GLTF, GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { Candidate, Obstacle, Scenario, SimulationResult, Vehicle, VehicleState, stateAtTime } from '../engine/physics';

export type CameraMode = 'follow' | 'overview' | 'top' | 'free';
interface Props {
  scenario: Scenario; result: SimulationResult; candidates: Candidate[]; time: number;
  cameraMode: CameraMode; onCameraModeChange: (mode: CameraMode) => void; showPredictions: boolean; onTogglePredictions: (visible:boolean)=>void; presentationMode: boolean;
}
export interface WheelAssembly { steeringPivot: THREE.Group; spinPivot: THREE.Group; debugRoot: THREE.Group; radius: number; front: boolean; initialAngle: number; }
export interface VehicleRig { root: THREE.Group; orientation: THREE.Group; model: THREE.Group; wheels: WheelAssembly[]; debugRoot: THREE.Group; modelBounds: THREE.Box3; length: number; width: number; }
export interface VehicleAssets { sports: GLTF; sedan: GLTF; }
interface SceneHandles {
  renderer: THREE.WebGLRenderer; scene: THREE.Scene; camera: THREE.PerspectiveCamera; controls: OrbitControls;
  roadRoot: THREE.Group; objectRoot: THREE.Group; pathRoot: THREE.Group; vehicleRigs: Map<string, VehicleRig>;
  hazardMaterials: Map<string, THREE.MeshStandardMaterial>; historyLine: THREE.Line | null;
  desiredPosition: THREE.Vector3; desiredTarget: THREE.Vector3;
  egoFocus: THREE.Vector3; freeAnchor: THREE.Vector3; egoHeading: number; cameraTransition: boolean;
}

export const toWorld = (x: number, y: number) => new THREE.Vector3(x, 0, -y);
export const mat = (color: number, roughness = 0.7, metalness = 0.05) => new THREE.MeshStandardMaterial({ color, roughness, metalness });
function addBox(parent: THREE.Object3D, dimensions: [number, number, number], position: [number, number, number], material: THREE.Material, cast = true) {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(...dimensions), material);
  mesh.position.set(...position); mesh.castShadow = cast; mesh.receiveShadow = true; parent.add(mesh); return mesh;
}
const CORNERS = ['fl', 'fr', 'rl', 'rr'] as const;
export type AssetKind = 'sports' | 'sedan';
export function improveAssetFinish(scene: THREE.Group, kind: AssetKind) {
  const prefix = kind === 'sports' ? 'sports-car' : '1980s-sedan';
  scene.traverse(object => {
    if (!(object instanceof THREE.Mesh)) return;
    object.castShadow = true; object.receiveShadow = true; object.frustumCulled = true;
    const materials = Array.isArray(object.material) ? object.material : [object.material];
    for (const material of materials) {
      // Keep original maps; only tune named body, glass, and rim materials.
      if (material.name === `${prefix}_body_pbr` && material instanceof THREE.MeshStandardMaterial) {
        material.metalness = 0.48; material.roughness = 0.38; material.envMapIntensity = 1.15;
      } else if (material.name === `${prefix}_window_glass_x` && material instanceof THREE.MeshStandardMaterial) {
        material.transparent = true; material.opacity = kind === 'sports' ? 0.72 : 0.78; material.depthWrite = false;
      } else if (material.name.includes(`${prefix}_rim_`) && material instanceof THREE.MeshStandardMaterial) {
        material.metalness = Math.max(material.metalness, 0.62); material.roughness = Math.min(material.roughness, 0.3);
      }
    }
  });
}
export function createAssetRig(vehicle: Vehicle, template: GLTF, kind: AssetKind): VehicleRig {
  const root = new THREE.Group(); root.name = `${vehicle.id}_simulationRoot`;
  const orientation = new THREE.Group(); orientation.name = `${vehicle.id}_assetOrientation`; orientation.rotation.y = Math.PI / 2; orientation.position.y = -0.11;
  root.add(orientation);
  const model = template.scene.clone(true); orientation.add(model); model.updateMatrixWorld(true);
  const wheels: WheelAssembly[] = [];
  const prefix = kind === 'sports' ? 'sports-car' : '1980s-sedan';
  for (const corner of CORNERS) {
    const node = model.getObjectByName(`${prefix}_wheel_${corner}`);
    if (!(node instanceof THREE.Group) || !node.parent) throw new Error(`Missing wheel group ${prefix}_wheel_${corner}`);
    const parent = node.parent;
    const bounds = new THREE.Box3().setFromObject(node); const size = bounds.getSize(new THREE.Vector3());
    // Supplied tire bounds are circular in source Y/Z; source X is the axle.
    const radius = Math.max(size.y, size.z) / 2;
    const steeringPivot = new THREE.Group(); steeringPivot.name = `${node.name}_steeringPivot`;
    steeringPivot.position.copy(node.position); steeringPivot.quaternion.copy(node.quaternion); steeringPivot.scale.copy(node.scale);
    parent.add(steeringPivot);
    const spinPivot = new THREE.Group(); spinPivot.name = `${node.name}_spinPivot`; steeringPivot.add(spinPivot);
    const wheelDebugRoot = new THREE.Group(); wheelDebugRoot.name = `${node.name}_pivotDebug`; wheelDebugRoot.visible = false; steeringPivot.add(wheelDebugRoot);
    // Move the original group intact. Its former local transform now lives on the steering pivot.
    node.position.set(0, 0, 0); node.quaternion.identity(); node.scale.set(1, 1, 1); node.updateMatrix(); spinPivot.add(node);
    wheels.push({ steeringPivot, spinPivot, debugRoot: wheelDebugRoot, radius, front: corner === 'fl' || corner === 'fr', initialAngle: 0 });
  }
  model.updateMatrixWorld(true); orientation.updateMatrixWorld(true);
  const modelBounds = new THREE.Box3().setFromObject(orientation);
  const debugRoot = new THREE.Group(); debugRoot.name = `${vehicle.id}_physicsDebug`; root.add(debugRoot);
  return { root, orientation, model, wheels, debugRoot, modelBounds, length: vehicle.length, width: vehicle.width };
}
export function disposeGltf(gltf: GLTF) {
  const geometries = new Set<THREE.BufferGeometry>(), materials = new Set<THREE.Material>(), textures = new Set<THREE.Texture>();
  gltf.scene.traverse(object => {
    if (!(object instanceof THREE.Mesh)) return;
    geometries.add(object.geometry);
    for (const material of Array.isArray(object.material) ? object.material : [object.material]) {
      materials.add(material);
      for (const value of Object.values(material)) if (value instanceof THREE.Texture) textures.add(value);
    }
  });
  geometries.forEach(geometry => geometry.dispose()); materials.forEach(material => material.dispose()); textures.forEach(texture => texture.dispose());
}
export function clearObjectInstances(parent: THREE.Group, rigs: Map<string, VehicleRig>) {
  const assetRoots = new Set([...rigs.values()].map(rig => rig.root));
  for (const rig of rigs.values()) { disposeGroup(rig.debugRoot); for (const wheel of rig.wheels) disposeGroup(wheel.debugRoot); }
  for (const child of [...parent.children]) if (!assetRoots.has(child as THREE.Group) && child instanceof THREE.Group) disposeGroup(child);
  parent.clear(); rigs.clear();
}
export function validateAssetNodes(gltf: GLTF, kind: AssetKind) {
  const prefix = kind === 'sports' ? 'sports-car' : '1980s-sedan';
  const required = [prefix, `${prefix}_body`, `${prefix}_windows`, ...CORNERS.map(corner => `${prefix}_wheel_${corner}`)];
  const missing = required.filter(name => !gltf.scene.getObjectByName(name));
  if (missing.length) throw new Error(`${prefix} GLB is missing expected nodes: ${missing.join(', ')}`);
  for (const corner of CORNERS) if (!(gltf.scene.getObjectByName(`${prefix}_wheel_${corner}`) instanceof THREE.Group)) throw new Error(`${prefix}_wheel_${corner} must be a wheel group.`);
}
export function isVehicleObstacle(obstacle: Obstacle) { return obstacle.length >= 3.8 && obstacle.width >= 1.4; }
export function stationaryVehicle(obstacle: Obstacle): Vehicle {
  return { id: obstacle.id, x: obstacle.x, y: obstacle.y, speed: 0, heading: 0, length: obstacle.length, width: obstacle.width, massKg: 1500 };
}
function addWireBox(parent: THREE.Group, bounds: THREE.Box3, color: number) {
  const size = bounds.getSize(new THREE.Vector3()), center = bounds.getCenter(new THREE.Vector3());
  const line = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(size.x, size.y, size.z)), new THREE.LineBasicMaterial({ color }));
  line.position.copy(center); line.name = 'debug-asset-bounds'; parent.add(line);
}
function buildRigDebug(rig: VehicleRig) {
  disposeGroup(rig.debugRoot);
  addWireBox(rig.debugRoot, rig.modelBounds, 0x64d5cc);
  const footprint = new THREE.EdgesGeometry(new THREE.BoxGeometry(rig.length, 0.025, rig.width));
  const footprintLines = new THREE.LineSegments(footprint, new THREE.LineBasicMaterial({ color: 0xffd36e }));
  footprintLines.position.y = 0.07; footprintLines.name = 'debug-physics-footprint'; rig.debugRoot.add(footprintLines);
  const origin = new THREE.Mesh(new THREE.SphereGeometry(0.11, 12, 8), new THREE.MeshBasicMaterial({ color: 0xf4f5e8 }));
  origin.position.y = 0.09; origin.name = 'debug-model-origin'; rig.debugRoot.add(origin);
  for (const wheel of rig.wheels) {
    disposeGroup(wheel.debugRoot); wheel.debugRoot.visible = true;
    const steeringGeometry = new THREE.SphereGeometry(0.105, 10, 8), spinGeometry = new THREE.SphereGeometry(0.065, 10, 8);
    const steeringMaterial = new THREE.MeshBasicMaterial({ color: 0x4aaaff, wireframe: true });
    const spinMaterial = new THREE.MeshBasicMaterial({ color: 0xff9d45, wireframe: true });
    const steeringMarker = new THREE.Mesh(steeringGeometry, steeringMaterial); steeringMarker.name = 'debug-steering-pivot'; wheel.debugRoot.add(steeringMarker);
    const spinMarker = new THREE.Mesh(spinGeometry, spinMaterial); spinMarker.name = 'debug-spin-pivot'; wheel.debugRoot.add(spinMarker);
    const axle = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(-0.48, 0, 0), new THREE.Vector3(0.48, 0, 0)]), new THREE.LineBasicMaterial({ color: 0xff8d52 }));
    axle.name = 'debug-wheel-axle'; wheel.debugRoot.add(axle);
  }
  const forward = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0.12, 0), 1.5, 0x55edab, 0.3, 0.18);
  forward.name = 'debug-forward-axis'; rig.debugRoot.add(forward);
}
function addLine(parent: THREE.Object3D, points: THREE.Vector3[], material: THREE.Material, dashed = false) {
  const geometry = new THREE.BufferGeometry().setFromPoints(points);
  const line = dashed ? new THREE.Line(geometry, material as THREE.LineDashedMaterial) : new THREE.Line(geometry, material as THREE.LineBasicMaterial);
  if (dashed) line.computeLineDistances(); parent.add(line); return line;
}
function makeRoad(parent: THREE.Group, scenario: Scenario) {
  const asphalt = mat(0x29343b, 0.92), shoulder = mat(0x667077, 0.85), lineMat = new THREE.LineDashedMaterial({ color: 0xd5d9d8, dashSize: 3.2, gapSize: 2.1, transparent: true, opacity: 0.74 });
  const edgeMat = new THREE.LineBasicMaterial({ color: 0xe8e9e2, transparent: true, opacity: 0.8 });
  const road = new THREE.Mesh(new THREE.PlaneGeometry(650, scenario.roadWidth), asphalt); road.rotation.x = -Math.PI / 2; road.position.y = -0.11; road.receiveShadow = true; parent.add(road);
  const shoulderWidth = 1.25;
  for (const side of [-1, 1]) {
    const z = side * (scenario.roadWidth / 2 + shoulderWidth / 2);
    addBox(parent, [650, 0.18, shoulderWidth], [0, -0.08, z], shoulder);
    // Low, repeating guard rails sit outside the pavement and stay uncluttered.
    addBox(parent, [650, 0.34, 0.12], [0, 0.42, side * (scenario.roadWidth / 2 + shoulderWidth)], mat(0x78848a, 0.45, 0.4));
    addLine(parent, [new THREE.Vector3(-325, 0.015, side * scenario.roadWidth / 2), new THREE.Vector3(325, 0.015, side * scenario.roadWidth / 2)], edgeMat);
  }
  const laneWidth = scenario.roadWidth / scenario.lanes;
  for (let lane = 1; lane < scenario.lanes; lane++) {
    const physicalY = -scenario.roadWidth / 2 + lane * laneWidth;
    addLine(parent, [new THREE.Vector3(-325, 0.01, -physicalY), new THREE.Vector3(325, 0.01, -physicalY)], lineMat, true);
  }
  const dash = mat(0xc0c6c8, 0.8);
  for (let x = -320; x < 325; x += 18) addBox(parent, [7, 0.018, 0.14], [x, 0.012, 0], dash, false);
}
export function addObstacle(parent: THREE.Group, hazard: Scenario['obstacles'][number], highlight: boolean) {
  const root = new THREE.Group(); root.name = hazard.id;
  const bodyMat = mat(highlight ? 0xff4e5d : 0xe5a64d, 0.66, 0.05); bodyMat.emissive.setHex(highlight ? 0x60121a : 0x3a2408); bodyMat.emissiveIntensity = 0.15;
  addBox(root, [hazard.length, 0.9, hazard.width], [0, 0.48, 0], bodyMat);
  const stripe = mat(0xf0d285, 0.72, 0.02);
  addBox(root, [hazard.length * 0.9, 0.12, hazard.width * 1.012], [0, 0.56, 0], stripe, false);
  const beacon = new THREE.Mesh(new THREE.CylinderGeometry(0.1, 0.1, 0.22, 12), mat(0xeef4e5, 0.3)); beacon.position.set(0, 1.04, 0); root.add(beacon);
  root.position.copy(toWorld(hazard.x, hazard.y)); parent.add(root);
  return bodyMat;
}
export function disposeGroup(group: THREE.Group) {
  const geometries = new Set<THREE.BufferGeometry>(), materials = new Set<THREE.Material>();
  group.traverse(object => {
    if (object instanceof THREE.Mesh || object instanceof THREE.Line) {
      geometries.add(object.geometry);
      const list = Array.isArray(object.material) ? object.material : [object.material]; list.forEach(material => materials.add(material));
    }
  });
  group.clear(); geometries.forEach(g => g.dispose()); materials.forEach(m => m.dispose());
}
function worldState(vehicle: Scenario['ego'], t: number): VehicleState {
  const speed = vehicle.speed;
  return { ...vehicle, x: vehicle.x + speed * Math.cos(vehicle.heading) * t, y: vehicle.y + speed * Math.sin(vehicle.heading) * t, acceleration: 0, lateralAcceleration: 0, distanceTravelled: speed * t };
}

export default function RoadScene({ scenario, result, candidates, time, cameraMode, onCameraModeChange, showPredictions, onTogglePredictions, presentationMode }: Props) {
  const hostRef = useRef<HTMLDivElement>(null); const handlesRef = useRef<SceneHandles | null>(null);
  const cameraModeRef = useRef(cameraMode); cameraModeRef.current = cameraMode;
  const cameraHintTimer = useRef<number | null>(null);
  const [renderError, setRenderError] = useState('');
  const [zoomLevel, setZoomLevel] = useState(1);
  const [showCameraHint, setShowCameraHint] = useState(true);
  const [debugEnabled, setDebugEnabled] = useState(false);
  const [assets, setAssets] = useState<VehicleAssets | null>(null);
  const [assetError, setAssetError] = useState('');

  useEffect(() => {
    let active = true; let loaded: VehicleAssets | null = null;
    const loader = new GLTFLoader();
    const modelBase = import.meta.env.BASE_URL;
    const pending = [loader.loadAsync(`${modelBase}models/sports-car.glb`), loader.loadAsync(`${modelBase}models/1980s-sedan.glb`)] as const;
    void Promise.allSettled(pending).then(results => {
      const sports = results[0].status === 'fulfilled' ? results[0].value : null;
      const sedan = results[1].status === 'fulfilled' ? results[1].value : null;
      if (!sports || !sedan) {
        if (sports) disposeGltf(sports); if (sedan) disposeGltf(sedan);
        const failure = results.find(result => result.status === 'rejected');
        if (active) setAssetError(failure?.status === 'rejected' ? String(failure.reason) : 'One or more local vehicle models could not be loaded.');
        return;
      }
      if (!active) { disposeGltf(sports); disposeGltf(sedan); return; }
      try {
        validateAssetNodes(sports, 'sports'); validateAssetNodes(sedan, 'sedan');
        improveAssetFinish(sports.scene, 'sports'); improveAssetFinish(sedan.scene, 'sedan');
        loaded = { sports, sedan }; setAssets(loaded);
      } catch (error) {
        disposeGltf(sports); disposeGltf(sedan); setAssetError(error instanceof Error ? error.message : 'The local vehicle models have an unexpected structure.');
      }
    });
    return () => { active = false; if (loaded) { disposeGltf(loaded.sports); disposeGltf(loaded.sedan); } };
  }, []);

  useEffect(() => { if (presentationMode && debugEnabled) setDebugEnabled(false); }, [presentationMode, debugEnabled]);

  useEffect(() => {
    if (cameraHintTimer.current !== null) window.clearTimeout(cameraHintTimer.current);
    if (cameraMode !== 'free') { setShowCameraHint(false); return; }
    setShowCameraHint(true);
    cameraHintTimer.current = window.setTimeout(() => setShowCameraHint(false), 7000);
    return () => { if (cameraHintTimer.current !== null) window.clearTimeout(cameraHintTimer.current); };
  }, [cameraMode]);

  useEffect(() => {
    const host = hostRef.current; if (!host) return;
    let h: SceneHandles | null = null;
    try {
      const scene = new THREE.Scene(); scene.background = new THREE.Color(0x9dacb5); scene.fog = new THREE.Fog(0x9dacb5, 125, 370);
      const camera = new THREE.PerspectiveCamera(43, Math.max(1, host.clientWidth) / Math.max(1, host.clientHeight), 0.1, 900);
      camera.position.set(-13, 8.5, 15); camera.lookAt(12, 0, 0);
      const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: 'high-performance' });
      const mobileViewport = window.matchMedia('(max-width: 700px), (pointer: coarse)');
      const desiredPixelRatio = () => Math.min(window.devicePixelRatio || 1, mobileViewport.matches ? 1.5 : 1.6);
      renderer.setPixelRatio(desiredPixelRatio()); renderer.setSize(host.clientWidth, host.clientHeight);
      renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
      renderer.outputColorSpace = THREE.SRGBColorSpace; renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.05;
      host.appendChild(renderer.domElement);

      const hemi = new THREE.HemisphereLight(0xe9f3f5, 0x2c3539, 2.0); scene.add(hemi);
      const sun = new THREE.DirectionalLight(0xfff5e6, 3.0); sun.position.set(-22, 34, 18); sun.castShadow = true;
      const shadowResolution = mobileViewport.matches ? 768 : 1536;
      sun.shadow.mapSize.set(shadowResolution, shadowResolution); sun.shadow.camera.left = -85; sun.shadow.camera.right = 85; sun.shadow.camera.top = 60; sun.shadow.camera.bottom = -60;
      sun.shadow.bias = -0.0002; sun.shadow.normalBias = 0.025; scene.add(sun);
      const ground = new THREE.Mesh(new THREE.PlaneGeometry(1200, 1200), mat(0x52615f, 0.98)); ground.rotation.x = -Math.PI / 2; ground.position.y = -0.25; ground.receiveShadow = true; scene.add(ground);
      const roadRoot = new THREE.Group(); scene.add(roadRoot); const objectRoot = new THREE.Group(); scene.add(objectRoot); const pathRoot = new THREE.Group(); scene.add(pathRoot);
      const controls = new OrbitControls(camera, renderer.domElement);
      controls.enabled = true; controls.enableRotate = true; controls.enablePan = true; controls.enableZoom = true;
      controls.enableDamping = true; controls.dampingFactor = 0.075; controls.rotateSpeed = 0.7; controls.zoomSpeed = 0.9; controls.panSpeed = 0.8;
      controls.screenSpacePanning = true; controls.minDistance = 5; controls.maxDistance = 115;
      controls.minPolarAngle = 0.08; controls.maxPolarAngle = Math.PI / 2 - 0.035;
      controls.mouseButtons = { LEFT: THREE.MOUSE.ROTATE, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.PAN };
      controls.touches = { ONE: THREE.TOUCH.ROTATE, TWO: THREE.TOUCH.DOLLY_PAN };
      controls.target.set(10, 0, 0); controls.update();
      const activateFreeCamera = () => {
        if (cameraModeRef.current !== 'free') {
          const focus = h?.egoFocus ?? new THREE.Vector3(0, 0.55, 0);
          const shift = focus.clone().sub(controls.target);
          camera.position.add(shift); controls.target.copy(focus);
          if (h) { h.egoFocus.copy(focus); h.freeAnchor.copy(focus); h.desiredTarget.copy(focus); h.desiredPosition.copy(camera.position); h.cameraTransition = false; }
          controls.minDistance = 5.5; controls.maxDistance = 45;
          cameraModeRef.current = 'free'; onCameraModeChange('free');
        }
      };
      controls.addEventListener('start', activateFreeCamera);
      const keepAboveRoad = () => {
        if (controls.target.y < 0.25) {
          const lift = 0.25 - controls.target.y;
          controls.target.y += lift; camera.position.y += lift;
        }
      };
      controls.addEventListener('change', keepAboveRoad);
      const resizeObserver = new ResizeObserver(() => { if (!h) return; const width = Math.max(1, host.clientWidth), height = Math.max(1, host.clientHeight); h.camera.aspect = width / height; h.camera.updateProjectionMatrix(); if (Math.abs(h.renderer.getPixelRatio() - desiredPixelRatio()) > 0.01) h.renderer.setPixelRatio(desiredPixelRatio()); h.renderer.setSize(width, height); });
      resizeObserver.observe(host);
      const onContextLost = (event: Event) => { event.preventDefault(); setRenderError('The 3D graphics context was interrupted. Reload the page to restore the simulator.'); };
      renderer.domElement.addEventListener('webglcontextlost', onContextLost);
      h = { renderer, scene, camera, controls, roadRoot, objectRoot, pathRoot, vehicleRigs: new Map(), hazardMaterials: new Map(), historyLine: null, desiredPosition: new THREE.Vector3(-13, 8.5, 15), desiredTarget: new THREE.Vector3(12, 0, 0), egoFocus: new THREE.Vector3(), freeAnchor: new THREE.Vector3(), egoHeading: 0, cameraTransition: false };
      handlesRef.current = h; setRenderError('');
      renderer.setAnimationLoop(() => {
        const handles = handlesRef.current; if (!handles) return;
        if (document.visibilityState === 'hidden') return;
        if (cameraModeRef.current !== 'free' || handles.cameraTransition) {
          handles.camera.position.lerp(handles.desiredPosition, 0.075); handles.controls.target.lerp(handles.desiredTarget, 0.075);
          if (handles.cameraTransition && handles.camera.position.distanceToSquared(handles.desiredPosition) < 0.02 && handles.controls.target.distanceToSquared(handles.desiredTarget) < 0.02) handles.cameraTransition = false;
        }
        handles.controls.update();
        if (cameraModeRef.current === 'free') {
          // Keep the camera outside the ego model's approximate bounding sphere, even after panning.
          const fromCar = handles.camera.position.clone().sub(handles.egoFocus);
          const minCarDistance = 3.15;
          if (fromCar.lengthSq() < minCarDistance * minCarDistance) {
            if (fromCar.lengthSq() < 1e-6) fromCar.set(-1, 0.7, 1);
            handles.camera.position.copy(handles.egoFocus).add(fromCar.normalize().multiplyScalar(minCarDistance));
          }
        }
        handles.renderer.render(handles.scene, handles.camera);
      });
      return () => {
        resizeObserver.disconnect(); renderer.domElement.removeEventListener('webglcontextlost', onContextLost);
        renderer.setAnimationLoop(null); controls.removeEventListener('start', activateFreeCamera); controls.removeEventListener('change', keepAboveRoad); controls.dispose();
        disposeGroup(roadRoot);
        if (handlesRef.current) clearObjectInstances(objectRoot, handlesRef.current.vehicleRigs); else objectRoot.clear();
        disposeGroup(pathRoot);
        ground.geometry.dispose(); (ground.material as THREE.Material).dispose();
        renderer.dispose(); renderer.domElement.remove(); handlesRef.current = null;
      };
    } catch (error) {
      setRenderError(error instanceof Error ? `3D rendering could not start: ${error.message}` : '3D rendering could not start. WebGL may be unavailable.');
      return () => { if (h) h.renderer.dispose(); };
    }
  }, []);

  // World-scale contract: one engine meter is one Three.js world unit. Physics Y maps to -Z,
  // so positive lateral displacement appears above the road in the default camera view.
  useEffect(() => {
    const h = handlesRef.current; if (!h) return;
    disposeGroup(h.roadRoot); makeRoad(h.roadRoot, scenario);
    clearObjectInstances(h.objectRoot, h.vehicleRigs); h.hazardMaterials.clear();
    if (assets) {
      const egoRig = createAssetRig(scenario.ego, assets.sports, 'sports'); h.objectRoot.add(egoRig.root); h.vehicleRigs.set(scenario.ego.id, egoRig);
      for (const traffic of scenario.vehicles) { const rig = createAssetRig(traffic, assets.sedan, 'sedan'); h.objectRoot.add(rig.root); h.vehicleRigs.set(traffic.id, rig); }
    }
    for (const obstacle of scenario.obstacles) {
      if (assets && isVehicleObstacle(obstacle)) {
        const rig = createAssetRig(stationaryVehicle(obstacle), assets.sedan, 'sedan'); h.objectRoot.add(rig.root); h.vehicleRigs.set(obstacle.id, rig);
      } else if (!isVehicleObstacle(obstacle)) h.hazardMaterials.set(obstacle.id, addObstacle(h.objectRoot, obstacle, result.collision && result.collisionWith === obstacle.id));
    }
  }, [scenario, assets]);

  useEffect(() => {
    const h = handlesRef.current; if (!h) return;
    const visible = debugEnabled && !presentationMode;
    for (const rig of h.vehicleRigs.values()) {
      rig.debugRoot.visible = visible;
      if (visible) buildRigDebug(rig);
      else { disposeGroup(rig.debugRoot); for (const wheel of rig.wheels) { wheel.debugRoot.visible = false; disposeGroup(wheel.debugRoot); } }
    }
  }, [scenario, assets, debugEnabled, presentationMode]);

  useEffect(() => {
    const h = handlesRef.current; if (!h) return;
    disposeGroup(h.pathRoot); h.historyLine = null;
    if (showPredictions) {
      const lineSafe = new THREE.LineBasicMaterial({ color: 0x59cba4, transparent: true, opacity: 0.56 });
      const lineUnsafe = new THREE.LineBasicMaterial({ color: 0xe75962, transparent: true, opacity: 0.58 });
      const mainLine = new THREE.LineDashedMaterial({ color: result.collision ? 0xe95661 : 0x0b9eb6, dashSize: 1.15, gapSize: 0.42, transparent: true, opacity: 0.95 });
      const alternatives = candidates.filter(c => c.strategy !== result.strategy);
      const safeAlternative = alternatives.filter(c => c.safe).sort((a,b) => a.cost-b.cost)[0];
      const unsafeAlternative = alternatives.find(c => !c.safe);
      for (const candidate of [safeAlternative, unsafeAlternative]) if (candidate) {
        const points = candidate.result.samples.filter((_, i) => i % Math.max(1, Math.floor(candidate.result.samples.length / 150)) === 0).map(s => new THREE.Vector3(s.ego.x, 0.13, -s.ego.y));
        if (points.length > 1) addLine(h.pathRoot, points, candidate.safe ? lineSafe : lineUnsafe);
      }
      const predicted = result.samples.filter((_, i) => i % Math.max(1, Math.floor(result.samples.length / 180)) === 0).map(s => new THREE.Vector3(s.ego.x, 0.19, -s.ego.y));
      if (predicted.length > 1) addLine(h.pathRoot, predicted, mainLine, true);
      const historyMat = new THREE.LineBasicMaterial({ color: 0x157f90, transparent: true, opacity: 0.86 });
      const historyPoints = result.samples.map(s => new THREE.Vector3(s.ego.x, 0.22, -s.ego.y));
      if (historyPoints.length > 1) h.historyLine = addLine(h.pathRoot, historyPoints, historyMat);
      if (result.collision) {
        const impact = result.samples.at(-1)!.ego; const marker = new THREE.Mesh(new THREE.TorusGeometry(1.25, 0.09, 8, 36), new THREE.MeshBasicMaterial({ color: 0xf04d57 }));
        marker.rotation.x = Math.PI / 2; marker.position.set(impact.x, 0.24, -impact.y); h.pathRoot.add(marker);
        const crossMat = new THREE.LineBasicMaterial({ color: 0xe9515b });
        addLine(h.pathRoot, [new THREE.Vector3(impact.x - 0.65, 0.28, -impact.y), new THREE.Vector3(impact.x + 0.65, 0.28, -impact.y)], crossMat);
      }
    }
    const stopX = scenario.ego.x + result.stoppingDistance;
    if (Number.isFinite(stopX)) {
      const stopMat = new THREE.LineDashedMaterial({ color: result.status === 'safe' ? 0x46bd8e : 0xe26360, dashSize: 0.55, gapSize: 0.35, transparent: true, opacity: 0.78 });
      addLine(h.pathRoot, [new THREE.Vector3(stopX, 0.12, scenario.roadWidth / 2), new THREE.Vector3(stopX, 0.12, -scenario.roadWidth / 2)], stopMat, true);
    }
    return () => { if (h.pathRoot) { /* Lines are disposed when their group is rebuilt. */ } };
  }, [result, candidates, scenario, showPredictions]);

  useEffect(() => {
    const h = handlesRef.current; if (!h) return;
    const egoState = stateAtTime(result, time); const egoRig = h.vehicleRigs.get(scenario.ego.id);
    const egoFocus = new THREE.Vector3(egoState.x, 0.55, -egoState.y);
    if (cameraMode === 'free') {
      const movement = egoFocus.clone().sub(h.freeAnchor);
      if (movement.lengthSq() > 0) {
        h.camera.position.add(movement); h.controls.target.add(movement);
        h.desiredPosition.add(movement); h.desiredTarget.add(movement);
      }
    }
    h.egoFocus.copy(egoFocus); h.freeAnchor.copy(egoFocus); h.egoHeading = egoState.heading;
    const updateRig = (rig: VehicleRig | undefined, state: VehicleState) => {
      if (!rig) return; rig.root.position.set(state.x, 0, -state.y); rig.root.rotation.y = state.heading;
      const speedSquared = state.speed * state.speed;
      const steerAngle = speedSquared > 1e-6 ? Math.atan(state.lateralAcceleration * scenario.wheelbase / speedSquared) : 0;
      rig.wheels.forEach(wheel => {
        wheel.steeringPivot.rotation.y = wheel.front ? steerAngle : 0;
        const wheelAngle = wheel.initialAngle - state.distanceTravelled / wheel.radius;
        // GLB forward is +Z and axle is +X: right-hand rolling about +X applies the inverse phase.
        wheel.spinPivot.rotation.x = -wheelAngle;
      });
    };
    updateRig(egoRig, egoState);
    for (const traffic of scenario.vehicles) updateRig(h.vehicleRigs.get(traffic.id), worldState(traffic, time));
    for (const [id, material] of h.hazardMaterials) { material.color.setHex(result.collision && result.collisionWith === id ? 0xff3549 : 0xe5a64d); material.emissive.setHex(result.collision && result.collisionWith === id ? 0x78101a : 0x3a2408); }
    if (h.historyLine) {
      let low = 0, high = result.samples.length;
      while (low < high) { const mid = (low + high) >>> 1; if (result.samples[mid]!.t <= time) low = mid + 1; else high = mid; }
      h.historyLine.geometry.setDrawRange(0, Math.max(2, low));
    }
    if (cameraMode !== 'free') {
      const target = toWorld(egoState.x + 7, egoState.y); h.desiredTarget.copy(target);
      if (cameraMode === 'top') h.desiredPosition.set(egoState.x + 8 * zoomLevel, 58 * zoomLevel, -egoState.y);
      else if (cameraMode === 'overview') h.desiredPosition.set(egoState.x - 18 * zoomLevel, 27 * zoomLevel, -egoState.y + 32 * zoomLevel);
      else h.desiredPosition.set(egoState.x - 14 * zoomLevel, 8.7 * zoomLevel, -egoState.y + 13 * zoomLevel);
    }
  }, [scenario, result, time, cameraMode, zoomLevel]);

  const selectCameraMode = (mode: CameraMode) => {
    const h = handlesRef.current;
    if (mode === 'free' && cameraModeRef.current !== 'free' && h) {
      const focus = h.egoFocus.clone();
      // A car-relative rear three-quarter view, rotated with the vehicle's actual heading.
      const offset = new THREE.Vector3(-7, 4.8, 7).applyAxisAngle(new THREE.Vector3(0, 1, 0), h.egoHeading);
      h.desiredTarget.copy(focus); h.desiredPosition.copy(focus).add(offset); h.cameraTransition = true;
      h.freeAnchor.copy(focus); h.controls.minDistance = 5.5; h.controls.maxDistance = 45;
    } else if (mode !== 'free' && h) {
      h.cameraTransition = false; h.controls.minDistance = 5; h.controls.maxDistance = 115;
    }
    cameraModeRef.current = mode; onCameraModeChange(mode);
  };

  const zoom = (inward: boolean) => {
    const h = handlesRef.current; if (!h) return;
    if (cameraMode !== 'free') { setZoomLevel(value => THREE.MathUtils.clamp(value * (inward ? 0.86 : 1.16), 0.55, 1.8)); return; }
    const offset = h.camera.position.clone().sub(h.controls.target);
    const distance = THREE.MathUtils.clamp(offset.length() * (inward ? 0.82 : 1.22), h.controls.minDistance, h.controls.maxDistance);
    h.camera.position.copy(h.controls.target).add(offset.normalize().multiplyScalar(distance)); h.controls.update();
  };
  return <div className="three-stage" ref={hostRef}>
    {renderError && <div className="webgl-error"><b>3D view unavailable</b><span>{renderError}</span><small>Try a browser with WebGL enabled. Physics calculations remain available in the analysis panels.</small></div>}
    {!renderError && !assets && !assetError && <div className="asset-notice" role="status">Loading local sports-car and sedan models...</div>}
    {!renderError && assetError && <div className="asset-notice asset-error" role="alert"><b>Vehicle models unavailable</b><span>{assetError}</span><small>Physics remains active; the 3D vehicle assets could not be loaded.</small></div>}
    {!renderError && <div className="camera-tools" aria-label="3D camera controls">
      {(['follow','overview','top','free'] as CameraMode[]).map(mode=><button key={mode} className={cameraMode===mode?'active':''} onClick={()=>selectCameraMode(mode)}>{mode==='top'?'Top-down':mode==='follow'?'Follow':mode==='overview'?'Overview':'Free camera'}</button>)}
      <span className="camera-separator"/><button onClick={()=>{selectCameraMode('follow');setZoomLevel(1);}} aria-label="Reset camera">Reset camera</button><button onClick={()=>zoom(true)} aria-label="Zoom in">+</button><button onClick={()=>zoom(false)} aria-label="Zoom out">-</button>
      {!presentationMode && <label className="model-debug-toggle"><input type="checkbox" checked={debugEnabled} onChange={event=>setDebugEnabled(event.target.checked)}/><span>Model debug</span></label>}
    </div>}
    {!renderError && showCameraHint && cameraMode === 'free' && <div className="camera-hint">LEFT DRAG — ORBIT AROUND CAR <span>/</span> RIGHT DRAG — PAN <span>/</span> SCROLL — ZOOM</div>}
    {!renderError && <div className="trajectory-toggle"><label><input type="checkbox" checked={showPredictions} onChange={e=>onTogglePredictions(e.target.checked)} aria-label="Prediction line visibility"/><span>Predictions</span></label></div>}
  </div>;
}
