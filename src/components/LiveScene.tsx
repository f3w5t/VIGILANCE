import { useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { addObstacle, clearObjectInstances, createAssetRig, disposeGltf, disposeGroup, improveAssetFinish, isVehicleObstacle, mat, stationaryVehicle, validateAssetNodes } from './RoadScene';
import type { CameraMode, VehicleAssets, VehicleRig } from './RoadScene';
import { buildLiveRoad } from './liveRoad';
import type { LiveRoad } from './liveRoad';
import type { LiveSimulation } from '../engine/live';
import { CameraSensor, LidarSensor, RadarSensor, ensureBoundsTrees, excludeFromSensors, topDownCameraUp } from '../sensors/index.ts';
import { LidarRenderer } from '../sensors/visualization/LidarRenderer.ts';
import { RadarRenderer } from '../sensors/visualization/RadarRenderer.ts';
import type { SensorManager } from '../sensors/SensorManager.ts';
import type { SensorContext, SensorSink } from '../sensors/types.ts';

/**
 * 3-D view for AI Live Simulation. Rendering only: it READS interpolated state from the LiveSimulation and never
 * advances it (the fixed-timestep loop lives in LiveApp), so the display frame rate cannot influence the physics.
 * Vehicle models, wheel animation, obstacles, lighting and fog are reused from the Legacy Physics Lab scene.
 */
interface Handles {
  renderer: THREE.WebGLRenderer; scene: THREE.Scene; camera: THREE.PerspectiveCamera; controls: OrbitControls;
  ground: THREE.Mesh; sun: THREE.DirectionalLight; roadHost: THREE.Group; objectRoot: THREE.Group;
  road: LiveRoad | null; rigs: Map<string, VehicleRig>; hazards: Map<string, THREE.MeshStandardMaterial>; highlighted: string | null;
  desiredPosition: THREE.Vector3; desiredTarget: THREE.Vector3; lastEgo: THREE.Vector3 | null; snap: boolean; lastCameraMode: CameraMode;
  sensorVisuals: THREE.Group; lidarRenderer: LidarRenderer | null; radarRenderer: RadarRenderer | null; lastSensorStep: number;
  sensorProxies: Map<string, THREE.Group>; impactMarker: THREE.Group;
}
export interface SensorViewToggles { camera: boolean; lidarPoints: boolean; lidarRays: boolean; radar: boolean }
interface Props {
  sim: LiveSimulation; cameraMode: CameraMode; onCameraModeChange: (m: CameraMode) => void;
  sensorManager: SensorManager; sensorSink: SensorSink; aiEnabled: boolean; running: boolean; sensorViews: SensorViewToggles;
  predictedImpact: { x: number; y: number } | null;
}

const Y_AXIS = new THREE.Vector3(0, 1, 0);
const TOP_CAMERA_UP = new THREE.Vector3(1, 0, 0);

/**
 * Lightweight physical proxy used until the detailed GLB assets finish loading.
 * Sensors ray-cast against this geometry, never against scenario metadata.
 */
function createSensorVehicleProxy(vehicle: { id: string; length: number; width: number }, color: number): THREE.Group {
  const root = new THREE.Group();
  root.name = `${vehicle.id}_sensorProxy`;
  const body = new THREE.Mesh(
    new THREE.BoxGeometry(vehicle.length, 1.25, vehicle.width),
    new THREE.MeshStandardMaterial({ color, roughness: 0.72, metalness: 0.02 }),
  );
  body.name = `${vehicle.id}_sensorProxyBody`;
  body.position.y = 0.68;
  body.castShadow = true;
  body.receiveShadow = true;
  root.add(body);
  const roof = new THREE.Mesh(
    new THREE.BoxGeometry(vehicle.length * 0.48, 0.48, vehicle.width * 0.78),
    new THREE.MeshStandardMaterial({ color: 0x253746, roughness: 0.55, metalness: 0.08 }),
  );
  roof.name = `${vehicle.id}_sensorProxyRoof`;
  roof.position.set(-vehicle.length * 0.04, 1.42, 0);
  root.add(roof);
  return root;
}

export default function LiveScene({ sim, cameraMode, onCameraModeChange, sensorManager, sensorSink, aiEnabled, running, sensorViews, predictedImpact }: Props) {
  const hostRef = useRef<HTMLDivElement>(null);
  const handles = useRef<Handles | null>(null);
  const simRef = useRef(sim); simRef.current = sim;
  const modeRef = useRef(cameraMode); modeRef.current = cameraMode;
  const sensorManagerRef = useRef(sensorManager); sensorManagerRef.current = sensorManager;
  const sensorSinkRef = useRef(sensorSink); sensorSinkRef.current = sensorSink;
  const aiEnabledRef = useRef(aiEnabled); aiEnabledRef.current = aiEnabled;
  const runningRef = useRef(running); runningRef.current = running;
  const sensorViewsRef = useRef(sensorViews); sensorViewsRef.current = sensorViews;
  const predictedImpactRef = useRef(predictedImpact); predictedImpactRef.current = predictedImpact;
  const previewRef = useRef<HTMLCanvasElement>(null);
  const lastPreviewRef = useRef(0);
  const [renderError, setRenderError] = useState('');
  const [assets, setAssets] = useState<VehicleAssets | null>(null);
  const [assetError, setAssetError] = useState('');
  const [zoom, setZoom] = useState(1);
  const zoomRef = useRef(zoom); zoomRef.current = zoom;

  // Same local GLB models and the same validation/finishing as the legacy scene.
  useEffect(() => {
    let active = true; let loaded: VehicleAssets | null = null;
    const loader = new GLTFLoader();
    const modelBase = import.meta.env.BASE_URL;
    void Promise.allSettled([loader.loadAsync(`${modelBase}models/sports-car.glb`), loader.loadAsync(`${modelBase}models/1980s-sedan.glb`)]).then((results) => {
      const sports = results[0].status === 'fulfilled' ? results[0].value : null, sedan = results[1].status === 'fulfilled' ? results[1].value : null;
      if (!sports || !sedan) {
        if (sports) disposeGltf(sports); if (sedan) disposeGltf(sedan);
        const failure = results.find((r) => r.status === 'rejected');
        if (active) setAssetError(failure?.status === 'rejected' ? String(failure.reason) : 'One or more local vehicle models could not be loaded.');
        return;
      }
      if (!active) { disposeGltf(sports); disposeGltf(sedan); return; }
      try { validateAssetNodes(sports, 'sports'); validateAssetNodes(sedan, 'sedan'); improveAssetFinish(sports.scene, 'sports'); improveAssetFinish(sedan.scene, 'sedan'); ensureBoundsTrees(sports.scene); ensureBoundsTrees(sedan.scene); loaded = { sports, sedan }; setAssets(loaded); }
      catch (e) { disposeGltf(sports); disposeGltf(sedan); setAssetError(e instanceof Error ? e.message : 'The local vehicle models have an unexpected structure.'); }
    });
    return () => { active = false; if (loaded) { disposeGltf(loaded.sports); disposeGltf(loaded.sedan); } };
  }, []);

  // Renderer, lights, camera and the render-only animation loop.
  useEffect(() => {
    const host = hostRef.current; if (!host) return;
    try {
      const scene = new THREE.Scene(); scene.background = new THREE.Color(0x9dacb5); scene.fog = new THREE.Fog(0x9dacb5, 125, 370);
      const camera = new THREE.PerspectiveCamera(43, Math.max(1, host.clientWidth) / Math.max(1, host.clientHeight), 0.1, 900);
      const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: 'high-performance' });
      const mobile = window.matchMedia('(max-width: 700px), (pointer: coarse)');
      const ratio = () => Math.min(window.devicePixelRatio || 1, mobile.matches ? 1.5 : 1.6);
      renderer.setPixelRatio(ratio()); renderer.setSize(host.clientWidth, host.clientHeight);
      renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
      renderer.outputColorSpace = THREE.SRGBColorSpace; renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.05;
      host.appendChild(renderer.domElement);
      scene.add(new THREE.HemisphereLight(0xe9f3f5, 0x2c3539, 2.0));
      const sun = new THREE.DirectionalLight(0xfff5e6, 3.0); sun.castShadow = true;
      const res = mobile.matches ? 768 : 1536; sun.shadow.mapSize.set(res, res);
      sun.shadow.camera.left = -85; sun.shadow.camera.right = 85; sun.shadow.camera.top = 60; sun.shadow.camera.bottom = -60; sun.shadow.bias = -0.0002; sun.shadow.normalBias = 0.025;
      scene.add(sun); scene.add(sun.target);   // the sun (and its shadow frustum) follows the ego
      const ground = new THREE.Mesh(new THREE.PlaneGeometry(1200, 1200), mat(0x52615f, 0.98)); ground.rotation.x = -Math.PI / 2; ground.position.y = -0.25; ground.receiveShadow = true; scene.add(ground);
      const roadHost = new THREE.Group(); scene.add(roadHost); const objectRoot = new THREE.Group(); scene.add(objectRoot);
      const impactMarker = new THREE.Group(); impactMarker.name = 'predicted-impact-marker'; impactMarker.visible = false; impactMarker.userData.hasPrediction = false;
      const impactPole = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.075, 2.5, 10), mat(0xff8a32, 0.38, 0.25));
      impactPole.position.y = 1.25; impactPole.castShadow = false; impactPole.userData.excludeFromSensors = true;
      const impactOrb = new THREE.Mesh(new THREE.OctahedronGeometry(0.52, 1), mat(0xff572e, 0.22, 0.45));
      impactOrb.position.y = 2.65; impactOrb.userData.excludeFromSensors = true;
      const impactRing = new THREE.Mesh(new THREE.TorusGeometry(1.05, 0.075, 8, 32), mat(0xffb04a, 0.34, 0.3));
      impactRing.rotation.x = Math.PI / 2; impactRing.position.y = 0.08; impactRing.userData.excludeFromSensors = true;
      impactMarker.add(impactPole, impactOrb, impactRing); scene.add(impactMarker);
      const sensorVisuals = new THREE.Group(); sensorVisuals.name = 'sensorVisuals'; sensorVisuals.userData.excludeFromSensors = true; scene.add(sensorVisuals);
      const lidarSensor = sensorManagerRef.current.byId('lidar0');
      const radarSensor = sensorManagerRef.current.byId('radar0');
      const lidarRenderer = lidarSensor instanceof LidarSensor ? new LidarRenderer(lidarSensor) : null;
      const radarRenderer = radarSensor instanceof RadarSensor ? new RadarRenderer(radarSensor) : null;
      if (lidarRenderer) sensorVisuals.add(lidarRenderer.group);
      if (radarRenderer) sensorVisuals.add(radarRenderer.group);
      const controls = new OrbitControls(camera, renderer.domElement);
      controls.enableDamping = true; controls.dampingFactor = 0.075; controls.rotateSpeed = 0.7; controls.zoomSpeed = 0.9; controls.panSpeed = 0.8; controls.screenSpacePanning = true;
      controls.minDistance = 5.5; controls.maxDistance = 45; controls.minPolarAngle = 0.08; controls.maxPolarAngle = Math.PI / 2 - 0.035;
      controls.mouseButtons = { LEFT: THREE.MOUSE.ROTATE, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.PAN }; controls.touches = { ONE: THREE.TOUCH.ROTATE, TWO: THREE.TOUCH.DOLLY_PAN };
      controls.enabled = modeRef.current === 'free';
      camera.position.set(-14, 8, 14); controls.target.set(6, 0, 0); controls.update();
      const h: Handles = { renderer, scene, camera, controls, ground, sun, roadHost, objectRoot, road: null, rigs: new Map(), hazards: new Map(), highlighted: null, desiredPosition: new THREE.Vector3(), desiredTarget: new THREE.Vector3(), lastEgo: null, snap: true, lastCameraMode: modeRef.current, sensorVisuals, lidarRenderer, radarRenderer, lastSensorStep: -1, sensorProxies: new Map(), impactMarker };
      handles.current = h;
      const ro = new ResizeObserver(() => { const w = Math.max(1, host.clientWidth), hh = Math.max(1, host.clientHeight); camera.aspect = w / hh; camera.updateProjectionMatrix(); renderer.setPixelRatio(ratio()); renderer.setSize(w, hh); });
      ro.observe(host);
      const onLost = (e: Event) => { e.preventDefault(); setRenderError('The 3D graphics context was interrupted. Reload the page to restore the view.'); };
      renderer.domElement.addEventListener('webglcontextlost', onLost);
      let lastT = performance.now();
      const tmp = new THREE.Vector3();
      renderer.setAnimationLoop(() => {
        const now = performance.now(); const wallDt = Math.min(0.1, Math.max(0, (now - lastT) / 1000)); lastT = now;
        const s = simRef.current, rs = s.renderState(), ego = rs.ego;
        const egoPos = new THREE.Vector3(ego.x, 0.55, -ego.y);
        const predicted = predictedImpactRef.current;
        if (s.state.time <= 1e-6) {
          h.impactMarker.visible = false;
          h.impactMarker.userData.hasPrediction = false;
          h.impactMarker.scale.setScalar(1);
        } else if (predicted && Number.isFinite(predicted.x) && Number.isFinite(predicted.y)) {
          h.impactMarker.position.set(predicted.x, 0, -predicted.y);
          h.impactMarker.visible = true;
          h.impactMarker.userData.hasPrediction = true;
          h.impactMarker.scale.setScalar(1);
        } else if (h.impactMarker.userData.hasPrediction) {
          // Preserve the last predicted impact location as a ghosted reference after a successful maneuver.
          h.impactMarker.scale.setScalar(0.82);
        }
        // continuous environment
        h.road?.update(ego.x); ground.position.set(ego.x, -0.25, -ego.y);
        sun.position.set(ego.x - 22, 34, -ego.y + 18); sun.target.position.set(ego.x, 0, -ego.y);
        // vehicles
        const pose = (id: string, v: { x: number; y: number; heading: number; distanceTravelled: number }, steer: number) => {
          const rig = h.rigs.get(id);
          if (rig) {
            rig.root.position.set(v.x, 0, -v.y); rig.root.rotation.y = v.heading;
            for (const w of rig.wheels) { w.steeringPivot.rotation.y = w.front ? steer : 0; w.spinPivot.rotation.x = -(w.initialAngle - v.distanceTravelled / w.radius); }
          }
          const proxy = h.sensorProxies.get(id);
          if (proxy) { proxy.position.set(v.x, 0, -v.y); proxy.rotation.y = v.heading; }
        };
        pose(ego.id, ego, ego.effectiveSteer);
        for (const t of rs.traffic) pose(t.id, t, 0);
        if (rs.status === 'collided') {
          const hit = s.state.events.find((e) => e.type === 'collision')?.with;
          if (hit && h.highlighted !== hit) { h.highlighted = hit; const m = h.hazards.get(hit); if (m) { m.color.setHex(0xff3549); m.emissive.setHex(0x78101a); } }
        }
        // Virtual sensors: observe the CURRENT fixed-step state (not the interpolated display pose).
        if (runningRef.current && aiEnabledRef.current && s.state.step !== h.lastSensorStep) {
          h.lastSensorStep = s.state.step;
          const st = s.state;
          // Sensor casts must use the exact fixed-step state, not the interpolated
          // render pose. The previous code updated matrixWorld after positioning GLBs
          // from renderState(), so the 3-D sensors could observe a stale pose.
          pose(st.ego.id, st.ego, st.ego.effectiveSteer);
          for (const t of st.traffic) pose(t.id, t, 0);
          objectRoot.updateMatrixWorld(true);
          const sensorCtx: SensorContext = {
            simTime: st.time, step: st.step, dt: s.dt, ego: st.ego, previousEgo: s.previous.ego,
            scene, renderer, egoRoot: h.rigs.get(st.ego.id)?.root ?? h.sensorProxies.get(st.ego.id) ?? null,
            // Ray sensors need only physical traffic/obstacle/ego meshes. Keeping road, lights,
            // overlays and sensor visualisation out of 4096 LiDAR queries removes needless traversal.
            raycastRoots: objectRoot.children,
            cameraHidden: [sensorVisuals],
            cameraPreview: sensorViewsRef.current.camera,
          };
          sensorManagerRef.current.update(sensorCtx, sensorSinkRef.current);
          // Restore the smooth display pose immediately after the measurement.
          pose(ego.id, ego, ego.effectiveSteer);
          for (const t of rs.traffic) pose(t.id, t, 0);
          objectRoot.updateMatrixWorld(true);
        }
        // Visualisation only; never feeds back into the measurements.
        h.lidarRenderer?.setPointCloudVisible(sensorViewsRef.current.lidarPoints);
        h.lidarRenderer?.setRaysVisible(sensorViewsRef.current.lidarRays);
        if (h.lidarRenderer?.visible) h.lidarRenderer.update();
        h.radarRenderer?.setVisible(sensorViewsRef.current.radar);
        if (h.radarRenderer?.visible) h.radarRenderer.update();
        const cameraSensor = sensorManagerRef.current.byId('camera0');
        if (cameraSensor instanceof CameraSensor && sensorViewsRef.current.camera) {
          const frame = cameraSensor.lastFrame;
          const canvas = previewRef.current;
          if (frame && canvas && frame.frameId !== lastPreviewRef.current) {
            if (canvas.width !== frame.width || canvas.height !== frame.height) { canvas.width = frame.width; canvas.height = frame.height; }
            canvas.getContext('2d')?.putImageData(new ImageData(frame.rgba, frame.width, frame.height), 0, 0);
            lastPreviewRef.current = frame.frameId;
          }
        }
        // camera
        const mode = modeRef.current, z = zoomRef.current;
        if (h.lastCameraMode !== mode) { h.lastCameraMode = mode; h.snap = true; }
        if (mode === 'free') {
          camera.up.set(0, 1, 0);
          if (h.lastEgo) { tmp.copy(egoPos).sub(h.lastEgo); camera.position.add(tmp); controls.target.add(tmp); }
          controls.enabled = true; controls.update();
          const away = camera.position.clone().sub(egoPos); if (away.length() < 3.2) { camera.position.copy(egoPos).add(away.normalize().multiplyScalar(3.2)); }
        } else {
          controls.enabled = false;
          if (mode === 'top') {
            camera.up.copy(topDownCameraUp(ego.heading, TOP_CAMERA_UP));
            h.desiredPosition.set(ego.x, 58 * z, -ego.y);
            h.desiredTarget.set(ego.x, 0, -ego.y);
          } else {
            camera.up.set(0, 1, 0);
            if (mode === 'follow') { h.desiredPosition.set(-11 * z, 5.4 * z, 6.5 * z).applyAxisAngle(Y_AXIS, ego.heading).add(egoPos); h.desiredTarget.set(6, 0, 0).applyAxisAngle(Y_AXIS, ego.heading).add(egoPos); }
            else { h.desiredPosition.set(ego.x - 18 * z, 27 * z, -ego.y + 32 * z); h.desiredTarget.set(ego.x + 7, 0, -ego.y); }
          }
          const k = h.snap ? 1 : 1 - Math.exp(-wallDt * 9);        // frame-rate independent smoothing
          camera.position.lerp(h.desiredPosition, k); controls.target.lerp(h.desiredTarget, k); camera.lookAt(controls.target); h.snap = false;
        }
        h.lastEgo = egoPos;
        renderer.render(scene, camera);
      });
      return () => {
        ro.disconnect(); renderer.domElement.removeEventListener('webglcontextlost', onLost); renderer.setAnimationLoop(null); controls.dispose();
        h.road?.dispose(); clearObjectInstances(objectRoot, h.rigs); disposeGroup(roadHost); disposeGroup(impactMarker);
        h.lidarRenderer?.dispose(); h.radarRenderer?.dispose(); sensorVisuals.clear();
        const cam = sensorManagerRef.current.byId('camera0'); if (cam instanceof CameraSensor) cam.dispose();
        ground.geometry.dispose(); (ground.material as THREE.Material).dispose(); renderer.dispose(); renderer.domElement.remove(); handles.current = null;
      };
    } catch (e) {
      setRenderError(e instanceof Error ? `3D rendering could not start: ${e.message}` : '3D rendering could not start. WebGL may be unavailable.');
      return undefined;
    }
  }, []);

  // (Re)build the world content whenever the simulation (scenario) or the loaded models change.
  useEffect(() => {
    const h = handles.current; if (!h) return;
    h.road?.dispose(); h.road = buildLiveRoad({ roadWidth: sim.scenario.roadWidth, lanes: sim.scenario.lanes }); h.roadHost.add(h.road.group);
    clearObjectInstances(h.objectRoot, h.rigs); h.sensorProxies.clear(); h.hazards.clear(); h.highlighted = null; h.snap = true; h.lastEgo = null; h.lastSensorStep = -1;
    if (assets) {
      const ego = createAssetRig(sim.scenario.ego, assets.sports, 'sports'); excludeFromSensors(ego.root); h.objectRoot.add(ego.root); h.rigs.set(sim.scenario.ego.id, ego);
      for (const v of sim.scenario.vehicles) { const rig = createAssetRig(v, assets.sedan, 'sedan'); h.objectRoot.add(rig.root); h.rigs.set(v.id, rig); }
    } else {
      // GLB loading is asynchronous. Keep the sensor world complete from the
      // first simulation step instead of making traffic invisible to AI until
      // both detailed vehicle models have downloaded and validated.
      const egoProxy = createSensorVehicleProxy(sim.scenario.ego, 0x247caa);
      excludeFromSensors(egoProxy); h.objectRoot.add(egoProxy); h.sensorProxies.set(sim.scenario.ego.id, egoProxy);
      for (const v of sim.scenario.vehicles) {
        const proxy = createSensorVehicleProxy(v, 0xb7c5ce);
        h.objectRoot.add(proxy); h.sensorProxies.set(v.id, proxy);
      }
    }
    for (const o of sim.scenario.obstacles) {
      if (!isVehicleObstacle(o)) { h.hazards.set(o.id, addObstacle(h.objectRoot, o, false)); continue; }
      // Preserve an observable physical obstacle while GLBs load or if they fail.
      // Otherwise the simulator can contain a collision object which LiDAR cannot
      // observe, making an honest AI decision impossible.
      if (!assets) { h.hazards.set(o.id, addObstacle(h.objectRoot, o, false)); continue; }
      const rig = createAssetRig(stationaryVehicle(o), assets.sedan, 'sedan'); rig.root.position.set(o.x, 0, -o.y); h.objectRoot.add(rig.root); h.rigs.set(o.id, rig);
    }
  }, [sim, assets]);

  return <div className="three-stage" ref={hostRef} data-testid="live-stage">
    {renderError && <div className="webgl-error"><b>3D view unavailable</b><span>{renderError}</span><small>The simulation keeps running and its numbers remain available in the panels.</small></div>}
    {!renderError && !assets && !assetError && <div className="asset-notice" role="status">Loading local vehicle models… temporary collision proxies keep LiDAR / Radar active.</div>}
    {!renderError && assetError && <div className="asset-notice asset-error" role="alert"><b>Vehicle models unavailable</b><span>{assetError}</span><small>The simulation keeps running without the 3D vehicle models.</small></div>}
    <canvas ref={previewRef} className={`sensor-camera-preview${sensorViews.camera ? '' : ' hidden'}`} aria-label="Virtual front camera output" data-testid="camera-preview" />
    {!renderError && <div className="camera-tools" aria-label="3D camera controls">
      {(['follow', 'overview', 'top', 'free'] as CameraMode[]).map((m) => <button key={m} className={cameraMode === m ? 'active' : ''} onClick={() => { setZoom(1); onCameraModeChange(m); }}>{m === 'top' ? 'Top-down' : m === 'follow' ? 'Follow' : m === 'overview' ? 'Overview' : 'Free camera'}</button>)}
      <span className="camera-separator" /><button onClick={() => setZoom((v) => Math.max(0.55, v * 0.86))} aria-label="Zoom in">+</button><button onClick={() => setZoom((v) => Math.min(1.8, v * 1.16))} aria-label="Zoom out">-</button>
    </div>}
  </div>;
}
