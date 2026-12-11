/**
 * Visualisation of virtual radar detections (Phase 3). Read-only display of measured range/bearing/elevation.
 */
import * as THREE from 'three';
import type { RadarSensor } from '../radar/RadarSensor.ts';
import { sensorToVehicle, vehicleToThree } from '../frames.ts';

const MAX_DETECTIONS = 128;

export class RadarRenderer {
  readonly group = new THREE.Group();
  private readonly mesh: THREE.InstancedMesh;
  private readonly matrix = new THREE.Matrix4();
  private readonly scale = new THREE.Vector3(1, 1, 1);
  private readonly quat = new THREE.Quaternion();
  private lastSampleSeq = -1;

  private readonly sensor: RadarSensor;
  constructor(sensor: RadarSensor) {
    this.sensor = sensor;
    this.group.name = 'radarVisualisation';
    this.mesh = new THREE.InstancedMesh(new THREE.SphereGeometry(0.32, 10, 8), new THREE.MeshBasicMaterial({ color: 0xffb347, transparent: true, opacity: 0.9 }), MAX_DETECTIONS);
    this.mesh.frustumCulled = false;
    this.mesh.count = 0;
    this.group.add(this.mesh);
    this.group.userData.excludeFromSensors = true;
  }

  update(): void {
    const sampleSeq = this.sensor.nextSeq;
    if (sampleSeq === this.lastSampleSeq) return;
    this.lastSampleSeq = sampleSeq;
    const pose = this.sensor.lastPose;
    const detections = this.sensor.lastDetections;
    if (!pose || detections.length === 0) { this.mesh.count = 0; this.mesh.instanceMatrix.needsUpdate = true; return; }
    const ext = this.sensor.config.extrinsic;
    const n = Math.min(detections.length, MAX_DETECTIONS);
    for (let i = 0; i < n; i++) {
      const d = detections[i];
      const ce = Math.cos(d.elevationRad);
      const local = { x: ce * Math.cos(d.bearingRad) * d.rangeM, y: ce * Math.sin(d.bearingRad) * d.rangeM, z: Math.sin(d.elevationRad) * d.rangeM };
      const p = vehicleToThree(sensorToVehicle(local, ext), pose);
      const s = d.closingSpeedMps !== null && d.closingSpeedMps > 0 ? 1.4 : 1;
      this.scale.set(s, s, s);
      this.matrix.compose(p, this.quat, this.scale);
      this.mesh.setMatrixAt(i, this.matrix);
    }
    this.mesh.count = n;
    this.mesh.instanceMatrix.needsUpdate = true;
  }

  setVisible(v: boolean): void { this.mesh.visible = v; }
  get visible(): boolean { return this.mesh.visible; }

  dispose(): void { this.mesh.geometry.dispose(); (this.mesh.material as THREE.Material).dispose(); this.group.clear(); }
}
