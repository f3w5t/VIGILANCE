/**
 * Visualisation of the virtual LiDAR (Phase 3). Read-only: it consumes the sensor's latest measured points and
 * pose and builds display geometry. It never writes to the sensor or to the simulation.
 */
import * as THREE from 'three';
import type { LidarSensor } from '../lidar/LidarSensor.ts';
import { sensorToVehicle, vehicleToThree } from '../frames.ts';

export class LidarRenderer {
  readonly group = new THREE.Group();
  private readonly points: THREE.Points;
  private readonly rays: THREE.LineSegments;
  private readonly pointPositions: Float32Array;
  private readonly rayPositions: Float32Array;
  private readonly maxPoints: number;
  private lastSampleSeq = -1;

  private readonly sensor: LidarSensor;
  constructor(sensor: LidarSensor) {
    this.sensor = sensor;
    this.maxPoints = sensor.config.channels * sensor.config.horizontalSamples;
    this.group.name = 'lidarVisualisation';
    this.pointPositions = new Float32Array(this.maxPoints * 3);
    this.rayPositions = new Float32Array(this.maxPoints * 2 * 3);
    const pg = new THREE.BufferGeometry();
    pg.setAttribute('position', new THREE.BufferAttribute(this.pointPositions, 3).setUsage(THREE.DynamicDrawUsage));
    pg.setDrawRange(0, 0);
    this.points = new THREE.Points(pg, new THREE.PointsMaterial({ color: 0x5ff2c8, size: 0.16, sizeAttenuation: true, transparent: true, opacity: 0.95 }));
    this.points.frustumCulled = false;
    const rg = new THREE.BufferGeometry();
    rg.setAttribute('position', new THREE.BufferAttribute(this.rayPositions, 3).setUsage(THREE.DynamicDrawUsage));
    rg.setDrawRange(0, 0);
    this.rays = new THREE.LineSegments(rg, new THREE.LineBasicMaterial({ color: 0x39c6a3, transparent: true, opacity: 0.16 }));
    this.rays.frustumCulled = false;
    this.group.add(this.points, this.rays);
    this.group.userData.excludeFromSensors = true;
  }

  update(): void {
    // Sensor data changes at 5 Hz, not at display refresh rate. Re-uploading the
    // same point/ray buffers every animation frame is pure GPU/CPU overhead.
    const sampleSeq = this.sensor.nextSeq;
    if (sampleSeq === this.lastSampleSeq) return;
    this.lastSampleSeq = sampleSeq;
    const pose = this.sensor.lastPose;
    const data = this.sensor.lastPoints;
    if (!pose || data.length === 0) {
      this.points.geometry.setDrawRange(0, 0); this.rays.geometry.setDrawRange(0, 0);
      return;
    }
    const ext = this.sensor.config.extrinsic;
    const origin = vehicleToThree({ x: ext.x, y: ext.y, z: ext.z }, pose);
    const n = Math.min(data.length / 4, this.maxPoints);
    for (let i = 0; i < n; i++) {
      const sp = { x: data[i * 4], y: data[i * 4 + 1], z: data[i * 4 + 2] };
      const wp = vehicleToThree(sensorToVehicle(sp, ext), pose);
      this.pointPositions[i * 3] = wp.x; this.pointPositions[i * 3 + 1] = wp.y; this.pointPositions[i * 3 + 2] = wp.z;
      const r = i * 6;
      this.rayPositions[r] = origin.x; this.rayPositions[r + 1] = origin.y; this.rayPositions[r + 2] = origin.z;
      this.rayPositions[r + 3] = wp.x; this.rayPositions[r + 4] = wp.y; this.rayPositions[r + 5] = wp.z;
    }
    this.points.geometry.setDrawRange(0, n);
    this.points.geometry.attributes.position.needsUpdate = true;
    this.rays.geometry.setDrawRange(0, n * 2);
    this.rays.geometry.attributes.position.needsUpdate = true;
  }

  setPointCloudVisible(v: boolean): void { this.points.visible = v; }
  setRaysVisible(v: boolean): void { this.rays.visible = v; }
  get visible(): boolean { return this.points.visible || this.rays.visible; }

  dispose(): void {
    this.points.geometry.dispose(); (this.points.material as THREE.Material).dispose();
    this.rays.geometry.dispose(); (this.rays.material as THREE.Material).dispose();
    this.group.clear();
  }
}
