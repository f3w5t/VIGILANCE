/**
 * Virtual front camera (Phase 3).
 *
 * Renders the ACTUAL Three.js scene with a dedicated PerspectiveCamera and WebGLRenderTarget. It never reads
 * the player's viewing camera, so Follow/Overview/Top-down/Free-camera changes cannot affect the sensor image.
 * The ego visual model and sensor-visualisation helpers are hidden during the capture.
 *
 * Output: top-down RGB8 pixels (640x360 by default) plus pinhole intrinsics and the camera-to-vehicle extrinsic.
 * GPU readback is synchronous and intentionally limited to ~5 Hz; buffers are reused to bound allocations.
 *
 * The camera cannot run without a WebGL renderer (e.g. plain Node tests); it throws a descriptive error instead
 * of fabricating an image.
 */
import * as THREE from 'three';
import { BaseSensor, SENSOR_TYPE } from '../types.ts';
import type { Extrinsic, SensorCalibration, SensorContext, SensorSample } from '../types.ts';
import { DEG, cameraYawForHeading, pinholeIntrinsics, poseOf, vehicleToThree } from '../frames.ts';
import type { CameraIntrinsics } from '../frames.ts';

export interface CameraConfig {
  id?: string;
  rateHz?: number;
  width?: number;
  height?: number;
  hfovDeg?: number;
  nearM?: number;
  farM?: number;
  extrinsic?: Extrinsic;
}

export const DEFAULT_CAMERA_CONFIG: Readonly<Required<CameraConfig>> = Object.freeze({
  id: 'camera0', rateHz: 5, width: 640, height: 360, hfovDeg: 60, nearM: 0.1, farM: 220,
  extrinsic: Object.freeze({ x: 0.95, y: 0, z: 1.15, roll: 0, pitch: 0, yaw: 0 }),
});

export interface CameraFramePreview { width: number; height: number; rgba: Uint8ClampedArray; frameId: number }

export class CameraSensor extends BaseSensor {
  readonly config: Required<CameraConfig>;
  readonly intrinsics: CameraIntrinsics;
  protected readonly calibration: SensorCalibration;
  private camera: THREE.PerspectiveCamera | null = null;
  private target: THREE.WebGLRenderTarget | null = null;
  private rgba: Uint8Array = new Uint8Array(0);
  private rgb: Uint8Array = new Uint8Array(0);
  private preview: CameraFramePreview | null = null;
  private frameId = 0;
  /** When true, render a local preview but do not send RGB packets to Python. */
  previewOnly = false;

  constructor(config: CameraConfig = {}) {
    const c = { ...DEFAULT_CAMERA_CONFIG, ...config };
    super(c.id, SENSOR_TYPE.camera, 'camera_optical', c.rateHz);
    if (!Number.isInteger(c.width) || !Number.isInteger(c.height) || c.width < 16 || c.height < 16 || c.width > 1920 || c.height > 1080) throw new RangeError('Camera resolution must be integers in 16..1920 x 16..1080.');
    if (!(c.hfovDeg > 0 && c.hfovDeg < 180)) throw new RangeError('Camera horizontal FOV must be in (0, 180) degrees.');
    if (!(c.nearM > 0) || !(c.farM > c.nearM)) throw new RangeError('Camera near/far planes are invalid.');
    this.config = c;
    this.intrinsics = pinholeIntrinsics(c.width, c.height, c.hfovDeg);
    this.calibration = {
      extrinsic: c.extrinsic, width: c.width, height: c.height, hfovDeg: c.hfovDeg, vfovDeg: this.intrinsics.vfovDeg,
      nearM: c.nearM, farM: c.farM, model: 'pinhole', opticalFrame: 'camera_optical: x right, y down, z forward (OpenCV)',
      intrinsics: this.intrinsics,
    };
  }

  private ensureTarget(renderer: THREE.WebGLRenderer): void {
    if (this.target) return;
    const c = this.config;
    this.camera = new THREE.PerspectiveCamera(this.intrinsics.vfovDeg, c.width / c.height, c.nearM, c.farM);
    this.camera.rotation.order = 'YXZ';
    this.target = new THREE.WebGLRenderTarget(c.width, c.height, {
      minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter,
      format: THREE.RGBAFormat, type: THREE.UnsignedByteType,
      depthBuffer: true, stencilBuffer: false, generateMipmaps: false,
    });
    this.target.texture.colorSpace = THREE.SRGBColorSpace;
    this.rgba = new Uint8Array(c.width * c.height * 4);
    this.rgb = new Uint8Array(c.width * c.height * 3);
    if (!renderer.getContext()) throw new Error('The WebGL renderer has no context; the virtual camera cannot capture an image.');
  }

  protected measure(ctx: SensorContext): SensorSample | null {
    const renderer = ctx.renderer;
    if (!renderer) throw new Error('No WebGL renderer is available; the virtual camera cannot capture an image.');
    this.ensureTarget(renderer);
    const camera = this.camera!;
    const target = this.target!;
    const c = this.config;
    const pose = poseOf(ctx.ego);
    const position = vehicleToThree({ x: c.extrinsic.x, y: c.extrinsic.y, z: c.extrinsic.z }, pose);
    camera.position.copy(position);
    camera.rotation.set(c.extrinsic.pitch, cameraYawForHeading(pose.heading + c.extrinsic.yaw), -c.extrinsic.roll);
    camera.updateMatrixWorld(true);

    const previousTarget = renderer.getRenderTarget();
    const egoWasVisible = ctx.egoRoot?.visible ?? false;
    const hidden = (ctx.cameraHidden ?? []).map((o) => [o, o.visible] as const);
    try {
      if (ctx.egoRoot) ctx.egoRoot.visible = false;
      for (const [o] of hidden) o.visible = false;
      // Shadows are presentation-only and can force a second expensive shadow-map
      // pass for every sensor frame. Geometry, materials and actual camera pixels
      // are still rendered; restore the user's viewport shadow setting afterwards.
      const shadowsEnabled = renderer.shadowMap.enabled;
      try {
        renderer.shadowMap.enabled = false;
        renderer.setRenderTarget(target);
        renderer.clear();
        renderer.render(ctx.scene, camera);
        renderer.readRenderTargetPixels(target, 0, 0, c.width, c.height, this.rgba);
      } finally {
        renderer.shadowMap.enabled = shadowsEnabled;
      }
    } finally {
      renderer.setRenderTarget(previousTarget);
      if (ctx.egoRoot) ctx.egoRoot.visible = egoWasVisible;
      for (const [o, v] of hidden) o.visible = v;
    }

    // GPU rows are bottom-up. The RGB protocol payload is always needed, but the
    // second RGBA copy is only for the optional on-screen preview.
    const w = c.width, h = c.height;
    const rgba = this.rgba, rgb = this.rgb;
    const previewRgba = ctx.cameraPreview ? new Uint8ClampedArray(w * h * 4) : null;
    for (let y = 0; y < h; y++) {
      const src = (h - 1 - y) * w * 4;
      const dst = y * w * 4;
      for (let x = 0; x < w; x++) {
        const s = src + x * 4, d = dst + x * 4;
        if (!this.previewOnly) {
          const rgbOffset = (y * w + x) * 3;
          rgb[rgbOffset] = rgba[s]; rgb[rgbOffset + 1] = rgba[s + 1]; rgb[rgbOffset + 2] = rgba[s + 2];
        }
        if (previewRgba) { previewRgba[d] = rgba[s]; previewRgba[d + 1] = rgba[s + 1]; previewRgba[d + 2] = rgba[s + 2]; previewRgba[d + 3] = 255; }
      }
    }
    this.frameId++;
    this.preview = previewRgba ? { width: w, height: h, rgba: previewRgba, frameId: this.frameId } : null;
    if (this.previewOnly) return null; // UI-only camera; never pretend an AI detection was produced.
    return {
      data: {
        width: w, height: h, encoding: 'rgb8', rowOrder: 'top-down',
        intrinsics: this.intrinsics, hfovDeg: c.hfovDeg, vfovDeg: this.intrinsics.vfovDeg,
        nearM: c.nearM, farM: c.farM,
      },
      payload: rgb.slice(),
      bin: { encoding: 'rgb8', shape: [h, w, 3] },
    };
  }

  /** Latest captured frame for the optional in-browser preview. Null until the first successful capture. */
  get lastFrame(): CameraFramePreview | null { return this.preview; }

  protected resetState(): void { this.preview = null; this.frameId = 0; }

  /** Release GPU resources. Called when the scene is torn down. */
  dispose(): void { this.target?.dispose(); this.target = null; this.camera = null; }
}
