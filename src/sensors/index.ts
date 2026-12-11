/** Public sensor construction helpers (Phase 3). */
export * from './types.ts';
export * from './frames.ts';
export * from './SensorManager.ts';
export * from './raycast.ts';
export { LidarSensor, DEFAULT_LIDAR_CONFIG } from './lidar/LidarSensor.ts';
export type { LidarConfig } from './lidar/LidarSensor.ts';
export { RadarSensor, DEFAULT_RADAR_CONFIG } from './radar/RadarSensor.ts';
export type { RadarConfig, RadarDetection } from './radar/RadarSensor.ts';
export { ImuSensor, DEFAULT_IMU_CONFIG } from './imu/ImuSensor.ts';
export type { ImuConfig } from './imu/ImuSensor.ts';
export { GnssSensor, DEFAULT_GNSS_CONFIG } from './gnss/GnssSensor.ts';
export type { GnssConfig } from './gnss/GnssSensor.ts';
export { CameraSensor, DEFAULT_CAMERA_CONFIG } from './camera/CameraSensor.ts';
export type { CameraConfig } from './camera/CameraSensor.ts';
export { LidarRenderer } from './visualization/LidarRenderer.ts';
export { RadarRenderer } from './visualization/RadarRenderer.ts';

import { CameraSensor } from './camera/CameraSensor.ts';
import { GnssSensor } from './gnss/GnssSensor.ts';
import { ImuSensor } from './imu/ImuSensor.ts';
import { LidarSensor } from './lidar/LidarSensor.ts';
import { RadarSensor } from './radar/RadarSensor.ts';
import type { Sensor } from './types.ts';

export interface DefaultSensorConfig {
  camera?: ConstructorParameters<typeof CameraSensor>[0];
  lidar?: ConstructorParameters<typeof LidarSensor>[0];
  radar?: ConstructorParameters<typeof RadarSensor>[0];
  imu?: ConstructorParameters<typeof ImuSensor>[0];
  gnss?: ConstructorParameters<typeof GnssSensor>[0];
}

/** The standard Phase 3 suite: front camera, LiDAR, radar, IMU and GNSS. */
export function createDefaultSensors(config: DefaultSensorConfig = {}): Sensor[] {
  // LiDAR is last because it triggers the Python planning cycle. The backend
  // coalesces the faster streams and flushes their latest samples immediately
  // before each LiDAR scan, so GNSS/IMU/radar/camera are current for that cycle.
  return [
    new GnssSensor(config.gnss), new ImuSensor(config.imu), new RadarSensor(config.radar),
    new CameraSensor(config.camera), new LidarSensor(config.lidar),
  ];
}
