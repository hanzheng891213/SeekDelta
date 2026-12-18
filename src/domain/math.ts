/** 共享的普通可序列化数学类型；计算内部可转换为 Three.js 数学对象。 */
export type Vec3 = [number, number, number]
export type Quat = [number, number, number, number]

/** 位置单位为米，四元数顺序为 [x, y, z, w]。 */
export interface Pose {
  position: Vec3
  quaternion: Quat
}

export const RAD_TO_DEG = 180 / Math.PI
export const DEG_TO_RAD = Math.PI / 180

export function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value))
}

export function degToRad(degrees: number): number {
  return degrees * DEG_TO_RAD
}

export function radToDeg(radians: number): number {
  return radians * RAD_TO_DEG
}

export function addVec3(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

export function subVec3(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

export function vec3Length(v: Vec3): number {
  return Math.hypot(v[0], v[1], v[2])
}

export function wrapAngle(angle: number): number {
  return Math.atan2(Math.sin(angle), Math.cos(angle))
}

export function formatNumber(value: number, fractionDigits = 3): string {
  const fixed = value.toFixed(fractionDigits)
  return fixed === `-${(0).toFixed(fractionDigits)}` ? (0).toFixed(fractionDigits) : fixed
}
