import { Quaternion, Vector3 } from 'three'
import type { Pose, Quat, Vec3 } from '../domain/math'

export function vecFromTuple(v: Vec3): Vector3 {
  return new Vector3(v[0], v[1], v[2])
}

export function vecToTuple(v: Vector3): Vec3 {
  return [v.x, v.y, v.z]
}

export function quatFromTuple(q: Quat): Quaternion {
  return new Quaternion(q[0], q[1], q[2], q[3]).normalize()
}

export function quatToTuple(q: Quaternion): Quat {
  const n = q.clone().normalize()
  return [n.x, n.y, n.z, n.w]
}

export function normalizeQuat(q: Quat): Quat {
  return quatToTuple(quatFromTuple(q))
}

export function clonePose(pose: Pose): Pose {
  return {
    position: [...pose.position] as Vec3,
    quaternion: [...pose.quaternion] as Quat,
  }
}

export function isFinitePose(pose: Pose): boolean {
  return [...pose.position, ...pose.quaternion].every((value) => Number.isFinite(value))
}

export function poseEquals(a: Pose, b: Pose, epsilon = 1e-8): boolean {
  const posClose = a.position.every((value, index) => Math.abs(value - b.position[index]) <= epsilon)
  const dot = Math.abs(
    a.quaternion[0] * b.quaternion[0] +
      a.quaternion[1] * b.quaternion[1] +
      a.quaternion[2] * b.quaternion[2] +
      a.quaternion[3] * b.quaternion[3],
  )
  return posClose && Math.abs(dot - 1) <= epsilon
}
