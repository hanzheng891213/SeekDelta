import { Vector3, type Quaternion } from 'three'
import { ConvexGeometry } from 'three/addons/geometries/ConvexGeometry.js'
import { assetDefinition, type AssetInstance } from '../domain/assets'
import { getConveyorContainerLayout, getConveyorFrame, type CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import { isWithinLimits, type RobotDefinition } from '../domain/robot'
import {
  BASE6R,
  FOREARM_PROFILE,
  UPPER_ARM_PROFILE,
  jointHousingRadius,
  linkProfileScale,
} from '../domain/robotGeometry'
import { forwardKinematics } from './kinematics'
import { quatFromTuple, quatToTuple } from './math'

export interface OBB {
  center: Vec3
  halfExtents: Vec3
  quaternion: Quat
}

export interface StaticCollider extends OBB {
  id: string
  kind: 'table' | 'conveyor' | 'container' | 'bin' | 'pedestal' | 'robotBase' | 'ground'
}

export interface ArmVolumeLinkFrame {
  /** 连杆起点关节的世界位置（post-rotation 坐标系原点）。 */
  origin: Vec3
  /** 连杆起点关节旋转后的世界姿态。 */
  quaternion: Quat
}

/**
 * 机械臂碰撞体统一为凸多面体（世界系顶点）。连杆外形由与渲染相同的轮廓凸包生成；
 * `outline` 是连杆中平面的世界轮廓，供相邻铰接关节的“关节鼓包遮挡”二维相交使用。
 */
export interface ArmVolume {
  id: string
  type: 'convex'
  vertices: Vec3[]
  center: Vec3
  radius: number
  outline?: Vec3[]
  linkFrame?: ArmVolumeLinkFrame
  /** 仅法兰/适配轴与直接安装件的结构性插入豁免，其余夹爪零件不参与。 */
  seamIgnoreIds?: readonly string[]
  /** 多节 link 内每个凸包实际依附的关节坐标系（例如 7R 腕部滚转）。 */
  partFrame?: ArmVolumeLinkFrame
  frameIndex?: number
  /** 仅指垫接触区可对被夹工件使用接触豁免。 */
  contactRole?: 'fingerPad'
  /** 复杂线缆凸包需要独立 SAT 复核 GJK 阴性；简单零件不重复付出这部分成本。 */
  satFallback?: boolean
}

export interface ArmCollisionHit {
  source: string
  targetId: string
  targetKind: 'environment' | 'asset' | 'self' | 'carried'
  /** V2.0-2B：仅指垫接触的指垫角色；其他命中为 null。 */
  contactRole?: 'fingerPad' | null
  /** 指垫与 OBB 的 SAT 穿透深度估计（m）；非指垫命中为 null。 */
  penetrationM?: number | null
}

export interface CarriedAttachment {
  instance: AssetInstance
  pickToolQuaternion: Quat
  pickObjectQuaternion: Quat
}

export interface ArmCollisionOptions {
  robot: RobotDefinition
  cell: CellDefinition
  joints: readonly number[]
  aperture: number
  assets?: readonly AssetInstance[]
  staticColliders?: readonly StaticCollider[]
  ignoreArmAssetIds?: readonly string[]
  ignoreGripperAssetIds?: readonly string[]
  /**
   * V2.0-2B：只允许指定目标上的指垫接触，且实测 SAT 穿透不超过 toleranceM。
   * 其他资产 / 其他部位按原规则碰撞；不设置时保持旧行为。
   */
  allowFingerPadContact?: { targetId: string; toleranceM: number }
  ignoreStaticIds?: readonly string[]
  carried?: CarriedAttachment
  /** 规划布尔查询找到首个命中即返回；完整诊断保持默认 false。 */
  stopAtFirstHit?: boolean
}

const IDENTITY_QUAT: Quat = [0, 0, 0, 1]

function add(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

function sub(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

function dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

function cross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

function scale(a: Vec3, s: number): Vec3 {
  return [a[0] * s, a[1] * s, a[2] * s]
}

export function makeOBB(center: Vec3, size: Vec3, quaternion: Quat = IDENTITY_QUAT): OBB {
  return {
    center: [...center] as Vec3,
    halfExtents: [size[0] / 2, size[1] / 2, size[2] / 2],
    quaternion: [...quaternion] as Quat,
  }
}

export function assetOBB(instance: AssetInstance): OBB {
  return makeOBB(instance.position, assetDefinition(instance.kind).dims, instance.quaternion)
}

export function obbAxes(obb: OBB): [Vec3, Vec3, Vec3] {
  return quaternionAxes(quatFromTuple(obb.quaternion))
}

function quaternionAxes(quaternion: Quaternion): [Vec3, Vec3, Vec3] {
  return [
    new Vector3(1, 0, 0).applyQuaternion(quaternion).toArray(),
    new Vector3(0, 1, 0).applyQuaternion(quaternion).toArray(),
    new Vector3(0, 0, 1).applyQuaternion(quaternion).toArray(),
  ]
}

/**
 * 两个有向包围盒的 SAT 分离轴检测。`tolerance` 内的接触视为未穿透，
 * 这样静止接触、夹爪包围被夹工件和物理沉降后的微穿透不会被误报。
 */
export function obbOverlaps(a: OBB, b: OBB, tolerance = 0.0008): boolean {
  const axesA = obbAxes(a)
  const axesB = obbAxes(b)
  const delta = sub(b.center, a.center)
  const absR: number[][] = [[0, 0, 0], [0, 0, 0], [0, 0, 0]]
  for (let i = 0; i < 3; i += 1) {
    for (let j = 0; j < 3; j += 1) absR[i][j] = Math.abs(dot(axesA[i], axesB[j]))
  }

  for (let i = 0; i < 3; i += 1) {
    const radiusB = absR[i][0] * b.halfExtents[0] + absR[i][1] * b.halfExtents[1] + absR[i][2] * b.halfExtents[2]
    if (Math.abs(dot(delta, axesA[i])) > a.halfExtents[i] + radiusB - tolerance) return false
  }
  for (let j = 0; j < 3; j += 1) {
    const radiusA = absR[0][j] * a.halfExtents[0] + absR[1][j] * a.halfExtents[1] + absR[2][j] * a.halfExtents[2]
    if (Math.abs(dot(delta, axesB[j])) > b.halfExtents[j] + radiusA - tolerance) return false
  }
  for (let i = 0; i < 3; i += 1) {
    for (let j = 0; j < 3; j += 1) {
      const axis = cross(axesA[i], axesB[j])
      if (dot(axis, axis) < 1e-12) continue
      let radiusA = 0
      let radiusB = 0
      for (let k = 0; k < 3; k += 1) {
        radiusA += a.halfExtents[k] * Math.abs(dot(axesA[k], axis))
        radiusB += b.halfExtents[k] * Math.abs(dot(axesB[k], axis))
      }
      if (Math.abs(dot(delta, axis)) > radiusA + radiusB - tolerance * Math.sqrt(dot(axis, axis))) return false
    }
  }
  return true
}

/* -------------------------------------------------------------------------- */
/* 凸包 / 凸多边形 / GJK：连杆外形与关节遮挡用同一组几何生成                      */
/* -------------------------------------------------------------------------- */

export type Vec2 = [number, number]

function negVec(v: Vec3): Vec3 {
  return [-v[0], -v[1], -v[2]]
}

function vecDistanceSq(a: Vec3, b: Vec3): number {
  const dx = a[0] - b[0]
  const dy = a[1] - b[1]
  const dz = a[2] - b[2]
  return dx * dx + dy * dy + dz * dz
}

function cross2(o: Vec2, a: Vec2, b: Vec2): number {
  return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

/** Andrew 单调链；返回逆时针凸包。用于把静态轮廓转换成可做 SAT/裁剪的凸多边形。 */
export function convexHull2(points: readonly (readonly [number, number])[]): Vec2[] {
  const sorted = [...points]
    .map(([x, y]) => [x, y] as Vec2)
    .sort((a, b) => a[0] - b[0] || a[1] - b[1])
  const unique: Vec2[] = []
  for (const point of sorted) {
    const last = unique[unique.length - 1]
    if (!last || Math.abs(last[0] - point[0]) > 1e-12 || Math.abs(last[1] - point[1]) > 1e-12) unique.push(point)
  }
  if (unique.length <= 2) return unique
  const lower: Vec2[] = []
  for (const point of unique) {
    while (lower.length >= 2 && cross2(lower[lower.length - 2], lower[lower.length - 1], point) <= 1e-12) {
      lower.pop()
    }
    lower.push(point)
  }
  const upper: Vec2[] = []
  for (let index = unique.length - 1; index >= 0; index -= 1) {
    const point = unique[index]
    while (upper.length >= 2 && cross2(upper[upper.length - 2], upper[upper.length - 1], point) <= 1e-12) {
      upper.pop()
    }
    upper.push(point)
  }
  return lower.slice(0, -1).concat(upper.slice(0, -1))
}

/** 凸包按半径 amount 外扩（圆盘 Minkowski 和的有限方向近似，结果仍取凸包）。 */
export function inflateConvexPolygon(polygon: readonly Vec2[], amount: number): Vec2[] {
  if (amount <= 0) return [...polygon]
  const ring: Vec2[] = []
  const directions = 16
  for (const [x, y] of polygon) {
    for (let index = 0; index < directions; index += 1) {
      const angle = (index / directions) * Math.PI * 2
      ring.push([x + Math.cos(angle) * amount, y + Math.sin(angle) * amount])
    }
  }
  return convexHull2(ring)
}

function polygonSignedArea2(polygon: readonly Vec2[]): number {
  let sum = 0
  for (let index = 0; index < polygon.length; index += 1) {
    const a = polygon[index]
    const b = polygon[(index + 1) % polygon.length]
    sum += a[0] * b[1] - b[0] * a[1]
  }
  return sum
}

/** Sutherland–Hodgman：两个逆时针凸多边形的交。 */
export function clipConvexPolygons2(subject: readonly Vec2[], clip: readonly Vec2[]): Vec2[] {
  let output: Vec2[] = [...subject]
  for (let edge = 0; edge < clip.length && output.length > 0; edge += 1) {
    const a = clip[edge]
    const b = clip[(edge + 1) % clip.length]
    const input = output
    output = []
    for (let index = 0; index < input.length; index += 1) {
      const p = input[index]
      const q = input[(index + 1) % input.length]
      const cp = cross2(a, b, p)
      const cq = cross2(a, b, q)
      const pInside = cp >= -1e-12
      const qInside = cq >= -1e-12
      if (pInside) output.push(p)
      if (pInside !== qInside) {
        const denominator = cp - cq
        if (Math.abs(denominator) > 1e-18) {
          const t = cp / denominator
          output.push([p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t])
        }
      }
    }
  }
  return output
}

/**
 * 相邻铰接连杆的二维判据：仅当两凸轮廓的交集有面积、且交集顶点伸出共享关节的
 * 关节鼓包容半径 R 时才算可见穿模；被鼓包遮住的重叠不计。
 */
export function hingePolygonsCollide(
  first: readonly Vec2[],
  second: readonly Vec2[],
  jointCenter: Vec2,
  clearanceRadius: number,
  forwardAssemblyClearance = false,
): boolean {
  if (first.length < 3 || second.length < 3) return false
  const clearance = clearanceRadius + 0.001
  const clearanceSquared = clearance * clearance
  const insideClearance = ([x, y]: Vec2): boolean =>
    (x - jointCenter[0]) ** 2 + (y - jointCenter[1]) ** 2 <= clearanceSquared
  // A convex outline inside the joint housing cannot overlap outside the housing.
  if (first.every(insideClearance) || second.every(insideClearance)) return false
  const intersection = clipConvexPolygons2(first, second)
  if (intersection.length < 3) return false
  if (Math.abs(polygonSignedArea2(intersection)) < 2e-8) return false
  for (const point of intersection) {
    // 圆柱碰撞体用 24 边形外接圆，径向比渲染圆柱大约 0.79%（6R 肩约 0.79 mm）。
    // 容径补偿到 1 mm，避免把多边形离散误差当成外壳穿出；真实超出部分仍正常命中。
    if (insideClearance(point)) continue
    // 肩叉架前向有真实外壳遮蔽安装段；后向没有这块装配空间，必须计入穿模。
    if (forwardAssemblyClearance && point[0] >= jointCenter[0] - clearanceRadius * 0.6) continue
    return true
  }
  return false
}

interface ClosestPoint {
  point: Vec3
  weights: number[]
}

function closestPointOnSegmentToOrigin(a: Vec3, b: Vec3): ClosestPoint {
  const ab = sub(b, a)
  const denominator = dot(ab, ab)
  const t = denominator > 1e-20 ? Math.min(1, Math.max(0, -dot(a, ab) / denominator)) : 0
  const point = add(a, scale(ab, t))
  if (t <= 1e-12) return { point, weights: [1, 0] }
  if (t >= 1 - 1e-12) return { point, weights: [0, 1] }
  return { point, weights: [1 - t, t] }
}

function closestPointOnTriangleToOrigin(a: Vec3, b: Vec3, c: Vec3): ClosestPoint {
  const ab = sub(b, a)
  const ac = sub(c, a)
  const ap = negVec(a)
  const d1 = dot(ab, ap)
  const d2 = dot(ac, ap)
  if (d1 <= 0 && d2 <= 0) return { point: a, weights: [1, 0, 0] }
  const bp = negVec(b)
  const d3 = dot(ab, bp)
  const d4 = dot(ac, bp)
  if (d3 >= 0 && d4 <= d3) return { point: b, weights: [0, 1, 0] }
  const vc = d1 * d4 - d3 * d2
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const v = d1 / (d1 - d3)
    return { point: add(a, scale(ab, v)), weights: [1 - v, v, 0] }
  }
  const cp = negVec(c)
  const d5 = dot(ab, cp)
  const d6 = dot(ac, cp)
  if (d6 >= 0 && d5 <= d6) return { point: c, weights: [0, 0, 1] }
  const vb = d5 * d2 - d1 * d6
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const w = d2 / (d2 - d6)
    return { point: add(a, scale(ac, w)), weights: [1 - w, 0, w] }
  }
  const va = d3 * d6 - d5 * d4
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const w = (d4 - d3) / (d4 - d3 + (d5 - d6))
    return { point: add(b, scale(sub(c, b), w)), weights: [0, 1 - w, w] }
  }
  const denominator = va + vb + vc
  if (Math.abs(denominator) < 1e-18) {
    // 退化三角形：在三条边上取最近点，避免 GJK 卡在零面积单纯形上。
    const candidates = [
      { ...closestPointOnSegmentToOrigin(a, b), weights: [...closestPointOnSegmentToOrigin(a, b).weights, 0] },
      { ...closestPointOnSegmentToOrigin(a, c), weights: [closestPointOnSegmentToOrigin(a, c).weights[0], 0, closestPointOnSegmentToOrigin(a, c).weights[1]] },
      { ...closestPointOnSegmentToOrigin(b, c), weights: [0, ...closestPointOnSegmentToOrigin(b, c).weights] },
    ]
    let best = candidates[0]
    for (const candidate of candidates) {
      if (vecDistanceSq(candidate.point, [0, 0, 0]) < vecDistanceSq(best.point, [0, 0, 0])) best = candidate
    }
    return best
  }
  const inverse = 1 / denominator
  const v = vb * inverse
  const w = vc * inverse
  return { point: add(a, add(scale(ab, v), scale(ac, w))), weights: [1 - v - w, v, w] }
}

function originInsideTetrahedron(a: Vec3, b: Vec3, c: Vec3, d: Vec3): boolean {
  const ab = sub(b, a)
  const ac = sub(c, a)
  const ad = sub(d, a)
  const det = dot(ab, cross(ac, ad))
  if (Math.abs(det) < 1e-16) return false
  const ao = negVec(a)
  const u = dot(ao, cross(ac, ad)) / det
  const v = dot(ab, cross(ao, ad)) / det
  const w = dot(ab, cross(ac, ao)) / det
  const tolerance = 1e-8
  return u >= -tolerance && v >= -tolerance && w >= -tolerance && u + v + w <= 1 + tolerance
}

function reduceSimplex(points: Vec3[]): { contains: boolean; simplex: Vec3[]; direction: Vec3 } {
  if (points.length === 1) {
    const point = points[0]
    if (vecDistanceSq(point, [0, 0, 0]) < 1e-20) return { contains: true, simplex: [point], direction: [0, 0, 0] }
    return { contains: false, simplex: [point], direction: negVec(point) }
  }
  if (points.length === 2) {
    const result = closestPointOnSegmentToOrigin(points[0], points[1])
    if (vecDistanceSq(result.point, [0, 0, 0]) < 1e-20) {
      return { contains: true, simplex: points, direction: [0, 0, 0] }
    }
    const simplex = points.filter((_, index) => result.weights[index] > 1e-10)
    return { contains: false, simplex, direction: negVec(result.point) }
  }
  if (points.length === 3) {
    const result = closestPointOnTriangleToOrigin(points[0], points[1], points[2])
    if (vecDistanceSq(result.point, [0, 0, 0]) < 1e-20) {
      return { contains: true, simplex: points, direction: [0, 0, 0] }
    }
    const simplex = points.filter((_, index) => result.weights[index] > 1e-10)
    return { contains: false, simplex, direction: negVec(result.point) }
  }
  if (originInsideTetrahedron(points[0], points[1], points[2], points[3])) {
    return { contains: true, simplex: points, direction: [0, 0, 0] }
  }
  const faces: [number, number, number][] = [
    [0, 1, 2],
    [0, 1, 3],
    [0, 2, 3],
    [1, 2, 3],
  ]
  let bestPoint: Vec3 = [0, 0, 0]
  let bestWeights: number[] = [1, 0, 0, 0]
  let bestDistance = Infinity
  const bestFace: [number, number, number] = [0, 1, 2]
  for (const face of faces) {
    const result = closestPointOnTriangleToOrigin(points[face[0]], points[face[1]], points[face[2]])
    const distance = vecDistanceSq(result.point, [0, 0, 0])
    if (distance < bestDistance) {
      bestDistance = distance
      bestPoint = result.point
      bestWeights = [0, 0, 0, 0]
      for (let index = 0; index < 3; index += 1) bestWeights[face[index]] = result.weights[index]
    }
  }
  const simplex = points.filter((_, index) => bestWeights[index] > 1e-10)
  return { contains: false, simplex: simplex.length > 0 ? simplex : [points[bestFace[0]]], direction: negVec(bestPoint) }
}

type SupportFn = (direction: Vec3) => Vec3

/** GJK：两个凸体 support 函数的 Minkowski 差是否包含原点。shrink 为总接触容差。 */
function gjkIntersects(
  supportA: SupportFn,
  supportB: SupportFn,
  centerA: Vec3,
  centerB: Vec3,
  shrink = 0.0008,
): boolean {
  const support = (direction: Vec3): Vec3 => {
    const difference = sub(supportA(direction), supportB(negVec(direction)))
    const length = Math.hypot(...direction)
    if (length < 1e-18 || shrink <= 0) return difference
    // A、B 各收缩 shrink/2，在 Minkowski 差中合计为 -shrink·unit(direction)。
    // 旧版合计收缩 2×shrink，导致约 1 mm 真实穿透被漏检。
    return sub(difference, scale(direction, shrink / length))
  }
  let direction = sub(centerA, centerB)
  if (dot(direction, direction) < 1e-18) direction = [1, 0, 0]
  let simplex: Vec3[] = [support(direction)]
  direction = negVec(simplex[0])
  if (dot(direction, direction) < 1e-22) return true
  for (let iteration = 0; iteration < 40; iteration += 1) {
    const next = support(direction)
    if (dot(next, direction) < -1e-9) return false
    // 重复支撑点且尚未得到分离面，是退化/数值收敛，不是分离证据。
    // 旧版在这里返回 false，会把位于复杂线缆凸包内部的探针静默漏掉。
    if (simplex.some((point) => vecDistanceSq(point, next) < 1e-18)) return true
    simplex.push(next)
    const reduced = reduceSimplex(simplex)
    if (reduced.contains) return true
    simplex = reduced.simplex
    direction = reduced.direction
    if (dot(direction, direction) < 1e-22) return true
  }
  return true
}

function supportConvex(volume: ArmVolume, direction: Vec3): Vec3 {
  const local = volume instanceof TransformedPart ? volume : undefined
  const vertices = local ? local.part.vertices : volume.vertices
  const axes = local?.partFrame.axes
  const axis: Vec3 = axes ? [dot(axes[0], direction), dot(axes[1], direction), dot(axes[2], direction)] : direction
  let best = vertices[0]
  let bestProjection = dot(best, axis)
  for (let index = 1; index < vertices.length; index += 1) {
    const projection = dot(vertices[index], axis)
    if (projection > bestProjection) {
      bestProjection = projection
      best = vertices[index]
    }
  }
  return local ? transformPoint(best, local.partFrame) : best
}

function supportOBB(obb: OBB, axes: readonly [Vec3, Vec3, Vec3], direction: Vec3): Vec3 {
  const point: Vec3 = [...obb.center] as Vec3
  for (let index = 0; index < 3; index += 1) {
    const sign = dot(axes[index], direction) >= 0 ? 1 : -1
    const extent = obb.halfExtents[index] * sign
    point[0] += axes[index][0] * extent
    point[1] += axes[index][1] * extent
    point[2] += axes[index][2] * extent
  }
  return point
}

interface ConvexSatData {
  faceAxes: Vec3[]
  edgeAxes: Vec3[]
}

const convexSatCache = new WeakMap<ArmVolume, ConvexSatData>()
const convexBoundsCache = new WeakMap<ArmVolume, { min: Vec3; max: Vec3 }>()

function convexBounds(volume: ArmVolume): { min: Vec3; max: Vec3 } {
  const cached = convexBoundsCache.get(volume)
  if (cached) return cached
  const min: Vec3 = [Infinity, Infinity, Infinity]
  const max: Vec3 = [-Infinity, -Infinity, -Infinity]
  const local = volume instanceof TransformedPart ? volume : undefined
  const vertices = local ? local.part.vertices : volume.vertices
  for (const vertex of vertices) {
    const point = local ? transformPoint(vertex, local.partFrame, minMaxScratch) : vertex
    for (let axis = 0; axis < 3; axis += 1) {
      min[axis] = Math.min(min[axis], point[axis])
      max[axis] = Math.max(max[axis], point[axis])
    }
  }
  const bounds = { min, max }
  convexBoundsCache.set(volume, bounds)
  return bounds
}

const minMaxScratch: Vec3 = [0, 0, 0]

function pushUniqueAxis(axes: Vec3[], axis: Vec3): void {
  const length = Math.hypot(...axis)
  if (length < 1e-10) return
  const unit = scale(axis, 1 / length)
  if (axes.some((item) => Math.abs(dot(item, unit)) > 1 - 1e-7)) return
  axes.push(unit)
}

/** 从独立 ConvexGeometry 三角面提取 SAT 轴，作为 GJK 退化时的交叉复核。 */
function convexSatData(volume: ArmVolume): ConvexSatData {
  const cached = convexSatCache.get(volume)
  if (cached) return cached
  const geometry = new ConvexGeometry(volume.vertices.map((vertex) => new Vector3(...vertex)))
  const position = geometry.getAttribute('position')
  const faceAxes: Vec3[] = []
  const edgeAxes: Vec3[] = []
  const point = (index: number): Vec3 => [position.getX(index), position.getY(index), position.getZ(index)]
  for (let index = 0; index < position.count; index += 3) {
    const a = point(index)
    const b = point(index + 1)
    const c = point(index + 2)
    pushUniqueAxis(faceAxes, cross(sub(b, a), sub(c, a)))
    pushUniqueAxis(edgeAxes, sub(b, a))
    pushUniqueAxis(edgeAxes, sub(c, b))
    pushUniqueAxis(edgeAxes, sub(a, c))
  }
  geometry.dispose()
  const data = { faceAxes, edgeAxes }
  convexSatCache.set(volume, data)
  return data
}

function convexObbSatOverlaps(volume: ArmVolume, obb: OBB, tolerance = 0.0008): boolean {
  const data = convexSatData(volume)
  const obbBasis = obbAxes(obb)
  const delta = sub(obb.center, volume.center)
  const separated = (axis: Vec3): boolean => {
    let radiusA = 0
    for (const vertex of volume.vertices) radiusA = Math.max(radiusA, Math.abs(dot(sub(vertex, volume.center), axis)))
    const radiusB = obbBasis.reduce((sum, basis, index) => sum + obb.halfExtents[index] * Math.abs(dot(basis, axis)), 0)
    return Math.abs(dot(delta, axis)) > radiusA + radiusB - tolerance
  }
  for (const axis of [...data.faceAxes, ...obbBasis]) {
    if (separated(axis)) return false
  }
  for (const edge of data.edgeAxes) {
    for (const basis of obbBasis) {
      const axis = cross(edge, basis)
      const length = Math.hypot(...axis)
      if (length < 1e-10) continue
      if (separated(scale(axis, 1 / length))) return false
    }
  }
  return true
}

/**
 * 凸多面体与 OBB 的穿透深度估计（m）：沿 SAT 各候选轴的重叠量最小值。
 * 0 = 未超过容差（分离或只是接触）。用于 V2.0-2B 接触规则中的“允许间隙 / 穿透容差”测量。
 */
export function convexObbPenetrationDepth(volume: ArmVolume, obb: OBB, tolerance = 0.0008): number {
  const data = convexSatData(volume)
  const obbBasis = obbAxes(obb)
  const delta = sub(obb.center, volume.center)
  let minimumOverlap = Number.POSITIVE_INFINITY
  const consider = (axis: Vec3): boolean => {
    let radiusA = 0
    for (const vertex of volume.vertices) radiusA = Math.max(radiusA, Math.abs(dot(sub(vertex, volume.center), axis)))
    let radiusB = 0
    for (let index = 0; index < 3; index += 1) {
      radiusB += obb.halfExtents[index] * Math.abs(dot(obbBasis[index], axis))
    }
    const overlap = radiusA + radiusB - Math.abs(dot(delta, axis))
    if (overlap <= tolerance) return false
    if (overlap < minimumOverlap) minimumOverlap = overlap
    return true
  }
  for (const axis of [...data.faceAxes, ...obbBasis]) {
    if (!consider(axis)) return 0
  }
  for (const edge of data.edgeAxes) {
    for (const basis of obbBasis) {
      const axis = cross(edge, basis)
      const length = Math.hypot(...axis)
      if (length < 1e-10) continue
      if (!consider(scale(axis, 1 / length))) return 0
    }
  }
  return Number.isFinite(minimumOverlap) ? minimumOverlap : 0
}

/** 凸多面体（世界系顶点）与 OBB 的 GJK 相交检测。 */
export function convexOverlapsOBB(volume: ArmVolume, obb: OBB): boolean {
  const obbRadius = Math.hypot(obb.halfExtents[0], obb.halfExtents[1], obb.halfExtents[2])
  if (vecDistanceSq(volume.center, obb.center) > (volume.radius + obbRadius) ** 2) return false
  const axes = obbAxes(obb)
  const { min: volumeMin, max: volumeMax } = convexBounds(volume)
  for (let axis = 0; axis < 3; axis += 1) {
    const obbHalf = Math.abs(axes[0][axis]) * obb.halfExtents[0]
      + Math.abs(axes[1][axis]) * obb.halfExtents[1]
      + Math.abs(axes[2][axis]) * obb.halfExtents[2]
    if (volumeMax[axis] < obb.center[axis] - obbHalf - 0.0008 || volumeMin[axis] > obb.center[axis] + obbHalf + 0.0008) return false
  }
  const gjk = gjkIntersects(
    (direction) => supportConvex(volume, direction),
    (direction) => supportOBB(obb, axes, direction),
    volume.center,
    obb.center,
  )
  // GJK 在高度细分/共面凸包上可能退化并过早分离；用独立 SAT 复核阴性结果。
  return gjk || (volume.satFallback === true && convexObbSatOverlaps(volume, obb))
}

function convexVolumeOverlaps(first: ArmVolume, second: ArmVolume): boolean {
  if (vecDistanceSq(first.center, second.center) > (first.radius + second.radius) ** 2) return false
  return gjkIntersects(
    (direction) => supportConvex(first, direction),
    (direction) => supportConvex(second, direction),
    first.center,
    second.center,
  )
}

function collider(id: string, kind: StaticCollider['kind'], center: Vec3, size: Vec3): StaticCollider {
  return { id, kind, ...makeOBB(center, size) }
}

/**
 * 传送带组碰撞体：皮带本体（台面→带面）与末端固定容器（台面→容器顶）。
 * 两者的 OBB 都带绕 Y 朝向四元数（随 `conveyor.yawDeg` 旋转），center/size 取自 `getConveyorFrame`；
 * 因此随传送带平移、旋转与宽度派生自动生效，yaw=0 时与旧版数值一致。
 */
export function buildConveyorColliders(cell: CellDefinition): StaticCollider[] {
  const frame = getConveyorFrame(cell)
  const conveyorBottom = cell.tableTopY
  const conveyor: StaticCollider = {
    id: 'conveyor',
    kind: 'conveyor',
    ...makeOBB(
      [frame.pivot[0], (conveyorBottom + frame.beltTopY) / 2, frame.pivot[2]],
      [frame.length, frame.beltTopY - conveyorBottom, frame.width],
      frame.quaternion,
    ),
  }
  const layout = getConveyorContainerLayout(cell)
  const container: StaticCollider = {
    id: 'container',
    kind: 'container',
    ...makeOBB(layout.center, layout.size, layout.quaternion),
  }
  return [conveyor, container]
}

/** 料箱碰撞体：内底与四面箱壁（随 bin.position 平移）。 */
export function buildBinColliders(cell: CellDefinition): StaticCollider[] {
  const [binW, binH, binD] = cell.bin.outer
  const wall = cell.bin.wall
  const floor = cell.bin.floor
  const baseX = cell.bin.position[0]
  const baseZ = cell.bin.position[2]
  const colliders: StaticCollider[] = [
    collider('bin-floor', 'bin', [baseX, cell.tableTopY + floor / 2, baseZ], [binW, floor, binD]),
  ]
  for (const side of [-1, 1]) {
    colliders.push(
      collider(
        `bin-wall-z-${side}`,
        'bin',
        [baseX, cell.tableTopY + binH / 2, baseZ + side * (binD / 2 - wall / 2)],
        [binW, binH, wall],
      ),
      collider(
        `bin-wall-x-${side}`,
        'bin',
        [baseX + side * (binW / 2 - wall / 2), cell.tableTopY + binH / 2, baseZ],
        [wall, binH, binD],
      ),
    )
  }
  return colliders
}

/** 作业单元的固定碰撞体：台面、传送带+容器、料箱、机器人安装座。 */
export function buildStaticColliders(cell: CellDefinition): StaticCollider[] {
  // V2.0-2A：地面静态碰撞体让落地工件 / 地面评估时机械臂仍受地面阻挡（不穿过地面）。
  // 物理世界的地面是中心 y=-0.1、半高 0.1（顶面 y=0）的 16 m × 16 m 静态盒，与此一致。
  const ground = collider('ground', 'ground', [0, -0.1, 0], [16, 0.2, 16])
  const colliders: StaticCollider[] = [
    collider(
      'table',
      'table',
      [cell.workbench.centerX, cell.tableTopY - cell.workbench.thickness / 2, 0],
      [cell.workbench.topSize[0], cell.workbench.thickness, cell.workbench.topSize[2]],
    ),
    ...buildConveyorColliders(cell),
    ...buildBinColliders(cell),
    ground,
  ]
  const base = cell.robotBase
  colliders.push(
    collider('pedestal-foot', 'pedestal', [base[0], cell.tableTopY + 0.014, base[2]], [0.43, 0.028, 0.43]),
    collider(
      'pedestal-column',
      'pedestal',
      [base[0], (cell.tableTopY + base[1]) / 2, base[2]],
      [0.25, Math.max(0.02, base[1] - cell.tableTopY), 0.25],
    ),
    collider('robot-base', 'robotBase', [base[0], base[1] + 0.18, base[2]], [0.36, 0.36, 0.36]),
  )
  return colliders
}

function worldPoint(robotBase: Vec3, local: Vec3): Vec3 {
  return [robotBase[0] + local[0], robotBase[1] + local[1], robotBase[2] + local[2]]
}

export function robotBaseTcp(frame: ReturnType<typeof forwardKinematics>, robotBase: Vec3): { position: Vec3; quaternion: Quat } {
  return {
    position: worldPoint(robotBase, frame.tcp.position),
    quaternion: frame.tcp.quaternion,
  }
}

/**
 * 连续点动/规划的确定性细分步数：同时限制关节角步长和下游最大线位移。
 * 线位移界由每个转动关节到其下游末端的距离上界计算，附加 0.20 m 外壳/夹持余量。
 */
export function armSweepStepCount(
  robot: RobotDefinition,
  from: readonly number[],
  to: readonly number[],
  maxRadStep = 0.012,
  maxLinearStep = 0.003,
): number {
  if (from.length !== robot.joints.length || to.length !== robot.joints.length) return 1
  if (![...from, ...to].every(Number.isFinite)) return 1
  let maxDelta = 0
  let travelBound = 0
  for (let index = 0; index < robot.joints.length; index += 1) {
    const delta = Math.abs(to[index] - from[index])
    maxDelta = Math.max(maxDelta, delta)
    let lever = 0.2 + Math.hypot(...robot.toolOffset)
    for (let downstream = index + 1; downstream < robot.joints.length; downstream += 1) {
      lever += Math.hypot(...robot.joints[downstream].offset)
    }
    for (const passive of robot.passiveJoints ?? []) lever += Math.hypot(...passive.offset)
    travelBound += delta * lever
  }
  return Math.max(1, Math.ceil(maxDelta / maxRadStep), Math.ceil(travelBound / maxLinearStep))
}

/* -------------------------------------------------------------------------- */
/* 四套机械臂的精细碰撞外形：与 robotRig 的轮廓/厚度同源                          */
/* -------------------------------------------------------------------------- */

interface CollisionPartTemplate {
  id: string
  /** 该部件局部坐标所依附的关节（链下标，关节旋转后坐标系）。 */
  frame: number
  vertices: Vec3[]
  center: Vec3
  radius: number
  outline: Vec2[]
  structuralSeam?: boolean
  contactRole?: 'fingerPad'
  /** 复杂线缆凸包需要独立 SAT 复核 GJK 阴性；简单零件不重复付出这部分成本。 */
  satFallback?: boolean
}

function localCenterAndRadius(vertices: readonly Vec3[]): { center: Vec3; radius: number } {
  let minX = Infinity
  let minY = Infinity
  let minZ = Infinity
  let maxX = -Infinity
  let maxY = -Infinity
  let maxZ = -Infinity
  for (const [x, y, z] of vertices) {
    minX = Math.min(minX, x)
    maxX = Math.max(maxX, x)
    minY = Math.min(minY, y)
    maxY = Math.max(maxY, y)
    minZ = Math.min(minZ, z)
    maxZ = Math.max(maxZ, z)
  }
  const center: Vec3 = [(minX + maxX) / 2, (minY + maxY) / 2, (minZ + maxZ) / 2]
  let radius = 0
  for (const vertex of vertices) radius = Math.max(radius, Math.hypot(
    vertex[0] - center[0],
    vertex[1] - center[1],
    vertex[2] - center[2],
  ))
  return { center, radius }
}

function makeTemplatePart(id: string, frame: number, vertices: Vec3[]): CollisionPartTemplate {
  const { center, radius } = localCenterAndRadius(vertices)
  return {
    id,
    frame,
    vertices,
    center,
    radius,
    outline: convexHull2(vertices.map(([x, y]) => [x, y] as const)),
  }
}

function boxVertices(center: Vec3, half: Vec3): Vec3[] {
  const vertices: Vec3[] = []
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      for (const sz of [-1, 1]) {
        vertices.push([
          center[0] + sx * half[0],
          center[1] + sy * half[1],
          center[2] + sz * half[2],
        ])
      }
    }
  }
  return vertices
}

function makeBoxPart(id: string, frame: number, center: Vec3, half: Vec3): CollisionPartTemplate {
  return makeTemplatePart(id, frame, boxVertices(center, half))
}

const ROUNDED_BOX_DIRECTIONS: readonly Vec3[] = (() => {
  const raw: Vec3[] = [
    [1, 0, 0], [0, 1, 0], [0, 0, 1],
    [1, 1, 0], [1, 0, 1], [0, 1, 1],
    [2, 1, 0], [1, 2, 0], [2, 0, 1], [1, 0, 2], [0, 2, 1], [0, 1, 2],
    [1, 1, 1], [2, 1, 1], [1, 2, 1], [1, 1, 2],
  ]
  return raw.map((direction) => {
    const length = Math.hypot(direction[0], direction[1], direction[2])
    return [direction[0] / length, direction[1] / length, direction[2] / length] as Vec3
  })
})()

/**
 * 圆角盒的凸包顶点采样：内盒（各半轴减去 r）与采样球面的 Minkowski 和的凸包近似。
 * 用于与 RoundedBoxGeometry 的腕节/夹爪安装块对齐 —— 直接拿尖角 OBB 会把边界算小 10° 以上。
 */
function roundedBoxVertices(center: Vec3, half: Vec3, radius: number): Vec3[] {
  const r = Math.min(radius, half[0], half[1], half[2])
  const vertices: Vec3[] = []
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      for (const sz of [-1, 1]) {
        const inner: Vec3 = [
          center[0] + sx * (half[0] - r),
          center[1] + sy * (half[1] - r),
          center[2] + sz * (half[2] - r),
        ]
        const sign: Vec3 = [sx, sy, sz]
        for (const direction of ROUNDED_BOX_DIRECTIONS) {
          vertices.push([
            inner[0] + direction[0] * sign[0] * r,
            inner[1] + direction[1] * sign[1] * r,
            inner[2] + direction[2] * sign[2] * r,
          ])
        }
      }
    }
  }
  return vertices
}

function makeRoundedBoxPart(
  id: string,
  frame: number,
  center: Vec3,
  half: Vec3,
  radius: number,
): CollisionPartTemplate {
  return makeTemplatePart(id, frame, roundedBoxVertices(center, half, radius))
}

/** 沿线采样球体的凸包近似；用于突出主壳的线缆和分段圆管。 */
function makeTubePart(id: string, frame: number, points: readonly Vec3[], radius: number): CollisionPartTemplate {
  const vertices: Vec3[] = []
  for (const point of points) {
    for (const direction of ROUNDED_BOX_DIRECTIONS) {
      vertices.push([
        point[0] + direction[0] * radius,
        point[1] + direction[1] * radius,
        point[2] + direction[2] * radius,
      ])
    }
  }
  const part = makeTemplatePart(id, frame, vertices)
  part.satFallback = true
  return part
}

function makeTorusYParts(id: string, frame: number, y: number, major: number, tube: number, segments = 16): CollisionPartTemplate[] {
  const parts: CollisionPartTemplate[] = []
  for (let index = 0; index < segments; index += 1) {
    const a0 = (index / segments) * Math.PI * 2
    const a1 = ((index + 1) / segments) * Math.PI * 2
    parts.push(makeTubePart(id, frame, [
      [Math.cos(a0) * major, y, Math.sin(a0) * major],
      [Math.cos(a1) * major, y, Math.sin(a1) * major],
    ], tube))
  }
  return parts
}

function makePolygonPrismPart(
  id: string,
  frame: number,
  polygon: readonly Vec2[],
  zHalf: number,
): CollisionPartTemplate {
  const vertices: Vec3[] = []
  for (const z of [-zHalf, zHalf]) {
    for (const [x, y] of polygon) vertices.push([x, y, z])
  }
  return makeTemplatePart(id, frame, vertices)
}

/** 沿局部 X 轴的圆柱（多面棱柱外包络）。半径按 1/cos(π/n) 取外接圆，保证不漏检。 */
function makeCylinderXPart(
  id: string,
  frame: number,
  x0: number,
  x1: number,
  radius: number,
  segments = 14,
  yOffset = 0,
  zOffset = 0,
): CollisionPartTemplate {
  const outerRadius = radius / Math.cos(Math.PI / segments)
  const vertices: Vec3[] = []
  for (const x of [x0, x1]) {
    for (let index = 0; index < segments; index += 1) {
      const angle = (index / segments) * Math.PI * 2
      vertices.push([x, yOffset + Math.cos(angle) * outerRadius, zOffset + Math.sin(angle) * outerRadius])
    }
  }
  return makeTemplatePart(id, frame, vertices)
}

/** 沿局部 Z 轴的圆柱凸包，用于肘/腕俯仰关节鼓包；坐标与 robotRig 的 pivot 一致。 */
function makeCylinderZPart(
  id: string,
  frame: number,
  z0: number,
  z1: number,
  radius: number,
  xOffset = 0,
  yOffset = 0,
  segments = 24,
): CollisionPartTemplate {
  const outerRadius = radius / Math.cos(Math.PI / segments)
  const vertices: Vec3[] = []
  for (const z of [z0, z1]) {
    for (let index = 0; index < segments; index += 1) {
      const angle = (index / segments) * Math.PI * 2
      vertices.push([xOffset + Math.cos(angle) * outerRadius, yOffset + Math.sin(angle) * outerRadius, z])
    }
  }
  return makeTemplatePart(id, frame, vertices)
}

/** 沿局部 Y 轴的圆柱/圆台凸包，用于固定基座和 J1 转台。 */
function makeFrustumYPart(
  id: string,
  frame: number,
  y0: number,
  y1: number,
  radiusBottom: number,
  radiusTop: number,
  segments = 32,
  xOffset = 0,
  zOffset = 0,
): CollisionPartTemplate {
  const outerBottom = radiusBottom / Math.cos(Math.PI / segments)
  const outerTop = radiusTop / Math.cos(Math.PI / segments)
  const vertices: Vec3[] = []
  for (const [y, radius] of [[y0, outerBottom], [y1, outerTop]] as const) {
    for (let index = 0; index < segments; index += 1) {
      const angle = (index / segments) * Math.PI * 2
      vertices.push([xOffset + Math.cos(angle) * radius, y, zOffset + Math.sin(angle) * radius])
    }
  }
  return makeTemplatePart(id, frame, vertices)
}

function addShoulderHousingParts(parts: CollisionPartTemplate[], frame: number, shoulderY: number, t: number): void {
  parts.push(makeCylinderZPart('turret', frame, -0.12 * t, 0.12 * t, 0.092 * t, 0, shoulderY))
  for (const side of [-1, 1]) {
    parts.push(
      makeCylinderZPart('turret', frame, side * 0.129 * t - 0.006 * t, side * 0.129 * t + 0.006 * t, 0.091 * t, 0, shoulderY),
      makeCylinderZPart('turret', frame, side * 0.146 * t - 0.013 * t, side * 0.146 * t + 0.013 * t, 0.063 * t, 0, shoulderY),
      makeCylinderZPart('turret', frame, side * 0.163 * t - 0.006 * t, side * 0.163 * t + 0.006 * t, 0.027 * t, 0, shoulderY),
    )
  }
}

function addElbowHousingParts(parts: CollisionPartTemplate[], id: string, frame: number, x: number, t: number): void {
  parts.push(makeCylinderZPart(id, frame, -0.112 * t, 0.112 * t, 0.077 * t, x))
  for (const side of [-1, 1]) {
    parts.push(
      makeCylinderZPart(id, frame, side * 0.106 * t - 0.0055 * t, side * 0.106 * t + 0.0055 * t, 0.0775 * t, x),
      makeCylinderZPart(id, frame, side * 0.126 * t - 0.014 * t, side * 0.126 * t + 0.014 * t, 0.057 * t, x),
      makeCylinderZPart(id, frame, side * 0.145 * t - 0.0065 * t, side * 0.145 * t + 0.0065 * t, 0.024 * t, x),
    )
  }
}

function addWristPitchHousingParts(parts: CollisionPartTemplate[], id: string, frame: number, x: number, t: number): void {
  parts.push(makeCylinderZPart(id, frame, -0.07 * t, 0.07 * t, 0.052 * t, x))
  for (const side of [-1, 1]) {
    parts.push(
      makeCylinderZPart(id, frame, side * 0.074 * t - 0.0045 * t, side * 0.074 * t + 0.0045 * t, 0.0515 * t, x),
      makeCylinderZPart(id, frame, side * 0.083 * t - 0.011 * t, side * 0.083 * t + 0.011 * t, 0.037 * t, x),
      makeCylinderZPart(id, frame, side * 0.099 * t - 0.006 * t, side * 0.099 * t + 0.006 * t, 0.017 * t, x),
    )
  }
}

function offsetProfile(
  profile: readonly (readonly [number, number])[],
  sx: number,
  thickness: number,
  bevel: number,
): Vec2[] {
  const scaled = profile.map(([x, y]) => [x * sx, y * thickness] as Vec2)
  const hull = convexHull2(scaled)
  // 与 ExtrudeGeometry 的 bevelSize (=0.8 * bevel) 对齐，另加 1.5 mm 接触安全边。
  return inflateConvexPolygon(hull, bevel * 0.8 + 0.0015)
}

const collisionTemplateCache = new WeakMap<RobotDefinition, CollisionPartTemplate[]>()
const gripperTemplateCache = new WeakMap<RobotDefinition, { aperture: number; parts: CollisionPartTemplate[] }>()

function buildCollisionTemplate(robot: RobotDefinition): CollisionPartTemplate[] {
  const cached = collisionTemplateCache.get(robot)
  if (cached) return cached
  const parts: CollisionPartTemplate[] = []
  const profileScale = linkProfileScale(robot)
  const upperLength = Math.hypot(...robot.joints[2].offset)
  const forearmLength = Math.hypot(...(robot.passiveJoints?.[0].offset ?? robot.joints[3].offset))
  const upperSx = upperLength / BASE6R.upper
  const forearmSx = forearmLength / BASE6R.forearm
  const upperThickness = profileScale.upperThickness
  const forearmThickness = profileScale.forearmThickness

  // 固定基座属于 frame=-1，绝不随 J1 转动；旧版仅靠忽略 robot-base 放行自穿模。
  parts.push(
    makeFrustumYPart('base', -1, 0, 0.024, 0.178, 0.174),
    makeFrustumYPart('base', -1, 0.0235, 0.0345, 0.1635, 0.1635),
    makeFrustumYPart('base', -1, 0.031, 0.157, 0.139, 0.111),
    makeFrustumYPart('base', -1, 0.034, 0.046, 0.138, 0.138),
    makeFrustumYPart('base', -1, 0.146, 0.16, 0.113, 0.113),
    makeRoundedBoxPart('base', -1, [0, 0.104, 0.127], [0.054, 0.017, 0.004], 0.004),
  )

  // J1 转台和肩壳使用 frame=0（J1 旋转后、J2 旋转前），肩壳不能错误跟随大臂俯仰。
  const shoulderY = robot.joints[1].offset[1]
  const turretT = robot.family === '7r' ? 0.94 : upperThickness
  const lift = shoulderY - BASE6R.shoulderY
  const yokeY = shoulderY - 0.061
  parts.push(
    makeFrustumYPart('turret', 0, 0.1605, 0.1935, 0.123, 0.118),
    ...makeTorusYParts('turret', 0, 0.194, 0.11 * turretT, 0.0045 * turretT),
    makeFrustumYPart('turret', 0, 0.193, 0.245 + lift, 0.108 * turretT, 0.094 * turretT),
    makeRoundedBoxPart('turret', 0, [0, yokeY, 0], [0.125 * turretT, 0.06, 0.1025 * turretT], 0.042),
    makeFrustumYPart('turret', 0, shoulderY - 0.02, shoulderY, 0.083 * turretT, 0.07 * turretT),
  )
  for (const side of [-1, 1]) {
    parts.push(makeRoundedBoxPart(
      'turret',
      0,
      [side * 0.131 * turretT, yokeY + 0.003, 0],
      [0.006 * turretT, 0.033, 0.065 * turretT],
      0.005,
    ))
  }
  addShoulderHousingParts(parts, 0, shoulderY, robot.family === '7r' ? 0.9 : upperThickness)

  parts.push(
    makePolygonPrismPart(
      'upperArm',
      1,
      offsetProfile(UPPER_ARM_PROFILE, upperSx, upperThickness, 0.014 * upperThickness),
      0.068 * upperThickness,
    ),
    makePolygonPrismPart(
      'forearm',
      2,
      offsetProfile(FOREARM_PROFILE, forearmSx, forearmThickness, 0.012 * forearmThickness),
      0.055 * forearmThickness,
    ),
  )
  addElbowHousingParts(parts, 'upperArm', 1, upperLength, robot.family === '7r' ? 0.88 : upperThickness)

  const upperT = upperThickness
  const forearmT = forearmThickness
  parts.push(
    makeRoundedBoxPart('upperArm', 1, [0.045 * upperSx, -0.083 * upperT, 0], [0.055 * upperSx, 0.018 * upperT, 0.039 * upperT], 0.01 * upperT),
    makeBoxPart('upperArm', 1, [0.045 * upperSx, -0.103 * upperT, 0], [0.035 * upperSx, 0.003 * upperT, 0.029 * upperT]),
    makeTubePart('upperArm', 1, [
      [0.076 * upperSx, -0.061 * upperT, 0.061 * upperT],
      [0.135 * upperSx, -0.089 * upperT, 0.069 * upperT],
      [0.235 * upperSx, -0.076 * upperT, 0.069 * upperT],
      [0.335 * upperSx, -0.05 * upperT, 0.065 * upperT],
    ], 0.011 * upperT),
    makeRoundedBoxPart('forearm', 2, [0.115 * forearmSx, -0.061 * forearmT, 0], [0.0375 * forearmSx, 0.013 * forearmT, 0.031 * forearmT], 0.008 * forearmT),
    makeTubePart('forearm', 2, [
      [0.062 * forearmSx, 0.058 * forearmT, 0.05 * forearmT],
      [0.14 * forearmSx, 0.071 * forearmT, 0.055 * forearmT],
      [0.24 * forearmSx, 0.058 * forearmT, 0.053 * forearmT],
      [0.31 * forearmSx, 0.04 * forearmT, 0.05 * forearmT],
    ], 0.0085 * forearmT),
  )
  for (const side of [-1, 1]) {
    parts.push(
      makeRoundedBoxPart('upperArm', 1, [0.18 * upperSx, 0, side * 0.071 * upperT], [0.085 * upperSx, 0.014 * upperT, 0.003 * upperT], 0.003 * upperT),
      makeBoxPart('upperArm', 1, [0.18 * upperSx, 0.036 * upperT, side * 0.074 * upperT], [0.055 * upperSx, 0.0025 * upperT, 0.002 * upperT]),
      makeRoundedBoxPart('forearm', 2, [0.17 * forearmSx, 0, side * 0.057 * forearmT], [0.061 * forearmSx, 0.0115 * forearmT, 0.003 * forearmT], 0.003 * forearmT),
      makeBoxPart('forearm', 2, [0.17 * forearmSx, 0.03 * forearmT, side * 0.06 * forearmT], [0.033 * forearmSx, 0.0025 * forearmT, 0.002 * forearmT]),
    )
    for (const x of [0.117, 0.243]) {
      parts.push(makeCylinderZPart('upperArm', 1, side * 0.075 * upperT - 0.0035 * upperT, side * 0.075 * upperT + 0.0035 * upperT, 0.006 * upperT, x * upperSx))
    }
    for (const x of [0.12, 0.226]) {
      parts.push(makeCylinderZPart('forearm', 2, side * 0.061 * forearmT - 0.0035 * forearmT, side * 0.061 * forearmT + 0.0035 * forearmT, 0.0055 * forearmT, x * forearmSx))
    }
  }

  if (robot.family === '3r-level') {
    // 被动腕壳挂在 passivePivot（J3/前臂坐标系），不随调平腕反转；旧版把它放在 frame=3，
    // 会让可见腕壳与碰撞体在 J2/J3 非零时转向不一致。
    const hubT = upperThickness
    parts.push(
      makeCylinderZPart('forearm', 2, -0.058 * hubT, 0.058 * hubT, 0.052 * hubT, forearmLength),
      makeBoxPart('forearm', 2, [forearmLength, 0.058 * hubT, 0], [0.009, 0.015, 0.025]),
    )
    for (const side of [-1, 1]) {
      parts.push(
        makeCylinderZPart('forearm', 2, side * 0.064 * hubT - 0.005 * hubT, side * 0.064 * hubT + 0.005 * hubT, 0.053 * hubT, forearmLength),
        makeCylinderZPart('forearm', 2, side * 0.076 * hubT - 0.007, side * 0.076 * hubT + 0.007, 0.028 * hubT, forearmLength),
      )
    }
    // 被动调平拉杆与横梁（此前完全不在碰撞体内，会直接穿过台面/工件）。
    // 与腕心同属一个被动腕连杆组：共享关节附近的重叠按关节鼓包遮挡处理。
    for (const z of [0.074 * upperThickness, 0.108 * upperThickness]) {
      parts.push(makeCylinderXPart('wrist', 3, -0.32, -0.02, 0.0075 * upperThickness + 0.001, 10, 0, z))
    }
    parts.push(
      makeBoxPart('wrist', 3, [-0.315, 0, 0.091 * upperThickness], [0.017, 0.024, 0.019]),
      makeBoxPart('wrist', 3, [-0.03, 0, 0.091 * upperThickness], [0.016, 0.015, 0.019]),
      makeBoxPart('wrist', 3, [-0.18, 0, 0.091 * upperThickness], [0.01, 0.012, 0.019]),
    )
  } else if (robot.family === '7r') {
    const thirdPitchSx = Math.hypot(...robot.joints[4].offset) / 0.16
    const rollLinkSx = Math.hypot(...robot.joints[5].offset) / 0.09
    const toolLinkSx = Math.hypot(...robot.joints[6].offset) / BASE6R.pitch
    parts.push(
      makeBoxPart('wrist', 3, [0.076 * thirdPitchSx, 0, 0], [0.064 * thirdPitchSx, 0.052, 0.042]),
      makeCylinderXPart('wrist', 4, 0.002 * rollLinkSx, 0.086 * rollLinkSx, 0.046, 14),
      makeRoundedBoxPart(
        'toolLink',
        5,
        [0.048 * toolLinkSx, 0, 0],
        [0.0325 * toolLinkSx, 0.03 * 0.82, 0.045 * 0.82],
        0.017 * 0.82,
      ),
      makeBoxPart(
        'toolLink',
        5,
        [0.048 * toolLinkSx, 0.0325 * 0.82, 0],
        [0.016 * toolLinkSx, 0.002 * 0.82, 0.024 * 0.82],
      ),
    )
    addElbowHousingParts(parts, 'forearm', 2, forearmLength, 0.72)
    addWristPitchHousingParts(parts, 'wrist', 4, Math.hypot(...robot.joints[5].offset), 0.85)
  } else {
    const wristRollSx = Math.hypot(...robot.joints[4].offset) / BASE6R.wrist
    const wristLinkSx = Math.hypot(...robot.joints[5].offset) / BASE6R.pitch
    // 腕筒按渲染中的两段阶梯圆柱建模；前段从 J4 轴心开始（藏在 forearm 内的那段不作为碰撞体）。
    parts.push(
      makeCylinderXPart('wristRoll', 3, 0, 0.0325 * wristRollSx, 0.064 * upperThickness, 16),
      makeCylinderXPart(
        'wristRoll',
        3,
        0.0235 * wristRollSx,
        0.0985 * wristRollSx,
        0.055 * upperThickness,
        16,
      ),
      makeRoundedBoxPart(
        'wristLink',
        4,
        [0.048 * wristLinkSx, 0, 0],
        [0.0325 * wristLinkSx, 0.03 * upperThickness, 0.045 * upperThickness],
        0.017 * upperThickness,
      ),
      makeBoxPart(
        'wristLink',
        4,
        [0.048 * wristLinkSx, 0.0325 * upperThickness, 0],
        [0.016 * wristLinkSx, 0.002 * upperThickness, 0.024 * upperThickness],
      ),
    )
    addWristPitchHousingParts(parts, 'wristRoll', 3, Math.hypot(...robot.joints[4].offset), upperThickness)
  }

  collisionTemplateCache.set(robot, parts)
  return parts
}

function postRotationQuaternion(fk: ReturnType<typeof forwardKinematics>, jointIndex: number): Quat {
  return fk.chain[jointIndex + 1]?.quaternion ?? fk.tcp.quaternion
}

/**
 * 平行夹爪的分件凸体。 palm / 导轨 / 法兰 / 两根手指分别建模，
 * 不再用一个覆盖两指之间空腔的实心 OBB；所有中心均相对 TCP，和 addFlangeAndGripper 一致。
 */
function buildGripperCollisionTemplate(robot: RobotDefinition, aperture: number): CollisionPartTemplate[] {
  const a = Math.min(1, Math.max(0, aperture))
  const cached = gripperTemplateCache.get(robot)
  if (cached?.aperture === a) return cached.parts
  const parts: CollisionPartTemplate[] = []
  const toolLength = Math.hypot(...robot.toolOffset)
  const mountX = toolLength - BASE6R.tool
  if (mountX > 1e-4) {
    const center = (0.008 + mountX) / 2 - toolLength
    const length = mountX + 0.032
    const adapter = makeCylinderXPart('gripper', 0, center - length / 2, center + length / 2, 0.04, 20)
    adapter.structuralSeam = true
    parts.push(adapter)
  }
  const flange = makeCylinderXPart('gripper', 0, -0.126, -0.092, 0.048, 24)
  const flangeRing = makeCylinderXPart('gripper', 0, -0.1015, -0.0925, 0.0525, 24)
  flange.structuralSeam = true
  flangeRing.structuralSeam = true
  parts.push(
    flange,
    flangeRing,
    makeRoundedBoxPart('gripper', 0, [-0.073, 0, 0], [0.024, 0.047, 0.074], 0.014),
    makeRoundedBoxPart('gripper', 0, [-0.041, 0.043, 0], [0.009, 0.008, 0.08], 0.004),
    makeRoundedBoxPart('gripper', 0, [-0.04, -0.043, 0], [0.008, 0.009, 0.08], 0.004),
  )
  for (const side of [-1, 1]) {
    parts.push(
      makeRoundedBoxPart('gripper', 0, [-0.067, 0.051, side * 0.055], [0.02, 0.012, 0.009], 0.004),
      makeFrustumYPart('gripper', 0, 0.0605, 0.0675, 0.0075, 0.0075, 16, -0.067, side * 0.055),
      makeFrustumYPart('gripper', 0, 0.045, 0.053, 0.004, 0.004, 12, -0.095, side * 0.055),
    )
  }

  const half = robot.gripper.closedHalfSpan + a * robot.gripper.openTravel
  for (const side of [-1, 1]) {
    const bodyVertices = [
      ...roundedBoxVertices([-0.02, 0, side * half], [0.022, 0.022, 0.009], 0.006),
      ...roundedBoxVertices([-0.027, 0, side * (half + 0.0045)], [0.015, 0.028, 0.0135], 0.006),
    ]
    parts.push(makeTemplatePart('gripper', 0, bodyVertices))
    const pad = makeRoundedBoxPart('gripper', 0, [-0.014, 0, side * half - side * 0.0115], [0.017, 0.015, 0.003], 0.0025)
    pad.contactRole = 'fingerPad'
    parts.push(pad)
  }
  gripperTemplateCache.set(robot, { aperture: a, parts })
  return parts
}

interface CollisionFrame extends ArmVolumeLinkFrame {
  axes: [Vec3, Vec3, Vec3]
  rotation: Quaternion
}

function collisionFrame(origin: Vec3, quaternion: Quat): CollisionFrame {
  const rotation = quatFromTuple(quaternion)
  return { origin, quaternion, rotation, axes: quaternionAxes(rotation) }
}

function transformPoint([x, y, z]: Vec3, frame: CollisionFrame, out: Vec3 = [0, 0, 0]): Vec3 {
  const { origin, rotation: { x: qx, y: qy, z: qz, w: qw } } = frame
  // Match Vector3.applyQuaternion's arithmetic at calibrated hinge boundaries.
  const tx = 2 * (qy * z - qz * y)
  const ty = 2 * (qz * x - qx * z)
  const tz = 2 * (qx * y - qy * x)
  out[0] = origin[0] + (x + qw * tx + qy * tz - qz * ty)
  out[1] = origin[1] + (y + qw * ty + qz * tx - qx * tz)
  out[2] = origin[2] + (z + qw * tz + qx * ty - qy * tx)
  return out
}

class TransformedPart implements ArmVolume {
  readonly type = 'convex'
  readonly center: Vec3
  private worldVertices?: Vec3[]
  private worldOutline?: Vec3[]
  linkFrame?: CollisionFrame
  seamIgnoreIds?: readonly string[]

  constructor(readonly part: CollisionPartTemplate, readonly partFrame: CollisionFrame) {
    this.center = transformPoint(part.center, partFrame)
  }
  get id() { return this.part.id }
  get frameIndex() { return this.part.frame }
  get radius() { return this.part.radius }
  get satFallback() { return this.part.satFallback }
  get contactRole() { return this.part.contactRole }
  get vertices() { return this.worldVertices ??= this.part.vertices.map((point) => transformPoint(point, this.partFrame)) }
  get outline() {
    return this.worldOutline ??= this.part.outline.map(([x, y]) => transformPoint([x, y, 0], this.partFrame))
  }
}

/**
 * 当前关节角下的精细连杆凸包（与渲染轮廓同源）+ 1 个随开度变化的夹爪凸包（世界系）。
 * 每个凸包都带 `linkFrame`（连杆起点关节的旋转后世界系）与 `outline`（中平面轮廓）。
 */
export function robotArmVolumes(
  robot: RobotDefinition,
  cell: CellDefinition,
  joints: readonly number[],
  aperture: number,
): ArmVolume[] {
  const fk = forwardKinematics(robot, joints)
  const chain = fk.chain
  const volumes: ArmVolume[] = []
  const linkById = new Map(robot.linkVolumes.map((link) => [link.id, link]))
  const frameCache = new Map<number, CollisionFrame>()
  const getFrame = (index: number): CollisionFrame => {
    let frame = frameCache.get(index)
    if (!frame) {
      frame = index < 0
        ? collisionFrame(cell.robotBase, IDENTITY_QUAT)
        : collisionFrame(worldPoint(cell.robotBase, chain[index].position), postRotationQuaternion(fk, index))
      frameCache.set(index, frame)
    }
    return frame
  }

  for (const part of buildCollisionTemplate(robot)) {
    const volume = new TransformedPart(part, getFrame(part.frame))
    const link = linkById.get(part.id)
    if (link) volume.linkFrame = getFrame(link.from)
    volumes.push(volume)
  }

  const tcp = robotBaseTcp(fk, cell.robotBase)
  const toolFrame = collisionFrame(tcp.position, tcp.quaternion)
  for (const part of buildGripperCollisionTemplate(robot, aperture)) {
    const seamIgnoreIds = part.structuralSeam
      ? robot.family === '3r-level'
        ? ['wrist', 'forearm']
        : robot.family === '7r'
          ? ['toolLink']
          : ['wristLink']
      : undefined
    const volume = new TransformedPart(part, toolFrame)
    volume.seamIgnoreIds = seamIgnoreIds
    volumes.push(volume)
  }
  return volumes
}

function volumeHitsOBB(volume: ArmVolume, obb: OBB): boolean {
  return convexOverlapsOBB(volume, obb)
}

/** 夹持中的工件随 TCP 位姿刚性运动；抓取时记录的工具/工件相对姿态在此处逆变换回来。 */
export function carriedOBB(
  robot: RobotDefinition,
  cell: CellDefinition,
  joints: readonly number[],
  attachment: CarriedAttachment,
): OBB {
  const fk = forwardKinematics(robot, joints)
  const tcp = robotBaseTcp(fk, cell.robotBase)
  const relative = quatFromTuple(attachment.pickToolQuaternion).invert().multiply(quatFromTuple(attachment.pickObjectQuaternion))
  const current = quatFromTuple(tcp.quaternion).multiply(relative)
  return makeOBB(tcp.position, assetDefinition(attachment.instance.kind).dims, quatToTuple(current))
}

function volumeCollision(first: ArmVolume, second: ArmVolume): boolean {
  return convexVolumeOverlaps(first, second)
}

function projectedOutline(volume: ArmVolume, frame: ArmVolumeLinkFrame, axisX: Vec3, axisY: Vec3): Vec2[] {
  return convexHull2(
    volume.vertices.map((point) => {
      const offset = sub(point, frame.origin)
      return [dot(offset, axisX), dot(offset, axisY)] as Vec2
    }),
  )
}

interface AdjacentHinge {
  hostId: string
  childId: string
  jointIndex: number
  clearanceRadius: number
}

function adjacentHinge(firstId: string, secondId: string, robot: RobotDefinition): AdjacentHinge | null {
  const first = robot.linkVolumes.find((link) => link.id === firstId)
  const second = robot.linkVolumes.find((link) => link.id === secondId)
  if (!first || !second) return null
  let hostId = ''
  let childId = ''
  let jointIndex = -1
  if (first.to === second.from) {
    hostId = first.id
    childId = second.id
    jointIndex = first.to
  } else if (second.to === first.from) {
    hostId = second.id
    childId = first.id
    jointIndex = second.to
  }
  if (jointIndex < 0) return null
  const clearanceRadius = jointHousingRadius(robot, jointIndex)
  return clearanceRadius > 0 ? { hostId, childId, jointIndex, clearanceRadius } : null
}

/**
 * 自碰撞对：按连杆（id）分组检查全部凸包。
 * - 非相邻/滚转关节相邻：三维 GJK 凸体相交；
 * - 共享俯仰关节（Z 轴铰接）：在关节平面内做二维凸包裁剪，并只把伸出
 *   关节鼓包容径 R 的交集计为可见穿模。这样既不会把轴心处的正常结构搭接误报为碰撞，
 *   也不会允许超过真实轮廓折叠边界的大臂/小臂外壳互穿（边界由 audit-self-collision.ts 输出）。
 */
interface VolumeGroup {
  id: string
  volumes: ArmVolume[]
  center: Vec3
  radius: number
}

function volumeGroupsById(volumes: readonly ArmVolume[]): VolumeGroup[] {
  const groups: VolumeGroup[] = []
  const groupById = new Map<string, VolumeGroup>()
  for (const volume of volumes) {
    let group = groupById.get(volume.id)
    if (!group) {
      group = { id: volume.id, volumes: [], center: [0, 0, 0], radius: 0 }
      groupById.set(volume.id, group)
      groups.push(group)
    }
    group.volumes.push(volume)
  }
  for (const group of groups) {
    // 各凸包已有中心/外接半径；组包围球不必再遍历全部顶点或计算 AABB。
    group.center = group.volumes.reduce((sum, volume) => add(sum, volume.center), [0, 0, 0] as Vec3)
    group.center = scale(group.center, 1 / group.volumes.length)
    for (const volume of group.volumes) {
      group.radius = Math.max(group.radius, Math.hypot(...sub(volume.center, group.center)) + volume.radius)
    }
  }
  return groups
}

function groupMayOverlapOBB(group: VolumeGroup, obb: OBB): boolean {
  const obbRadius = Math.hypot(...obb.halfExtents)
  return vecDistanceSq(group.center, obb.center) <= (group.radius + obbRadius) ** 2
}

export function armSelfHits(volumes: ArmVolume[], robot?: RobotDefinition, stopAtFirst = false): ArmCollisionHit[] {
  const hits: ArmCollisionHit[] = []
  if (volumes.length === 0) return hits

  if (!robot || robot.linkVolumes.length === 0) {
    const byId = new Map(volumes.map((volume) => [volume.id, volume]))
    const upper = byId.get('upperArm')
    const wrist = byId.get('wrist')
    const gripper = byId.get('gripper')
    if (upper && wrist && volumeCollision(upper, wrist)) {
      hits.push({ source: upper.id, targetId: wrist.id, targetKind: 'self' })
    }
    if (upper && gripper && volumeCollision(upper, gripper)) {
      hits.push({ source: upper.id, targetId: gripper.id, targetKind: 'self' })
    }
    return hits
  }

  return groupSelfHits(volumeGroupsById(volumes), robot, stopAtFirst)
}

function groupSelfHits(groups: VolumeGroup[], robot: RobotDefinition, stopAtFirst: boolean): ArmCollisionHit[] {
  const hits: ArmCollisionHit[] = []
  for (let i = 0; i < groups.length; i += 1) {
    for (let j = i + 1; j < groups.length; j += 1) {
      const first = groups[i]
      const second = groups[j]
      // 固定基座与同轴 J1 轴承的相对形状不随 yaw 改变，属于固定装配关系。
      if ((first.id === 'base' && second.id === 'turret') || (first.id === 'turret' && second.id === 'base')) continue
      if (vecDistanceSq(first.center, second.center) > (first.radius + second.radius) ** 2) continue
      const hinge = adjacentHinge(first.id, second.id, robot)
      if (hinge) {
        const host = hinge.hostId === first.id ? first : second
        const child = hinge.hostId === first.id ? second : first
        const hostFrame = host.volumes.find((volume) => volume.frameIndex === hinge.jointIndex - 1)?.partFrame
          ?? host.volumes.find((volume) => volume.linkFrame)?.linkFrame
        const childFrame = child.volumes.find((volume) => volume.linkFrame)?.linkFrame
        if (hostFrame && childFrame) {
          const hostOrigin = hostFrame.origin
          const [axisX, axisY, axisZ] = 'axes' in hostFrame
            ? (hostFrame as CollisionFrame).axes
            : quaternionAxes(quatFromTuple(hostFrame.quaternion))
          const jointOffset = sub(childFrame.origin, hostOrigin)
          const jointCenter: Vec2 = [dot(jointOffset, axisX), dot(jointOffset, axisY)]
          let collides = false
          const zCache = new Map<ArmVolume, [number, number]>()
          const outlineCache = new Map<ArmVolume, Vec2[]>()
          const zRange = (volume: ArmVolume): [number, number] => {
            let range = zCache.get(volume)
            if (!range) {
              let min = Infinity
              let max = -Infinity
              for (const vertex of volume.vertices) {
                const value = dot(sub(vertex, hostOrigin), axisZ)
                min = Math.min(min, value)
                max = Math.max(max, value)
              }
              range = [min, max]
              zCache.set(volume, range)
            }
            return range
          }
          const projected = (volume: ArmVolume): Vec2[] => {
            let outline = outlineCache.get(volume)
            if (!outline) {
              outline = projectedOutline(volume, hostFrame, axisX, axisY)
              outlineCache.set(volume, outline)
            }
            return outline
          }
          for (const firstVolume of host.volumes) {
            for (const secondVolume of child.volumes) {
              if (vecDistanceSq(firstVolume.center, secondVolume.center) > (firstVolume.radius + secondVolume.radius) ** 2) continue
              const firstZ = zRange(firstVolume)
              const secondZ = zRange(secondVolume)
              // 二维截面包围盒只在两段实际占据相同轴向范围时才可能真正相交；
              // 3R 的调平拉杆偏置在 +Z 一侧，不会穿过厚度只在 ±Z 内的 forearm。
              if (Math.min(firstZ[1], secondZ[1]) - Math.max(firstZ[0], secondZ[0]) <= 0.0005) continue
              const shoulderAssembly = hinge.jointIndex === 1 && hinge.hostId === 'turret' && hinge.childId === 'upperArm'
              if (hingePolygonsCollide(projected(firstVolume), projected(secondVolume), jointCenter, hinge.clearanceRadius, shoulderAssembly)) {
                collides = true
                break
              }
            }
            if (collides) break
          }
          if (collides) hits.push({ source: first.id, targetId: second.id, targetKind: 'self' })
          if (collides && stopAtFirst) return hits
          continue
        }
      }
      let collides = false
      for (const firstVolume of first.volumes) {
        for (const secondVolume of second.volumes) {
          if (firstVolume.seamIgnoreIds?.includes(second.id) || secondVolume.seamIgnoreIds?.includes(first.id)) continue
          if (volumeCollision(firstVolume, secondVolume)) {
            collides = true
            break
          }
        }
        if (collides) break
      }
      if (collides) hits.push({ source: first.id, targetId: second.id, targetKind: 'self' })
      if (collides && stopAtFirst) return hits
    }
  }
  return hits
}

/**
 * 机械臂碰撞检查：关节限位由调用方保证，本函数检查连杆/夹爪与固定环境、
 * 场景物体、相邻/非相邻连杆自碰撞，以及夹持工件的独立碰撞体积。
 */
export function inspectArmCollisions(options: ArmCollisionOptions): ArmCollisionHit[] {
  if (
    options.joints.length !== options.robot.joints.length ||
    options.joints.some((value) => !Number.isFinite(value)) ||
    !isWithinLimits(options.robot, options.joints)
  ) {
    return [{ source: 'joint-limits', targetId: 'joint-limits', targetKind: 'self' }]
  }
  if (!Number.isFinite(options.aperture)) {
    return [{ source: 'gripper', targetId: 'aperture', targetKind: 'self' }]
  }
  const hits: ArmCollisionHit[] = []
  const volumes = robotArmVolumes(options.robot, options.cell, options.joints, options.aperture)
  const staticColliders = options.staticColliders ?? buildStaticColliders(options.cell)
  const ignoreArm = new Set(options.ignoreArmAssetIds ?? [])
  const ignoreGripper = new Set(options.ignoreGripperAssetIds ?? [])
  const ignoreStatic = new Set(options.ignoreStaticIds ?? [])

  const groups = volumeGroupsById(volumes)
  if (options.stopAtFirstHit) {
    const selfHits = options.robot.linkVolumes.length
      ? groupSelfHits(groups, options.robot, true)
      : armSelfHits(volumes, options.robot, true)
    if (selfHits.length > 0) return selfHits
  }

  const assets = (options.assets ?? [])
    .filter((asset) => !ignoreArm.has(asset.id))
    .map((asset) => ({ asset, obb: assetOBB(asset) }))
  for (const group of groups) {
    // 固定基座的安装接触由布局校验负责；运动臂仍完整检查台面与安装座。
    if (group.id === 'base') continue
    for (const collider of staticColliders) {
      if (ignoreStatic.has(collider.id)) continue
      // 自身基座已由 base/turret 凸体参与自碰撞；静态 robot-base 仅用于物体放置。
      if (collider.id === 'robot-base' || !groupMayOverlapOBB(group, collider)) continue
      for (const volume of group.volumes) {
        if (volumeHitsOBB(volume, collider)) {
          hits.push({ source: volume.id, targetId: collider.id, targetKind: 'environment' })
          if (options.stopAtFirstHit) return hits
        }
      }
    }
    for (const { asset, obb } of assets) {
      if (!groupMayOverlapOBB(group, obb)) continue
      for (const volume of group.volumes) {
        if (volume.id === 'gripper' && volume.contactRole === 'fingerPad' && ignoreGripper.has(asset.id)) continue
        if (volumeHitsOBB(volume, obb)) {
          const hit: ArmCollisionHit = { source: volume.id, targetId: asset.id, targetKind: 'asset' }
          if (volume.contactRole === 'fingerPad') {
            const penetration = convexObbPenetrationDepth(volume, obb)
            hit.contactRole = 'fingerPad'
            hit.penetrationM = penetration
            const allow = options.allowFingerPadContact
            if (allow && allow.targetId === asset.id && penetration <= allow.toleranceM) continue
          }
          hits.push(hit)
          if (options.stopAtFirstHit) return hits
        }
      }
    }
  }
  if (!options.stopAtFirstHit) {
    hits.push(...(options.robot.linkVolumes.length
      ? groupSelfHits(groups, options.robot, false)
      : armSelfHits(volumes, options.robot)))
  }

  if (options.carried) {
    const carried = carriedOBB(options.robot, options.cell, options.joints, options.carried)
    for (const volume of volumes) {
      if (volume.contactRole === 'fingerPad') continue
      if (convexOverlapsOBB(volume, carried)) {
        hits.push({ source: options.carried.instance.id, targetId: volume.id, targetKind: 'carried' })
        if (options.stopAtFirstHit) return hits
      }
    }
    for (const collider of staticColliders) {
      if (obbOverlaps(carried, collider)) {
        hits.push({ source: options.carried.instance.id, targetId: collider.id, targetKind: 'carried' })
        if (options.stopAtFirstHit) return hits
      }
    }
    for (const asset of options.assets ?? []) {
      if (asset.id === options.carried.instance.id) continue
      if (obbOverlaps(carried, assetOBB(asset))) {
        hits.push({ source: options.carried.instance.id, targetId: asset.id, targetKind: 'carried' })
        if (options.stopAtFirstHit) return hits
      }
    }
  }
  const seen = new Set<string>()
  return hits.filter((hit) => {
    const key = `${hit.source}|${hit.targetId}|${hit.targetKind}`
    if (seen.has(key)) return false
    seen.add(key)
    return true
  })
}

/** 判断一个待放置/拖拽物体是否与固定环境、其他物体或机械臂碰撞。 */
export function inspectObjectPlacement(options: {
  robot: RobotDefinition
  cell: CellDefinition
  joints: readonly number[]
  aperture: number
  candidate: OBB
  assets: readonly AssetInstance[]
  ignoreAssetId?: string
  staticColliders?: readonly StaticCollider[]
  ignoreStaticIds?: readonly string[]
}): string[] {
  const hits: string[] = []
  const ignoreStatic = new Set(options.ignoreStaticIds ?? [])
  for (const collider of options.staticColliders ?? buildStaticColliders(options.cell)) {
    if (ignoreStatic.has(collider.id)) continue
    if (obbOverlaps(options.candidate, collider)) hits.push(collider.id)
  }
  for (const asset of options.assets) {
    if (asset.id === options.ignoreAssetId) continue
    if (obbOverlaps(options.candidate, assetOBB(asset))) hits.push(asset.id)
  }
  for (const volume of robotArmVolumes(options.robot, options.cell, options.joints, options.aperture)) {
    if (volumeHitsOBB(volume, options.candidate)) hits.push(`robot:${volume.id}`)
  }
  return [...new Set(hits)]
}

/** 世界竖直向上轴在物体局部系中的分量；用于判断工件是否仍以原始竖直姿态可抓取。 */
export function uprightCosine(quaternion: Quat): number {
  const q = quatFromTuple(quaternion)
  const up = new Vector3(0, 1, 0).applyQuaternion(q)
  return up.y
}

/** 物体在世界 Y 轴上的外包络半高。 */
export function worldHalfHeight(size: Vec3, quaternion: Quat): number {
  const axes = obbAxes(makeOBB([0, 0, 0], size, quaternion))
  return (
    Math.abs(axes[0][1]) * (size[0] / 2) +
    Math.abs(axes[1][1]) * (size[1] / 2) +
    Math.abs(axes[2][1]) * (size[2] / 2)
  )
}
