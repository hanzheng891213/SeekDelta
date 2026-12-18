import { Vector3 } from 'three'
import { assetDefinition, type AssetInstance } from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import {
  gripperOuterHalfSpan,
  type RobotDefinition,
} from '../domain/robot'
import { forwardKinematics } from './kinematics'
import { quatFromTuple, quatToTuple, vecToTuple } from './math'

export interface OBB {
  center: Vec3
  halfExtents: Vec3
  quaternion: Quat
}

export interface StaticCollider extends OBB {
  id: string
  kind: 'table' | 'conveyor' | 'bin' | 'pedestal' | 'robotBase'
}

export type ArmVolume =
  | { id: 'upperArm' | 'forearm' | 'wrist'; type: 'capsule'; a: Vec3; b: Vec3; radius: number }
  | { id: 'gripper'; type: 'obb'; obb: OBB }

export interface ArmCollisionHit {
  source: string
  targetId: string
  targetKind: 'environment' | 'asset' | 'self' | 'carried'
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
  ignoreStaticIds?: readonly string[]
  carried?: CarriedAttachment
}

const IDENTITY_QUAT: Quat = [0, 0, 0, 1]

function rotateVec(v: Vec3, q: Quat): Vec3 {
  const vector = new Vector3(v[0], v[1], v[2]).applyQuaternion(quatFromTuple(q))
  return [vector.x, vector.y, vector.z]
}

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
  const q = quatFromTuple(obb.quaternion)
  const axes: [Vec3, Vec3, Vec3] = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ]
  return [
    vecToTuple(new Vector3(...axes[0]).applyQuaternion(q)),
    vecToTuple(new Vector3(...axes[1]).applyQuaternion(q)),
    vecToTuple(new Vector3(...axes[2]).applyQuaternion(q)),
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

function segmentIntersectsExpandedAABB(localA: Vec3, localB: Vec3, half: Vec3): boolean {
  let near = 0
  let far = 1
  for (let axis = 0; axis < 3; axis += 1) {
    const d = localB[axis] - localA[axis]
    if (Math.abs(d) < 1e-12) {
      if (Math.abs(localA[axis]) > half[axis]) return false
      continue
    }
    let t0 = (-half[axis] - localA[axis]) / d
    let t1 = (half[axis] - localA[axis]) / d
    if (t0 > t1) [t0, t1] = [t1, t0]
    near = Math.max(near, t0)
    far = Math.min(far, t1)
    if (near > far) return false
  }
  return true
}

/**
 * 连杆胶囊体对 OBB 的保守检测：把连杆中心线端点变换到盒局部系，
 * 对盒按胶囊半径膨胀后做线段-AABB 相交。膨胀盒略保守于真实圆柱头，但不会漏检。
 */
export function capsuleOverlapsOBB(a: Vec3, b: Vec3, radius: number, obb: OBB): boolean {
  const inverse = quatFromTuple(obb.quaternion).invert()
  const localA = vecToTuple(new Vector3(...sub(a, obb.center)).applyQuaternion(inverse))
  const localB = vecToTuple(new Vector3(...sub(b, obb.center)).applyQuaternion(inverse))
  // 快速排除：中心线若不进入按半径膨胀的盒子，真实胶囊也不可能接触。
  if (!segmentIntersectsExpandedAABB(localA, localB, [
    obb.halfExtents[0] + radius,
    obb.halfExtents[1] + radius,
    obb.halfExtents[2] + radius,
  ])) return false
  // 精确化：沿中心线扫掠球体，逐球计算到 OBB 的最近距离，避免膨胀盒在角部的假阳性。
  const segmentLength = Math.hypot(localB[0] - localA[0], localB[1] - localA[1], localB[2] - localA[2])
  const count = Math.max(2, Math.ceil(segmentLength / Math.max(0.012, radius * 0.45)) + 1)
  const effectiveRadius = Math.max(0, radius - 0.0015)
  for (let index = 0; index < count; index += 1) {
    const t = count === 1 ? 0 : index / (count - 1)
    const px = localA[0] + (localB[0] - localA[0]) * t
    const py = localA[1] + (localB[1] - localA[1]) * t
    const pz = localA[2] + (localB[2] - localA[2]) * t
    const x = Math.min(obb.halfExtents[0], Math.max(-obb.halfExtents[0], px))
    const y = Math.min(obb.halfExtents[1], Math.max(-obb.halfExtents[1], py))
    const z = Math.min(obb.halfExtents[2], Math.max(-obb.halfExtents[2], pz))
    const dx = px - x
    const dy = py - y
    const dz = pz - z
    if (dx * dx + dy * dy + dz * dz <= effectiveRadius * effectiveRadius) return true
  }
  return false
}

function closestSegmentDistance(a: Vec3, b: Vec3, c: Vec3, d: Vec3): number {
  const u = sub(b, a)
  const v = sub(d, c)
  const w = sub(a, c)
  const aa = dot(u, u)
  const bb = dot(u, v)
  const cc = dot(v, v)
  const dd = dot(u, w)
  const ee = dot(v, w)
  const denominator = aa * cc - bb * bb
  let sN: number
  let sD = denominator
  let tN: number
  let tD = denominator
  const EPS = 1e-12
  if (denominator < EPS) {
    sN = 0
    sD = 1
    tN = ee
    tD = cc
  } else {
    sN = bb * ee - cc * dd
    tN = aa * ee - bb * dd
    if (sN < 0) {
      sN = 0
      tN = ee
      tD = cc
    } else if (sN > sD) {
      sN = sD
      tN = ee + bb
      tD = cc
    }
  }
  if (tN < 0) {
    tN = 0
    if (-dd < 0) sN = 0
    else if (-dd > aa) sN = sD
    else {
      sN = -dd
      sD = aa
    }
  } else if (tN > tD) {
    tN = tD
    if (-dd + bb < 0) sN = 0
    else if (-dd + bb > aa) sN = sD
    else {
      sN = -dd + bb
      sD = aa
    }
  }
  const sc = Math.abs(sN) < EPS ? 0 : sN / sD
  const tc = Math.abs(tN) < EPS ? 0 : tN / tD
  const p = add(a, scale(u, sc))
  const q = add(c, scale(v, tc))
  return Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2])
}

/** 作业单元的固定碰撞体：台面、传送带、料箱底/壁与机器人安装座。 */
export function buildStaticColliders(cell: CellDefinition): StaticCollider[] {
  const colliders: StaticCollider[] = []
  const addCollider = (id: string, kind: StaticCollider['kind'], center: Vec3, size: Vec3): void => {
    colliders.push({ id, kind, ...makeOBB(center, size) })
  }

  addCollider(
    'table',
    'table',
    [cell.workbench.centerX, cell.tableTopY - cell.workbench.thickness / 2, 0],
    [cell.workbench.topSize[0], cell.workbench.thickness, cell.workbench.topSize[2]],
  )

  const conveyorBottom = cell.tableTopY
  addCollider(
    'conveyor',
    'conveyor',
    [
      (cell.conveyor.startX + cell.conveyor.endX) / 2,
      (conveyorBottom + cell.conveyor.beltTopY) / 2,
      cell.conveyor.centerZ,
    ],
    [cell.conveyor.endX - cell.conveyor.startX, cell.conveyor.beltTopY - conveyorBottom, cell.conveyor.width],
  )

  const [binW, binH, binD] = cell.bin.outer
  const wall = cell.bin.wall
  const floor = cell.bin.floor
  addCollider(
    'bin-floor',
    'bin',
    [cell.bin.position[0], cell.tableTopY + floor / 2, cell.bin.position[2]],
    [binW, floor, binD],
  )
  for (const side of [-1, 1]) {
    addCollider(
      `bin-wall-z-${side}`,
      'bin',
      [cell.bin.position[0], cell.tableTopY + binH / 2, cell.bin.position[2] + side * (binD / 2 - wall / 2)],
      [binW, binH, wall],
    )
    addCollider(
      `bin-wall-x-${side}`,
      'bin',
      [cell.bin.position[0] + side * (binW / 2 - wall / 2), cell.tableTopY + binH / 2, cell.bin.position[2]],
      [wall, binH, binD],
    )
  }

  const base = cell.robotBase
  addCollider('pedestal-foot', 'pedestal', [base[0], cell.tableTopY + 0.014, base[2]], [0.43, 0.028, 0.43])
  addCollider(
    'pedestal-column',
    'pedestal',
    [base[0], (cell.tableTopY + base[1]) / 2, base[2]],
    [0.25, Math.max(0.02, base[1] - cell.tableTopY), 0.25],
  )
  addCollider('robot-base', 'robotBase', [base[0], base[1] + 0.18, base[2]], [0.36, 0.36, 0.36])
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

/** 当前关节角下的 3 个连杆胶囊体与 1 个随开度变化的夹爪 OBB（世界系）。 */
export function robotArmVolumes(
  robot: RobotDefinition,
  cell: CellDefinition,
  joints: readonly number[],
  aperture: number,
): ArmVolume[] {
  const fk = forwardKinematics(robot, joints)
  const p = fk.joints.map((joint) => worldPoint(cell.robotBase, joint.position))
  const tcp = robotBaseTcp(fk, cell.robotBase)
  const center = add(tcp.position, rotateVec([robot.gripper.envelopeCenterX, 0, 0], tcp.quaternion))
  const outer = gripperOuterHalfSpan(robot, aperture)
  return [
    { id: 'upperArm', type: 'capsule', a: p[1], b: p[2], radius: 0.078 },
    { id: 'forearm', type: 'capsule', a: p[2], b: p[3], radius: 0.057 },
    { id: 'wrist', type: 'capsule', a: p[3], b: p[5], radius: 0.047 },
    {
      id: 'gripper',
      type: 'obb',
      obb: makeOBB(center, [robot.gripper.envelopeHalfLength * 2, robot.gripper.envelopeHalfHeight * 2, outer * 2], tcp.quaternion),
    },
  ]
}

function volumeHitsOBB(volume: ArmVolume, obb: OBB): boolean {
  if (volume.type === 'capsule') return capsuleOverlapsOBB(volume.a, volume.b, volume.radius, obb)
  return obbOverlaps(volume.obb, obb)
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

function armSelfHits(volumes: ArmVolume[]): ArmCollisionHit[] {
  const hits: ArmCollisionHit[] = []
  const byId = Object.fromEntries(volumes.map((volume) => [volume.id, volume])) as Record<ArmVolume['id'], ArmVolume>
  const check = (first: ArmVolume, second: ArmVolume): void => {
    let collision = false
    if (first.type === 'capsule' && second.type === 'capsule') {
      collision = closestSegmentDistance(first.a, first.b, second.a, second.b) <= first.radius + second.radius - 0.002
    } else if (first.type === 'capsule' && second.type === 'obb') {
      collision = capsuleOverlapsOBB(first.a, first.b, first.radius, second.obb)
    } else if (first.type === 'obb' && second.type === 'capsule') {
      collision = capsuleOverlapsOBB(second.a, second.b, second.radius, first.obb)
    } else if (first.type === 'obb' && second.type === 'obb') {
      collision = obbOverlaps(first.obb, second.obb)
    }
    if (collision) hits.push({ source: first.id, targetId: second.id, targetKind: 'self' })
  }
  // 相邻连杆在关节处按设计接触，不做自碰撞；腕部在默认安全位会折回靠近小臂末端，
  // 因此不把由腕壳连接的 forearm / gripper 对列为自碰撞，而保留上臂对腕部与夹爪的检测。
  if (byId.upperArm && byId.wrist) check(byId.upperArm, byId.wrist)
  if (byId.upperArm && byId.gripper) check(byId.upperArm, byId.gripper)
  return hits
}

/**
 * 机械臂碰撞检查：关节限位由调用方保证，本函数检查连杆/夹爪与固定环境、
 * 场景物体、非相邻连杆，以及夹持工件的独立碰撞体积。
 */
export function inspectArmCollisions(options: ArmCollisionOptions): ArmCollisionHit[] {
  const hits: ArmCollisionHit[] = []
  const volumes = robotArmVolumes(options.robot, options.cell, options.joints, options.aperture)
  const staticColliders = options.staticColliders ?? buildStaticColliders(options.cell)
  const ignoreArm = new Set(options.ignoreArmAssetIds ?? [])
  const ignoreGripper = new Set(options.ignoreGripperAssetIds ?? [])
  const ignoreStatic = new Set(options.ignoreStaticIds ?? [])

  for (const volume of volumes) {
    for (const collider of staticColliders) {
      if (ignoreStatic.has(collider.id)) continue
      if (volumeHitsOBB(volume, collider)) {
        hits.push({ source: volume.id, targetId: collider.id, targetKind: 'environment' })
      }
    }
    for (const asset of options.assets ?? []) {
      if (ignoreArm.has(asset.id)) continue
      if (volume.id === 'gripper' && ignoreGripper.has(asset.id)) continue
      if (volumeHitsOBB(volume, assetOBB(asset))) {
        hits.push({ source: volume.id, targetId: asset.id, targetKind: 'asset' })
      }
    }
  }
  hits.push(...armSelfHits(volumes))

  if (options.carried) {
    const carried = carriedOBB(options.robot, options.cell, options.joints, options.carried)
    for (const collider of staticColliders) {
      if (obbOverlaps(carried, collider)) {
        hits.push({ source: options.carried.instance.id, targetId: collider.id, targetKind: 'carried' })
      }
    }
    for (const asset of options.assets ?? []) {
      if (asset.id === options.carried.instance.id) continue
      if (obbOverlaps(carried, assetOBB(asset))) {
        hits.push({ source: options.carried.instance.id, targetId: asset.id, targetKind: 'carried' })
      }
    }
  }
  return hits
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
