import { Euler } from 'three'
import {
  assetDefinition,
  createInitialWorkcellState,
  yawQuaternion,
  type AssetInstance,
} from '../domain/assets'
import { getWorkpieceRestPose, type CellDefinition } from '../domain/cell'
import { clamp, degToRad, wrapAngle, type Pose, type Quat, type Vec3 } from '../domain/math'
import type {
  CompiledSequence,
  CompiledStep,
  MotionPhase,
  MotionStepSpec,
  SequenceSample,
  WorkpieceState,
} from '../domain/motion'
import {
  clampToLimits,
  gripperApertureForWidth,
  isWithinLimits,
  toolDownQuaternion,
  type RobotDefinition,
} from '../domain/robot'
import {
  armSweepStepCount,
  buildStaticColliders,
  inspectArmCollisions,
  inspectObjectPlacement,
  makeOBB,
  uprightCosine,
  type ArmCollisionHit,
  type ArmCollisionOptions,
  type CarriedAttachment,
  type OBB,
  type StaticCollider,
} from './collision'
import { forwardKinematics, generateDefaultSeeds, solveIK } from './kinematics'
import { quatFromTuple, quatToTuple } from './math'
import { getSupportSurfaces, isSupportedRestPose } from './support'

export type PlanFailureCode =
  | 'no-workpiece'
  | 'invalid-start'
  | 'start-collision'
  | 'workpiece-not-upright'
  | 'invalid-target'
  | 'target-unsupported'
  | 'target-collision'
  | 'pick-unreachable'
  | 'place-unreachable'
  | 'no-safe-approach'
  | 'path-blocked'
  | 'moveL-failed'
  | 'joint-limit'
  | 'validation-failed'
  | 'scene-changed'
  | 'worker-failed'
  | 'workpiece-collected'

export interface PlanFailure {
  code: PlanFailureCode
  detail: string
  objectId?: string
  stage?: string
}

export interface PlanRequest {
  robot: RobotDefinition
  cell: CellDefinition
  workpieces: readonly AssetInstance[]
  obstacles: readonly AssetInstance[]
  activeWorkpieceId: string
  /** 放置目标：活动工件落地后的中心世界坐标与姿态（绕 Y 的朝向）。 */
  target: { position: Vec3; quaternion: Quat }
  /** 本次规划从机械臂当前关节角出发。 */
  startJoints: readonly number[]
  sampleInterval?: number
  /** 安全位；缺省使用 robot.homeJointsDeg。 */
  homeJoints?: readonly number[]
}

export type PlanResult = { ok: true; sequence: CompiledSequence } | { ok: false; error: PlanFailure }

interface PhaseChecker {
  phase: 'beforeGrip' | 'carry' | 'afterRelease' | 'final' | 'manual'
  robot: RobotDefinition
  free(joints: readonly number[]): boolean
  hits(joints: readonly number[]): ArmCollisionHit[]
}

interface SolvedPose {
  joints: number[]
  iterations: number
  positionError: number
  orientationError: number
}

interface JointPathOptions {
  /** 优先尝试经过安全位两段直线的确定性避障路线。 */
  viaHome?: readonly number[]
  maxIterations?: number
}

class PlanCompileError extends Error {
  readonly failure: PlanFailure
  constructor(failure: PlanFailure) {
    super(failure.detail)
    this.failure = failure
  }
}

const MOVEJ_SPEED_RAD_S = 1.35
const MOVEL_LINEAR_SPEED_M_S = 0.16
const GRIPPER_STEP_SECONDS = 0.4
const APPROACH_CLEARANCES = [0.14, 0.2, 0.26, 0.34, 0.42] as const
const SEED_LIMIT = 56

function smoothStep(u: number): number {
  return u * u * (3 - 2 * u)
}

/** smoothStep 的反函数：给定归一化路程 s∈[0,1]，求对应的时间进度 u。 */
function inverseSmoothStep(s: number): number {
  const value = Math.min(1, Math.max(0, s))
  return 0.5 - Math.sin(Math.asin(1 - 2 * value) / 3)
}

function lerpJoints(a: readonly number[], b: readonly number[], t: number): number[] {
  return a.map((value, index) => value + ((b[index] ?? value) - value) * t)
}

function maxJointDelta(a: readonly number[], b: readonly number[]): number {
  let largest = 0
  for (let index = 0; index < a.length; index += 1) {
    largest = Math.max(largest, Math.abs((a[index] ?? 0) - (b[index] ?? 0)))
  }
  return largest
}

function cloneJoints(joints: readonly number[]): number[] {
  return joints.map((value) => value)
}

function lerpVec3(a: Vec3, b: Vec3, t: number): Vec3 {
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

function lerpPose(a: Pose, b: Pose, t: number): Pose {
  const qa = quatFromTuple(a.quaternion)
  const qb = quatFromTuple(b.quaternion)
  return {
    position: lerpVec3(a.position, b.position, t),
    quaternion: quatToTuple(qa.slerp(qb, t)),
  }
}

function basePose(worldPosition: Vec3, quaternion: Quat, cell: CellDefinition): Pose {
  return {
    position: [
      worldPosition[0] - cell.robotBase[0],
      worldPosition[1] - cell.robotBase[1],
      worldPosition[2] - cell.robotBase[2],
    ],
    quaternion: [...quaternion] as Quat,
  }
}

/** 从绕 Y 朝向的四元数提取偏航（YXZ 欧拉 y）。 */
export function yawOfQuaternion(quaternion: Quat): number {
  const euler = new Euler().setFromQuaternion(quatFromTuple(quaternion), 'YXZ')
  return euler.y
}

function sameJoints(a: readonly number[], b: readonly number[]): boolean {
  return a.every((value, index) => Math.abs(value - (b[index] ?? 0)) <= 1e-7)
}

function jointDistance(a: readonly number[], b: readonly number[]): number {
  let sum = 0
  for (let index = 0; index < a.length; index += 1) {
    const delta = (a[index] ?? 0) - (b[index] ?? 0)
    sum += delta * delta
  }
  return Math.sqrt(sum)
}

function uniqueSeeds(seeds: readonly (readonly number[])[], limit = SEED_LIMIT): number[][] {
  const result: number[][] = []
  const seen = new Set<string>()
  for (const seed of seeds) {
    if (result.length >= limit) break
    const key = seed.map((value) => value.toFixed(4)).join(',')
    if (seen.has(key)) continue
    seen.add(key)
    result.push([...seed])
  }
  return result
}

function mulberry32(seed: number): () => number {
  let value = seed >>> 0
  return () => {
    value += 0x6d2b79f5
    let next = Math.imul(value ^ (value >>> 15), 1 | value)
    next ^= next + Math.imul(next ^ (next >>> 7), 61 | next)
    return ((next ^ (next >>> 14)) >>> 0) / 4294967296
  }
}

function createPhaseChecker(
  phase: PhaseChecker['phase'],
  robot: RobotDefinition,
  cell: CellDefinition,
  staticColliders: StaticCollider[],
  otherAssets: AssetInstance[],
  active: AssetInstance,
  placedActive: AssetInstance,
  aperture: number,
  carried?: CarriedAttachment,
): PhaseChecker {
  const cache = new Map<string, boolean>()
  const keyOf = (joints: readonly number[]): string => joints.map((value) => value.toFixed(5)).join(',')
  const options = (): Omit<ArmCollisionOptions, 'joints'> => {
    const common = {
      robot,
      cell,
      staticColliders,
      ignoreStaticIds: ['robot-base'],
    }
    if (phase === 'beforeGrip' || phase === 'manual') {
      return { ...common, aperture: 1, assets: [active, ...otherAssets], ignoreGripperAssetIds: [active.id] }
    }
    if (phase === 'carry') {
      return {
        ...common,
        aperture,
        assets: otherAssets,
        ignoreArmAssetIds: [active.id],
        carried,
      }
    }
    if (phase === 'afterRelease') {
      return {
        ...common,
        aperture: 1,
        assets: [placedActive, ...otherAssets],
        ignoreGripperAssetIds: [active.id],
      }
    }
    return { ...common, aperture: 1, assets: [placedActive, ...otherAssets] }
  }
  const hits = (joints: readonly number[]): ArmCollisionHit[] => {
    if (!isWithinLimits(robot, joints)) return [{ source: 'joint-limits', targetId: 'joint-limits', targetKind: 'self' }]
    return inspectArmCollisions({ ...options(), joints })
  }
  return {
    phase,
    robot,
    free(joints: readonly number[]): boolean {
      if (!isWithinLimits(robot, joints)) return false
      const key = keyOf(joints)
      const cached = cache.get(key)
      if (cached !== undefined) return cached
      const ok = inspectArmCollisions({ ...options(), joints, stopAtFirstHit: true }).length === 0
      cache.set(key, ok)
      return ok
    },
    hits,
  }
}

function segmentFree(
  checker: PhaseChecker,
  from: readonly number[],
  to: readonly number[],
  maxRadStep = 0.006,
): boolean {
  if (!checker.free(from) || !checker.free(to)) return false
  // 搜索阶段角度粗扫；最终轨迹由 validateCompiledSequence 做线位移细扫验收。
  const steps = Math.max(1, Math.ceil(maxJointDelta(from, to) / maxRadStep))
  for (let index = 0; index <= steps; index += 1) {
    if (!checker.free(lerpJoints(from, to, index / steps))) return false
  }
  return true
}

function describeHits(hits: readonly ArmCollisionHit[]): string {
  return hits
    .slice(0, 3)
    .map((hit) => `${hit.source}×${hit.targetId}`)
    .join(', ')
}

/** 依次尝试确定性 IK 种子，只接受在给定碰撞阶段内无碰撞的解。 */
function solveAtPose(
  robot: RobotDefinition,
  cell: CellDefinition,
  worldPosition: Vec3,
  toolQuaternion: Quat,
  checker: PhaseChecker,
  biasSeeds: readonly (readonly number[])[],
  home: readonly number[],
  label: string,
  failureCode: PlanFailureCode,
): { ok: true; solution: SolvedPose } | { ok: false; failure: PlanFailure } {
  const target = basePose(worldPosition, toolQuaternion, cell)
  const seeds = uniqueSeeds([...biasSeeds, home, ...generateDefaultSeeds(robot, target)])
  const minY = cell.tableTopY - cell.robotBase[1] - 0.005
  let offset = 0
  let lastFailure: PlanFailure | null = null
  let lastBlockedFailure: PlanFailure | null = null
  let solvedButBlocked = 0
  while (offset < seeds.length) {
    const result = solveIK(robot, target, {
      seeds: seeds.slice(offset),
      minY,
      maxIterations: 180,
      maxStepRad: 0.32,
      positionTolerance: 5e-4,
      orientationTolerance: 2e-3,
    })
    if (result.status !== 'solved' || !result.joints) {
      lastFailure = {
        code: failureCode,
        stage: label,
        detail: `${label}: ${result.status}/${result.reason}; residual ${(result.positionError * 1000).toFixed(2)} mm, ${result.orientationError.toFixed(4)} rad`,
      }
      break
    }
    const usedSeed = offset + Math.max(0, result.usedSeedIndex)
    if (checker.free(result.joints)) {
      return {
        ok: true,
        solution: {
          joints: cloneJoints(result.joints),
          iterations: result.iterations,
          positionError: result.positionError,
          orientationError: result.orientationError,
        },
      }
    }
    solvedButBlocked += 1
    lastBlockedFailure = {
      code: failureCode,
      stage: label,
      detail: `${label}: IK 收敛解均被碰撞排除 (${describeHits(checker.hits(result.joints))})`,
    }
    offset = usedSeed + 1
  }
  return {
    ok: false,
    failure:
      // 已经有收敛解、只是全部被碰撞排除时，优先报告碰撞诊断，而不是后续种子未收敛的残差。
      lastBlockedFailure ??
      lastFailure ??
      {
        code: failureCode,
        stage: label,
        detail: `${label}: 在关节限位内未找到无碰撞解（${solvedButBlocked} 个收敛解被排除）`,
      },
  }
}

function extendTree(
  nodes: { q: number[]; parent: number }[],
  nearestIndex: number,
  target: readonly number[],
  stepSize: number,
  checker: PhaseChecker,
): number {
  const nearest = nodes[nearestIndex].q
  const distance = jointDistance(nearest, target)
  let next: number[]
  if (distance <= stepSize) next = cloneJoints(target)
  else next = lerpJoints(nearest, target, stepSize / distance)
  if (!segmentFree(checker, nearest, next, 0.006)) return -1
  nodes.push({ q: next, parent: nearestIndex })
  return nodes.length - 1
}

function reconstruct(nodes: { q: number[]; parent: number }[], index: number): number[][] {
  const path: number[][] = []
  let cursor = index
  while (cursor >= 0) {
    path.push(cloneJoints(nodes[cursor].q))
    cursor = nodes[cursor].parent
  }
  return path
}

function nearIndex(nodes: { q: number[]; parent: number }[], target: readonly number[]): number {
  let best = 0
  let bestDistance = Number.POSITIVE_INFINITY
  for (let index = 0; index < nodes.length; index += 1) {
    const distance = jointDistance(nodes[index].q, target)
    if (distance < bestDistance) {
      bestDistance = distance
      best = index
    }
  }
  return best
}

function simplifyPath(
  path: readonly number[][],
  checker: PhaseChecker,
  seed: number,
): number[][] {
  if (path.length <= 2) return path.map(cloneJoints)
  let current = path.map(cloneJoints)
  const rng = mulberry32(seed)
  // 随机捷径：只保留经过连续碰撞检查的关节段。
  for (let attempt = 0; attempt < 70; attempt += 1) {
    if (current.length <= 2) break
    let a = Math.floor(rng() * (current.length - 1))
    let b = a + 1 + Math.floor(rng() * (current.length - a - 1))
    if (a > b) [a, b] = [b, a]
    if (b <= a + 1) continue
    if (segmentFree(checker, current[a], current[b], 0.006)) {
      current = [...current.slice(0, a + 1), ...current.slice(b)]
    }
  }
  // 贪心后处理，进一步压缩短折线。
  const greedy: number[][] = [current[0]]
  let index = 0
  while (index < current.length - 1) {
    let next = index + 1
    for (let candidate = current.length - 1; candidate > index + 1; candidate -= 1) {
      if (segmentFree(checker, current[index], current[candidate], 0.006)) {
        next = candidate
        break
      }
    }
    greedy.push(current[next])
    index = next
  }
  return greedy.map(cloneJoints)
}

/**
 * 确定性 RRT-Connect：先在 C 空间尝试直线 / 经安全位的确定性路线，失败后用固定随机种子采样，
 * 并用连续碰撞检查与捷径平滑返回无碰撞关节路点。关节维数、限位与腕部滚转轴按 robot 通用处理。
 */
function planJointPath(
  start: readonly number[],
  goal: readonly number[],
  checker: PhaseChecker,
  robot: RobotDefinition,
  options: JointPathOptions = {},
): number[][] | null {
  if (!checker.free(start) || !checker.free(goal)) return null
  if (segmentFree(checker, start, goal, 0.006)) return [cloneJoints(start), cloneJoints(goal)]

  if (options.viaHome !== undefined) {
    const homePath = options.viaHome
    if (
      !sameJoints(start, homePath) &&
      !sameJoints(goal, homePath) &&
      checker.free(homePath) &&
      segmentFree(checker, start, homePath, 0.006) &&
      segmentFree(checker, homePath, goal, 0.006)
    ) {
      return [cloneJoints(start), cloneJoints(homePath), cloneJoints(goal)]
    }
  }

  const stepSize = 0.24
  const maxIterations = options.maxIterations ?? 1600
  const rng = mulberry32(0x5eed6a1b)
  const treeA: { q: number[]; parent: number }[] = [{ q: cloneJoints(start), parent: -1 }]
  const treeB: { q: number[]; parent: number }[] = [{ q: cloneJoints(goal), parent: -1 }]

  const sample = (): number[] => {
    const roll = rng()
    if (roll < 0.07) return cloneJoints(goal)
    if (roll < 0.17) return lerpJoints(start, goal, rng())
    const q = new Array<number>(robot.joints.length)
    const wideWrist = rng() < 0.14
    for (let index = 0; index < robot.joints.length; index += 1) {
      const joint = robot.joints[index]
      // 滚转轴（X）在大多数采样中收窄范围，俯仰/回转轴全范围采样；3R/7R 同样适用。
      const isRoll = Math.abs(joint.axis[0]) > 0.5
      if (isRoll && !wideWrist) {
        q[index] = clamp((rng() * 2 - 1) * 0.85, joint.min + 0.01, joint.max - 0.01)
      } else {
        q[index] = joint.min + rng() * (joint.max - joint.min)
      }
    }
    return q
  }

  for (let iteration = 0; iteration < maxIterations; iteration += 1) {
    const qRand = sample()
    const indexA = nearIndex(treeA, qRand)
    const extended = extendTree(treeA, indexA, qRand, stepSize, checker)
    if (extended >= 0) {
      let currentB = nearIndex(treeB, treeA[extended].q)
      let currentB2 = extendTree(treeB, currentB, treeA[extended].q, stepSize, checker)
      // RRT-Connect: 向新节点连续连接；每次延伸只走一个 stepSize。
      while (currentB2 >= 0) {
        const d = jointDistance(treeB[currentB2].q, treeA[extended].q)
        if (d <= 1e-6) {
          // 双树每轮交换，连接时必须按根节点身份而不是变量名判断方向。
          // 旧版在奇数轮把 goal→start 当成正向路径，MoveJ 会从当前位置朝反方向穿模。
          const treeAIsStart = sameJoints(treeA[0].q, start)
          const fromStart = treeAIsStart
            ? reconstruct(treeA, extended).reverse()
            : reconstruct(treeB, currentB2).reverse()
          const toGoal = treeAIsStart
            ? reconstruct(treeB, currentB2)
            : reconstruct(treeA, extended)
          const raw = [...fromStart, ...toGoal.slice(1)]
          return simplifyPath(raw, checker, 0x51a7e)
        }
        currentB = currentB2
        currentB2 = extendTree(treeB, currentB, treeA[extended].q, stepSize, checker)
      }
    }
    // 交换两棵树，下一轮从另一侧扩展。
    const swap = treeA.splice(0, treeA.length, ...treeB)
    treeB.splice(0, treeB.length, ...swap)
  }
  return null
}

function splitPathAtHalf(path: readonly number[][]): [number[][], number[][]] {
  if (path.length <= 1) {
    const point = cloneJoints(path[0] ?? [])
    return [[point], [cloneJoints(point)]]
  }
  const lengths: number[] = [0]
  for (let index = 1; index < path.length; index += 1) {
    lengths.push(lengths[index - 1] + jointDistance(path[index - 1], path[index]))
  }
  const total = lengths[lengths.length - 1]
  if (total <= 1e-9) {
    return [[cloneJoints(path[0]), cloneJoints(path[path.length - 1])], [cloneJoints(path[path.length - 1])]]
  }
  const half = total / 2
  let segment = 1
  while (segment < path.length - 1 && lengths[segment] < half) segment += 1
  const span = lengths[segment] - lengths[segment - 1]
  const t = span <= 1e-12 ? 0 : (half - lengths[segment - 1]) / span
  const midpoint = lerpJoints(path[segment - 1], path[segment], t)
  const first = [...path.slice(0, segment).map(cloneJoints), cloneJoints(midpoint)]
  const second = [cloneJoints(midpoint), ...path.slice(segment).map(cloneJoints)]
  return [first, second]
}

function pathLength(points: readonly (readonly number[])[]): number {
  let total = 0
  for (let index = 1; index < points.length; index += 1) total += jointDistance(points[index - 1], points[index])
  return total
}

function pointAtPathDistance(points: readonly (readonly number[])[], distance: number): number[] {
  if (points.length === 0) return []
  if (points.length === 1 || distance <= 0) return cloneJoints(points[0])
  let remaining = distance
  for (let index = 1; index < points.length; index += 1) {
    const segment = jointDistance(points[index - 1], points[index])
    if (remaining <= segment || index === points.length - 1) {
      const t = segment <= 1e-12 ? 1 : Math.min(1, remaining / segment)
      return lerpJoints(points[index - 1], points[index], t)
    }
    remaining -= segment
  }
  return cloneJoints(points[points.length - 1])
}

function emptyCompiledParts(): {
  steps: CompiledStep[]
  samples: SequenceSample[]
} {
  return { steps: [], samples: [] }
}

export function emptySequence(homeJoints: readonly number[], sampleInterval = 0.02): CompiledSequence {
  return {
    id: 'pick-place-dynamic',
    name: '抓取—放置 · PICK / PLACE',
    description: '动态避障规划 · 当前未生成可播放轨迹',
    homeJoints: cloneJoints(homeJoints),
    ...emptyCompiledParts(),
    duration: 0,
    sampleInterval,
    diagnostics: {
      moveLMaxPositionError: 0,
      moveLMaxOrientationError: 0,
      warnings: ['尚未生成轨迹'],
      validated: false,
      validationSamples: 0,
      validationSubsteps: 0,
    },
  }
}

/** 3R 任务朝向解析结果（弧度）：取件/放置工具偏航与目标物体最终偏航。 */
export interface TaskOrientations {
  pickToolYaw: number
  placeToolYaw: number
  objectYaw: number
  targetObjectYaw: number
}

/**
 * 统一计算取放朝向：
 * - 3R（yaw-coupled）：取件工具偏航 = 取件方位角；放置工具偏航 = 目标方位角；
 *   目标物体最终偏航 = 放置方位角 + 工件当前偏航 - 取件方位角（忽略请求的目标偏航）。
 * - 其余机械臂：取件工具偏航 = 工件偏航；放置工具偏航 = 目标请求偏航；物体最终偏航 = 目标请求偏航。
 * 方位角定义为 atan2(-(z - baseZ), x - baseX)，与 toolDownQuaternion 的偏航约定一致。
 */
export function resolveTaskOrientations(
  robot: RobotDefinition,
  cell: CellDefinition,
  active: AssetInstance,
  targetWorldPosition: Vec3,
  requestedTargetYawRad: number,
): TaskOrientations {
  const objectYaw = yawOfQuaternion(active.quaternion)
  if (robot.orientationMode === 'yaw-coupled') {
    const pickAzimuth = Math.atan2(
      -(active.position[2] - cell.robotBase[2]),
      active.position[0] - cell.robotBase[0],
    )
    const placeAzimuth = Math.atan2(
      -(targetWorldPosition[2] - cell.robotBase[2]),
      targetWorldPosition[0] - cell.robotBase[0],
    )
    return {
      pickToolYaw: pickAzimuth,
      placeToolYaw: placeAzimuth,
      objectYaw,
      targetObjectYaw: wrapAngle(placeAzimuth + objectYaw - pickAzimuth),
    }
  }
  const requested = wrapAngle(requestedTargetYawRad)
  return {
    pickToolYaw: objectYaw,
    placeToolYaw: requested,
    objectYaw,
    targetObjectYaw: requested,
  }
}

export interface SequenceValidationOptions {
  robot: RobotDefinition
  cell: CellDefinition
  workpieces: readonly AssetInstance[]
  obstacles: readonly AssetInstance[]
  activeWorkpieceId: string
  /** 放置目标；3R 应传入由 targetObjectYaw 构造的有效目标姿态。 */
  target: { position: Vec3; quaternion: Quat }
  sequence: CompiledSequence
  staticColliders?: readonly StaticCollider[]
}

export interface SequenceValidationResult {
  ok: boolean
  failures: string[]
  /** 校验的离散样本数。 */
  samples: number
  /** 校验的相邻样本中点（子步）数。 */
  substeps: number
  detail: string
}

type ValidationPhase = 'beforeGrip' | 'carry' | 'afterRelease' | 'final'

const VALIDATION_FAILURE_LIMIT = 15

/**
 * 编译后解后校验：逐样本 + 相邻样本中点检查关节限位、自碰撞、机械臂/夹爪/夹持物
 * 与静态环境（台面/传送带/容器/料箱/基座）及其他资产；按抓取前/夹持/释放后/最终阶段选择忽略项。
 * 阶段语义与 tests/helpers/planCollision.ts 的独立回放一致：抓取前忽略夹爪对活动工件，
 * 夹持段忽略机械臂对活动工件并独立检查夹持物，释放与抬升段忽略夹爪对已放置工件。
 */
export function validateCompiledSequence(options: SequenceValidationOptions): SequenceValidationResult {
  const { robot, cell, sequence } = options
  const empty = (failures: string[]): SequenceValidationResult => ({
    ok: false,
    failures,
    samples: 0,
    substeps: 0,
    detail: failures.join('; '),
  })
  if (sequence.samples.length === 0) return empty(['序列不含可校验样本'])
  const all = [...options.workpieces, ...options.obstacles]
  const active = all.find((asset) => asset.id === options.activeWorkpieceId && asset.category === 'workpiece')
  if (!active) return empty([`缺少活动工件 ${options.activeWorkpieceId}`])
  const otherAssets = all.filter((asset) => asset.id !== active.id)
  const placedActive: AssetInstance = {
    ...active,
    position: [...options.target.position] as Vec3,
    quaternion: [...options.target.quaternion] as Quat,
  }
  const staticColliders = options.staticColliders ?? buildStaticColliders(cell)
  const attachment: CarriedAttachment | undefined =
    sequence.pickToolQuaternion && sequence.pickObjectQuaternion
      ? {
          instance: active,
          pickToolQuaternion: sequence.pickToolQuaternion,
          pickObjectQuaternion: sequence.pickObjectQuaternion,
        }
      : undefined

  const gripStepIndex = sequence.steps.findIndex(
    (step) => step.spec.kind === 'Gripper' && step.spec.endWorkpieceState === 'gripped',
  )
  const releaseStepIndex = sequence.steps.findIndex(
    (step) => step.spec.kind === 'Gripper' && step.spec.endWorkpieceState === 'placed',
  )
  const classify = (stepIndex: number, workpiece: WorkpieceState): ValidationPhase => {
    if (gripStepIndex >= 0 && stepIndex <= gripStepIndex) return 'beforeGrip'
    if (releaseStepIndex >= 0 && stepIndex < releaseStepIndex) return 'carry'
    if (releaseStepIndex >= 0 && stepIndex <= releaseStepIndex + 1) return 'afterRelease'
    if (releaseStepIndex >= 0) return 'final'
    // 未找到夹爪步时按样本的工件状态回退分类。
    if (workpiece === 'bin') return 'beforeGrip'
    if (workpiece === 'gripped') return 'carry'
    return 'final'
  }

  const failures: string[] = []
  const record = (message: string): void => {
    if (failures.length < VALIDATION_FAILURE_LIMIT) failures.push(message)
  }
  const checkPose = (
    label: string,
    stepIndex: number,
    workpiece: WorkpieceState,
    joints: readonly number[],
    aperture: number,
  ): void => {
    if (joints.length !== robot.joints.length || joints.some((value) => !Number.isFinite(value))) {
      record(`${label} 关节角数量或数值非法`)
      return
    }
    if (!isWithinLimits(robot, joints)) {
      record(`${label} joint-limits`)
      return
    }
    const phase = classify(stepIndex, workpiece)
    const base = { robot, cell, staticColliders, ignoreStaticIds: ['robot-base'] as const }
    let check: ArmCollisionOptions
    if (phase === 'beforeGrip') {
      check = {
        ...base,
        joints,
        aperture,
        assets: [active, ...otherAssets],
        ignoreGripperAssetIds: [active.id],
      }
    } else if (phase === 'carry') {
      if (!attachment) {
        record(`${label} 缺少夹持姿态定义，无法校验夹持物`)
        return
      }
      check = {
        ...base,
        joints,
        aperture,
        assets: otherAssets,
        ignoreArmAssetIds: [active.id],
        carried: attachment,
      }
    } else if (phase === 'afterRelease') {
      check = {
        ...base,
        joints,
        aperture,
        assets: [placedActive, ...otherAssets],
        ignoreGripperAssetIds: [active.id],
      }
    } else {
      check = { ...base, joints, aperture, assets: [placedActive, ...otherAssets] }
    }
    for (const hit of inspectArmCollisions(check)) {
      record(`${label} ${hit.source}×${hit.targetId} (${hit.targetKind})`)
    }
  }

  const samples = sequence.samples
  // 先定位直接样本错误，避免自适应子步的重复诊断淹没真正的超限/碰撞端点。
  for (const sample of samples) {
    checkPose(
      `sample step=${sample.stepIndex} t=${sample.time.toFixed(3)}`,
      sample.stepIndex,
      sample.workpiece,
      sample.joints,
      sample.aperture,
    )
    if (failures.length >= VALIDATION_FAILURE_LIMIT) break
  }

  let substeps = 0
  for (let index = 0; failures.length === 0 && index < samples.length - 1; index += 1) {
    const sample = samples[index]
    const next = samples[index + 1]
    const adaptiveSteps = armSweepStepCount(robot, sample.joints, next.joints, 0.006, 0.006)
    // 保持偶数细分，ratio=0.5 的中点始终包含在最终验收内。
    const steps = Math.max(2, adaptiveSteps % 2 === 0 ? adaptiveSteps : adaptiveSteps + 1)
    const midStepIndex = next.stepIndex >= sample.stepIndex ? next.stepIndex : sample.stepIndex
    const midWorkpiece = next.stepIndex >= sample.stepIndex ? next.workpiece : sample.workpiece
    for (let substep = 1; substep < steps; substep += 1) {
      const ratio = substep / steps
      const midJoints = sample.joints.map((value, axis) => value + ((next.joints[axis] ?? value) - value) * ratio)
      const midAperture = sample.aperture + (next.aperture - sample.aperture) * ratio
      substeps += 1
      checkPose(
        `substep ${substep}/${steps} step=${sample.stepIndex}→${next.stepIndex} t=${(sample.time + (next.time - sample.time) * ratio).toFixed(3)}`,
        midStepIndex,
        midWorkpiece,
        midJoints,
        midAperture,
      )
      if (failures.length >= VALIDATION_FAILURE_LIMIT) break
    }
  }

  const ok = failures.length === 0
  return {
    ok,
    failures,
    samples: samples.length,
    substeps,
    detail: ok
      ? `校验通过：${samples.length} 样本 + ${substeps} 子步`
      : failures.slice(0, 5).join('; '),
  }
}

/**
 * 从当前关节状态出发，根据工件初始位姿、目标位姿与障碍物生成 10 步抓取—放置轨迹。
 * 3R 以 resolveTaskOrientations 的有效目标偏航构造放置目标；编译后执行解后碰撞校验，
 * 校验失败返回 validation-failed 且不产生可播放轨迹。
 */
export function planWorkcellMotion(request: PlanRequest): PlanResult {
  const { robot, cell } = request
  const sampleInterval = request.sampleInterval ?? 0.02
  if (!Number.isFinite(sampleInterval) || sampleInterval <= 0) {
    return { ok: false, error: { code: 'invalid-start', detail: 'sampleInterval 必须为正数' } }
  }
  if (request.startJoints.length !== robot.joints.length || !request.startJoints.every((value) => Number.isFinite(value))) {
    return { ok: false, error: { code: 'invalid-start', detail: '起始关节角缺失或包含非有限值' } }
  }
  if (!isWithinLimits(robot, request.startJoints)) {
    return { ok: false, error: { code: 'joint-limit', detail: '起始关节角超出关节限位' } }
  }
  const home = clampToLimits(robot, request.homeJoints ?? robot.homeJointsDeg.map(degToRad))
  if (!isWithinLimits(robot, home)) {
    return { ok: false, error: { code: 'invalid-start', detail: '安全位超出关节限位' } }
  }

  const stateAssets = [...request.workpieces, ...request.obstacles]
  const active = stateAssets.find((item) => item.id === request.activeWorkpieceId)
  if (!active || active.category !== 'workpiece') {
    return { ok: false, error: { code: 'no-workpiece', detail: '当前工作台上没有可抓取的活动工件' } }
  }
  if (uprightCosine(active.quaternion) < 0.97) {
    return {
      ok: false,
      error: { code: 'workpiece-not-upright', objectId: active.id, detail: `${active.code} 已倾倒，夹爪无法以工具朝下姿态抓取` },
    }
  }
  if (request.target.quaternion.some((value) => !Number.isFinite(value)) || request.target.position.some((value) => !Number.isFinite(value))) {
    return { ok: false, error: { code: 'invalid-target', detail: '目标位置包含非有限值' } }
  }
  if (Math.abs(uprightCosine(request.target.quaternion)) < 0.999) {
    return { ok: false, error: { code: 'invalid-target', detail: '放置目标姿态必须保持竖直' } }
  }

  const definition = assetDefinition(active.kind)
  const gripAperture = gripperApertureForWidth(robot, definition.gripWidth)
  if (gripAperture === null) {
    return {
      ok: false,
      error: {
        code: 'invalid-target',
        objectId: active.id,
        detail: `${active.code} 夹持宽度 ${definition.gripWidth.toFixed(3)} m 超出夹爪范围`,
      },
    }
  }

  const requestedTargetYaw = yawOfQuaternion(request.target.quaternion)
  const orientations = resolveTaskOrientations(robot, cell, active, request.target.position, requestedTargetYaw)
  // 3R：目标物体最终偏航由取放方位与工件当前偏航决定，忽略请求中不一致的目标偏航。
  const targetQuaternion: Quat =
    robot.orientationMode === 'yaw-coupled'
      ? yawQuaternion(orientations.targetObjectYaw)
      : quatToTuple(quatFromTuple(request.target.quaternion))
  const qToolPick = toolDownQuaternion(orientations.pickToolYaw)
  const qToolPlace = toolDownQuaternion(orientations.placeToolYaw)
  const qObjectPick = quatToTuple(quatFromTuple(active.quaternion))

  const otherAssets = stateAssets.filter((item) => item.id !== active.id)
  const placedActive: AssetInstance = {
    ...active,
    position: [...request.target.position] as Vec3,
    quaternion: [...targetQuaternion] as Quat,
  }
  const targetObb: OBB = makeOBB(request.target.position, definition.dims, targetQuaternion)
  const supportsAtTarget = getSupportSurfaces(cell, otherAssets)
  if (!isSupportedRestPose(targetObb, supportsAtTarget)) {
    return {
      ok: false,
      error: {
        code: 'target-unsupported',
        objectId: active.id,
        detail: `${active.code} 在目标位置的四角未获得同一高度支撑`,
      },
    }
  }
  const targetCollisions = inspectObjectPlacement({
    robot,
    cell,
    joints: request.startJoints,
    aperture: 1,
    candidate: targetObb,
    assets: otherAssets,
    ignoreAssetId: active.id,
  }).filter((id) => !id.startsWith('robot:'))
  if (targetCollisions.length > 0) {
    return {
      ok: false,
      error: {
        code: 'target-collision',
        objectId: active.id,
        detail: `目标位置与 ${targetCollisions.join(', ')} 重叠`,
      },
    }
  }

  const staticColliders = buildStaticColliders(cell)
  const attachment: CarriedAttachment = {
    instance: active,
    pickToolQuaternion: qToolPick,
    pickObjectQuaternion: qObjectPick,
  }

  const beforeGrip = createPhaseChecker('beforeGrip', robot, cell, staticColliders, otherAssets, active, placedActive, 1)
  const carry = createPhaseChecker('carry', robot, cell, staticColliders, otherAssets, active, placedActive, gripAperture, attachment)
  const afterRelease = createPhaseChecker('afterRelease', robot, cell, staticColliders, otherAssets, active, placedActive, 1)
  const finalChecker = createPhaseChecker('final', robot, cell, staticColliders, otherAssets, active, placedActive, 1)

  const startJoints = cloneJoints(request.startJoints)
  const startHits = beforeGrip.hits(startJoints)
  if (startHits.length > 0) {
    return {
      ok: false,
      error: { code: 'start-collision', stage: 'start', detail: `当前机械臂姿态已碰撞：${describeHits(startHits)}` },
    }
  }

  let qPickAbove: number[] | null = null
  let qPick: number[] | null = null
  let pickFailure: PlanFailure | null = null
  for (const clearance of APPROACH_CLEARANCES) {
    const above = solveAtPose(
      robot,
      cell,
      [active.position[0], active.position[1] + clearance, active.position[2]],
      qToolPick,
      beforeGrip,
      [startJoints],
      home,
      `取件上方 +${Math.round(clearance * 1000)} mm`,
      'pick-unreachable',
    )
    if (!above.ok) {
      pickFailure = above.failure
      continue
    }
    const grasp = solveAtPose(
      robot,
      cell,
      active.position,
      qToolPick,
      beforeGrip,
      [above.solution.joints],
      home,
      '取件夹持位',
      'pick-unreachable',
    )
    if (!grasp.ok) {
      pickFailure = grasp.failure
      continue
    }
    if (!segmentFree(beforeGrip, above.solution.joints, grasp.solution.joints, 0.006)) {
      pickFailure = { code: 'no-safe-approach', stage: 'pick-approach', detail: `取件下降段 +${clearance.toFixed(2)} m 与场景碰撞` }
      continue
    }
    if (
      !carry.free(grasp.solution.joints) ||
      !carry.free(above.solution.joints) ||
      !segmentFree(carry, grasp.solution.joints, above.solution.joints, 0.006)
    ) {
      const hits = carry.hits(grasp.solution.joints)
      pickFailure = { code: 'no-safe-approach', stage: 'pick-lift', detail: `夹持抬升段受碰撞阻挡：${describeHits(hits) || '路径碰撞'}` }
      continue
    }
    qPickAbove = above.solution.joints
    qPick = grasp.solution.joints
    break
  }
  if (!qPickAbove || !qPick) {
    return { ok: false, error: pickFailure ?? { code: 'pick-unreachable', detail: '无法求得安全取件构型' } }
  }

  let qPlaceAbove: number[] | null = null
  let qPlace: number[] | null = null
  let placeFailure: PlanFailure | null = null
  const placeApproaches = APPROACH_CLEARANCES.flatMap((clearance) => [
    { clearance, dx: 0, dz: 0 },
    { clearance, dx: 0.1, dz: 0 },
    { clearance, dx: -0.1, dz: 0 },
    { clearance, dx: 0, dz: 0.1 },
    { clearance, dx: 0, dz: -0.1 },
  ])
  for (const { clearance, dx, dz } of placeApproaches) {
    const above = solveAtPose(
      robot,
      cell,
      [request.target.position[0] + dx, request.target.position[1] + clearance, request.target.position[2] + dz],
      qToolPlace,
      carry,
      [qPickAbove, qPick],
      home,
      `放置上方 +${Math.round(clearance * 1000)} mm / 水平偏移 [${dx.toFixed(2)},${dz.toFixed(2)}] m`,
      'place-unreachable',
    )
    if (!above.ok) {
      placeFailure = above.failure
      continue
    }
    const place = solveAtPose(
      robot,
      cell,
      request.target.position,
      qToolPlace,
      carry,
      [above.solution.joints],
      home,
      '放置位',
      'place-unreachable',
    )
    if (!place.ok) {
      placeFailure = place.failure
      continue
    }
    if (!segmentFree(carry, above.solution.joints, place.solution.joints, 0.006)) {
      placeFailure = { code: 'no-safe-approach', stage: 'place-descent', detail: `放置下降段 +${clearance.toFixed(2)} m 与场景碰撞` }
      continue
    }
    if (
      !afterRelease.free(place.solution.joints) ||
      !afterRelease.free(above.solution.joints) ||
      !segmentFree(afterRelease, place.solution.joints, above.solution.joints, 0.006)
    ) {
      placeFailure = {
        code: 'no-safe-approach',
        stage: 'place-retract',
        detail: `放置后抬升段受碰撞阻挡：${describeHits(afterRelease.hits(place.solution.joints)) || '路径碰撞'}`,
      }
      continue
    }
    qPlaceAbove = above.solution.joints
    qPlace = place.solution.joints
    break
  }
  if (!qPlaceAbove || !qPlace) {
    return { ok: false, error: placeFailure ?? { code: 'place-unreachable', detail: '无法求得安全放置构型' } }
  }

  const approachPath = planJointPath(startJoints, qPickAbove, beforeGrip, robot, { viaHome: home, maxIterations: 1500 })
  if (!approachPath) {
    const hits = beforeGrip.hits(qPickAbove)
    return {
      ok: false,
      error: { code: 'path-blocked', stage: 'start-to-pick', detail: `当前位姿到取件上方无碰撞路径（${describeHits(hits) || '连接搜索失败'}）` },
    }
  }

  const transitPath = planJointPath(qPickAbove, qPlaceAbove, carry, robot, { viaHome: home, maxIterations: 1800 })
  if (!transitPath) {
    return {
      ok: false,
      error: { code: 'path-blocked', stage: 'carry-transit', detail: '夹持转运未找到无碰撞关节路径（工件或机械臂被障碍物阻断）' },
    }
  }
  const [transitA, transitB] = splitPathAtHalf(transitPath)

  const returnPath = planJointPath(qPlaceAbove, home, finalChecker, robot, { maxIterations: 1600 })
  if (!returnPath) {
    return {
      ok: false,
      error: { code: 'path-blocked', stage: 'return-home', detail: '返回安全位的路径被障碍物阻断，或安全位已被占用' },
    }
  }

  try {
    const sequence = compilePlannedSequence({
      robot,
      cell,
      sampleInterval,
      home,
      active,
      attachment,
      qToolPick,
      qToolPlace,
      gripAperture,
      qPickAbove,
      qPick,
      qPlaceAbove,
      qPlace,
      approachPath,
      transitA,
      transitB,
      returnPath,
    })
    const effectiveTarget = { position: request.target.position, quaternion: targetQuaternion }
    const validation = validateCompiledSequence({
      robot,
      cell,
      workpieces: request.workpieces,
      obstacles: request.obstacles,
      activeWorkpieceId: request.activeWorkpieceId,
      target: effectiveTarget,
      sequence,
      staticColliders,
    })
    if (!validation.ok) {
      return {
        ok: false,
        error: {
          code: 'validation-failed',
          stage: 'validation',
          objectId: active.id,
          detail: `解后碰撞校验失败：${validation.detail}`,
        },
      }
    }
    sequence.diagnostics.validated = true
    sequence.diagnostics.validationSamples = validation.samples
    sequence.diagnostics.validationSubsteps = validation.substeps
    return { ok: true, sequence }
  } catch (error) {
    if (error instanceof PlanCompileError) return { ok: false, error: error.failure }
    throw error
  }
}

function compilePlannedSequence(input: {
  robot: RobotDefinition
  cell: CellDefinition
  sampleInterval: number
  home: number[]
  active: AssetInstance
  attachment: CarriedAttachment
  qToolPick: Quat
  qToolPlace: Quat
  gripAperture: number
  qPickAbove: number[]
  qPick: number[]
  qPlaceAbove: number[]
  qPlace: number[]
  approachPath: number[][]
  transitA: number[][]
  transitB: number[][]
  returnPath: number[][]
}): CompiledSequence {
  const { robot, cell, sampleInterval, home, active } = input
  let cursorTime = 0
  let cursorJoint = cloneJoints(input.approachPath[0] ?? home)
  let cursorAperture = 1
  let cursorWorkpiece: WorkpieceState = 'bin'
  let maxPositionError = 0
  let maxOrientationError = 0
  const compSteps: CompiledStep[] = []
  const samples: SequenceSample[] = []

  const baseFrameFromFk = (joints: readonly number[]): Pose => forwardKinematics(robot, joints).tcp

  function assertLimit(joints: readonly number[]): void {
    if (!isWithinLimits(robot, joints)) {
      throw new PlanCompileError({ code: 'joint-limit', detail: '规划样本超出关节限位' })
    }
  }

  function pushSample(
    spec: MotionStepSpec,
    index: number,
    startTime: number,
    duration: number,
    progress: number,
    joints: number[],
    aperture: number,
    workpiece: WorkpieceState,
  ): void {
    assertLimit(joints)
    samples.push({
      time: startTime + progress * duration,
      stepIndex: index,
      progress,
      joints: cloneJoints(joints),
      tcp: forwardKinematics(robot, joints).tcp,
      aperture,
      workpiece,
      phase: spec.phase,
    })
  }

  function addMoveJ(pointsInput: readonly number[][], meta: { id: string; label: string; phase: MotionPhase }): void {
    const points = pointsInput.map(cloneJoints)
    if (points.length === 0) throw new PlanCompileError({ code: 'path-blocked', detail: `${meta.label}: 路径为空` })
    const startJoint = cloneJoints(cursorJoint)
    if (!sameJoints(points[0], startJoint)) points.unshift(cloneJoints(startJoint))
    const goal = points[points.length - 1]
    const totalLength = pathLength(points)
    const duration = Math.max(0.55, totalLength / MOVEJ_SPEED_RAD_S)
    const startTime = cursorTime
    const endTime = startTime + duration
    const spec: MotionStepSpec = {
      id: meta.id,
      label: meta.label,
      kind: 'MoveJ',
      duration,
      targetJoints: cloneJoints(goal),
      phase: meta.phase,
    }
    const frames = Math.max(1, Math.ceil(duration / sampleInterval))
    const timeline: { time: number; joints: number[] }[] = []
    for (let k = 0; k <= frames; k += 1) {
      const u = k / frames
      const s = smoothStep(u)
      const joints = k === frames ? cloneJoints(goal) : pointAtPathDistance(points, s * totalLength)
      timeline.push({ time: startTime + u * duration, joints })
    }
    // 在折线拐点处插入精确采样：相邻样本（含中点）始终落在同一路径段上，解后子步校验不会因弦切角误报。
    if (totalLength > 1e-9 && points.length > 2) {
      let cumulative = 0
      for (let index = 1; index < points.length - 1; index += 1) {
        cumulative += jointDistance(points[index - 1], points[index])
        const s = Math.min(1, Math.max(0, cumulative / totalLength))
        if (s <= 1e-6 || s >= 1 - 1e-6) continue
        const time = startTime + inverseSmoothStep(s) * duration
        if (timeline.some((item) => Math.abs(item.time - time) <= 1e-6)) continue
        timeline.push({ time, joints: cloneJoints(points[index]) })
      }
      timeline.sort((a, b) => a.time - b.time || a.joints[0] - b.joints[0])
    }
    for (const item of timeline) {
      const progress = duration <= 1e-12 ? 1 : Math.min(1, Math.max(0, (item.time - startTime) / duration))
      pushSample(spec, compSteps.length, startTime, duration, progress, item.joints, cursorAperture, cursorWorkpiece)
    }
    compSteps.push({
      spec,
      index: compSteps.length,
      startTime,
      endTime,
      startJoint,
      endJoint: cloneJoints(goal),
      waypoints: points.map(cloneJoints),
    })
    cursorJoint = cloneJoints(goal)
    cursorTime = endTime
  }

  function addMoveL(goalJoints: number[], meta: { id: string; label: string; phase: MotionPhase }): void {
    const startJoint = cloneJoints(cursorJoint)
    const goal = cloneJoints(goalJoints)
    const startPose = baseFrameFromFk(startJoint)
    const goalPose = baseFrameFromFk(goal)
    const distance = Math.hypot(
      goalPose.position[0] - startPose.position[0],
      goalPose.position[1] - startPose.position[1],
      goalPose.position[2] - startPose.position[2],
    )
    const dot = Math.min(1, Math.abs(startPose.quaternion.reduce((sum, value, index) => sum + value * (goalPose.quaternion[index] ?? 0), 0)))
    const angle = 2 * Math.acos(dot)
    const duration = Math.max(0.45, distance / MOVEL_LINEAR_SPEED_M_S, angle / 1.2)
    const startTime = cursorTime
    const endTime = startTime + duration
    const spec: MotionStepSpec = {
      id: meta.id,
      label: meta.label,
      kind: 'MoveL',
      duration,
      targetPose: { position: [...goalPose.position] as Vec3, quaternion: [...goalPose.quaternion] as Quat },
      phase: meta.phase,
    }
    const frames = Math.max(1, Math.ceil(duration / sampleInterval))
    let seed = cloneJoints(startJoint)
    const minY = cell.tableTopY - cell.robotBase[1] - 0.005
    for (let k = 0; k <= frames; k += 1) {
      const u = k / frames
      let joints: number[]
      if (k === 0) joints = cloneJoints(startJoint)
      else if (k === frames) joints = cloneJoints(goal)
      else {
        const pose = lerpPose(startPose, goalPose, u)
        if (robot.orientationMode === 'yaw-coupled') {
          // 3R 工具偏航严格等于 TCP/腕心方位角；通用 sl erp 会插出该机型无法实现的姿态。
          // 对这类被动调平臂，按当前平面位置重建合法的工具朝下姿态。
          pose.quaternion = toolDownQuaternion(Math.atan2(-pose.position[2], pose.position[0]))
        }
        let result = solveIK(robot, pose, {
          seeds: [seed],
          minY,
          maxIterations: 120,
          maxStepRad: 0.18,
          positionTolerance: 5e-4,
          orientationTolerance: 2e-3,
        })
        if (result.status !== 'solved') {
          // 连续种子在限位/局部停滞附近可能失败；保留同一目标与误差门槛，
          // 回退到该机型确定性的解析/多分支种子，而不是跳过这一帧或放宽容差。
          result = solveIK(robot, pose, {
            seeds: generateDefaultSeeds(robot, pose),
            minY,
            maxIterations: 120,
            maxStepRad: 0.18,
            positionTolerance: 5e-4,
            orientationTolerance: 2e-3,
          })
        }
        if (result.status !== 'solved' || !result.joints) {
          throw new PlanCompileError({
            code: 'moveL-failed',
            stage: meta.id,
            detail: `${meta.label}: 第 ${k}/${frames} 帧连续逆解失败 (${result.status}/${result.reason})`,
          })
        }
        joints = cloneJoints(result.joints)
        maxPositionError = Math.max(maxPositionError, result.positionError)
        maxOrientationError = Math.max(maxOrientationError, result.orientationError)
        seed = cloneJoints(joints)
      }
      pushSample(spec, compSteps.length, startTime, duration, u, joints, cursorAperture, cursorWorkpiece)
    }
    compSteps.push({ spec, index: compSteps.length, startTime, endTime, startJoint, endJoint: goal })
    cursorJoint = goal
    cursorTime = endTime
  }

  function addGripper(
    targetAperture: number,
    endWorkpieceState: WorkpieceState,
    meta: { id: string; label: string; phase: MotionPhase },
  ): void {
    const startJoint = cloneJoints(cursorJoint)
    const startTime = cursorTime
    const duration = GRIPPER_STEP_SECONDS
    const endTime = startTime + duration
    const startAperture = cursorAperture
    const startWorkpiece = cursorWorkpiece
    const spec: MotionStepSpec = {
      id: meta.id,
      label: meta.label,
      kind: 'Gripper',
      duration,
      targetAperture,
      endWorkpieceState,
      phase: meta.phase,
    }
    const frames = Math.max(1, Math.ceil(duration / sampleInterval))
    for (let k = 0; k <= frames; k += 1) {
      const u = k / frames
      const s = smoothStep(u)
      const aperture = startAperture + (targetAperture - startAperture) * s
      const workpiece = k === frames ? endWorkpieceState : startWorkpiece
      pushSample(spec, compSteps.length, startTime, duration, u, startJoint, aperture, workpiece)
    }
    compSteps.push({ spec, index: compSteps.length, startTime, endTime, startJoint, endJoint: cloneJoints(startJoint) })
    cursorAperture = targetAperture
    cursorWorkpiece = endWorkpieceState
    cursorTime = endTime
  }

  addMoveJ(input.approachPath, { id: 'step-01', label: '转移至取件位', phase: 'approach' })
  addMoveL(input.qPick, { id: 'step-02', label: '垂直下降取件', phase: 'approach' })
  addGripper(input.gripAperture, 'gripped', { id: 'step-03', label: '夹爪闭合', phase: 'grasp' })
  addMoveL(input.qPickAbove, { id: 'step-04', label: '夹持垂直抬升', phase: 'grasp' })
  addMoveJ(input.transitA, { id: 'step-05', label: '高位置越障转运', phase: 'transport' })
  addMoveJ(input.transitB, { id: 'step-06', label: '回转对准目标', phase: 'transport' })
  addMoveL(input.qPlace, { id: 'step-07', label: '垂直下降放料', phase: 'place' })
  addGripper(1, 'placed', { id: 'step-08', label: '夹爪张开释放', phase: 'place' })
  addMoveL(input.qPlaceAbove, { id: 'step-09', label: '放置后抬升', phase: 'place' })
  addMoveJ(input.returnPath, { id: 'step-10', label: '返回安全位', phase: 'return' })

  const duration = compSteps[compSteps.length - 1]?.endTime ?? 0
  return {
    id: 'pick-place-dynamic',
    name: '抓取—放置 · PICK / PLACE',
    description: `动态避障轨迹 · ${active.code} · ${compSteps.length} 步`,
    homeJoints: cloneJoints(home),
    steps: compSteps,
    samples,
    duration,
    sampleInterval,
    workpieceId: active.id,
    pickToolQuaternion: [...input.qToolPick] as Quat,
    pickObjectQuaternion: [...input.attachment.pickObjectQuaternion] as Quat,
    diagnostics: {
      moveLMaxPositionError: maxPositionError,
      moveLMaxOrientationError: maxOrientationError,
      warnings: [],
      validated: false,
    },
  }
}

/** 兼容旧入口：用默认场景与机械臂安全位构建动态避障序列；失败时抛出明确诊断。 */
export function buildDefaultSequence(
  robot: RobotDefinition,
  cell: CellDefinition,
  options: { sampleInterval?: number } = {},
): CompiledSequence {
  const state = createInitialWorkcellState(cell)
  const placed = getWorkpieceRestPose(cell).placed
  const active = state.workpieces[0]
  const startJoints = robot.homeJointsDeg.map(degToRad)
  const result = planWorkcellMotion({
    robot,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: active.id,
    target: { position: [...placed] as Vec3, quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) },
    startJoints,
    homeJoints: startJoints,
    sampleInterval: options.sampleInterval,
  })
  if (!result.ok) {
    throw new Error(`构建预设序列失败：${result.error.code} ${result.error.detail}`)
  }
  return result.sequence
}

/**
 * 手动 IK 的连续无碰撞路径：优先直线，若被障碍物阻断则使用与自动规划相同的确定性 RRT-Connect
 * 与捷径平滑。夹爪对当前活动工件的“包围”按抓取空腔处理，不计为碰撞。
 */
export function planManualJointPath(options: {
  robot: RobotDefinition
  cell: CellDefinition
  assets: readonly AssetInstance[]
  activeWorkpieceId: string | null
  start: readonly number[]
  goal: readonly number[]
  homeJoints?: readonly number[]
}): number[][] | null {
  const { robot, cell, assets } = options
  const active =
    assets.find((asset) => asset.id === options.activeWorkpieceId && asset.category === 'workpiece') ??
    ({
      id: '__manual_no_active__',
      code: '—',
      kind: 'cube',
      category: 'workpiece',
      position: [0, -10, 0],
      quaternion: [0, 0, 0, 1],
    } satisfies AssetInstance)
  const others = assets.filter((asset) => asset.id !== active.id)
  const staticColliders = buildStaticColliders(cell)
  const checker = createPhaseChecker('manual', robot, cell, staticColliders, others, active, active, 1)
  const home = clampToLimits(robot, options.homeJoints ?? robot.homeJointsDeg.map(degToRad))
  return planJointPath(options.start, options.goal, checker, robot, {
    viaHome: home,
    maxIterations: 900,
  })
}
