/**
 * V0.1-5 研究级工作空间采样：固定种子、关节限位内逐轴独立均匀采样 + FK 得 TCP 位置。
 *
 * 语义边界（重要）：
 * - 采样分布是 **joint-space-uniform**：对每个关节轴独立取 uniform[min, max]，再逐点做 FK；
 *   不是笛卡尔空间 / 任务空间内的均匀体积采样，也不是对工作空间表面的采样。
 * - 固定种子的固定数量独立样本只是**随机近似**：同种子可逐点复现，但样本数不构成全空间覆盖证明，
 *   也不代表解析工作空间边界；改变 seed 会改变点集，属于抽样波动。
 * - 只做运动学（FK），不检查碰撞、自碰撞、关节速度/力矩或任务可达性，也不代表"可安全到达"。
 * - 仅依赖现有前向运动学与领域模型；不依赖 Vue / Three 渲染对象 / node:crypto，可在浏览器中复用。
 */
import type { Vec3 } from '../domain/math'
import { isWithinLimits, type RobotDefinition } from '../domain/robot'
import { forwardKinematics } from './kinematics'

/** 默认固定种子（32 位无符号整数）。 */
export const WORKSPACE_SEED = 0x5eed6a1b
/** 默认采样点数。 */
export const WORKSPACE_SAMPLE_COUNT = 8192
export const WORKSPACE_DISTRIBUTION = 'joint-space-uniform' as const
/** 肩距/基座距解析上界核对的浮点容差（m）；超出视为实现错误并抛错，不静默接受。 */
export const WORKSPACE_BOUND_TOLERANCE = 1e-9

export interface WorkspaceSampleOptions {
  /** 32 位无符号整数种子；默认 WORKSPACE_SEED。 */
  seed?: number
  /** 采样点数（正整数）；默认 WORKSPACE_SAMPLE_COUNT。 */
  sampleCount?: number
}

export interface WorkspacePoint {
  joints: number[]
  tcp: Vec3
}

/** 极值抽头：指向 points 中点集的真实下标与原始 joint/tcp 值，便于回查。 */
export interface WorkspaceExtreme {
  pointIndex: number
  value: number
  joints: number[]
  tcp: Vec3
}

export interface WorkspaceJointRange {
  id: string
  /** 采样源区间（rad，包含端点）。 */
  min: number
  max: number
  /** 本次样本中实际观察到的最小/最大值（rad，随机样本的观测范围，不是轴范围）。 */
  observedMin: number
  observedMax: number
  mean: number
}

export interface WorkspaceDistanceStats {
  min: number
  max: number
  mean: number
  /** 解析上界（m）：肩→TCP 最大伸直长度 = Σ_{i≥2}|offset_i| + |toolOffset|；基座距再加 |shoulder|。 */
  upperBound: number
  tolerance: number
  /** upperBound - max（m）；>= 0 表示全部样本在上界内。 */
  headroom: number
  /** max - upperBound 的正部；上界内为 0。 */
  maxExcess: number
  withinUpperBound: boolean
}

export interface WorkspaceSummary {
  jointRanges: WorkspaceJointRange[]
  /** x / y / z 三个分量的样本范围（基座系，m）。 */
  tcpBounds: { x: { min: number; max: number }; y: { min: number; max: number }; z: { min: number; max: number } }
  tcpMean: Vec3
  shoulder: { position: Vec3; source: string }
  shoulderDistance: WorkspaceDistanceStats
  baseDistance: WorkspaceDistanceStats
  extremes: {
    xMin: WorkspaceExtreme
    xMax: WorkspaceExtreme
    yMin: WorkspaceExtreme
    yMax: WorkspaceExtreme
    zMin: WorkspaceExtreme
    zMax: WorkspaceExtreme
    shoulderDistanceMin: WorkspaceExtreme
    shoulderDistanceMax: WorkspaceExtreme
    baseDistanceMin: WorkspaceExtreme
    baseDistanceMax: WorkspaceExtreme
  }
}

export interface WorkspaceSampleResult {
  robotId: string
  robotName: string
  robotFamily: string
  seed: number
  sampleCount: number
  distribution: typeof WORKSPACE_DISTRIBUTION
  prng: 'mulberry32'
  jointOrder: string[]
  /** 采样源：每个关节独立 uniform [min, max]（rad）。 */
  jointSource: { id: string; min: number; max: number }[]
  points: WorkspacePoint[]
  summary: WorkspaceSummary
  notes: string[]
}

/**
 * mulberry32：32 位确定性 PRNG，输出 [0, 1) 的 53 位精度浮点数。
 * 同一 seed 产生同一序列；实现固定，不依赖 Math.random 或运行时版本。
 */
export function mulberry32(seed: number): () => number {
  let state = seed >>> 0
  return () => {
    state = (state + 0x6d2b79f5) >>> 0
    let t = state
    t = Math.imul(t ^ (t >>> 15), t | 1)
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61)
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
}

function resolveSeed(seed: number | undefined): number {
  const value = seed ?? WORKSPACE_SEED
  if (!Number.isInteger(value) || value < 0 || value > 0xffffffff) {
    throw new Error(`工作空间采样 seed 必须为 0..0xffffffff 的整数，实际为 ${String(value)}`)
  }
  return value
}

function resolveSampleCount(sampleCount: number | undefined): number {
  const value = sampleCount ?? WORKSPACE_SAMPLE_COUNT
  if (!Number.isInteger(value) || value < 1) {
    throw new Error(`工作空间采样 sampleCount 必须为正整数，实际为 ${String(value)}`)
  }
  return value
}

function distance(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])
}

interface TrackedExtreme {
  value: number
  pointIndex: number
}

function initExtreme(initial = Number.POSITIVE_INFINITY): TrackedExtreme {
  return { value: initial, pointIndex: -1 }
}

function updateMin(tracked: TrackedExtreme, value: number, index: number): void {
  if (value < tracked.value) {
    tracked.value = value
    tracked.pointIndex = index
  }
}

function updateMax(tracked: TrackedExtreme, value: number, index: number): void {
  if (value > tracked.value) {
    tracked.value = value
    tracked.pointIndex = index
  }
}

function extremeFromPoint(points: readonly WorkspacePoint[], tracked: TrackedExtreme): WorkspaceExtreme {
  const point = points[tracked.pointIndex] as WorkspacePoint
  return {
    pointIndex: tracked.pointIndex,
    value: tracked.value,
    joints: point.joints.slice(),
    tcp: [point.tcp[0], point.tcp[1], point.tcp[2]],
  }
}

/**
 * 固定种子工作空间采样。
 *
 * 采样顺序固定：对每个点，按 J1..Jn 顺序对每个轴各取一次 PRNG 输出 r∈[0,1)，
 * q_i = min_i + r * (max_i - min_i)（并做 [min_i, max_i] 边界钳制以避免浮点舍入越界），
 * 随后 forwardKinematics(robot, q).tcp.position 作为该点 TCP 位置。
 *
 * 返回的 points 与统计均为普通可序列化数据；重复调用同 seed/sampleCount 逐字段一致。
 */
export function sampleWorkspace(robot: RobotDefinition, options: WorkspaceSampleOptions = {}): WorkspaceSampleResult {
  const seed = resolveSeed(options.seed)
  const sampleCount = resolveSampleCount(options.sampleCount)
  const jointCount = robot.joints.length
  const rng = mulberry32(seed)

  const points: WorkspacePoint[] = []
  for (let pointIndex = 0; pointIndex < sampleCount; pointIndex += 1) {
    const joints: number[] = []
    for (let jointIndex = 0; jointIndex < jointCount; jointIndex += 1) {
      const joint = robot.joints[jointIndex]
      const unit = rng()
      const raw = joint.min + unit * (joint.max - joint.min)
      // uniform[min,max] 的边界保护：PRNG 输出 r∈[0,1)，理论不越界；钳制只防浮点舍入。
      joints.push(Math.min(joint.max, Math.max(joint.min, raw)))
    }
    if (!isWithinLimits(robot, joints)) throw new Error(`工作空间采样产生了越限关节角（点 ${pointIndex}）`)
    const tcp = forwardKinematics(robot, joints).tcp.position
    if (!tcp.every((value) => Number.isFinite(value))) {
      throw new Error(`工作空间采样得到非有限 TCP（点 ${pointIndex}）`)
    }
    points.push({ joints, tcp: [tcp[0], tcp[1], tcp[2]] as Vec3 })
  }

  // 零位 FK 取第二关节（肩部）原点：对 6R 为 [0, 0.34, 0]；J1 绕 Y 轴，肩点不随 J1 移动。
  const zeroFk = forwardKinematics(robot, Array<number>(jointCount).fill(0))
  const shoulder: Vec3 = zeroFk.joints[1]
    ? ([zeroFk.joints[1].position[0], zeroFk.joints[1].position[1], zeroFk.joints[1].position[2]] as Vec3)
    : [0, 0, 0]
  // 肩→TCP 的解析上界：从肩之后各段固定平移与工具平移的长度之和（旋转不改变长度）。
  let shoulderUpperBound = 0
  for (let index = 2; index < jointCount; index += 1) {
    const offset = robot.joints[index].offset
    shoulderUpperBound += Math.hypot(offset[0], offset[1], offset[2])
  }
  shoulderUpperBound += Math.hypot(robot.toolOffset[0], robot.toolOffset[1], robot.toolOffset[2])
  const baseUpperBound = Math.hypot(shoulder[0], shoulder[1], shoulder[2]) + shoulderUpperBound

  const jointObserved = robot.joints.map(() => ({ min: Number.POSITIVE_INFINITY, max: Number.NEGATIVE_INFINITY, sum: 0 }))
  const xMin = initExtreme()
  const xMax = initExtreme(Number.NEGATIVE_INFINITY)
  const yMin = initExtreme()
  const yMax = initExtreme(Number.NEGATIVE_INFINITY)
  const zMin = initExtreme()
  const zMax = initExtreme(Number.NEGATIVE_INFINITY)
  const shoulderMin = initExtreme()
  const shoulderMax = initExtreme(Number.NEGATIVE_INFINITY)
  const baseMin = initExtreme()
  const baseMax = initExtreme(Number.NEGATIVE_INFINITY)
  let sumX = 0
  let sumY = 0
  let sumZ = 0
  let sumShoulderDistance = 0
  let sumBaseDistance = 0
  let minShoulderDistance = Number.POSITIVE_INFINITY
  let maxShoulderDistance = Number.NEGATIVE_INFINITY
  let minBaseDistance = Number.POSITIVE_INFINITY
  let maxBaseDistance = Number.NEGATIVE_INFINITY

  for (let pointIndex = 0; pointIndex < points.length; pointIndex += 1) {
    const point = points[pointIndex]
    for (let jointIndex = 0; jointIndex < jointCount; jointIndex += 1) {
      const value = point.joints[jointIndex]
      const observed = jointObserved[jointIndex]
      if (value < observed.min) observed.min = value
      if (value > observed.max) observed.max = value
      observed.sum += value
    }
    const [x, y, z] = point.tcp
    sumX += x
    sumY += y
    sumZ += z
    updateMin(xMin, x, pointIndex)
    updateMax(xMax, x, pointIndex)
    updateMin(yMin, y, pointIndex)
    updateMax(yMax, y, pointIndex)
    updateMin(zMin, z, pointIndex)
    updateMax(zMax, z, pointIndex)

    const shoulderDistance = distance(point.tcp, shoulder)
    const baseDistance = Math.hypot(x, y, z)
    sumShoulderDistance += shoulderDistance
    sumBaseDistance += baseDistance
    if (shoulderDistance < minShoulderDistance) minShoulderDistance = shoulderDistance
    if (shoulderDistance > maxShoulderDistance) maxShoulderDistance = shoulderDistance
    if (baseDistance < minBaseDistance) minBaseDistance = baseDistance
    if (baseDistance > maxBaseDistance) maxBaseDistance = baseDistance
    updateMin(shoulderMin, shoulderDistance, pointIndex)
    updateMax(shoulderMax, shoulderDistance, pointIndex)
    updateMin(baseMin, baseDistance, pointIndex)
    updateMax(baseMax, baseDistance, pointIndex)
  }

  const shoulderExcess = maxShoulderDistance - shoulderUpperBound
  const baseExcess = maxBaseDistance - baseUpperBound
  if (shoulderExcess > WORKSPACE_BOUND_TOLERANCE) {
    throw new Error(
      `肩→TCP 最大距离 ${maxShoulderDistance} m 超过解析上界 ${shoulderUpperBound} m（超出 ${shoulderExcess} m > 容差 ${WORKSPACE_BOUND_TOLERANCE} m）`,
    )
  }
  if (baseExcess > WORKSPACE_BOUND_TOLERANCE) {
    throw new Error(
      `基座原点→TCP 最大距离 ${maxBaseDistance} m 超过解析上界 ${baseUpperBound} m（超出 ${baseExcess} m > 容差 ${WORKSPACE_BOUND_TOLERANCE} m）`,
    )
  }

  const mean = (sum: number): number => sum / sampleCount
  const summary: WorkspaceSummary = {
    jointRanges: robot.joints.map((joint, index) => ({
      id: joint.id,
      min: joint.min,
      max: joint.max,
      observedMin: jointObserved[index].min,
      observedMax: jointObserved[index].max,
      mean: mean(jointObserved[index].sum),
    })),
    tcpBounds: {
      x: { min: xMin.value, max: xMax.value },
      y: { min: yMin.value, max: yMax.value },
      z: { min: zMin.value, max: zMax.value },
    },
    tcpMean: [mean(sumX), mean(sumY), mean(sumZ)],
    shoulder: { position: shoulder, source: 'forwardKinematics(robot, zeros).joints[1].position' },
    shoulderDistance: {
      min: minShoulderDistance,
      max: maxShoulderDistance,
      mean: mean(sumShoulderDistance),
      upperBound: shoulderUpperBound,
      tolerance: WORKSPACE_BOUND_TOLERANCE,
      headroom: shoulderUpperBound - maxShoulderDistance,
      maxExcess: Math.max(0, shoulderExcess),
      withinUpperBound: true,
    },
    baseDistance: {
      min: minBaseDistance,
      max: maxBaseDistance,
      mean: mean(sumBaseDistance),
      upperBound: baseUpperBound,
      tolerance: WORKSPACE_BOUND_TOLERANCE,
      headroom: baseUpperBound - maxBaseDistance,
      maxExcess: Math.max(0, baseExcess),
      withinUpperBound: true,
    },
    extremes: {
      xMin: extremeFromPoint(points, xMin),
      xMax: extremeFromPoint(points, xMax),
      yMin: extremeFromPoint(points, yMin),
      yMax: extremeFromPoint(points, yMax),
      zMin: extremeFromPoint(points, zMin),
      zMax: extremeFromPoint(points, zMax),
      shoulderDistanceMin: extremeFromPoint(points, shoulderMin),
      shoulderDistanceMax: extremeFromPoint(points, shoulderMax),
      baseDistanceMin: extremeFromPoint(points, baseMin),
      baseDistanceMax: extremeFromPoint(points, baseMax),
    },
  }

  return {
    robotId: robot.id,
    robotName: robot.name,
    robotFamily: robot.family,
    seed,
    sampleCount,
    distribution: WORKSPACE_DISTRIBUTION,
    prng: 'mulberry32',
    jointOrder: robot.joints.map((joint) => joint.id),
    jointSource: robot.joints.map((joint) => ({ id: joint.id, min: joint.min, max: joint.max })),
    points,
    summary,
    notes: [
      '每轴独立 uniform[min,max] 采样关节角后做 FK，属于 joint-space-uniform，不是笛卡尔空间的均匀体积采样。',
      '固定种子的固定数量独立样本是随机近似：同种子逐点可复现，但不构成全空间覆盖证明，也不代表解析工作空间边界。',
      '只计算运动学可达位置；不检查碰撞、自碰撞、奇异/速度/力矩或任务可达性，不代表可安全执行。',
      '极值抽头指向 points 中的真实样本下标；观测范围随 seed 与样本数波动。',
    ],
  }
}
