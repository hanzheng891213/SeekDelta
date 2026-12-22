/**
 * V0.1-5 研究级轨迹采样：关节空间 MoveJ 采样与基座系末端直线 MoveL 连续逆解。
 *
 * 约束：
 * - 只依赖现有运动学（`forwardKinematics` / `solveIK` / `generateDefaultSeeds` / `evaluatePoseError`），
 *   不依赖 Vue、Three 渲染对象或 planner 的私有函数；返回值全部是普通、可 JSON 序列化的数据。
 * - 不跳过失败帧、不放宽 IK 容差、不补造关节角：`samples` 只保留已成功求解的帧，中断后的帧不再采样。
 * - 这是 `MoveJ` / `MoveL` 的研究级采样函数，不是产品规划器；接入产品前仍需整段验证（碰撞、限位、任务语义）。
 *
 * 坐标与单位：基座系、米、弧度、秒；姿态四元数顺序与产品一致为 `[x, y, z, w]`。
 */
import type { Pose, Quat, Vec3 } from '../domain/math'
import { isWithinLimits, type RobotDefinition, type RobotFamily } from '../domain/robot'
import {
  evaluatePoseError,
  forwardKinematics,
  generateDefaultSeeds,
  solveIK,
  type IKReason,
  type IKResult,
  type IKOptions,
  type IKStatus,
} from './kinematics'
import { clonePose, quatFromTuple, quatToTuple } from './math'

/* -------------------------------------------------------------------------- */
/* 关节空间 MoveJ 采样                                                         */
/* -------------------------------------------------------------------------- */

export type JointTrajectoryProfile = 'linear' | 'smoothstep'

export interface JointTrajectoryOptions {
  robot: RobotDefinition
  /** 轨迹总时长（s）。 */
  duration: number
  /** 固定时间步（s）；要求 `duration` 为它的整数倍（相对容差 1e-9），使样本数为 `duration / sampleInterval + 1`。 */
  sampleInterval: number
  /** 时间 → 路径进度映射：`linear` 为 u，`smoothstep` 为 3u² - 2u³（与 planner.ts 的 smoothStep 一致）。默认 `smoothstep`。 */
  profile?: JointTrajectoryProfile
}

export interface JointTrajectorySample {
  index: number
  /** 采样时刻（s），`k * sampleInterval`，末点精确等于 `duration`。 */
  time: number
  /** 归一化时间进度 u = k / frames ∈ [0, 1]，严格单调。 */
  progress: number
  /** 归一化路径进度：linear 为 u，smoothstep 为 3u² - 2u³；关节角 = start + (end - start) * pathProgress。 */
  pathProgress: number
  joints: number[]
}

export interface JointTrajectoryResult {
  robotId: string
  profile: JointTrajectoryProfile
  duration: number
  sampleInterval: number
  frames: number
  sampleCount: number
  startJoints: number[]
  endJoints: number[]
  samples: JointTrajectorySample[]
}

/**
 * 与 `src/simulation/planner.ts` 的 MoveJ 时间映射相同的 smoothstep：s(u) = u²(3 - 2u)。
 * 调用方保证 u ∈ [0, 1]；该函数不做钳制，与产品公式逐项一致。
 */
export function smoothStep(u: number): number {
  return u * u * (3 - 2 * u)
}

/** 把归一化时间进度 u 映射为归一化路径进度 s。 */
export function applyJointProfile(profile: JointTrajectoryProfile, u: number): number {
  if (profile === 'linear') return u
  if (profile === 'smoothstep') return smoothStep(u)
  throw new Error(`未知的关节采样 profile：${String(profile)}`)
}

function assertJointVector(joints: readonly number[], expectedLength: number, label: string): void {
  if (joints.length !== expectedLength) {
    throw new Error(`${label} 关节角数量应为 ${expectedLength}，实际为 ${joints.length}`)
  }
  if (!joints.every((value) => Number.isFinite(value))) {
    throw new Error(`${label} 含非有限关节角`)
  }
}

/**
 * 校验并解析固定时间网格。要求 duration / sampleInterval 为整数（相对容差 1e-9），
 * 返回间隔数 frames；样本数恒为 frames + 1（含 k = 0 与终点）。
 */
function resolveTimeGrid(duration: number, sampleInterval: number, label: string): { frames: number } {
  if (!Number.isFinite(duration) || duration <= 0) {
    throw new Error(`${label}：duration 必须为有限正数（s），实际为 ${String(duration)}`)
  }
  if (!Number.isFinite(sampleInterval) || sampleInterval <= 0) {
    throw new Error(`${label}：sampleInterval 必须为有限正数（s），实际为 ${String(sampleInterval)}`)
  }
  const ratio = duration / sampleInterval
  const frames = Math.round(ratio)
  if (frames < 1 || Math.abs(ratio - frames) > 1e-9 * Math.max(1, ratio)) {
    throw new Error(
      `${label}：duration (${duration}s) 必须为 sampleInterval (${sampleInterval}s) 的整数倍（相对容差 1e-9），实际比值 ${ratio}`,
    )
  }
  return { frames }
}

/**
 * 关节空间 MoveJ 采样：固定时间步、起止精确命中、关节角为起止构型的凸组合。
 *
 * - `profile: 'smoothstep'`（默认）与产品 planner 的 MoveJ 时间映射一致；`linear` 为匀速关节插值。
 * - 中间关节角 = start + (end - start) * s，s 为 pathProgress；s ∈ [0, 1]，因此起止构型在限位内时中间点也必在限位内。
 * - 端点直接取输入构型（不做数值插值误差），中间点仅做一次乘加。
 */
export function sampleJointTrajectory(
  startJoints: readonly number[],
  endJoints: readonly number[],
  options: JointTrajectoryOptions,
): JointTrajectoryResult {
  const { robot, duration, sampleInterval } = options
  const profile = options.profile ?? 'smoothstep'
  const jointCount = robot.joints.length
  assertJointVector(startJoints, jointCount, 'startJoints')
  assertJointVector(endJoints, jointCount, 'endJoints')
  if (!isWithinLimits(robot, startJoints)) throw new Error('startJoints 超出关节限位')
  if (!isWithinLimits(robot, endJoints)) throw new Error('endJoints 超出关节限位')
  const { frames } = resolveTimeGrid(duration, sampleInterval, 'sampleJointTrajectory')

  const start = startJoints.slice()
  const end = endJoints.slice()
  const samples: JointTrajectorySample[] = []
  for (let k = 0; k <= frames; k += 1) {
    const progress = k / frames
    const pathProgress = k === 0 ? 0 : k === frames ? 1 : applyJointProfile(profile, progress)
    let joints: number[]
    if (k === 0) joints = start.slice()
    else if (k === frames) joints = end.slice()
    else joints = start.map((value, index) => value + ((end[index] ?? value) - value) * pathProgress)
    samples.push({
      index: k,
      time: k === frames ? duration : k * sampleInterval,
      progress,
      pathProgress,
      joints,
    })
  }

  return {
    robotId: robot.id,
    profile,
    duration,
    sampleInterval,
    frames,
    sampleCount: frames + 1,
    startJoints: start,
    endJoints: end,
    samples,
  }
}

/**
 * 取落在已有采样网格上的关节样本（不插值、不构造新值）；未落在网格上时返回 null。
 * 用于核对“细采样在粗采样时间处与粗采样值一致”，避免用另一套插值公式重新计算。
 */
export function jointSampleAtTime(
  trajectory: JointTrajectoryResult,
  time: number,
  tolerance = 1e-9,
): JointTrajectorySample | null {
  if (!Number.isFinite(time)) return null
  const index = Math.round(time / trajectory.sampleInterval)
  const sample = trajectory.samples[index]
  if (!sample) return null
  return Math.abs(sample.time - time) <= tolerance ? sample : null
}

/* -------------------------------------------------------------------------- */
/* 基座系末端直线 MoveL 连续逆解                                               */
/* -------------------------------------------------------------------------- */

export interface LinearIKSettings {
  maxIterations: number
  damping: number
  positionTolerance: number
  orientationTolerance: number
  maxStepRad: number
  positionWeight: number
  orientationWeight: number
}

/**
 * 研究用固定 IK 参数：与 planner.ts 的 MoveL 一致（120 次迭代、0.18 rad 步长上限、
 * 0.5 mm / 2 mrad 收敛阈值）。每次调用显式传入，不依赖 solveIK 的默认值。
 */
export const LINEAR_IK_SETTINGS: Readonly<LinearIKSettings> = Object.freeze({
  maxIterations: 120,
  damping: 0.025,
  positionTolerance: 5e-4,
  orientationTolerance: 2e-3,
  maxStepRad: 0.18,
  positionWeight: 1,
  orientationWeight: 0.38,
})

export type LinearEndpointMode = 'endPose' | 'endJoints'

export type LinearFailureCategory =
  | 'geometric-precheck-beyond-reach'
  | 'geometric-precheck-below-mount-plane'
  | 'invalid-target'
  | 'invalid-seed'
  | 'ik-not-converged'
  | 'unexpected-failure'

export interface LinearCartesianPathOptions {
  robot: RobotDefinition
  startJoints: readonly number[]
  /** 末端目标位姿（基座系）。与 `endJoints` 必须且只能提供一个。 */
  endPose?: Pose
  /** 末端目标关节角；提供时终点直接取该构型（同产品 planner MoveL 端点策略），目标位姿由 FK 得到。 */
  endJoints?: readonly number[]
  duration: number
  /** 固定时间步（s）；要求 `duration` 为它的整数倍（相对容差 1e-9）。 */
  sampleInterval: number
  /** 工作平面下限（基座系 Y，m），原样传给 solveIK；低于它的中间帧按 `below-mount-plane` 失败，不跳过。 */
  minY: number
  /** 覆盖 LINEAR_IK_SETTINGS 中的字段（仍显式传入 solveIK；默认全部为固定值）。 */
  ik?: Partial<LinearIKSettings>
  /** 连续种子失败后是否回退到 generateDefaultSeeds；默认 true。回退仍使用同一目标与容差。 */
  useDefaultSeedFallback?: boolean
}

/**
 * 求解器在 lastJoints 处计算的奇异指标快照（kinematics 并行增量的诊断字段）。
 * 旧基线不提供该字段时，调用结果对应位置为 null，不影响基础残差/失败记录。
 */
export interface IKSingularitySnapshot {
  singularValues: number[]
  minSingularValue: number
  maxSingularValue: number
  conditionNumber: number | null
  manipulability: number
  nearSingular: boolean
}

/** 单次种子尝试的摘要（IKResult.attempts 的逐项快照；仅求解器提供时存在）。 */
export interface IKPerSeedAttemptRecord {
  seedIndex: number
  solved: boolean
  reason: IKReason
  iterations: number
  positionError: number
  orientationError: number
  weightedError: number
  lastJoints: number[]
  limitMarginRad: number
  atJointLimit: boolean
}

/**
 * 单次 solveIK 调用的诊断摘要（取自 IKResult）。
 * 前 8 个字段是基线 IKResult 已有的；failurePhase / limitMarginRad / singularity / attempts
 * 来自并行增量新增的诊断字段（运行时按结构读取，未就绪时为 null）。
 */
export interface IKAttemptRecord {
  status: IKStatus
  reason: IKReason
  iterations: number
  positionError: number
  orientationError: number
  usedSeedIndex: number
  seedsTried: number
  /** 失败阶段（precheck / seed-validation / iteration）；成功或旧基线为 null。 */
  failurePhase: string | null
  /** 求解器保留的末态关节角：not-converged 为最佳失败尝试末态，unreachable 预检为零种子参考末态。 */
  lastJoints: number[] | null
  /** lastJoints（成功时为解）到最近关节限位的最小距离（rad）；无诊断字段时为 null。 */
  limitMarginRad: number | null
  /** lastJoints（成功时为解）处的奇异指标；无诊断字段时为 null。 */
  singularity: IKSingularitySnapshot | null
  /** 请求 recordAttempts 时求解器给出的逐种子尝试摘要；未提供时为 null。 */
  attempts: IKPerSeedAttemptRecord[] | null
}

export interface LinearFallbackAttemptRecord extends IKAttemptRecord {
  /** 本次回退传入的确定性种子数量（generateDefaultSeeds 的结果）。 */
  seedCount: number
}

export type LinearSeedSource = 'given-start-joints' | 'given-end-joints' | 'continuous-seed' | 'default-seeds'

export interface LinearSeedRecord {
  frameIndex: number
  progress: number
  time: number
  targetPose: Pose
  /** 本帧首种子：上一帧的成功关节角（第 1 帧即 startJoints）。 */
  initialSeed: number[]
  initialSeedSource: 'start-joints' | 'previous-frame-solution'
  initialAttempt: IKAttemptRecord
  /** 连续种子失败后按 generateDefaultSeeds 的回退尝试；未回退时为 null。 */
  fallbackAttempt: LinearFallbackAttemptRecord | null
  outcome: 'solved' | 'failed'
  adoptedSeedSource: 'continuous-seed' | 'default-seeds' | null
  adoptedSeedIndex: number | null
  adoptedJoints: number[] | null
}

export interface LinearCartesianSample {
  frameIndex: number
  /** 采样时刻（s）；末点精确等于 duration。 */
  time: number
  /** 归一化时间进度 u = k / frames。 */
  progress: number
  targetPose: Pose
  joints: number[]
  /** 由 FK(sample.joints) 对 targetPose 回代重算的位置残差（m），不直接信任求解器自报值。 */
  positionError: number
  /** 由 FK(sample.joints) 对 targetPose 回代重算的姿态残差（rad，旋转向量模长）。 */
  orientationError: number
  iterations: number
  status: IKStatus
  /** 正常帧为 IKReason（'converged'）；起/终点由给定关节角直接命中时为 'start-joints' / 'end-joints'。 */
  reason: IKReason | 'start-joints' | 'end-joints'
  seedSource: LinearSeedSource
  /** 实际采用解对应的种子：连续种子调用为 0；回退调用为 generateDefaultSeeds 内的下标；起/终点为 0。 */
  seedIndex: number
  /** 实际采用解的那次 solveIK 调用尝试过的种子数（起/终点为 0）。 */
  seedsTried: number
  fallbackUsed: boolean
}

export interface LinearPathFailure {
  /** 首次求解失败的帧下标（0 为起点，totalFrames - 1 为终点）。失败帧不在 samples 中。 */
  frameIndex: number
  progress: number
  time: number
  targetPose: Pose
  /** 失败 IK 调用返回的末次位置残差（m，按 IK 结果原样记录；对超界预判为参考零位种子的残差）。 */
  positionError: number
  /** 失败 IK 调用返回的末次姿态残差（rad，按 IK 结果原样记录）。 */
  orientationError: number
  ikStatus: IKStatus
  reason: IKReason
  iterations: number
  /** 最终采用的那次 IK 调用尝试过的种子数（回退成功可用时即 generateDefaultSeeds 的数量）。 */
  seedsTried: number
  /** 连续种子调用 + 回退调用合计尝试的种子数。 */
  totalSeedsTried: number
  /** 失败阶段（precheck / seed-validation / iteration）；IKResult 未提供时为 null。 */
  failurePhase: string | null
  /** 失败时求解器保留的末态关节角（not-converged 为最佳失败尝试；超界预检为零种子参考末态）；无则为 null。 */
  lastJoints: number[] | null
  /** lastJoints 到最近关节限位的最小距离（rad）；无诊断字段时为 null。 */
  lastJointsLimitMarginRad: number | null
  /** lastJoints 处的奇异指标（用于判断是否接近奇异/限位）；无诊断字段时为 null。 */
  lastJointsSingularity: IKSingularitySnapshot | null
  /** 失败发生在“连续逆解的单个中间/终点帧求解”环节，不是对整条路径的全局不可行判定。 */
  stage: 'continuous-ik-frame'
  /** 对失败原因的分类；只有几何预检类才可称为该帧目标几何不可达，数值未收敛不等于无解。 */
  failureCategory: LinearFailureCategory
  /** 失败帧之前最后一个有效帧（用于定位中断位置；不作为失败帧解使用）。 */
  lastSolvedFrame: {
    frameIndex: number
    progress: number
    time: number
    targetPose: Pose
    joints: number[]
  } | null
  /** 失败后未再尝试/未再采样任何后续帧（恒为 0，显式字段便于核查“未补造”）。 */
  attemptedFramesAfterFailure: 0
  /** 失败帧对应的种子链记录（与 seedChain 最后一项相同）。 */
  seedRecord: LinearSeedRecord
}

export interface LinearCartesianPathConfig {
  robotId: string
  robotFamily: RobotFamily
  startJoints: number[]
  endJoints: number[] | null
  startPose: Pose
  endPose: Pose
  endpointMode: LinearEndpointMode
  duration: number
  sampleInterval: number
  frames: number
  totalFrames: number
  minY: number
  positionInterpolation: 'linear'
  orientationInterpolation: 'slerp'
  quaternionOrder: 'xyzw'
  ik: LinearIKSettings
  seedPolicy: {
    firstFrameSeed: 'start-joints'
    subsequentFrameSeed: 'previous-frame-solution'
    fallback: 'generateDefaultSeeds(robot, targetPose)' | null
    fallbackEnabled: boolean
  }
}

export interface LinearCartesianPathResult {
  robotId: string
  complete: boolean
  totalFrames: number
  /** 只包含已成功求解的帧（frameIndex 从 0 连续到 samples.length - 1）；失败帧及之后的帧绝不进入。 */
  samples: LinearCartesianSample[]
  failure: LinearPathFailure | null
  config: LinearCartesianPathConfig
  /** 每帧首种子（上一帧解）与尝试摘要，显式记录位置/姿态初始种子链；起点不跑 IK，故从 frameIndex 1 开始。 */
  seedChain: LinearSeedRecord[]
}

type DiagnosticIKResult = IKResult & {
  lastJoints?: unknown
  limitMarginRad?: unknown
  singularity?: unknown
  failurePhase?: unknown
  attempts?: unknown
}

function isFiniteNumberArray(value: unknown): value is number[] {
  return Array.isArray(value) && value.every((item) => typeof item === 'number' && Number.isFinite(item))
}

/**
 * 读取求解器可能新增的诊断字段：全部按 unknown 结构校验后拷贝为普通数据。
 * 并行增量未合入或字段缺失时返回 null，不影响基于基线字段的失败记录。
 */
function readFiniteNumber(value: unknown): number | null {
  return typeof value === 'number' && Number.isFinite(value) ? value : null
}

function readLastJoints(result: IKResult): number[] | null {
  const candidate = (result as DiagnosticIKResult).lastJoints
  // 空数组（例如 0 自由度）不视为有效末态；本轮只使用 6R，长度恒为 6。
  if (isFiniteNumberArray(candidate) && candidate.length > 0) return candidate.slice()
  // 旧基线：失败时 joints 为 null，成功时 joints 是解（成功路径不依赖 lastJoints）。
  return null
}

function readSingularity(result: IKResult): IKSingularitySnapshot | null {
  const raw = (result as DiagnosticIKResult).singularity
  if (!raw || typeof raw !== 'object') return null
  const value = raw as unknown as Record<string, unknown>
  if (!isFiniteNumberArray(value.singularValues)) return null
  const min = readFiniteNumber(value.minSingularValue)
  const max = readFiniteNumber(value.maxSingularValue)
  const manipulability = readFiniteNumber(value.manipulability)
  if (min === null || max === null || manipulability === null) return null
  const conditionNumber =
    value.conditionNumber === null ? null : readFiniteNumber(value.conditionNumber)
  if (value.conditionNumber !== null && conditionNumber === null) return null
  if (typeof value.nearSingular !== 'boolean') return null
  return {
    singularValues: value.singularValues.slice(),
    minSingularValue: min,
    maxSingularValue: max,
    conditionNumber,
    manipulability,
    nearSingular: value.nearSingular,
  }
}

function readAttempts(result: IKResult): IKPerSeedAttemptRecord[] | null {
  const raw = (result as DiagnosticIKResult).attempts
  if (!Array.isArray(raw)) return null
  const records: IKPerSeedAttemptRecord[] = []
  for (const entry of raw) {
    if (!entry || typeof entry !== 'object') return null
    const item = entry as unknown as Record<string, unknown>
    if (
      typeof item.seedIndex !== 'number' ||
      typeof item.solved !== 'boolean' ||
      typeof item.reason !== 'string' ||
      typeof item.iterations !== 'number' ||
      typeof item.positionError !== 'number' ||
      typeof item.orientationError !== 'number' ||
      typeof item.weightedError !== 'number' ||
      !isFiniteNumberArray(item.lastJoints) ||
      typeof item.limitMarginRad !== 'number' ||
      typeof item.atJointLimit !== 'boolean'
    ) {
      return null
    }
    records.push({
      seedIndex: item.seedIndex,
      solved: item.solved,
      reason: item.reason as IKReason,
      iterations: item.iterations,
      positionError: item.positionError,
      orientationError: item.orientationError,
      weightedError: item.weightedError,
      lastJoints: item.lastJoints.slice(),
      limitMarginRad: item.limitMarginRad,
      atJointLimit: item.atJointLimit,
    })
  }
  return records
}

function summarizeAttempt(result: IKResult): IKAttemptRecord {
  const diagnostic = result as DiagnosticIKResult
  return {
    status: result.status,
    reason: result.reason,
    iterations: result.iterations,
    positionError: result.positionError,
    orientationError: result.orientationError,
    usedSeedIndex: result.usedSeedIndex,
    seedsTried: result.seedsTried,
    failurePhase: typeof diagnostic.failurePhase === 'string' ? diagnostic.failurePhase : null,
    lastJoints: readLastJoints(result),
    limitMarginRad: readFiniteNumber(diagnostic.limitMarginRad),
    singularity: readSingularity(result),
    attempts: readAttempts(result),
  }
}

/**
 * 调用 solveIK 并请求逐种子尝试摘要（recordAttempts 是并行增量的可选字段；
 * 通过交集类型透传，即使该字段尚未合入也不会影响基线求解）。
 */
function solveWithAttempts(
  robot: RobotDefinition,
  target: Pose,
  seeds: readonly (readonly number[])[],
  minY: number,
  ikSettings: LinearIKSettings,
): IKResult {
  const request: IKOptions & { recordAttempts?: boolean } = { seeds, minY, ...ikSettings }
  request.recordAttempts = true
  return solveIK(robot, target, request)
}

function resolveIkSettings(overrides: Partial<LinearIKSettings> | undefined): LinearIKSettings {
  const resolved: LinearIKSettings = { ...LINEAR_IK_SETTINGS, ...(overrides ?? {}) }
  for (const [key, value] of Object.entries(resolved)) {
    if (typeof value !== 'number' || !Number.isFinite(value)) {
      throw new Error(`IK 参数 ${key} 必须为有限数值，实际为 ${String(value)}`)
    }
  }
  if (resolved.maxIterations < 0 || !Number.isInteger(resolved.maxIterations)) {
    throw new Error(`IK 参数 maxIterations 必须为非负整数，实际为 ${resolved.maxIterations}`)
  }
  if (resolved.damping < 0 || resolved.maxStepRad <= 0) throw new Error('IK 参数 damping 需 >= 0 且 maxStepRad 需 > 0')
  if (resolved.positionTolerance <= 0 || resolved.orientationTolerance <= 0) {
    throw new Error('IK 参数 positionTolerance / orientationTolerance 必须为正数')
  }
  if (resolved.positionWeight < 0 || resolved.orientationWeight < 0) throw new Error('IK 权重不能为负')
  return resolved
}

function normalizePose(pose: Pose, label: string, robot: RobotDefinition): Pose {
  if (
    pose.position.length !== 3 ||
    pose.quaternion.length !== 4 ||
    !pose.position.every((value) => Number.isFinite(value)) ||
    !pose.quaternion.every((value) => Number.isFinite(value))
  ) {
    throw new Error(`${label} 必须为有限的 position[3] 与 quaternion[4]`)
  }
  const [qx, qy, qz, qw] = pose.quaternion
  if (Math.hypot(qx, qy, qz, qw) < 1e-9) throw new Error(`${label} 四元数模长为 0`)
  // 与产品一致：单位四元数 [x, y, z, w]；quatFromTuple 先归一化。
  const quaternion = quatToTuple(quatFromTuple(pose.quaternion as Quat))
  if (!quaternion.every((value) => Number.isFinite(value))) {
    throw new Error(`${label} 四元数归一化后含非有限值（机器人 ${robot.id}）`)
  }
  return { position: [pose.position[0], pose.position[1], pose.position[2]] as Vec3, quaternion }
}

/**
 * 末端位姿插值：位置线性、姿态沿最短弧 slerp（three Quaternion.slerp，与 planner.ts 的 lerpPose 一致）。
 * u = 0 / 1 时直接返回输入位姿的副本（端点精确命中，不发生数值偏移）。
 */
export function interpolatePose(start: Pose, end: Pose, progress: number): Pose {
  const u = Math.min(1, Math.max(0, progress))
  if (u === 0) return clonePose(start)
  if (u === 1) return clonePose(end)
  const qa = quatFromTuple(start.quaternion)
  const qb = quatFromTuple(end.quaternion)
  const quaternion = quatToTuple(qa.slerp(qb, u))
  return {
    position: [
      start.position[0] + (end.position[0] - start.position[0]) * u,
      start.position[1] + (end.position[1] - start.position[1]) * u,
      start.position[2] + (end.position[2] - start.position[2]) * u,
    ] as Vec3,
    quaternion,
  }
}

function classifyFailure(result: IKResult): LinearFailureCategory {
  if (result.status === 'solved') return 'unexpected-failure'
  if (result.status === 'unreachable' && result.reason === 'beyond-reach') return 'geometric-precheck-beyond-reach'
  if (result.status === 'unreachable' && result.reason === 'below-mount-plane') return 'geometric-precheck-below-mount-plane'
  if (result.reason === 'invalid-target') return 'invalid-target'
  if (result.reason === 'invalid-seed') return 'invalid-seed'
  if (result.status === 'not-converged' || result.status === 'unreachable') return 'ik-not-converged'
  return 'unexpected-failure'
}

/**
 * 基座系末端直线 MoveL 连续逆解（研究级）。
 *
 * 帧定义：frames = duration / sampleInterval（整数倍要求），totalFrames = frames + 1；
 * 第 k 帧 u = k / frames，time = k * sampleInterval（末点取 duration），
 * targetPose = 位置线性插值 + 四元数 slerp（见 interpolatePose）。
 *
 * 起点：targetPose = FK(startJoints)，joints = startJoints，残差按 FK 回代记为 0，不跑 IK。
 * 中间帧：首种子固定为上一帧成功解（第 1 帧即 startJoints）；先用 `seeds: [首种子]` 求解；
 *   仅当失败且允许回退时，用 generateDefaultSeeds(robot, targetPose) 的确定性多种子对**同一目标、同一容差**
 *   再求解一次。每次调用的尝试摘要都写入 seedChain。
 * 终点：endPose 模式下与中间帧同样走连续 IK；endJoints 模式下直接取给定构型（同产品 planner 端点策略）。
 * 任一帧在回退后仍未求得满足容差的解：立即停止，该帧写入 failure，之后的帧不再尝试也不再进入 samples；
 * 不补造关节角，complete 保持 false。
 */
export function sampleLinearCartesianPath(options: LinearCartesianPathOptions): LinearCartesianPathResult {
  const { robot, startJoints, duration, sampleInterval, minY } = options
  const jointCount = robot.joints.length
  assertJointVector(startJoints, jointCount, 'startJoints')
  if (!isWithinLimits(robot, startJoints)) throw new Error('startJoints 超出关节限位')
  if (!Number.isFinite(minY)) throw new Error(`minY 必须为有限数值（基座系 Y，m），实际为 ${String(minY)}`)

  const hasEndPose = options.endPose !== undefined
  const hasEndJoints = options.endJoints !== undefined
  if (hasEndPose === hasEndJoints) {
    throw new Error('sampleLinearCartesianPath：必须且只能提供 endPose 与 endJoints 之一')
  }

  const { frames } = resolveTimeGrid(duration, sampleInterval, 'sampleLinearCartesianPath')
  const totalFrames = frames + 1
  const ikSettings = resolveIkSettings(options.ik)
  const fallbackEnabled = options.useDefaultSeedFallback ?? true

  const start = startJoints.slice()
  const startPose = clonePose(forwardKinematics(robot, start).tcp)
  if (startPose.position[1] < minY) {
    throw new Error(
      `起点 TCP 的基座系 Y=${startPose.position[1]} 低于 minY=${minY}；请检查 startJoints 或 minY，避免起点未经过 IK 预检却在后续帧失败`,
    )
  }

  let endJoints: number[] | null = null
  let endPose: Pose
  if (hasEndJoints) {
    assertJointVector(options.endJoints as readonly number[], jointCount, 'endJoints')
    endJoints = (options.endJoints as readonly number[]).map((value) => value)
    if (!isWithinLimits(robot, endJoints)) throw new Error('endJoints 超出关节限位')
    endPose = normalizePose(clonePose(forwardKinematics(robot, endJoints).tcp), 'endJoints 的 FK 位姿', robot)
  } else {
    endPose = normalizePose(options.endPose as Pose, 'endPose', robot)
  }
  const endpointMode: LinearEndpointMode = endJoints ? 'endJoints' : 'endPose'

  const samples: LinearCartesianSample[] = []
  const seedChain: LinearSeedRecord[] = []
  let failure: LinearPathFailure | null = null

  // 第 0 帧：给定起点，精确命中 FK(startJoints)。
  samples.push({
    frameIndex: 0,
    time: 0,
    progress: 0,
    targetPose: clonePose(startPose),
    joints: start.slice(),
    positionError: 0,
    orientationError: 0,
    iterations: 0,
    status: 'solved',
    reason: 'start-joints',
    seedSource: 'given-start-joints',
    seedIndex: 0,
    seedsTried: 0,
    fallbackUsed: false,
  })

  let previousJoints = start.slice()
  for (let k = 1; k <= frames; k += 1) {
    const progress = k / frames
    const time = k === frames ? duration : k * sampleInterval
    const targetPose = k === frames ? clonePose(endPose) : interpolatePose(startPose, endPose, progress)

    // 给定终点构型模式：末帧直接取给定关节角（同 planner.ts 的 MoveL 终点策略），不跑 IK。
    if (k === frames && endJoints) {
      const residual = evaluatePoseError(robot, endJoints, targetPose)
      samples.push({
        frameIndex: k,
        time,
        progress,
        targetPose: clonePose(targetPose),
        joints: endJoints.slice(),
        positionError: residual.positionError,
        orientationError: residual.orientationError,
        iterations: 0,
        status: 'solved',
        reason: 'end-joints',
        seedSource: 'given-end-joints',
        seedIndex: 0,
        seedsTried: 0,
        fallbackUsed: false,
      })
      previousJoints = endJoints.slice()
      break
    }

    // 首种子：上一帧的成功解（第 1 帧即给定 startJoints）。
    const initialSeed = previousJoints.slice()
    const initialSeedSource: LinearSeedRecord['initialSeedSource'] = k === 1 ? 'start-joints' : 'previous-frame-solution'
    const initialResult = solveWithAttempts(robot, targetPose, [initialSeed], minY, ikSettings)

    let finalResult: IKResult = initialResult
    let fallbackAttempt: LinearFallbackAttemptRecord | null = null
    let adoptedSeedSource: 'continuous-seed' | 'default-seeds' | null = null

    if (initialResult.status === 'solved' && initialResult.joints) {
      adoptedSeedSource = 'continuous-seed'
    } else if (fallbackEnabled) {
      const defaultSeeds = generateDefaultSeeds(robot, targetPose)
      if (defaultSeeds.length > 0) {
        const fallbackResult = solveWithAttempts(robot, targetPose, defaultSeeds, minY, ikSettings)
        fallbackAttempt = { ...summarizeAttempt(fallbackResult), seedCount: defaultSeeds.length }
        finalResult = fallbackResult
        if (fallbackResult.status === 'solved' && fallbackResult.joints) adoptedSeedSource = 'default-seeds'
      }
    }

    const solvedJoints =
      finalResult.status === 'solved' && finalResult.joints !== null ? finalResult.joints.slice() : null
    if (solvedJoints) {
      if (solvedJoints.length !== jointCount || !solvedJoints.every((value) => Number.isFinite(value))) {
        throw new Error(`IK 返回了无效关节角（帧 ${k}）`)
      }
      if (!isWithinLimits(robot, solvedJoints)) {
        throw new Error(`IK 返回了超出关节限位的解（帧 ${k}），拒绝写入 samples`)
      }
    }
    const solved = solvedJoints !== null && adoptedSeedSource !== null

    const seedRecord: LinearSeedRecord = {
      frameIndex: k,
      progress,
      time,
      targetPose: clonePose(targetPose),
      initialSeed,
      initialSeedSource,
      initialAttempt: summarizeAttempt(initialResult),
      fallbackAttempt,
      outcome: solved ? 'solved' : 'failed',
      adoptedSeedSource: solved ? adoptedSeedSource : null,
      adoptedSeedIndex: solved ? finalResult.usedSeedIndex : null,
      adoptedJoints: solved ? solvedJoints.slice() : null,
    }
    seedChain.push(seedRecord)

    if (!solved) {
      const lastSample = samples[samples.length - 1]
      const finalDiagnostic = finalResult as DiagnosticIKResult
      const lastSolvedFrame = lastSample
        ? {
            frameIndex: lastSample.frameIndex,
            progress: lastSample.progress,
            time: lastSample.time,
            targetPose: clonePose(lastSample.targetPose),
            joints: lastSample.joints.slice(),
          }
        : null
      failure = {
        frameIndex: k,
        progress,
        time,
        targetPose: clonePose(targetPose),
        positionError: finalResult.positionError,
        orientationError: finalResult.orientationError,
        ikStatus: finalResult.status,
        reason: finalResult.reason,
        iterations: finalResult.iterations,
        seedsTried: finalResult.seedsTried,
        totalSeedsTried: initialResult.seedsTried + (fallbackAttempt?.seedsTried ?? 0),
        failurePhase: typeof finalDiagnostic.failurePhase === 'string' ? finalDiagnostic.failurePhase : null,
        lastJoints: readLastJoints(finalResult),
        lastJointsLimitMarginRad: readFiniteNumber(finalDiagnostic.limitMarginRad),
        lastJointsSingularity: readSingularity(finalResult),
        stage: 'continuous-ik-frame',
        failureCategory: classifyFailure(finalResult),
        lastSolvedFrame,
        attemptedFramesAfterFailure: 0,
        seedRecord,
      }
      // 立即停止：失败帧不入 samples，后续帧不再求解，不补造关节角。
      break
    }

    const joints = solvedJoints as number[]
    // 回代重算残差：不直接信任求解器自报的 positionError / orientationError。
    const residual = evaluatePoseError(robot, joints, targetPose)
    samples.push({
      frameIndex: k,
      time,
      progress,
      targetPose: clonePose(targetPose),
      joints: joints.slice(),
      positionError: residual.positionError,
      orientationError: residual.orientationError,
      iterations: finalResult.iterations,
      status: 'solved',
      reason: finalResult.reason,
      seedSource: adoptedSeedSource as 'continuous-seed' | 'default-seeds',
      seedIndex: finalResult.usedSeedIndex,
      seedsTried: finalResult.seedsTried,
      fallbackUsed: adoptedSeedSource === 'default-seeds',
    })
    previousJoints = joints.slice()
  }

  const complete = failure === null && samples.length === totalFrames && samples.every((sample) => sample.status === 'solved')

  const config: LinearCartesianPathConfig = {
    robotId: robot.id,
    robotFamily: robot.family,
    startJoints: start.slice(),
    endJoints: endJoints ? endJoints.slice() : null,
    startPose: clonePose(startPose),
    endPose: clonePose(endPose),
    endpointMode,
    duration,
    sampleInterval,
    frames,
    totalFrames,
    minY,
    positionInterpolation: 'linear',
    orientationInterpolation: 'slerp',
    quaternionOrder: 'xyzw',
    ik: { ...ikSettings },
    seedPolicy: {
      firstFrameSeed: 'start-joints',
      subsequentFrameSeed: 'previous-frame-solution',
      fallback: fallbackEnabled ? 'generateDefaultSeeds(robot, targetPose)' : null,
      fallbackEnabled,
    },
  }

  return {
    robotId: robot.id,
    complete,
    totalFrames,
    samples,
    failure,
    config,
    seedChain,
  }
}
