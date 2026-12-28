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
  SequenceSample,
  WorkpieceState,
} from '../domain/motion'
import { MOTION_PLAN_FORMAT, type MotionPlan, type MotionPlanCommand } from '../domain/motionPlan'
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
import { quatFromTuple, quatToTuple, vecFromTuple } from './math'
import { compileMotionPlan } from './motionPlanCompiler'
import {
  aggregateValidationEvents,
  finiteOrNull,
  type CompiledValidationResult,
  type FailureCategory,
  type FailureDiagnostics,
  type FailurePhase,
  type GeometricReachEvidence,
  type IkAttemptsSummary,
  type IkDiagnostic,
  type IkStatusReasonCount,
  type LastJointsSource,
  type RejectedCandidateSummary,
  type RejectedPair,
  type RelatedObjectRef,
  type SearchDiagnostic,
  type ValidationCheckConfig,
  type ValidationViolation,
  type ValidationViolationCode,
} from './resultContract'
import { getSupportSurfaces, isSupportedRestPose } from './support'
import { evaluateSupportContact, SUPPORT_CONTACT_RULE_VERSION } from '../domain/supportContactRules'
import type { WorkpieceRuntimeState } from '../domain/workpieceRuntime'
import { searchBoxGraspCandidates, type GraspCandidateSearch } from './graspStrategies'
import type { ManualGraspTeaching } from '../domain/manualGraspTeaching'
import {
  CONTACT_RULES,
  CONTACT_RULE_VERSION,
  isAllowedFingerPadContact,
  recordAcceptedContact,
} from './contactRules'
import type { AcceptedContactSummary } from './resultContract'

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
  | 'workpiece-not-stable'
  | 'workpiece-out-of-bounds'

export interface PlanFailure {
  code: PlanFailureCode
  detail: string
  objectId?: string
  stage?: string
  /**
   * V0.1-6 结构化失败诊断（可选，旧调用可忽略）：失败阶段/原因分类、IK 末态与残差、种子/预算、
   * RRT 配置与实际迭代、被拒候选摘要、相关对象与几何上界证据。
   */
  diagnostics?: FailureDiagnostics
  /** 解后校验失败时保留的刚生成完整候选（仅 code==='validation-failed' 时给出）。 */
  candidate?: CompiledSequence
  /** 与 candidate 对应的验证结果（保留结构化 violations / events / 检查配置）。 */
  validation?: SequenceValidationResult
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
  /**
   * 受控实验用 RRT-Connect 搜索预算（每次路径搜索的迭代次数上限）。缺省沿用
   * approach 1500 / transit 1800 / return 1600；必须为非负整数，否则返回 invalid-start。
   * 预算内未找到只表示“当前规划条件下未找到”，不是无解证明。
   */
  searchBudget?: Partial<{ approach: number; transit: number; return: number }>
  /**
   * 受控实验用点位 IK（solveAtPose：取件/放置）最大迭代次数，缺省 180。
   * 仅用于受控实验；MoveL 连续逆解保持 120 次不变。必须为非负整数，否则返回 invalid-start。
   */
  ikMaxIterations?: number
  /**
   * V2.0-2A：活动工件的运行时状态（运动 / 越界）。仅用于静态抓取前置门禁；
   * 缺省视为旧调用方没有该信息，保持原有行为。
   */
  assetStates?: Record<string, Pick<WorkpieceRuntimeState, 'motion' | 'outOfBounds'>>
  /**
   * V2.0 G04：人工示教抓取（手动给定开度 / 夹持姿态 / 接近方向）。作为优先候选进入与自动候选
   * 完全相同的 IK、接近 / 脱离碰撞与整体验证；不绕过任何检查，失败时同样回退到自动候选。
   */
  manualGrasp?: ManualGraspTeaching | null
  /** 仅使用 manualGrasp 候选（不回退自动候选），用于受控失败对照。 */
  manualGraspOnly?: boolean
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
  /** 失败诊断用：沿用既有 stage 文本（start-to-pick / carry-transit / return-home / manual-path）。 */
  stage?: string
  route?: SearchDiagnostic['route']
}

const APPROACH_CLEARANCES = [0.14, 0.2, 0.26, 0.34, 0.42] as const
const SEED_LIMIT = 56

/** 与既有硬编码保持一致的默认搜索/IK 预算（默认行为不得改变）。 */
const DEFAULT_SEARCH_BUDGET = { approach: 1500, transit: 1800, return: 1600 } as const
const DEFAULT_IK_MAX_ITERATIONS = 180
const RRT_SEED = 0x5eed6a1b
const RRT_SEED_HEX = '0x5eed6a1b'
const RRT_STEP_SIZE_RAD = 0.24
const RRT_SEARCH_MAX_RAD_STEP = 0.006
const RRT_SHORTCUT_ATTEMPTS = 70
const REJECTED_CANDIDATE_RECORD_LIMIT = 64

const VALIDATION_FAILURE_LIMIT = 15
const VALIDATION_SUBSTEP_MAX_JOINT_RAD = 0.006
const VALIDATION_SUBSTEP_MAX_LINEAR_M = 0.006
const VALIDATION_CONTACT_TOLERANCE_M = 0.0008
const VALIDATION_COLLISION_MODEL =
  '机械臂凸包体 + 夹持物 OBB 对静态碰撞体/场景资产 OBB（GJK + SAT），接触容差 0.8 mm；关节限位用 isWithinLimits'

function makeEmptyFailureDiagnostics(input: {
  category: FailureCategory
  phase: FailurePhase
  stage: string
  reason: string
  wording: string
  relatedObjects?: RelatedObjectRef[]
  notes?: string[]
}): FailureDiagnostics {
  return {
    category: input.category,
    phase: input.phase,
    stage: input.stage,
    reason: input.reason,
    wording: input.wording,
    relatedObjects: input.relatedObjects ? input.relatedObjects.map((item) => ({ ...item })) : [],
    ik: null,
    ikAttempts: null,
    search: null,
    searchAttempts: [],
    geometric: null,
    rejectedCandidates: [],
    rejectedCandidateCount: 0,
    convergedButBlocked: 0,
    notes: input.notes ? [...input.notes] : [],
  }
}

function dedupeRelatedObjects(items: readonly RelatedObjectRef[]): RelatedObjectRef[] {
  const seen = new Map<string, RelatedObjectRef>()
  for (const item of items) {
    const key = `${item.id}|${item.role ?? ''}`
    if (!seen.has(key)) seen.set(key, { ...item })
  }
  return [...seen.values()]
}

function workpieceRelated(active: AssetInstance, placed = false): RelatedObjectRef {
  return { id: active.id, kind: active.kind, role: placed ? 'placed-workpiece' : 'active-workpiece' }
}

function obstacleRelated(obstacles: readonly AssetInstance[]): RelatedObjectRef[] {
  return obstacles.map((item) => ({ id: item.id, kind: item.kind, role: 'obstacle' }))
}

function hitsRelated(hits: readonly ArmCollisionHit[]): RelatedObjectRef[] {
  return hits.flatMap((hit) => [
    { id: hit.source, kind: 'robot-part', role: 'collision-source' },
    { id: hit.targetId, kind: hit.targetKind, role: 'collision-target' },
  ])
}

/** 输入/前置条件类失败：保留原 code/detail/stage，并附加 input-invalid 诊断。 */
function inputFailure(
  code: PlanFailureCode,
  reason: string,
  detail: string,
  extra: { stage?: string; objectId?: string; relatedObjects?: RelatedObjectRef[]; notes?: string[] } = {},
): PlanFailure {
  const stage = extra.stage ?? 'input'
  return {
    code,
    detail,
    ...(extra.objectId !== undefined ? { objectId: extra.objectId } : {}),
    ...(extra.stage !== undefined ? { stage: extra.stage } : {}),
    diagnostics: makeEmptyFailureDiagnostics({
      category: 'input-invalid',
      phase: 'input',
      stage,
      reason,
      wording: '输入无效或前置条件不满足，未进入候选生成。',
      relatedObjects: extra.relatedObjects,
      notes: extra.notes,
    }),
  }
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
    if (phase === 'manual') {
      return { ...common, aperture: 1, assets: [active, ...otherAssets], ignoreGripperAssetIds: [active.id] }
    }
    if (phase === 'beforeGrip') {
      return {
        ...common,
        aperture: 1,
        assets: [active, ...otherAssets],
        allowFingerPadContact: { targetId: active.id, toleranceM: CONTACT_RULES.penetrationToleranceM },
      }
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
        allowFingerPadContact: { targetId: active.id, toleranceM: CONTACT_RULES.penetrationToleranceM },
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

type MaybeExtendedIKResult = ReturnType<typeof solveIK> & {
  /** kinematics.ts 并行增量可能提供；未落盘时按 undefined 兼容读取。 */
  lastJoints?: number[] | null
}

interface SolveAtPoseOptions {
  ikMaxIterations: number
  poseKind: string
  relatedObjects: RelatedObjectRef[]
}

interface WristReachBoundAnalysis {
  evidence: GeometricReachEvidence
  beyondBound: boolean
}

function readLastJoints(
  result: MaybeExtendedIKResult,
  seeds: readonly (readonly number[])[],
  usedSeedIndex: number,
  iterations: number,
  robot: RobotDefinition,
): { joints: number[] | null; source: LastJointsSource } {
  const raw = result.lastJoints
  if (Array.isArray(raw) && raw.length === robot.joints.length && raw.every((value) => Number.isFinite(value))) {
    return { joints: raw.map((value) => value), source: 'ik-result' }
  }
  if (iterations === 0 && usedSeedIndex >= 0 && usedSeedIndex < seeds.length) {
    // maxIterations=0 时 solveFromSeed 只对 clampToLimits(seed) 求值一次后即停止；该种子即最后尝试构型。
    return { joints: clampToLimits(robot, seeds[usedSeedIndex]), source: 'clamped-seed-at-zero-iterations' }
  }
  return { joints: null, source: 'unavailable' }
}

/**
 * 6R / 6R WIDE 腕心解析臂展上界（必要条件的证明，不是有限种子结论）：
 * 链结构 Y–Z–Z–X–Z–X 下，J4→J5 之后 J6 与工具的偏置都沿最终工具 X 轴，
 * 故 J5 腕心 = TCP - (|J6.offset| + |toolOffset|) * toolX；而肩(J2)→J5 距离不可能超过
 * |J3.offset| + |J4.offset| + |J5.offset|。若目标位姿要求的肩→腕心距离超过该上界，
 * 则任何关节角都不可能精确到达该位姿（与 IK 种子/迭代无关）。
 * 其他构型（3R / 7R）或关节轴顺序不符时返回 null，绝不套用。
 */
function analyzeWristReachBound(
  robot: RobotDefinition,
  cell: CellDefinition,
  worldPosition: Vec3,
  toolQuaternion: Quat,
): WristReachBoundAnalysis | null {
  if (robot.joints.length !== 6) return null
  if (robot.family !== '6r' && robot.family !== '6r-wide') return null
  if (Math.hypot(robot.joints[0].offset[0], robot.joints[0].offset[1], robot.joints[0].offset[2]) > 1e-9) return null
  const expectedAxes: readonly Vec3[] = [
    [0, 1, 0],
    [0, 0, 1],
    [0, 0, 1],
    [1, 0, 0],
    [0, 0, 1],
    [1, 0, 0],
  ]
  for (let index = 0; index < 6; index += 1) {
    const axis = robot.joints[index].axis
    const expected = expectedAxes[index]
    for (let component = 0; component < 3; component += 1) {
      if (Math.abs(Math.abs(axis[component]) - expected[component]) > 1e-9) return null
    }
  }
  const toolXVector = vecFromTuple([1, 0, 0]).applyQuaternion(quatFromTuple(toolQuaternion)).normalize()
  const tailOffset = Math.hypot(...robot.joints[5].offset) + Math.hypot(...robot.toolOffset)
  const targetBase: Vec3 = [
    worldPosition[0] - cell.robotBase[0],
    worldPosition[1] - cell.robotBase[1],
    worldPosition[2] - cell.robotBase[2],
  ]
  const wristCenter: Vec3 = [
    targetBase[0] - toolXVector.x * tailOffset,
    targetBase[1] - toolXVector.y * tailOffset,
    targetBase[2] - toolXVector.z * tailOffset,
  ]
  const shoulder: Vec3 = [...robot.joints[1].offset] as Vec3
  const requiredReachM = Math.hypot(
    wristCenter[0] - shoulder[0],
    wristCenter[1] - shoulder[1],
    wristCenter[2] - shoulder[2],
  )
  const maxReachM =
    Math.hypot(...robot.joints[2].offset) +
    Math.hypot(...robot.joints[3].offset) +
    Math.hypot(...robot.joints[4].offset)
  const marginM = requiredReachM - maxReachM
  return {
    evidence: {
      kind: 'shoulder-to-wrist-center-upper-bound',
      basis: 'analytic-upper-bound',
      robotId: robot.id,
      requiredReachM,
      maxReachM,
      marginM,
      targetBaseFrame: targetBase,
      wristCenterBaseFrame: wristCenter,
      shoulderBaseFrame: shoulder,
      formula: 'J5 = TCP_base - (|J6.offset| + |toolOffset|) * toolX; |J5 - shoulder| <= |J3.offset| + |J4.offset| + |J5.offset|',
      note:
        '6R / 6R WIDE 链结构 Y–Z–Z–X–Z–X 的必要条件上界：超过上界即不可能精确到达该目标位姿；未超过不代表可解。',
    },
    beyondBound: marginM > 1e-6,
  }
}

function summarizeIkAttempts(attempts: readonly IkDiagnostic[]): IkAttemptsSummary | null {
  if (attempts.length === 0) return null
  let convergedButBlocked = 0
  let maxIterations: number | null = null
  const statusMap = new Map<string, IkStatusReasonCount>()
  const pairMap = new Map<string, RejectedPair>()
  for (const attempt of attempts) {
    convergedButBlocked += attempt.convergedButBlocked
    const key = `${attempt.status}/${attempt.reason}`
    const existing = statusMap.get(key)
    if (existing) existing.count += 1
    else statusMap.set(key, { status: attempt.status, reason: attempt.reason, count: 1 })
    for (const candidate of attempt.rejectedCandidates) {
      if (candidate.kind !== 'ik-collision') continue
      for (const hit of candidate.hits) {
        const pairKey = `${hit.source}|${hit.targetId}|${hit.targetKind}`
        const pair = pairMap.get(pairKey)
        if (pair) pair.count = (pair.count ?? 0) + 1
        else pairMap.set(pairKey, { source: hit.source, targetId: hit.targetId, targetKind: hit.targetKind, count: 1 })
      }
    }
    if (attempt.maxIterations !== null) {
      maxIterations = maxIterations === null ? attempt.maxIterations : Math.max(maxIterations, attempt.maxIterations)
    }
  }
  return {
    total: attempts.length,
    convergedButBlocked,
    byStatusReason: [...statusMap.values()],
    rejectedPairCounts: [...pairMap.values()],
    maxIterations,
  }
}

function ikFailureFromDiagnostic(
  ik: IkDiagnostic,
  code: PlanFailureCode,
  detail: string,
  relatedObjects: RelatedObjectRef[],
): PlanFailure {
  const category: FailureCategory =
    ik.outcome === 'collision-rejected'
      ? 'ik-collision-blocked'
      : ik.outcome === 'geometrically-unreachable'
        ? 'geometric-unreachable'
        : ik.outcome === 'invalid-input'
          ? 'input-invalid'
          : 'ik-not-converged'
  const phase: FailurePhase =
    category === 'ik-collision-blocked' ? 'collision-screening' : category === 'input-invalid' ? 'input' : 'ik-solve'
  const wording =
    category === 'ik-collision-blocked'
      ? '当前规划条件下未找到无碰撞 IK 解（已有收敛解均被碰撞排除，不构成全局无解证明）'
      : category === 'geometric-unreachable'
        ? 'IK 显式几何预判/约束判定为不可达（明确几何依据）'
        : category === 'input-invalid'
          ? '输入无效，无法求解 IK。'
          : '当前规划条件下未找到满足容差的 IK 解（有限种子与迭代内未收敛，不构成全局无解证明）'
  return {
    code,
    stage: ik.stage,
    detail,
    diagnostics: {
      ...makeEmptyFailureDiagnostics({
        category,
        phase,
        stage: ik.stage,
        reason:
          category === 'ik-collision-blocked'
            ? 'converged-solutions-collision-rejected'
            : category === 'geometric-unreachable' || category === 'input-invalid'
              ? ik.reason
              : `ik-${ik.reason}`,
        wording,
        relatedObjects,
        notes: ['有限种子 / 迭代次数内未找到不代表全局无解；不可达只在显式几何证据下使用。'],
      }),
      ik,
    },
  }
}

/** 依次尝试确定性 IK 种子，只接受在给定碰撞阶段内无碰撞的解；失败时返回结构化 IK 诊断。 */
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
  options: SolveAtPoseOptions,
): { ok: true; solution: SolvedPose } | { ok: false; failure: PlanFailure; ik: IkDiagnostic } {
  const target = basePose(worldPosition, toolQuaternion, cell)
  const seeds = uniqueSeeds([...biasSeeds, home, ...generateDefaultSeeds(robot, target)])
  const minY = cell.tableTopY - cell.robotBase[1] - 0.005
  const maxIterations = options.ikMaxIterations
  let offset = 0
  let solvedButBlocked = 0
  let seedsTriedTotal = 0
  const rejected: RejectedCandidateSummary[] = []
  const rejectedPairs = new Map<string, RejectedPair>()
  let lastBlocked: {
    joints: number[]
    iterations: number
    positionError: number
    orientationError: number
    seedIndex: number
  } | null = null

  const related = (): RelatedObjectRef[] => {
    const extra: RelatedObjectRef[] = []
    for (const pair of rejectedPairs.values()) {
      extra.push({ id: pair.source, kind: 'robot-part', role: 'collision-source' })
      extra.push({ id: pair.targetId, kind: pair.targetKind, role: 'collision-target' })
    }
    return dedupeRelatedObjects([...options.relatedObjects, ...extra])
  }

  while (offset < seeds.length) {
    const slice = seeds.slice(offset)
    const result = solveIK(robot, target, {
      seeds: slice,
      minY,
      maxIterations,
      maxStepRad: 0.32,
      positionTolerance: 5e-4,
      orientationTolerance: 2e-3,
    })
    if (result.status !== 'solved' || !result.joints) {
      seedsTriedTotal += result.seedsTried
      const usedSeed = result.usedSeedIndex >= 0 ? offset + result.usedSeedIndex : -1
      const last = readLastJoints(result as MaybeExtendedIKResult, seeds, usedSeed, result.iterations, robot)
      const explicitUnreachable =
        result.status === 'unreachable' && (result.reason === 'beyond-reach' || result.reason === 'below-mount-plane')
      const invalidInput =
        String(result.status) === 'invalid-input' ||
        (result.status === 'unreachable' && result.reason === 'invalid-target') ||
        result.reason === 'invalid-seed'
      const outcome: IkDiagnostic['outcome'] = explicitUnreachable
        ? 'geometrically-unreachable'
        : invalidInput
          ? 'invalid-input'
          : 'not-converged'
      const ik: IkDiagnostic = {
        stage: label,
        poseKind: options.poseKind,
        status: String(result.status),
        reason: String(result.reason),
        outcome,
        iterations: finiteOrNull(result.iterations),
        positionError: finiteOrNull(result.positionError),
        orientationError: finiteOrNull(result.orientationError),
        seedsTried: finiteOrNull(seedsTriedTotal),
        seedCount: seeds.length,
        usedSeedIndex: usedSeed >= 0 ? usedSeed : null,
        maxIterations,
        lastJoints: last.joints,
        lastJointsSource: last.source,
        convergedButBlocked: solvedButBlocked,
        rejectedPairs: [...rejectedPairs.values()].map((pair) => ({ ...pair })),
        rejectedCandidateCount: rejected.length,
        rejectedCandidates: rejected.map((item) => ({
          ...item,
          joints: item.joints ? [...item.joints] : null,
          hits: item.hits.map((hit) => ({ ...hit })),
        })),
      }
      const residualText = `${((ik.positionError ?? 0) * 1000).toFixed(2)} mm / ${(ik.orientationError ?? 0).toFixed(4)} rad`
      const detail =
        outcome === 'geometrically-unreachable'
          ? `${label}: IK 显式几何预判 ${result.status}/${result.reason}；残差 ${residualText}`
          : outcome === 'invalid-input'
            ? `${label}: IK 输入无效 (${result.status}/${result.reason})`
            : `${label}: 当前规划条件下未找到满足容差的 IK 解（${result.status}/${result.reason}；残差 ${residualText}；已尝试 ${seedsTriedTotal} 个种子、最大迭代 ${maxIterations}）`
      return { ok: false, failure: ikFailureFromDiagnostic(ik, failureCode, detail, related()), ik }
    }
    const usedSeed = offset + Math.max(0, result.usedSeedIndex)
    seedsTriedTotal += result.seedsTried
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
    const hits = checker.hits(result.joints)
    const pairText = hits.length > 0 ? hits.map((hit) => `${hit.source}×${hit.targetId}`).join(', ') : '未知对象'
    rejected.push({
      kind: 'ik-collision',
      stage: label,
      poseKind: options.poseKind,
      seedIndex: usedSeed,
      iterations: finiteOrNull(result.iterations),
      positionError: finiteOrNull(result.positionError),
      orientationError: finiteOrNull(result.orientationError),
      joints: cloneJoints(result.joints),
      hits: hits.map((hit) => ({ source: hit.source, targetId: hit.targetId, targetKind: hit.targetKind })),
      detail: `${label}: IK 收敛解 #${solvedButBlocked}（seed ${usedSeed}）被碰撞排除 (${pairText})`,
    })
    for (const hit of hits) {
      const pairKey = `${hit.source}|${hit.targetId}|${hit.targetKind}`
      const pair = rejectedPairs.get(pairKey)
      if (pair) pair.count = (pair.count ?? 0) + 1
      else rejectedPairs.set(pairKey, { source: hit.source, targetId: hit.targetId, targetKind: hit.targetKind, count: 1 })
    }
    lastBlocked = {
      joints: cloneJoints(result.joints),
      iterations: result.iterations,
      positionError: result.positionError,
      orientationError: result.orientationError,
      seedIndex: usedSeed,
    }
    // 已经收敛但被碰撞排除：继续尝试后续确定性种子。
    offset = usedSeed + 1
  }

  if (lastBlocked) {
    const pairText = [...rejectedPairs.values()].map((pair) => `${pair.source}×${pair.targetId}`).join(', ')
    const ik: IkDiagnostic = {
      stage: label,
      poseKind: options.poseKind,
      status: 'solved',
      reason: 'converged',
      outcome: 'collision-rejected',
      iterations: finiteOrNull(lastBlocked.iterations),
      positionError: finiteOrNull(lastBlocked.positionError),
      orientationError: finiteOrNull(lastBlocked.orientationError),
      seedsTried: finiteOrNull(seedsTriedTotal),
      seedCount: seeds.length,
      usedSeedIndex: lastBlocked.seedIndex,
      maxIterations,
      lastJoints: cloneJoints(lastBlocked.joints),
      lastJointsSource: 'rejected-converged-solution',
      convergedButBlocked: solvedButBlocked,
      rejectedPairs: [...rejectedPairs.values()].map((pair) => ({ ...pair })),
      rejectedCandidateCount: rejected.length,
      rejectedCandidates: rejected.map((item) => ({
        ...item,
        joints: item.joints ? [...item.joints] : null,
        hits: item.hits.map((hit) => ({ ...hit })),
      })),
    }
    const detail = `${label}: IK 收敛解均被碰撞排除 (${pairText})；当前规划条件下未找到无碰撞 IK 解（共 ${solvedButBlocked} 个收敛解被排除）`
    return { ok: false, failure: ikFailureFromDiagnostic(ik, failureCode, detail, related()), ik }
  }

  const emptyIk: IkDiagnostic = {
    stage: label,
    poseKind: options.poseKind,
    status: 'not-converged',
    reason: 'no-seeds',
    outcome: 'not-converged',
    iterations: null,
    positionError: null,
    orientationError: null,
    seedsTried: 0,
    seedCount: seeds.length,
    usedSeedIndex: null,
    maxIterations,
    lastJoints: null,
    lastJointsSource: 'unavailable',
    convergedButBlocked: 0,
    rejectedPairs: [],
    rejectedCandidateCount: 0,
    rejectedCandidates: [],
  }
  return {
    ok: false,
    failure: ikFailureFromDiagnostic(
      emptyIk,
      failureCode,
      `${label}: 当前规划条件下未找到无碰撞 IK 解（在关节限位与给定种子集合内未得到解）`,
      related(),
    ),
    ik: emptyIk,
  }
}

interface FinalizeIkOptions {
  task: 'pick' | 'place'
  robot: RobotDefinition
  cell: CellDefinition
  worldPosition: Vec3
  toolQuaternion: Quat
  code: PlanFailureCode
  fallback: PlanFailure | null
  attempts: IkDiagnostic[]
  relatedObjects: RelatedObjectRef[]
}

/**
 * 汇总 pick/place 家族的所有 IK 失败尝试，形成正式分类：
 * 1) 请求位姿超过解析臂展上界 → geometric-unreachable（明确解析证明）；
 * 2) 任一尝试出现“IK 收敛但被碰撞排除” → ik-collision-blocked；
 * 3) 所有尝试均为显式几何预判 unreachable → geometric-unreachable；
 * 4) 否则 → ik-not-converged（有限种子/迭代内未收敛，不写不可达）。
 */
function finalizeIkFamilyFailure(options: FinalizeIkOptions): PlanFailure {
  const { task, robot, cell, worldPosition, toolQuaternion, code, fallback, attempts } = options
  const taskLabel = task === 'pick' ? '取件' : '放置'
  const geometric = analyzeWristReachBound(robot, cell, worldPosition, toolQuaternion)
  const summary = summarizeIkAttempts(attempts)
  const decisive =
    fallback?.diagnostics?.ik ??
    [...attempts].reverse().find((attempt) => attempt.outcome === 'collision-rejected') ??
    attempts[attempts.length - 1] ??
    null
  const convergedButBlocked = attempts.reduce((sum, attempt) => sum + attempt.convergedButBlocked, 0)
  const anyBlocked = attempts.some((attempt) => attempt.outcome === 'collision-rejected') || convergedButBlocked > 0
  const allExplicitUnreachable =
    attempts.length > 0 && attempts.every((attempt) => attempt.outcome === 'geometrically-unreachable')
  const allInvalid = attempts.length > 0 && attempts.every((attempt) => attempt.outcome === 'invalid-input' || attempt.reason === 'invalid-seed')

  const rejectedCandidates = attempts
    .flatMap((attempt) => attempt.rejectedCandidates)
    .slice(0, REJECTED_CANDIDATE_RECORD_LIMIT)
  const rejectedCandidateCount = attempts.reduce((sum, attempt) => sum + attempt.rejectedCandidateCount, 0)
  const pairMap = new Map<string, RejectedPair>()
  for (const attempt of attempts) {
    for (const candidate of attempt.rejectedCandidates) {
      if (candidate.kind !== 'ik-collision') continue
      for (const hit of candidate.hits) {
        const key = `${hit.source}|${hit.targetId}|${hit.targetKind}`
        const pair = pairMap.get(key)
        if (pair) pair.count = (pair.count ?? 0) + 1
        else pairMap.set(key, { source: hit.source, targetId: hit.targetId, targetKind: hit.targetKind, count: 1 })
      }
    }
  }
  const pairs = [...pairMap.values()]
  const pairText = pairs.map((pair) => `${pair.source}×${pair.targetId}`).join(', ')

  const relatedMap = new Map<string, RelatedObjectRef>()
  const addRelated = (item: RelatedObjectRef): void => {
    const key = `${item.id}|${item.role ?? ''}`
    if (!relatedMap.has(key)) relatedMap.set(key, { ...item })
  }
  for (const item of options.relatedObjects) addRelated(item)
  for (const pair of pairs) {
    addRelated({ id: pair.source, kind: 'robot-part', role: 'collision-source' })
    addRelated({ id: pair.targetId, kind: pair.targetKind, role: 'collision-target' })
  }
  const relatedObjects = [...relatedMap.values()]

  let category: FailureCategory
  let phase: FailurePhase
  let reason: string
  let wording: string
  let detail: string

  if (geometric?.beyondBound) {
    const ev = geometric.evidence
    category = 'geometric-unreachable'
    phase = 'ik-solve'
    reason = 'shoulder-to-wrist-center-upper-bound-exceeded'
    wording = `请求的${taskLabel}目标位姿超过 ${robot.id} 解析腕心臂展上界，几何不可达（解析上界证明，不依赖有限种子是否收敛）`
    detail = `请求的${taskLabel}目标位姿几何不可达：腕心到肩需求 ${ev.requiredReachM.toFixed(3)} m 超过 ${robot.id} 解析臂展上界 ${ev.maxReachM.toFixed(3)} m（超出 ${Math.max(0, ev.marginM * 1000).toFixed(1)} mm）。最后尝试：${fallback?.detail ?? '—'}`
  } else if (anyBlocked) {
    category = 'ik-collision-blocked'
    phase = 'collision-screening'
    reason = 'converged-solutions-collision-rejected'
    wording = '当前规划条件下未找到无碰撞 IK 解（已有收敛解均被碰撞排除，不构成全局无解证明）'
    detail = `当前规划条件下未找到无碰撞的${taskLabel}构型：IK 收敛解均被碰撞排除 (${pairText || '碰撞对象未记录'})；共 ${convergedButBlocked} 个收敛解被排除（不构成全局无解证明）`
  } else if (allExplicitUnreachable) {
    category = 'geometric-unreachable'
    phase = 'ik-solve'
    reason = decisive?.reason ?? 'explicit-ik-geometric-rejection'
    wording = 'IK 显式几何预判/约束判定为不可达（明确几何依据，不是有限种子未收敛）'
    detail = fallback?.detail ?? `IK 显式几何预判判定${taskLabel}目标位姿不可达（${reason}）`
  } else if (allInvalid) {
    category = 'input-invalid'
    phase = 'input'
    reason = decisive?.reason ?? 'invalid-ik-input'
    wording = '输入无效，无法求解 IK。'
    detail = fallback?.detail ?? `IK 输入无效（${reason}）`
  } else {
    category = 'ik-not-converged'
    phase = 'ik-solve'
    reason = decisive ? `ik-${decisive.reason}` : 'no-ik-solution'
    wording = '当前规划条件下未找到满足容差的 IK 解（有限种子与迭代内未收敛，不构成全局无解证明）'
    const last = decisive
      ? `${decisive.stage}: ${decisive.status}/${decisive.reason}，残差 ${((decisive.positionError ?? 0) * 1000).toFixed(2)} mm / ${(decisive.orientationError ?? 0).toFixed(4)} rad，已尝试 ${decisive.seedsTried ?? 0} 个种子、最大迭代 ${decisive.maxIterations ?? '—'}`
      : '无可用 IK 尝试记录'
    detail = `当前规划条件下未找到满足容差的${taskLabel} IK 解（${attempts.length} 次位姿/间隙尝试均失败；最后尝试 ${last}；不构成全局无解证明）`
  }

  return {
    code,
    ...(fallback?.objectId !== undefined ? { objectId: fallback.objectId } : {}),
    stage: fallback?.stage ?? decisive?.stage ?? task,
    detail,
    diagnostics: {
      category,
      phase,
      stage: fallback?.stage ?? decisive?.stage ?? task,
      reason,
      wording,
      relatedObjects,
      ik: decisive,
      ikAttempts: summary,
      search: null,
      searchAttempts: [],
      geometric: geometric?.beyondBound ? geometric.evidence : null,
      rejectedCandidates,
      rejectedCandidateCount,
      convergedButBlocked,
      notes: [
        'IK 诊断来自实际 solveIK 返回的 status/reason/iterations/positionError/orientationError/seedsTried/usedSeedIndex；未汇总的字段保持 null。',
        ...(geometric?.beyondBound
          ? ['分类依据是解析臂展上界证明（见 geometric）；有限种子未收敛只是伴随现象，不是不可达的依据。']
          : []),
        ...(anyBlocked
          ? ['IK 收敛解被碰撞筛选排除表示“收敛但被碰撞排除”，不等同于几何不可达。']
          : []),
        ...(category === 'ik-not-converged' ? ['有限种子与迭代预算内未收敛只表示当前规划条件下未找到。'] : []),
      ],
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
interface JointPathResult {
  path: number[][] | null
  diagnostics: SearchDiagnostic
}

function planJointPath(
  start: readonly number[],
  goal: readonly number[],
  checker: PhaseChecker,
  robot: RobotDefinition,
  options: JointPathOptions = {},
): JointPathResult {
  const stage = options.stage ?? 'unknown'
  const route = options.route ?? 'unknown'
  const maxIterations = options.maxIterations ?? 1600
  const baseDiagnostic: SearchDiagnostic = {
    stage,
    route,
    algorithm: 'RRT-Connect',
    seed: RRT_SEED,
    seedHex: RRT_SEED_HEX,
    configuredBudget: maxIterations,
    actualIterations: 0,
    nodesTreeA: 1,
    nodesTreeB: 1,
    directPathAvailable: false,
    viaHomeRequested: options.viaHome !== undefined,
    viaHomeAvailable: false,
    outcome: 'budget-exhausted',
    budgetExhausted: false,
    shortcutAttempts: RRT_SHORTCUT_ATTEMPTS,
    stepSizeRad: RRT_STEP_SIZE_RAD,
    searchMaxRadStep: RRT_SEARCH_MAX_RAD_STEP,
    note: '',
  }
  const finish = (path: number[][] | null, patch: Partial<SearchDiagnostic>): JointPathResult => ({
    path,
    diagnostics: { ...baseDiagnostic, ...patch },
  })

  if (!checker.free(start) || !checker.free(goal)) {
    return finish(null, {
      outcome: 'start-or-goal-not-free',
      note: '搜索起点或终点本身不在无碰撞且限位内的构型；未执行 RRT 采样。',
    })
  }
  if (segmentFree(checker, start, goal, RRT_SEARCH_MAX_RAD_STEP)) {
    return finish([cloneJoints(start), cloneJoints(goal)], {
      directPathAvailable: true,
      outcome: 'direct-path',
      note: '起终点直线段（0.006 rad 粗扫）无碰撞，未消耗 RRT 迭代。',
    })
  }

  if (options.viaHome !== undefined) {
    const homePath = options.viaHome
    if (
      !sameJoints(start, homePath) &&
      !sameJoints(goal, homePath) &&
      checker.free(homePath) &&
      segmentFree(checker, start, homePath, RRT_SEARCH_MAX_RAD_STEP) &&
      segmentFree(checker, homePath, goal, RRT_SEARCH_MAX_RAD_STEP)
    ) {
      return finish([cloneJoints(start), cloneJoints(homePath), cloneJoints(goal)], {
        viaHomeAvailable: true,
        outcome: 'via-home',
        note: '经安全位两段直线（0.006 rad 粗扫）无碰撞，未消耗 RRT 迭代。',
      })
    }
  }

  const stepSize = RRT_STEP_SIZE_RAD
  const rng = mulberry32(RRT_SEED)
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

  let actualIterations = 0
  for (let iteration = 0; iteration < maxIterations; iteration += 1) {
    actualIterations += 1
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
          return finish(simplifyPath(raw, checker, 0x51a7e), {
            actualIterations,
            nodesTreeA: treeA.length,
            nodesTreeB: treeB.length,
            outcome: 'rrt-path',
            note: 'RRT-Connect 在配置预算内找到路径并做确定性捷径简化；节点数为找到路径时的树规模。',
          })
        }
        currentB = currentB2
        currentB2 = extendTree(treeB, currentB, treeA[extended].q, stepSize, checker)
      }
    }
    // 交换两棵树，下一轮从另一侧扩展。
    const swap = treeA.splice(0, treeA.length, ...treeB)
    treeB.splice(0, treeB.length, ...swap)
  }
  return finish(null, {
    actualIterations,
    nodesTreeA: treeA.length,
    nodesTreeB: treeB.length,
    outcome: 'budget-exhausted',
    budgetExhausted: true,
    note: `RRT-Connect 在 configuredBudget=${maxIterations} 次迭代内未连通；只表示当前规划条件下未找到，不构成无解证明。`,
  })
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

export interface SequenceValidationResult extends CompiledValidationResult {
  /** 校验的离散样本数。 */
  samples: number
  /** 校验的相邻样本中点（子步）数。 */
  substeps: number
}

type ValidationPhase = 'beforeGrip' | 'carry' | 'afterRelease' | 'final'

function baseValidationChecks(
  robot: RobotDefinition,
  sequence: CompiledSequence,
  activeWorkpieceId: string,
  assetIds: readonly string[],
  staticColliderIds: readonly string[],
  target: { position: Vec3; quaternion: Quat },
  samplesChecked: number,
  substepsChecked: number,
  notes: readonly string[] = [],
): ValidationCheckConfig {
  return {
    validator: 'validateCompiledSequence',
    robotId: robot.id,
    sequenceId: sequence.id,
    sampleInterval: finiteOrNull(sequence.sampleInterval),
    samplesChecked,
    substepsChecked,
    midpointChecks: substepsChecked > 0,
    adaptiveSubsteps: true,
    maxSubstepAngleRad: VALIDATION_SUBSTEP_MAX_JOINT_RAD,
    maxSubstepLinearM: VALIDATION_SUBSTEP_MAX_LINEAR_M,
    contactToleranceM: VALIDATION_CONTACT_TOLERANCE_M,
    contactRulesVersion: CONTACT_RULE_VERSION,
    collisionModel: VALIDATION_COLLISION_MODEL,
    jointLimitsChecked: true,
    activeWorkpieceId: activeWorkpieceId.length > 0 ? activeWorkpieceId : null,
    assetIds: [...assetIds],
    staticColliderIds: [...staticColliderIds],
    target: { position: [...target.position] as Vec3, quaternion: [...target.quaternion] as Quat },
    notes: [...notes],
  }
}

interface PoseCheckContext {
  label: string
  stepIndex: number
  stepId: string | null
  sampleIndex: number | null
  nextSampleIndex: number | null
  substep: number | null
  substeps: number | null
  ratio: number | null
  time: number
  intervalStartTime: number
  intervalEndTime: number
  trajectoryPhase: MotionPhase | null
  workpiece: WorkpieceState
  joints: readonly number[]
  aperture: number
}

/**
 * 编译后解后校验：逐样本 + 相邻样本中点检查关节限位、自碰撞、机械臂/夹爪/夹持物
 * 与静态环境（台面/传送带/容器/料箱/基座）及其他资产；按抓取前/夹持/释放后/最终阶段选择忽略项。
 * 阶段语义与 tests/helpers/planCollision.ts 的独立回放一致：抓取前忽略夹爪对活动工件，
 * 夹持段忽略机械臂对活动工件并独立检查夹持物，释放与抬升段忽略夹爪对已放置工件。
 *
 * 本函数是只读验证器：不修改 sequence、样本、目标或资产。legacy 字段 ok/failures(<=15)/
 * samples/substeps/detail 保持原有语义；新增 violations 收集全部样本级违例（或样本级全部安全时
 * 全部子步级违例）与可定位事件 events，不再只剩 15 条截断字符串。
 */
export function validateCompiledSequence(options: SequenceValidationOptions): SequenceValidationResult {
  const { robot, cell, sequence } = options
  const all = [...options.workpieces, ...options.obstacles]
  const staticColliders = options.staticColliders ?? buildStaticColliders(cell)
  const assetIds = all.map((asset) => asset.id)
  const staticColliderIds = staticColliders.map((collider) => collider.id)
  const failures: string[] = []
  const violations: ValidationViolation[] = []
  const acceptedContacts = new Map<string, AcceptedContactSummary>()

  const build = (samplesChecked: number, substepsChecked: number, checksNotes: readonly string[] = []): SequenceValidationResult => {
    const ok = violations.length === 0
    return {
      ok,
      failures: [...failures],
      samples: samplesChecked,
      substeps: substepsChecked,
      detail: ok ? `校验通过：${samplesChecked} 样本 + ${substepsChecked} 子步` : failures.slice(0, 5).join('; '),
      violations: violations.map((violation) => ({ ...violation })),
      events: aggregateValidationEvents(violations),
      checks: baseValidationChecks(
        robot,
        sequence,
        options.activeWorkpieceId,
        assetIds,
        staticColliderIds,
        options.target,
        samplesChecked,
        substepsChecked,
        checksNotes,
      ),
      ...(acceptedContacts.size
        ? {
            acceptedContacts: [...acceptedContacts.values()].map((contact) => ({
              ...contact,
              stepIds: [...contact.stepIds],
            })),
          }
        : {}),
    }
  }

  const earlyViolation = (code: ValidationViolationCode, diagnostic: string): ValidationViolation => ({
    code,
    source: null,
    targetId: null,
    targetKind: null,
    stepIndex: -1,
    stepId: null,
    sampleIndex: null,
    nextSampleIndex: null,
    substep: null,
    substeps: null,
    ratio: null,
    time: 0,
    intervalStartTime: 0,
    intervalEndTime: 0,
    phase: null,
    validationPhase: 'unknown',
    diagnostic,
  })

  if (sequence.samples.length === 0) {
    const diagnostic = '序列不含可校验样本'
    failures.push(diagnostic)
    violations.push(earlyViolation('sequence-empty', diagnostic))
    return build(0, 0, ['序列不含任何可校验样本；未执行碰撞/限位检查，不产生通过结论。'])
  }
  const active = all.find((asset) => asset.id === options.activeWorkpieceId && asset.category === 'workpiece')
  if (!active) {
    const diagnostic = `缺少活动工件 ${options.activeWorkpieceId}`
    failures.push(diagnostic)
    violations.push(earlyViolation('missing-active-workpiece', diagnostic))
    return build(0, 0, ['缺少活动工件；未执行碰撞/限位检查，验证不完整，不产生通过结论。'])
  }
  const otherAssets = all.filter((asset) => asset.id !== active.id)
  const placedActive: AssetInstance = {
    ...active,
    position: [...options.target.position] as Vec3,
    quaternion: [...options.target.quaternion] as Quat,
  }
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
  // V2.0 G09：放置后的支撑接触判定（合法支撑只记 notes；过量穿透等记 violation）。
  // 目标位姿的 OBB 与支撑面在整个序列中不变，预计算一次。
  const targetSupportContact =
    releaseStepIndex >= 0
      ? evaluateSupportContact({
          obb: makeOBB(options.target.position, assetDefinition(active.kind).dims, options.target.quaternion),
          surfaces: getSupportSurfaces(cell, otherAssets),
        })
      : null
  let supportViolationRecorded = false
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

  const recordViolation = (violation: ValidationViolation): void => {
    violations.push(violation)
    if (failures.length < VALIDATION_FAILURE_LIMIT) failures.push(violation.diagnostic)
  }

  const checkPose = (ctx: PoseCheckContext): void => {
    const phase = classify(ctx.stepIndex, ctx.workpiece)
    const make = (
      code: ValidationViolationCode,
      diagnostic: string,
      extra: { source?: string | null; targetId?: string | null; targetKind?: string | null } = {},
    ): ValidationViolation => ({
      code,
      source: extra.source ?? null,
      targetId: extra.targetId ?? null,
      targetKind: extra.targetKind ?? null,
      stepIndex: ctx.stepIndex,
      stepId: ctx.stepId,
      sampleIndex: ctx.sampleIndex,
      nextSampleIndex: ctx.nextSampleIndex,
      substep: ctx.substep,
      substeps: ctx.substeps,
      ratio: ctx.ratio,
      time: ctx.time,
      intervalStartTime: ctx.intervalStartTime,
      intervalEndTime: ctx.intervalEndTime,
      phase: ctx.trajectoryPhase,
      validationPhase: phase,
      diagnostic,
    })
    if (ctx.joints.length !== robot.joints.length || ctx.joints.some((value) => !Number.isFinite(value))) {
      recordViolation(make('invalid-joints', `${ctx.label} 关节角数量或数值非法`))
      return
    }
    if (!isWithinLimits(robot, ctx.joints)) {
      recordViolation(make('joint-limits', `${ctx.label} joint-limits`))
      return
    }
    const base = { robot, cell, staticColliders, ignoreStaticIds: ['robot-base'] as const }
    let check: ArmCollisionOptions
    if (phase === 'beforeGrip') {
      check = {
        ...base,
        joints: ctx.joints,
        aperture: ctx.aperture,
        assets: [active, ...otherAssets],
      }
    } else if (phase === 'carry') {
      if (!attachment) {
        recordViolation(make('missing-carried-attachment', `${ctx.label} 缺少夹持姿态定义，无法校验夹持物`))
        return
      }
      check = {
        ...base,
        joints: ctx.joints,
        aperture: ctx.aperture,
        assets: otherAssets,
        ignoreArmAssetIds: [active.id],
        carried: attachment,
      }
    } else if (phase === 'afterRelease') {
      check = {
        ...base,
        joints: ctx.joints,
        aperture: ctx.aperture,
        assets: [placedActive, ...otherAssets],
      }
    } else {
      check = { ...base, joints: ctx.joints, aperture: ctx.aperture, assets: [placedActive, ...otherAssets] }
    }
    for (const hit of inspectArmCollisions(check)) {
      // V2.0-2B：指垫不再整对免检。只允许 beforeGrip / afterRelease 阶段、
      // 指垫 × 目标且实测 SAT 穿透 ≤ 4.5 mm 的接触（指垫名义嵌入测得上界）；
      // 其他命中与超出容差的穿透仍记 violation。
      if (isAllowedFingerPadContact(hit, phase, active.id, CONTACT_RULES)) {
        recordAcceptedContact(acceptedContacts, phase, hit, ctx.stepId, ctx.time, CONTACT_RULES)
        continue
      }
      recordViolation(
        make('collision', `${ctx.label} ${hit.source}×${hit.targetId} (${hit.targetKind})`, {
          source: hit.source,
          targetId: hit.targetId,
          targetKind: hit.targetKind,
        }),
      )
    }
    if (targetSupportContact?.violation && (phase === 'afterRelease' || phase === 'final') && !supportViolationRecorded) {
      supportViolationRecorded = true
      const gapMm = targetSupportContact.gapM === null ? 'null' : (targetSupportContact.gapM * 1000).toFixed(3)
      recordViolation(
        make(
          'support-contact',
          `${ctx.label} 支撑接触违反：${targetSupportContact.decision}（支撑 ${targetSupportContact.supportId ?? '无'}，gap ${gapMm} mm，穿透 ${(targetSupportContact.penetrationM * 1000).toFixed(3)} mm，容差 ${(targetSupportContact.toleranceM * 1000).toFixed(3)} mm，面积 ${targetSupportContact.contactAreaM2.toFixed(5)} m²，规则 ${SUPPORT_CONTACT_RULE_VERSION}）`,
          { targetId: targetSupportContact.supportId, targetKind: targetSupportContact.supportKind },
        ),
      )
    }
  }

  const samples = sequence.samples
  // 先定位直接样本错误：保留全部样本级结构违例，legacy failures 仍只保留前 15 条；
  // 有样本级违反时沿用既有流程不再做子步细扫（substepsChecked=0，事件已覆盖首末命中样本）。
  for (let index = 0; index < samples.length; index += 1) {
    const sample = samples[index]
    checkPose({
      label: `sample step=${sample.stepIndex} t=${sample.time.toFixed(3)}`,
      stepIndex: sample.stepIndex,
      stepId: sequence.steps[sample.stepIndex]?.spec.id ?? null,
      sampleIndex: index,
      nextSampleIndex: index,
      substep: null,
      substeps: null,
      ratio: null,
      time: sample.time,
      intervalStartTime: sample.time,
      intervalEndTime: sample.time,
      trajectoryPhase: sample.phase ?? null,
      workpiece: sample.workpiece,
      joints: sample.joints,
      aperture: sample.aperture,
    })
  }

  let substeps = 0
  const sampleLevelViolations = violations.length
  for (let index = 0; sampleLevelViolations === 0 && index < samples.length - 1; index += 1) {
    const sample = samples[index]
    const next = samples[index + 1]
    const adaptiveSteps = armSweepStepCount(
      robot,
      sample.joints,
      next.joints,
      VALIDATION_SUBSTEP_MAX_JOINT_RAD,
      VALIDATION_SUBSTEP_MAX_LINEAR_M,
    )
    // 保持偶数细分，ratio=0.5 的中点始终包含在最终验收内。
    const steps = Math.max(2, adaptiveSteps % 2 === 0 ? adaptiveSteps : adaptiveSteps + 1)
    const midStepIndex = next.stepIndex >= sample.stepIndex ? next.stepIndex : sample.stepIndex
    const midWorkpiece = next.stepIndex >= sample.stepIndex ? next.workpiece : sample.workpiece
    const midPhase = next.stepIndex >= sample.stepIndex ? next.phase : sample.phase
    const midStepId = sequence.steps[midStepIndex]?.spec.id ?? null
    for (let substep = 1; substep < steps; substep += 1) {
      const ratio = substep / steps
      const midJoints = sample.joints.map((value, axis) => value + ((next.joints[axis] ?? value) - value) * ratio)
      const midAperture = sample.aperture + (next.aperture - sample.aperture) * ratio
      const midTime = sample.time + (next.time - sample.time) * ratio
      substeps += 1
      checkPose({
        label: `substep ${substep}/${steps} step=${sample.stepIndex}→${next.stepIndex} t=${midTime.toFixed(3)}`,
        stepIndex: midStepIndex,
        stepId: midStepId,
        sampleIndex: index,
        nextSampleIndex: index + 1,
        substep,
        substeps: steps,
        ratio,
        time: midTime,
        intervalStartTime: sample.time,
        intervalEndTime: next.time,
        trajectoryPhase: midPhase ?? null,
        workpiece: midWorkpiece,
        joints: midJoints,
        aperture: midAperture,
      })
    }
  }

  const notes =
    sampleLevelViolations > 0
      ? [
          '样本级违反已出现：按既有校验流程未继续执行相邻样本子步细扫（substepsChecked=0）；结构化 violations 保留全部样本级违例，legacy failures 仅保留前 15 条。',
        ]
      : violations.length > 0
        ? ['样本级均安全；已对相邻样本执行自适应子步细扫并保留全部子步级违例。']
        : ['样本与自适应子步检查均通过。']
  if (targetSupportContact) {
    const gapText = targetSupportContact.gapM === null ? '—' : `${(targetSupportContact.gapM * 1000).toFixed(3)} mm`
    notes.push(
      `支撑接触判定（${targetSupportContact.ruleVersion}）：${targetSupportContact.decision}；支撑 ${targetSupportContact.supportId ?? '—'}；gap ${gapText}；穿透 ${(targetSupportContact.penetrationM * 1000).toFixed(3)} mm；面积 ${targetSupportContact.contactAreaM2.toFixed(5)} m²；容差 ${(targetSupportContact.toleranceM * 1000).toFixed(3)} mm。`,
    )
  }
  return build(samples.length, substeps, notes)
}

function buildSegmentFailure(
  stage: string,
  detail: string,
  relatedObjects: RelatedObjectRef[],
  wording: string,
): PlanFailure {
  return {
    code: 'no-safe-approach',
    stage,
    detail,
    diagnostics: makeEmptyFailureDiagnostics({
      category: 'other',
      phase: 'collision-screening',
      stage,
      reason: 'approach-or-retract-segment-collision',
      wording,
      relatedObjects,
      notes: ['接近 / 撤离关节段在该阶段碰撞筛选下未通过；只表示当前规划条件下未找到。'],
    }),
  }
}

function buildSearchFailure(
  diagnostics: SearchDiagnostic,
  searchAttempts: SearchDiagnostic[],
  relatedObjects: RelatedObjectRef[],
): PlanFailure {
  const routeLabel =
    diagnostics.route === 'approach'
      ? '当前位姿到取件上方'
      : diagnostics.route === 'transit'
        ? '夹持转运'
        : diagnostics.route === 'return'
          ? '返回安全位'
          : '关节路径'
  const budgetExhausted = diagnostics.outcome === 'budget-exhausted'
  const category: FailureCategory = budgetExhausted ? 'search-budget-exhausted' : 'other'
  const phase: FailurePhase = budgetExhausted ? 'path-search' : 'collision-screening'
  const reason = budgetExhausted ? 'rrt-budget-exhausted' : 'search-endpoint-not-free'
  const wording = budgetExhausted
    ? '当前规划条件下未找到无碰撞关节路径（固定种子 RRT-Connect 预算耗尽，不构成全局无解证明）'
    : '当前规划条件下未找到无碰撞关节路径（搜索端点本身处于碰撞或限位状态，不构成全局无解证明）'
  const detail = budgetExhausted
    ? `${routeLabel}: 当前规划条件下未找到无碰撞关节路径（RRT-Connect 预算 ${diagnostics.configuredBudget} 次迭代已耗尽，实际迭代 ${diagnostics.actualIterations}；seed ${diagnostics.seedHex}；不构成全局无解证明）`
    : `${routeLabel}: 当前规划条件下未找到无碰撞关节路径（搜索起点或终点本身处于碰撞/限位状态；未消耗 RRT 迭代；不构成全局无解证明）`
  return {
    code: 'path-blocked',
    stage: diagnostics.stage,
    detail,
    diagnostics: {
      ...makeEmptyFailureDiagnostics({
        category,
        phase,
        stage: diagnostics.stage,
        reason,
        wording,
        relatedObjects,
        notes: [
          'RRT-Connect 使用固定种子 0x5eed6a1b、RRT 步长 0.24 rad、搜索段粗扫 0.006 rad；实际迭代数为真实计数器值，未采集的统计保持 null。',
          budgetExhausted
            ? '预算内未连通只表示“当前规划条件下未找到”，不得写成已证明无解或发生碰撞事件。'
            : '搜索端点本身碰撞/超限，与预算无关。',
        ],
      }),
      search: { ...diagnostics },
      searchAttempts: searchAttempts.map((item) => ({ ...item })),
    },
  }
}

/**
 * 求解 10 步抓取—放置任务的“未编译”结构化输入：显式关节解、路点与姿态。
 * 本身不含离散样本，也不做验证 —— 编译交给 compileMotionPlan，验证交给 simulate。
 */
interface PreparedWorkcellTask {
  robot: RobotDefinition
  cell: CellDefinition
  sampleInterval: number
  home: number[]
  startJoints: number[]
  targetQuaternion: Quat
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
  relatedBase: RelatedObjectRef[]
  searchAttempts: SearchDiagnostic[]
  graspSearch: GraspCandidateSearch | null
}

type PreparedWorkcellTaskResult =
  | { ok: true; task: PreparedWorkcellTask }
  | { ok: false; error: PlanFailure }

export type TaskMotionPlanResult =
  | { ok: true; plan: MotionPlan; searchAttempts: SearchDiagnostic[]; graspSearch: GraspCandidateSearch | null }
  | { ok: false; error: PlanFailure }

function clonePoseTuple(pose: Pose): Pose {
  return {
    position: [pose.position[0], pose.position[1], pose.position[2]] as Vec3,
    quaternion: [pose.quaternion[0], pose.quaternion[1], pose.quaternion[2], pose.quaternion[3]] as Quat,
  }
}

/**
 * 由已求解的关节解 / 路点构造结构化 MotionPlan（10 条有序指令）。
 * 指令只记录任务意图与已确认的关节路径；MoveL 的 targetPose 来自终点关节角的正向运动学，
 * targetJoints 仅作为可由编译器核对的终点关节提示。
 */
function buildTaskMotionPlan(task: PreparedWorkcellTask): MotionPlan {
  const { robot, cell, sampleInterval, home, active, attachment, qToolPick } = task
  const poseOf = (joints: readonly number[]): Pose => clonePoseTuple(forwardKinematics(robot, joints).tcp)
  const clonePath = (path: readonly (readonly number[])[]): number[][] => path.map((point) => [...point])
  const pathEnd = (path: readonly (readonly number[])[]): number[] => [...(path[path.length - 1] ?? task.startJoints)]
  const commands: MotionPlanCommand[] = [
    {
      id: 'step-01',
      kind: 'MoveJ',
      label: '转移至取件位',
      phase: 'approach',
      targetJoints: pathEnd(task.approachPath),
      waypoints: clonePath(task.approachPath),
    },
    {
      id: 'step-02',
      kind: 'MoveL',
      label: '垂直下降取件',
      phase: 'approach',
      targetPose: poseOf(task.qPick),
      targetJoints: [...task.qPick],
    },
    {
      id: 'step-03',
      kind: 'Gripper',
      label: '夹爪闭合',
      phase: 'grasp',
      targetAperture: task.gripAperture,
      endWorkpieceState: 'gripped',
    },
    {
      id: 'step-04',
      kind: 'MoveL',
      label: '夹持垂直抬升',
      phase: 'grasp',
      targetPose: poseOf(task.qPickAbove),
      targetJoints: [...task.qPickAbove],
    },
    {
      id: 'step-05',
      kind: 'MoveJ',
      label: '高位置越障转运',
      phase: 'transport',
      targetJoints: pathEnd(task.transitA),
      waypoints: clonePath(task.transitA),
    },
    {
      id: 'step-06',
      kind: 'MoveJ',
      label: '回转对准目标',
      phase: 'transport',
      targetJoints: pathEnd(task.transitB),
      waypoints: clonePath(task.transitB),
    },
    {
      id: 'step-07',
      kind: 'MoveL',
      label: '垂直下降放料',
      phase: 'place',
      targetPose: poseOf(task.qPlace),
      targetJoints: [...task.qPlace],
    },
    {
      id: 'step-08',
      kind: 'Gripper',
      label: '夹爪张开释放',
      phase: 'place',
      targetAperture: 1,
      endWorkpieceState: 'placed',
    },
    {
      id: 'step-09',
      kind: 'MoveL',
      label: '放置后抬升',
      phase: 'place',
      targetPose: poseOf(task.qPlaceAbove),
      targetJoints: [...task.qPlaceAbove],
    },
    {
      id: 'step-10',
      kind: 'MoveJ',
      label: '返回安全位',
      phase: 'return',
      targetJoints: pathEnd(task.returnPath),
      waypoints: clonePath(task.returnPath),
    },
  ]
  return {
    format: MOTION_PLAN_FORMAT,
    id: 'pick-place-dynamic',
    name: '抓取—放置 · PICK / PLACE',
    description: `动态避障轨迹 · ${active.code} · ${commands.length} 步`,
    source: 'auto-planner',
    robotId: robot.id,
    cellId: cell.id,
    initialJoints: [...(task.approachPath[0] ?? task.startJoints)],
    homeJoints: [...home],
    sampleInterval,
    commands,
    workpieceId: active.id,
    pickToolQuaternion: [...qToolPick] as Quat,
    pickObjectQuaternion: [...attachment.pickObjectQuaternion] as Quat,
  }
}

/**
 * 从当前关节状态出发，根据工件初始位姿、目标位姿与障碍物生成 10 步抓取—放置任务的结构化方案。
 * 不做编译、不做验证；后续由 `simulate(plan, ...)` 统一编译与验证。
 */
export function planWorkcellMotionPlan(request: PlanRequest): TaskMotionPlanResult {
  const prepared = prepareWorkcellTask(request)
  if (!prepared.ok) return prepared
  return {
    ok: true,
    plan: buildTaskMotionPlan(prepared.task),
    searchAttempts: prepared.task.searchAttempts.map((item) => ({ ...item })),
    graspSearch: prepared.task.graspSearch,
  }
}

/**
 * 兼容 V0.1 的“一步出序列”入口：内部先求结构化方案，再走与 simulate 相同的 compileMotionPlan 与
 * validateCompiledSequence；结果（ok 序列或 validation-failed 完整候选）与 V0.1 语义一致。
 */
export function planWorkcellMotion(request: PlanRequest): PlanResult {
  const prepared = prepareWorkcellTask(request)
  if (!prepared.ok) return prepared
  const task = prepared.task
  const plan = buildTaskMotionPlan(task)
  const compiled = compileMotionPlan(plan, { robot: task.robot, cell: task.cell })
  if (!compiled.ok) {
    const failure = compiled.failure
    failure.searchAttempts = task.searchAttempts.map((item) => ({ ...item }))
    const code: PlanFailureCode =
      failure.category === 'input-invalid'
        ? 'invalid-start'
        : failure.reason === 'compiled-sample-out-of-limits'
          ? 'joint-limit'
          : failure.category === 'ik-not-converged' || failure.category === 'geometric-unreachable'
            ? 'moveL-failed'
            : 'path-blocked'
    const where = compiled.interruption.commandId
      ? `（指令 ${compiled.interruption.commandId}${
          compiled.interruption.frame !== null
            ? `，第 ${compiled.interruption.frame}/${compiled.interruption.frames} 帧`
            : ''
        }）`
      : ''
    return { ok: false, error: { code, stage: failure.stage, detail: `${failure.wording}${where}`, diagnostics: failure } }
  }
  const sequence = compiled.sequence
  const validation = validateCompiledSequence({
    robot: task.robot,
    cell: task.cell,
    workpieces: request.workpieces,
    obstacles: request.obstacles,
    activeWorkpieceId: request.activeWorkpieceId,
    target: { position: request.target.position, quaternion: task.targetQuaternion },
    sequence,
    staticColliders: buildStaticColliders(task.cell),
  })
  if (!validation.ok) {
    // 保留刚生成的完整候选与结构化验证结果，禁止正常执行但允许 full-candidate 诊断回放。
    return {
      ok: false,
      error: {
        code: 'validation-failed',
        stage: 'validation',
        objectId: task.active.id,
        detail: `解后碰撞校验失败：${validation.detail}`,
        diagnostics: {
          ...makeEmptyFailureDiagnostics({
            category: 'candidate-validation-failed',
            phase: 'candidate-validation',
            stage: 'validation',
            reason: 'complete-candidate-failed-validation',
            wording: '完整候选已生成，但约束验证失败；保留原候选与原样本，禁止正常执行，允许 full-candidate 诊断回放。',
            relatedObjects: task.relatedBase,
            notes: [
              `结构化 violations 共 ${validation.violations.length} 条、events ${validation.events.length} 个；legacy failures 仅保留前 ${validation.failures.length} 条摘要。`,
              '完整候选保留在 error.candidate，验证结果保留在 error.validation；候选未被验证器修改。',
            ],
          }),
        },
        candidate: sequence,
        validation,
      },
    }
  }
  sequence.diagnostics.validated = true
  sequence.diagnostics.validationSamples = validation.samples
  sequence.diagnostics.validationSubsteps = validation.substeps
  return { ok: true, sequence }
}

function prepareWorkcellTask(request: PlanRequest): PreparedWorkcellTaskResult {
  const { robot, cell } = request
  const sampleInterval = request.sampleInterval ?? 0.02
  if (!Number.isFinite(sampleInterval) || sampleInterval <= 0) {
    return { ok: false, error: inputFailure('invalid-start', 'invalid-sample-interval', 'sampleInterval 必须为正数') }
  }

  // 受控实验配置：缺省值与既有硬编码完全一致；非负整数校验失败必须明确报错，不得静默忽略。
  const searchBudget = {
    approach: request.searchBudget?.approach ?? DEFAULT_SEARCH_BUDGET.approach,
    transit: request.searchBudget?.transit ?? DEFAULT_SEARCH_BUDGET.transit,
    return: request.searchBudget?.return ?? DEFAULT_SEARCH_BUDGET.return,
  }
  for (const key of ['approach', 'transit', 'return'] as const) {
    const value = searchBudget[key]
    if (!Number.isFinite(value) || !Number.isInteger(value) || value < 0) {
      return {
        ok: false,
        error: inputFailure(
          'invalid-start',
          `invalid-search-budget-${key}`,
          `searchBudget.${key} 必须为非负整数（收到 ${String(value)}）`,
          { stage: 'config', notes: ['非法预算不会被静默替换为默认值；请修正 request.searchBudget。'] },
        ),
      }
    }
  }
  const ikMaxIterations = request.ikMaxIterations ?? DEFAULT_IK_MAX_ITERATIONS
  if (!Number.isFinite(ikMaxIterations) || !Number.isInteger(ikMaxIterations) || ikMaxIterations < 0) {
    return {
      ok: false,
      error: inputFailure(
        'invalid-start',
        'invalid-ik-max-iterations',
        `ikMaxIterations 必须为非负整数（收到 ${String(ikMaxIterations)}）`,
        { stage: 'config', notes: ['非法 IK 迭代配置不会被静默替换为默认值。'] },
      ),
    }
  }

  if (request.startJoints.length !== robot.joints.length || !request.startJoints.every((value) => Number.isFinite(value))) {
    return { ok: false, error: inputFailure('invalid-start', 'invalid-start-joints', '起始关节角缺失或包含非有限值') }
  }
  if (!isWithinLimits(robot, request.startJoints)) {
    return { ok: false, error: inputFailure('joint-limit', 'start-joints-out-of-limits', '起始关节角超出关节限位') }
  }
  const home = clampToLimits(robot, request.homeJoints ?? robot.homeJointsDeg.map(degToRad))
  if (!isWithinLimits(robot, home)) {
    return { ok: false, error: inputFailure('invalid-start', 'home-joints-out-of-limits', '安全位超出关节限位') }
  }

  const stateAssets = [...request.workpieces, ...request.obstacles]
  const active = stateAssets.find((item) => item.id === request.activeWorkpieceId)
  if (!active || active.category !== 'workpiece') {
    return { ok: false, error: inputFailure('no-workpiece', 'no-active-workpiece', '当前工作台上没有可抓取的活动工件') }
  }
  const activeRuntime = request.assetStates?.[active.id]
  if (activeRuntime?.outOfBounds) {
    const wording = `活动工件已越界（${activeRuntime.outOfBounds.reason}），不作为正常抓取目标`
    const failure = inputFailure('workpiece-out-of-bounds', 'workpiece-out-of-bounds', wording, {
      objectId: active.id,
      relatedObjects: [workpieceRelated(active)],
      notes: ['越界后停止该对象继续积分，保留 ID 与最后状态；不能正常抓取。'],
    })
    if (failure.diagnostics) failure.diagnostics.wording = wording
    return {
      ok: false,
      error: failure,
    }
  }
  if (activeRuntime && activeRuntime.motion !== 'resting') {
    const wording = `活动工件仍在运动（${activeRuntime.motion}），等待稳定后再评估`
    const failure = inputFailure('workpiece-not-stable', 'workpiece-not-stable', wording, {
      objectId: active.id,
      relatedObjects: [workpieceRelated(active)],
      notes: ['等待稳定不是永久拒绝；静止后同一工件可重新评估。'],
    })
    if (failure.diagnostics) failure.diagnostics.wording = wording
    return {
      ok: false,
      error: failure,
    }
  }
  const standardUpright = uprightCosine(active.quaternion) >= 0.97
  if (!standardUpright && assetDefinition(active.kind).shape !== 'box') {
    return {
      ok: false,
      error: inputFailure('workpiece-not-upright', 'workpiece-not-upright', `${active.code} 已倾倒，当前有限抓取策略仅支持长方体；需要人工示教`, {
        objectId: active.id,
        relatedObjects: [workpieceRelated(active)],
        notes: ['标准竖直策略仅用于正放工件；其他形状无适配策略时提示人工示教，不冒充无解。'],
      }),
    }
  }
  if (request.target.quaternion.some((value) => !Number.isFinite(value)) || request.target.position.some((value) => !Number.isFinite(value))) {
    return { ok: false, error: inputFailure('invalid-target', 'non-finite-target', '目标位置包含非有限值') }
  }
  if (Math.abs(uprightCosine(request.target.quaternion)) < 0.999) {
    return { ok: false, error: inputFailure('invalid-target', 'target-not-upright', '放置目标姿态必须保持竖直') }
  }

  const definition = assetDefinition(active.kind)
  let gripAperture = gripperApertureForWidth(robot, definition.gripWidth)
  if (standardUpright && gripAperture === null) {
    return {
      ok: false,
      error: inputFailure(
        'invalid-target',
        'grip-width-out-of-range',
        `${active.code} 夹持宽度 ${definition.gripWidth.toFixed(3)} m 超出夹爪范围`,
        { objectId: active.id, relatedObjects: [workpieceRelated(active)] },
      ),
    }
  }
  // 非正放长方体：候选循环会按实际夹持对面的宽度重算开度；这里只是占位。
  if (gripAperture === null) gripAperture = 0.5

  const requestedTargetYaw = yawOfQuaternion(request.target.quaternion)
  const orientations = resolveTaskOrientations(robot, cell, active, request.target.position, requestedTargetYaw)
  // 3R：目标物体最终偏航由取放方位与工件当前偏航决定，忽略请求中不一致的目标偏航。
  const targetQuaternion: Quat =
    robot.orientationMode === 'yaw-coupled'
      ? yawQuaternion(orientations.targetObjectYaw)
      : quatToTuple(quatFromTuple(request.target.quaternion))
  let qToolPick = toolDownQuaternion(orientations.pickToolYaw)
  let qToolPlace = toolDownQuaternion(orientations.placeToolYaw)
  const qObjectPick = quatToTuple(quatFromTuple(active.quaternion))

  const otherAssets = stateAssets.filter((item) => item.id !== active.id)
  const placedActive: AssetInstance = {
    ...active,
    position: [...request.target.position] as Vec3,
    quaternion: [...targetQuaternion] as Quat,
  }
  const targetObb: OBB = makeOBB(request.target.position, definition.dims, targetQuaternion)
  const supportsAtTarget = getSupportSurfaces(cell, otherAssets)
  // V2.0 G09：规划与验证共用支撑接触规则（合法支撑 / 容差内间隙允许；过量穿透 / 无支撑拒绝）。
  const targetSupportContact = evaluateSupportContact({ obb: targetObb, surfaces: supportsAtTarget })
  const supportRejectedByRule =
    targetSupportContact.violation ||
    targetSupportContact.decision === 'no-contact' ||
    targetSupportContact.decision === 'unsupported'
  if (!isSupportedRestPose(targetObb, supportsAtTarget) || supportRejectedByRule) {
    const gapMm = targetSupportContact.gapM === null ? '—' : (targetSupportContact.gapM * 1000).toFixed(3)
    return {
      ok: false,
      error: inputFailure(
        'target-unsupported',
        'target-not-supported',
        targetSupportContact.violation
          ? `${active.code} 在目标位置支撑接触违反：${targetSupportContact.decision}（gap ${gapMm} mm，穿透 ${(targetSupportContact.penetrationM * 1000).toFixed(3)} mm，容差 ${(targetSupportContact.toleranceM * 1000).toFixed(3)} mm，规则 ${targetSupportContact.ruleVersion}）`
          : `${active.code} 在目标位置的四角未获得同一高度支撑`,
        {
          objectId: active.id,
          relatedObjects: [workpieceRelated(active), ...obstacleRelated(request.obstacles)],
          notes: [
            targetSupportContact.violation
              ? `目标位姿支撑接触判定 ${targetSupportContact.decision}（gap ${gapMm} mm）；规划与验证共用规则 ${targetSupportContact.ruleVersion}，属前置条件不满足，未进入 IK/路径搜索。`
              : '目标位姿未被场景支撑面支持，属于前置条件不满足；未进入 IK/路径搜索。',
          ],
        },
      ),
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
      error: inputFailure(
        'target-collision',
        'target-placement-collides',
        `目标位置与 ${targetCollisions.join(', ')} 重叠`,
        {
          objectId: active.id,
          relatedObjects: [
            workpieceRelated(active),
            ...targetCollisions.map((id) => ({ id, kind: null, role: 'target-collision-object' })),
          ],
          notes: ['目标放置位与场景对象重叠，属于前置条件不满足；未进入 IK/路径搜索。'],
        },
      ),
    }
  }

  const staticColliders = buildStaticColliders(cell)
  let attachment: CarriedAttachment = {
    instance: active,
    pickToolQuaternion: qToolPick,
    pickObjectQuaternion: qObjectPick,
  }

  const beforeGrip = createPhaseChecker('beforeGrip', robot, cell, staticColliders, otherAssets, active, placedActive, 1)
  let carry = createPhaseChecker('carry', robot, cell, staticColliders, otherAssets, active, placedActive, gripAperture, attachment)
  const afterRelease = createPhaseChecker('afterRelease', robot, cell, staticColliders, otherAssets, active, placedActive, 1)
  const finalChecker = createPhaseChecker('final', robot, cell, staticColliders, otherAssets, active, placedActive, 1)

  const startJoints = cloneJoints(request.startJoints)
  const startHits = beforeGrip.hits(startJoints)
  if (startHits.length > 0) {
    return {
      ok: false,
      error: inputFailure('start-collision', 'start-pose-collides', `当前机械臂姿态已碰撞：${describeHits(startHits)}`, {
        stage: 'start',
        objectId: active.id,
        relatedObjects: dedupeRelatedObjects([
          workpieceRelated(active),
          ...startHits.flatMap((hit) => [
            { id: hit.source, kind: 'robot-part', role: 'collision-source' },
            { id: hit.targetId, kind: hit.targetKind, role: 'collision-target' },
          ]),
        ]),
      }),
    }
  }

  const relatedBase: RelatedObjectRef[] = dedupeRelatedObjects([
    workpieceRelated(active),
    { id: 'target', kind: 'target', role: 'place-target' },
    ...obstacleRelated(request.obstacles),
  ])

  const pickAttempts: IkDiagnostic[] = []
  let qPickAbove: number[] | null = null
  let qPick: number[] | null = null
  let pickFailure: PlanFailure | null = null
  let graspSearch: GraspCandidateSearch | null = null
  const graspAttemptLog: Array<{ candidateId: string; order: number; outcome: string; detail: string }> = []

  interface PickAttempt {
    candidateId: string | null
    order: number
    toolQuaternion: Quat
    graspPosition: Vec3
    approachDir: Vec3
    clearance: number
    aperture: number
    label: string
  }
  const pickPlan: PickAttempt[] = []
  if (request.manualGrasp) {
    const teaching = request.manualGrasp
    const clearances = teaching.clearance !== undefined ? [teaching.clearance] : APPROACH_CLEARANCES
    for (const clearance of clearances) {
      pickPlan.push({
        candidateId: teaching.id,
        order: -100,
        toolQuaternion: teaching.toolQuaternion,
        graspPosition: teaching.graspPosition ?? active.position,
        approachDir: teaching.approachDir ?? [0, 1, 0],
        clearance,
        aperture: teaching.aperture,
        label: `人工示教 ${teaching.label ?? teaching.id} · +${Math.round(clearance * 1000)} mm`,
      })
    }
  }
  if (standardUpright) {
    for (const clearance of APPROACH_CLEARANCES) {
      pickPlan.push({
        candidateId: null,
        order: 0,
        toolQuaternion: qToolPick,
        graspPosition: active.position,
        approachDir: [0, 1, 0],
        clearance,
        aperture: gripAperture,
        label: `标准竖直 · 上方 +${Math.round(clearance * 1000)} mm`,
      })
    }
  } else {
    graspSearch = searchBoxGraspCandidates({ robot, active })
    for (const candidate of graspSearch.candidates) {
      for (const clearance of APPROACH_CLEARANCES) {
        pickPlan.push({
          candidateId: candidate.id,
          order: candidate.order,
          toolQuaternion: candidate.toolQuaternion,
          graspPosition: candidate.graspPosition,
          approachDir: candidate.approachDir,
          clearance,
          aperture: candidate.aperture,
          label: `${candidate.strategy} ${candidate.id} · +${Math.round(clearance * 1000)} mm`,
        })
      }
    }
    if (pickPlan.length === 0) {
      return {
        ok: false,
        error: inputFailure(
          'workpiece-not-upright',
          'no-finite-grasp-candidate',
          `${active.code} 已倾倒，有限抓取候选为空：当前姿态 / 开度没有可用夹持对面或接近方向；需要人工示教`,
          {
            objectId: active.id,
            relatedObjects: [workpieceRelated(active)],
            notes: [
              ...graspSearch.notes,
              ...graspSearch.rejections.slice(0, 4).map((item) => item.reason),
            ],
          },
        ),
      }
    }
  }

  if (request.manualGraspOnly) {
    // 受控对照：只保留人工示教候选，不回退到标准 / 有限自动候选。
    const manualId = request.manualGrasp?.id
    const manualEntries = manualId ? pickPlan.filter((item) => item.candidateId === manualId) : []
    pickPlan.splice(0, pickPlan.length, ...manualEntries)
  }

  for (const attempt of pickPlan) {
    const candidateAttachment: CarriedAttachment = {
      instance: active,
      pickToolQuaternion: attempt.toolQuaternion,
      pickObjectQuaternion: qObjectPick,
    }
    const candidateCarry = createPhaseChecker(
      'carry',
      robot,
      cell,
      staticColliders,
      otherAssets,
      active,
      placedActive,
      attempt.aperture,
      candidateAttachment,
    )
    const abovePosition: Vec3 = [
      attempt.graspPosition[0] + attempt.approachDir[0] * attempt.clearance,
      attempt.graspPosition[1] + attempt.approachDir[1] * attempt.clearance,
      attempt.graspPosition[2] + attempt.approachDir[2] * attempt.clearance,
    ]
    const attemptId = attempt.candidateId ?? 'standard-upright'
    const logAttempt = (outcome: string, detail = ''): void => {
      graspAttemptLog.push({ candidateId: attemptId, order: attempt.order, outcome, detail })
    }
    const above = solveAtPose(
      robot,
      cell,
      abovePosition,
      attempt.toolQuaternion,
      beforeGrip,
      [startJoints],
      home,
      `取件上方 ${attempt.label}`,
      'pick-unreachable',
      { ikMaxIterations, poseKind: 'pick-above', relatedObjects: relatedBase },
    )
    if (!above.ok) {
      pickAttempts.push(above.ik)
      pickFailure = above.failure
      logAttempt('ik-above-failed', above.failure.detail)
      continue
    }
    const grasp = solveAtPose(
      robot,
      cell,
      attempt.graspPosition,
      attempt.toolQuaternion,
      beforeGrip,
      [above.solution.joints],
      home,
      `取件夹持位 ${attempt.label}`,
      'pick-unreachable',
      { ikMaxIterations, poseKind: 'pick-grasp', relatedObjects: relatedBase },
    )
    if (!grasp.ok) {
      pickAttempts.push(grasp.ik)
      pickFailure = grasp.failure
      logAttempt('ik-grasp-failed', grasp.failure.detail)
      continue
    }
    if (!segmentFree(beforeGrip, above.solution.joints, grasp.solution.joints, 0.006)) {
      pickFailure = buildSegmentFailure(
        'pick-approach',
        `取件接近段（${attempt.label}）与场景碰撞`,
        relatedBase,
        '当前规划条件下未找到无碰撞的取件接近段（不构成全局无解证明）',
      )
      logAttempt('approach-collision', pickFailure.detail)
      continue
    }
    if (
      !candidateCarry.free(grasp.solution.joints) ||
      !candidateCarry.free(above.solution.joints) ||
      !segmentFree(candidateCarry, grasp.solution.joints, above.solution.joints, 0.006)
    ) {
      const hits = candidateCarry.hits(grasp.solution.joints)
      pickFailure = buildSegmentFailure(
        'pick-lift',
        `夹持抬升段（${attempt.label}）受碰撞阻挡：${describeHits(hits) || '路径碰撞'}`,
        dedupeRelatedObjects([...relatedBase, ...hitsRelated(hits)]),
        '当前规划条件下未找到无碰撞的夹持抬升段（不构成全局无解证明）',
      )
      logAttempt('lift-collision', pickFailure.detail)
      continue
    }
    qPickAbove = above.solution.joints
    qPick = grasp.solution.joints
    if (attempt.candidateId) {
      qToolPick = attempt.toolQuaternion
      gripAperture = attempt.aperture
      attachment = candidateAttachment
      carry = candidateCarry
      // 侧向抓取后：targetQ = qToolPlace × (qToolPick⁻¹ × qObjectPick)
      qToolPlace = quatToTuple(
        quatFromTuple(targetQuaternion)
          .multiply(quatFromTuple(qObjectPick).invert())
          .multiply(quatFromTuple(attempt.toolQuaternion)),
      )
      // V2.0 G04 手动示教：允许人工给定放置工具姿态（如恢复为默认 toolDown），仍需通过放置 IK / 碰撞 / 验证。
      if (
        request.manualGrasp &&
        attempt.candidateId === request.manualGrasp.id &&
        request.manualGrasp.placeToolQuaternion
      ) {
        qToolPlace = [...request.manualGrasp.placeToolQuaternion] as Quat
      }
    }
    logAttempt('selected', attempt.label)
    break
  }
  if (graspSearch) graspSearch = { ...graspSearch, attempts: graspAttemptLog }
  if (!qPickAbove || !qPick) {
    if (graspSearch && pickFailure?.diagnostics) {
      pickFailure.diagnostics.notes.push(
        `有限抓取候选：枚举 ${graspSearch.candidates.length} 个、尝试 ${graspAttemptLog.length} 次、选中 0；前序结果：${graspAttemptLog
          .slice(0, 4)
          .map((item) => `${item.candidateId}(${item.outcome})`)
          .join(' → ')}`,
      )
    }
    if (pickFailure && pickFailure.code !== 'pick-unreachable') {
      // 非 IK 失败（接近/抬升段碰撞）：保留该失败分类，同时附上此前已累计的 IK 尝试摘要。
      if (pickFailure.diagnostics) pickFailure.diagnostics.ikAttempts = summarizeIkAttempts(pickAttempts)
      return { ok: false, error: pickFailure }
    }
    const pickIkFailure = finalizeIkFamilyFailure({
      task: 'pick',
      robot,
      cell,
      worldPosition: active.position,
      toolQuaternion: qToolPick,
      code: 'pick-unreachable',
      fallback: pickFailure,
      attempts: pickAttempts,
      relatedObjects: relatedBase,
    })
    if (graspSearch && pickIkFailure.diagnostics) {
      const outcomeCounts: Record<string, number> = {}
      for (const item of graspAttemptLog) outcomeCounts[item.outcome] = (outcomeCounts[item.outcome] ?? 0) + 1
      pickIkFailure.diagnostics.notes.push(
        `有限抓取候选：枚举 ${graspSearch.candidates.length} 个、尝试 ${graspAttemptLog.length} 次、选中 0；结果计数 ${JSON.stringify(outcomeCounts)}；前序：${graspAttemptLog
          .slice(0, 4)
          .map((item) => `${item.candidateId}(${item.outcome})`)
          .join(' → ')}`,
      )
    }
    return { ok: false, error: pickIkFailure }
  }

  const placeAttempts: IkDiagnostic[] = []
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
      { ikMaxIterations, poseKind: 'place-above', relatedObjects: relatedBase },
    )
    if (!above.ok) {
      placeAttempts.push(above.ik)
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
      { ikMaxIterations, poseKind: 'place-grasp', relatedObjects: relatedBase },
    )
    if (!place.ok) {
      placeAttempts.push(place.ik)
      placeFailure = place.failure
      continue
    }
    if (!segmentFree(carry, above.solution.joints, place.solution.joints, 0.006)) {
      placeFailure = buildSegmentFailure(
        'place-descent',
        `放置下降段 +${clearance.toFixed(2)} m 与场景碰撞`,
        relatedBase,
        '当前规划条件下未找到无碰撞的放置下降段（不构成全局无解证明）',
      )
      continue
    }
    if (
      !afterRelease.free(place.solution.joints) ||
      !afterRelease.free(above.solution.joints) ||
      !segmentFree(afterRelease, place.solution.joints, above.solution.joints, 0.006)
    ) {
      const hits = afterRelease.hits(place.solution.joints)
      placeFailure = buildSegmentFailure(
        'place-retract',
        `放置后抬升段受碰撞阻挡：${describeHits(hits) || '路径碰撞'}`,
        dedupeRelatedObjects([...relatedBase, ...hitsRelated(hits)]),
        '当前规划条件下未找到无碰撞的放置后抬升段（不构成全局无解证明）',
      )
      continue
    }
    qPlaceAbove = above.solution.joints
    qPlace = place.solution.joints
    break
  }
  if (!qPlaceAbove || !qPlace) {
    const noteForPlace = graspSearch
      ? `有限抓取候选：已选中 ${graspAttemptLog.find((item) => item.outcome === 'selected')?.candidateId ?? '—'}（抓取阶段通过），放置阶段未通过；放置失败与抓取候选独立。`
      : null
    if (placeFailure && placeFailure.code !== 'place-unreachable') {
      if (placeFailure.diagnostics) {
        placeFailure.diagnostics.ikAttempts = summarizeIkAttempts(placeAttempts)
        if (noteForPlace) placeFailure.diagnostics.notes.push(noteForPlace)
      }
      return { ok: false, error: placeFailure }
    }
    const placeIkFailure = finalizeIkFamilyFailure({
      task: 'place',
      robot,
      cell,
      worldPosition: request.target.position,
      toolQuaternion: qToolPlace,
      code: 'place-unreachable',
      fallback: placeFailure,
      attempts: placeAttempts,
      relatedObjects: relatedBase,
    })
    if (noteForPlace && placeIkFailure.diagnostics) placeIkFailure.diagnostics.notes.push(noteForPlace)
    return { ok: false, error: placeIkFailure }
  }

  const searchAttempts: SearchDiagnostic[] = []
  const approachSearch = planJointPath(startJoints, qPickAbove, beforeGrip, robot, {
    viaHome: home,
    maxIterations: searchBudget.approach,
    stage: 'start-to-pick',
    route: 'approach',
  })
  searchAttempts.push(approachSearch.diagnostics)
  if (!approachSearch.path) {
    return { ok: false, error: buildSearchFailure(approachSearch.diagnostics, searchAttempts, relatedBase) }
  }

  const transitSearch = planJointPath(qPickAbove, qPlaceAbove, carry, robot, {
    viaHome: home,
    maxIterations: searchBudget.transit,
    stage: 'carry-transit',
    route: 'transit',
  })
  searchAttempts.push(transitSearch.diagnostics)
  if (!transitSearch.path) {
    return { ok: false, error: buildSearchFailure(transitSearch.diagnostics, searchAttempts, relatedBase) }
  }
  const [transitA, transitB] = splitPathAtHalf(transitSearch.path)

  const returnSearch = planJointPath(qPlaceAbove, home, finalChecker, robot, {
    maxIterations: searchBudget.return,
    stage: 'return-home',
    route: 'return',
  })
  searchAttempts.push(returnSearch.diagnostics)
  if (!returnSearch.path) {
    return {
      ok: false,
      error: buildSearchFailure(returnSearch.diagnostics, searchAttempts, [
        ...relatedBase,
        workpieceRelated(active, true),
        { id: 'home', kind: 'joint-configuration', role: 'return-home' },
      ]),
    }
  }
  return {
    ok: true,
    task: {
      robot,
      cell,
      sampleInterval,
      home,
      startJoints,
      targetQuaternion,
      active,
      attachment,
      qToolPick,
      qToolPlace,
      gripAperture,
      qPickAbove,
      qPick,
      qPlaceAbove,
      qPlace,
      approachPath: approachSearch.path,
      transitA,
      transitB,
      returnPath: returnSearch.path,
      relatedBase,
      searchAttempts: searchAttempts.map((item) => ({ ...item })),
      graspSearch,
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
    stage: 'manual-path',
    route: 'manual',
  }).path
}
