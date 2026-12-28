import {
  ASSET_CATALOG,
  MAX_WORKBENCH_WIDTH,
  MIN_WORKBENCH_WIDTH,
  type AssetCategory,
  type AssetInstance,
  type AssetKind,
  type WorkcellState,
} from './assets'
import type { Pose, Quat, Vec3 } from './math'
import type { MotionPhase, WorkpieceState } from './motion'
import { MOTION_PLAN_FORMAT, type MotionPlan, type MotionPlanCommand, type TeachPoint } from './motionPlan'
import type { PlanLibraryState, PlanOrigin, PlanTaskBinding } from './planLibrary'
import { ROBOT_CATALOG } from './robot'
import {
  createWorkpieceRuntimeState,
  FALL_MOTION_CONFIG,
  type FallHistoryEvent,
  type FallHistoryKind,
  type FallMotionConfig,
  type GraspAssessmentStatus,
  type WorkpieceMotionState,
  type WorkpiecePosture,
  type WorkpieceRuntimeState,
  type WorkpieceStateSnapshot,
  type WorkpieceSupport,
  type WorkpieceSupportKind,
} from './workpieceRuntime'
import { CONTACT_RULES, type ContactRuleConfig } from '../simulation/contactRules'
import {
  DEFAULT_SAMPLE_INTERVAL,
  SOLVER_ERROR_THRESHOLDS,
  SOLVER_RANDOM_SEED,
  SOLVER_SEARCH_BUDGET,
  SOLVER_VERSION,
  VALIDATION_CONFIG,
} from './experimentLog'

/**
 * V2.0-6 版本化项目包（纯领域层）。
 *
 * 边界：
 * - 只定义普通、可 JSON 序列化的数据与纯函数；不依赖 Vue / Three.js / 真实规划器 / 仿真。
 * - 项目包是“可分享、可跨环境复现”的离线快照：项目索引 + 场景快照 + 方案 + 运行记录 + 配置。
 * - 方案身份（plan.id / planFingerprint）与运行身份（runId / run.fingerprint）分开保存；
 *   run.fingerprint 是执行记录自身的内容哈希，绝不是方案 ID。
 * - 校验只判断“结构、类型、引用、参数范围、数值有限性”。关节超限、碰撞、IK 无解等
 *   “物理失败”仍可作为失败方案保存，由 simulate / 验证器给出结论，不在此拒绝。
 * - 历史 passed / normalExecution 字段仅供查阅；导入后当前许可必须由本次验证重新推导。
 * - 阶段保存 / 导入本身不在这里做；“全部校验成功才切换项目”由调用方在拿到 ok 后执行。
 * - 不保存浏览器草稿、Vue 响应式对象、函数、Three.js 对象；save/load 的 UI 与 useWorkcell 接线不在本文件。
 *
 * 运行记录为简化摘要：保存方案 / 场景指纹、执行模式、种子、预算、采样摘要、事件、失败区间、
 * 四层结果摘要与运行指纹；不逐条内嵌完整样本轨迹（trajectory 由 trajectoryFingerprint 引用）
 * 与每个运行的完整场景副本（exact scene 在包级 scene 中，运行用 sceneFingerprint 关联）。
 */

export const PROJECT_PACKAGE_FORMAT = 'seekdelta.project/1' as const
export const PROJECT_PACKAGE_DEFAULT_SOFTWARE_VERSION = '2.0.0'

/** 与 `simulation/graspStrategies.ts` 的 `GRASP_SEARCH_VERSION` 对齐；避免让领域层运行时引入 Three.js。 */
export const PROJECT_PACKAGE_GRASP_SEARCH_VERSION = 'seekdelta.grasp-search/1'

/** 结构 / 参数范围上限（s）。超出这些值视为无效包，而不是“物理失败”。 */
export const PROJECT_PACKAGE_LIMITS = Object.freeze({
  minSampleIntervalS: 0.0001,
  maxSampleIntervalS: 60,
  minDurationS: 0.0001,
  maxDurationS: 3600,
})

/* -------------------------------------------------------------------------- */
/* 对外数据契约                                                                */
/* -------------------------------------------------------------------------- */

export interface ProjectPackageIssue {
  /** 指向对象与字段的 JSONPath，例如 `$.plans[1].commands[0].kind`。 */
  path: string
  /** 稳定的问题代码（见各校验分支；测试与界面可据此分类）。 */
  code: string
  message: string
}

/** 接触规则版本与容差（快照，不强制等于当前运行时常量）。 */
export type ProjectContactRules = Omit<ContactRuleConfig, 'version'> & { version: string }
/** 跌落 / 静止 / 支撑运行时阈值（快照）。 */
export type ProjectFallMotionRules = Omit<FallMotionConfig, 'version'> & { version: string }

export interface ProjectSolverConfig {
  algorithm: string
  version: string
  randomSeed: number
  searchBudget: Record<string, number>
  sampleInterval: number
  errorThresholds: { positionM: number | null; orientationRad: number | null }
}

export interface ProjectValidationConfig {
  collisionModel: string
  sampleInterval: number
  midpointChecks: boolean
}

export interface ProjectConfigSnapshot {
  contactRules: ProjectContactRules
  fallMotion: ProjectFallMotionRules
  graspSearchVersion: string
  solver: ProjectSolverConfig
  validation: ProjectValidationConfig
}

/** 任务目标（基座系）：位置 m + 方位角 deg；与界面 TargetFields 结构一致。 */
export interface ProjectTaskTarget {
  x: number
  y: number
  z: number
  yawDeg: number
}

export interface ProjectSceneSnapshot {
  /** 机器人模型 ID（必须存在于 ROBOT_CATALOG）。 */
  robotId: string
  /** 可还原的 WorkcellState（含 workpieces / obstacles / activeWorkpieceId / assetStates）。 */
  state: WorkcellState
  target: ProjectTaskTarget
}

/** 方案库索引条目：只存可序列化元数据；真正的 MotionPlan 在 `plans[]`，以 id 对应。 */
export interface ProjectPlanIndexEntry {
  id: string
  parentId: string | null
  origin: PlanOrigin
  note: string | null
  taskBinding: PlanTaskBinding | null
  createdSeq: number
  passed: boolean
  passedSeq: number | null
}

export interface ProjectPackageIndex {
  baselineId: string | null
  workingId: string | null
  reviewId: string | null
  entries: ProjectPlanIndexEntry[]
}

export type ProjectRunTrigger = 'initial' | 'manual' | 'reset' | 'auto' | 'revalidate' | 'imported' | 'unknown'
export type ProjectRunExecutionMode = 'normal' | 'diagnostic' | 'replay' | 'unknown'
export type ProjectRunStatus = 'success' | 'failure'
export type ProjectRunGenerationStatus = 'complete' | 'partial' | 'none'
export type ProjectRunValidationStatus = 'passed' | 'failed' | 'incomplete' | 'not-validated'
export type ProjectRunReplayEligibility = 'full-candidate' | 'partial-samples' | 'none'

/** 运行事件摘要：time 为模拟 / 轨迹时间（s），不是墙钟；kind 为开放字符串（如 task.start / collision.detected）。 */
export interface ProjectRunEvent {
  id: string
  time: number
  kind: string
  objectId: string | null
  stepId: string | null
}

/** 失败 / 违规区间摘要（用于定位到时间与样本范围；不内嵌全部 violation）。 */
export interface ProjectRunFailureInterval {
  code: string
  detail: string
  stage: string | null
  stepId: string | null
  fromTime: number | null
  toTime: number | null
  fromSample: number | null
  toSample: number | null
}

/** 轨迹采样摘要：完整样本不进入项目包，只保留数量、时长、间隔与轨迹指纹。 */
export interface ProjectRunSampleSummary {
  count: number
  duration: number
  sampleInterval: number
  trajectoryFingerprint: string | null
}

/** 四层结果摘要：生成 / 验证 / 正常执行许可 / 诊断回放资格。历史值仅供查阅。 */
export interface ProjectRunResultSummary {
  status: ProjectRunStatus
  generation: ProjectRunGenerationStatus
  validation: ProjectRunValidationStatus
  normalExecution: boolean
  replay: ProjectRunReplayEligibility
  failureCategory: string | null
  failureCode: string | null
  failureStage: string | null
  failureDetail: string | null
}

export interface ProjectRunRecord {
  /** 运行 ID（如 RUN-0001）；与 planId 分属两个身份空间。 */
  runId: string
  /** 本次运行针对 / 产出的方案 ID；无完整方案（规划失败、仅任务输入）时为 null。 */
  planId: string | null
  /** 运行时方案内容指纹（planFingerprint(plan)）；不是方案 ID，也不随当前方案改动而回写。 */
  planFingerprint: string | null
  /** 运行时场景快照的指纹；精确场景在包级 scene，不逐运行复制。 */
  sceneFingerprint: string | null
  createdAt: string
  trigger: ProjectRunTrigger
  executionMode: ProjectRunExecutionMode
  softwareVersion: string
  seed: number | null
  budget: Record<string, number> | null
  samples: ProjectRunSampleSummary | null
  events: ProjectRunEvent[]
  failureIntervals: ProjectRunFailureInterval[]
  result: ProjectRunResultSummary
  /** 运行记录自身的内容指纹（`run-` 前缀 + 64 位 FNV-1a）；由 projectRunFingerprint 确定性推导。 */
  fingerprint: string
}

export interface ProjectPackage {
  format: typeof PROJECT_PACKAGE_FORMAT
  exportedAt: string
  softwareVersion: string
  index: ProjectPackageIndex
  scene: ProjectSceneSnapshot
  /** 方案数组与 index.entries 一一对应（按 ID），顺序不要求相同。 */
  plans: MotionPlan[]
  runRecords: ProjectRunRecord[]
  config: ProjectConfigSnapshot
}

export interface CreateProjectRunRecordInput {
  runId: string
  planId?: string | null
  planFingerprint?: string | null
  sceneFingerprint?: string | null
  createdAt?: string
  trigger?: ProjectRunTrigger
  executionMode?: ProjectRunExecutionMode
  softwareVersion?: string
  seed?: number | null
  budget?: Readonly<Record<string, number>> | null
  samples?: ProjectRunSampleSummary | null
  events?: readonly ProjectRunEvent[]
  /** 缺省为 null；注意结果摘要必须显式给出，不伪造历史许可。 */
  failureIntervals?: readonly ProjectRunFailureInterval[]
  result: ProjectRunResultSummary
}

export interface CreateProjectPackageInput {
  exportedAt?: string
  softwareVersion?: string
  index: ProjectPackageIndex
  scene: ProjectSceneSnapshot
  plans: readonly MotionPlan[]
  runRecords?: readonly CreateProjectRunRecordInput[]
  /** 缺省使用当前运行时常量（createDefaultProjectConfig()）。 */
  config?: ProjectConfigSnapshot
}

export interface ProjectPackageValidationSuccess {
  ok: true
  package: ProjectPackage
  issues: ProjectPackageIssue[]
}

export interface ProjectPackageValidationFailure {
  ok: false
  package: null
  issues: ProjectPackageIssue[]
}

export type ProjectPackageValidationResult = ProjectPackageValidationSuccess | ProjectPackageValidationFailure

export class ProjectPackageValidationError extends Error {
  readonly issues: ProjectPackageIssue[]

  constructor(issues: ProjectPackageIssue[], action = '项目包') {
    const first = issues[0]
    super(`${action}校验失败（${issues.length} 个问题）${first ? `：${first.path} ${first.message}` : ''}`)
    this.name = 'ProjectPackageValidationError'
    this.issues = issues
  }
}

/* -------------------------------------------------------------------------- */
/* 常量与默认值                                                                */
/* -------------------------------------------------------------------------- */

const MOTION_PHASES = ['approach', 'grasp', 'transport', 'place', 'return'] as const satisfies readonly MotionPhase[]
const WORKPIECE_STATES = ['bin', 'gripped', 'placed'] as const satisfies readonly WorkpieceState[]
const PLAN_SOURCES = ['auto-planner', 'manual', 'diagnostic-fixture', 'imported', 'unknown'] as const satisfies readonly MotionPlan['source'][]
const PLAN_ORIGINS = ['auto-planner', 'manual', 'imported', 'diagnostic', 'unknown'] as const satisfies readonly PlanOrigin[]
const TEACH_POINT_SOURCES = ['jog', 'pose', 'pause-frame', 'copy'] as const satisfies readonly TeachPoint['source'][]
const TEACH_POINT_FRAMES = ['joint', 'base'] as const satisfies readonly TeachPoint['frame'][]
const TEACH_POINT_MOTIONS = ['MoveJ', 'MoveL'] as const satisfies readonly TeachPoint['motion'][]
const ASSET_CATEGORIES = ['workpiece', 'obstacle'] as const satisfies readonly AssetCategory[]
const CONVEYOR_YAWS = [0, 90, 180, 270] as const

const RUN_TRIGGERS = ['initial', 'manual', 'reset', 'auto', 'revalidate', 'imported', 'unknown'] as const satisfies readonly ProjectRunTrigger[]
const RUN_EXECUTION_MODES = ['normal', 'diagnostic', 'replay', 'unknown'] as const satisfies readonly ProjectRunExecutionMode[]
const RUN_STATUSES = ['success', 'failure'] as const satisfies readonly ProjectRunStatus[]
const RUN_GENERATIONS = ['complete', 'partial', 'none'] as const satisfies readonly ProjectRunGenerationStatus[]
const RUN_VALIDATIONS = ['passed', 'failed', 'incomplete', 'not-validated'] as const satisfies readonly ProjectRunValidationStatus[]
const RUN_REPLAY_ELIGIBILITIES = ['full-candidate', 'partial-samples', 'none'] as const satisfies readonly ProjectRunReplayEligibility[]

const WORKPIECE_MOTION_STATES = ['resting', 'falling', 'sliding', 'rolling', 'out-of-bounds'] as const satisfies readonly WorkpieceMotionState[]
const WORKPIECE_POSTURES = ['upright', 'tilted', 'side', 'upside-down', 'unknown'] as const satisfies readonly WorkpiecePosture[]
const WORKPIECE_SUPPORT_KINDS = ['table', 'equipment', 'workpiece', 'ground', 'none'] as const satisfies readonly WorkpieceSupportKind[]
const GRASP_ASSESSMENT_STATUSES = [
  'not-evaluated',
  'waiting-stable',
  'strategy-unsupported',
  'insufficient-opening',
  'posture-unreachable',
  'approach-blocked',
  'cannot-detach',
  'budget-exhausted',
  'graspable',
] as const satisfies readonly GraspAssessmentStatus[]
const FALL_HISTORY_KINDS = ['leave-table', 'landed', 'stabilized', 'support-changed', 'out-of-bounds', 'manual-delete'] as const satisfies readonly FallHistoryKind[]

const ROBOT_JOINT_COUNTS: ReadonlyMap<string, number> = new Map(ROBOT_CATALOG.map((robot) => [robot.id, robot.joints.length]))
const ROBOT_IDS: ReadonlySet<string> = new Set(ROBOT_CATALOG.map((robot) => robot.id))
const ASSET_KIND_SET: ReadonlySet<string> = new Set(ASSET_CATALOG.map((item) => item.kind))
const ASSET_CATEGORY_BY_KIND: ReadonlyMap<string, AssetCategory> = new Map(ASSET_CATALOG.map((item) => [item.kind, item.category]))

/** 用当前仓库常量构造一份配置快照（深拷贝，可安全修改返回值）。 */
export function createDefaultProjectConfig(): ProjectConfigSnapshot {
  return {
    contactRules: { ...CONTACT_RULES },
    fallMotion: { ...FALL_MOTION_CONFIG },
    graspSearchVersion: PROJECT_PACKAGE_GRASP_SEARCH_VERSION,
    solver: {
      algorithm: 'DLS-IK + RRT-Connect',
      version: SOLVER_VERSION,
      randomSeed: SOLVER_RANDOM_SEED,
      searchBudget: { ...SOLVER_SEARCH_BUDGET },
      sampleInterval: DEFAULT_SAMPLE_INTERVAL,
      errorThresholds: { ...SOLVER_ERROR_THRESHOLDS },
    },
    validation: {
      collisionModel: VALIDATION_CONFIG.collisionModel,
      sampleInterval: DEFAULT_SAMPLE_INTERVAL,
      midpointChecks: VALIDATION_CONFIG.midpointChecks,
    },
  }
}

/** 从方案库提取纯索引（去掉不可进入索引的 plan 本体与任何响应式代理）。 */
export function projectIndexFromPlanLibrary(library: PlanLibraryState): ProjectPackageIndex {
  return {
    baselineId: library.baselineId,
    workingId: library.workingId,
    reviewId: library.reviewId,
    entries: library.entries.map((entry) => ({
      id: entry.id,
      parentId: entry.parentId,
      origin: entry.origin,
      note: entry.note,
      taskBinding: entry.taskBinding
        ? {
            robotId: entry.taskBinding.robotId,
            activeWorkpieceId: entry.taskBinding.activeWorkpieceId,
            targetPosition: [...entry.taskBinding.targetPosition] as Vec3,
            targetQuaternion: [...entry.taskBinding.targetQuaternion] as Quat,
            workbenchWidth: entry.taskBinding.workbenchWidth,
            robotBase: [...entry.taskBinding.robotBase] as Vec3,
          }
        : null,
      createdSeq: entry.createdSeq,
      passed: entry.passed,
      passedSeq: entry.passedSeq,
    })),
  }
}

/* -------------------------------------------------------------------------- */
/* 稳定指纹（确定性、无随机、无外部依赖）                                       */
/* -------------------------------------------------------------------------- */

function fnv1a64Hex(text: string): string {
  let hash = 0xcbf29ce484222325n
  for (let index = 0; index < text.length; index += 1) {
    hash ^= BigInt(text.charCodeAt(index))
    hash = (hash * 0x100000001b3n) & 0xffffffffffffffffn
  }
  return hash.toString(16).padStart(16, '0')
}

function canonicalize(value: unknown): unknown {
  if (Array.isArray(value)) return value.map((item) => canonicalize(item))
  if (value && typeof value === 'object') {
    const source = value as Record<string, unknown>
    const result: Record<string, unknown> = {}
    for (const key of Object.keys(source).sort()) {
      const item = source[key]
      if (item !== undefined) result[key] = canonicalize(item)
    }
    return result
  }
  return value
}

/** 按对象键排序后的规范 JSON（与输入对象的键顺序无关）。 */
export function canonicalProjectJson(value: unknown): string {
  return JSON.stringify(canonicalize(value))
}

/** 项目包内容指纹：确定性 64 位 FNV-1a（`pkg-` 前缀），与导出时间等全部内容相关，键顺序无关。 */
export function projectPackageFingerprint(pkg: ProjectPackage): string {
  return `pkg-${fnv1a64Hex(canonicalProjectJson(pkg))}`
}

/** 运行记录内容指纹（不含 fingerprint 字段本身）：`run-` 前缀，代表一次执行记录而非方案身份。 */
export function projectRunFingerprint(record: Omit<ProjectRunRecord, 'fingerprint'> | ProjectRunRecord): string {
  const { fingerprint: _ignored, ...payload } = record as ProjectRunRecord
  return `run-${fnv1a64Hex(canonicalProjectJson(payload))}`
}

/** 方案 ID 列表（顺序与 plans 一致）。方案身份是 plan.id，不是指纹也不是 runId。 */
export function packagePlanIds(pkg: ProjectPackage): string[] {
  return pkg.plans.map((plan) => plan.id)
}

/** 运行记录 ID 列表（顺序与 runRecords 一致）。 */
export function packageRunIds(pkg: ProjectPackage): string[] {
  return pkg.runRecords.map((run) => run.runId)
}

/** 去重后的运行 ID（正常包中 runId 已唯一；用于跨文件合并时的身份核对）。 */
export function distinctRunIds(pkg: ProjectPackage): string[] {
  return [...new Set(packageRunIds(pkg))]
}

/** 某方案的全部运行记录（同一 planId 可对应多次运行，runId / fingerprint 各不相同）。 */
export function runsForPlan(pkg: ProjectPackage, planId: string): ProjectRunRecord[] {
  return pkg.runRecords.filter((run) => run.planId === planId)
}

/* -------------------------------------------------------------------------- */
/* 校验基础工具                                                                */
/* -------------------------------------------------------------------------- */

interface ValidationContext {
  issues: ProjectPackageIssue[]
  add(path: string, code: string, message: string): void
}

function createContext(): ValidationContext {
  const issues: ProjectPackageIssue[] = []
  return {
    issues,
    add(path, code, message) {
      issues.push({ path, code, message })
    },
  }
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value)
}

/** 仅把“自有且非 undefined”视为已提供，与 JSON 往返语义一致（undefined 可选字段会被省略）。 */
function hasOwn(obj: Record<string, unknown>, key: string): boolean {
  return Object.prototype.hasOwnProperty.call(obj, key) && obj[key] !== undefined
}

function joinPath(base: string, key: string): string {
  return /^[A-Za-z_$][A-Za-z0-9_$]*$/.test(key) ? `${base}.${key}` : `${base}[${JSON.stringify(key)}]`
}

function indexPath(base: string, index: number): string {
  return `${base}[${index}]`
}

/**
 * 用“原对象键顺序 + 规范化后的值”重建对象：既剥离未知字段 / undefined，又保留 MotionPlan 原有的键顺序。
 * 现有 `planFingerprint` 使用 JSON.stringify（键顺序敏感）；保持输入键顺序可让导出前后的方案指纹一致。
 */
function reorderLike(original: unknown, normalized: unknown): unknown {
  if (Array.isArray(normalized)) {
    if (!Array.isArray(original)) return normalized
    return normalized.map((item, index) => reorderLike(original[index], item))
  }
  if (isRecord(normalized) && isRecord(original)) {
    const result: Record<string, unknown> = {}
    for (const key of Object.keys(original)) {
      if (Object.prototype.hasOwnProperty.call(normalized, key)) result[key] = reorderLike(original[key], normalized[key])
    }
    for (const key of Object.keys(normalized)) {
      if (!Object.prototype.hasOwnProperty.call(result, key)) result[key] = normalized[key]
    }
    return result
  }
  return normalized
}

function readRequiredString(
  ctx: ValidationContext,
  obj: Record<string, unknown>,
  key: string,
  basePath: string,
  label: string,
  options: { allowEmpty?: boolean } = {},
): string {
  const path = joinPath(basePath, key)
  if (!hasOwn(obj, key)) {
    ctx.add(path, 'field.missing', `缺少必填字段 ${label}`)
    return ''
  }
  const value = obj[key]
  if (typeof value !== 'string') {
    ctx.add(path, 'field.type', `${label} 必须是字符串`)
    return ''
  }
  if (!options.allowEmpty && value.trim().length === 0) {
    ctx.add(path, 'field.invalid', `${label} 不能为空`)
    return ''
  }
  return value
}

function readOptionalString(
  ctx: ValidationContext,
  obj: Record<string, unknown>,
  key: string,
  basePath: string,
  label: string,
  options: { allowEmpty?: boolean } = {},
): string | undefined {
  if (!hasOwn(obj, key)) return undefined
  const path = joinPath(basePath, key)
  const value = obj[key]
  if (typeof value !== 'string') {
    ctx.add(path, 'field.type', `${label} 必须是字符串`)
    return undefined
  }
  if (!options.allowEmpty && value.trim().length === 0) {
    ctx.add(path, 'field.invalid', `${label} 不能为空`)
    return undefined
  }
  return value
}

function readNullableString(
  ctx: ValidationContext,
  obj: Record<string, unknown>,
  key: string,
  basePath: string,
  label: string,
  options: { required?: boolean; allowEmpty?: boolean } = {},
): string | null {
  const required = options.required ?? true
  const path = joinPath(basePath, key)
  if (!hasOwn(obj, key)) {
    if (required) ctx.add(path, 'field.missing', `缺少必填字段 ${label}（可为 null）`)
    return null
  }
  const value = obj[key]
  if (value === null) return null
  if (typeof value !== 'string') {
    ctx.add(path, 'field.type', `${label} 必须是字符串或 null`)
    return null
  }
  if (!options.allowEmpty && value.trim().length === 0) {
    ctx.add(path, 'field.invalid', `${label} 不能为空字符串`)
    return null
  }
  return value
}

function readRequiredBoolean(ctx: ValidationContext, obj: Record<string, unknown>, key: string, basePath: string, label: string): boolean {
  const path = joinPath(basePath, key)
  if (!hasOwn(obj, key)) {
    ctx.add(path, 'field.missing', `缺少必填字段 ${label}`)
    return false
  }
  const value = obj[key]
  if (typeof value !== 'boolean') {
    ctx.add(path, 'field.type', `${label} 必须是布尔值`)
    return false
  }
  return value
}

function readEnumField<T extends string>(
  ctx: ValidationContext,
  obj: Record<string, unknown>,
  key: string,
  basePath: string,
  allowed: readonly T[],
  label: string,
  code = 'enum.invalid',
): T | null {
  const path = joinPath(basePath, key)
  if (!hasOwn(obj, key)) {
    ctx.add(path, 'field.missing', `缺少必填字段 ${label}`)
    return null
  }
  const value = obj[key]
  if (typeof value !== 'string' || !(allowed as readonly string[]).includes(value)) {
    ctx.add(path, code, `${label} 非法：${String(value)}（允许值：${allowed.join(' / ')}）`)
    return null
  }
  return value as T
}

function readNumberValue(ctx: ValidationContext, value: unknown, path: string, label: string): number | null {
  if (typeof value !== 'number') {
    ctx.add(path, 'field.type', `${label} 必须是数字`)
    return null
  }
  if (!Number.isFinite(value)) {
    ctx.add(path, 'number.not-finite', `${label} 必须是有限数（实际 ${String(value)}）`)
    return null
  }
  return value
}

function readRequiredNumber(ctx: ValidationContext, obj: Record<string, unknown>, key: string, basePath: string, label: string): number | null {
  const path = joinPath(basePath, key)
  if (!hasOwn(obj, key)) {
    ctx.add(path, 'field.missing', `缺少必填字段 ${label}`)
    return null
  }
  return readNumberValue(ctx, obj[key], path, label)
}

function readNullableNumber(
  ctx: ValidationContext,
  obj: Record<string, unknown>,
  key: string,
  basePath: string,
  label: string,
  options: { required?: boolean } = {},
): number | null {
  const path = joinPath(basePath, key)
  if (!hasOwn(obj, key)) {
    if (options.required ?? true) ctx.add(path, 'field.missing', `缺少必填字段 ${label}（可为 null）`)
    return null
  }
  if (obj[key] === null) return null
  return readNumberValue(ctx, obj[key], path, label)
}

function checkRange(
  ctx: ValidationContext,
  value: number | null,
  path: string,
  label: string,
  min: number,
  max: number,
  options: { minExclusive?: boolean } = {},
): void {
  if (value === null) return
  const belowMin = options.minExclusive ? value <= min : value < min
  if (belowMin || value > max) {
    const left = options.minExclusive ? '(' : '['
    ctx.add(path, 'number.out-of-range', `${label} 超出范围 ${left}${min}, ${max}]（实际 ${value}）`)
  }
}

function checkInteger(ctx: ValidationContext, value: number | null, path: string, label: string, min: number, max = Number.MAX_SAFE_INTEGER): void {
  if (value === null) return
  if (!Number.isInteger(value)) {
    ctx.add(path, 'number.not-integer', `${label} 必须是整数（实际 ${value}）`)
    return
  }
  checkRange(ctx, value, path, label, min, max)
}

/** 读取有限数字数组；维度不符在整条路径上报 `vector.dimension`，非法元素在具体下标上报。 */
function readFiniteNumberArray(
  ctx: ValidationContext,
  value: unknown,
  path: string,
  label: string,
  expectedLength?: number,
): number[] {
  if (!Array.isArray(value)) {
    ctx.add(path, 'field.type', `${label} 必须是数字数组`)
    return []
  }
  if (expectedLength !== undefined && value.length !== expectedLength) {
    ctx.add(path, 'vector.dimension', `${label} 必须是 ${expectedLength} 维数字数组（实际 ${value.length} 维）`)
  }
  const result: number[] = []
  for (let index = 0; index < value.length; index += 1) {
    const item: unknown = value[index]
    const itemPath = indexPath(path, index)
    if (typeof item !== 'number') {
      ctx.add(itemPath, 'field.type', `${label}[${index}] 必须是数字`)
      result.push(0)
      continue
    }
    if (!Number.isFinite(item)) {
      ctx.add(itemPath, 'number.not-finite', `${label}[${index}] 必须是有限数（实际 ${String(item)}）`)
      result.push(0)
      continue
    }
    result.push(item)
  }
  return result
}

function toVec3(values: readonly number[]): Vec3 {
  return [values[0] ?? 0, values[1] ?? 0, values[2] ?? 0] as Vec3
}

function toQuat(values: readonly number[]): Quat {
  return [values[0] ?? 0, values[1] ?? 0, values[2] ?? 0, values[3] ?? 1] as Quat
}

function checkQuaternionNonZero(ctx: ValidationContext, values: readonly number[], path: string, label: string): void {
  if (values.length !== 4 || !values.every((value) => Number.isFinite(value))) return
  if (values.every((value) => Math.abs(value) < 1e-12)) {
    ctx.add(path, 'vector.quaternion-zero', `${label} 不能为零四元数（必须是 4 维非零）`)
  }
}

function readPose(ctx: ValidationContext, value: unknown, path: string, label: string): Pose {
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', `${label} 必须是 { position: [x,y,z], quaternion: [x,y,z,w] } 对象`)
    return { position: [0, 0, 0], quaternion: [0, 0, 0, 1] }
  }
  const positionPath = `${path}.position`
  const quaternionPath = `${path}.quaternion`
  let position: number[] = []
  if (!hasOwn(value, 'position')) ctx.add(positionPath, 'field.missing', `${label}.position 缺失`)
  else position = readFiniteNumberArray(ctx, value.position, positionPath, `${label}.position`, 3)
  let quaternion: number[] = []
  if (!hasOwn(value, 'quaternion')) ctx.add(quaternionPath, 'field.missing', `${label}.quaternion 缺失`)
  else quaternion = readFiniteNumberArray(ctx, value.quaternion, quaternionPath, `${label}.quaternion`, 4)
  checkQuaternionNonZero(ctx, quaternion, quaternionPath, `${label}.quaternion`)
  return { position: toVec3(position), quaternion: toQuat(quaternion) }
}

function readRequiredQuat(ctx: ValidationContext, obj: Record<string, unknown>, key: string, basePath: string, label: string): Quat {
  const path = joinPath(basePath, key)
  if (!hasOwn(obj, key)) {
    ctx.add(path, 'field.missing', `缺少必填字段 ${label}`)
    return [0, 0, 0, 1]
  }
  const values = readFiniteNumberArray(ctx, obj[key], path, label, 4)
  checkQuaternionNonZero(ctx, values, path, label)
  return toQuat(values)
}

function readOptionalQuat(ctx: ValidationContext, obj: Record<string, unknown>, key: string, basePath: string, label: string): Quat | undefined {
  if (!hasOwn(obj, key)) return undefined
  const path = joinPath(basePath, key)
  const values = readFiniteNumberArray(ctx, obj[key], path, label, 4)
  checkQuaternionNonZero(ctx, values, path, label)
  return toQuat(values)
}

/* -------------------------------------------------------------------------- */
/* 场景快照校验                                                                */
/* -------------------------------------------------------------------------- */

function emptySupport(): WorkpieceSupport {
  return { kind: 'none', objectId: null, normal: null, topY: null, contactAreaM2: null, contactFace: null }
}

function readSupport(ctx: ValidationContext, value: unknown, path: string, label: string, allowNull = true): WorkpieceSupport | null {
  if (value === null) {
    if (!allowNull) ctx.add(path, 'field.type', `${label} 必须是对象（不能为 null）`)
    return null
  }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', `${label} 必须是对象或 null`)
    return null
  }
  const kind = readEnumField(ctx, value, 'kind', path, WORKPIECE_SUPPORT_KINDS, `${label}.kind`) ?? 'none'
  const objectId = readNullableString(ctx, value, 'objectId', path, `${label}.objectId`, { allowEmpty: true })
  const normalPath = `${path}.normal`
  let normal: Vec3 | null = null
  if (!hasOwn(value, 'normal')) ctx.add(normalPath, 'field.missing', `${label}.normal 缺失（可为 null）`)
  else if (value.normal !== null) normal = toVec3(readFiniteNumberArray(ctx, value.normal, normalPath, `${label}.normal`, 3))
  const topY = readNullableNumber(ctx, value, 'topY', path, `${label}.topY`)
  const contactAreaM2 = readNullableNumber(ctx, value, 'contactAreaM2', path, `${label}.contactAreaM2`)
  if (contactAreaM2 !== null) checkRange(ctx, contactAreaM2, `${path}.contactAreaM2`, `${label}.contactAreaM2`, 0, Number.MAX_SAFE_INTEGER)
  const contactFace = readNullableString(ctx, value, 'contactFace', path, `${label}.contactFace`, { allowEmpty: true })
  return { kind, objectId, normal, topY, contactAreaM2, contactFace }
}

function validateWorkpieceStateSnapshot(ctx: ValidationContext, value: unknown, path: string): WorkpieceStateSnapshot {
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '工件状态快照必须是对象')
    return { motion: 'resting', support: null, posture: 'unknown', position: [0, 0, 0], quaternion: [0, 0, 0, 1] }
  }
  const motion = readEnumField(ctx, value, 'motion', path, WORKPIECE_MOTION_STATES, '快照 motion') ?? 'resting'
  const supportPath = `${path}.support`
  let support: WorkpieceSupport | null = null
  if (!hasOwn(value, 'support')) ctx.add(supportPath, 'field.missing', '快照 support 缺失（可为 null）')
  else if (value.support !== null) support = readSupport(ctx, value.support, supportPath, '快照 support')
  const posture = readEnumField(ctx, value, 'posture', path, WORKPIECE_POSTURES, '快照 posture') ?? 'unknown'
  const positionPath = `${path}.position`
  let position: Vec3 = [0, 0, 0]
  if (!hasOwn(value, 'position')) ctx.add(positionPath, 'field.missing', '快照 position 缺失')
  else position = toVec3(readFiniteNumberArray(ctx, value.position, positionPath, '快照 position', 3))
  const quaternionPath = `${path}.quaternion`
  let quaternion: Quat = [0, 0, 0, 1]
  if (!hasOwn(value, 'quaternion')) ctx.add(quaternionPath, 'field.missing', '快照 quaternion 缺失')
  else {
    const raw = readFiniteNumberArray(ctx, value.quaternion, quaternionPath, '快照 quaternion', 4)
    checkQuaternionNonZero(ctx, raw, quaternionPath, '快照 quaternion')
    quaternion = toQuat(raw)
  }
  return { motion, support, posture, position, quaternion }
}

function validateFallHistoryEvent(ctx: ValidationContext, value: unknown, path: string): FallHistoryEvent {
  const fallback: FallHistoryEvent = { id: '', kind: 'landed', time: 0, objectId: '', before: null, after: null, reason: null }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '跌落 / 支撑历史事件必须是对象')
    return fallback
  }
  const id = readRequiredString(ctx, value, 'id', path, '历史事件 id')
  const kind = readEnumField(ctx, value, 'kind', path, FALL_HISTORY_KINDS, '历史事件 kind') ?? 'landed'
  const time = readRequiredNumber(ctx, value, 'time', path, '历史事件 time')
  checkRange(ctx, time, `${path}.time`, '历史事件 time', 0, Number.MAX_SAFE_INTEGER)
  const objectId = readRequiredString(ctx, value, 'objectId', path, '历史事件 objectId')
  const beforePath = `${path}.before`
  let before: WorkpieceStateSnapshot | null = null
  if (!hasOwn(value, 'before')) ctx.add(beforePath, 'field.missing', '历史事件 before 缺失（可为 null）')
  else if (value.before !== null) before = validateWorkpieceStateSnapshot(ctx, value.before, beforePath)
  const afterPath = `${path}.after`
  let after: WorkpieceStateSnapshot | null = null
  if (!hasOwn(value, 'after')) ctx.add(afterPath, 'field.missing', '历史事件 after 缺失（可为 null）')
  else if (value.after !== null) after = validateWorkpieceStateSnapshot(ctx, value.after, afterPath)
  const reason = readNullableString(ctx, value, 'reason', path, '历史事件 reason', { allowEmpty: true })
  return { id, kind, time: time ?? 0, objectId, before, after, reason }
}

function validateWorkpieceRuntimeState(ctx: ValidationContext, value: unknown, path: string): WorkpieceRuntimeState {
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '工件运行状态必须是对象')
    return createWorkpieceRuntimeState()
  }
  const motion = readEnumField(ctx, value, 'motion', path, WORKPIECE_MOTION_STATES, '运行状态 motion') ?? 'resting'
  const supportPath = `${path}.support`
  let support = emptySupport()
  if (!hasOwn(value, 'support')) ctx.add(supportPath, 'field.missing', '运行状态 support 缺失')
  else support = readSupport(ctx, value.support, supportPath, '运行状态 support', false) ?? emptySupport()
  const posture = readEnumField(ctx, value, 'posture', path, WORKPIECE_POSTURES, '运行状态 posture') ?? 'unknown'
  const stableSeconds = readRequiredNumber(ctx, value, 'stableSeconds', path, '运行状态 stableSeconds')
  checkRange(ctx, stableSeconds, `${path}.stableSeconds`, '运行状态 stableSeconds', 0, Number.MAX_SAFE_INTEGER)
  const assessmentPath = `${path}.assessment`
  let assessment: WorkpieceRuntimeState['assessment'] = { status: 'not-evaluated', reason: '', evaluatedAtRevision: null }
  const assessmentRaw = value.assessment
  if (!hasOwn(value, 'assessment')) ctx.add(assessmentPath, 'field.missing', '运行状态 assessment 缺失')
  else if (!isRecord(assessmentRaw)) ctx.add(assessmentPath, 'field.type', '运行状态 assessment 必须是对象')
  else {
    const status = readEnumField(ctx, assessmentRaw, 'status', assessmentPath, GRASP_ASSESSMENT_STATUSES, 'assessment.status') ?? 'not-evaluated'
    const reason = readRequiredString(ctx, assessmentRaw, 'reason', assessmentPath, 'assessment.reason', { allowEmpty: true })
    const evaluatedAtRevision = readNullableNumber(ctx, assessmentRaw, 'evaluatedAtRevision', assessmentPath, 'assessment.evaluatedAtRevision')
    checkInteger(ctx, evaluatedAtRevision, `${assessmentPath}.evaluatedAtRevision`, 'assessment.evaluatedAtRevision', 0)
    assessment = { status, reason, evaluatedAtRevision }
  }
  const outOfBoundsPath = `${path}.outOfBounds`
  let outOfBounds: WorkpieceRuntimeState['outOfBounds'] = null
  const outOfBoundsRaw = value.outOfBounds
  if (!hasOwn(value, 'outOfBounds')) ctx.add(outOfBoundsPath, 'field.missing', '运行状态 outOfBounds 缺失（可为 null）')
  else if (outOfBoundsRaw !== null) {
    if (!isRecord(outOfBoundsRaw)) ctx.add(outOfBoundsPath, 'field.type', '运行状态 outOfBounds 必须是对象或 null')
    else {
      const reason = readRequiredString(ctx, outOfBoundsRaw, 'reason', outOfBoundsPath, 'outOfBounds.reason', { allowEmpty: true })
      const time = readRequiredNumber(ctx, outOfBoundsRaw, 'time', outOfBoundsPath, 'outOfBounds.time')
      checkRange(ctx, time, `${outOfBoundsPath}.time`, 'outOfBounds.time', 0, Number.MAX_SAFE_INTEGER)
      const positionPath = `${outOfBoundsPath}.position`
      let position: Vec3 = [0, 0, 0]
      if (!hasOwn(outOfBoundsRaw, 'position')) ctx.add(positionPath, 'field.missing', 'outOfBounds.position 缺失')
      else position = toVec3(readFiniteNumberArray(ctx, outOfBoundsRaw.position, positionPath, 'outOfBounds.position', 3))
      outOfBounds = { reason, time: time ?? 0, position }
    }
  }
  const historyPath = `${path}.history`
  let history: FallHistoryEvent[] = []
  if (!hasOwn(value, 'history')) ctx.add(historyPath, 'field.missing', '运行状态 history 缺失（可为 []）')
  else if (!Array.isArray(value.history)) ctx.add(historyPath, 'field.type', '运行状态 history 必须是数组')
  else history = value.history.map((item, index) => validateFallHistoryEvent(ctx, item, indexPath(historyPath, index)))
  const lastLinearSpeed = readRequiredNumber(ctx, value, 'lastLinearSpeed', path, '运行状态 lastLinearSpeed')
  checkRange(ctx, lastLinearSpeed, `${path}.lastLinearSpeed`, '运行状态 lastLinearSpeed', 0, Number.MAX_SAFE_INTEGER)
  const lastAngularSpeed = readRequiredNumber(ctx, value, 'lastAngularSpeed', path, '运行状态 lastAngularSpeed')
  checkRange(ctx, lastAngularSpeed, `${path}.lastAngularSpeed`, '运行状态 lastAngularSpeed', 0, Number.MAX_SAFE_INTEGER)
  return {
    motion,
    support,
    posture,
    stableSeconds: stableSeconds ?? 0,
    assessment,
    outOfBounds,
    history,
    lastLinearSpeed: lastLinearSpeed ?? 0,
    lastAngularSpeed: lastAngularSpeed ?? 0,
  }
}

function validateAsset(
  ctx: ValidationContext,
  value: unknown,
  path: string,
  expectedCategory: AssetCategory,
  seenAssetIds: Map<string, string>,
): AssetInstance {
  const fallback: AssetInstance = { id: '', code: '', kind: 'cube', category: expectedCategory, position: [0, 0, 0], quaternion: [0, 0, 0, 1] }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '资产必须是对象')
    return fallback
  }
  const id = readRequiredString(ctx, value, 'id', path, '资产 id')
  if (id) {
    const first = seenAssetIds.get(id)
    if (first) ctx.add(`${path}.id`, 'duplicate.asset-id', `资产 ID 重复：${id}（首次出现于 ${first}）`)
    else seenAssetIds.set(id, `${path}.id`)
  }
  const code = readRequiredString(ctx, value, 'code', path, '资产 code')
  const kindPath = `${path}.kind`
  let kind: AssetKind = 'cube'
  let kindKnown = false
  if (!hasOwn(value, 'kind')) ctx.add(kindPath, 'field.missing', '资产 kind 缺失')
  else if (typeof value.kind !== 'string') ctx.add(kindPath, 'field.type', '资产 kind 必须是字符串')
  else if (!ASSET_KIND_SET.has(value.kind)) ctx.add(kindPath, 'enum.invalid', `未知资产类型：${value.kind}`)
  else {
    kind = value.kind as AssetKind
    kindKnown = true
  }
  const categoryPath = `${path}.category`
  let category: AssetCategory = expectedCategory
  if (!hasOwn(value, 'category')) ctx.add(categoryPath, 'field.missing', '资产 category 缺失')
  else if (typeof value.category !== 'string' || !(ASSET_CATEGORIES as readonly string[]).includes(value.category)) {
    ctx.add(categoryPath, 'enum.invalid', `资产 category 只能是 workpiece / obstacle（实际 ${String(value.category)}）`)
  } else {
    category = value.category as AssetCategory
    if (category !== expectedCategory) {
      ctx.add(categoryPath, 'field.invalid', `${expectedCategory === 'workpiece' ? 'workpieces' : 'obstacles'} 中资产的 category 必须为 ${expectedCategory}`)
    }
    if (kindKnown) {
      const catalogCategory = ASSET_CATEGORY_BY_KIND.get(kind)
      if (catalogCategory && catalogCategory !== category) {
        ctx.add(categoryPath, 'field.invalid', `资产 kind ${kind} 属于 ${catalogCategory}，与 category ${category} 不一致`)
      }
    }
  }
  const positionPath = `${path}.position`
  let position: Vec3 = [0, 0, 0]
  if (!hasOwn(value, 'position')) ctx.add(positionPath, 'field.missing', '资产 position 缺失')
  else position = toVec3(readFiniteNumberArray(ctx, value.position, positionPath, '资产 position', 3))
  const quaternionPath = `${path}.quaternion`
  let quaternion: Quat = [0, 0, 0, 1]
  if (!hasOwn(value, 'quaternion')) ctx.add(quaternionPath, 'field.missing', '资产 quaternion 缺失')
  else {
    const raw = readFiniteNumberArray(ctx, value.quaternion, quaternionPath, '资产 quaternion', 4)
    checkQuaternionNonZero(ctx, raw, quaternionPath, '资产 quaternion')
    quaternion = toQuat(raw)
  }
  return { id, code, kind, category, position, quaternion }
}

function validateWorkcellState(ctx: ValidationContext, value: unknown, path: string): WorkcellState {
  const fallback: WorkcellState = {
    workbenchWidth: MIN_WORKBENCH_WIDTH,
    conveyorOffset: [0, 0],
    conveyorYawDeg: 0,
    binOffset: [0, 0],
    conveyorLocked: false,
    binLocked: false,
    containerCount: 0,
    workpieces: [],
    obstacles: [],
    activeWorkpieceId: null,
    assetStates: {},
  }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '场景 state 必须是 WorkcellState 对象')
    return fallback
  }
  const width = readRequiredNumber(ctx, value, 'workbenchWidth', path, 'workbenchWidth')
  checkRange(ctx, width, `${path}.workbenchWidth`, 'workbenchWidth', MIN_WORKBENCH_WIDTH, MAX_WORKBENCH_WIDTH)

  const conveyorOffsetPath = `${path}.conveyorOffset`
  let conveyorOffset: [number, number] = [0, 0]
  if (!hasOwn(value, 'conveyorOffset')) ctx.add(conveyorOffsetPath, 'field.missing', 'conveyorOffset 缺失')
  else {
    const raw = readFiniteNumberArray(ctx, value.conveyorOffset, conveyorOffsetPath, 'conveyorOffset', 2)
    conveyorOffset = [raw[0] ?? 0, raw[1] ?? 0]
  }
  const yawPath = `${path}.conveyorYawDeg`
  const conveyorYawDeg = readRequiredNumber(ctx, value, 'conveyorYawDeg', path, 'conveyorYawDeg')
  if (conveyorYawDeg !== null && !(CONVEYOR_YAWS as readonly number[]).includes(conveyorYawDeg)) {
    ctx.add(yawPath, 'enum.invalid', `conveyorYawDeg 只能是 0 / 90 / 180 / 270（实际 ${conveyorYawDeg}）`)
  }
  const binOffsetPath = `${path}.binOffset`
  let binOffset: [number, number] = [0, 0]
  if (!hasOwn(value, 'binOffset')) ctx.add(binOffsetPath, 'field.missing', 'binOffset 缺失')
  else {
    const raw = readFiniteNumberArray(ctx, value.binOffset, binOffsetPath, 'binOffset', 2)
    binOffset = [raw[0] ?? 0, raw[1] ?? 0]
  }
  const conveyorLocked = readRequiredBoolean(ctx, value, 'conveyorLocked', path, 'conveyorLocked')
  const binLocked = readRequiredBoolean(ctx, value, 'binLocked', path, 'binLocked')
  const containerCount = readRequiredNumber(ctx, value, 'containerCount', path, 'containerCount')
  checkInteger(ctx, containerCount, `${path}.containerCount`, 'containerCount', 0)

  const seenAssetIds = new Map<string, string>()
  const workpiecesPath = `${path}.workpieces`
  let workpieces: AssetInstance[] = []
  if (!hasOwn(value, 'workpieces')) ctx.add(workpiecesPath, 'field.missing', 'workpieces 缺失')
  else if (!Array.isArray(value.workpieces)) ctx.add(workpiecesPath, 'field.type', 'workpieces 必须是数组')
  else {
    workpieces = value.workpieces.map((item, index) => validateAsset(ctx, item, indexPath(workpiecesPath, index), 'workpiece', seenAssetIds))
  }
  const obstaclesPath = `${path}.obstacles`
  let obstacles: AssetInstance[] = []
  if (!hasOwn(value, 'obstacles')) ctx.add(obstaclesPath, 'field.missing', 'obstacles 缺失')
  else if (!Array.isArray(value.obstacles)) ctx.add(obstaclesPath, 'field.type', 'obstacles 必须是数组')
  else {
    obstacles = value.obstacles.map((item, index) => validateAsset(ctx, item, indexPath(obstaclesPath, index), 'obstacle', seenAssetIds))
  }

  const activeWorkpieceId = readNullableString(ctx, value, 'activeWorkpieceId', path, 'activeWorkpieceId', { allowEmpty: false })
  if (activeWorkpieceId !== null && !workpieces.some((item) => item.id === activeWorkpieceId)) {
    ctx.add(`${path}.activeWorkpieceId`, 'reference.missing', `activeWorkpieceId 指向不存在的工件：${activeWorkpieceId}`)
  }

  const assetStatesPath = `${path}.assetStates`
  const assetStates: Record<string, WorkpieceRuntimeState> = {}
  if (!hasOwn(value, 'assetStates')) ctx.add(assetStatesPath, 'field.missing', 'assetStates 缺失（可为 {}）')
  else if (!isRecord(value.assetStates)) ctx.add(assetStatesPath, 'field.type', 'assetStates 必须是资产 ID → 运行状态的对象')
  else {
    for (const [assetId, runtime] of Object.entries(value.assetStates)) {
      const runtimePath = joinPath(assetStatesPath, assetId)
      if (assetId.trim().length === 0) ctx.add(runtimePath, 'field.invalid', 'assetStates 的键不能为空')
      assetStates[assetId] = validateWorkpieceRuntimeState(ctx, runtime, runtimePath)
    }
  }

  return {
    workbenchWidth: width ?? MIN_WORKBENCH_WIDTH,
    conveyorOffset,
    conveyorYawDeg: conveyorYawDeg ?? 0,
    binOffset,
    conveyorLocked,
    binLocked,
    containerCount: containerCount ?? 0,
    workpieces,
    obstacles,
    activeWorkpieceId,
    assetStates,
  }
}

function validateScene(ctx: ValidationContext, value: unknown, path: string): ProjectSceneSnapshot {
  const fallback: ProjectSceneSnapshot = {
    robotId: '',
    state: {
      workbenchWidth: MIN_WORKBENCH_WIDTH,
      conveyorOffset: [0, 0],
      conveyorYawDeg: 0,
      binOffset: [0, 0],
      conveyorLocked: false,
      binLocked: false,
      containerCount: 0,
      workpieces: [],
      obstacles: [],
      activeWorkpieceId: null,
      assetStates: {},
    },
    target: { x: 0, y: 0, z: 0, yawDeg: 0 },
  }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', 'scene 必须是场景快照对象')
    return fallback
  }
  const robotId = readRequiredString(ctx, value, 'robotId', path, 'scene.robotId')
  if (robotId && !ROBOT_IDS.has(robotId)) {
    ctx.add(`${path}.robotId`, 'reference.missing', `scene.robotId 指向未知机器人模型：${robotId}`)
  }
  const state = hasOwn(value, 'state') ? validateWorkcellState(ctx, value.state, `${path}.state`) : missingSceneState(ctx, `${path}.state`)
  const targetPath = `${path}.target`
  let target: ProjectTaskTarget = { x: 0, y: 0, z: 0, yawDeg: 0 }
  if (!hasOwn(value, 'target')) ctx.add(targetPath, 'field.missing', 'scene.target 缺失')
  else if (!isRecord(value.target)) ctx.add(targetPath, 'field.type', 'scene.target 必须是任务目标对象')
  else {
    const raw = value.target
    const x = readRequiredNumber(ctx, raw, 'x', targetPath, 'target.x')
    const y = readRequiredNumber(ctx, raw, 'y', targetPath, 'target.y')
    const z = readRequiredNumber(ctx, raw, 'z', targetPath, 'target.z')
    const yawDeg = readRequiredNumber(ctx, raw, 'yawDeg', targetPath, 'target.yawDeg')
    target = { x: x ?? 0, y: y ?? 0, z: z ?? 0, yawDeg: yawDeg ?? 0 }
  }
  return { robotId, state, target }
}

function missingSceneState(ctx: ValidationContext, path: string): WorkcellState {
  ctx.add(path, 'field.missing', 'scene.state 缺失')
  return {
    workbenchWidth: MIN_WORKBENCH_WIDTH,
    conveyorOffset: [0, 0],
    conveyorYawDeg: 0,
    binOffset: [0, 0],
    conveyorLocked: false,
    binLocked: false,
    containerCount: 0,
    workpieces: [],
    obstacles: [],
    activeWorkpieceId: null,
    assetStates: {},
  }
}

/* -------------------------------------------------------------------------- */
/* 方案校验                                                                    */
/* -------------------------------------------------------------------------- */

function emptyPlan(): MotionPlan {
  return {
    format: MOTION_PLAN_FORMAT,
    id: '',
    name: '',
    description: '',
    source: 'unknown',
    robotId: '',
    initialJoints: [],
    sampleInterval: DEFAULT_SAMPLE_INTERVAL,
    commands: [],
  }
}

type SourceTeachRef = { path: string; teachPointId: string }

function validateCommand(
  ctx: ValidationContext,
  value: unknown,
  path: string,
  dof: number | null,
  commandIds: Set<string>,
  firstCommandPath: Map<string, string>,
  waypointIdsSeen: Map<string, string>,
  sourceTeachRefs: SourceTeachRef[],
): MotionPlanCommand | null {
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '指令必须是对象')
    return null
  }
  const id = readRequiredString(ctx, value, 'id', path, '指令 id')
  if (id) {
    const first = firstCommandPath.get(id)
    if (first) ctx.add(`${path}.id`, 'duplicate.command-id', `指令 ID 重复：${id}（首次出现于 ${first}）`)
    else {
      firstCommandPath.set(id, `${path}.id`)
      commandIds.add(id)
    }
  }
  const label = readOptionalString(ctx, value, 'label', path, '指令 label', { allowEmpty: true })
  const phase = readEnumField(ctx, value, 'phase', path, MOTION_PHASES, 'phase') ?? 'approach'
  let duration: number | undefined
  if (hasOwn(value, 'duration')) {
    const value_ = readNumberValue(ctx, value.duration, `${path}.duration`, 'duration')
    if (value_ !== null) {
      checkRange(ctx, value_, `${path}.duration`, 'duration', PROJECT_PACKAGE_LIMITS.minDurationS, PROJECT_PACKAGE_LIMITS.maxDurationS, {
        minExclusive: true,
      })
      duration = value_
    }
  }
  const kindPath = `${path}.kind`
  if (!hasOwn(value, 'kind')) {
    ctx.add(kindPath, 'field.missing', '缺少必填字段 kind')
    return null
  }
  const kind = value.kind
  if (kind !== 'MoveJ' && kind !== 'MoveL' && kind !== 'Gripper') {
    ctx.add(kindPath, 'command.kind.unsupported', `不支持的指令类型：${String(kind)}（仅支持 MoveJ / MoveL / Gripper）`)
    return null
  }
  const base = {
    id,
    ...(label !== undefined ? { label } : {}),
    phase,
    ...(duration !== undefined ? { duration } : {}),
  }
  if (kind === 'MoveJ') {
    const targetPath = `${path}.targetJoints`
    let targetJoints: number[] = []
    if (!hasOwn(value, 'targetJoints')) ctx.add(targetPath, 'field.missing', 'MoveJ 缺少 targetJoints')
    else targetJoints = readFiniteNumberArray(ctx, value.targetJoints, targetPath, 'targetJoints', dof ?? undefined)
    let waypoints: number[][] | undefined
    if (hasOwn(value, 'waypoints')) {
      const waypointsPath = `${path}.waypoints`
      if (!Array.isArray(value.waypoints)) {
        ctx.add(waypointsPath, 'field.type', 'waypoints 必须是关节角数组的数组')
        waypoints = []
      } else {
        waypoints = value.waypoints.map((row, index) =>
          readFiniteNumberArray(ctx, row, indexPath(waypointsPath, index), `waypoints[${index}]`, dof ?? undefined),
        )
      }
    }
    let waypointIds: string[] | undefined
    if (hasOwn(value, 'waypointIds')) {
      const idsPath = `${path}.waypointIds`
      if (!Array.isArray(value.waypointIds)) {
        ctx.add(idsPath, 'field.type', 'waypointIds 必须是字符串数组')
        waypointIds = []
      } else {
        const ids: string[] = []
        value.waypointIds.forEach((raw, index) => {
          const itemPath = indexPath(idsPath, index)
          if (typeof raw !== 'string' || raw.trim().length === 0) {
            ctx.add(itemPath, typeof raw === 'string' ? 'field.invalid' : 'field.type', 'waypointIds 必须是稳定非空字符串')
            ids.push('')
            return
          }
          const first = waypointIdsSeen.get(raw)
          if (first) ctx.add(itemPath, 'duplicate.waypoint-id', `路点 ID 重复：${raw}（首次出现于 ${first}）`)
          else waypointIdsSeen.set(raw, itemPath)
          ids.push(raw)
        })
        waypointIds = ids
      }
      const expected = waypoints?.length ?? 0
      if (waypointIds !== undefined && waypointIds.length !== expected) {
        ctx.add(idsPath, 'vector.dimension', `waypointIds 必须与 waypoints 一一对应（waypoints ${expected} 个，waypointIds ${waypointIds.length} 个）`)
      }
    }
    return {
      ...base,
      kind: 'MoveJ',
      targetJoints,
      ...(waypoints !== undefined ? { waypoints } : {}),
      ...(waypointIds !== undefined ? { waypointIds } : {}),
    }
  }
  if (kind === 'MoveL') {
    const posePath = `${path}.targetPose`
    let targetPose: Pose = { position: [0, 0, 0], quaternion: [0, 0, 0, 1] }
    if (!hasOwn(value, 'targetPose')) ctx.add(posePath, 'field.missing', 'MoveL 缺少 targetPose')
    else targetPose = readPose(ctx, value.targetPose, posePath, 'targetPose')
    let targetJoints: number[] | undefined
    if (hasOwn(value, 'targetJoints')) {
      targetJoints = readFiniteNumberArray(ctx, value.targetJoints, `${path}.targetJoints`, 'targetJoints', dof ?? undefined)
    }
    const sourceTeachPointId = readOptionalString(ctx, value, 'sourceTeachPointId', path, 'sourceTeachPointId')
    if (sourceTeachPointId !== undefined) {
      sourceTeachRefs.push({ path: `${path}.sourceTeachPointId`, teachPointId: sourceTeachPointId })
    }
    return {
      ...base,
      kind: 'MoveL',
      targetPose,
      ...(targetJoints !== undefined ? { targetJoints } : {}),
      ...(sourceTeachPointId !== undefined ? { sourceTeachPointId } : {}),
    }
  }
  const targetAperture = readRequiredNumber(ctx, value, 'targetAperture', path, 'targetAperture')
  checkRange(ctx, targetAperture, `${path}.targetAperture`, 'targetAperture', 0, 1)
  const endWorkpieceState = readEnumField(ctx, value, 'endWorkpieceState', path, WORKPIECE_STATES, 'endWorkpieceState') ?? 'bin'
  return { ...base, kind: 'Gripper', targetAperture: targetAperture ?? 0, endWorkpieceState }
}

function readRawInput(ctx: ValidationContext, value: unknown, path: string): TeachPoint['rawInput'] {
  const result: Record<string, string | number | boolean | null> = {}
  if (!hasOwn(value as Record<string, unknown>, 'rawInput')) {
    ctx.add(path, 'field.missing', '缺少必填字段 rawInput')
    return result
  }
  const raw = (value as Record<string, unknown>).rawInput
  if (!isRecord(raw)) {
    ctx.add(path, 'field.type', 'rawInput 必须是普通对象')
    return result
  }
  for (const [key, item] of Object.entries(raw)) {
    const itemPath = joinPath(path, key)
    if (item === null || typeof item === 'string' || typeof item === 'boolean') {
      result[key] = item
      continue
    }
    if (typeof item === 'number') {
      if (Number.isFinite(item)) result[key] = item
      else ctx.add(itemPath, 'number.not-finite', `rawInput.${key} 必须是有限数（实际 ${String(item)}）`)
      continue
    }
    ctx.add(itemPath, 'field.type', `rawInput.${key} 只能是 string / number / boolean / null（不可嵌套对象、数组或函数）`)
  }
  return result
}

function validateTeachPoint(
  ctx: ValidationContext,
  value: unknown,
  path: string,
  dof: number | null,
  commandIds: ReadonlySet<string>,
  seenIds: Map<string, string>,
): TeachPoint {
  const fallback: TeachPoint = {
    id: '',
    name: '',
    source: 'jog',
    phase: 'approach',
    frame: 'joint',
    commandId: null,
    motion: 'MoveJ',
    joints: [],
    pose: null,
    solutionJoints: null,
    rawInput: {},
    visible: true,
  }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '示教点必须是对象')
    return fallback
  }
  const id = readRequiredString(ctx, value, 'id', path, '示教点 id')
  if (id) {
    const first = seenIds.get(id)
    if (first) ctx.add(`${path}.id`, 'duplicate.teach-point-id', `示教点 ID 重复：${id}（首次出现于 ${first}）`)
    else seenIds.set(id, `${path}.id`)
  }
  const name = readRequiredString(ctx, value, 'name', path, '示教点 name', { allowEmpty: true })
  const source = readEnumField(ctx, value, 'source', path, TEACH_POINT_SOURCES, '示教点 source', 'teach-point.source.invalid') ?? 'jog'
  const phase = readEnumField(ctx, value, 'phase', path, MOTION_PHASES, '示教点 phase', 'teach-point.phase.invalid') ?? 'approach'
  const frame = readEnumField(ctx, value, 'frame', path, TEACH_POINT_FRAMES, '示教点 frame', 'teach-point.frame.invalid') ?? 'joint'
  const motion = readEnumField(ctx, value, 'motion', path, TEACH_POINT_MOTIONS, '示教点 motion', 'teach-point.motion.invalid') ?? 'MoveJ'

  const commandIdPath = `${path}.commandId`
  let commandId: string | null = null
  if (!hasOwn(value, 'commandId')) ctx.add(commandIdPath, 'field.missing', '缺少必填字段 commandId（可为 null）')
  else if (value.commandId === null) commandId = null
  else if (typeof value.commandId !== 'string' || value.commandId.trim().length === 0) {
    ctx.add(commandIdPath, typeof value.commandId === 'string' ? 'field.invalid' : 'field.type', 'commandId 必须是非空字符串或 null')
  } else {
    commandId = value.commandId
    if (!commandIds.has(commandId)) ctx.add(commandIdPath, 'reference.missing', `示教点 commandId 指向不存在的指令：${commandId}`)
  }

  const jointsPath = `${path}.joints`
  let joints: number[] | null = null
  if (!hasOwn(value, 'joints')) ctx.add(jointsPath, 'field.missing', '缺少必填字段 joints（可为 null）')
  else if (value.joints !== null) joints = readFiniteNumberArray(ctx, value.joints, jointsPath, '示教点 joints', dof ?? undefined)

  const posePath = `${path}.pose`
  let pose: Pose | null = null
  if (!hasOwn(value, 'pose')) ctx.add(posePath, 'field.missing', '缺少必填字段 pose（可为 null）')
  else if (value.pose !== null) pose = readPose(ctx, value.pose, posePath, '示教点 pose')

  const solutionPath = `${path}.solutionJoints`
  let solutionJoints: number[] | null = null
  if (!hasOwn(value, 'solutionJoints')) ctx.add(solutionPath, 'field.missing', '缺少必填字段 solutionJoints（可为 null）')
  else if (value.solutionJoints !== null) {
    solutionJoints = readFiniteNumberArray(ctx, value.solutionJoints, solutionPath, '示教点 solutionJoints', dof ?? undefined)
  }
  const rawInput = readRawInput(ctx, value, `${path}.rawInput`)
  const visible = readRequiredBoolean(ctx, value, 'visible', path, 'visible')

  // source / frame / motion 的一致性：不猜测缺失夹持来源；旧 ID 只要稳定非空即可（不强制 tp-### 形式）。
  if (frame === 'joint' && joints === null) ctx.add(jointsPath, 'teach-point.consistent', 'frame=joint 的示教点必须提供 joints')
  if (frame === 'base' && pose === null) ctx.add(posePath, 'teach-point.consistent', 'frame=base 的示教点必须提供 pose')
  if (motion === 'MoveJ' && joints === null) ctx.add(jointsPath, 'teach-point.consistent', 'motion=MoveJ 的示教点必须提供 joints')
  if (motion === 'MoveL' && pose === null) ctx.add(posePath, 'teach-point.consistent', 'motion=MoveL 的示教点必须提供 pose')
  if (source === 'jog') {
    if (frame !== 'joint') ctx.add(`${path}.frame`, 'teach-point.consistent', 'source=jog 的示教点 frame 必须为 joint')
    if (motion !== 'MoveJ') ctx.add(`${path}.motion`, 'teach-point.consistent', 'source=jog 的示教点 motion 必须为 MoveJ')
  }
  if (source === 'pose') {
    if (frame !== 'base') ctx.add(`${path}.frame`, 'teach-point.consistent', 'source=pose 的示教点 frame 必须为 base')
    if (motion !== 'MoveL') ctx.add(`${path}.motion`, 'teach-point.consistent', 'source=pose 的示教点 motion 必须为 MoveL')
  }
  if (source === 'pause-frame' && frame !== 'joint') {
    ctx.add(`${path}.frame`, 'teach-point.consistent', 'source=pause-frame 的示教点 frame 必须为 joint')
  }

  return { id, name, source, phase, frame, commandId, motion, joints, pose, solutionJoints, rawInput, visible }
}

function validatePlan(ctx: ValidationContext, value: unknown, path: string, dofByRobot: ReadonlyMap<string, number>): MotionPlan {
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '运动方案必须是对象')
    return emptyPlan()
  }
  const formatPath = `${path}.format`
  if (!hasOwn(value, 'format')) ctx.add(formatPath, 'field.missing', '缺少必填字段 format')
  else if (value.format !== MOTION_PLAN_FORMAT) {
    ctx.add(formatPath, 'plan.format.unsupported', `方案格式版本必须为 ${MOTION_PLAN_FORMAT}（实际 ${String(value.format)}）`)
  }
  const id = readRequiredString(ctx, value, 'id', path, '方案 id')
  const name = readRequiredString(ctx, value, 'name', path, '方案 name', { allowEmpty: true })
  const description = readRequiredString(ctx, value, 'description', path, '方案 description', { allowEmpty: true })
  const source = readEnumField(ctx, value, 'source', path, PLAN_SOURCES, '方案 source') ?? 'unknown'
  const robotId = readRequiredString(ctx, value, 'robotId', path, '方案 robotId')
  const dof = dofByRobot.get(robotId) ?? null
  if (robotId && dof === null) ctx.add(`${path}.robotId`, 'reference.missing', `方案的 robotId 指向未知机器人模型：${robotId}`)
  const cellId = readOptionalString(ctx, value, 'cellId', path, 'cellId')

  const initialPath = `${path}.initialJoints`
  let initialJoints: number[] = []
  if (!hasOwn(value, 'initialJoints')) ctx.add(initialPath, 'field.missing', '缺少必填字段 initialJoints')
  else initialJoints = readFiniteNumberArray(ctx, value.initialJoints, initialPath, 'initialJoints', dof ?? undefined)

  let homeJoints: number[] | undefined
  if (hasOwn(value, 'homeJoints')) {
    homeJoints = readFiniteNumberArray(ctx, value.homeJoints, `${path}.homeJoints`, 'homeJoints', dof ?? undefined)
  }

  const sampleInterval = readRequiredNumber(ctx, value, 'sampleInterval', path, 'sampleInterval')
  checkRange(ctx, sampleInterval, `${path}.sampleInterval`, 'sampleInterval', PROJECT_PACKAGE_LIMITS.minSampleIntervalS, PROJECT_PACKAGE_LIMITS.maxSampleIntervalS, {
    minExclusive: true,
  })

  const commandsPath = `${path}.commands`
  const commands: MotionPlanCommand[] = []
  const commandIds = new Set<string>()
  const firstCommandPath = new Map<string, string>()
  const waypointIdsSeen = new Map<string, string>()
  const sourceTeachRefs: SourceTeachRef[] = []
  if (!hasOwn(value, 'commands')) ctx.add(commandsPath, 'field.missing', '缺少必填字段 commands')
  else if (!Array.isArray(value.commands)) ctx.add(commandsPath, 'field.type', 'commands 必须是数组')
  else {
    value.commands.forEach((item, index) => {
      const command = validateCommand(
        ctx,
        item,
        indexPath(commandsPath, index),
        dof,
        commandIds,
        firstCommandPath,
        waypointIdsSeen,
        sourceTeachRefs,
      )
      if (command) commands.push(command)
    })
  }

  const workpieceId = readOptionalString(ctx, value, 'workpieceId', path, 'workpieceId')
  const pickToolQuaternion = readOptionalQuat(ctx, value, 'pickToolQuaternion', path, 'pickToolQuaternion')
  const pickObjectQuaternion = readOptionalQuat(ctx, value, 'pickObjectQuaternion', path, 'pickObjectQuaternion')

  const teachPointsPath = `${path}.teachPoints`
  let teachPoints: TeachPoint[] | undefined
  const teachPointIds = new Set<string>()
  const seenTeachPointIds = new Map<string, string>()
  if (hasOwn(value, 'teachPoints')) {
    if (!Array.isArray(value.teachPoints)) {
      ctx.add(teachPointsPath, 'field.type', 'teachPoints 必须是数组')
      teachPoints = []
    } else {
      teachPoints = value.teachPoints.map((item, index) =>
        validateTeachPoint(ctx, item, indexPath(teachPointsPath, index), dof, commandIds, seenTeachPointIds),
      )
    }
    for (const point of teachPoints) if (point.id) teachPointIds.add(point.id)
    for (const ref of sourceTeachRefs) {
      if (!teachPointIds.has(ref.teachPointId)) {
        ctx.add(ref.path, 'reference.missing', `sourceTeachPointId 指向不存在的示教点：${ref.teachPointId}`)
      }
    }
  } else if (sourceTeachRefs.length > 0) {
    for (const ref of sourceTeachRefs) {
      ctx.add(ref.path, 'reference.missing', `sourceTeachPointId 指向不存在的示教点：${ref.teachPointId}（方案没有 teachPoints）`)
    }
  }

  const plan: MotionPlan = {
    format: MOTION_PLAN_FORMAT,
    id,
    name,
    description,
    source,
    robotId,
    ...(cellId !== undefined ? { cellId } : {}),
    initialJoints,
    ...(homeJoints !== undefined ? { homeJoints } : {}),
    sampleInterval: sampleInterval ?? DEFAULT_SAMPLE_INTERVAL,
    commands,
    ...(workpieceId !== undefined ? { workpieceId } : {}),
    ...(pickToolQuaternion !== undefined ? { pickToolQuaternion } : {}),
    ...(pickObjectQuaternion !== undefined ? { pickObjectQuaternion } : {}),
    ...(teachPoints !== undefined ? { teachPoints } : {}),
  }
  return plan
}

/* -------------------------------------------------------------------------- */
/* 索引 / 配置校验                                                             */
/* -------------------------------------------------------------------------- */

function emptyTaskBinding(): PlanTaskBinding {
  return {
    robotId: '',
    activeWorkpieceId: '',
    targetPosition: [0, 0, 0],
    targetQuaternion: [0, 0, 0, 1],
    workbenchWidth: MIN_WORKBENCH_WIDTH,
    robotBase: [0, 0, 0],
  }
}

function validateTaskBinding(ctx: ValidationContext, value: unknown, path: string): PlanTaskBinding {
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', 'taskBinding 必须是对象或 null')
    return emptyTaskBinding()
  }
  const robotId = readRequiredString(ctx, value, 'robotId', path, 'taskBinding.robotId')
  if (robotId && !ROBOT_IDS.has(robotId)) ctx.add(`${path}.robotId`, 'reference.missing', `taskBinding.robotId 指向未知机器人模型：${robotId}`)
  const activeWorkpieceId = readRequiredString(ctx, value, 'activeWorkpieceId', path, 'taskBinding.activeWorkpieceId')
  const targetPositionPath = `${path}.targetPosition`
  let targetPosition: Vec3 = [0, 0, 0]
  if (!hasOwn(value, 'targetPosition')) ctx.add(targetPositionPath, 'field.missing', 'taskBinding.targetPosition 缺失')
  else targetPosition = toVec3(readFiniteNumberArray(ctx, value.targetPosition, targetPositionPath, 'taskBinding.targetPosition', 3))
  const targetQuaternion = readRequiredQuat(ctx, value, 'targetQuaternion', path, 'taskBinding.targetQuaternion')
  const workbenchWidth = readRequiredNumber(ctx, value, 'workbenchWidth', path, 'taskBinding.workbenchWidth')
  checkRange(ctx, workbenchWidth, `${path}.workbenchWidth`, 'taskBinding.workbenchWidth', MIN_WORKBENCH_WIDTH, MAX_WORKBENCH_WIDTH)
  const robotBasePath = `${path}.robotBase`
  let robotBase: Vec3 = [0, 0, 0]
  if (!hasOwn(value, 'robotBase')) ctx.add(robotBasePath, 'field.missing', 'taskBinding.robotBase 缺失')
  else robotBase = toVec3(readFiniteNumberArray(ctx, value.robotBase, robotBasePath, 'taskBinding.robotBase', 3))
  return {
    robotId,
    activeWorkpieceId,
    targetPosition,
    targetQuaternion,
    workbenchWidth: workbenchWidth ?? MIN_WORKBENCH_WIDTH,
    robotBase,
  }
}

function validatePlanIndexEntry(
  ctx: ValidationContext,
  value: unknown,
  path: string,
  seenEntryIds: Map<string, string>,
): ProjectPlanIndexEntry {
  const fallback: ProjectPlanIndexEntry = {
    id: '',
    parentId: null,
    origin: 'unknown',
    note: null,
    taskBinding: null,
    createdSeq: 0,
    passed: false,
    passedSeq: null,
  }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '方案索引条目必须是对象')
    return fallback
  }
  const id = readRequiredString(ctx, value, 'id', path, '方案索引条目 id')
  if (id) {
    const first = seenEntryIds.get(id)
    if (first) ctx.add(`${path}.id`, 'duplicate.entry-id', `方案索引条目 ID 重复：${id}（首次出现于 ${first}）`)
    else seenEntryIds.set(id, `${path}.id`)
  }
  const parentId = readNullableString(ctx, value, 'parentId', path, 'parentId', { allowEmpty: false })
  const origin = readEnumField(ctx, value, 'origin', path, PLAN_ORIGINS, 'origin') ?? 'unknown'
  const note = readNullableString(ctx, value, 'note', path, 'note', { allowEmpty: true })
  const taskBindingPath = `${path}.taskBinding`
  let taskBinding: PlanTaskBinding | null = null
  if (!hasOwn(value, 'taskBinding')) ctx.add(taskBindingPath, 'field.missing', 'taskBinding 缺失（可为 null）')
  else if (value.taskBinding !== null) taskBinding = validateTaskBinding(ctx, value.taskBinding, taskBindingPath)
  const createdSeq = readRequiredNumber(ctx, value, 'createdSeq', path, 'createdSeq')
  checkInteger(ctx, createdSeq, `${path}.createdSeq`, 'createdSeq', 0)
  const passed = readRequiredBoolean(ctx, value, 'passed', path, 'passed')
  const passedSeq = readNullableNumber(ctx, value, 'passedSeq', path, 'passedSeq')
  checkInteger(ctx, passedSeq, `${path}.passedSeq`, 'passedSeq', 0)
  return {
    id,
    parentId,
    origin,
    note,
    taskBinding,
    createdSeq: createdSeq ?? 0,
    passed,
    passedSeq,
  }
}

function validateIndex(ctx: ValidationContext, value: unknown, path: string): ProjectPackageIndex {
  const empty: ProjectPackageIndex = { baselineId: null, workingId: null, reviewId: null, entries: [] }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', 'index 必须是项目索引对象')
    return empty
  }
  const entriesPath = `${path}.entries`
  const entries: ProjectPlanIndexEntry[] = []
  const seenEntryIds = new Map<string, string>()
  if (!hasOwn(value, 'entries')) ctx.add(entriesPath, 'field.missing', '缺少必填字段 entries（可为 []）')
  else if (!Array.isArray(value.entries)) ctx.add(entriesPath, 'field.type', 'entries 必须是数组')
  else {
    value.entries.forEach((item, index) => {
      entries.push(validatePlanIndexEntry(ctx, item, indexPath(entriesPath, index), seenEntryIds))
    })
  }
  const baselineId = readNullableString(ctx, value, 'baselineId', path, 'baselineId', { allowEmpty: false })
  const workingId = readNullableString(ctx, value, 'workingId', path, 'workingId', { allowEmpty: false })
  const reviewId = readNullableString(ctx, value, 'reviewId', path, 'reviewId', { allowEmpty: false })
  const entryIds = new Set(entries.map((entry) => entry.id).filter((id) => id.length > 0))
  if (baselineId !== null && !entryIds.has(baselineId)) {
    ctx.add(`${path}.baselineId`, 'reference.missing', `baselineId 指向不存在的方案：${baselineId}`)
  }
  if (workingId !== null && !entryIds.has(workingId)) {
    ctx.add(`${path}.workingId`, 'reference.missing', `workingId 指向不存在的方案：${workingId}`)
  }
  if (reviewId !== null && !entryIds.has(reviewId)) {
    ctx.add(`${path}.reviewId`, 'reference.missing', `reviewId 指向不存在的方案：${reviewId}`)
  }
  entries.forEach((entry, index) => {
    if (entry.parentId === null || entry.parentId.length === 0) return
    const parentPath = `${indexPath(entriesPath, index)}.parentId`
    if (entry.parentId === entry.id) {
      ctx.add(parentPath, 'index.parent.cycle', `方案 ${entry.id || '(空 ID)'} 不能以自身为 parentId`)
    } else if (!entryIds.has(entry.parentId)) {
      ctx.add(parentPath, 'reference.missing', `parentId 指向不存在的方案：${entry.parentId}`)
    }
  })
  // 候选来源链必须无环（A→B→A）；每个成环条目各报一次。
  entries.forEach((entry, index) => {
    if (entry.parentId === null || entry.parentId.length === 0) return
    const visited = new Set<string>([entry.id])
    let cursor: string | null = entry.parentId
    let steps = 0
    while (cursor !== null && steps <= entries.length) {
      if (visited.has(cursor)) {
        ctx.add(`${indexPath(entriesPath, index)}.parentId`, 'index.parent.cycle', `parentId 链形成环：${entry.id} → … → ${cursor}`)
        break
      }
      visited.add(cursor)
      const parent = entries.find((item) => item.id === cursor)
      cursor = parent?.parentId ?? null
      steps += 1
    }
  })
  return { baselineId, workingId, reviewId, entries }
}

function validateProjectContactRules(ctx: ValidationContext, value: unknown, path: string): ProjectContactRules {
  const fallback = { ...CONTACT_RULES }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', 'config.contactRules 必须是对象')
    return fallback
  }
  const version = readRequiredString(ctx, value, 'version', path, 'contactRules.version')
  const penetrationToleranceM = readRequiredNumber(ctx, value, 'penetrationToleranceM', path, 'contactRules.penetrationToleranceM')
  checkRange(ctx, penetrationToleranceM, `${path}.penetrationToleranceM`, 'contactRules.penetrationToleranceM', 0, Number.MAX_SAFE_INTEGER)
  const allowedGapM = readRequiredNumber(ctx, value, 'allowedGapM', path, 'contactRules.allowedGapM')
  checkRange(ctx, allowedGapM, `${path}.allowedGapM`, 'contactRules.allowedGapM', 0, Number.MAX_SAFE_INTEGER)
  const ruleId = readRequiredString(ctx, value, 'ruleId', path, 'contactRules.ruleId')
  const basis = readRequiredString(ctx, value, 'basis', path, 'contactRules.basis', { allowEmpty: true })
  return {
    version: version || fallback.version,
    penetrationToleranceM: penetrationToleranceM ?? fallback.penetrationToleranceM,
    allowedGapM: allowedGapM ?? fallback.allowedGapM,
    ruleId: ruleId || fallback.ruleId,
    basis,
  }
}

function validateProjectFallMotionRules(ctx: ValidationContext, value: unknown, path: string): ProjectFallMotionRules {
  const fallback = { ...FALL_MOTION_CONFIG }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', 'config.fallMotion 必须是对象')
    return fallback
  }
  const version = readRequiredString(ctx, value, 'version', path, 'fallMotion.version')
  const numericKeys = [
    'restLinearSpeedMps',
    'restAngularSpeedRadps',
    'restHoldSeconds',
    'slideSpeedMps',
    'rollSpeedRadps',
    'supportToleranceM',
    'worldHalfExtentM',
    'worldMinY',
  ] as const
  const numbers: Partial<Record<(typeof numericKeys)[number], number>> = {}
  for (const key of numericKeys) {
    const parsed = readRequiredNumber(ctx, value, key, path, `fallMotion.${key}`)
    const min = key === 'worldMinY' ? -Number.MAX_SAFE_INTEGER : 0
    if (key === 'worldHalfExtentM') checkRange(ctx, parsed, `${path}.${key}`, `fallMotion.${key}`, 0, Number.MAX_SAFE_INTEGER, { minExclusive: true })
    else checkRange(ctx, parsed, `${path}.${key}`, `fallMotion.${key}`, min, Number.MAX_SAFE_INTEGER)
    if (parsed !== null) numbers[key] = parsed
  }
  return {
    version: version || fallback.version,
    restLinearSpeedMps: numbers.restLinearSpeedMps ?? fallback.restLinearSpeedMps,
    restAngularSpeedRadps: numbers.restAngularSpeedRadps ?? fallback.restAngularSpeedRadps,
    restHoldSeconds: numbers.restHoldSeconds ?? fallback.restHoldSeconds,
    slideSpeedMps: numbers.slideSpeedMps ?? fallback.slideSpeedMps,
    rollSpeedRadps: numbers.rollSpeedRadps ?? fallback.rollSpeedRadps,
    supportToleranceM: numbers.supportToleranceM ?? fallback.supportToleranceM,
    worldHalfExtentM: numbers.worldHalfExtentM ?? fallback.worldHalfExtentM,
    worldMinY: numbers.worldMinY ?? fallback.worldMinY,
  }
}

function validateProjectSolverConfig(ctx: ValidationContext, value: unknown, path: string): ProjectSolverConfig {
  const fallback: ProjectSolverConfig = createDefaultProjectConfig().solver
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', 'config.solver 必须是对象')
    return fallback
  }
  const algorithm = readRequiredString(ctx, value, 'algorithm', path, 'solver.algorithm')
  const version = readRequiredString(ctx, value, 'version', path, 'solver.version')
  const randomSeed = readRequiredNumber(ctx, value, 'randomSeed', path, 'solver.randomSeed')
  if (randomSeed !== null && !Number.isInteger(randomSeed)) {
    ctx.add(`${path}.randomSeed`, 'number.not-integer', `solver.randomSeed 必须是整数（实际 ${randomSeed}）`)
  }
  const budgetPath = `${path}.searchBudget`
  const searchBudget: Record<string, number> = {}
  if (!hasOwn(value, 'searchBudget')) ctx.add(budgetPath, 'field.missing', 'solver.searchBudget 缺失')
  else if (!isRecord(value.searchBudget)) ctx.add(budgetPath, 'field.type', 'solver.searchBudget 必须是 { [name]: number } 对象')
  else {
    for (const [key, raw] of Object.entries(value.searchBudget)) {
      const itemPath = joinPath(budgetPath, key)
      const parsed = readNumberValue(ctx, raw, itemPath, `searchBudget.${key}`)
      if (parsed === null) continue
      checkRange(ctx, parsed, itemPath, `searchBudget.${key}`, 0, Number.MAX_SAFE_INTEGER)
      searchBudget[key] = parsed
    }
  }
  const sampleInterval = readRequiredNumber(ctx, value, 'sampleInterval', path, 'solver.sampleInterval')
  checkRange(ctx, sampleInterval, `${path}.sampleInterval`, 'solver.sampleInterval', PROJECT_PACKAGE_LIMITS.minSampleIntervalS, PROJECT_PACKAGE_LIMITS.maxSampleIntervalS, {
    minExclusive: true,
  })
  const thresholdsPath = `${path}.errorThresholds`
  let errorThresholds = { ...SOLVER_ERROR_THRESHOLDS } as { positionM: number | null; orientationRad: number | null }
  if (!hasOwn(value, 'errorThresholds')) ctx.add(thresholdsPath, 'field.missing', 'solver.errorThresholds 缺失')
  else if (!isRecord(value.errorThresholds)) ctx.add(thresholdsPath, 'field.type', 'solver.errorThresholds 必须是对象')
  else {
    const positionM = readNullableNumber(ctx, value.errorThresholds, 'positionM', thresholdsPath, 'errorThresholds.positionM')
    const orientationRad = readNullableNumber(ctx, value.errorThresholds, 'orientationRad', thresholdsPath, 'errorThresholds.orientationRad')
    if (positionM !== null) checkRange(ctx, positionM, `${thresholdsPath}.positionM`, 'errorThresholds.positionM', 0, Number.MAX_SAFE_INTEGER)
    if (orientationRad !== null) {
      checkRange(ctx, orientationRad, `${thresholdsPath}.orientationRad`, 'errorThresholds.orientationRad', 0, Number.MAX_SAFE_INTEGER)
    }
    errorThresholds = { positionM, orientationRad }
  }
  return {
    algorithm: algorithm || fallback.algorithm,
    version: version || fallback.version,
    randomSeed: randomSeed ?? fallback.randomSeed,
    searchBudget,
    sampleInterval: sampleInterval ?? fallback.sampleInterval,
    errorThresholds,
  }
}

function validateProjectConfig(ctx: ValidationContext, value: unknown, path: string): ProjectConfigSnapshot {
  const fallback = createDefaultProjectConfig()
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', 'config 必须是配置快照对象')
    return fallback
  }
  const contactRules = hasOwn(value, 'contactRules')
    ? validateProjectContactRules(ctx, value.contactRules, `${path}.contactRules`)
    : (ctx.add(`${path}.contactRules`, 'field.missing', 'config.contactRules 缺失'), fallback.contactRules)
  const fallMotion = hasOwn(value, 'fallMotion')
    ? validateProjectFallMotionRules(ctx, value.fallMotion, `${path}.fallMotion`)
    : (ctx.add(`${path}.fallMotion`, 'field.missing', 'config.fallMotion 缺失'), fallback.fallMotion)
  const graspSearchVersion = readRequiredString(ctx, value, 'graspSearchVersion', path, 'config.graspSearchVersion')
  const solver = hasOwn(value, 'solver')
    ? validateProjectSolverConfig(ctx, value.solver, `${path}.solver`)
    : (ctx.add(`${path}.solver`, 'field.missing', 'config.solver 缺失'), fallback.solver)
  const validationPath = `${path}.validation`
  let validation = { ...fallback.validation }
  if (!hasOwn(value, 'validation')) ctx.add(validationPath, 'field.missing', 'config.validation 缺失')
  else if (!isRecord(value.validation)) ctx.add(validationPath, 'field.type', 'config.validation 必须是对象')
  else {
    const collisionModel = readRequiredString(ctx, value.validation, 'collisionModel', validationPath, 'validation.collisionModel')
    const sampleInterval = readRequiredNumber(ctx, value.validation, 'sampleInterval', validationPath, 'validation.sampleInterval')
    checkRange(ctx, sampleInterval, `${validationPath}.sampleInterval`, 'validation.sampleInterval', PROJECT_PACKAGE_LIMITS.minSampleIntervalS, PROJECT_PACKAGE_LIMITS.maxSampleIntervalS, {
      minExclusive: true,
    })
    const midpointChecks = readRequiredBoolean(ctx, value.validation, 'midpointChecks', validationPath, 'validation.midpointChecks')
    validation = {
      collisionModel: collisionModel || fallback.validation.collisionModel,
      sampleInterval: sampleInterval ?? fallback.validation.sampleInterval,
      midpointChecks,
    }
  }
  return {
    contactRules,
    fallMotion,
    graspSearchVersion: graspSearchVersion || fallback.graspSearchVersion,
    solver,
    validation,
  }
}

/* -------------------------------------------------------------------------- */
/* 运行记录校验                                                                */
/* -------------------------------------------------------------------------- */

function emptyRunRecord(): Omit<ProjectRunRecord, 'fingerprint'> {
  return {
    runId: '',
    planId: null,
    planFingerprint: null,
    sceneFingerprint: null,
    createdAt: '',
    trigger: 'unknown',
    executionMode: 'unknown',
    softwareVersion: PROJECT_PACKAGE_DEFAULT_SOFTWARE_VERSION,
    seed: null,
    budget: null,
    samples: null,
    events: [],
    failureIntervals: [],
    result: {
      status: 'failure',
      generation: 'none',
      validation: 'not-validated',
      normalExecution: false,
      replay: 'none',
      failureCategory: null,
      failureCode: null,
      failureStage: null,
      failureDetail: null,
    },
  }
}

function validateRunEvent(ctx: ValidationContext, value: unknown, path: string, seenEventIds: Map<string, string>): ProjectRunEvent {
  const fallback: ProjectRunEvent = { id: '', time: 0, kind: '', objectId: null, stepId: null }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '运行事件必须是对象')
    return fallback
  }
  const id = readRequiredString(ctx, value, 'id', path, '事件 id')
  if (id) {
    const first = seenEventIds.get(id)
    if (first) ctx.add(`${path}.id`, 'duplicate.event-id', `运行事件 ID 重复：${id}（首次出现于 ${first}）`)
    else seenEventIds.set(id, `${path}.id`)
  }
  const time = readRequiredNumber(ctx, value, 'time', path, '事件 time')
  checkRange(ctx, time, `${path}.time`, '事件 time', 0, Number.MAX_SAFE_INTEGER)
  const kind = readRequiredString(ctx, value, 'kind', path, '事件 kind')
  const objectId = readNullableString(ctx, value, 'objectId', path, '事件 objectId', { required: false, allowEmpty: false })
  const stepId = readNullableString(ctx, value, 'stepId', path, '事件 stepId', { required: false, allowEmpty: false })
  return { id, time: time ?? 0, kind, objectId, stepId }
}

function validateFailureInterval(ctx: ValidationContext, value: unknown, path: string): ProjectRunFailureInterval {
  const fallback: ProjectRunFailureInterval = {
    code: '',
    detail: '',
    stage: null,
    stepId: null,
    fromTime: null,
    toTime: null,
    fromSample: null,
    toSample: null,
  }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '失败区间必须是对象')
    return fallback
  }
  const code = readRequiredString(ctx, value, 'code', path, '失败区间 code')
  const detail = readRequiredString(ctx, value, 'detail', path, '失败区间 detail', { allowEmpty: true })
  const stage = readNullableString(ctx, value, 'stage', path, '失败区间 stage', { allowEmpty: true })
  const stepId = readNullableString(ctx, value, 'stepId', path, '失败区间 stepId', { allowEmpty: false })
  const fromTime = readNullableNumber(ctx, value, 'fromTime', path, '失败区间 fromTime')
  const toTime = readNullableNumber(ctx, value, 'toTime', path, '失败区间 toTime')
  const fromSample = readNullableNumber(ctx, value, 'fromSample', path, '失败区间 fromSample')
  const toSample = readNullableNumber(ctx, value, 'toSample', path, '失败区间 toSample')
  checkRange(ctx, fromTime, `${path}.fromTime`, 'fromTime', 0, Number.MAX_SAFE_INTEGER)
  checkRange(ctx, toTime, `${path}.toTime`, 'toTime', 0, Number.MAX_SAFE_INTEGER)
  checkInteger(ctx, fromSample, `${path}.fromSample`, 'fromSample', 0)
  checkInteger(ctx, toSample, `${path}.toSample`, 'toSample', 0)
  if (fromTime !== null && toTime !== null && fromTime > toTime) {
    ctx.add(`${path}.toTime`, 'number.out-of-range', `toTime 不能早于 fromTime（${fromTime} > ${toTime}）`)
  }
  if (fromSample !== null && toSample !== null && fromSample > toSample) {
    ctx.add(`${path}.toSample`, 'number.out-of-range', `toSample 不能小于 fromSample（${fromSample} > ${toSample}）`)
  }
  return { code, detail, stage, stepId, fromTime, toTime, fromSample, toSample }
}

function validateRunResult(ctx: ValidationContext, value: unknown, path: string): ProjectRunResultSummary {
  const fallback: ProjectRunResultSummary = {
    status: 'failure',
    generation: 'none',
    validation: 'not-validated',
    normalExecution: false,
    replay: 'none',
    failureCategory: null,
    failureCode: null,
    failureStage: null,
    failureDetail: null,
  }
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '运行 result 必须是结果摘要对象')
    return fallback
  }
  const status = readEnumField(ctx, value, 'status', path, RUN_STATUSES, 'result.status') ?? 'failure'
  const generation = readEnumField(ctx, value, 'generation', path, RUN_GENERATIONS, 'result.generation') ?? 'none'
  const validation = readEnumField(ctx, value, 'validation', path, RUN_VALIDATIONS, 'result.validation') ?? 'not-validated'
  const normalExecution = readRequiredBoolean(ctx, value, 'normalExecution', path, 'result.normalExecution')
  const replay = readEnumField(ctx, value, 'replay', path, RUN_REPLAY_ELIGIBILITIES, 'result.replay') ?? 'none'
  const failureCategory = readNullableString(ctx, value, 'failureCategory', path, 'result.failureCategory', { allowEmpty: false })
  const failureCode = readNullableString(ctx, value, 'failureCode', path, 'result.failureCode', { allowEmpty: false })
  const failureStage = readNullableString(ctx, value, 'failureStage', path, 'result.failureStage', { allowEmpty: false })
  const failureDetail = readNullableString(ctx, value, 'failureDetail', path, 'result.failureDetail', { allowEmpty: true })
  if (normalExecution) {
    const missing: string[] = []
    if (status !== 'success') missing.push('status=success')
    if (generation !== 'complete') missing.push('generation=complete')
    if (validation !== 'passed') missing.push('validation=passed')
    if (replay !== 'full-candidate') missing.push('replay=full-candidate')
    if (missing.length > 0) {
      ctx.add(`${path}.normalExecution`, 'run.result.inconsistent', `normalExecution=true 需要同时满足 ${missing.join('、')}（历史许可不得与四层结果矛盾）`)
    }
  }
  return { status, generation, validation, normalExecution, replay, failureCategory, failureCode, failureStage, failureDetail }
}

function validateRunRecord(
  ctx: ValidationContext,
  value: unknown,
  path: string,
  knownPlanIds: ReadonlySet<string> | null,
  seenRunIds: Map<string, string> | null,
): ProjectRunRecord {
  if (!isRecord(value)) {
    ctx.add(path, 'field.type', '运行记录必须是对象')
    const empty = emptyRunRecord()
    return { ...empty, fingerprint: projectRunFingerprint(empty) }
  }
  const runId = readRequiredString(ctx, value, 'runId', path, 'runId')
  if (runId && seenRunIds) {
    const first = seenRunIds.get(runId)
    if (first) ctx.add(`${path}.runId`, 'duplicate.run-id', `运行 ID 重复：${runId}（首次出现于 ${first}）`)
    else seenRunIds.set(runId, `${path}.runId`)
  }
  const planId = readNullableString(ctx, value, 'planId', path, 'planId', { allowEmpty: false })
  if (planId !== null && knownPlanIds && !knownPlanIds.has(planId)) {
    ctx.add(`${path}.planId`, 'reference.missing', `运行记录 planId 指向不存在的方案：${planId}`)
  }
  const planFingerprint = readNullableString(ctx, value, 'planFingerprint', path, 'planFingerprint', { allowEmpty: false })
  if (planId === null && planFingerprint !== null) {
    ctx.add(`${path}.planFingerprint`, 'field.invalid', 'planId 为 null 的运行记录不应带 planFingerprint（运行 fingerprint 不能冒充方案身份）')
  }
  const sceneFingerprint = readNullableString(ctx, value, 'sceneFingerprint', path, 'sceneFingerprint', { allowEmpty: false })
  const createdAt = readRequiredString(ctx, value, 'createdAt', path, 'createdAt')
  if (createdAt && Number.isNaN(Date.parse(createdAt))) ctx.add(`${path}.createdAt`, 'field.invalid', 'createdAt 必须是可解析的时间字符串')
  const trigger = readEnumField(ctx, value, 'trigger', path, RUN_TRIGGERS, 'trigger') ?? 'unknown'
  const executionMode = readEnumField(ctx, value, 'executionMode', path, RUN_EXECUTION_MODES, 'executionMode') ?? 'unknown'
  const softwareVersion = readRequiredString(ctx, value, 'softwareVersion', path, 'softwareVersion')

  let seed: number | null = null
  const seedPath = `${path}.seed`
  if (!hasOwn(value, 'seed')) ctx.add(seedPath, 'field.missing', '缺少必填字段 seed（可为 null）')
  else if (value.seed !== null) seed = readNumberValue(ctx, value.seed, seedPath, 'seed')

  const budgetPath = `${path}.budget`
  let budget: Record<string, number> | null = null
  if (!hasOwn(value, 'budget')) ctx.add(budgetPath, 'field.missing', '缺少必填字段 budget（可为 null）')
  else if (value.budget === null) budget = null
  else if (!isRecord(value.budget)) ctx.add(budgetPath, 'field.type', 'budget 必须是 { [name]: number } 或 null')
  else {
    budget = {}
    for (const [key, raw] of Object.entries(value.budget)) {
      const itemPath = joinPath(budgetPath, key)
      const parsed = readNumberValue(ctx, raw, itemPath, `budget.${key}`)
      if (parsed === null) continue
      checkRange(ctx, parsed, itemPath, `budget.${key}`, 0, Number.MAX_SAFE_INTEGER)
      budget[key] = parsed
    }
  }

  const samplesPath = `${path}.samples`
  let samples: ProjectRunSampleSummary | null = null
  if (!hasOwn(value, 'samples')) ctx.add(samplesPath, 'field.missing', '缺少必填字段 samples（可为 null）')
  else if (value.samples === null) samples = null
  else if (!isRecord(value.samples)) ctx.add(samplesPath, 'field.type', 'samples 必须是采样摘要对象或 null')
  else {
    const rawSamples = value.samples
    const count = readRequiredNumber(ctx, rawSamples, 'count', samplesPath, 'samples.count')
    checkInteger(ctx, count, `${samplesPath}.count`, 'samples.count', 0)
    const duration = readRequiredNumber(ctx, rawSamples, 'duration', samplesPath, 'samples.duration')
    checkRange(ctx, duration, `${samplesPath}.duration`, 'samples.duration', 0, PROJECT_PACKAGE_LIMITS.maxDurationS)
    const sampleInterval = readRequiredNumber(ctx, rawSamples, 'sampleInterval', samplesPath, 'samples.sampleInterval')
    checkRange(ctx, sampleInterval, `${samplesPath}.sampleInterval`, 'samples.sampleInterval', PROJECT_PACKAGE_LIMITS.minSampleIntervalS, PROJECT_PACKAGE_LIMITS.maxSampleIntervalS, {
      minExclusive: true,
    })
    const trajectoryFingerprint = readNullableString(ctx, rawSamples, 'trajectoryFingerprint', samplesPath, 'samples.trajectoryFingerprint', { allowEmpty: false })
    samples = {
      count: count ?? 0,
      duration: duration ?? 0,
      sampleInterval: sampleInterval ?? DEFAULT_SAMPLE_INTERVAL,
      trajectoryFingerprint,
    }
  }

  const eventsPath = `${path}.events`
  let events: ProjectRunEvent[] = []
  if (!hasOwn(value, 'events')) ctx.add(eventsPath, 'field.missing', '缺少必填字段 events（可为 []）')
  else if (!Array.isArray(value.events)) ctx.add(eventsPath, 'field.type', 'events 必须是数组')
  else {
    const seenEventIds = new Map<string, string>()
    events = value.events.map((item, index) => validateRunEvent(ctx, item, indexPath(eventsPath, index), seenEventIds))
  }

  const intervalsPath = `${path}.failureIntervals`
  let failureIntervals: ProjectRunFailureInterval[] = []
  if (!hasOwn(value, 'failureIntervals')) ctx.add(intervalsPath, 'field.missing', '缺少必填字段 failureIntervals（可为 []）')
  else if (!Array.isArray(value.failureIntervals)) ctx.add(intervalsPath, 'field.type', 'failureIntervals 必须是数组')
  else {
    failureIntervals = value.failureIntervals.map((item, index) => validateFailureInterval(ctx, item, indexPath(intervalsPath, index)))
  }

  const resultPath = `${path}.result`
  let result = emptyRunRecord().result
  if (!hasOwn(value, 'result')) ctx.add(resultPath, 'field.missing', '缺少必填字段 result')
  else result = validateRunResult(ctx, value.result, resultPath)

  const payload: Omit<ProjectRunRecord, 'fingerprint'> = {
    runId,
    planId,
    planFingerprint,
    sceneFingerprint,
    createdAt,
    trigger,
    executionMode,
    softwareVersion,
    seed,
    budget,
    samples,
    events,
    failureIntervals,
    result,
  }
  const expectedFingerprint = projectRunFingerprint(payload)
  const fingerprintPath = `${path}.fingerprint`
  if (!hasOwn(value, 'fingerprint')) ctx.add(fingerprintPath, 'field.missing', '缺少必填字段 fingerprint（可用 createProjectRunRecord / projectRunFingerprint 计算）')
  else if (typeof value.fingerprint !== 'string' || value.fingerprint.length === 0) {
    ctx.add(fingerprintPath, 'field.type', 'fingerprint 必须是非空字符串')
  } else if (value.fingerprint !== expectedFingerprint) {
    ctx.add(fingerprintPath, 'run.fingerprint.mismatch', `运行指纹与记录内容不一致：期望 ${expectedFingerprint}，实际 ${value.fingerprint}`)
  }
  return { ...payload, fingerprint: expectedFingerprint }
}

/* -------------------------------------------------------------------------- */
/* 构造、校验、序列化、导入                                                     */
/* -------------------------------------------------------------------------- */

function buildRunRecordCandidate(input: CreateProjectRunRecordInput): ProjectRunRecord {
  const payload: Omit<ProjectRunRecord, 'fingerprint'> = {
    runId: input.runId,
    planId: input.planId ?? null,
    planFingerprint: input.planFingerprint ?? null,
    sceneFingerprint: input.sceneFingerprint ?? null,
    createdAt: input.createdAt ?? new Date().toISOString(),
    trigger: input.trigger ?? 'unknown',
    executionMode: input.executionMode ?? 'unknown',
    softwareVersion: input.softwareVersion ?? PROJECT_PACKAGE_DEFAULT_SOFTWARE_VERSION,
    seed: input.seed ?? null,
    budget: input.budget ? { ...input.budget } : null,
    samples: input.samples ? { ...input.samples } : null,
    events: (input.events ?? []).map((event) => ({ ...event })),
    failureIntervals: (input.failureIntervals ?? []).map((interval) => ({ ...interval })),
    result: { ...input.result },
  }
  return { ...payload, fingerprint: projectRunFingerprint(payload) }
}

/**
 * 构造一条运行记录（深拷贝 + 缺省字段 + 确定性运行指纹），并做独立结构校验。
 * 解析引用（planId 必须存在于包内方案）在 createProjectPackage / validateProjectPackage 中执行。
 */
export function createProjectRunRecord(input: CreateProjectRunRecordInput): ProjectRunRecord {
  const candidate = buildRunRecordCandidate(input)
  const ctx = createContext()
  const normalized = validateRunRecord(ctx, candidate, '$', null, null)
  if (ctx.issues.length > 0) throw new ProjectPackageValidationError(ctx.issues, '运行记录')
  return normalized
}

/**
 * 由输入构造项目包：深拷贝 / 补齐缺省值 / 计算运行指纹，并在返回前**完整校验**。
 * 校验失败抛出 ProjectPackageValidationError（带 issues），不会返回半成品，也不修改输入对象。
 * 输入的 plans / scene / index 可以来自响应式状态；输出只含普通可序列化数据。
 */
export function createProjectPackage(input: CreateProjectPackageInput): ProjectPackage {
  const candidate = {
    format: PROJECT_PACKAGE_FORMAT,
    exportedAt: input.exportedAt ?? new Date().toISOString(),
    softwareVersion: input.softwareVersion ?? PROJECT_PACKAGE_DEFAULT_SOFTWARE_VERSION,
    index: input.index,
    scene: {
      robotId: input.scene.robotId,
      state: { ...input.scene.state, assetStates: input.scene.state.assetStates ?? {} },
      target: input.scene.target,
    },
    plans: input.plans,
    runRecords: (input.runRecords ?? []).map((run) => buildRunRecordCandidate(run)),
    config: input.config ?? createDefaultProjectConfig(),
  }
  const result = validateProjectPackage(candidate)
  if (!result.ok) throw new ProjectPackageValidationError(result.issues)
  return result.package
}

/**
 * 全量校验项目包（对象或任意未知值）：成功返回规范化后的深拷贝包；失败返回 issues，不返回半成品。
 * 不修改输入；`package` 与输入不共享引用。失败的校验结果 `package === null`。
 */
export function validateProjectPackage(value: unknown): ProjectPackageValidationResult {
  const ctx = createContext()
  if (!isRecord(value)) {
    ctx.add('$', 'package.not-object', '项目包必须是 JSON 对象')
    return { ok: false, package: null, issues: ctx.issues }
  }
  const formatPath = '$.format'
  if (!hasOwn(value, 'format')) ctx.add(formatPath, 'field.missing', '缺少必填字段 format')
  else if (value.format !== PROJECT_PACKAGE_FORMAT) {
    ctx.add(formatPath, 'format.unsupported', `不支持的项目包格式版本：${String(value.format)}；当前仅支持 ${PROJECT_PACKAGE_FORMAT}，其他版本需显式迁移`)
  }
  const exportedAt = readRequiredString(ctx, value, 'exportedAt', '$', 'exportedAt')
  if (exportedAt && Number.isNaN(Date.parse(exportedAt))) ctx.add('$.exportedAt', 'field.invalid', 'exportedAt 必须是可解析的时间字符串')
  const softwareVersion = readRequiredString(ctx, value, 'softwareVersion', '$', 'softwareVersion')

  let index: ProjectPackageIndex
  if (!hasOwn(value, 'index')) {
    ctx.add('$.index', 'field.missing', '缺少必填字段 index')
    index = { baselineId: null, workingId: null, reviewId: null, entries: [] }
  } else index = validateIndex(ctx, value.index, '$.index')

  let scene: ProjectSceneSnapshot
  if (!hasOwn(value, 'scene')) {
    ctx.add('$.scene', 'field.missing', '缺少必填字段 scene')
    scene = { robotId: '', state: missingSceneState(ctx, '$.scene.state'), target: { x: 0, y: 0, z: 0, yawDeg: 0 } }
  } else scene = validateScene(ctx, value.scene, '$.scene')

  let plans: MotionPlan[] = []
  const firstPlanPaths = new Map<string, string>()
  if (!hasOwn(value, 'plans')) ctx.add('$.plans', 'field.missing', '缺少必填字段 plans')
  else if (!Array.isArray(value.plans)) ctx.add('$.plans', 'field.type', 'plans 必须是数组')
  else {
    plans = value.plans.map((item, planIndex) => {
      const planPath = indexPath('$.plans', planIndex)
      const plan = validatePlan(ctx, item, planPath, ROBOT_JOINT_COUNTS)
      if (plan.id) {
        const first = firstPlanPaths.get(plan.id)
        if (first) ctx.add(`${planPath}.id`, 'duplicate.plan-id', `方案 ID 重复：${plan.id}（首次出现于 ${first}）`)
        else firstPlanPaths.set(plan.id, `${planPath}.id`)
      }
      return plan
    })
  }

  const planIds = new Set(plans.map((plan) => plan.id).filter((id) => id.length > 0))
  const entryIds = new Set(index.entries.map((entry) => entry.id).filter((id) => id.length > 0))
  index.entries.forEach((entry, entryIndex) => {
    if (entry.id && !planIds.has(entry.id)) {
      ctx.add(`$.index.entries[${entryIndex}].id`, 'reference.missing', `索引条目 ${entry.id} 没有对应的运动方案（plans 中不存在同 ID 方案）`)
    }
  })
  plans.forEach((plan, planIndex) => {
    if (plan.id && !entryIds.has(plan.id)) {
      ctx.add(`$.plans[${planIndex}].id`, 'reference.missing', `方案 ${plan.id} 未出现在方案库索引 entries 中`)
    }
  })

  let runRecords: ProjectRunRecord[] = []
  if (!hasOwn(value, 'runRecords')) ctx.add('$.runRecords', 'field.missing', '缺少必填字段 runRecords（可为 []）')
  else if (!Array.isArray(value.runRecords)) ctx.add('$.runRecords', 'field.type', 'runRecords 必须是数组')
  else {
    const seenRunIds = new Map<string, string>()
    runRecords = value.runRecords.map((item, runIndex) =>
      validateRunRecord(ctx, item, indexPath('$.runRecords', runIndex), planIds, seenRunIds),
    )
  }

  let config: ProjectConfigSnapshot
  if (!hasOwn(value, 'config')) {
    ctx.add('$.config', 'field.missing', '缺少必填字段 config')
    config = createDefaultProjectConfig()
  } else config = validateProjectConfig(ctx, value.config, '$.config')

  if (ctx.issues.length > 0) return { ok: false, package: null, issues: ctx.issues }
  const normalized: ProjectPackage = {
    format: PROJECT_PACKAGE_FORMAT,
    exportedAt,
    softwareVersion,
    index,
    scene,
    plans,
    runRecords,
    config,
  }
  // 保留输入的字段顺序（尤其 MotionPlan / 指令 / 示教点），使 planFingerprint 在导出 / 导入前后稳定；
  // 同时仍是与输入不共享引用的规范化深拷贝（未知字段与 undefined 已被规范化剥离）。
  return { ok: true, package: reorderLike(value, normalized) as ProjectPackage, issues: [] }
}

/** 别名：对已解析的对象做全量校验（与 validateProjectPackage 相同）。 */
export const validateProjectPackageObject = validateProjectPackage

/**
 * 序列化项目包：先完整校验并规范化，再输出确定性键顺序的 2 空格 JSON 文本。
 * 校验失败抛出 ProjectPackageValidationError；输入对象不被修改。
 */
export function serializeProjectPackage(pkg: ProjectPackage): string {
  const result = validateProjectPackage(pkg)
  if (!result.ok) throw new ProjectPackageValidationError(result.issues)
  return JSON.stringify(result.package, null, 2)
}

/**
 * 解析并校验 JSON 文本：语法错误定位到 `$`（code `json.syntax`），结构 / 引用错误定位到具体字段。
 * 仅当全部校验通过才返回 package；失败时 package 为 null 且 issues 非空，不污染任何输入。
 */
export function parseProjectPackage(jsonText: string): ProjectPackageValidationResult {
  if (typeof jsonText !== 'string') {
    return { ok: false, package: null, issues: [{ path: '$', code: 'json.type', message: '项目包文本必须是字符串' }] }
  }
  let parsed: unknown
  try {
    parsed = JSON.parse(jsonText) as unknown
  } catch (error) {
    return {
      ok: false,
      package: null,
      issues: [{ path: '$', code: 'json.syntax', message: `JSON 解析失败：${error instanceof Error ? error.message : String(error)}` }],
    }
  }
  return validateProjectPackage(parsed)
}

/** 导入项目包：parse + validate 的语义化入口；只有全部校验成功才返回可用于切换项目的包。 */
export function importProjectPackage(jsonText: string): ProjectPackageValidationResult {
  return parseProjectPackage(jsonText)
}
