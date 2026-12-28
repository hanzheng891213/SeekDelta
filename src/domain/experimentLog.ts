import { assetDefinition, type AssetInstance } from './assets'
import type { Quat, Vec3 } from './math'
import type { CompiledSequence } from './motion'
import type { MotionPlan } from './motionPlan'
import type { CandidateEvaluation } from '../simulation/resultContract'

/**
 * V0.1 实验日志领域数据契约（docs/本轮前端与日志设计.md 第 3 节）。
 * 这里只包含普通、可 JSON 序列化的数据，不依赖 Vue / Three.js / i18n。
 */

export type OperationKind =
  | 'system.init'
  | 'task.solve'
  | 'task.poseSolve'
  | 'task.diagnosticPlay'
  | 'task.workspace'
  | 'task.autoSolve'
  | 'task.play'
  | 'task.pause'
  | 'task.reset'
  | 'asset.add'
  | 'asset.move'
  | 'asset.rotate'
  | 'asset.delete'
  | 'target.update'
  | 'target.move'
  | 'target.preset'
  | 'robot.joint'
  | 'robot.home'
  | 'robot.switch'
  | 'layout.width'
  | 'layout.move'
  | 'layout.lock'
  | 'object.visibility'
  | 'plan.baseline'
  | 'plan.adopt'
  | 'plan.select'
  | 'diagnostic.enter'
  | 'diagnostic.exit'
  | 'diagnostic.jog'
  | 'diagnostic.reference'
  | 'diagnostic.save'

export type OperationDetailsValue = string | number | boolean | null
export type OperationDetails = Record<string, OperationDetailsValue>

export interface OperationEntry {
  id: string
  /** ISO 时间戳；界面按本地时区显示 HH:mm:ss。 */
  timestamp: string
  kind: OperationKind
  objectId?: string
  details: OperationDetails
}

export type SimulationEventKind =
  | 'task.start'
  | 'task.pause'
  | 'task.end'
  | 'pick.reached'
  | 'gripper.closed'
  | 'workpiece.attached'
  | 'workpiece.released'
  | 'collision.detected'
  | 'collision.cleared'

export interface SimulationEvent {
  id: string
  /** 轨迹模拟时间（秒），不是墙钟时间。 */
  time: number
  kind: SimulationEventKind
  objectId?: string
  stepId?: string
}

export type SimulationEventDraft = Omit<SimulationEvent, 'id'>

export interface SnapshotAsset {
  id: string
  code: string
  kind: string
  dimensions: [number, number, number]
  position: [number, number, number]
  quaternion: [number, number, number, number]
}

export type SolveTrigger = 'initial' | 'manual' | 'reset' | 'auto' | 'revalidate'
export type SolveStatus = 'success' | 'failure'

export interface SolveFailure {
  code: string
  stage?: string
  detail: string
  objectId?: string
}

export interface ExperimentSnapshot {
  formatVersion: 'seekdelta.experiment/v1'
  capturedAt: string
  captureStage: 'post-settle'
  robot: { id: string; name: string; modelVersion: string; initialJoints: number[] }
  workpieces: SnapshotAsset[]
  obstacles: SnapshotAsset[]
  target: {
    position: [number, number, number]
    quaternion: [number, number, number, number]
    baseFields: { x: number; y: number; z: number; yawDeg: number }
  }
  task: { activeWorkpieceId: string | null; motionRequirement: 'pick-and-place'; waypoints: string[] }
  layout: {
    workbenchWidth: number
    conveyorOffset: [number, number]
    conveyorYawDeg: number
    binOffset: [number, number]
  }
  solver: {
    algorithm: 'DLS-IK + RRT-Connect'
    version: string
    randomSeed: number
    searchBudget: Record<string, number>
    sampleInterval: number
    errorThresholds: { positionM: number | null; orientationRad: number | null }
  }
  validation: { collisionModel: string; sampleInterval: number; midpointChecks: boolean }
  visibility: Record<string, boolean>
}

export interface SolvePerformance {
  computeMs: number
  stepCount: number
  sampleCount: number
  validationSamples: number
  validationSubsteps: number
  /** 现有规划器不汇总搜索迭代数；未采集时必须保持 null。 */
  searchIterations: number | null
}

export interface SolveRun {
  id: string
  /** 会话内单调编号：RUN-0001 ... */
  runId: string
  createdAt: string
  trigger: SolveTrigger
  status: SolveStatus
  failure: SolveFailure | null
  snapshot: ExperimentSnapshot
  performance: SolvePerformance
  sequence: CompiledSequence | null
  simulationEvents: SimulationEvent[]
  /** V1.0 四层评估（候选 / 验证 / 执行许可 / 诊断回放）；旧日志无此字段时为 null。 */
  evaluation?: CandidateEvaluation | null
  /** V1.0 结构化运动方案（若有）：有序指令与显式起点。 */
  motionPlan?: MotionPlan | null
}

export const MAX_OPERATION_LOGS = 200
export const MAX_SOLVE_RUNS = 50
/** 连续滑块 / 滚轮输入合并窗口（设计允许 300–500 ms）。 */
export const OPERATION_MERGE_WINDOW_MS = 400

export const DEFAULT_SAMPLE_INTERVAL = 0.02

/**
 * 与 src/simulation/planner.ts 当前显式常量对应；本文件不修改规划算法，
 * 只把可复现输入写进实验快照。搜索总迭代数未汇总，performance.searchIterations 恒为 null。
 */
export const SOLVER_VERSION = '0.1.0'
export const SOLVER_RANDOM_SEED = 0x5eed6a1b
export const SOLVER_SEARCH_BUDGET: Readonly<Record<string, number>> = Object.freeze({
  ikMaxIterations: 180,
  moveLMaxIterations: 120,
  rrtApproachMaxIterations: 1500,
  rrtTransitMaxIterations: 1800,
  rrtReturnMaxIterations: 1600,
  shortcutAttempts: 70,
  seedLimit: 56,
})
export const SOLVER_ERROR_THRESHOLDS = Object.freeze({
  positionM: 5e-4,
  orientationRad: 2e-3,
})
export const VALIDATION_CONFIG = Object.freeze({
  collisionModel: 'OBB/GJK, phase-aware, samples + midpoints',
  midpointChecks: true,
})

/** 与 MotionPhase 一致的固定抓取—放置任务阶段路点（输入约定，不是执行结果）。 */
export const PICK_AND_PLACE_WAYPOINTS: readonly string[] = Object.freeze([
  'approach',
  'grasp',
  'transport',
  'place',
  'return',
])

let recordSequence = 0

/** 生成会话内唯一的记录 ID（操作、运行、仿真事件）。 */
export function makeRecordId(prefix: string): string {
  recordSequence += 1
  return `${prefix}-${Date.now().toString(36)}-${recordSequence.toString(36)}`
}

/** 会话内单调运行编号；超过四位后自然增长，不回卷。 */
export function formatRunId(serial: number): string {
  const value = Number.isFinite(serial) ? Math.max(1, Math.floor(serial)) : 1
  return `RUN-${String(value).padStart(4, '0')}`
}

/** 深拷贝普通可序列化数据；遇到 Vue 响应式 Proxy 时退回 JSON 深拷贝。 */
export function cloneExperimentData<T>(value: T): T {
  try {
    return structuredClone(value)
  } catch {
    return JSON.parse(JSON.stringify(value)) as T
  }
}

function snapshotAssetTuple<T extends readonly number[]>(values: T, length: number): number[] {
  const result: number[] = []
  for (let index = 0; index < length; index += 1) result.push(values[index] ?? 0)
  return result
}

function snapshotAsset(asset: AssetInstance): SnapshotAsset {
  const dimensions = assetDefinition(asset.kind).dims
  return {
    id: asset.id,
    code: asset.code,
    kind: asset.kind,
    dimensions: snapshotAssetTuple(dimensions, 3) as [number, number, number],
    position: snapshotAssetTuple(asset.position, 3) as [number, number, number],
    quaternion: snapshotAssetTuple(asset.quaternion, 4) as [number, number, number, number],
  }
}

export interface ExperimentSnapshotInput {
  capturedAt?: string
  robot: { id: string; name: string; modelVersion: string }
  initialJoints: readonly number[]
  workpieces: readonly AssetInstance[]
  obstacles: readonly AssetInstance[]
  target: { position: Vec3; quaternion: Quat; baseFields: { x: number; y: number; z: number; yawDeg: number } }
  task: { activeWorkpieceId: string | null; waypoints?: readonly string[] }
  layout: {
    workbenchWidth: number
    conveyorOffset: readonly [number, number]
    conveyorYawDeg: number
    binOffset: readonly [number, number]
  }
  visibility: Readonly<Record<string, boolean>>
  /** 规划采样间隔；缺省 0.02 s（与 planner 默认值一致）。 */
  sampleInterval?: number
}

/**
 * 从规划请求生成后的真实场景状态创建快照。
 * 输入中的每个数组 / 对象都会复制，之后修改 useWorkcell 的响应式状态不会回写历史快照。
 */
export function createExperimentSnapshot(input: ExperimentSnapshotInput): ExperimentSnapshot {
  const sampleInterval =
    typeof input.sampleInterval === 'number' && Number.isFinite(input.sampleInterval) && input.sampleInterval > 0
      ? input.sampleInterval
      : DEFAULT_SAMPLE_INTERVAL
  const visibility: Record<string, boolean> = {}
  for (const [key, value] of Object.entries(input.visibility)) visibility[key] = Boolean(value)

  return {
    formatVersion: 'seekdelta.experiment/v1',
    capturedAt: input.capturedAt ?? new Date().toISOString(),
    captureStage: 'post-settle',
    robot: {
      id: input.robot.id,
      name: input.robot.name,
      modelVersion: input.robot.modelVersion,
      initialJoints: [...input.initialJoints],
    },
    workpieces: input.workpieces.map(snapshotAsset),
    obstacles: input.obstacles.map(snapshotAsset),
    target: {
      position: snapshotAssetTuple(input.target.position, 3) as [number, number, number],
      quaternion: snapshotAssetTuple(input.target.quaternion, 4) as [number, number, number, number],
      baseFields: {
        x: input.target.baseFields.x,
        y: input.target.baseFields.y,
        z: input.target.baseFields.z,
        yawDeg: input.target.baseFields.yawDeg,
      },
    },
    task: {
      activeWorkpieceId: input.task.activeWorkpieceId ?? null,
      motionRequirement: 'pick-and-place',
      waypoints: input.task.waypoints ? [...input.task.waypoints] : [...PICK_AND_PLACE_WAYPOINTS],
    },
    layout: {
      workbenchWidth: input.layout.workbenchWidth,
      conveyorOffset: [input.layout.conveyorOffset[0], input.layout.conveyorOffset[1]],
      conveyorYawDeg: input.layout.conveyorYawDeg,
      binOffset: [input.layout.binOffset[0], input.layout.binOffset[1]],
    },
    solver: {
      algorithm: 'DLS-IK + RRT-Connect',
      version: SOLVER_VERSION,
      randomSeed: SOLVER_RANDOM_SEED,
      searchBudget: { ...SOLVER_SEARCH_BUDGET },
      sampleInterval,
      errorThresholds: {
        positionM: SOLVER_ERROR_THRESHOLDS.positionM,
        orientationRad: SOLVER_ERROR_THRESHOLDS.orientationRad,
      },
    },
    validation: {
      collisionModel: VALIDATION_CONFIG.collisionModel,
      sampleInterval,
      midpointChecks: VALIDATION_CONFIG.midpointChecks,
    },
    visibility,
  }
}

export interface CreateOperationInput {
  kind: OperationKind
  objectId?: string
  details?: OperationDetails
  id?: string
  timestamp?: string
}

export function createOperationEntry(input: CreateOperationInput): OperationEntry {
  const entry: OperationEntry = {
    id: input.id ?? makeRecordId('op'),
    timestamp: input.timestamp ?? new Date().toISOString(),
    kind: input.kind,
    details: { ...(input.details ?? {}) },
  }
  if (input.objectId !== undefined) entry.objectId = input.objectId
  return entry
}

const MERGEABLE_OPERATION_KINDS: ReadonlySet<OperationKind> = new Set<OperationKind>([
  'asset.rotate',
  'target.update',
  'target.move',
  'robot.joint',
  'layout.width',
  'layout.move',
])

/**
 * 只有同类、同对象（必要时同字段 / 同关节 / 同轴 / 同动作）的连续输入才允许合并。
 * 返回 null 表示该记录不参与合并（离散操作、task.*、显隐等）。
 */
export function operationMergeSignature(entry: OperationEntry): string | null {
  if (!MERGEABLE_OPERATION_KINDS.has(entry.kind)) return null
  const details = entry.details
  const objectId = entry.objectId ?? ''
  switch (entry.kind) {
    case 'robot.joint':
      return `${entry.kind}|${objectId}|${String(details.joint ?? '')}`
    case 'target.update':
      return `${entry.kind}|${objectId}|${String(details.field ?? '')}`
    case 'asset.rotate':
      return `${entry.kind}|${objectId}|${String(details.axis ?? '')}`
    case 'layout.move':
      return `${entry.kind}|${objectId}|${String(details.action ?? '')}`
    default:
      return `${entry.kind}|${objectId}`
  }
}

/**
 * 合并同一次连续拖动 / 滚轮序列的详情：
 * - 保留最初的 from* / previous* 值，最终值取最新一条；
 * - asset.rotate 的 deltaDeg 累加，robot.joint 的 limited 做逻辑或。
 */
export function mergeOperationDetails(previous: OperationDetails, next: OperationDetails): OperationDetails {
  const merged: OperationDetails = { ...next }
  for (const [key, value] of Object.entries(previous)) {
    if (!(key in merged)) {
      merged[key] = value
      continue
    }
    if ((key.startsWith('from') || key.startsWith('previous')) && merged[key] !== value) {
      merged[key] = value
    }
  }
  if (typeof previous.deltaDeg === 'number' && typeof next.deltaDeg === 'number') {
    merged.deltaDeg = previous.deltaDeg + next.deltaDeg
  }
  if ('limited' in previous && 'limited' in next) {
    merged.limited = Boolean(previous.limited) || Boolean(next.limited)
  }
  return merged
}

export interface AppendOperationOptions {
  limit?: number
  mergeWindowMs?: number
}

/**
 * 返回新数组（新记录在前）：高于上限时丢弃最旧记录。
 * 最新记录与候选记录处于合并窗口内且签名一致时，保留最新值并更新该条记录的时间戳。
 */
export function appendOperationEntry(
  entries: readonly OperationEntry[],
  entry: OperationEntry,
  options: AppendOperationOptions = {},
): OperationEntry[] {
  const limit = Math.max(1, options.limit ?? MAX_OPERATION_LOGS)
  const windowMs = Math.max(0, options.mergeWindowMs ?? OPERATION_MERGE_WINDOW_MS)
  const candidate = cloneExperimentData(entry)
  const head = entries[0]
  if (head && windowMs > 0) {
    const signature = operationMergeSignature(head)
    const candidateTime = Date.parse(candidate.timestamp)
    const headTime = Date.parse(head.timestamp)
    if (
      signature !== null &&
      signature === operationMergeSignature(candidate) &&
      Number.isFinite(candidateTime) &&
      Number.isFinite(headTime) &&
      candidateTime >= headTime &&
      candidateTime - headTime <= windowMs
    ) {
      const merged: OperationEntry = {
        ...candidate,
        id: head.id,
        details: mergeOperationDetails(head.details, candidate.details),
      }
      return [merged, ...entries.slice(1)].slice(0, limit)
    }
  }
  return [candidate, ...entries].slice(0, limit)
}

export interface CreateSolveRunInput {
  id?: string
  runId: string
  createdAt?: string
  trigger: SolveTrigger
  status: SolveStatus
  failure: SolveFailure | null
  snapshot: ExperimentSnapshot
  performance: SolvePerformance
  sequence: CompiledSequence | null
  simulationEvents?: readonly SimulationEvent[]
  evaluation?: CandidateEvaluation | null
  motionPlan?: MotionPlan | null
}

/** 创建一条与调用方状态完全隔离的求解记录。 */
export function createSolveRun(input: CreateSolveRunInput): SolveRun {
  return cloneExperimentData({
    id: input.id ?? makeRecordId('run'),
    runId: input.runId,
    createdAt: input.createdAt ?? new Date().toISOString(),
    trigger: input.trigger,
    status: input.status,
    failure: input.failure ? { ...input.failure } : null,
    snapshot: input.snapshot,
    performance: { ...input.performance },
    sequence: input.sequence,
    simulationEvents: input.simulationEvents ? [...input.simulationEvents] : [],
    evaluation: input.evaluation ?? null,
    motionPlan: input.motionPlan ?? null,
  })
}

/** 返回新数组（新记录在前），最多保留 limit 条（默认 50）。 */
export function appendSolveRun(
  runs: readonly SolveRun[],
  run: SolveRun,
  limit: number = MAX_SOLVE_RUNS,
): SolveRun[] {
  return [cloneExperimentData(run), ...runs].slice(0, Math.max(1, limit))
}

export function createSimulationEvent(draft: SimulationEventDraft): SimulationEvent {
  const event: SimulationEvent = {
    id: makeRecordId('evt'),
    time: draft.time,
    kind: draft.kind,
  }
  if (draft.objectId !== undefined) event.objectId = draft.objectId
  if (draft.stepId !== undefined) event.stepId = draft.stepId
  return event
}

/**
 * 真实播放时间从 fromTime 前进到 toTime 时，按实际跨越的步骤切换生成事件。
 * 只返回步骤 / 夹爪 / 工件事件；task.start / pause / end 由播放状态机记录。
 * fromTime >= toTime 时返回空数组（seek / 回退绝不会伪造已执行事件）。
 */
export function derivePlaybackStepEvents(
  sequence: CompiledSequence,
  fromTime: number,
  toTime: number,
): SimulationEventDraft[] {
  if (!Number.isFinite(fromTime) || !Number.isFinite(toTime) || toTime <= fromTime) return []
  const events: SimulationEventDraft[] = []
  const workpieceId = sequence.workpieceId
  for (let index = 0; index < sequence.steps.length; index += 1) {
    const step = sequence.steps[index]
    const boundary = step.endTime
    if (boundary <= fromTime + 1e-9 || boundary > toTime + 1e-9) continue
    const next = sequence.steps[index + 1]
    const object = (): { objectId?: string } => (workpieceId ? { objectId: workpieceId } : {})
    if (
      next &&
      next.spec.kind === 'Gripper' &&
      next.spec.endWorkpieceState === 'gripped'
    ) {
      events.push({ time: boundary, kind: 'pick.reached', stepId: step.spec.id, ...object() })
    }
    if (step.spec.kind === 'Gripper' && step.spec.endWorkpieceState === 'gripped') {
      events.push({ time: boundary, kind: 'gripper.closed', stepId: step.spec.id, ...object() })
      events.push({ time: boundary, kind: 'workpiece.attached', stepId: step.spec.id, ...object() })
    }
    if (step.spec.kind === 'Gripper' && step.spec.endWorkpieceState === 'placed') {
      events.push({ time: boundary, kind: 'workpiece.released', stepId: step.spec.id, ...object() })
    }
  }
  return events
}

/** 完整实验 JSON（格式化、可下载）：输入快照、求解配置、结果、异常、性能与仿真事件。 */
export function serializeExperiment(run: SolveRun): string {
  return JSON.stringify(run, null, 2)
}

export interface ExperimentFailureCase {
  fixtureType: 'seekdelta.algorithm-case'
  formatVersion: 'seekdelta.failure-case/v1'
  runId: string
  createdAt: string
  trigger: SolveTrigger
  input: ExperimentSnapshot
  expectedFailure: { code: string; stage: string | null; detail: string; objectId: string | null }
  observed: { status: 'failure'; performance: SolvePerformance }
}

/**
 * 失败算法样例：包含真实输入快照与期望失败 code / stage。
 * 仅失败记录可导出；成功记录调用会抛出明确错误。
 */
export function serializeFailureCase(run: SolveRun): string {
  if (run.status !== 'failure' || !run.failure) {
    throw new Error(`serializeFailureCase 仅适用于失败求解记录：${run.runId} 为成功记录，无法生成失败样例`)
  }
  const fixture: ExperimentFailureCase = {
    fixtureType: 'seekdelta.algorithm-case',
    formatVersion: 'seekdelta.failure-case/v1',
    runId: run.runId,
    createdAt: run.createdAt,
    trigger: run.trigger,
    input: cloneExperimentData(run.snapshot),
    expectedFailure: {
      code: run.failure.code,
      stage: run.failure.stage ?? null,
      detail: run.failure.detail,
      objectId: run.failure.objectId ?? null,
    },
    observed: {
      status: 'failure',
      performance: cloneExperimentData(run.performance),
    },
  }
  return JSON.stringify(fixture, null, 2)
}
