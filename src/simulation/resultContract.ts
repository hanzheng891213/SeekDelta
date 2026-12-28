import type { Pose, Quat, Vec3 } from '../domain/math'
import type { CompiledSequence, MotionPhase, SequenceSample, WorkpieceState } from '../domain/motion'

/**
 * V0.1-6 最小结果契约：候选生成 / 约束验证 / 正常执行许可 / 诊断回放资格四层分离。
 *
 * 本文件只包含普通、可 JSON 序列化的数据与纯函数，不依赖 Vue、Three.js 渲染对象，
 * 也不读取任何全局状态。所有数值字段在写入诊断时都必须转换为有限数或 null。
 *
 * 语义边界（见 docs/项目定位与验证架构.md 第 3 节、V0.1 计划书 V0.1-6）：
 * - `generation === 'complete'` 只表示存在完整的 CompiledSequence，不表示验证通过。
 * - `validation.status === 'passed'` 只在完整候选上有效；未验证（not-validated）不等于通过。
 * - 正常执行许可（`permit.normalExecution`）当且仅当完整生成、验证通过、candidateId 对齐、
 *   验证覆盖全部候选样本且没有结构化 violations 时为 true；其余一律为 false。
 * - 诊断回放资格（`replay.eligibility`）由“实际保留了什么证据”决定：完整候选 → full-candidate，
 *   只有部分样本 → partial-samples，没有 → none。回放资格不等于执行许可。
 * - 完整但验证失败的候选保留原候选与原样本，允许 full-candidate 诊断回放，但不得执行。
 * - 有限种子 / 迭代 / RRT 预算内未找到只能表述为“当前规划条件下未找到”；只有解析几何上界、
 *   显式几何预判等明确依据才允许写“几何不可达”。
 */

export const RESULT_CONTRACT_VERSION = 'seekdelta.v01.result-contract/1' as const

export type GenerationStatus = 'complete' | 'partial' | 'none'
export type ValidationStatus = 'passed' | 'failed' | 'incomplete' | 'not-validated'
export type DiagnosticReplayEligibility = 'full-candidate' | 'partial-samples' | 'none'

/** 候选来源。`diagnostic-fixture` 必须显式披露截断/构造过程，不得冒充规划器实际输出。 */
export type CandidateSource = 'auto-planner' | 'manual' | 'diagnostic-fixture' | 'imported' | 'unknown'

/**
 * 正式失败分类。`pick-unreachable` / `place-unreachable` 等粗码不是正式分类。
 *
 * legacy PlanFailureCode → 正式分类的映射（只有带结构化 diagnostics 时才能精确细分）：
 * - invalid-start / invalid-target / no-workpiece / workpiece-not-upright / target-unsupported /
 *   target-collision / start-collision / 起始 joint-limit → input-invalid；
 * - validation-failed → candidate-validation-failed（保留 candidate + validation）；
 * - pick-unreachable / place-unreachable → 旧粗码合并了 geometric-unreachable、ik-not-converged、
 *   ik-collision-blocked 三种原因，必须读 diagnostics.geometric / diagnostics.ik / diagnostics.ikAttempts
 *   才能细分；只有旧 code/detail、没有 diagnostics 时只能标 unknown，绝不猜成不可达；
 * - path-blocked → 旧粗码合并了 search-budget-exhausted（RRT 预算耗尽）与 other（端点碰撞等），
 *   必须读 diagnostics.search 才能细分；
 * - moveL-failed → ik-not-converged（编译阶段连续逆解；IK 显式几何预判时 geometric-unreachable）；
 * - no-safe-approach / 编译期 joint-limit / 空路径等 → other（见 diagnostics.phase/reason）；
 * - 其余 legacy 码 → unknown / input-invalid，按 failureDiagnosticsFromLegacy 兜底。
 */
export type FailureCategory =
  | 'input-invalid'
  | 'geometric-unreachable'
  | 'ik-not-converged'
  | 'ik-collision-blocked'
  | 'search-budget-exhausted'
  | 'candidate-validation-failed'
  | 'partial-candidate'
  | 'other'
  | 'unknown'

export type FailurePhase =
  | 'input'
  | 'start-state'
  | 'ik-solve'
  | 'collision-screening'
  | 'path-search'
  | 'candidate-compile'
  | 'candidate-validation'
  | 'diagnostic-fixture'
  | 'unknown'

export type ValidationViolationCode =
  | 'collision'
  | 'joint-limits'
  | 'invalid-joints'
  | 'missing-carried-attachment'
  | 'sequence-empty'
  | 'missing-active-workpiece'
  /** V2.0 G09：放置后的支撑接触违反（过量穿透等）；合法支撑接触只记 notes，不记 violation。 */
  | 'support-contact'

export type ValidationPhaseName = 'beforeGrip' | 'carry' | 'afterRelease' | 'final' | 'unknown'

/** 相关对象引用（工件、障碍、目标、被拒碰撞对象等）。 */
export interface RelatedObjectRef {
  id: string
  kind: string | null
  role: string | null
}

export interface RejectedPair {
  source: string
  targetId: string
  targetKind: string
  count: number | null
}

export interface RejectedCandidateSummary {
  kind: 'ik-collision' | 'ik-not-converged' | 'segment-collision' | 'search-budget' | 'unknown'
  stage: string
  poseKind: string | null
  seedIndex: number | null
  iterations: number | null
  positionError: number | null
  orientationError: number | null
  joints: number[] | null
  hits: Array<{ source: string; targetId: string; targetKind: string }>
  detail: string
}

export type LastJointsSource =
  | 'ik-result'
  | 'clamped-seed-at-zero-iterations'
  | 'rejected-converged-solution'
  | 'unavailable'

/** 单次 solveAtPose 家族的 IK 终态诊断；`status === 'solved'` 且 outcome='collision-rejected' 表示收敛但被碰撞排除。 */
export interface IkDiagnostic {
  stage: string
  poseKind: string | null
  status: string
  reason: string
  outcome: 'converged' | 'collision-rejected' | 'not-converged' | 'geometrically-unreachable' | 'invalid-input' | 'unknown'
  iterations: number | null
  positionError: number | null
  orientationError: number | null
  seedsTried: number | null
  seedCount: number | null
  usedSeedIndex: number | null
  maxIterations: number | null
  lastJoints: number[] | null
  lastJointsSource: LastJointsSource
  convergedButBlocked: number
  rejectedPairs: RejectedPair[]
  rejectedCandidateCount: number
  rejectedCandidates: RejectedCandidateSummary[]
}

export interface IkStatusReasonCount {
  status: string
  reason: string
  count: number
}

export interface IkAttemptsSummary {
  total: number
  convergedButBlocked: number
  byStatusReason: IkStatusReasonCount[]
  rejectedPairCounts: RejectedPair[]
  maxIterations: number | null
}

/** RRT-Connect / 路径搜索诊断。actualIterations 为实际执行的循环次数；预算耗尽时等于 configuredBudget。 */
export interface SearchDiagnostic {
  stage: string
  route: 'approach' | 'transit' | 'return' | 'manual' | 'unknown'
  algorithm: 'RRT-Connect'
  seed: number
  seedHex: string
  configuredBudget: number
  actualIterations: number
  nodesTreeA: number
  nodesTreeB: number
  directPathAvailable: boolean
  viaHomeRequested: boolean
  viaHomeAvailable: boolean
  outcome: 'direct-path' | 'via-home' | 'rrt-path' | 'budget-exhausted' | 'start-or-goal-not-free'
  budgetExhausted: boolean
  shortcutAttempts: number
  stepSizeRad: number
  searchMaxRadStep: number
  note: string
}

/** 解析几何上界证据（只对满足该链结构前提的 6R / 6R WIDE 给出）。 */
export interface GeometricReachEvidence {
  kind: 'shoulder-to-wrist-center-upper-bound'
  basis: 'analytic-upper-bound'
  robotId: string
  requiredReachM: number
  maxReachM: number
  marginM: number
  targetBaseFrame: Vec3
  wristCenterBaseFrame: Vec3
  shoulderBaseFrame: Vec3
  formula: string
  note: string
}

export interface FailureDiagnostics {
  category: FailureCategory
  phase: FailurePhase
  /** 详细失败阶段（沿用 legacy stage 或求解阶段标签）。 */
  stage: string
  /** 机器可读原因。 */
  reason: string
  /** 对外措辞：有限预算下未找到使用“当前规划条件下未找到”，不写“不存在/不可达”。 */
  wording: string
  relatedObjects: RelatedObjectRef[]
  ik: IkDiagnostic | null
  ikAttempts: IkAttemptsSummary | null
  search: SearchDiagnostic | null
  searchAttempts: SearchDiagnostic[]
  geometric: GeometricReachEvidence | null
  rejectedCandidates: RejectedCandidateSummary[]
  rejectedCandidateCount: number
  convergedButBlocked: number
  notes: string[]
}

export interface CandidateProvenance {
  /** 候选从何而来（规划器调用、手动构造、截断夹具等）。 */
  origin: string
  /** 构造/变换过程；诊断夹具必须在这里披露。 */
  construction: string
  /** 是否在生成后被修改（例如只读校验场景叠加障碍不属于修改候选，应保持 false 并在 notes 说明）。 */
  modifiedAfterGeneration: boolean
  derivedFromCandidateId: string | null
  notes: string[]
}

export interface PartialLastValidPose {
  sampleIndex: number
  time: number
  stepIndex: number
  stepId: string | null
  phase: MotionPhase
  joints: number[]
  tcp: Pose
  aperture: number
  workpiece: WorkpieceState
}

export interface PartialCandidateRecord {
  /** 仅部分样本（普通数组，不是 CompiledSequence）。 */
  samples: SequenceSample[]
  lastValidPose: PartialLastValidPose | null
  /** 原完整序列中第一个未保留样本的下标；也等于已保留样本数。 */
  failureIndex: number | null
  /** 最后一个有效样本的时间。 */
  failureAtTime: number | null
  /** 第一个缺失样本在原序列中的时间（若已知）。 */
  nextMissingTime: number | null
  nextMissingStepId: string | null
  note: string | null
}

/** V2.0：编译中断的指令 / 帧位置；null 表示该阶段未知，不能用 0 或猜测填充。 */
export interface GenerationInterruption {
  commandId: string | null
  commandIndex: number | null
  frame: number | null
  frames: number | null
}

export interface CandidateRecord {
  id: string
  source: CandidateSource
  generation: GenerationStatus
  /** 仅 generation === 'complete' 时非 null；partial / none 时绝对不得伪填完整序列。 */
  sequence: CompiledSequence | null
  partial: PartialCandidateRecord | null
  /** 仅生成阶段失败的诊断（none / partial）。完整候选的验证失败由 ValidationRecord 表达。 */
  failure: FailureDiagnostics | null
  provenance: CandidateProvenance
  /** 仅编译中断（partial / none）时有值；完整候选与非编译失败不填充。 */
  interruption?: GenerationInterruption | null
}

export interface ValidationCheckConfig {
  validator: 'validateCompiledSequence'
  robotId: string
  sequenceId: string
  sampleInterval: number | null
  samplesChecked: number
  substepsChecked: number
  /** 是否实际执行了相邻样本中点（子步）细扫。 */
  midpointChecks: boolean
  adaptiveSubsteps: boolean
  maxSubstepAngleRad: number
  maxSubstepLinearM: number
  contactToleranceM: number
  collisionModel: string
  jointLimitsChecked: boolean
  activeWorkpieceId: string | null
  assetIds: string[]
  staticColliderIds: string[]
  target: { position: Vec3; quaternion: Quat } | null
  notes: string[]
  /** V2.0-2B 接触规则版本（旧记录可缺省）。 */
  contactRulesVersion?: string
}

/** 规则允许的接触聚合：与 violations 分开记录，含测量值、容差与判定依据。 */
export interface AcceptedContactSummary {
  ruleId: string
  ruleVersion: string
  phase: ValidationPhaseName
  source: string
  targetId: string
  targetKind: string | null
  count: number
  maxPenetrationM: number
  toleranceM: number
  basis: string
  stepIds: string[]
  firstTime: number
  lastTime: number
}

/** 结构化违反记录：对象对、样本/子步、stepId、时间、阶段与诊断均可定位。 */
export interface ValidationViolation {
  code: ValidationViolationCode
  source: string | null
  targetId: string | null
  targetKind: string | null
  /** 分类/碰撞上下文使用的 step 下标（子步取右侧样本所属 step，向后兼容既有语义）。 */
  stepIndex: number
  stepId: string | null
  /** 直接样本校验时为该样本下标；子步校验时为左侧相邻样本下标。 */
  sampleIndex: number | null
  nextSampleIndex: number | null
  /** 子步序号 1..substeps-1；直接样本校验为 null。 */
  substep: number | null
  substeps: number | null
  ratio: number | null
  /** 违反发生的模拟时间：样本时刻或按 ratio 插值得到的子步时刻。 */
  time: number
  intervalStartTime: number
  intervalEndTime: number
  /** 轨迹阶段（approach / grasp / transport / place / return）。 */
  phase: MotionPhase | null
  /** 校验器按抓取前 / 夹持 / 释放后 / 最终阶段采用的碰撞上下文。 */
  validationPhase: ValidationPhaseName
  diagnostic: string
}

/** 由连续违反记录聚合的定位事件；时间是“检测到违反的样本时刻区间”，不是连续时间精确起止。 */
export interface ValidationEvent {
  id: string
  kind: ValidationViolationCode
  source: string | null
  targetId: string | null
  targetKind: string | null
  stepId: string | null
  stepIndex: number
  fromSampleIndex: number | null
  toSampleIndex: number | null
  firstTime: number
  lastTime: number
  violationCount: number
  sampleKind: 'sample' | 'substep'
  phases: MotionPhase[]
  validationPhases: ValidationPhaseName[]
  label: string
  note: string
}

export interface ValidationRecord {
  candidateId: string
  status: ValidationStatus
  /** legacy 失败摘要（最多 15 条，仅供兼容展示）；结构化 violations 才是完整证据。 */
  failures: string[]
  detail: string
  /** 实际校验的样本数（未验证 / 不完整校验为 0）。 */
  samples: number
  substeps: number
  violations: ValidationViolation[]
  events: ValidationEvent[]
  checks: ValidationCheckConfig | null
  note: string | null
  /** V2.0-2B：被规则判定为合法的接触（与 violations 分开）；旧记录可缺省。 */
  acceptedContacts?: AcceptedContactSummary[]
}

/** planner.validateCompiledSequence 的返回结构；原有 ok/failures/samples/substeps/detail 保留。 */
export interface CompiledValidationResult {
  ok: boolean
  failures: string[]
  samples: number
  substeps: number
  detail: string
  violations: ValidationViolation[]
  events: ValidationEvent[]
  checks: ValidationCheckConfig
  acceptedContacts?: AcceptedContactSummary[]
}

export interface ExecutionPermit {
  normalExecution: boolean
  reason: string
}

export interface DiagnosticReplay {
  eligibility: DiagnosticReplayEligibility
  reason: string
}

export interface EvaluationInvariantIssue {
  code: string
  message: string
}

export interface CandidateEvaluation {
  contract: typeof RESULT_CONTRACT_VERSION
  candidate: CandidateRecord
  validation: ValidationRecord
  permit: ExecutionPermit
  replay: DiagnosticReplay
  /** createEvaluation 构造时发现的契约不一致（正常结果应为空数组）。 */
  issues: EvaluationInvariantIssue[]
}

/* -------------------------------------------------------------------------- */
/* 纯工具                                                                      */
/* -------------------------------------------------------------------------- */

/** 非有限数、null、undefined 一律转为 null，保证 JSON 中不出现 Infinity / NaN。 */
export function finiteOrNull(value: number | null | undefined): number | null {
  return typeof value === 'number' && Number.isFinite(value) ? value : null
}

function canonicalize(value: unknown): unknown {
  if (Array.isArray(value)) return value.map(canonicalize)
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

/** 键排序后的稳定 JSON 文本，用于内容哈希，不用于展示大对象。 */
export function stableStringify(value: unknown): string {
  return JSON.stringify(canonicalize(value))
}

/** 确定性 FNV-1a 64-bit 哈希（Node 与浏览器均可用，不依赖 crypto）。 */
export function fnv1a64(text: string): string {
  let hash = 0xcbf29ce484222325n
  for (let index = 0; index < text.length; index += 1) {
    hash ^= BigInt(text.charCodeAt(index))
    hash = (hash * 0x100000001b3n) & 0xffffffffffffffffn
  }
  return hash.toString(16).padStart(16, '0')
}

export function hashValue(value: unknown): string {
  return fnv1a64(stableStringify(value))
}

/** 完整候选内容哈希：身份随样本内容变化，重复运行一致。 */
export function hashCompiledSequence(sequence: CompiledSequence): string {
  return fnv1a64(JSON.stringify(sequence))
}

/** 候选证据哈希：完整候选为完整序列哈希，部分候选为部分样本哈希，无候选为 null。 */
export function hashCandidateEvidence(candidate: CandidateRecord): string | null {
  if (candidate.generation === 'complete' && candidate.sequence) return hashCompiledSequence(candidate.sequence)
  if (candidate.generation === 'partial' && candidate.partial) {
    return hashValue({ samples: candidate.partial.samples, failureIndex: candidate.partial.failureIndex })
  }
  return null
}

/** 扫描非有限数（NaN / ±Infinity），返回其路径；用于契约测试与证据脚本。 */
export function findNonFiniteNumbers(value: unknown, path = '$'): string[] {
  if (typeof value === 'number') return Number.isFinite(value) ? [] : [path]
  if (Array.isArray(value)) {
    return value.flatMap((item, index) => findNonFiniteNumbers(item, `${path}[${index}]`))
  }
  if (value && typeof value === 'object') {
    return Object.entries(value as Record<string, unknown>).flatMap(([key, item]) =>
      findNonFiniteNumbers(item, `${path}.${key}`),
    )
  }
  return []
}

function makeIssue(code: string, message: string): EvaluationInvariantIssue {
  return { code, message }
}

function cloneViolation(violation: ValidationViolation): ValidationViolation {
  return {
    ...violation,
    source: violation.source,
    targetId: violation.targetId,
    targetKind: violation.targetKind,
    stepId: violation.stepId,
    phase: violation.phase,
  }
}

/* -------------------------------------------------------------------------- */
/* 验证记录构造                                                                */
/* -------------------------------------------------------------------------- */

export function validationStatusFromResult(result: Pick<CompiledValidationResult, 'ok' | 'samples'>): ValidationStatus {
  if (result.ok) return 'passed'
  return result.samples > 0 ? 'failed' : 'incomplete'
}

/**
 * 从真实验证器结果构造结构化验证记录。`status` 不取单一 ok：ok=true 才 passed；
 * ok=false 且确实检查过样本为 failed；没有检查到任何样本（空序列、缺活动工件等）为 incomplete。
 * 这里不修改传入的 result 或其 violations。
 */
export function validationRecordFromResult(
  candidateId: string,
  result: CompiledValidationResult,
  note: string | null = null,
): ValidationRecord {
  const status = validationStatusFromResult(result)
  return {
    candidateId,
    status,
    failures: [...result.failures],
    detail: result.detail,
    samples: result.samples,
    substeps: result.substeps,
    violations: result.violations.map(cloneViolation),
    events: result.events.map((event) => ({
      ...event,
      phases: [...event.phases],
      validationPhases: [...event.validationPhases],
    })),
    checks: result.checks
      ? {
          ...result.checks,
          assetIds: [...result.checks.assetIds],
          staticColliderIds: [...result.checks.staticColliderIds],
          target: result.checks.target
            ? { position: [...result.checks.target.position] as Vec3, quaternion: [...result.checks.target.quaternion] as Quat }
            : null,
          notes: [...result.checks.notes],
        }
      : null,
    ...(result.acceptedContacts
      ? {
          acceptedContacts: result.acceptedContacts.map((contact) => ({
            ...contact,
            stepIds: [...contact.stepIds],
          })),
        }
      : {}),
    note:
      result.ok || note !== null
        ? note
        : status === 'incomplete'
          ? '未检查到任何样本（候选不完整或缺少校验所需对象）；验证未完成，不得视为通过。'
          : null,
  }
}

export function notValidatedRecord(
  candidateId: string,
  status: 'not-validated' | 'incomplete',
  note: string,
): ValidationRecord {
  return {
    candidateId,
    status,
    failures: [],
    detail: note,
    samples: 0,
    substeps: 0,
    violations: [],
    events: [],
    checks: null,
    note,
  }
}

/* -------------------------------------------------------------------------- */
/* 违反记录聚合                                                                */
/* -------------------------------------------------------------------------- */

/**
 * 把连续命中聚合为可定位事件：同一违反类别、同一对象对、同一 step、相邻样本/子步。
 * 连续时间精确起止不可得，这里只表达“检测到违反的首末样本时刻”。
 */
export function aggregateValidationEvents(violations: readonly ValidationViolation[]): ValidationEvent[] {
  const ordered = [...violations].sort((a, b) => {
    const aSample = a.sampleIndex ?? -1
    const bSample = b.sampleIndex ?? -1
    if (aSample !== bSample) return aSample - bSample
    const aSub = a.substep ?? 0
    const bSub = b.substep ?? 0
    if (aSub !== bSub) return aSub - bSub
    return a.time - b.time
  })
  const events: ValidationEvent[] = []
  // 子步事件的合并游标：仅在一次 aggregateValidationEvents 调用内使用。
  const cursors = new Map<ValidationEvent, { fromSample: number; toSample: number; lastSubstep: number }>()
  for (const violation of ordered) {
    const last = events[events.length - 1]
    const kind: ValidationEvent['sampleKind'] = violation.substep === null ? 'sample' : 'substep'
    let merge = false
    if (
      last &&
      last.sampleKind === kind &&
      last.kind === violation.code &&
      last.source === violation.source &&
      last.targetId === violation.targetId &&
      last.targetKind === violation.targetKind &&
      last.stepId === violation.stepId
    ) {
      if (kind === 'sample') {
        merge =
          violation.sampleIndex !== null &&
          last.toSampleIndex !== null &&
          violation.sampleIndex === last.toSampleIndex + 1
      } else if (violation.sampleIndex !== null && violation.substep !== null) {
        const cursor = cursors.get(last)
        if (cursor) {
          const sameInterval =
            violation.sampleIndex === cursor.fromSample && violation.substep === cursor.lastSubstep + 1
          const nextInterval = violation.sampleIndex === cursor.toSample && violation.substep === 1
          merge = sameInterval || nextInterval
        }
      }
    }
    if (merge && last) {
      last.violationCount += 1
      if (violation.sampleIndex !== null) {
        last.fromSampleIndex = last.fromSampleIndex === null ? violation.sampleIndex : Math.min(last.fromSampleIndex, violation.sampleIndex)
      }
      if (violation.nextSampleIndex !== null) {
        last.toSampleIndex = last.toSampleIndex === null ? violation.nextSampleIndex : Math.max(last.toSampleIndex, violation.nextSampleIndex)
      }
      last.lastTime = Math.max(last.lastTime, violation.time)
      if (violation.phase !== null && !last.phases.includes(violation.phase)) last.phases.push(violation.phase)
      if (!last.validationPhases.includes(violation.validationPhase)) last.validationPhases.push(violation.validationPhase)
      if (kind === 'substep' && violation.sampleIndex !== null && violation.substep !== null) {
        const cursor = cursors.get(last)
        if (cursor) {
          cursor.fromSample = violation.sampleIndex
          cursor.toSample = violation.nextSampleIndex ?? violation.sampleIndex
          cursor.lastSubstep = violation.substep
        }
      }
      continue
    }
    const event: ValidationEvent = {
      id: `EV-${String(events.length + 1).padStart(2, '0')}`,
      kind: violation.code,
      source: violation.source,
      targetId: violation.targetId,
      targetKind: violation.targetKind,
      stepId: violation.stepId,
      stepIndex: violation.stepIndex,
      fromSampleIndex: violation.sampleIndex ?? violation.nextSampleIndex,
      toSampleIndex: violation.nextSampleIndex ?? violation.sampleIndex,
      firstTime: violation.time,
      lastTime: violation.time,
      violationCount: 1,
      sampleKind: kind,
      phases: violation.phase === null ? [] : [violation.phase],
      validationPhases: [violation.validationPhase],
      label: '',
      note: '检测到违反约束的首末样本时刻区间（采样离散观测，不代表连续时间精确起止）。',
    }
    if (kind === 'substep' && violation.sampleIndex !== null && violation.substep !== null) {
      cursors.set(event, {
        fromSample: violation.sampleIndex,
        toSample: violation.nextSampleIndex ?? violation.sampleIndex,
        lastSubstep: violation.substep,
      })
    }
    events.push(event)
  }
  for (const event of events) {
    event.label = `${event.kind}: ${event.source ?? '—'}×${event.targetId ?? '—'}${event.targetKind ? ` (${event.targetKind})` : ''} @ ${event.stepId ?? 'step?'}；样本 ${event.fromSampleIndex ?? '—'}–${event.toSampleIndex ?? '—'}；t=${event.firstTime.toFixed(3)}–${event.lastTime.toFixed(3)} s；${event.violationCount} 条`
  }
  return events
}

/* -------------------------------------------------------------------------- */
/* 候选记录构造                                                                */
/* -------------------------------------------------------------------------- */

export interface CompleteCandidateOptions {
  id?: string
  source?: CandidateSource
  provenance?: Partial<CandidateProvenance>
}

/** 由完整 CompiledSequence 构造候选记录；默认身份由样本内容哈希确定。 */
export function createCompleteCandidate(
  sequence: CompiledSequence,
  options: CompleteCandidateOptions = {},
): CandidateRecord {
  const source = options.source ?? 'unknown'
  const hash = hashCompiledSequence(sequence)
  const id = options.id ?? `candidate:${source}:${hash.slice(0, 16)}`
  const provenance: CandidateProvenance = {
    origin: options.provenance?.origin ?? '未声明的 CompiledSequence 输入',
    construction:
      options.provenance?.construction ?? '由完整 CompiledSequence 直接构造候选记录；未声明额外变换。',
    modifiedAfterGeneration: options.provenance?.modifiedAfterGeneration ?? false,
    derivedFromCandidateId: options.provenance?.derivedFromCandidateId ?? null,
    notes: [...(options.provenance?.notes ?? [])],
  }
  return {
    id,
    source,
    generation: 'complete',
    sequence,
    partial: null,
    failure: null,
    provenance,
  }
}

export interface TruncatedFixtureOptions {
  /** 保留前 N 个样本（1 <= N < 原样本数）；截断位置即第一个缺失样本下标。 */
  cutIndex: number
  sourceCandidateId?: string | null
  id?: string
  note?: string
}

/**
 * 从真实完整轨迹截断构造“部分候选”诊断夹具。
 * 明确标记 source='diagnostic-fixture'、generation='partial'、sequence=null，
 * 仅保留前 cutIndex 个样本与最后有效姿态，不冒充规划器输出。
 */
export function createTruncatedDiagnosticFixture(
  sourceSequence: CompiledSequence,
  options: TruncatedFixtureOptions,
): CandidateRecord {
  const total = sourceSequence.samples.length
  if (!Number.isInteger(options.cutIndex) || options.cutIndex <= 0 || options.cutIndex >= total) {
    throw new Error(`cutIndex 必须为 1..${total - 1} 的整数，收到 ${options.cutIndex}`)
  }
  const cutIndex = options.cutIndex
  const samples = structuredClone(sourceSequence.samples.slice(0, cutIndex))
  const lastSample = samples[samples.length - 1]
  const lastStepId = sourceSequence.steps[lastSample.stepIndex]?.spec.id ?? null
  const missing = sourceSequence.samples[cutIndex]
  const missingStepId = sourceSequence.steps[missing.stepIndex]?.spec.id ?? null
  const lastValidPose: PartialLastValidPose = {
    sampleIndex: cutIndex - 1,
    time: lastSample.time,
    stepIndex: lastSample.stepIndex,
    stepId: lastStepId,
    phase: lastSample.phase,
    joints: [...lastSample.joints],
    tcp: { position: [...lastSample.tcp.position] as Vec3, quaternion: [...lastSample.tcp.quaternion] as Quat },
    aperture: lastSample.aperture,
    workpiece: lastSample.workpiece,
  }
  const note =
    options.note ??
    `诊断夹具：由完整轨迹（${total} 个样本）在第 ${cutIndex} 个样本处截断，保留前 ${cutIndex} 个样本；剩余 ${total - cutIndex} 个样本未保留、无法判定。`
  const id = options.id ?? `candidate:diagnostic-fixture:partial-${cutIndex}-of-${total}:${fnv1a64(JSON.stringify(samples)).slice(0, 12)}`
  const failure: FailureDiagnostics = {
    category: 'partial-candidate',
    phase: 'diagnostic-fixture',
    stage: `truncated-before-sample-${cutIndex}`,
    reason: 'diagnostic-fixture-truncated',
    wording: '仅有部分样本；剩余区间未完成、无法判定，不构成完整候选。',
    relatedObjects: [],
    ik: null,
    ikAttempts: null,
    search: null,
    searchAttempts: [],
    geometric: null,
    rejectedCandidates: [],
    rejectedCandidateCount: 0,
    convergedButBlocked: 0,
    notes: [
      '该部分候选不是规划器实际输出：由真实完整轨迹显式截断得到，用于验证 partial 边界与诊断回放资格。',
      `截断位置：样本下标 ${cutIndex}（原 step=${missing.stepIndex}，${missingStepId ?? 'step?'}，t=${missing.time.toFixed(3)} s）。`,
    ],
  }
  return {
    id,
    source: 'diagnostic-fixture',
    generation: 'partial',
    sequence: null,
    partial: {
      samples,
      lastValidPose,
      failureIndex: cutIndex,
      failureAtTime: lastSample.time,
      nextMissingTime: missing.time,
      nextMissingStepId: missingStepId,
      note,
    },
    failure,
    provenance: {
      origin: `diagnostic-fixture derived from real complete candidate ${options.sourceCandidateId ?? '(id not supplied)'}`,
      construction: `从真实完整轨迹截断：保留前 ${cutIndex}/${total} 个样本，丢弃其余样本；未改样本数值，未生成任何完整序列。`,
      modifiedAfterGeneration: true,
      derivedFromCandidateId: options.sourceCandidateId ?? null,
      notes: [
        'diagnostic-fixture：不冒充 auto-planner 输出。',
        '保留样本来自真实规划器编译结果；sequence 字段为 null，仅 partial.samples 保存部分证据。',
      ],
    },
  }
}

function legacyCategoryForCode(code: string): { category: FailureCategory; phase: FailurePhase } {
  switch (code) {
    case 'validation-failed':
      return { category: 'candidate-validation-failed', phase: 'candidate-validation' }
    case 'invalid-start':
    case 'invalid-target':
    case 'no-workpiece':
    case 'workpiece-not-upright':
    case 'target-unsupported':
    case 'target-collision':
    case 'start-collision':
      return { category: 'input-invalid', phase: 'input' }
    case 'moveL-failed':
      return { category: 'ik-not-converged', phase: 'candidate-compile' }
    default:
      return { category: 'unknown', phase: 'unknown' }
  }
}

export interface LegacyFailureLike {
  code: string
  detail?: string
  stage?: string
  objectId?: string
  category?: FailureCategory
  diagnostics?: FailureDiagnostics | null
}

/**
 * 兼容旧 PlanFailure（无 diagnostics）的兜底分类。
 * pick-unreachable / place-unreachable / path-blocked 旧粗码没有足够信息，只能标为 unknown，绝不猜成不可达。
 */
export function failureDiagnosticsFromLegacy(failure: LegacyFailureLike): FailureDiagnostics {
  if (failure.diagnostics) return failure.diagnostics
  const mapped = legacyCategoryForCode(failure.code)
  const coarseNote =
    failure.code === 'pick-unreachable' ||
    failure.code === 'place-unreachable' ||
    failure.code === 'path-blocked'
      ? ['旧粗码缺少结构化诊断：IK 未收敛、碰撞排除与几何超界无法从此字段区分，正式分类保持 unknown。']
      : []
  return {
    category: failure.category ?? mapped.category,
    phase: mapped.phase,
    stage: failure.stage ?? 'unknown',
    reason: failure.code,
    wording:
      mapped.category === 'candidate-validation-failed'
        ? '完整候选已生成但验证失败；保留原候选，禁止正常执行。'
        : mapped.category === 'unknown'
          ? '当前规划条件下未找到可行解（旧粗码未细分原因，不构成全局无解证明）。'
          : '输入或前置条件无效，未进入候选生成。',
    relatedObjects: failure.objectId
      ? [{ id: failure.objectId, kind: null, role: 'object' }]
      : [],
    ik: null,
    ikAttempts: null,
    search: null,
    searchAttempts: [],
    geometric: null,
    rejectedCandidates: [],
    rejectedCandidateCount: 0,
    convergedButBlocked: 0,
    notes: coarseNote,
  }
}

export interface FailureCandidateOptions {
  id?: string
  source?: CandidateSource
  provenance?: Partial<CandidateProvenance>
}

/**
 * 构造“无完整候选”的候选记录：generation='none'、sequence=null、无 partial 样本、无部分轨迹伪装。
 * 仅保留失败诊断与 provenance。`simulate` 对失败 PlanResult 也走此路径。
 */
export function createFailedCandidate(
  failure: FailureDiagnostics,
  options: FailureCandidateOptions = {},
): CandidateRecord {
  const source = options.source ?? 'unknown'
  const id = options.id ?? `candidate:failed:${hashValue({ source, category: failure.category, reason: failure.reason, stage: failure.stage, detail: failure.wording })}`
  return {
    id,
    source,
    generation: 'none',
    sequence: null,
    partial: null,
    failure,
    provenance: {
      origin: options.provenance?.origin ?? '候选生成失败（未得到完整候选）',
      construction: options.provenance?.construction ?? '仅记录失败阶段、原因分类与求解诊断；不生成任何轨迹样本。',
      modifiedAfterGeneration: false,
      derivedFromCandidateId: options.provenance?.derivedFromCandidateId ?? null,
      notes: [...(options.provenance?.notes ?? [])],
    },
  }
}

/* -------------------------------------------------------------------------- */
/* 契约硬规则                                                                  */
/* -------------------------------------------------------------------------- */

function candidateSampleCount(candidate: CandidateRecord): number {
  if (candidate.generation === 'complete') return candidate.sequence?.samples.length ?? 0
  if (candidate.generation === 'partial') return candidate.partial?.samples.length ?? 0
  return 0
}

/** 检查候选 / 验证记录之间的结构一致性与硬规则；返回问题列表（空数组表示一致）。 */
export function inspectConsistency(candidate: CandidateRecord, validation: ValidationRecord): EvaluationInvariantIssue[] {
  const issues: EvaluationInvariantIssue[] = []
  const sequence = candidate.sequence
  const completeSamples = sequence?.samples.length ?? 0
  const partialSamples = candidate.partial?.samples.length ?? 0
  const candidateSamples = candidateSampleCount(candidate)

  if (candidate.generation === 'complete') {
    if (sequence === null) issues.push(makeIssue('complete-without-sequence', 'generation=complete 但 sequence 为 null。'))
    else if (completeSamples === 0) issues.push(makeIssue('complete-without-samples', '完整候选不含任何样本，不能作为可回放/可执行的完整候选。'))
    if (candidate.failure !== null) issues.push(makeIssue('complete-candidate-with-failure', '完整候选不应携带生成失败诊断；验证失败由 ValidationRecord 表达。'))
    if (candidate.partial !== null && partialSamples > 0) issues.push(makeIssue('complete-candidate-with-partial-samples', '完整候选同时携带 partial 样本，证据层级冲突。'))
  } else if (candidate.generation === 'partial') {
    if (sequence !== null) issues.push(makeIssue('noncomplete-candidate-with-sequence', 'generation=partial 时不得携带完整 CompiledSequence。'))
    if (partialSamples === 0) issues.push(makeIssue('partial-without-samples', 'generation=partial 但没有保留任何部分样本。'))
    if (candidate.failure === null) issues.push(makeIssue('partial-without-failure', 'generation=partial 必须记录失败阶段/原因。'))
  } else if (candidate.generation === 'none') {
    if (sequence !== null) issues.push(makeIssue('none-candidate-with-sequence', 'generation=none 时不得携带 CompiledSequence。'))
    if (partialSamples > 0) issues.push(makeIssue('none-candidate-with-partial-samples', '已有部分样本时应标为 partial，而不是 none。'))
    if (candidate.failure === null) issues.push(makeIssue('none-candidate-without-failure', 'generation=none 必须记录失败阶段/原因。'))
  } else {
    issues.push(makeIssue('unknown-generation', `未知 generation: ${String((candidate as CandidateRecord).generation)}`))
  }

  if (validation.candidateId !== candidate.id) {
    issues.push(
      makeIssue(
        'validation-candidate-mismatch',
        `验证记录 candidateId=${validation.candidateId} 与候选 id=${candidate.id} 不一致；验证结果不得用于该候选。`,
      ),
    )
  }

  if (validation.status === 'passed') {
    if (candidate.generation !== 'complete') {
      issues.push(makeIssue('passed-without-complete-generation', `generation=${candidate.generation} 时验证不得为 passed；未完整生成的候选不能通过完整验证。`))
    }
    if (validation.samples <= 0) issues.push(makeIssue('passed-without-samples', 'passed 但未检查任何样本。'))
    if (validation.violations.length > 0) issues.push(makeIssue('passed-with-violations', 'passed 但存在结构化 violations。'))
    if (validation.events.length > 0) issues.push(makeIssue('passed-with-events', 'passed 但存在结构化违反事件。'))
  } else if (validation.status === 'failed') {
    if (candidate.generation === 'none' || candidateSamples === 0) {
      issues.push(makeIssue('failed-without-candidate-samples', 'failed 但没有任何候选样本可定位。'))
    }
    if (validation.violations.length === 0) issues.push(makeIssue('failed-without-violations', 'failed 但没有任何结构化 violations；失败证据缺失。'))
    if (validation.events.length === 0) issues.push(makeIssue('failed-without-events', 'failed 但没有由 violations 聚合的事件。'))
  } else if (validation.status === 'not-validated') {
    if (validation.samples !== 0 || validation.substeps !== 0) {
      issues.push(makeIssue('not-validated-with-checked-counts', 'not-validated 不应带有已检查样本/子步计数。'))
    }
    if (validation.violations.length > 0) issues.push(makeIssue('not-validated-with-violations', 'not-validated 不应携带 violations。'))
  }
  // incomplete：空序列 / 缺少活动工件等使验证器未检查到任何样本；以 incomplete + 说明性 violation 表达，允许但不产生许可。

  if ((validation.status === 'passed' || validation.status === 'failed') && validation.checks === null) {
    issues.push(makeIssue('validation-checks-missing', `${validation.status} 缺少检查配置（样本/子步/步长/容差/碰撞模型）。`))
  }
  if (validation.checks) {
    if (validation.checks.samplesChecked !== validation.samples) {
      issues.push(makeIssue('validation-checks-samples-mismatch', '检查配置中的 samplesChecked 与实际 samples 不一致。'))
    }
    if (validation.checks.substepsChecked !== validation.substeps) {
      issues.push(makeIssue('validation-checks-substeps-mismatch', '检查配置中的 substepsChecked 与实际 substeps 不一致。'))
    }
  }
  if ((validation.status === 'passed' || validation.status === 'failed') && candidateSamples > 0 && validation.samples !== candidateSamples) {
    issues.push(
      makeIssue(
        'validation-sample-count-mismatch',
        `验证样本数 ${validation.samples} 与候选样本数 ${candidateSamples} 不一致；验证未覆盖全部候选样本或验证对象不匹配。`,
      ),
    )
  }
  return issues
}

/**
 * 纯函数门禁：由候选与验证记录推导执行许可和诊断回放资格，不信任任何外部 ok / 预存许可。
 * 对非法组合一律降级：许可为 false；candidateId 不匹配时回放也降级为 none。
 */
export function deriveEligibility(
  candidate: CandidateRecord,
  validation: ValidationRecord,
): { permit: ExecutionPermit; replay: DiagnosticReplay } {
  const issues = inspectConsistency(candidate, validation)
  const complete =
    candidate.generation === 'complete' &&
    candidate.sequence !== null &&
    candidate.sequence.samples.length > 0
  const partialWithSamples = candidate.generation === 'partial' && (candidate.partial?.samples.length ?? 0) > 0
  const idMatches = validation.candidateId === candidate.id

  const baseReplay: DiagnosticReplayEligibility = complete
    ? 'full-candidate'
    : partialWithSamples
      ? 'partial-samples'
      : 'none'
  const replayEligibility: DiagnosticReplayEligibility = idMatches ? baseReplay : 'none'
  const replay: DiagnosticReplay = {
    eligibility: replayEligibility,
    reason:
      replayEligibility === 'full-candidate'
        ? '完整候选及原样本已保留；允许诊断回放（不等于正常执行许可）。'
        : replayEligibility === 'partial-samples'
          ? '仅有部分样本与最后有效姿态；仅允许回放已有部分证据，不能声称完整回放。'
          : idMatches
            ? '没有可回放的完整候选或部分样本；诊断回放资格为 none。'
            : '验证记录与候选身份不匹配，整份评估不可信；诊断回放降级为 none。',
  }

  const permitAllowed =
    issues.length === 0 &&
    complete &&
    idMatches &&
    validation.status === 'passed' &&
    validation.samples > 0 &&
    validation.samples === candidate.sequence!.samples.length &&
    validation.violations.length === 0 &&
    validation.events.length === 0

  let permitReason: string
  if (permitAllowed) {
    permitReason = '轨迹完整生成且约束验证通过（验证覆盖全部候选样本、无 violations）；允许正常执行。'
  } else if (issues.length > 0) {
    permitReason = `结果契约不一致（${issues.map((issue) => issue.code).join(', ')}）；降级为不允许正常执行。`
  } else if (candidate.generation === 'none') {
    permitReason = '未生成完整候选；不允许正常执行。'
  } else if (candidate.generation === 'partial') {
    permitReason = '仅有部分样本，未生成完整候选；不允许正常执行。'
  } else if (validation.status === 'not-validated') {
    permitReason = '完整候选尚未验证；未验证不得视为通过，不允许正常执行。'
  } else if (validation.status === 'incomplete') {
    permitReason = '约束验证未完成（部分区间无法判定）；不允许正常执行。'
  } else if (validation.status === 'failed') {
    permitReason = '完整候选验证失败；保留原候选用于诊断回放，不允许正常执行。'
  } else {
    permitReason = '完整生成且验证通过是正常执行的唯一入口；当前状态不满足。'
  }

  return {
    permit: { normalExecution: permitAllowed, reason: permitReason },
    replay,
  }
}

/** 构造评估：总是使用推导出的许可/回放，并把一致性问题记入 issues；非法组合自动降级为不允许。 */
export function createEvaluation(candidate: CandidateRecord, validation: ValidationRecord): CandidateEvaluation {
  const issues = inspectConsistency(candidate, validation)
  const eligibility = deriveEligibility(candidate, validation)
  return {
    contract: RESULT_CONTRACT_VERSION,
    candidate,
    validation,
    permit: eligibility.permit,
    replay: eligibility.replay,
    issues,
  }
}

/**
 * 校验一份已构造评估是否满足硬规则：会重新推导许可/回放并与存储值比对，
 * 因此手工把 permit 改为 true、或拼接 none+passed / partial+passed / candidateId 不匹配都会被拒绝。
 */
export function validateEvaluationInvariants(evaluation: CandidateEvaluation): {
  ok: boolean
  issues: EvaluationInvariantIssue[]
} {
  const issues = inspectConsistency(evaluation.candidate, evaluation.validation)
  if (evaluation.contract !== RESULT_CONTRACT_VERSION) {
    issues.push(makeIssue('contract-version-mismatch', `contract=${String(evaluation.contract)}，期望 ${RESULT_CONTRACT_VERSION}。`))
  }
  if (!evaluation.permit || typeof evaluation.permit.normalExecution !== 'boolean') {
    issues.push(makeIssue('permit-missing', '缺少正常执行许可字段。'))
  }
  if (!evaluation.replay || typeof evaluation.replay.eligibility !== 'string') {
    issues.push(makeIssue('replay-missing', '缺少诊断回放资格字段。'))
  }
  const expected = deriveEligibility(evaluation.candidate, evaluation.validation)
  if (evaluation.permit.normalExecution !== expected.permit.normalExecution) {
    issues.push(
      makeIssue(
        'permit-escalation',
        `存储的 normalExecution=${evaluation.permit.normalExecution} 与硬规则推导值 ${expected.permit.normalExecution} 不一致；许可不可绕过。`,
      ),
    )
  }
  if (evaluation.replay.eligibility !== expected.replay.eligibility) {
    issues.push(
      makeIssue(
        'replay-escalation',
        `存储的 replay=${evaluation.replay.eligibility} 与证据推导值 ${expected.replay.eligibility} 不一致。`,
      ),
    )
  }
  if (evaluation.permit.normalExecution) {
    const c = evaluation.candidate
    const v = evaluation.validation
    const hardOk =
      c.generation === 'complete' &&
      c.sequence !== null &&
      c.sequence.samples.length > 0 &&
      c.sequence.samples.length === v.samples &&
      v.candidateId === c.id &&
      v.status === 'passed' &&
      v.violations.length === 0
    if (!hardOk) {
      issues.push(makeIssue('execution-without-complete-passed', 'normalExecution=true 但不同时满足完整生成、身份匹配、验证通过且无违反。'))
    }
  }
  return { ok: issues.length === 0, issues }
}

export interface EvaluationClassification {
  category: FailureCategory | null
  phase: FailurePhase | null
  reason: string | null
  /** 分类来自生成失败诊断、验证结果，还是无失败（成功）。 */
  source: 'generation-failure' | 'validation' | 'none'
}

/** 为一份评估给出正式失败分类；成功评估返回 category=null。 */
export function classifyEvaluation(evaluation: CandidateEvaluation): EvaluationClassification {
  const { candidate, validation } = evaluation
  if (candidate.failure) {
    return {
      category: candidate.failure.category,
      phase: candidate.failure.phase,
      reason: candidate.failure.reason,
      source: 'generation-failure',
    }
  }
  if (candidate.generation === 'complete') {
    if (validation.status === 'failed') {
      return {
        category: 'candidate-validation-failed',
        phase: 'candidate-validation',
        reason: 'complete-candidate-failed-validation',
        source: 'validation',
      }
    }
    if (validation.status === 'incomplete') {
      return { category: 'other', phase: 'candidate-validation', reason: 'validation-incomplete', source: 'validation' }
    }
    if (validation.status === 'not-validated') {
      return { category: null, phase: 'candidate-validation', reason: 'complete-candidate-not-validated', source: 'validation' }
    }
  } else if (validation.status === 'failed') {
    return {
      category: 'candidate-validation-failed',
      phase: 'candidate-validation',
      reason: 'partial-candidate-failed-validation',
      source: 'validation',
    }
  }
  return { category: null, phase: null, reason: null, source: 'none' }
}
