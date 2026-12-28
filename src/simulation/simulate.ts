import type { AssetInstance } from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import type { CompiledSequence } from '../domain/motion'
import type { MotionPlan } from '../domain/motionPlan'
import { isMotionPlan } from '../domain/motionPlan'
import type { RobotDefinition } from '../domain/robot'
import type { StaticCollider } from './collision'
import { compileMotionPlan } from './motionPlanCompiler'
import { validateCompiledSequence, type PlanResult } from './planner'
import {
  createCompleteCandidate,
  createEvaluation,
  createFailedCandidate,
  failureDiagnosticsFromLegacy,
  hashCompiledSequence,
  hashValue,
  notValidatedRecord,
  validationRecordFromResult,
  type CandidateEvaluation,
  type CandidateProvenance,
  type CandidateRecord,
  type CandidateSource,
  type FailureDiagnostics,
  type ValidationRecord,
} from './resultContract'

/**
 * V0.1 统一执行入口 `simulate(plan, model, scenario, settings)`。
 *
 * 文件头说明（签名与边界）：
 * - `plan`：待评估候选，可为 CompiledSequence、CandidateRecord、planWorkcellMotion 的 PlanResult，
 *   或 null/undefined（缺失输入）。可由 `candidateFromPlanResult` 显式转换为候选记录。
 * - `model`：机器人模型 RobotDefinition，或 { robot: RobotDefinition }。
 * - `scenario`：校验场景（cell、工件/障碍物、活动工件、放置目标、可选 staticColliders）。
 * - `settings`：候选身份/来源/provenance 覆盖；不会改变候选样本，也不会放宽验证。
 *
 * 该入口是 Node 脚本、Vitest 与浏览器界面可共用的纯数据 / 纯计算入口，不依赖 Vue 或 Three.js 渲染对象：
 * - 对完整候选（generation==='complete' 且 sequence 非空）总是调用真实 `validateCompiledSequence`
 *   重新执行样本 + 自适应子步校验，绝不另写一套碰撞公式；
 * - 对部分候选（partial）或无候选（none）不伪造完整序列、不执行完整验证：验证状态为 incomplete /
 *   not-validated，正常执行许可为 false；partial 只允许 partial-samples 诊断回放；
 * - 完整但验证失败的候选保留原候选与原样本，验证记录为 failed，许可为 false，允许 full-candidate 诊断回放；
 * - 验证器只读：候选样本 / 目标 / 资产不会被修改；`simulate` 不信任任何单一 ok 或外部预存许可。
 */
export function simulate(
  plan: SimulationPlanInput,
  model: RobotDefinition | SimulationModel,
  scenario: SimulationScenario,
  settings: SimulationSettings = {},
): CandidateEvaluation {
  const robot = 'robot' in model ? (model as SimulationModel).robot : (model as RobotDefinition)

  const runValidation = (candidateId: string, sequence: CompiledSequence): ValidationRecord => {
    const result = validateCompiledSequence({
      robot,
      cell: scenario.cell,
      workpieces: scenario.workpieces,
      obstacles: scenario.obstacles,
      activeWorkpieceId: scenario.activeWorkpieceId,
      target: {
        position: [...scenario.target.position] as Vec3,
        quaternion: [...scenario.target.quaternion] as Quat,
      },
      sequence,
      ...(scenario.staticColliders ? { staticColliders: scenario.staticColliders } : {}),
    })
    return validationRecordFromResult(candidateId, result)
  }

  const makeMissingCandidate = (reason: string, wording: string, origin: string): CandidateRecord => {
    const failure = simulateInputFailure(reason, wording)
    return createFailedCandidate(failure, {
      id: settings.candidateId,
      source: settings.source ?? 'unknown',
      provenance: {
        origin: settings.provenance?.origin ?? origin,
        construction:
          settings.provenance?.construction ?? '统一执行入口未收到完整候选；未生成任何轨迹样本，不伪造部分或完整 sequence。',
        modifiedAfterGeneration: settings.provenance?.modifiedAfterGeneration ?? false,
        derivedFromCandidateId: settings.provenance?.derivedFromCandidateId ?? null,
        notes: [...(settings.provenance?.notes ?? [])],
      },
    })
  }

  // 1) 缺失输入：无执行许可、无回放。
  if (plan === null || plan === undefined) {
    const candidate = makeMissingCandidate(
      'missing-plan',
      '缺少待评估候选；未生成任何轨迹，未执行验证。',
      'simulate(null/undefined)',
    )
    return createEvaluation(
      candidate,
      notValidatedRecord(candidate.id, 'not-validated', '未收到候选，未执行验证；不得视为通过。'),
    )
  }

  // 2) 结构化 MotionPlan：先编译成离散样本（不验证），再由统一验证器真实校验。
  //    编译中断时保留已生成的真实部分样本（partial），不补造缺失区间。
  if (isMotionPlan(plan)) {
    const compiled = compileMotionPlan(plan, { robot, cell: scenario.cell })
    const source = settings.source ?? plan.source
    const baseProvenance = {
      modifiedAfterGeneration: settings.provenance?.modifiedAfterGeneration ?? false,
      derivedFromCandidateId: settings.provenance?.derivedFromCandidateId ?? null,
      notes: [...(settings.provenance?.notes ?? []), `motion-plan=${plan.format}; planId=${plan.id}; commands=${plan.commands.length}`],
    }
    if (compiled.ok) {
      const sequence = compiled.sequence
      const candidate = createCompleteCandidate(sequence, {
        id: settings.candidateId,
        source,
        provenance: {
          origin: settings.provenance?.origin ?? `结构化 MotionPlan ${plan.id}（source=${plan.source}）经 compileMotionPlan 编译`,
          construction:
            settings.provenance?.construction ??
            `按方案中的 ${plan.commands.length} 条有序指令采样得到 ${sequence.samples.length} 个样本；未修改指令、目标位姿或样本。`,
          ...baseProvenance,
        },
      })
      return createEvaluation(candidate, runValidation(candidate.id, sequence))
    }
    const partial = compiled.partial
    if (partial && partial.samples.length > 0) {
      const id =
        settings.candidateId ??
        `candidate:${source}:partial:${hashValue({
          planId: plan.id,
          stage: compiled.failure.stage,
          reason: compiled.failure.reason,
          samples: partial.samples.length,
        }).slice(0, 16)}`
      const candidate: CandidateRecord = {
        id,
        source,
        generation: 'partial',
        sequence: null,
        partial,
        failure: compiled.failure,
        interruption: compiled.interruption,
        provenance: {
          origin: settings.provenance?.origin ?? `结构化 MotionPlan ${plan.id} 编译中断（已保留部分样本）`,
          construction:
            settings.provenance?.construction ??
            `按方案指令编译到 ${compiled.interruption.commandId ?? 'unknown'} 第 ${compiled.interruption.frame ?? '?'}/${compiled.interruption.frames ?? '?'} 帧时中断；保留之前已生成的 ${partial.samples.length} 个真实样本，未补造后续样本。`,
          ...baseProvenance,
        },
      }
      return createEvaluation(
        candidate,
        notValidatedRecord(
          candidate.id,
          'incomplete',
          '仅有部分样本（编译中断，未生成完整候选）：未执行完整序列验证，剩余区间无法判定；仅允许 partial-samples 诊断回放，不得视为通过。',
        ),
      )
    }
    const candidate: CandidateRecord = {
      ...createFailedCandidate(compiled.failure, {
        id: settings.candidateId,
        source,
        provenance: {
          origin: settings.provenance?.origin ?? `结构化 MotionPlan ${plan.id} 编译失败`,
          construction:
            settings.provenance?.construction ??
            '方案编译在产生任何样本前失败；仅保留失败阶段、原因与诊断，不产生轨迹样本。',
          ...baseProvenance,
        },
      }),
      interruption: compiled.interruption,
    }
    return createEvaluation(
      candidate,
      notValidatedRecord(candidate.id, 'not-validated', '未生成完整候选，未执行完整序列验证；不得视为通过。'),
    )
  }

  // 3) PlanResult（成功 / 失败；失败若保留完整候选与验证结果则直接沿用，不重复丢弃证据）。
  if (isPlanResult(plan)) {
    if (plan.ok) {
      const candidate = candidateFromPlanResult(plan, {
        candidateId: settings.candidateId,
        source: settings.source ?? 'auto-planner',
        provenance: settings.provenance,
      })
      return createEvaluation(candidate, runValidation(candidate.id, candidate.sequence as CompiledSequence))
    }
    const failure = plan.error
    if (failure.candidate) {
      const candidate = createCompleteCandidate(failure.candidate, {
        id: settings.candidateId,
        source: settings.source ?? 'auto-planner',
        provenance: {
          origin: settings.provenance?.origin ?? 'planWorkcellMotion 返回的 validation-failed 完整候选',
          construction:
            settings.provenance?.construction ??
            '解后校验失败时保留的刚生成完整候选（PlanResult.error.candidate）；原样本与验证结果一并保留，未由验证器修改。',
          modifiedAfterGeneration: settings.provenance?.modifiedAfterGeneration ?? false,
          derivedFromCandidateId: settings.provenance?.derivedFromCandidateId ?? null,
          notes: [...(settings.provenance?.notes ?? [])],
        },
      })
      const validation: ValidationRecord = failure.validation
        ? validationRecordFromResult(candidate.id, failure.validation)
        : runValidation(candidate.id, candidate.sequence as CompiledSequence)
      return createEvaluation(candidate, validation)
    }
    const diagnostics = failure.diagnostics ?? failureDiagnosticsFromLegacy(failure)
    const candidate = createFailedCandidate(diagnostics, {
      id: settings.candidateId,
      source: settings.source ?? 'auto-planner',
      provenance: {
        origin: settings.provenance?.origin ?? 'planWorkcellMotion 的失败返回（无完整候选）',
        construction:
          settings.provenance?.construction ??
          'planWorkcellMotion 未生成完整候选；仅保留失败阶段、原因分类与求解诊断，不产生任何轨迹样本。',
        modifiedAfterGeneration: settings.provenance?.modifiedAfterGeneration ?? false,
        derivedFromCandidateId: settings.provenance?.derivedFromCandidateId ?? null,
        notes: [
          ...(settings.provenance?.notes ?? []),
          `legacy error=${failure.code}${failure.stage ? `; stage=${failure.stage}` : ''}`,
        ],
      },
    })
    return createEvaluation(
      candidate,
      notValidatedRecord(candidate.id, 'not-validated', '未生成完整候选，未执行完整序列验证；不得视为通过。'),
    )
  }

  // 3) CandidateRecord：完整候选走真实校验；partial / none 绝不生成完整回放。
  if (isCandidateRecord(plan)) {
    if (plan.generation === 'complete') {
      if (plan.sequence && plan.sequence.samples.length > 0) {
        return createEvaluation(plan, runValidation(plan.id, plan.sequence))
      }
      return createEvaluation(
        plan,
        notValidatedRecord(plan.id, 'not-validated', '候选标为 complete 但未携带非空 CompiledSequence；无法验证，不产生执行许可。'),
      )
    }
    if (plan.generation === 'partial') {
      const note =
        '仅有部分样本（未生成完整候选）：未执行完整序列验证，剩余区间无法判定；仅允许 partial-samples 诊断回放，不得视为通过。'
      return createEvaluation(plan, notValidatedRecord(plan.id, 'incomplete', note))
    }
    return createEvaluation(
      plan,
      notValidatedRecord(plan.id, 'not-validated', '未生成完整候选（generation=none）：未执行完整序列验证，不得视为通过。'),
    )
  }

  // 4) 裸 CompiledSequence：完整且非空才构造完整候选并校验；空序列降级为无候选。
  if (isCompiledSequence(plan)) {
    if (plan.samples.length === 0) {
      const failure = simulateInputFailure(
        'empty-sequence',
        '收到不含任何样本的 CompiledSequence；不构成完整候选，未执行验证。',
      )
      const candidate = createFailedCandidate(failure, {
        id: settings.candidateId,
        source: settings.source ?? 'unknown',
        provenance: {
          origin: settings.provenance?.origin ?? 'simulate() 收到的空 CompiledSequence',
          construction: settings.provenance?.construction ?? '空序列被判定为不完整输入；不生成轨迹，不进行诊断回放。',
          modifiedAfterGeneration: settings.provenance?.modifiedAfterGeneration ?? false,
          derivedFromCandidateId: settings.provenance?.derivedFromCandidateId ?? null,
          notes: [...(settings.provenance?.notes ?? [])],
        },
      })
      return createEvaluation(
        candidate,
        notValidatedRecord(candidate.id, 'incomplete', '序列不含任何样本，未执行验证；不得视为通过。'),
      )
    }
    const source = settings.source ?? 'unknown'
    const candidate = createCompleteCandidate(plan, {
      id: settings.candidateId,
      source,
      provenance: {
        origin: settings.provenance?.origin ?? 'simulate() 接收的 CompiledSequence',
        construction:
          settings.provenance?.construction ??
          '完整 CompiledSequence 提交给统一执行入口；由真实 validateCompiledSequence 独立复验，未修改候选。',
        modifiedAfterGeneration: settings.provenance?.modifiedAfterGeneration ?? false,
        derivedFromCandidateId: settings.provenance?.derivedFromCandidateId ?? null,
        notes: [...(settings.provenance?.notes ?? [])],
      },
    })
    return createEvaluation(candidate, runValidation(candidate.id, plan))
  }

  // 5) 其他无法识别的输入：明确拒绝，不伪造候选。
  const failure = simulateInputFailure('unrecognized-plan-input', '无法识别的候选输入；未生成任何轨迹，未执行验证。')
  const candidate = createFailedCandidate(failure, {
    id: settings.candidateId,
    source: settings.source ?? 'unknown',
    provenance: {
      origin: settings.provenance?.origin ?? 'simulate() 未识别输入',
      construction: settings.provenance?.construction ?? '输入既不是 CompiledSequence / CandidateRecord / PlanResult，被拒绝。',
      modifiedAfterGeneration: settings.provenance?.modifiedAfterGeneration ?? false,
      derivedFromCandidateId: settings.provenance?.derivedFromCandidateId ?? null,
      notes: [...(settings.provenance?.notes ?? [])],
    },
  })
  return createEvaluation(
    candidate,
    notValidatedRecord(candidate.id, 'not-validated', '输入无法识别，未执行验证；不得视为通过。'),
  )
}

export interface SimulationModel {
  robot: RobotDefinition
}

export interface SimulationScenario {
  cell: CellDefinition
  workpieces: readonly AssetInstance[]
  obstacles: readonly AssetInstance[]
  activeWorkpieceId: string
  /** 放置目标：活动工件落地后的中心世界坐标与姿态。 */
  target: { position: Vec3; quaternion: Quat }
  /** 可选：显式静态碰撞体（缺省由校验器从 cell 构建）。 */
  staticColliders?: readonly StaticCollider[]
}

export interface SimulationSettings {
  /** 仅当输入不是 CandidateRecord 时用于构造候选身份；缺省为内容哈希。 */
  candidateId?: string
  /** 仅当输入不是 CandidateRecord 时声明来源；裸序列缺省为 'unknown'（需调用方显式声明）。 */
  source?: CandidateSource
  provenance?: Partial<CandidateProvenance>
}

export type SimulationPlanInput = CompiledSequence | CandidateRecord | PlanResult | MotionPlan | null | undefined

function simulateInputFailure(reason: string, wording: string): FailureDiagnostics {
  return {
    category: 'input-invalid',
    phase: 'input',
    stage: 'simulate-input',
    reason,
    wording,
    relatedObjects: [],
    ik: null,
    ikAttempts: null,
    search: null,
    searchAttempts: [],
    geometric: null,
    rejectedCandidates: [],
    rejectedCandidateCount: 0,
    convergedButBlocked: 0,
    notes: ['统一执行入口在输入阶段拒绝；未生成候选，未执行完整验证。'],
  }
}

function isCompiledSequence(value: unknown): value is CompiledSequence {
  if (!value || typeof value !== 'object') return false
  const candidate = value as Partial<CompiledSequence>
  return (
    typeof candidate.id === 'string' &&
    Array.isArray(candidate.samples) &&
    Array.isArray(candidate.steps) &&
    typeof candidate.diagnostics === 'object' &&
    candidate.diagnostics !== null
  )
}

function isCandidateRecord(value: unknown): value is CandidateRecord {
  if (!value || typeof value !== 'object') return false
  const candidate = value as Partial<CandidateRecord>
  return (
    typeof candidate.id === 'string' &&
    typeof candidate.source === 'string' &&
    (candidate.generation === 'complete' || candidate.generation === 'partial' || candidate.generation === 'none') &&
    typeof candidate.provenance === 'object' &&
    candidate.provenance !== null
  )
}

function isPlanResult(value: unknown): value is PlanResult {
  if (!value || typeof value !== 'object') return false
  return typeof (value as { ok?: unknown }).ok === 'boolean'
}

export interface CandidateConversionOptions {
  candidateId?: string
  source?: CandidateSource
  provenance?: Partial<CandidateProvenance>
}

/**
 * 把 planWorkcellMotion 的 PlanResult 转换为普通、可序列化的 CandidateRecord：
 * - 成功：complete + 原 sequence，source='auto-planner'；
 * - validation-failed 且保留 candidate：complete + 原 sequence（验证证据在 PlanResult.error.validation，
 *   由 simulate(planResult, ...) 转入 CandidateEvaluation.validation）；
 * - 其余失败：none + failure 诊断，绝不生成 sequence / partial 样本。
 */
export function candidateFromPlanResult(
  result: PlanResult,
  options: CandidateConversionOptions = {},
): CandidateRecord {
  const source = options.source ?? 'auto-planner'
  if (result.ok) {
    return createCompleteCandidate(result.sequence, {
      id: options.candidateId,
      source,
      provenance: {
        origin: options.provenance?.origin ?? 'planWorkcellMotion（自动规划器）成功返回',
        construction:
          options.provenance?.construction ??
          '由真实规划器生成的完整 CompiledSequence 直接转换；未修改候选样本。',
        modifiedAfterGeneration: options.provenance?.modifiedAfterGeneration ?? false,
        derivedFromCandidateId: options.provenance?.derivedFromCandidateId ?? null,
        notes: [...(options.provenance?.notes ?? [])],
      },
    })
  }
  const failure = result.error
  if (failure.candidate) {
    return createCompleteCandidate(failure.candidate, {
      id: options.candidateId,
      source,
      provenance: {
        origin: options.provenance?.origin ?? 'planWorkcellMotion 的 validation-failed 完整候选',
        construction:
          options.provenance?.construction ??
          '解后校验失败时保留的完整候选（PlanResult.error.candidate）；未修改候选样本，对应的验证结果见 PlanResult.error.validation。',
        modifiedAfterGeneration: options.provenance?.modifiedAfterGeneration ?? false,
        derivedFromCandidateId: options.provenance?.derivedFromCandidateId ?? null,
        notes: [...(options.provenance?.notes ?? [])],
      },
    })
  }
  const diagnostics = failure.diagnostics ?? failureDiagnosticsFromLegacy(failure)
  return createFailedCandidate(diagnostics, {
    id: options.candidateId,
    source,
    provenance: {
      origin: options.provenance?.origin ?? 'planWorkcellMotion（自动规划器）失败返回（无完整候选）',
      construction:
        options.provenance?.construction ??
        '规划器未生成完整候选；仅保留失败阶段、原因分类与求解诊断，不产生任何轨迹样本。',
      modifiedAfterGeneration: options.provenance?.modifiedAfterGeneration ?? false,
      derivedFromCandidateId: options.provenance?.derivedFromCandidateId ?? null,
      notes: [
        ...(options.provenance?.notes ?? []),
        `legacy error=${failure.code}${failure.stage ? `; stage=${failure.stage}` : ''}`,
      ],
    },
  })
}

/** 仅用于测试/脚本核对候选身份：由内容计算稳定候选 id（与 createCompleteCandidate 默认一致）。 */
export function candidateIdForSequence(sequence: CompiledSequence, source: CandidateSource): string {
  return `candidate:${source}:${hashCompiledSequence(sequence).slice(0, 16)}`
}
