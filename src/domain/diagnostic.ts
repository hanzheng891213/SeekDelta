import type { MotionPlan } from './motionPlan'
import type { CandidateEvaluation } from '../simulation/resultContract'

/**
 * V2.0-1 诊断验证的普通可序列化记录。
 *
 * 边界：
 * - 诊断记录永远不包含正常执行许可（diagnosticOnly=true，permit 由 UI 固定显示为禁止/诊断专用）。
 * - 诊断点动记录前后关节、模拟时间、对象对与操作 ID；存在运动指令时关联真实指令 ID。
 * - 诊断参考轨迹记录忽略的外部障碍物、种子、预算、耗时、采样与退出原因。
 * - 诊断退出必须恢复进入前工作状态（由 useWorkcell 的快照负责），这里只存可导出的证据。
 */
export const DIAGNOSTIC_SAMPLE_FORMAT = 'seekdelta.diagnostic-sample/1' as const

export interface DiagnosticCollisionRef {
  source: string
  targetId: string
  targetKind: string
}

export interface DiagnosticJogRecord {
  id: string
  operationId: string
  kind: 'jog' | 'pose-apply'
  /** 进入诊断时所在运动指令 ID；无运动指令为 null。 */
  commandId: string | null
  simulatedTime: number
  fromJoints: number[]
  attemptedJoints: number[]
  /** 首碰前的最后无碰关节；无碰撞时为 null。 */
  pausedAtJoints: number[] | null
  /** 用户显式“继续查看”后实际写到的关节；未继续为 null。 */
  continuedToJoints: number[] | null
  hit: DiagnosticCollisionRef | null
  hitFromDeg: number | null
  hitToDeg: number | null
  continued: boolean
}

export type DiagnosticReferenceStatus = 'running' | 'complete' | 'failed' | 'cancelled'

export interface DiagnosticReferenceRecord {
  id: string
  status: DiagnosticReferenceStatus
  /** 仅忽略这些外部障碍物；自碰撞、关节限制与其他约束保持。 */
  ignoredObstacleIds: string[]
  seed: number | null
  budget: { configured: number | null; actual: number | null }
  computeMs: number | null
  sampling: { sampleInterval: number | null; samples: number | null }
  exitReason: string
  plan: MotionPlan | null
  /** 忽略障碍物的隔离副本评估（仅供参考）。 */
  filteredEvaluation: CandidateEvaluation | null
  /** 回到原完整场景后的复核评估。 */
  fullEvaluation: CandidateEvaluation | null
  diagnosticOnly: true
  normalExecutionPermitted: false
}

export interface DiagnosticSessionRecord {
  id: string
  enteredAt: string
  entryJoints: number[]
  entrySimulatedTime: number
  entryCommandId: string | null
  records: DiagnosticJogRecord[]
  references: DiagnosticReferenceRecord[]
}

export interface DiagnosticSample {
  format: typeof DIAGNOSTIC_SAMPLE_FORMAT
  id: string
  planId: string | null
  robotId: string
  createdAt: string
  entry: {
    joints: number[]
    simulatedTime: number
    commandId: string | null
  }
  records: DiagnosticJogRecord[]
  references: DiagnosticReferenceRecord[]
  /** 固定为禁止：诊断样本不能被当成正常执行许可。 */
  permit: { normalExecution: false; reason: string }
  exit: { restored: boolean }
}

/** 诊断参考轨迹的评估永远不得带正常执行许可。 */
export function markDiagnosticOnly<T extends CandidateEvaluation>(evaluation: T): T {
  return {
    ...evaluation,
    permit: {
      normalExecution: false,
      reason: '诊断参考轨迹仅用于诊断查看，不授予正常执行许可；任何修正都必须另建普通候选并重新完整验证。',
    },
    issues: [
      ...evaluation.issues.filter((issue) => issue.code !== 'diagnostic-only'),
      { code: 'diagnostic-only', message: '诊断专用：仅用于解释失败，不得正常执行或自动晋升为基准。' },
    ],
  }
}

export function createDiagnosticSession(input: {
  id: string
  enteredAt: string
  entryJoints: number[]
  entrySimulatedTime: number
  entryCommandId: string | null
}): DiagnosticSessionRecord {
  return {
    ...input,
    records: [],
    references: [],
  }
}

export function buildDiagnosticSample(input: {
  session: DiagnosticSessionRecord
  robotId: string
  planId: string | null
  exitedAndRestored: boolean
  createdAt?: string
}): DiagnosticSample {
  return {
    format: DIAGNOSTIC_SAMPLE_FORMAT,
    id: input.session.id,
    planId: input.planId,
    robotId: input.robotId,
    createdAt: input.createdAt ?? new Date().toISOString(),
    entry: {
      joints: [...input.session.entryJoints],
      simulatedTime: input.session.entrySimulatedTime,
      commandId: input.session.entryCommandId,
    },
    records: input.session.records.map((record) => ({
      ...record,
      fromJoints: [...record.fromJoints],
      attemptedJoints: [...record.attemptedJoints],
      pausedAtJoints: record.pausedAtJoints ? [...record.pausedAtJoints] : null,
      continuedToJoints: record.continuedToJoints ? [...record.continuedToJoints] : null,
    })),
    references: input.session.references.map((reference) => ({ ...reference })),
    permit: {
      normalExecution: false,
      reason: '诊断样本仅用于诊断证据；不授予正常执行许可，也不得写回工作区。',
    },
    exit: { restored: input.exitedAndRestored },
  }
}

export function summarizeReferenceSearch(attempts: readonly {
  seed: number
  configuredBudget: number
  actualIterations: number
}[]): { seed: number | null; budget: { configured: number | null; actual: number | null } } {
  if (attempts.length === 0) return { seed: null, budget: { configured: null, actual: null } }
  let configured = 0
  let actual = 0
  for (const attempt of attempts) {
    configured += attempt.configuredBudget
    actual += attempt.actualIterations
  }
  return { seed: attempts[0].seed, budget: { configured, actual } }
}
