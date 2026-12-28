import { describe, expect, it } from 'vitest'
import {
  DIAGNOSTIC_SAMPLE_FORMAT,
  buildDiagnosticSample,
  createDiagnosticSession,
  markDiagnosticOnly,
  summarizeReferenceSearch,
  type DiagnosticJogRecord,
} from '../src/domain/diagnostic'
import { useWorkcell } from '../src/composables/useWorkcell'
import type { CandidateEvaluation } from '../src/simulation/resultContract'
import { degToRad, radToDeg } from '../src/domain/math'

function fakeEvaluation(): CandidateEvaluation {
  return {
    contract: 'seekdelta.v01.result-contract/1',
    candidate: {
      id: 'candidate:test',
      source: 'auto-planner',
      generation: 'complete',
      sequence: null,
      partial: null,
      failure: null,
      provenance: {
        origin: 'test',
        construction: 'test',
        modifiedAfterGeneration: false,
        derivedFromCandidateId: null,
        notes: [],
      },
    },
    validation: {
      candidateId: 'candidate:test',
      status: 'passed',
      failures: [],
      detail: '',
      samples: 0,
      substeps: 0,
      violations: [],
      events: [],
      checks: null,
      note: null,
    },
    permit: { normalExecution: true, reason: 'ok' },
    replay: { eligibility: 'full-candidate', reason: 'ok' },
    issues: [],
  }
}

describe('V2.0-1 诊断记录与许可', () => {
  it('诊断样本固定 permit=false，记录前后关节、对象对与操作 ID；不含正常执行许可', () => {
    const record: DiagnosticJogRecord = {
      id: 'DIAG-JOG-0001',
      operationId: 'DIAG-OP-0001',
      kind: 'jog',
      commandId: 'step-01',
      simulatedTime: 1.25,
      fromJoints: [0, 0],
      attemptedJoints: [1, 0],
      pausedAtJoints: [0.4, 0],
      continuedToJoints: null,
      hit: { source: 'forearm', targetId: 'O-01', targetKind: 'asset' },
      hitFromDeg: 22.9,
      hitToDeg: 57.3,
      continued: false,
    }
    const session = createDiagnosticSession({
      id: 'DIAG-0001',
      enteredAt: '2026-12-24T00:00:00.000Z',
      entryJoints: [0, 0],
      entrySimulatedTime: 1.25,
      entryCommandId: 'step-01',
    })
    session.records.push(record)
    const sample = buildDiagnosticSample({
      session,
      robotId: 'axis-6r',
      planId: 'plan-A',
      exitedAndRestored: true,
      createdAt: '2026-12-24T00:00:01.000Z',
    })
    expect(sample.format).toBe(DIAGNOSTIC_SAMPLE_FORMAT)
    expect(sample.permit.normalExecution).toBe(false)
    expect(sample.permit.reason).toContain('诊断')
    expect(sample.exit.restored).toBe(true)
    expect(sample.records[0]).toEqual(record)
    expect(sample.records[0].hit).toEqual({ source: 'forearm', targetId: 'O-01', targetKind: 'asset' })
    expect(sample.records[0].operationId).toBe('DIAG-OP-0001')
    expect(sample.entry.joints).toEqual([0, 0])
  })

  it('markDiagnosticOnly 复制评估并撤销正常执行许可、标记 diagnostic-only', () => {
    const evaluation = fakeEvaluation()
    expect(evaluation.permit.normalExecution).toBe(true)
    const gated = markDiagnosticOnly(evaluation)
    expect(gated).not.toBe(evaluation)
    expect(gated.permit.normalExecution).toBe(false)
    expect(gated.permit.reason).toContain('诊断')
    expect(gated.issues.some((issue) => issue.code === 'diagnostic-only')).toBe(true)
    expect(evaluation.permit.normalExecution).toBe(true)
    // 重复 mark 不会累积重复 issue。
    expect(markDiagnosticOnly(gated).issues.filter((issue) => issue.code === 'diagnostic-only')).toHaveLength(1)
  })

  it('参考轨迹搜索摘要：种子与配置/实际预算合计；无搜索时为 null，不伪造 0', () => {
    const empty = summarizeReferenceSearch([])
    expect(empty.seed).toBeNull()
    expect(empty.budget).toEqual({ configured: null, actual: null })
    const summary = summarizeReferenceSearch([
      { seed: 0x5eed6a1b, configuredBudget: 1500, actualIterations: 1500 },
      { seed: 0x5eed6a1b, configuredBudget: 1800, actualIterations: 900 },
    ])
    expect(summary.seed).toBe(0x5eed6a1b)
    expect(summary.budget).toEqual({ configured: 3300, actual: 2400 })
  })
})

describe('V2.0-1 诊断验证状态机（useWorkcell）', () => {
  it('进入诊断 → 点动首碰暂停 → 继续查看 → 退出恢复进入前工作状态', () => {
    const workcell = useWorkcell()
    const beforeJoints = [...workcell.currentJoints.value]
    const beforeRevision = workcell.sceneRevision.value
    const beforePlanState = workcell.planState.value
    const beforeSource = workcell.source.value
    const beforeReviewCount = workcell.reviewRecords.value.length

    workcell.enterDiagnosticMode()
    expect(workcell.diagnosticSession.value).not.toBeNull()
    expect(workcell.source.value).toBe('manual')
    expect(workcell.currentJoints.value).toEqual(beforeJoints)
    // 进入诊断不改变场景版本，也不把旧复核记录变成过期。
    expect(workcell.sceneRevision.value).toBe(beforeRevision)

    // 6R J3 从起始角 40° 转向 130°：中间会出现相邻连杆自碰撞。
    workcell.runDiagnosticJog(2, 130)
    const paused = workcell.diagnosticPaused.value
    expect(paused, 'J3→130° 应触发自碰撞并首碰暂停').not.toBeNull()
    if (!paused) return
    expect(paused.hit).not.toBeNull()
    expect(paused.hit?.source).toBeTruthy()
    expect(paused.commandId).toBeNull()
    expect(paused.operationId).toMatch(/^DIAG-OP-/)
    expect(paused.fromJoints[2]).toBeCloseTo(degToRad(40), 6)
    expect(paused.attemptedJoints[2]).toBeCloseTo(degToRad(130), 6)
    expect(paused.pausedAtJoints?.[2]).toBeLessThan(degToRad(130))
    // 默认首碰暂停：机械臂停在无碰的最后一步，未直接越过去。
    expect(workcell.currentJoints.value[2]).toBeCloseTo(paused.pausedAtJoints?.[2] ?? NaN, 9)
    expect(radToDeg(workcell.currentJoints.value[2])).toBeLessThan(130)
    expect(workcell.diagnosticHighlightIds.value.length).toBe(2)

    workcell.continueDiagnosticJog()
    expect(workcell.diagnosticPaused.value).toBeNull()
    expect(workcell.currentJoints.value[2]).toBeCloseTo(degToRad(130), 6)
    const continued = workcell.diagnosticSession.value?.records.at(-1)
    expect(continued?.continued).toBe(true)
    expect(continued?.continuedToJoints?.[2]).toBeCloseTo(degToRad(130), 6)

    const sessionId = workcell.diagnosticSession.value?.id
    expect(sessionId).toMatch(/^DIAG-/)
    workcell.exitDiagnosticMode()
    expect(workcell.diagnosticSession.value).toBeNull()
    expect(workcell.currentJoints.value).toEqual(beforeJoints)
    expect(workcell.planState.value).toBe(beforePlanState)
    expect(workcell.source.value).toBe(beforeSource)
    expect(workcell.reviewRecords.value.length).toBe(beforeReviewCount)
    expect(workcell.sceneRevision.value).toBe(beforeRevision)
    expect(workcell.diagnosticHighlightIds.value).toEqual([])
    // 退出记录写入操作日志，并标记恢复到进入前状态。
    expect(workcell.operationLogs.value[0]?.kind).toBe('diagnostic.exit')
    expect(workcell.operationLogs.value[0]?.details.restored).toBe(true)
  }, 60000)

  it('未进入诊断时点动仍走安全路径；诊断 jog 接口直接调用为无操作', () => {
    const workcell = useWorkcell()
    const before = [...workcell.currentJoints.value]
    workcell.runDiagnosticJog(2, 130)
    expect(workcell.currentJoints.value).toEqual(before)
    expect(workcell.diagnosticPaused.value).toBeNull()
    workcell.onJointInput(2, 130)
    expect(workcell.currentJoints.value).toEqual(before)
    expect(workcell.safetyNotice.kind).not.toBe('normal')
  }, 60000)

  it('J2 单轴 180° 在诊断模式里也能通过原本被限位拒绝的数值；限位仍被钳制', () => {
    const workcell = useWorkcell()
    workcell.enterDiagnosticMode()
    const j2 = workcell.robot.value.joints[1]
    workcell.runDiagnosticJog(1, radToDeg(j2.max) + 50)
    const record = workcell.diagnosticSession.value?.records.at(-1)
    expect(record?.attemptedJoints[1]).toBeLessThanOrEqual(j2.max + 1e-9)
    workcell.exitDiagnosticMode()
  }, 60000)
})
