import { describe, expect, it } from 'vitest'
import { useWorkcell } from '../src/composables/useWorkcell'
import { MOTION_PLAN_FORMAT, type MotionPlan } from '../src/domain/motionPlan'
import { AXIS_6R } from '../src/domain/robot'
import { planFingerprint } from '../src/domain/planLibrary'
import { parseProjectPackage } from '../src/domain/projectPackage'
import type { CandidateEvaluation } from '../src/simulation/resultContract'

const joints = [0, -0.2, 0.4, 0, -0.5, 0]

function plan(id: string, name: string): MotionPlan {
  return {
    format: MOTION_PLAN_FORMAT,
    id,
    name,
    description: 'project package integration fixture',
    source: 'manual',
    robotId: AXIS_6R.id,
    initialJoints: [...joints],
    homeJoints: [...joints],
    sampleInterval: 0.02,
    commands: [
      { id: `${id}-cmd-1`, kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: [...joints] },
      { id: `${id}-cmd-2`, kind: 'Gripper', phase: 'grasp', duration: 0.4, targetAperture: 0.3, endWorkpieceState: 'gripped' },
      { id: `${id}-cmd-3`, kind: 'Gripper', phase: 'place', duration: 0.4, targetAperture: 1, endWorkpieceState: 'placed' },
    ],
  }
}

describe('V2.0-6 项目包与工作区接线（useWorkcell）', () => {
  it('导出当前方案库 / 场景 / 目标为项目包；改工作区后导入可还原，历史不构成许可', () => {
    const workcell = useWorkcell()
    workcell.registerExternalPlan(plan('plan-pkg-a', '方案 A'))
    const json = workcell.exportProjectPackageJson()
    expect(workcell.projectPackageIssues.value).toEqual([])
    expect(json).toBeTruthy()
    if (!json) return
    const parsed = JSON.parse(json) as { format: string; plans: MotionPlan[]; index: { entries: { id: string }[] } }
    expect(parsed.format).toBe('seekdelta.project/1')
    expect(parsed.plans.map((item) => item.id)).toEqual(['plan-pkg-a'])
    expect(parsed.index.entries.map((entry) => entry.id)).toEqual(['plan-pkg-a'])

    // 修改工作区：另加方案并改目标。
    workcell.registerExternalPlan(plan('plan-pkg-b', '方案 B'))
    workcell.onTargetInput('x', workcell.target.x + 0.05)
    expect(workcell.planLibrary.value.entries.map((entry) => entry.id)).toEqual(['plan-pkg-a', 'plan-pkg-b'])
    const targetBefore = { ...workcell.target }

    const ok = workcell.importProjectPackageText(json)
    expect(ok).toBe(true)
    expect(workcell.projectPackageIssues.value).toEqual([])
    expect(workcell.projectPackageMessage.value).toContain('已导入项目包')
    expect(workcell.planLibrary.value.entries.map((entry) => entry.id)).toEqual(['plan-pkg-a'])
    expect(workcell.target.x).toBeCloseTo(targetBefore.x - 0.05, 9)
    expect(workcell.planEditor.value).toBeNull()
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.planState.value).toBe('stale')
    // 导入后需重新复核：没有评估 / 许可。
    expect(workcell.planState.value).not.toBe('validated')
  })

  it('非法项目包：返回 false + 字段定位 issues，且不修改当前工作区', () => {
    const workcell = useWorkcell()
    workcell.registerExternalPlan(plan('plan-pkg-a', '方案 A'))
    const json = workcell.exportProjectPackageJson()
    expect(json).toBeTruthy()
    if (!json) return
    const beforeEntries = workcell.planLibrary.value.entries.map((entry) => entry.id)
    const beforeTarget = { ...workcell.target }
    const beforeStale = workcell.planState.value

    const invalid = JSON.parse(json) as Record<string, unknown>
    invalid.format = 'seekdelta.project/999'
    const ok = workcell.importProjectPackageText(JSON.stringify(invalid))
    expect(ok).toBe(false)
    expect(workcell.projectPackageIssues.value.length).toBeGreaterThan(0)
    expect(workcell.projectPackageIssues.value[0].path).toContain('format')
    expect(workcell.projectPackageMessage.value).toContain('导入失败')
    expect(workcell.planLibrary.value.entries.map((entry) => entry.id)).toEqual(beforeEntries)
    expect({ ...workcell.target }).toEqual(beforeTarget)
    expect(workcell.planState.value).toBe(beforeStale)

    // JSON 语法错误同样不修改工作区。
    expect(workcell.importProjectPackageText('{ not json')).toBe(false)
    expect(workcell.projectPackageIssues.value[0].path).toBe('$')
    expect(workcell.planLibrary.value.entries.map((entry) => entry.id)).toEqual(beforeEntries)
  })
})

describe('V2.0-6 运行摘要进入项目包（runRecords）', () => {
  it('无评估时 runRecords 为空；有完整通过评估时导出真实运行摘要（四层结果 / 运行指纹 / planId），可再导入', () => {
    const workcell = useWorkcell()
    workcell.registerExternalPlan(plan('plan-pkg-a', '方案 A'))
    const emptyJson = workcell.exportProjectPackageJson()
    expect(emptyJson).toBeTruthy()
    if (!emptyJson) return
    expect((JSON.parse(emptyJson) as { runRecords: unknown[] }).runRecords).toEqual([])

    // 注入一个“完整生成 + 验证通过 + 正常许可”的真实形状评估（仅用于运行记录映射测试）。
    workcell.evaluation.value = {
      contract: 'test',
      candidate: {
        id: 'candidate-run-1',
        source: 'auto-planner',
        generation: 'complete',
        sequence: null,
        partial: null,
        failure: null,
        provenance: {
          origin: 'test-fixture',
          construction: 'run-record mapping test',
          modifiedAfterGeneration: false,
          derivedFromCandidateId: null,
          notes: [],
        },
      },
      validation: {
        candidateId: 'candidate-run-1',
        status: 'passed',
        failures: [],
        detail: '全部通过',
        samples: 3,
        substeps: 2,
        violations: [],
        events: [],
        checks: null,
        note: null,
      },
      permit: { normalExecution: true },
      replay: { eligibility: 'full-candidate' },
      issues: [],
    } as unknown as CandidateEvaluation

    const json = workcell.exportProjectPackageJson()
    expect(workcell.projectPackageIssues.value).toEqual([])
    expect(json).toBeTruthy()
    if (!json) return
    const pkg = JSON.parse(json) as { runRecords: Array<Record<string, unknown>> }
    expect(pkg.runRecords).toHaveLength(1)
    const record = pkg.runRecords[0]
    expect(record.runId).toBe('RUN-0001')
    expect(record.planId).toBe('plan-pkg-a')
    expect(record.planFingerprint).toBe(planFingerprint(plan('plan-pkg-a', '方案 A')))
    expect(record.result).toMatchObject({
      status: 'success',
      generation: 'complete',
      validation: 'passed',
      normalExecution: true,
      replay: 'full-candidate',
      failureCategory: null,
      failureCode: null,
    })
    expect(String(record.fingerprint)).toMatch(/^run-/)
    expect(record.samples).toBeNull()

    // 导出的运行摘要能通过项目包全量校验并重新导入（内部 run fingerprint 自洽）。
    const parsed = parseProjectPackage(json)
    expect(parsed.ok).toBe(true)
    if (parsed.ok) {
      expect(parsed.package.runRecords).toHaveLength(1)
      expect(parsed.package.runRecords[0].planId).toBe('plan-pkg-a')
    }

    // 失败 / 部分评估也能映射成 failure 运行摘要，且不伪造 normalExecution。
    workcell.evaluation.value = {
      ...workcell.evaluation.value,
      candidate: {
        ...workcell.evaluation.value!.candidate,
        generation: 'partial',
        sequence: null,
        partial: { samples: [], lastValidPose: null, failureIndex: 0, failureAtTime: 0, nextMissingTime: 0.02, nextMissingStepId: 'x', note: null },
        failure: { category: 'ik', phase: 'ik', stage: 'pick', reason: 'pick-unreachable', wording: '取件无障碍', relatedObjects: [], ik: null, ikAttempts: null, search: null, searchAttempts: [], geometric: null, rejectedCandidates: [], rejectedCandidateCount: 0, convergedButBlocked: 0, notes: [] },
      },
      validation: {
        ...workcell.evaluation.value!.validation,
        status: 'incomplete',
        violations: [],
        events: [],
      },
      permit: { normalExecution: false },
      replay: { eligibility: 'none' },
    } as unknown as CandidateEvaluation
    const failureJson = workcell.exportProjectPackageJson()
    expect(workcell.projectPackageIssues.value).toEqual([])
    if (!failureJson) return
    const failurePkg = JSON.parse(failureJson) as { runRecords: Array<{ result: Record<string, unknown> }> }
    expect(failurePkg.runRecords[0].result).toMatchObject({
      status: 'failure',
      generation: 'partial',
      validation: 'incomplete',
      normalExecution: false,
      replay: 'none',
      failureCode: 'pick-unreachable',
      failureStage: 'pick',
    })
    expect(parseProjectPackage(failureJson).ok).toBe(true)
  })
})
