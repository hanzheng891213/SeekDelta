import { describe, expect, it } from 'vitest'
import { AXIS_6R } from '../src/domain/robot'
import { MOTION_PLAN_FORMAT, type MotionPlan } from '../src/domain/motionPlan'
import { analyzeContinuation, createContinuationWorkingCopy, type ContinuationAnchor } from '../src/domain/continuation'
import type { CandidateEvaluation } from '../src/simulation/resultContract'
import { useWorkcell } from '../src/composables/useWorkcell'

const j = (x: number) => [x, 0, 0, 0, 0, 0]

function planFixture(): MotionPlan {
  return {
    format: MOTION_PLAN_FORMAT,
    id: 'plan-cont-a',
    name: '续教样例',
    description: '',
    source: 'manual',
    robotId: AXIS_6R.id,
    initialJoints: j(0),
    homeJoints: j(0),
    sampleInterval: 0.02,
    commands: [
      { id: 'cmd-0', kind: 'MoveJ', phase: 'approach', duration: 1, targetJoints: j(0) },
      { id: 'cmd-1', kind: 'Gripper', phase: 'grasp', duration: 0.4, targetAperture: 0.3, endWorkpieceState: 'gripped' },
      { id: 'cmd-2', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: j(0.1) },
      { id: 'cmd-3', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: j(0.2) },
      { id: 'cmd-4', kind: 'Gripper', phase: 'place', duration: 0.4, targetAperture: 1, endWorkpieceState: 'placed' },
    ],
  }
}

interface PartialOptions {
  generation?: 'partial' | 'none'
  workpiece?: 'bin' | 'gripped' | 'placed'
  stepIndexes?: number[]
  commandIndex?: number
  withLastValid?: boolean
}

function makePartialEval(options: PartialOptions = {}): Pick<CandidateEvaluation, 'candidate'> {
  const stepIndexes = options.stepIndexes ?? [0, 0, 1, 2, 2]
  const baseTime = 0
  const samples = stepIndexes.map((stepIndex, index) => ({
    time: baseTime + index * 0.2,
    stepIndex,
    progress: 0.5,
    joints: j(0.02 * index),
    tcp: { position: [0.3, 0.4, 0.2], quaternion: [0, 0, 0, 1] },
    aperture: 0.3,
    workpiece: options.workpiece ?? 'gripped',
    phase: 'transport',
  }))
  const lastIndex = samples.length - 1
  const last = samples[lastIndex]
  const withLast = options.withLastValid !== false
  const candidate = {
    id: 'cand-partial-1',
    source: 'auto-planner',
    generation: options.generation ?? 'partial',
    sequence: null,
    partial: {
      samples,
      lastValidPose: withLast
        ? {
            sampleIndex: lastIndex,
            time: last.time,
            stepIndex: last.stepIndex,
            stepId: `cmd-${last.stepIndex}`,
            phase: last.phase,
            joints: last.joints,
            tcp: last.tcp,
            aperture: last.aperture,
            workpiece: last.workpiece,
          }
        : null,
      failureIndex: samples.length,
      failureAtTime: last.time,
      nextMissingTime: last.time + 0.02,
      nextMissingStepId: 'cmd-3',
      note: null,
    },
    failure: null,
    provenance: {},
    interruption: {
      commandId: 'cmd-3',
      commandIndex: options.commandIndex ?? 3,
      frame: 0,
      frames: 0,
    },
  }
  return { candidate } as unknown as Pick<CandidateEvaluation, 'candidate'>
}

describe('V2.0-5 A 续教可用性分析：真实末态 / 必要状态 / 完整边界回退', () => {
  it('无评估 / 完整候选 / 无样本：不可续教并给出原因', () => {
    expect(analyzeContinuation(null).available).toBe(false)
    expect(analyzeContinuation(null).reasons[0]).toContain('尚无评估结果')
    const complete = makePartialEval({ generation: 'partial' })
    ;(complete.candidate as { generation: string }).generation = 'complete'
    expect(analyzeContinuation(complete).available).toBe(false)
    expect(analyzeContinuation(complete).reasons[0]).toContain('生成完整')
    const none = makePartialEval({ generation: 'none' })
    expect(analyzeContinuation(none).available).toBe(false)
    expect(analyzeContinuation(none).reasons[0]).toContain('只能从明确初态新建')
  })

  it('夹持中部分候选：缺夹持变换 / 工件位姿 → 不给样本锚点，回退最近完整指令边界', () => {
    const plan = planFixture()
    const analysis = analyzeContinuation(makePartialEval(), plan)
    expect(analysis.available).toBe(true)
    expect(analysis.missingState.join('；')).toContain('夹持关系')
    expect(analysis.missingState.join('；')).toContain('活动工件位姿')
    expect(analysis.anchors.map((anchor) => anchor.kind)).toEqual(['boundary'])
    expect(analysis.preferred?.kind).toBe('boundary')
    expect(analysis.preferred?.commandId).toBe('cmd-2')
    expect(analysis.preferred?.joints).toEqual(j(0.08))
    expect(analysis.preferred?.sampleIndex).toBe(4)
    expect(analysis.fallbackReason).toContain('回退到最近的完整指令边界 cmd-2')
  })

  it('非夹持状态必要状态齐全：样本锚点与边界锚点都在，优先样本锚点', () => {
    const plan = planFixture()
    const analysis = analyzeContinuation(makePartialEval({ workpiece: 'bin', stepIndexes: [0, 0], commandIndex: 1 }), plan)
    expect(analysis.available).toBe(true)
    expect(analysis.missingState).toEqual([])
    expect(analysis.anchors.map((anchor) => anchor.kind)).toEqual(['boundary', 'sample'])
    expect(analysis.preferred?.kind).toBe('sample')
    expect(analysis.preferred?.joints).toEqual(j(0.02))
    expect(analysis.fallbackReason).toBeNull()
  })

  it('中断在第一条指令 / 无最后有效姿态且无边界：不可续教并说明；有边界时仍可回退', () => {
    const plan = planFixture()
    const first = analyzeContinuation(
      makePartialEval({ stepIndexes: [0, 0], commandIndex: 0 }),
      plan,
    )
    expect(first.available).toBe(false)
    expect(first.anchors).toEqual([])
    expect(first.reasons[0]).toContain('没有更早的完整指令边界可回退')

    const noLast = analyzeContinuation(makePartialEval({ withLastValid: false }), plan)
    expect(noLast.available).toBe(true)
    expect(noLast.missingState).toContain('最后有效姿态')
    expect(noLast.preferred?.kind).toBe('boundary')
  })
})

describe('V2.0-5 A 续教接线（useWorkcell）', () => {
  it('部分候选评估 → 分析可续教 → 从此处继续示教：另建工作副本 / 切分前缀 / 过期 / 原方案保留', () => {
    const workcell = useWorkcell()
    workcell.registerExternalPlan(planFixture())
    expect(workcell.continuationAnalysis.value.available).toBe(false)
    expect(workcell.startContinuationFromInterruption()).toBe(false)
    expect(workcell.continuationMessage.value).toContain('没有可续教')

    workcell.evaluation.value = makePartialEval() as unknown as CandidateEvaluation
    const analysis = workcell.continuationAnalysis.value
    expect(analysis.available).toBe(true)
    expect(analysis.preferred?.kind).toBe('boundary')
    expect(analysis.preferred?.commandId).toBe('cmd-2')

    expect(workcell.startContinuationFromInterruption()).toBe(true)
    expect(workcell.continuationMessage.value).toContain('续教工作副本')
    expect(workcell.planLibrary.value.entries.map((entry) => entry.id)).toEqual(['plan-cont-a', 'plan-cont-a-v2'])
    const copied = workcell.planLibrary.value.entries.find((entry) => entry.id === 'plan-cont-a-v2')
    expect(copied?.parentId).toBe('plan-cont-a')
    expect(copied?.note).toBe('部分轨迹续教副本')
    expect(workcell.reviewPlanEntry.value?.id).toBe('plan-cont-a-v2')
    expect(workcell.planEditor.value?.plan.id).toBe('plan-cont-a-v2')
    // 边界锚点 → 原指令 / ID 保留（不做无谓切分）。
    expect(workcell.planEditor.value?.plan.commands.map((command) => command.id)).toEqual([
      'cmd-0', 'cmd-1', 'cmd-2', 'cmd-3', 'cmd-4',
    ])
    expect(workcell.planEditor.value?.plan.continuationOf).toMatchObject({ planId: 'plan-cont-a', mode: 'boundary' })
    expect(workcell.planState.value).toBe('stale')
    expect(workcell.evaluation.value).toBeNull()
    // 原方案仍保留且未被改写。
    expect(
      workcell.planLibrary.value.entries.find((entry) => entry.id === 'plan-cont-a')?.plan.continuationOf,
    ).toBeUndefined()
    expect(workcell.planEditor.value?.plan.name).toContain('续教副本')
  })
})

describe('V2.0-5 A 续教工作副本：保留失败指令 / 显式切分可表示前段', () => {
  it('边界锚点：新方案 ID，指令 / ID 原样保留；prefix / retained 分区；关联原失败运行；原 plan 不变', () => {
    const plan = planFixture()
    const before = JSON.stringify(plan)
    const analysis = analyzeContinuation(makePartialEval(), plan)
    const anchor = analysis.preferred as ContinuationAnchor
    const result = createContinuationWorkingCopy(plan, anchor, { newPlanId: 'plan-cont-a-cont-1' })
    expect(result.ok).toBe(true)
    if (!result.copy) return
    expect(result.copy.mode).toBe('boundary')
    expect(result.copy.plan.id).toBe('plan-cont-a-cont-1')
    expect(result.copy.plan.name).toContain('续教副本')
    expect(result.copy.plan.commands.map((command) => command.id)).toEqual(plan.commands.map((command) => command.id))
    expect(result.copy.prefixCommandIds).toEqual(['cmd-0', 'cmd-1', 'cmd-2'])
    expect(result.copy.retainedCommandIds).toEqual(['cmd-3', 'cmd-4'])
    expect(result.copy.splitCommandId).toBeNull()
    expect(result.copy.plan.continuationOf).toEqual({
      planId: 'plan-cont-a',
      mode: 'boundary',
      anchorCommandId: 'cmd-2',
      anchorSampleIndex: 4,
    })
    expect(JSON.stringify(plan)).toBe(before)
  })

  it('采样锚点在 MoveJ 内部：显式切分前缀（新 ID + sourceCommandIds），原失败指令保留；MoveL 内部被拒', () => {
    const plan = planFixture()
    const anchor: ContinuationAnchor = {
      kind: 'sample',
      joints: j(0.055),
      aperture: 0.3,
      workpiece: 'gripped',
      phase: 'transport',
      commandId: 'cmd-2',
      commandIndex: 2,
      stepIndex: 2,
      stepId: 'cmd-2',
      sampleIndex: 3,
      time: 0.6,
    }
    const result = createContinuationWorkingCopy(plan, anchor, { newPlanId: 'plan-cont-a-cont-2' })
    expect(result.ok).toBe(true)
    if (!result.copy) return
    expect(result.copy.mode).toBe('split-prefix')
    expect(result.copy.plan.commands.map((command) => command.id)).toEqual([
      'cmd-0', 'cmd-1', 'cmd-2-prefix', 'cmd-2', 'cmd-3', 'cmd-4',
    ])
    const split = result.copy.plan.commands[2]
    expect(split.kind).toBe('MoveJ')
    if (split.kind !== 'MoveJ') return
    expect(split.targetJoints).toEqual(j(0.055))
    expect(split.sourceCommandIds).toEqual(['cmd-2'])
    expect(result.copy.prefixCommandIds).toEqual(['cmd-0', 'cmd-1', 'cmd-2-prefix'])
    expect(result.copy.retainedCommandIds).toEqual(['cmd-2', 'cmd-3', 'cmd-4'])
    expect(result.copy.splitCommandId).toBe('cmd-2-prefix')
    expect(result.copy.notes.join(' ')).toContain('sourceCommandIds')
    // 原失败指令完整保留，不被最后采样点冒充终点。
    expect(result.copy.plan.commands[3]).toEqual(plan.commands[2])
    expect(plan.commands).toHaveLength(5)

    const moveL = planFixture()
    moveL.commands[2] = {
      id: 'cmd-2', kind: 'MoveL', phase: 'transport', duration: 1,
      targetPose: { position: [0.1, 0.2, 0], quaternion: [0, 0, 0, 1] },
    }
    const rejected = createContinuationWorkingCopy(moveL, anchor, { newPlanId: 'plan-cont-a-cont-3' })
    expect(rejected.ok).toBe(false)
    expect(rejected.error).toContain('改选最近的完整指令边界')
    expect(rejected.copy).toBeNull()
  })

  it('续教副本不能复用原方案 ID', () => {
    const plan = planFixture()
    const anchor: ContinuationAnchor = {
      kind: 'boundary', joints: j(0.1), aperture: 0.3, workpiece: 'gripped', phase: 'transport',
      commandId: 'cmd-2', commandIndex: 2, stepIndex: 2, stepId: 'cmd-2', sampleIndex: 4, time: 0.8,
    }
    const result = createContinuationWorkingCopy(plan, anchor, { newPlanId: plan.id })
    expect(result.ok).toBe(false)
    expect(result.error).toContain('新的方案 ID')
  })
})
