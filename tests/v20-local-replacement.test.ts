import { describe, expect, it } from 'vitest'
import { AXIS_6R } from '../src/domain/robot'
import { MOTION_PLAN_FORMAT, type MotionPlan } from '../src/domain/motionPlan'
import { teachPointFromJog, teachPointFromPose, addTeachPoint } from '../src/domain/teachPoints'
import {
  inspectReplaceableRange,
  mapSampleRangeToCommands,
  planLocalReplacement,
} from '../src/domain/localReplacement'
import type { CompiledSequence } from '../src/domain/motion'
import { useWorkcell } from '../src/composables/useWorkcell'

const j = (x: number) => [x, 0, 0, 0, 0, 0]

function fixture(): MotionPlan {
  return {
    format: MOTION_PLAN_FORMAT,
    id: 'plan-local-a',
    name: '局部替换样例',
    description: '',
    source: 'manual',
    robotId: AXIS_6R.id,
    initialJoints: [...j(0)],
    homeJoints: [...j(0)],
    sampleInterval: 0.02,
    commands: [
      { id: 'cmd-0', kind: 'MoveJ', phase: 'approach', duration: 1, targetJoints: j(0) },
      { id: 'cmd-1', kind: 'Gripper', phase: 'grasp', duration: 0.4, targetAperture: 0.3, endWorkpieceState: 'gripped' },
      { id: 'cmd-2', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: j(0.1) },
      { id: 'cmd-3', kind: 'MoveJ', phase: 'transport', duration: 1.2, targetJoints: j(0.2) },
      { id: 'cmd-4', kind: 'MoveJ', phase: 'transport', duration: 0.8, targetJoints: j(0.3) },
      { id: 'cmd-5', kind: 'MoveJ', phase: 'place', duration: 1, targetJoints: j(0.4) },
      { id: 'cmd-6', kind: 'Gripper', phase: 'place', duration: 0.4, targetAperture: 1, endWorkpieceState: 'placed' },
    ],
  }
}

describe('V2.0-5 局部替换：样本 → 指令映射与可替换范围检查', () => {
  it('由样本区间经 stepIndex 定位跨指令区间；越界 / 不连续 / 重访被拒', () => {
    const sequence = {
      steps: [
        { spec: { id: 'cmd-2' } },
        { spec: { id: 'cmd-3' } },
        { spec: { id: 'cmd-4' } },
      ],
      samples: [
        { stepIndex: 0 },
        { stepIndex: 0 },
        { stepIndex: 1 },
        { stepIndex: 1 },
        { stepIndex: 2 },
      ],
    } as unknown as Pick<CompiledSequence, 'steps' | 'samples'>
    const mapped = mapSampleRangeToCommands(sequence, 1, 3)
    expect(mapped.ok).toBe(true)
    expect(mapped.commandIds).toEqual(['cmd-2', 'cmd-3'])
    expect(mapSampleRangeToCommands(sequence, -1, 2).ok).toBe(false)
    expect(mapSampleRangeToCommands(sequence, 3, 1).ok).toBe(false)
    expect(mapSampleRangeToCommands(sequence, 0, 9).error).toContain('越界')

    const nonContiguous = {
      ...sequence,
      samples: [
        { stepIndex: 0 },
        { stepIndex: 2 },
      ],
    } as unknown as Pick<CompiledSequence, 'steps' | 'samples'>
    expect(mapSampleRangeToCommands(nonContiguous, 0, 1).error).toContain('不连续')
  })

  it('连续 transport MoveJ 且夹持固定 → 可替换；给出边界关节 / 原时长 / 后续指令', () => {
    const plan = fixture()
    const inspected = inspectReplaceableRange(plan, ['cmd-2', 'cmd-3'])
    expect(inspected.ok).toBe(true)
    expect(inspected.fromIndex).toBe(2)
    expect(inspected.toIndex).toBe(3)
    expect(inspected.stateBefore).toBe('gripped')
    expect(inspected.stateAfter).toBe('gripped')
    expect(inspected.boundary).toEqual({ startJoints: j(0), endJoints: j(0.2) })
    expect(inspected.originalDuration).toBeCloseTo(2.2, 9)
    expect(inspected.laterCommandIds).toEqual(['cmd-4', 'cmd-5', 'cmd-6'])
  })

  it('跨夹爪动作 / 跨阶段 / 非 MoveJ / 不连续 / 未夹持 一律拒绝并说明原因', () => {
    const plan = fixture()
    const crossGripper = inspectReplaceableRange(plan, ['cmd-1', 'cmd-2'])
    expect(crossGripper.ok).toBe(false)
    expect(crossGripper.errors.join('；')).toContain('夹爪动作')

    const crossPhase = inspectReplaceableRange(plan, ['cmd-3', 'cmd-4', 'cmd-5'])
    expect(crossPhase.ok).toBe(false)
    expect(crossPhase.errors.join('；')).toContain('place')

    const gap = inspectReplaceableRange(plan, ['cmd-2', 'cmd-4'])
    expect(gap.ok).toBe(false)
    expect(gap.errors.join('；')).toContain('连续')

    const notGripped = inspectReplaceableRange(plan, ['cmd-0'])
    expect(notGripped.ok).toBe(false)
    expect(notGripped.errors.join('；')).toContain('夹持状态')
  })
})

describe('V2.0-5 局部替换：写入工作副本与整次撤销', () => {
  it('替换结果作为一次 replace-plan 编辑写入编辑副本（不改基准）；撤销恢复原区间与原 ID', () => {
    const workcell = useWorkcell()
    workcell.registerExternalPlan(fixture())
    workcell.beginPlanEdit()
    const base = workcell.planEditor.value?.plan
    expect(base).toBeDefined()
    if (!base) return
    const originalCommands = JSON.stringify(base.commands)
    const result = planLocalReplacement(base, { commandIds: ['cmd-2', 'cmd-3'], mode: 'direct', duration: 2.5 })
    expect(result.ok).toBe(true)
    if (!result.plan) return
    workcell.applyEditorEdit({ type: 'replace-plan', plan: result.plan })
    expect(workcell.planEditorError.value).toBeNull()
    expect(workcell.planEditor.value?.plan.commands.map((command) => command.id)).toEqual([
      'cmd-0', 'cmd-1', 'cmd-repl-1', 'cmd-4', 'cmd-5', 'cmd-6',
    ])
    expect(workcell.planState.value).toBe('stale')
    // 基准（原方案）不变。
    expect(
      workcell.planLibrary.value.entries.find((entry) => entry.id === 'plan-local-a')?.plan.commands.map((c) => c.id),
    ).toEqual(fixture().commands.map((command) => command.id))

    workcell.undoEditorEdit()
    expect(JSON.stringify(workcell.planEditor.value?.plan.commands)).toBe(originalCommands)
    expect(workcell.planEditor.value?.plan.commands.some((command) => command.id === 'cmd-repl-1')).toBe(false)

    workcell.redoEditorEdit()
    expect(workcell.planEditor.value?.plan.commands.some((command) => command.id === 'cmd-repl-1')).toBe(true)
  })

  it('useWorkcell 预览 / 放弃 / 确认：预览不改方案，非法区间的错误说明原因，确认后可撤销', () => {
    const workcell = useWorkcell()
    workcell.registerExternalPlan(fixture())
    workcell.beginPlanEdit()
    const before = JSON.stringify(workcell.planEditor.value?.plan.commands)

    expect(workcell.previewLocalReplacement({ commandIds: ['cmd-2', 'cmd-3'], mode: 'direct', duration: 2.5 })).toBe(true)
    expect(workcell.localReplacementError.value).toBeNull()
    expect(workcell.localReplacementPreview.value?.newCommandId).toBe('cmd-repl-1')
    expect(workcell.localReplacementPreview.value?.timeShiftSeconds).toBeCloseTo(0.3, 9)
    // 预览不写入。
    expect(JSON.stringify(workcell.planEditor.value?.plan.commands)).toBe(before)

    workcell.abandonLocalReplacement()
    expect(workcell.localReplacementPreview.value).toBeNull()
    expect(workcell.localReplacementError.value).toBeNull()
    expect(JSON.stringify(workcell.planEditor.value?.plan.commands)).toBe(before)

    expect(workcell.previewLocalReplacement({ commandIds: ['cmd-1', 'cmd-2'], mode: 'direct' })).toBe(false)
    expect(workcell.localReplacementError.value).toContain('夹爪动作')
    expect(workcell.localReplacementPreview.value).toBeNull()

    expect(workcell.previewLocalReplacement({ commandIds: ['cmd-2', 'cmd-3'], mode: 'direct', duration: 2.5 })).toBe(true)
    expect(workcell.confirmLocalReplacement()).toBe(true)
    expect(workcell.localReplacementPreview.value).toBeNull()
    expect(workcell.localReplacementError.value).toBeNull()
    expect(workcell.planEditor.value?.plan.commands.some((command) => command.id === 'cmd-repl-1')).toBe(true)
    expect(workcell.planState.value).toBe('stale')

    workcell.undoEditorEdit()
    expect(workcell.planEditor.value?.plan.commands.some((command) => command.id === 'cmd-repl-1')).toBe(false)
    expect(JSON.stringify(workcell.planEditor.value?.plan.commands)).toBe(before)
  })
})

describe('V2.0-5 局部替换：直接连接 / 经示教点 / 仅重规划', () => {
  it('直接连接：区间替换为一条新 MoveJ，保留来源映射；区间外指令逐位不变；记录时长变化与后续平移', () => {
    const plan = fixture()
    const before = JSON.stringify(plan)
    const result = planLocalReplacement(plan, { commandIds: ['cmd-2', 'cmd-3'], mode: 'direct', duration: 2.5 })
    expect(result.ok).toBe(true)
    if (!result.plan || !result.preview) return
    expect(result.plan.commands.map((command) => command.id)).toEqual([
      'cmd-0', 'cmd-1', 'cmd-repl-1', 'cmd-4', 'cmd-5', 'cmd-6',
    ])
    const replacement = result.plan.commands[2]
    expect(replacement.kind).toBe('MoveJ')
    if (replacement.kind !== 'MoveJ') return
    expect(replacement.phase).toBe('transport')
    expect(replacement.targetJoints).toEqual(j(0.2))
    expect(replacement.sourceCommandIds).toEqual(['cmd-2', 'cmd-3'])
    expect(replacement.duration).toBe(2.5)
    expect(replacement.waypoints).toBeUndefined()
    expect(result.preview.timeShiftSeconds).toBeCloseTo(0.3, 9)
    expect(result.preview.laterCommandIds).toEqual(['cmd-4', 'cmd-5', 'cmd-6'])
    expect(result.preview.boundaryStartJoints).toEqual(j(0))
    expect(result.preview.boundaryEndJoints).toEqual(j(0.2))

    // 区间外指令（含参数与 ID）不变；原 plan 不被改写。
    const originals = fixture()
    for (const id of ['cmd-0', 'cmd-1', 'cmd-4', 'cmd-5', 'cmd-6']) {
      expect(result.plan.commands.find((command) => command.id === id)).toEqual(originals.commands.find((command) => command.id === id))
    }
    expect(JSON.stringify(plan)).toBe(before)
    // 默认时长沿用原区间总时长。
    const noDuration = planLocalReplacement(plan, { commandIds: ['cmd-2', 'cmd-3'], mode: 'direct' })
    expect(noDuration.preview?.durationAfter).toBeCloseTo(2.2, 9)
    expect(noDuration.preview?.timeShiftSeconds).toBeCloseTo(0, 9)
  })

  it('经示教点分段：示教点关节成为稳定 waypoints / waypointIds，点绑定新指令；缺关节 / 维数不符被拒', () => {
    const plan = fixture()
    const a = teachPointFromJog({ id: 'tp-001', joints: j(0.15) })
    const b = teachPointFromJog({ id: 'tp-002', joints: j(0.18) })
    const withPoints = addTeachPoint(addTeachPoint(plan, a).plan, b).plan
    const result = planLocalReplacement(withPoints, {
      commandIds: ['cmd-2', 'cmd-3'], mode: 'via-teach-points', teachPointIds: ['tp-001', 'tp-002'], duration: 3,
    })
    expect(result.ok).toBe(true)
    if (!result.plan || !result.preview) return
    const replacement = result.plan.commands[2]
    expect(replacement.kind).toBe('MoveJ')
    if (replacement.kind !== 'MoveJ') return
    expect(replacement.waypoints).toEqual([j(0), j(0.15), j(0.18), j(0.2)])
    expect(replacement.waypointIds).toEqual(['cmd-repl-1-start', 'tp-001', 'tp-002', 'cmd-repl-1-end'])
    expect(result.preview.addedTeachPointIds).toEqual(['tp-001', 'tp-002'])
    expect(result.plan.teachPoints?.find((point) => point.id === 'tp-001')?.commandId).toBe('cmd-repl-1')
    expect(result.plan.teachPoints?.find((point) => point.id === 'tp-001')?.motion).toBe('MoveJ')
    expect(result.preview.waypointCount).toBe(4)

    expect(planLocalReplacement(withPoints, { commandIds: ['cmd-2', 'cmd-3'], mode: 'via-teach-points' }).ok).toBe(false)
    const poseOnly = addTeachPoint(plan, teachPointFromPose({ id: 'tp-003', pose: { position: [0.1, 0.2, 0], quaternion: [0, 0, 0, 1] } })).plan
    expect(planLocalReplacement(poseOnly, { commandIds: ['cmd-2', 'cmd-3'], mode: 'via-teach-points', teachPointIds: ['tp-003'] }).error).toContain('没有关节角')
    expect(planLocalReplacement(withPoints, { commandIds: ['cmd-2', 'cmd-3'], mode: 'via-teach-points', teachPointIds: ['nope'] }).error).toContain('不存在')
  })

  it('仅重规划区间：使用调用方 viaJoints 形成无新示教点的稳定路点；无 via 被拒；非法区间不改 plan', () => {
    const plan = fixture()
    const via = [j(0.12), j(0.18)]
    const result = planLocalReplacement(plan, { commandIds: ['cmd-2', 'cmd-3'], mode: 'replan-only', viaJoints: via, duration: 2 })
    expect(result.ok).toBe(true)
    if (!result.plan || !result.preview) return
    const replacement = result.plan.commands[2]
    if (replacement.kind !== 'MoveJ') return
    expect(replacement.waypoints).toEqual([j(0), j(0.12), j(0.18), j(0.2)])
    expect(replacement.waypointIds).toEqual(['cmd-repl-1-wp-01', 'cmd-repl-1-wp-02', 'cmd-repl-1-wp-03', 'cmd-repl-1-wp-04'])
    expect(result.preview.addedTeachPointIds).toEqual([])
    expect(result.plan.teachPoints).toBeUndefined()

    expect(planLocalReplacement(plan, { commandIds: ['cmd-2', 'cmd-3'], mode: 'replan-only' }).ok).toBe(false)
    expect(planLocalReplacement(plan, { commandIds: ['cmd-2', 'cmd-3'], mode: 'replan-only', viaJoints: [[0.1, 0]] }).error).toContain('维数')

    const rejected = planLocalReplacement(plan, { commandIds: ['cmd-4', 'cmd-5'], mode: 'direct' })
    expect(rejected.ok).toBe(false)
    expect(rejected.plan).toBeNull()
    expect(rejected.error).toContain('place')
  })
})
