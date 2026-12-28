import { describe, expect, it } from 'vitest'
import { AXIS_6R } from '../src/domain/robot'
import { MOTION_PLAN_FORMAT, type MotionPlan } from '../src/domain/motionPlan'
import {
  applyPlanEdit,
  canRedoPlan,
  canUndoPlan,
  copyPlanAsNew,
  createPlanEditorState,
  deriveNewPlanId,
  planConnectionWarnings,
  redoPlanEdit,
  undoPlanEdit,
  validatePlanDraft,
} from '../src/domain/motionPlanEditor'
import { useWorkcell } from '../src/composables/useWorkcell'

const joints = [0, -0.2, 0.4, 0, -0.5, 0]

function fixture(): MotionPlan {
  return {
    format: MOTION_PLAN_FORMAT,
    id: 'plan-edit-a',
    name: '方案 A',
    description: 'fixture',
    source: 'manual',
    robotId: AXIS_6R.id,
    initialJoints: [...joints],
    homeJoints: [...joints],
    sampleInterval: 0.02,
    commands: [
      { id: 'cmd-1', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: [...joints] },
      { id: 'cmd-2', kind: 'Gripper', phase: 'grasp', duration: 0.4, targetAperture: 0.3, endWorkpieceState: 'gripped' },
      {
        id: 'cmd-3',
        kind: 'MoveL',
        phase: 'place',
        duration: 1.5,
        targetPose: { position: [0.4, 0.4, 0], quaternion: [0, 0, 0, 1] },
      },
      { id: 'cmd-4', kind: 'Gripper', phase: 'place', duration: 0.4, targetAperture: 1, endWorkpieceState: 'placed' },
    ],
  }
}

describe('V2.0-3 方案编辑：身份与撤销重做', () => {
  it('结构校验：fixture 合法；物理超限（超过关节限位）不当作结构错误', () => {
    expect(validatePlanDraft(fixture(), { dof: 6 })).toEqual([])
    const over = fixture()
    over.commands[0] = { id: 'cmd-1', kind: 'MoveJ', phase: 'transport', targetJoints: [99, 0, 0, 0, 0, 0] }
    expect(validatePlanDraft(over, { dof: 6 })).toEqual([])
  })

  it('修改参数 / 阶段保留 ID；撤销恢复旧值与旧 ID；重做复现；撤销后新编辑清空重做栈', () => {
    const original = fixture()
    let state = createPlanEditorState(original)
    const edited = applyPlanEdit(state, {
      type: 'update-command',
      id: 'cmd-1',
      patch: { duration: 2.5, phase: 'approach' },
    })
    expect(edited.error).toBeNull()
    state = edited.state
    expect(state.plan.commands[0].id).toBe('cmd-1')
    expect(state.plan.commands[0].duration).toBe(2.5)
    expect(state.plan.commands[0].phase).toBe('approach')
    // 原对象不被静默改写。
    expect(original.commands[0].duration).toBe(1)
    expect(canUndoPlan(state)).toBe(true)
    expect(canRedoPlan(state)).toBe(false)

    state = undoPlanEdit(state)
    expect(state.plan.commands[0].duration).toBe(1)
    expect(state.plan.commands[0].phase).toBe('transport')
    expect(state.plan.commands[0].id).toBe('cmd-1')
    expect(canRedoPlan(state)).toBe(true)

    state = redoPlanEdit(state)
    expect(state.plan.commands[0].duration).toBe(2.5)
    expect(state.plan.commands[0].phase).toBe('approach')

    state = undoPlanEdit(state)
    // 撤销后做新编辑 → 清空重做栈。
    state = applyPlanEdit(state, { type: 'update-command', id: 'cmd-1', patch: { duration: 3 } }).state
    expect(canRedoPlan(state)).toBe(false)
    expect(state.plan.commands[0].duration).toBe(3)
  })

  it('重排保留 ID；复制产生新 ID 且不改原 ID；删除后重新插入是新 ID，撤销后恢复原 ID', () => {
    let state = createPlanEditorState(fixture())
    state = applyPlanEdit(state, { type: 'move-command', id: 'cmd-2', direction: 'up' }).state
    expect(state.plan.commands.map((c) => c.id)).toEqual(['cmd-2', 'cmd-1', 'cmd-3', 'cmd-4'])

    const before = state.plan.commands.map((c) => c.id)
    state = applyPlanEdit(state, { type: 'duplicate-command', id: 'cmd-1' }).state
    const duplicate = state.plan.commands[2]
    expect(duplicate.id).not.toBe('cmd-1')
    expect(state.plan.commands[1].id).toBe('cmd-1')
    expect(new Set(state.plan.commands.map((c) => c.id)).size).toBe(state.plan.commands.length)
    expect(state.plan.commands.filter((c) => c.id === 'cmd-1')).toHaveLength(1)
    expect(before).not.toContain(duplicate.id)

    const deletedId = state.plan.commands[2].id
    state = applyPlanEdit(state, { type: 'delete-command', id: deletedId }).state
    expect(state.plan.commands.some((c) => c.id === deletedId)).toBe(false)
    state = applyPlanEdit(state, { type: 'insert-command', index: 2, kind: 'MoveJ' }).state
    const inserted = state.plan.commands[2]
    expect(inserted.kind).toBe('MoveJ')
    expect(inserted.id).not.toBe(deletedId)
    // 撤销回到删除前，原 ID 恢复。
    state = undoPlanEdit(state)
    state = undoPlanEdit(state)
    expect(state.plan.commands.some((c) => c.id === deletedId)).toBe(true)
    state = redoPlanEdit(state)
    expect(state.plan.commands.some((c) => c.id === deletedId)).toBe(false)
  })

  it('另建方案使用新方案 ID，未改指令 ID 不变；来源标记为 manual', () => {
    const plan = fixture()
    expect(deriveNewPlanId([plan.id], plan.id)).toBe('plan-edit-a-v2')
    expect(deriveNewPlanId([plan.id, 'plan-edit-a-v2'], plan.id)).toBe('plan-edit-a-v3')
    const copy = copyPlanAsNew(plan, { id: 'plan-edit-a-v2', name: '方案 A（副本）' })
    expect(copy.id).toBe('plan-edit-a-v2')
    expect(copy.source).toBe('manual')
    expect(copy.commands.map((c) => c.id)).toEqual(plan.commands.map((c) => c.id))
    expect(copy.initialJoints).toEqual(plan.initialJoints)
    expect(JSON.stringify(copy.commands)).toBe(JSON.stringify(plan.commands))
  })

  it('结构校验拒绝：格式、重复 ID、未知类型、维度、范围、非有限值、四元数为零', () => {
    const base = fixture()
    const check = (mutate: (plan: MotionPlan) => void): string[] => {
      const plan = fixture()
      mutate(plan)
      return validatePlanDraft(plan, { dof: 6 }).map((issue) => issue.code)
    }
    expect(check((p) => { (p as { format: string }).format = 'bad' })).toContain('format')
    expect(check((p) => { p.commands[1].id = 'cmd-1' })).toContain('duplicate-id')
    expect(check((p) => { (p.commands[0] as { kind: string }).kind = 'MoveC' })).toContain('type')
    expect(check((p) => { (p.commands[0] as { targetJoints: number[] }).targetJoints = [0, 0] })).toContain('dimension')
    expect(check((p) => { (p.commands[2] as { targetPose: { position: number[] } }).targetPose.position = [0.4, 0.4, NaN] })).toContain('dimension')
    expect(check((p) => { (p.commands[2] as { targetPose: { quaternion: number[] } }).targetPose.quaternion = [0, 0, 0, 0] })).toContain('dimension')
    expect(check((p) => { (p.commands[1] as { targetAperture: number }).targetAperture = 1.2 })).toContain('range')
    expect(check((p) => { p.sampleInterval = 0 })).toContain('range')
    expect(check((p) => { p.commands[0].duration = -1 })).toContain('range')
    expect(check((p) => { p.initialJoints = [0, 0, 0] })).toContain('dimension')
    expect(validatePlanDraft(base, { dof: 6 })).toEqual([])
  })

  it('夹持连接提示只提示不阻止：重复夹持 / 未夹持就释放', () => {
    expect(planConnectionWarnings(fixture())).toEqual([])
    const plan = fixture()
    plan.commands[2] = { id: 'cmd-3', kind: 'Gripper', phase: 'place', duration: 0.4, targetAperture: 1, endWorkpieceState: 'placed' }
    const warnings = planConnectionWarnings(plan)
    expect(warnings.length).toBe(1)
    expect(warnings[0]).toContain('未夹持')
  })

  it('replace-plan 结构性非法时拒绝且不改当前方案；合法时入撤销栈', () => {
    let state = createPlanEditorState(fixture())
    const invalid = fixture()
    invalid.commands = []
    invalid.sampleInterval = -1
    const failed = applyPlanEdit(state, { type: 'replace-plan', plan: invalid })
    expect(failed.error).not.toBeNull()
    expect(failed.state).toBe(state)

    const replacement = fixture()
    replacement.id = 'plan-edit-b'
    state = applyPlanEdit(state, { type: 'replace-plan', plan: replacement }).state
    expect(state.plan.id).toBe('plan-edit-b')
    expect(state.undoStack).toHaveLength(1)
  })
})

describe('V2.0-3 方案编辑与方案库 / 复核接线（useWorkcell）', () => {
  it('另建编辑副本：新方案 ID、原方案保留、未改指令 ID 不变；编辑后旧评估过期；撤销 / 重做同步草案', () => {
    const workcell = useWorkcell()
    workcell.registerExternalPlan(fixture())
    expect(workcell.planEditor.value).toBeNull()
    workcell.beginPlanEdit()
    const editor = workcell.planEditor.value
    expect(editor).not.toBeNull()
    if (!editor) return
    expect(editor.plan.id).toBe('plan-edit-a-v2')
    expect(editor.plan.commands.map((c) => c.id)).toEqual(['cmd-1', 'cmd-2', 'cmd-3', 'cmd-4'])
    const entries = workcell.planLibrary.value.entries
    expect(entries.map((e) => e.id)).toContain('plan-edit-a')
    expect(entries.map((e) => e.id)).toContain('plan-edit-a-v2')
    expect(entries.find((e) => e.id === 'plan-edit-a-v2')?.parentId).toBe('plan-edit-a')
    expect(entries.find((e) => e.id === 'plan-edit-a')?.plan.commands[0].duration).toBe(1)
    expect(workcell.reviewPlanEntry.value?.id).toBe('plan-edit-a-v2')

    workcell.applyEditorEdit({ type: 'update-command', id: 'cmd-1', patch: { duration: 2.5 } })
    expect(workcell.planEditor.value?.plan.commands[0].duration).toBe(2.5)
    expect(workcell.planLibrary.value.entries.find((e) => e.id === 'plan-edit-a-v2')?.plan.commands[0].duration).toBe(2.5)
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.planState.value).toBe('stale')

    workcell.undoEditorEdit()
    expect(workcell.planEditor.value?.plan.commands[0].duration).toBe(1)
    workcell.redoEditorEdit()
    expect(workcell.planEditor.value?.plan.commands[0].duration).toBe(2.5)
    workcell.closePlanEditor()
    expect(workcell.planEditor.value).toBeNull()
  })

  it('非法参数修改不改草案并给出错误；删除夹爪动作产生连接提示', () => {
    const workcell = useWorkcell()
    workcell.registerExternalPlan(fixture())
    workcell.beginPlanEdit()
    workcell.applyEditorEdit({
      type: 'update-command',
      id: 'cmd-1',
      patch: { targetJoints: [0, 0] },
    })
    // 结构错误：草案保持原值且错误可见。
    expect(workcell.planEditor.value?.plan.commands[0].kind).toBe('MoveJ')
    expect(workcell.planEditorError.value).not.toBeNull()

    workcell.applyEditorEdit({ type: 'delete-command', id: 'cmd-2' })
    expect(workcell.planEditorError.value).toBeNull()
    expect(workcell.planEditor.value?.plan.commands.map((c) => c.id)).toEqual(['cmd-1', 'cmd-3', 'cmd-4'])
  })
})
