import type { Pose, Quat, Vec3 } from './math'
import {
  MOTION_PLAN_FORMAT,
  type MotionPlan,
  type MotionPlanCommand,
  type MotionPlanCommandBase,
  type TeachPoint,
} from './motionPlan'
import type { MotionPhase, WorkpieceState } from './motion'
import {
  addTeachPoint,
  assignTeachPointCommand,
  removeTeachPoint,
  renameTeachPoint,
  reorderTeachPoint,
  toggleTeachPointVisibility,
} from './teachPoints'

/**
 * V2.0-3 运动方案编辑的纯数据层（可撤销命令、身份规则、结构校验）。
 *
 * 身份规则：
 * - 修改参数 / 阶段 / 重排：保留原指令 ID；
 * - 复制：复制出的指令使用新 ID，原指令 ID 不变；
 * - 删除后重新插入：是新 ID（不等同恢复原身份）；
 * - 撤销恢复原计划（包括原 ID 与参数），重做复现；撤销后新编辑清空重做栈；
 * - 另建方案使用新的方案 ID；未改指令的 ID 不变，来源与父方案由方案库记录。
 *
 * 本模块不做物理合法性判断（collision / IK / 超限属于验证阶段）；结构 / 类型 / 维度 /
 * 格式范围错误在这里拒绝，可表达但物理失败的方案允许进入保存与验证。
 */

export interface PlanDraftIssue {
  path: string
  code: string
  message: string
}

/** 可被外部（UI / 测试）构造的更新补丁；未出现的字段保持原值。 */
export interface PlanCommandPatch {
  label?: string
  phase?: MotionPhase
  duration?: number
  targetJoints?: number[]
  waypoints?: number[][]
  targetPose?: { position: Vec3; quaternion: Quat }
  targetAperture?: number
  endWorkpieceState?: WorkpieceState
}

export type PlanEdit =
  | { type: 'update-command'; id: string; patch: PlanCommandPatch }
  | { type: 'move-command'; id: string; direction: 'up' | 'down' }
  | { type: 'duplicate-command'; id: string }
  | { type: 'delete-command'; id: string }
  | { type: 'insert-command'; index: number; kind: MotionPlanCommand['kind'] }
  | { type: 'replace-plan'; plan: MotionPlan; reason?: string }
  | { type: 'teach-add'; point: TeachPoint }
  | { type: 'teach-remove'; id: string }
  | { type: 'teach-move'; id: string; direction: 'up' | 'down' }
  | { type: 'teach-toggle'; id: string }
  | { type: 'teach-rename'; id: string; name: string }
  | { type: 'teach-assign'; id: string; commandId: string | null }

export interface PlanEditorState {
  plan: MotionPlan
  undoStack: MotionPlan[]
  redoStack: MotionPlan[]
  /** 新指令 ID 的单调序号；撤销 / 重做不回收，避免删除后重加复用旧身份。 */
  nextOrdinal: number
  /** 可选：活动自由度数，用于维度校验（由调用方从机器人模型提供）。 */
  dof?: number
}

export interface PlanEditResult {
  state: PlanEditorState
  error: string | null
}

function clonePlan(plan: MotionPlan): MotionPlan {
  return JSON.parse(JSON.stringify(plan)) as MotionPlan
}

export function createPlanEditorState(plan: MotionPlan, dof?: number): PlanEditorState {
  return {
    plan: clonePlan(plan),
    undoStack: [],
    redoStack: [],
    nextOrdinal: plan.commands.length + 1,
    ...(dof !== undefined ? { dof } : {}),
  }
}

/** 生成新的方案 ID（另建方案）；`existingIds` 用于避免冲突、确定性递增后缀。 */
export function deriveNewPlanId(existingIds: readonly string[], baseId: string): string {
  const taken = new Set(existingIds)
  const root = baseId.replace(/-v\d+$/, '')
  let index = 2
  let candidate = `${root}-v${index}`
  while (taken.has(candidate)) {
    index += 1
    candidate = `${root}-v${index}`
  }
  return candidate
}

function nextCommandId(plan: MotionPlan, ordinal: number, prefix = 'cmd'): { id: string; nextOrdinal: number } {
  const existing = new Set(plan.commands.map((command) => command.id))
  let nextOrdinal = ordinal
  let candidate = `${prefix}-new-${nextOrdinal}`
  while (existing.has(candidate)) {
    nextOrdinal += 1
    candidate = `${prefix}-new-${nextOrdinal}`
  }
  return { id: candidate, nextOrdinal: nextOrdinal + 1 }
}

function phaseForNewCommand(kind: MotionPlanCommand['kind']): MotionPhase {
  return kind === 'Gripper' ? 'grasp' : 'transport'
}

export function defaultCommandFor(
  kind: MotionPlanCommand['kind'],
  plan: MotionPlan,
  id: string,
): MotionPlanCommand {
  const base: MotionPlanCommandBase = { id, phase: phaseForNewCommand(kind), duration: 1, label: '' }
  if (kind === 'MoveJ') {
    const last = [...plan.commands].reverse().find((command) => command.kind === 'MoveJ')
    return { ...base, kind: 'MoveJ', targetJoints: last && last.kind === 'MoveJ' ? [...last.targetJoints] : [...plan.initialJoints] }
  }
  if (kind === 'MoveL') {
    const last = [...plan.commands].reverse().find((command) => command.kind === 'MoveL')
    return {
      ...base,
      kind: 'MoveL',
      targetPose: last && last.kind === 'MoveL'
        ? { position: [...last.targetPose.position] as Vec3, quaternion: [...last.targetPose.quaternion] as Quat }
        : { position: [0, 0.3, 0], quaternion: [0, 0, 0, 1] },
    }
  }
  return { ...base, kind: 'Gripper', targetAperture: 1, endWorkpieceState: 'bin' }
}

function applyEditToPlan(
  plan: MotionPlan,
  edit: PlanEdit,
  nextOrdinal: number,
  dof?: number,
): { plan: MotionPlan; error: string | null; nextOrdinal: number } {
  if (edit.type === 'replace-plan') {
    const issues = validatePlanDraft(edit.plan, { dof })
    if (issues.length > 0) return { plan, error: `replace-plan: ${issues[0].path} ${issues[0].message}`, nextOrdinal }
    return { plan: clonePlan(edit.plan), error: null, nextOrdinal }
  }

  if (
    edit.type === 'teach-add' ||
    edit.type === 'teach-remove' ||
    edit.type === 'teach-move' ||
    edit.type === 'teach-toggle' ||
    edit.type === 'teach-rename' ||
    edit.type === 'teach-assign'
  ) {
    const outcome =
      edit.type === 'teach-add'
        ? addTeachPoint(plan, edit.point)
        : edit.type === 'teach-remove'
          ? removeTeachPoint(plan, edit.id)
          : edit.type === 'teach-move'
            ? reorderTeachPoint(plan, edit.id, edit.direction)
            : edit.type === 'teach-toggle'
              ? toggleTeachPointVisibility(plan, edit.id)
              : edit.type === 'teach-rename'
                ? renameTeachPoint(plan, edit.id, edit.name)
                : assignTeachPointCommand(plan, edit.id, edit.commandId)
    if (outcome.error) return { plan, error: outcome.error, nextOrdinal }
    return { plan: JSON.parse(JSON.stringify(outcome.plan)) as MotionPlan, error: null, nextOrdinal }
  }

  const next = clonePlan(plan)
  if (edit.type === 'update-command') {
    const index = next.commands.findIndex((command) => command.id === edit.id)
    if (index < 0) return { plan, error: `指令不存在：${edit.id}`, nextOrdinal }
    const command = next.commands[index] as MotionPlanCommand & Record<string, unknown>
    for (const [key, value] of Object.entries(edit.patch)) {
      if (value === undefined) continue
      if (key === 'kind' || key === 'id') continue
      command[key] = JSON.parse(JSON.stringify(value))
    }
    const issues = validatePlanDraft(next, { dof })
    if (issues.length > 0) return { plan, error: `${issues[0].path} ${issues[0].message}`, nextOrdinal }
    return { plan: next, error: null, nextOrdinal }
  }

  if (edit.type === 'move-command') {
    const index = next.commands.findIndex((command) => command.id === edit.id)
    if (index < 0) return { plan, error: `指令不存在：${edit.id}`, nextOrdinal }
    const target = index + (edit.direction === 'up' ? -1 : 1)
    if (target < 0 || target >= next.commands.length) return { plan: next, error: null, nextOrdinal }
    ;[next.commands[index], next.commands[target]] = [next.commands[target], next.commands[index]]
    return { plan: next, error: null, nextOrdinal }
  }

  if (edit.type === 'duplicate-command') {
    const index = next.commands.findIndex((command) => command.id === edit.id)
    if (index < 0) return { plan, error: `指令不存在：${edit.id}`, nextOrdinal }
    const copy = JSON.parse(JSON.stringify(next.commands[index])) as MotionPlanCommand
    const generated = nextCommandId(next, nextOrdinal)
    copy.id = generated.id
    next.commands.splice(index + 1, 0, copy)
    return { plan: next, error: null, nextOrdinal: generated.nextOrdinal }
  }

  if (edit.type === 'delete-command') {
    const index = next.commands.findIndex((command) => command.id === edit.id)
    if (index < 0) return { plan, error: `指令不存在：${edit.id}`, nextOrdinal }
    next.commands.splice(index, 1)
    return { plan: next, error: null, nextOrdinal }
  }

  if (edit.type === 'insert-command') {
    const index = Math.max(0, Math.min(next.commands.length, Math.trunc(edit.index)))
    const generated = nextCommandId(next, nextOrdinal)
    const command = defaultCommandFor(edit.kind, next, generated.id)
    next.commands.splice(index, 0, command)
    return { plan: next, error: null, nextOrdinal: generated.nextOrdinal }
  }

  return { plan, error: '未知编辑操作', nextOrdinal }
}

/** 应用一次编辑：成功才入撤销栈并清空重做栈；失败不改动 session。 */
export function applyPlanEdit(state: PlanEditorState, edit: PlanEdit): PlanEditResult {
  const outcome = applyEditToPlan(state.plan, edit, state.nextOrdinal, state.dof)
  if (outcome.error) return { state, error: outcome.error }
  const unchanged = JSON.stringify(outcome.plan) === JSON.stringify(state.plan)
  if (unchanged) return { state, error: null }
  return {
    state: {
      plan: outcome.plan,
      undoStack: [...state.undoStack.slice(-99), clonePlan(state.plan)],
      redoStack: [],
      nextOrdinal: outcome.nextOrdinal,
      ...(state.dof !== undefined ? { dof: state.dof } : {}),
    },
    error: null,
  }
}

export function undoPlanEdit(state: PlanEditorState): PlanEditorState {
  if (state.undoStack.length === 0) return state
  const previous = state.undoStack[state.undoStack.length - 1]
  return {
    plan: clonePlan(previous),
    undoStack: state.undoStack.slice(0, -1),
    redoStack: [...state.redoStack, clonePlan(state.plan)],
    nextOrdinal: state.nextOrdinal,
    ...(state.dof !== undefined ? { dof: state.dof } : {}),
  }
}

export function redoPlanEdit(state: PlanEditorState): PlanEditorState {
  if (state.redoStack.length === 0) return state
  const next = state.redoStack[state.redoStack.length - 1]
  return {
    plan: clonePlan(next),
    undoStack: [...state.undoStack, clonePlan(state.plan)],
    redoStack: state.redoStack.slice(0, -1),
    nextOrdinal: state.nextOrdinal,
    ...(state.dof !== undefined ? { dof: state.dof } : {}),
  }
}

export function canUndoPlan(state: PlanEditorState): boolean {
  return state.undoStack.length > 0
}
export function canRedoPlan(state: PlanEditorState): boolean {
  return state.redoStack.length > 0
}

/**
 * 另建方案：新方案 ID，指令与参数逐项复制（未改指令 ID 不变），来源标为 manual。
 * parentId / 来源关系由方案库的 PlanLibraryEntry 记录；这里不改 command IDs。
 */
export function copyPlanAsNew(
  plan: MotionPlan,
  options: { id: string; name?: string; description?: string; source?: MotionPlan['source'] },
): MotionPlan {
  const copy = clonePlan(plan)
  copy.id = options.id
  if (options.name !== undefined) copy.name = options.name
  if (options.description !== undefined) copy.description = options.description
  copy.source = options.source ?? 'manual'
  return copy
}

/**
 * 结构 / 类型 / 维度 / 格式范围校验。只写结构错误，不检查碰撞、IK、关节限位等物理失败
 * （那些由 simulate 的四层结果表达，可保存为失败方案）。
 */
export function validatePlanDraft(plan: unknown, options: { dof?: number } = {}): PlanDraftIssue[] {
  const issues: PlanDraftIssue[] = []
  const add = (path: string, code: string, message: string): void => {
    issues.push({ path, code, message })
  }
  if (!plan || typeof plan !== 'object') return [{ path: '$', code: 'not-object', message: '方案必须是对象' }]
  const draft = plan as Partial<MotionPlan>
  if (draft.format !== MOTION_PLAN_FORMAT) add('$.format', 'format', `格式版本必须为 ${MOTION_PLAN_FORMAT}`)
  if (typeof draft.id !== 'string' || draft.id.trim().length === 0) add('$.id', 'required', '方案 ID 不能为空')
  if (typeof draft.name !== 'string') add('$.name', 'type', 'name 必须是字符串')
  if (typeof draft.description !== 'string') add('$.description', 'type', 'description 必须是字符串')
  if (typeof draft.robotId !== 'string' || draft.robotId.length === 0) add('$.robotId', 'required', 'robotId 不能为空')
  if (!Array.isArray(draft.initialJoints) || !draft.initialJoints.every((value) => typeof value === 'number' && Number.isFinite(value))) {
    add('$.initialJoints', 'type', 'initialJoints 必须是有限数字数组')
  } else if (options.dof !== undefined && draft.initialJoints.length !== options.dof) {
    add('$.initialJoints', 'dimension', `初始关节角数量应为 ${options.dof}`)
  }
  if (typeof draft.sampleInterval !== 'number' || !Number.isFinite(draft.sampleInterval) || draft.sampleInterval <= 0) {
    add('$.sampleInterval', 'range', '采样间隔必须为正数')
  }
  if (!Array.isArray(draft.commands)) {
    add('$.commands', 'type', 'commands 必须是数组')
    return issues
  }
  const ids = new Set<string>()
  draft.commands.forEach((command, index) => {
    const path = `$.commands[${index}]`
    if (!command || typeof command !== 'object') {
      add(path, 'type', '指令必须是对象')
      return
    }
    const item = command as {
      id?: unknown
      kind?: unknown
      phase?: unknown
      duration?: unknown
      targetJoints?: unknown
      waypoints?: unknown
      targetPose?: Pose
      targetAperture?: unknown
      endWorkpieceState?: unknown
    }
    if (typeof item.id !== 'string' || item.id.trim().length === 0) add(`${path}.id`, 'required', '指令 ID 不能为空')
    else if (ids.has(item.id)) add(`${path}.id`, 'duplicate-id', `指令 ID 重复：${item.id}`)
    else ids.add(item.id)
    if (item.kind !== 'MoveJ' && item.kind !== 'MoveL' && item.kind !== 'Gripper') {
      add(`${path}.kind`, 'type', `不支持的指令类型：${String(item.kind)}`)
      return
    }
    if (typeof item.phase !== 'string' || !['approach', 'grasp', 'transport', 'place', 'return'].includes(item.phase)) {
      add(`${path}.phase`, 'range', `未知阶段：${String(item.phase)}`)
    }
    if (item.duration !== undefined) {
      if (typeof item.duration !== 'number' || !Number.isFinite(item.duration) || item.duration <= 0) {
        add(`${path}.duration`, 'range', 'duration 必须为正数')
      }
    }
    const numericArray = (value: unknown, expected?: number): boolean =>
      Array.isArray(value) && value.every((n) => typeof n === 'number' && Number.isFinite(n)) &&
      (expected === undefined || value.length === expected)
    if (item.kind === 'MoveJ') {
      if (!numericArray(item.targetJoints, options.dof)) add(`${path}.targetJoints`, 'dimension', 'targetJoints 维度或数值非法')
      if (item.waypoints !== undefined && (!Array.isArray(item.waypoints) || !item.waypoints.every((point) => numericArray(point, options.dof)))) {
        add(`${path}.waypoints`, 'dimension', 'waypoints 必须是关节角数组的数组')
      }
    } else if (item.kind === 'MoveL') {
      const pose = item.targetPose as Pose | undefined
      if (!pose || !numericArray(pose.position, 3)) add(`${path}.targetPose.position`, 'dimension', 'targetPose.position 必须是 3 维有限数字')
      const quaternion = pose?.quaternion
      if (!numericArray(quaternion, 4) || (quaternion as number[]).every((value) => Math.abs(value) < 1e-12)) {
        add(`${path}.targetPose.quaternion`, 'dimension', 'targetPose.quaternion 必须是 4 维非零有限四元数')
      }
      if (item.targetJoints !== undefined && !numericArray(item.targetJoints, options.dof)) {
        add(`${path}.targetJoints`, 'dimension', 'targetJoints 维度或数值非法')
      }
    } else {
      if (typeof item.targetAperture !== 'number' || !Number.isFinite(item.targetAperture) || item.targetAperture < 0 || item.targetAperture > 1) {
        add(`${path}.targetAperture`, 'range', 'targetAperture 必须在 [0,1]')
      }
      if (!['bin', 'gripped', 'placed'].includes(item.endWorkpieceState as string)) {
        add(`${path}.endWorkpieceState`, 'range', 'endWorkpieceState 非法')
      }
    }
  })
  return issues
}

/** 检查夹持动作上下游的明显连接问题（仅提示，不阻止保存；可由验证阶段拒绝）。 */
export function planConnectionWarnings(plan: MotionPlan): string[] {
  const warnings: string[] = []
  let state: WorkpieceState = 'bin'
  plan.commands.forEach((command, index) => {
    if (command.kind === 'Gripper') {
      if (command.endWorkpieceState === 'gripped' && state === 'gripped') {
        warnings.push(`指令 ${command.id}（第 ${index + 1} 条）：已夹持状态下再次闭合夹爪`)
      }
      if (command.endWorkpieceState === 'placed' && state !== 'gripped') {
        warnings.push(`指令 ${command.id}（第 ${index + 1} 条）：未夹持就释放工件`)
      }
      state = command.endWorkpieceState
    }
  })
  return warnings
}
