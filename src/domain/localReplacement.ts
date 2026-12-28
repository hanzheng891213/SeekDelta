import type { MotionPlan, MotionPlanCommand } from './motionPlan'
import type { CompiledSequence } from './motion'

/**
 * V2.0-5 B · 完整轨迹局部替换（第一版可替换范围）的纯领域层。
 *
 * 第一版范围：搬运阶段内、夹持状态固定的连续 MoveJ 指令区间。取放直线、夹爪动作、
 * 跨阶段事件可以定位，但超出范围时明确拒绝并说明原因，不自动跨越工艺边界。
 *
 * 三种编辑方式：
 * - direct：直接连接两端关节（不新增点），由 MoveJ 从上一指令末态直达区间终点；
 * - via-teach-points：经示教点分段（把所选示教点关节插为 MoveJ 路点，waypointIds 稳定）；
 * - replan-only：仅重规划区间（不新增点；viaJoints 由调用方取自路径规划器）。
 *
 * 本模块不运行仿真 / 求解；替换后的 plan 仍需经完整编译与 simulate 验证才能获得许可。
 */

export type LocalReplacementMode = 'direct' | 'via-teach-points' | 'replan-only'

export interface SampleRangeToCommands {
  ok: boolean
  error: string | null
  commandIds: string[]
  fromSampleIndex: number
  toSampleIndex: number
}

/** 编译时已由 sample.stepIndex → sequence.steps[].spec.id 建立映射；这里按样本区间定位全部相关指令。 */
export function mapSampleRangeToCommands(
  sequence: Pick<CompiledSequence, 'steps' | 'samples'>,
  fromSampleIndex: number,
  toSampleIndex: number,
): SampleRangeToCommands {
  const from = Math.trunc(fromSampleIndex)
  const to = Math.trunc(toSampleIndex)
  const fail = (error: string): SampleRangeToCommands => ({
    ok: false,
    error,
    commandIds: [],
    fromSampleIndex: from,
    toSampleIndex: to,
  })
  if (!Number.isFinite(from) || !Number.isFinite(to)) return fail('样本索引非法')
  if (from < 0 || to >= sequence.samples.length || from > to) return fail('样本区间越界或起止颠倒')
  const commandIds: string[] = []
  const stepIndices: number[] = []
  for (let index = from; index <= to; index += 1) {
    const stepIndex = sequence.samples[index]?.stepIndex
    if (typeof stepIndex !== 'number' || stepIndex < 0 || stepIndex >= sequence.steps.length) {
      return fail(`样本 ${index} 没有可定位的指令`)
    }
    if (stepIndices[stepIndices.length - 1] !== stepIndex) {
      if (stepIndices.includes(stepIndex)) return fail('样本区间的步序不连续（同一步重复出现）')
      stepIndices.push(stepIndex)
      commandIds.push(sequence.steps[stepIndex].spec.id)
    }
  }
  for (let index = 1; index < stepIndices.length; index += 1) {
    if (stepIndices[index] !== stepIndices[index - 1] + 1) return fail('样本区间跨了不连续指令，请重新选择边界')
  }
  return { ok: true, error: null, commandIds, fromSampleIndex: from, toSampleIndex: to }
}

export interface ReplaceableRangeInspection {
  ok: boolean
  errors: string[]
  fromIndex: number | null
  toIndex: number | null
  originalCommandIds: string[]
  boundary: { startJoints: number[]; endJoints: number[] } | null
  originalDuration: number
  laterCommandIds: string[]
  stateBefore: string | null
  stateAfter: string | null
}

function previousEndJoints(plan: MotionPlan, commandIndex: number): number[] | null {
  for (let index = commandIndex - 1; index >= 0; index -= 1) {
    const command = plan.commands[index]
    if (command.kind === 'MoveJ') return [...command.targetJoints]
    if (command.kind === 'MoveL' && command.targetJoints) return [...command.targetJoints]
  }
  return [...plan.initialJoints]
}

function gripperStateAt(plan: MotionPlan, beforeIndex: number): string {
  let state = 'bin'
  for (let index = 0; index < beforeIndex; index += 1) {
    const command = plan.commands[index]
    if (command.kind === 'Gripper') state = command.endWorkpieceState
  }
  return state
}

/**
 * 检查可替换范围：连续 MoveJ、全在 transport 阶段、区间前后均为 gripped（夹持状态固定）、
 * 且两端关节可确定。任何不满足都给出明确原因（不自动跨越夹爪动作 / 工艺边界）。
 */
export function inspectReplaceableRange(plan: MotionPlan, commandIds: readonly string[]): ReplaceableRangeInspection {
  const errors: string[] = []
  const base: ReplaceableRangeInspection = {
    ok: false,
    errors,
    fromIndex: null,
    toIndex: null,
    originalCommandIds: [...commandIds],
    boundary: null,
    originalDuration: 0,
    laterCommandIds: [],
    stateBefore: null,
    stateAfter: null,
  }
  if (commandIds.length === 0) {
    errors.push('未选择要替换的区间')
    return base
  }
  const indices = commandIds.map((id) => plan.commands.findIndex((command) => command.id === id))
  if (indices.some((index) => index < 0)) {
    errors.push('区间包含不存在的指令')
    return base
  }
  const fromIndex = Math.min(...indices)
  const toIndex = Math.max(...indices)
  const set = new Set(indices)
  for (let index = fromIndex; index <= toIndex; index += 1) {
    if (!set.has(index)) {
      errors.push('区间必须覆盖连续的完整指令，不能跳过中间指令')
      break
    }
  }
  base.fromIndex = fromIndex
  base.toIndex = toIndex
  for (let index = fromIndex; index <= toIndex; index += 1) {
    const command = plan.commands[index]
    if (command.kind === 'Gripper') {
      errors.push(`区间包含夹爪动作 ${command.id}：第一版不允许跨夹爪动作 / 工艺边界`)
    } else if (command.phase !== 'transport') {
      errors.push(`指令 ${command.id} 的阶段是 ${command.phase}，超出第一版搬运阶段可替换范围`)
    } else if (command.kind !== 'MoveJ') {
      errors.push(`指令 ${command.id} 是 ${command.kind}，第一版仅支持连续 MoveJ 区间`)
    }
  }
  const stateBefore = gripperStateAt(plan, fromIndex)
  const stateAfter = gripperStateAt(plan, toIndex + 1)
  base.stateBefore = stateBefore
  base.stateAfter = stateAfter
  if (stateBefore !== 'gripped' || stateAfter !== 'gripped') {
    errors.push('区间必须处于夹持状态固定的搬运段（前后均为 gripped）')
  }
  const first = plan.commands[Math.min(...indices.filter((index) => index >= 0))]
  const last = plan.commands[Math.max(...indices.filter((index) => index >= 0))]
  if (first?.kind !== 'MoveJ' || last?.kind !== 'MoveJ') {
    errors.push('区间两端必须是可确定终点关节的 MoveJ 指令')
  } else {
    const startJoints = previousEndJoints(plan, fromIndex)
    if (!startJoints) errors.push('无法确定区间起点关节')
    else base.boundary = { startJoints, endJoints: [...last.targetJoints] }
  }
  base.originalDuration = plan.commands
    .slice(fromIndex, toIndex + 1)
    .reduce((sum, command) => sum + (command.duration ?? 0), 0)
  base.laterCommandIds = plan.commands.slice(toIndex + 1).map((command) => command.id)
  // 区间内第一 / 最后指令之外的完整原区间校验已通过（无中间缺失）才可执行。
  base.ok = errors.length === 0 && base.boundary !== null
  return base
}

function nextReplacementCommandId(plan: MotionPlan): string {
  const existing = new Set(plan.commands.map((command) => command.id))
  let index = 1
  while (existing.has(`cmd-repl-${index}`)) index += 1
  return `cmd-repl-${index}`
}

export interface LocalReplacementRequest {
  commandIds: readonly string[]
  mode: LocalReplacementMode
  /** via-teach-points 必填；点必须有 joints，且数量与边界一致。 */
  teachPointIds?: readonly string[]
  /** replan-only 必填：调用方（规划器）给出的区间内关节路点（不含起终点）。 */
  viaJoints?: readonly (readonly number[])[]
  /** 新指令名义时长；缺省沿用原区间总时长。 */
  duration?: number
  label?: string
}

export interface LocalReplacementPreview {
  mode: LocalReplacementMode
  replacedCommandIds: string[]
  newCommandId: string
  addedTeachPointIds: string[]
  waypointCount: number
  boundaryStartJoints: number[]
  boundaryEndJoints: number[]
  durationBefore: number
  durationAfter: number
  timeShiftSeconds: number
  laterCommandIds: string[]
}

export interface LocalReplacementResult {
  ok: boolean
  error: string | null
  plan: MotionPlan | null
  preview: LocalReplacementPreview | null
}

const MODE_LABEL: Record<LocalReplacementMode, string> = {
  direct: '直接连接',
  'via-teach-points': '经示教点分段',
  'replan-only': '仅重规划区间',
}

function clone<T>(value: T): T {
  return JSON.parse(JSON.stringify(value)) as T
}

/**
 * 构建局部替换后的方案（纯函数，不修改输入）。整次替换是一次编辑：调用方应把返回的
 * plan 作为一次可撤销操作写入工作副本，而不是原地改基准方案。
 */
export function planLocalReplacement(plan: MotionPlan, request: LocalReplacementRequest): LocalReplacementResult {
  const inspection = inspectReplaceableRange(plan, request.commandIds)
  if (!inspection.ok || !inspection.boundary || inspection.fromIndex === null || inspection.toIndex === null) {
    return { ok: false, error: inspection.errors.join('；'), plan: null, preview: null }
  }
  const boundary = inspection.boundary
  const dof = boundary.endJoints.length
  if (boundary.startJoints.length !== dof) {
    return { ok: false, error: '区间起止关节维数不一致', plan: null, preview: null }
  }
  const next = clone(plan)
  const newId = nextReplacementCommandId(plan)
  const duration =
    request.duration !== undefined && Number.isFinite(request.duration) && request.duration > 0
      ? request.duration
      : Math.max(0.1, inspection.originalDuration || 0.1)
  const addedTeachPointIds: string[] = []
  let waypoints: number[][] | undefined
  let waypointIds: string[] | undefined

  if (request.mode === 'direct') {
    // 不新增路点：指令终点 = 区间终点，起点由上一指令末态固定。
  } else if (request.mode === 'via-teach-points') {
    const ids = request.teachPointIds ?? []
    if (ids.length === 0) return { ok: false, error: '经示教点分段需要至少选择一个示教点', plan: null, preview: null }
    const joints: number[][] = []
    for (const pointId of ids) {
      const point = next.teachPoints?.find((item) => item.id === pointId)
      if (!point) return { ok: false, error: `示教点不存在：${pointId}`, plan: null, preview: null }
      if (!point.joints) return { ok: false, error: `示教点 ${pointId} 没有关节角，无法插入 MoveJ 路点`, plan: null, preview: null }
      if (point.joints.length !== dof) {
        return { ok: false, error: `示教点 ${pointId} 关节维数与区间边界不一致`, plan: null, preview: null }
      }
      joints.push([...point.joints])
      addedTeachPointIds.push(pointId)
    }
    waypoints = [[...boundary.startJoints], ...joints, [...boundary.endJoints]]
    waypointIds = [`${newId}-start`, ...addedTeachPointIds, `${newId}-end`]
  } else if (request.mode === 'replan-only') {
    const via = request.viaJoints ?? []
    if (via.length === 0) {
      return { ok: false, error: '仅重规划区间需要规划器给出区间内关节路点（viaJoints）', plan: null, preview: null }
    }
    for (const joints of via) {
      if (joints.length !== dof || joints.some((value) => !Number.isFinite(value))) {
        return { ok: false, error: '重规划路点的关节维数或数值非法', plan: null, preview: null }
      }
    }
    waypoints = [[...boundary.startJoints], ...via.map((joints) => [...joints]), [...boundary.endJoints]]
    waypointIds = waypoints.map((_, index) => `${newId}-wp-${String(index + 1).padStart(2, '0')}`)
  } else {
    return { ok: false, error: '未知的局部替换方式', plan: null, preview: null }
  }

  const newCommand: MotionPlanCommand = {
    id: newId,
    kind: 'MoveJ',
    phase: 'transport',
    duration,
    label: request.label ?? `局部替换 · ${MODE_LABEL[request.mode]}`,
    targetJoints: [...boundary.endJoints],
    sourceCommandIds: [...inspection.originalCommandIds],
    ...(waypoints ? { waypoints, waypointIds } : {}),
  }
  next.commands = [
    ...next.commands.slice(0, inspection.fromIndex),
    newCommand,
    ...next.commands.slice(inspection.toIndex + 1),
  ]
  for (const pointId of addedTeachPointIds) {
    const point = next.teachPoints?.find((item) => item.id === pointId)
    if (point) {
      point.commandId = newId
      point.motion = 'MoveJ'
    }
  }
  const durationBefore = inspection.originalDuration
  const timeShiftSeconds = duration - durationBefore
  return {
    ok: true,
    error: null,
    plan: next,
    preview: {
      mode: request.mode,
      replacedCommandIds: [...inspection.originalCommandIds],
      newCommandId: newId,
      addedTeachPointIds,
      waypointCount: waypoints?.length ?? 0,
      boundaryStartJoints: [...boundary.startJoints],
      boundaryEndJoints: [...boundary.endJoints],
      durationBefore,
      durationAfter: duration,
      timeShiftSeconds,
      laterCommandIds: [...inspection.laterCommandIds],
    },
  }
}
