import type { Pose } from './math'
import type { MotionPhase } from './motion'
import type { MotionPlan, MotionPlanCommand, TeachPoint } from './motionPlan'

/**
 * V2.0-4 示教点：稳定 ID、来源、阶段、坐标系、所属指令、运动方式与原始输入。
 * 本模块只管理点本身（创建 / 列表顺序 / 显隐 / 改名），并保证不改写原始输入；
 * 点是否可用于执行由编译 / 验证作结论，记录点位本身不授予执行许可。
 */

export interface TeachPointSeed {
  id: string
  name?: string
  phase?: MotionPhase
  commandId?: string | null
}

export interface JogTeachInput extends TeachPointSeed {
  joints: readonly number[]
  rawInput?: Record<string, string | number | boolean | null>
}

export interface PoseTeachInput extends TeachPointSeed {
  pose: Pose
  solutionJoints?: readonly number[] | null
  rawInput?: Record<string, string | number | boolean | null>
}

export interface PauseFrameTeachInput extends TeachPointSeed {
  joints: readonly number[]
  pose?: Pose | null
  rawInput?: Record<string, string | number | boolean | null>
}

export function nextTeachPointId(plan: Pick<MotionPlan, 'teachPoints'>): string {
  let max = 0
  for (const point of plan.teachPoints ?? []) {
    const match = /^tp-(\d+)$/.exec(point.id)
    if (match) max = Math.max(max, Number(match[1]))
  }
  return `tp-${String(max + 1).padStart(3, '0')}`
}

function defaultName(source: TeachPoint['source'], index: number): string {
  const labels: Record<TeachPoint['source'], string> = {
    jog: '关节示教',
    pose: '位姿示教',
    'pause-frame': '暂停帧示教',
    copy: '示教点副本',
  }
  return `${labels[source]} ${index}`
}

function nextDefaultName(plan: Pick<MotionPlan, 'teachPoints'>, source: TeachPoint['source']): string {
  const count = (plan.teachPoints ?? []).filter((point) => point.source === source).length + 1
  return defaultName(source, count)
}

function clone<T>(value: T): T {
  return JSON.parse(JSON.stringify(value)) as T
}

/** 关节点动来源：以关节角为准（frame=joint，motion=MoveJ）。 */
export function teachPointFromJog(input: JogTeachInput): TeachPoint {
  return {
    id: input.id,
    name: input.name ?? `关节示教 ${input.id}`,
    source: 'jog',
    phase: input.phase ?? 'approach',
    frame: 'joint',
    commandId: input.commandId ?? null,
    motion: 'MoveJ',
    joints: [...input.joints],
    pose: null,
    solutionJoints: null,
    rawInput: { ...(input.rawInput ?? {}) },
    visible: true,
  }
}

/** 位姿候选来源：保留目标姿态及选定逆解（frame=base，motion=MoveL）。 */
export function teachPointFromPose(input: PoseTeachInput): TeachPoint {
  return {
    id: input.id,
    name: input.name ?? `位姿示教 ${input.id}`,
    source: 'pose',
    phase: input.phase ?? 'transport',
    frame: 'base',
    commandId: input.commandId ?? null,
    motion: 'MoveL',
    joints: null,
    pose: clone(input.pose),
    solutionJoints: input.solutionJoints ? [...input.solutionJoints] : null,
    rawInput: { ...(input.rawInput ?? {}) },
    visible: true,
  }
}

/**
 * 暂停帧来源：保留该帧关节（关节为准）与 TCP 姿态；原始输入里保留样本索引 /
 * 时间 / 指令，不能把“当前采样帧”当成原指令终点。
 */
export function teachPointFromPauseFrame(input: PauseFrameTeachInput): TeachPoint {
  return {
    id: input.id,
    name: input.name ?? `暂停帧示教 ${input.id}`,
    source: 'pause-frame',
    phase: input.phase ?? 'transport',
    frame: 'joint',
    commandId: input.commandId ?? null,
    motion: 'MoveJ',
    joints: [...input.joints],
    pose: input.pose ? clone(input.pose) : null,
    solutionJoints: [...input.joints],
    rawInput: { ...(input.rawInput ?? {}) },
    visible: true,
  }
}

/** 从已有点副本创建新示教点：新 ID、source=copy，原始输入复制并记 copiedFrom。 */
export function teachPointFromCopy(plan: Pick<MotionPlan, 'teachPoints'>, sourcePointId: string, id?: string): {
  point: TeachPoint | null
  error: string | null
} {
  const source = (plan.teachPoints ?? []).find((point) => point.id === sourcePointId)
  if (!source) return { point: null, error: `示教点不存在：${sourcePointId}` }
  const newId = id ?? nextTeachPointId(plan)
  const point: TeachPoint = {
    ...clone(source),
    id: newId,
    name: nextDefaultName(plan, 'copy'),
    source: 'copy',
    rawInput: { ...source.rawInput, copiedFrom: source.id },
    visible: true,
  }
  return { point, error: null }
}

export interface TeachPointPlanResult {
  plan: MotionPlan
  error: string | null
}

function withPoints(plan: MotionPlan, teachPoints: TeachPoint[]): MotionPlan {
  return { ...clone(plan), teachPoints }
}

export function addTeachPoint(plan: MotionPlan, point: TeachPoint): TeachPointPlanResult {
  if (plan.teachPoints?.some((existing) => existing.id === point.id)) {
    return { plan, error: `示教点 ID 重复：${point.id}` }
  }
  return { plan: withPoints(plan, [...(plan.teachPoints ?? []), clone(point)]), error: null }
}

export function removeTeachPoint(plan: MotionPlan, pointId: string): TeachPointPlanResult {
  if (!plan.teachPoints?.some((point) => point.id === pointId)) {
    return { plan, error: `示教点不存在：${pointId}` }
  }
  const next = clone(plan)
  next.teachPoints = (next.teachPoints ?? []).filter((point) => point.id !== pointId)
  // 已显式转换为 MoveJ 路点的示教点：删除点时同步移除对应路点，不留下悬空身份。
  for (const command of next.commands) {
    if (command.kind !== 'MoveJ' || !command.waypointIds || !command.waypoints) continue
    const index = command.waypointIds.indexOf(pointId)
    if (index >= 0) {
      command.waypointIds.splice(index, 1)
      command.waypoints.splice(index, 1)
    }
  }
  return { plan: next, error: null }
}

/* ----------------------------------------------------- 稳定路点身份与显式转换 */

function collectWaypointIds(plan: MotionPlan): Set<string> {
  const ids = new Set<string>()
  for (const command of plan.commands) {
    if (command.kind === 'MoveJ' && command.waypointIds) for (const id of command.waypointIds) ids.add(id)
  }
  return ids
}

function nextFreeWaypointId(commandId: string, index: number, taken: Set<string>): string {
  let suffix = index + 1
  let candidate = `${commandId}-wp-${String(suffix).padStart(2, '0')}`
  while (taken.has(candidate)) {
    suffix += 1
    candidate = `${commandId}-wp-${String(suffix).padStart(2, '0')}`
  }
  taken.add(candidate)
  return candidate
}

/**
 * 为已有 MoveJ.waypoints 补齐稳定的 waypointIds（不改数值 / 顺序）。旧方案缺省时
 * 以点值身份懒生成；调用方应在任何转换前先调用它。
 */
export function ensureWaypointIds(plan: MotionPlan): MotionPlan {
  const next = clone(plan)
  const taken = collectWaypointIds(next)
  for (const command of next.commands) {
    if (command.kind !== 'MoveJ' || !command.waypoints || command.waypoints.length === 0) continue
    if (!command.waypointIds) command.waypointIds = []
    if (command.waypointIds.length > command.waypoints.length) {
      command.waypointIds = command.waypointIds.slice(0, command.waypoints.length)
    }
    while (command.waypointIds.length < command.waypoints.length) {
      command.waypointIds.push(nextFreeWaypointId(command.id, command.waypointIds.length, taken))
    }
    for (let index = 0; index < command.waypointIds.length; index += 1) {
      if (!command.waypointIds[index]) {
        command.waypointIds[index] = nextFreeWaypointId(command.id, index, taken)
      }
    }
  }
  return next
}

function previousEndJoints(plan: MotionPlan, commandIndex: number): number[] | null {
  for (let index = commandIndex - 1; index >= 0; index -= 1) {
    const command = plan.commands[index]
    if (command.kind === 'MoveJ' && command.targetJoints) return [...command.targetJoints]
    if (command.kind === 'MoveL' && command.targetJoints) return [...command.targetJoints]
  }
  return [...plan.initialJoints]
}

function nextTeachCommandId(plan: MotionPlan): string {
  const existing = new Set(plan.commands.map((command) => command.id))
  let index = 1
  while (existing.has(`cmd-teach-${index}`)) index += 1
  return `cmd-teach-${index}`
}

export interface ConvertTeachResult {
  plan: MotionPlan
  error: string | null
  commandId?: string
}

/**
 * 显式把示教点转换成 MoveJ 的关节路点：插入到所属 MoveJ 的终点之前；原终点与已有点保持；
 * waypoints 与 waypointIds 同步增长（稳定 ID）。点以关节角为准，缺少关节角或维度不一致即拒绝。
 */
export function insertTeachPointsAsMoveJWaypoints(
  plan: MotionPlan,
  commandId: string,
  pointIds: readonly string[],
): ConvertTeachResult {
  const ensured = ensureWaypointIds(plan)
  const commandIndex = ensured.commands.findIndex((command) => command.id === commandId)
  if (commandIndex < 0) return { plan, error: `指令不存在：${commandId}` }
  const command = ensured.commands[commandIndex] as MotionPlanCommand & { kind: 'MoveJ'; waypoints?: number[][]; waypointIds?: string[]; targetJoints: number[] }
  if (command.kind !== 'MoveJ') return { plan, error: '只能转换为 MoveJ 的关节路点（MoveL 请使用“转换为 MoveL 指令”）。' }
  const dof = command.targetJoints.length
  const waypoints = command.waypoints?.length ? command.waypoints.map((point) => [...point]) : []
  let waypointIds = command.waypointIds ? [...command.waypointIds] : []
  if (waypoints.length === 0) {
    const start = previousEndJoints(ensured, commandIndex)
    if (!start || start.length !== dof) return { plan, error: '无法确定 MoveJ 起点关节，无法显式转换为路点。' }
    waypoints.push([...start], [...command.targetJoints])
    const taken = collectWaypointIds(ensured)
    waypointIds = [
      nextFreeWaypointId(command.id, 0, taken),
      nextFreeWaypointId(command.id, 1, taken),
    ]
  }
  const inserted: string[] = []
  for (const pointId of pointIds) {
    const point = ensured.teachPoints?.find((item) => item.id === pointId)
    if (!point) return { plan, error: `示教点不存在：${pointId}` }
    if (!point.joints) return { plan, error: `示教点 ${pointId} 没有关节角，无法转换为关节路点。` }
    if (point.joints.length !== dof) return { plan, error: `示教点 ${pointId} 的关节数量（${point.joints.length}）与指令 ${commandId}（${dof}）不一致。` }
    if (waypointIds.includes(pointId)) continue
    const insertAt = Math.max(1, waypoints.length - 1) // 终点必须保持最后
    waypoints.splice(insertAt, 0, [...point.joints])
    waypointIds.splice(insertAt, 0, pointId)
    inserted.push(pointId)
  }
  command.waypoints = waypoints
  command.waypointIds = waypointIds
  for (const point of ensured.teachPoints ?? []) {
    if (inserted.includes(point.id)) {
      point.commandId = commandId
      point.motion = 'MoveJ'
    }
  }
  return { plan: ensured, error: null, commandId }
}

/**
 * 显式把带目标位姿的示教点转换为 MoveL 指令（目标明确，不暗改直线工艺）：
 * 插入到所属指令之前（无归属则末尾），并保留 sourceTeachPointId 来源。
 */
export function convertTeachPointToMoveL(
  plan: MotionPlan,
  pointId: string,
  options: { beforeCommandId?: string | null } = {},
): ConvertTeachResult {
  const point = plan.teachPoints?.find((item) => item.id === pointId)
  if (!point) return { plan, error: `示教点不存在：${pointId}` }
  if (!point.pose) return { plan, error: `示教点 ${pointId} 没有目标位姿，无法转换为 MoveL 指令。` }
  const next = clone(plan)
  const commandId = nextTeachCommandId(next)
  let insertIndex = next.commands.length
  if (point.commandId) {
    const ownerIndex = next.commands.findIndex((command) => command.id === point.commandId)
    if (ownerIndex >= 0) insertIndex = ownerIndex
  } else if (options.beforeCommandId) {
    const referenceIndex = next.commands.findIndex((command) => command.id === options.beforeCommandId)
    if (referenceIndex >= 0) insertIndex = referenceIndex
  }
  next.commands.splice(insertIndex, 0, {
    id: commandId,
    kind: 'MoveL',
    phase: point.phase,
    duration: 1,
    label: point.name,
    targetPose: clone(point.pose),
    sourceTeachPointId: point.id,
  })
  const target = next.teachPoints?.find((item) => item.id === pointId)
  if (target) {
    target.commandId = commandId
    target.motion = 'MoveL'
  }
  return { plan: next, error: null, commandId }
}

/** 重排：列表顺序即显示 / 编号顺序；点 ID 与原始输入不变。 */
export function reorderTeachPoint(plan: MotionPlan, pointId: string, direction: 'up' | 'down'): TeachPointPlanResult {
  const points = [...(plan.teachPoints ?? [])]
  const index = points.findIndex((point) => point.id === pointId)
  if (index < 0) return { plan, error: `示教点不存在：${pointId}` }
  const target = index + (direction === 'up' ? -1 : 1)
  if (target < 0 || target >= points.length) return { plan, error: null }
  ;[points[index], points[target]] = [points[target], points[index]]
  return { plan: withPoints(plan, points), error: null }
}

export function toggleTeachPointVisibility(plan: MotionPlan, pointId: string): TeachPointPlanResult {
  const points = (plan.teachPoints ?? []).map((point) =>
    point.id === pointId ? { ...clone(point), visible: !point.visible } : point,
  )
  if (!points.some((point) => point.id === pointId)) return { plan, error: `示教点不存在：${pointId}` }
  return { plan: withPoints(plan, points as TeachPoint[]), error: null }
}

export function renameTeachPoint(plan: MotionPlan, pointId: string, name: string): TeachPointPlanResult {
  const trimmed = name.trim()
  if (!trimmed) return { plan, error: '示教点名称不能为空' }
  const points = (plan.teachPoints ?? []).map((point) =>
    point.id === pointId ? { ...clone(point), name: trimmed } : point,
  )
  if (!points.some((point) => point.id === pointId)) return { plan, error: `示教点不存在：${pointId}` }
  return { plan: withPoints(plan, points as TeachPoint[]), error: null }
}

export function assignTeachPointCommand(plan: MotionPlan, pointId: string, commandId: string | null): TeachPointPlanResult {
  if (commandId !== null && !plan.commands.some((command) => command.id === commandId)) {
    return { plan, error: `指令不存在：${commandId}` }
  }
  const points = (plan.teachPoints ?? []).map((point) =>
    point.id === pointId ? { ...clone(point), commandId } : point,
  )
  if (!points.some((point) => point.id === pointId)) return { plan, error: `示教点不存在：${pointId}` }
  return { plan: withPoints(plan, points as TeachPoint[]), error: null }
}
