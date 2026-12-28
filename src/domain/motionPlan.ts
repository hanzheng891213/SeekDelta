import type { Pose, Quat } from './math'
import type { CompiledSequence, MotionPhase, WorkpieceState } from './motion'

/**
 * V1.0 结构化运动方案（MotionPlan）：普通、可 JSON 序列化的数据，不依赖 Vue / Three.js。
 *
 * 语义边界：
 * - 方案只描述“要做什么”：有序的 MoveJ / MoveL / Gripper 指令与显式初始关节角、采样间隔；
 *   样本轨迹由 `compileMotionPlan` 结合机器人模型与场景生成，再由统一入口 `simulate` 验证。
 * - `targetTolerance` 等验证判定不在方案中放宽：验证器固定使用 `validateCompiledSequence`。
 * - 方案不含有验证结论（permit / validation），这些只能由 `simulate` 推导。
 * - `source` 记录方案来自自动规划、手动、诊断夹具等；不得由验证器改写。
 */
export const MOTION_PLAN_FORMAT = 'seekdelta.motion-plan/1' as const

export type MotionPlanSource = 'auto-planner' | 'manual' | 'diagnostic-fixture' | 'imported' | 'unknown'

export interface MotionPlanCommandBase {
  /** 持久指令 ID（同一方案内唯一）。 */
  id: string
  /** 可选的人类可读名称；仅展示用。 */
  label?: string
  phase: MotionPhase
  /** 可选名义时长（s）；缺省由采样器按路径长度 / 速度常量计算。 */
  duration?: number
  /** V2.0-5：局部替换等编辑产生的指令保留其来源原指令 ID（原指令不被原地改写）。 */
  sourceCommandIds?: string[]
}

export interface MotionPlanMoveJCommand extends MotionPlanCommandBase {
  kind: 'MoveJ'
  /** 终点关节角（rad）。 */
  targetJoints: number[]
  /** 可选关节路点（含起点、终点）；缺省为当前起点 → 终点的直线路径。 */
  waypoints?: number[][]
  /** V2.0-4：与 waypoints 平行的稳定点 ID；不以数组下标充当持久身份。 */
  waypointIds?: string[]
}

export interface MotionPlanMoveLCommand extends MotionPlanCommandBase {
  kind: 'MoveL'
  /** 终点 TCP 位姿（基座系，位置 m，单位四元数）。 */
  targetPose: Pose
  /**
   * 可选：由生成器解析出的终点关节角。只有其 FK 与 targetPose 在求解容差内一致时才会用于末帧，
   * 否则编译器仍以 targetPose 为目标做连续逆解（不得用未核对的关节角冒充目标姿态）。
   */
  targetJoints?: number[]
  /** V2.0-4：由示教点显式转换的 MoveL 指令携带来历。 */
  sourceTeachPointId?: string
}

export interface MotionPlanGripperCommand extends MotionPlanCommandBase {
  kind: 'Gripper'
  /** 目标开度（1 张开，0 闭合）。 */
  targetAperture: number
  /** 动作结束时工件状态。 */
  endWorkpieceState: WorkpieceState
}

export type MotionPlanCommand = MotionPlanMoveJCommand | MotionPlanMoveLCommand | MotionPlanGripperCommand

export interface MotionPlan {
  format: typeof MOTION_PLAN_FORMAT
  id: string
  name: string
  description: string
  source: MotionPlanSource
  robotId: string
  /** 生成该方案时的单元 ID（可选引用，不参与验证判定）。 */
  cellId?: string
  /** 显式初始关节角（rad）；不从界面当前值隐式读取。 */
  initialJoints: number[]
  homeJoints?: number[]
  /** 采样间隔（s）；必须为正数。 */
  sampleInterval: number
  commands: MotionPlanCommand[]
  /** 夹持动画绑定信息；由生成器给出，不是验证结论。 */
  workpieceId?: string
  pickToolQuaternion?: Quat
  pickObjectQuaternion?: Quat
  /** V2.0-4 示教点（稳定 ID、来源、原始输入）；可随方案保存与往返。 */
  teachPoints?: TeachPoint[]
  /** V2.0-5 A：从部分轨迹续教产生的工作副本与原失败运行的关联。 */
  continuationOf?: {
    planId: string
    mode: 'boundary' | 'split-prefix'
    anchorCommandId: string | null
    anchorSampleIndex: number | null
  }
}

export type TeachPointSource = 'jog' | 'pose' | 'pause-frame' | 'copy'

export interface TeachPoint {
  id: string
  name: string
  source: TeachPointSource
  phase: MotionPhase
  /** 关节示教以关节角为准（joint）；位姿示教保留目标及选定逆解（base）。 */
  frame: 'joint' | 'base'
  /** 所属 / 绑定指令 ID；未绑定为 null。 */
  commandId: string | null
  motion: 'MoveJ' | 'MoveL'
  joints: number[] | null
  pose: Pose | null
  solutionJoints: number[] | null
  /** 原始输入（例如关节点动值、暂停帧索引与时间）；不得被后续计算改写。 */
  rawInput: Record<string, string | number | boolean | null>
  /** 三维点显隐（默认展示关键点）。 */
  visible: boolean
}

export interface MotionPlanFromSequenceOptions {
  id?: string
  name?: string
  description?: string
  source?: MotionPlanSource
  robotId?: string
  cellId?: string
}

/**
 * 把已编译的抓取—放置轨迹还原为结构化方案：每条 CompiledStep 的 spec 与 waypoints 转为指令。
 * 仅用于“已有候选 → 结构化方案再交给 simulate”的桥接，不改变任何样本 / 结论。
 */
export function motionPlanFromSequence(
  sequence: CompiledSequence,
  options: MotionPlanFromSequenceOptions = {},
): MotionPlan {
  const commands: MotionPlanCommand[] = sequence.steps.map((step) => {
    const spec = step.spec
    const base: MotionPlanCommandBase = {
      id: spec.id,
      label: spec.label,
      phase: spec.phase,
      duration: spec.duration,
    }
    if (spec.kind === 'MoveJ') {
      return {
        ...base,
        kind: 'MoveJ',
        targetJoints: [...(spec.targetJoints ?? step.endJoint)],
        ...(step.waypoints && step.waypoints.length > 0
          ? { waypoints: step.waypoints.map((point) => [...point]) }
          : {}),
      } satisfies MotionPlanMoveJCommand
    }
    if (spec.kind === 'MoveL') {
      if (!spec.targetPose) {
        throw new Error(`MotionPlan 转换：MoveL 指令 ${spec.id} 缺少 targetPose`)
      }
      return {
        ...base,
        kind: 'MoveL',
        targetPose: {
          position: [...spec.targetPose.position] as Pose['position'],
          quaternion: [...spec.targetPose.quaternion] as Quat,
        },
        targetJoints: [...step.endJoint],
      } satisfies MotionPlanMoveLCommand
    }
    return {
      ...base,
      kind: 'Gripper',
      targetAperture: spec.targetAperture ?? 1,
      endWorkpieceState: spec.endWorkpieceState ?? 'bin',
    } satisfies MotionPlanGripperCommand
  })

  const firstSample = sequence.samples[0]
  const initialJoints = firstSample
    ? [...firstSample.joints]
    : sequence.steps[0]
      ? [...sequence.steps[0].startJoint]
      : [...sequence.homeJoints]

  return {
    format: MOTION_PLAN_FORMAT,
    id: options.id ?? sequence.id,
    name: options.name ?? sequence.name,
    description: options.description ?? sequence.description,
    source: options.source ?? 'unknown',
    robotId: options.robotId ?? '',
    ...(options.cellId ? { cellId: options.cellId } : {}),
    initialJoints,
    homeJoints: [...sequence.homeJoints],
    sampleInterval: sequence.sampleInterval,
    commands,
    ...(sequence.workpieceId ? { workpieceId: sequence.workpieceId } : {}),
    ...(sequence.pickToolQuaternion ? { pickToolQuaternion: [...sequence.pickToolQuaternion] as Quat } : {}),
    ...(sequence.pickObjectQuaternion
      ? { pickObjectQuaternion: [...sequence.pickObjectQuaternion] as Quat }
      : {}),
  }
}

/** 粗粒度结构检查：结构不成立时由 simulate 归入 input-invalid，不尝试猜测缺失字段。 */
export function isMotionPlan(value: unknown): value is MotionPlan {
  if (!value || typeof value !== 'object') return false
  const candidate = value as Partial<MotionPlan>
  if (candidate.format !== MOTION_PLAN_FORMAT) return false
  if (typeof candidate.id !== 'string' || candidate.id.length === 0) return false
  if (!Array.isArray(candidate.initialJoints)) return false
  if (!Array.isArray(candidate.commands)) return false
  if (typeof candidate.sampleInterval !== 'number') return false
  for (const command of candidate.commands) {
    if (!command || typeof command !== 'object') return false
    const item = command as Partial<MotionPlanCommand>
    if (typeof item.id !== 'string' || item.id.length === 0) return false
    if (item.kind !== 'MoveJ' && item.kind !== 'MoveL' && item.kind !== 'Gripper') return false
    if (typeof item.phase !== 'string') return false
  }
  return true
}

/** 方案指令数量摘要（展示用，不参与验证判定）。 */
export function motionPlanCommandCounts(plan: MotionPlan): { total: number; moveJ: number; moveL: number; gripper: number } {
  let moveJ = 0
  let moveL = 0
  let gripper = 0
  for (const command of plan.commands) {
    if (command.kind === 'MoveJ') moveJ += 1
    else if (command.kind === 'MoveL') moveL += 1
    else gripper += 1
  }
  return { total: plan.commands.length, moveJ, moveL, gripper }
}
