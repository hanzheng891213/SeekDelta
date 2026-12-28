import type { Quat, Vec3 } from './math'

/**
 * V2.0-2A 工件运行状态（可 JSON 序列化，不依赖 Vue / Three.js）。
 *
 * 身份贯穿跌落前后；同一对象 ID 的运动、支撑、姿态、抓取评估与历史事件都记录在这里。
 * 阈值与单位集中在 `FALL_MOTION_CONFIG`，不在判定处散落数字。
 */
export const FALL_RUNTIME_VERSION = 'seekdelta.fall-runtime/1' as const

export interface FallMotionConfig {
  version: typeof FALL_RUNTIME_VERSION
  /** 线速度低于此值（m/s）且角速度低于下一项，才可能进入静止候选。 */
  restLinearSpeedMps: number
  restAngularSpeedRadps: number
  /** 连续低于阈值达到此秒数才判定为静止。 */
  restHoldSeconds: number
  /** 运动分类阈值：水平线速度超过此值视为滑动（m/s）。 */
  slideSpeedMps: number
  /** 运动分类阈值：角速度超过此值视为翻滚（rad/s）。 */
  rollSpeedRadps: number
  /** 几何支撑判定：表面高度与物体最低点之差容差（m）。 */
  supportToleranceM: number
  /** 世界边界：|x| / |z| 上限与最低 y（m）；越界后停止该对象继续积分并保留最后状态。 */
  worldHalfExtentM: number
  worldMinY: number
}

export const FALL_MOTION_CONFIG: FallMotionConfig = {
  version: FALL_RUNTIME_VERSION,
  restLinearSpeedMps: 0.065,
  restAngularSpeedRadps: 0.16,
  restHoldSeconds: 0.35,
  slideSpeedMps: 0.05,
  rollSpeedRadps: 0.6,
  supportToleranceM: 0.012,
  worldHalfExtentM: 7.6,
  worldMinY: -1.2,
}

export type WorkpieceMotionState = 'resting' | 'falling' | 'sliding' | 'rolling' | 'out-of-bounds'
export type WorkpiecePosture = 'upright' | 'tilted' | 'side' | 'upside-down' | 'unknown'
export type WorkpieceSupportKind = 'table' | 'equipment' | 'workpiece' | 'ground' | 'none'

export interface WorkpieceSupport {
  kind: WorkpieceSupportKind
  /** 支撑对象 ID（table / conveyor / bin-floor / 其他工件 O-ID / ground）。 */
  objectId: string | null
  /** 支撑面法线（世界系，向上为 [0,1,0]）。 */
  normal: Vec3 | null
  /** 支撑面高度（m）。 */
  topY: number | null
  /** 接触面积近似（m²）；无法测量时为 null，不虚报。 */
  contactAreaM2: number | null
  /** 接触面描述：例如 "top(+Y)"。 */
  contactFace: string | null
}

export type GraspAssessmentStatus =
  | 'not-evaluated'
  | 'waiting-stable'
  | 'strategy-unsupported'
  | 'insufficient-opening'
  | 'posture-unreachable'
  | 'approach-blocked'
  | 'cannot-detach'
  | 'budget-exhausted'
  | 'graspable'

export interface GraspAssessment {
  status: GraspAssessmentStatus
  reason: string
  /** 评估时的状态版本 / 输入来源；场景改变后由 useWorkcell 置 not-evaluated。 */
  evaluatedAtRevision: number | null
}

export interface WorkpieceStateSnapshot {
  motion: WorkpieceMotionState
  support: WorkpieceSupport | null
  posture: WorkpiecePosture
  position: Vec3
  quaternion: Quat
}

export type FallHistoryKind =
  | 'leave-table'
  | 'landed'
  | 'stabilized'
  | 'support-changed'
  | 'out-of-bounds'
  | 'manual-delete'

export interface FallHistoryEvent {
  id: string
  kind: FallHistoryKind
  /** 物理沉降经过的秒数（从本次 settle 开始计）；不是回放时间。 */
  time: number
  objectId: string
  before: WorkpieceStateSnapshot | null
  after: WorkpieceStateSnapshot | null
  reason: string | null
}

export interface WorkpieceRuntimeState {
  motion: WorkpieceMotionState
  support: WorkpieceSupport
  posture: WorkpiecePosture
  /** 连续处于静止阈值内的时间（s）。 */
  stableSeconds: number
  assessment: GraspAssessment
  outOfBounds: { reason: string; time: number; position: Vec3 } | null
  history: FallHistoryEvent[]
  /** 最近一次从物理世界读到的速度（m/s、rad/s），只用于说明，参与判定用 FALL_MOTION_CONFIG。 */
  lastLinearSpeed: number
  lastAngularSpeed: number
}

export function createWorkpieceRuntimeState(): WorkpieceRuntimeState {
  return {
    motion: 'resting',
    support: { kind: 'none', objectId: null, normal: null, topY: null, contactAreaM2: null, contactFace: null },
    posture: 'unknown',
    stableSeconds: 0,
    assessment: { status: 'not-evaluated', reason: '', evaluatedAtRevision: null },
    outOfBounds: null,
    history: [],
    lastLinearSpeed: 0,
    lastAngularSpeed: 0,
  }
}

/** 由实际四元数判断显示姿态；只用于显示和策略选择，不替代实际位置/四元数。 */
export function postureOfQuaternion(quaternion: Quat): WorkpiecePosture {
  // 物体局部 +Y 轴方向 = R * (0,1,0)。
  const x = quaternion[0]
  const z = quaternion[2]
  const upY = 1 - 2 * (x * x + z * z)
  if (!Number.isFinite(upY)) return 'unknown'
  if (upY >= 0.97) return 'upright'
  if (upY <= -0.97) return 'upside-down'
  if (Math.abs(upY) <= 0.3) return 'side'
  return 'tilted'
}

export function appendFallHistory(
  runtime: WorkpieceRuntimeState,
  event: Omit<FallHistoryEvent, 'id'>,
  idFactory: () => string,
  limit = 40,
): void {
  runtime.history = [...runtime.history, { ...event, id: idFactory() }].slice(-limit)
}

export function snapshotForHistory(input: {
  motion: WorkpieceMotionState
  support: WorkpieceSupport
  posture: WorkpiecePosture
  position: Vec3
  quaternion: Quat
}): WorkpieceStateSnapshot {
  return {
    motion: input.motion,
    support: { ...input.support, normal: input.support.normal ? [...input.support.normal] as Vec3 : null },
    posture: input.posture,
    position: [...input.position] as Vec3,
    quaternion: [...input.quaternion] as Quat,
  }
}
