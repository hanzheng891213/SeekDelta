import type { Pose, Quat } from './math'

export type MotionStepKind = 'MoveJ' | 'MoveL' | 'Gripper'
export type WorkpieceState = 'bin' | 'gripped' | 'placed'
export type MotionPhase = 'approach' | 'grasp' | 'transport' | 'place' | 'return'

/** 一条可执行运动指令的结构化定义（首版抓取—放置预设使用）。 */
export interface MotionStepSpec {
  id: string
  label: string
  kind: MotionStepKind
  /** 名义执行时长（s）。显式保存，回放只按预计算样本读取。 */
  duration: number
  /** MoveJ 的终点关节角（rad，6 轴）。 */
  targetJoints?: number[]
  /** MoveL 的终点 TCP 位姿（基座系，m / 单位四元数）。 */
  targetPose?: Pose
  /** Gripper 的目标开度，1 为张开，0 为闭合。 */
  targetAperture?: number
  /** 末端动作结束时工件状态。 */
  endWorkpieceState?: WorkpieceState
  /** 用于 HUD 与时间轴的阶段归类。 */
  phase: MotionPhase
}

/** 随模拟时间读取的一帧离散样本。 */
export interface SequenceSample {
  time: number
  stepIndex: number
  progress: number
  joints: number[]
  tcp: Pose
  aperture: number
  workpiece: WorkpieceState
  /** 仅作可视反馈，不参与核心计算。 */
  phase: MotionPhase
}

export interface CompiledStep {
  spec: MotionStepSpec
  index: number
  startTime: number
  endTime: number
  startJoint: number[]
  endJoint: number[]
  /** MoveJ 避障路径的关节路点；不改变按时间读取的离散样本语义。 */
  waypoints?: number[][]
}

export interface CompiledSequence {
  id: string
  name: string
  description: string
  homeJoints: number[]
  steps: CompiledStep[]
  samples: SequenceSample[]
  duration: number
  sampleInterval: number
  /** 本次动态求解所抓取的活动工件与抓取时工具 / 工件的姿态，用于把夹持动画绑定到实际解。 */
  workpieceId?: string
  pickToolQuaternion?: Quat
  pickObjectQuaternion?: Quat
  diagnostics: {
    moveLMaxPositionError: number
    moveLMaxOrientationError: number
    warnings: string[]
    /** 编译后逐样本 + 子步碰撞校验是否通过；旧静态序列为 false。 */
    validated?: boolean
    validationSamples?: number
    validationSubsteps?: number
  }
}

export const WORKPIECE_STATE_LABELS: Record<WorkpieceState, string> = {
  bin: '物料箱待取',
  gripped: '夹爪夹持',
  placed: '传送带已放置',
}

export const MOTION_KIND_LABELS: Record<MotionStepKind, string> = {
  MoveJ: '关节插补',
  MoveL: '直线插补',
  Gripper: '夹爪动作',
}
