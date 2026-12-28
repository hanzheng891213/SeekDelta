import type { MotionPlan } from '../domain/motionPlan'
import type { PlanTaskBinding, TaskBindingDiff } from '../domain/planLibrary'
import type { RobotDefinition } from '../domain/robot'
import type { CandidateEvaluation } from './resultContract'
import { simulate, type SimulationScenario, type SimulationSettings } from './simulate'

/**
 * V2.0 重新复核（V2.0-0）：显式初态 + 当前场景 + 显式配置调用 `simulate`。
 *
 * - 不重规划、不改写方案、不把方案初态替换为界面当前关节角。
 * - 取放绑定不一致时给出结构化差异，并撤销本次复核结果里的正常执行许可
 *   （旧路径无碰撞不能代替新任务完成判定）；轨迹与验证证据仍原样保留。
 * - 机器人模型不匹配时直接拒绝（调用方应先给出禁用原因，不发起计算）。
 */
export function buildTaskBinding(robot: RobotDefinition, scenario: SimulationScenario): PlanTaskBinding {
  return {
    robotId: robot.id,
    activeWorkpieceId: scenario.activeWorkpieceId,
    targetPosition: [...scenario.target.position],
    targetQuaternion: [...scenario.target.quaternion],
    workbenchWidth: scenario.cell.workbench.topSize[2],
    robotBase: [...scenario.cell.robotBase],
  }
}

function angleBetween(a: readonly number[], b: readonly number[]): number {
  const dot = Math.min(1, Math.abs(a.reduce((sum, value, index) => sum + value * (b[index] ?? 0), 0)))
  return 2 * Math.acos(dot)
}

/** 取放目标 / 活动工件 / 布局是否与方案被生成/验证时的绑定一致。 */
export function diffTaskBinding(expected: PlanTaskBinding | null, current: PlanTaskBinding): TaskBindingDiff {
  if (!expected) {
    return {
      match: true,
      robotChanged: false,
      targetMoved: false,
      activeWorkpieceChanged: false,
      layoutChanged: false,
      targetDistanceM: null,
      targetAngleDeg: null,
      notes: ['该方案没有保存取放绑定（V1.0 计划或导入）；无法证明与当前任务一致，本次照常验证但保留此说明。'],
    }
  }
  const dx = current.targetPosition[0] - expected.targetPosition[0]
  const dy = current.targetPosition[1] - expected.targetPosition[1]
  const dz = current.targetPosition[2] - expected.targetPosition[2]
  const distance = Math.hypot(dx, dy, dz)
  const angle = angleBetween(expected.targetQuaternion, current.targetQuaternion)
  const targetMoved = distance > 1e-6 || angle > 1e-6
  const activeWorkpieceChanged = current.activeWorkpieceId !== expected.activeWorkpieceId
  const robotChanged = current.robotId !== expected.robotId
  const layoutChanged =
    Math.abs(current.workbenchWidth - expected.workbenchWidth) > 1e-9 ||
    current.robotBase.some((value, index) => Math.abs(value - (expected.robotBase[index] ?? 0)) > 1e-9)
  const notes: string[] = []
  if (robotChanged) notes.push(`模型不一致：方案 ${expected.robotId} → 当前 ${current.robotId}`)
  if (targetMoved) {
    notes.push(
      `取放目标与方案不一致：位置偏移 ${(distance * 1000).toFixed(1)} mm，姿态偏移 ${((angle * 180) / Math.PI).toFixed(2)}°`,
    )
  }
  if (activeWorkpieceChanged) {
    notes.push(`活动工件不一致：${expected.activeWorkpieceId || '—'} → ${current.activeWorkpieceId || '—'}`)
  }
  if (layoutChanged) notes.push('工作台宽度或机器人基座与方案绑定时不一致')
  return {
    match: !targetMoved && !activeWorkpieceChanged && !robotChanged && !layoutChanged,
    robotChanged,
    targetMoved,
    activeWorkpieceChanged,
    layoutChanged,
    targetDistanceM: distance,
    targetAngleDeg: (angle * 180) / Math.PI,
    notes,
  }
}

/**
 * 取放绑定不一致时，复制评估并把正常执行许可改为 false（保留原验证与轨迹，
 * 证明确实编译过、验证器给出的结论仍可读；禁止许可的理由明确写出）。
 */
export function gateEvaluationByBinding(
  evaluation: CandidateEvaluation,
  diff: TaskBindingDiff,
): CandidateEvaluation {
  if (diff.match && !diff.robotChanged) return evaluation
  const notes = diff.notes.join('；')
  return {
    ...evaluation,
    permit: {
      normalExecution: false,
      reason: `任务绑定不一致，旧路径的通过结果不能作为当前任务的完成判定：${notes}`,
    },
    issues: [
      ...evaluation.issues,
      {
        code: 'task-binding-mismatch',
        message: notes,
      },
    ],
  }
}

export interface ReviewPlanInput {
  plan: MotionPlan
  robot: RobotDefinition
  scenario: SimulationScenario
  /** 生成方案时的取放绑定；缺省不做绑定核对。 */
  binding: PlanTaskBinding | null
  settings?: SimulationSettings
}

export interface ReviewPlanOutput {
  evaluation: CandidateEvaluation
  mismatch: TaskBindingDiff
  currentBinding: PlanTaskBinding
}

/** 复核入口：从方案显式初态编译并验证当前场景；不调用规划器。 */
export function reviewPlanAgainstScenario(input: ReviewPlanInput): ReviewPlanOutput {
  const currentBinding = buildTaskBinding(input.robot, input.scenario)
  const mismatch = diffTaskBinding(input.binding, currentBinding)
  const raw = simulate(input.plan, input.robot, input.scenario, {
    ...(input.settings ?? {}),
    source: input.settings?.source ?? input.plan.source,
  })
  return { evaluation: gateEvaluationByBinding(raw, mismatch), mismatch, currentBinding }
}
