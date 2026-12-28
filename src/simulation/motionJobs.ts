import { getRobotDefinition } from '../domain/robot'
import type { MotionPlan } from '../domain/motionPlan'
import { armSweepStepCount, buildStaticColliders, inspectArmCollisions, type ArmCollisionOptions } from './collision'
import { planManualJointPath, planWorkcellMotionPlan, type PlanRequest } from './planner'
import type { CandidateEvaluation, SearchDiagnostic } from './resultContract'
import type { GraspCandidateSearch } from './graspStrategies'
import { simulate, type SimulationScenario } from './simulate'

export interface ManualCollisionScene {
  robot: ArmCollisionOptions['robot']
  cell: ArmCollisionOptions['cell']
  assets: NonNullable<ArmCollisionOptions['assets']>
  activeWorkpieceId: string | null
}

export function createManualCollisionQuery(scene: ManualCollisionScene) {
  const { robot, cell, assets, activeWorkpieceId } = scene
  const options = {
    robot, cell, assets, aperture: 1,
    staticColliders: buildStaticColliders(cell),
    ignoreGripperAssetIds: activeWorkpieceId ? [activeWorkpieceId] : [],
    stopAtFirstHit: true,
  }
  return (joints: readonly number[]) => {
    const [hit] = inspectArmCollisions({ ...options, joints })
    if (!hit) return ''
    return hit.source === 'joint-limits' ? hit.source : `${hit.source}×${hit.targetId}`
  }
}

export function manualSweepBlocker(
  robot: ManualCollisionScene['robot'],
  from: readonly number[],
  to: readonly number[],
  hitAt: ReturnType<typeof createManualCollisionQuery>,
): string {
  const goalHit = hitAt(to)
  if (goalHit) return goalHit
  let reachedFree = !hitAt(from)
  const steps = armSweepStepCount(robot, from, to)
  for (let index = 1; index < steps; index += 1) {
    const hit = hitAt(from.map((value, joint) => value + (to[joint] - value) * (index / steps)))
    // If the scene moved into the arm, allow escape until the first free pose.
    if (hit && reachedFree) return hit
    if (!hit) reachedFree = true
  }
  return ''
}

export type MotionJob =
  | { kind: 'task'; robotId: string; request: Omit<PlanRequest, 'robot'> }
  | { kind: 'validate'; robotId: string; plan: MotionPlan; scenario: SimulationScenario }
  | {
    kind: 'joint' | 'home'
    robotId: string
    scene: Omit<ManualCollisionScene, 'robot'>
    from: readonly number[]
    to: readonly number[]
  }

export type MotionReply =
  | {
      kind: 'task'
      evaluation: CandidateEvaluation
      plan: MotionPlan | null
      computeMs: number
      searchAttempts?: SearchDiagnostic[]
      graspSearch?: GraspCandidateSearch | null
    }
  | { kind: 'validate'; evaluation: CandidateEvaluation; computeMs: number }
  | { kind: 'joint'; blocker: string }
  | { kind: 'home'; blocker: string; path: number[][] | null }

export function runMotionJob(job: MotionJob): MotionReply {
  const robot = getRobotDefinition(job.robotId)
  if (job.kind === 'task') {
    const started = performance.now()
    const prepared = planWorkcellMotionPlan({ ...job.request, robot })
    const scenario: SimulationScenario = {
      cell: job.request.cell,
      workpieces: job.request.workpieces,
      obstacles: job.request.obstacles,
      activeWorkpieceId: job.request.activeWorkpieceId,
      target: job.request.target,
    }
    if (prepared.ok) {
      // 结构化方案交给统一入口 simulate：由它编译成样本并真实验证，界面只读其返回结果。
      const evaluation = simulate(prepared.plan, robot, scenario, { source: 'auto-planner' })
      return {
        kind: 'task',
        evaluation,
        plan: prepared.plan,
        computeMs: performance.now() - started,
        searchAttempts: prepared.searchAttempts,
        graspSearch: prepared.graspSearch,
      }
    }
    const evaluation = simulate({ ok: false, error: prepared.error }, robot, scenario, { source: 'auto-planner' })
    return {
      kind: 'task',
      evaluation,
      plan: null,
      computeMs: performance.now() - started,
      searchAttempts: prepared.error.diagnostics?.searchAttempts ?? [],
    }
  }
  if (job.kind === 'validate') {
    const started = performance.now()
    const evaluation = simulate(job.plan, robot, job.scenario, { source: 'auto-planner' })
    return { kind: 'validate', evaluation, computeMs: performance.now() - started }
  }
  const scene = { ...job.scene, robot }
  const blocker = manualSweepBlocker(robot, job.from, job.to, createManualCollisionQuery(scene))
  if (job.kind === 'joint') return { kind: 'joint', blocker }
  const path = blocker ? planManualJointPath({
    ...scene,
    start: job.from,
    goal: job.to,
    homeJoints: job.to,
  }) : null
  return { kind: 'home', blocker, path }
}
