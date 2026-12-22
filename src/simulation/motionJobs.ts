import { getRobotDefinition } from '../domain/robot'
import { armSweepStepCount, buildStaticColliders, inspectArmCollisions, type ArmCollisionOptions } from './collision'
import { planManualJointPath, planWorkcellMotion, type PlanRequest, type PlanResult } from './planner'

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
  | { kind: 'plan'; robotId: string; request: Omit<PlanRequest, 'robot'> }
  | {
    kind: 'joint' | 'home'
    robotId: string
    scene: Omit<ManualCollisionScene, 'robot'>
    from: readonly number[]
    to: readonly number[]
  }

export type MotionReply =
  | { kind: 'plan'; result: PlanResult; computeMs: number }
  | { kind: 'joint'; blocker: string }
  | { kind: 'home'; blocker: string; path: number[][] | null }

export function runMotionJob(job: MotionJob): MotionReply {
  const robot = getRobotDefinition(job.robotId)
  if (job.kind === 'plan') {
    const started = performance.now()
    const result = planWorkcellMotion({ ...job.request, robot })
    return { kind: 'plan', result, computeMs: performance.now() - started }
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
