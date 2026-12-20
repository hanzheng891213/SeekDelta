import type { AssetInstance } from '../../src/domain/assets'
import type { CellDefinition } from '../../src/domain/cell'
import type { Quat, Vec3 } from '../../src/domain/math'
import type { CompiledSequence, WorkpieceState } from '../../src/domain/motion'
import { isWithinLimits, type RobotDefinition } from '../../src/domain/robot'
import {
  buildStaticColliders,
  inspectArmCollisions,
  type ArmCollisionOptions,
  type CarriedAttachment,
} from '../../src/simulation/collision'

type ReplayPhase = 'beforeGrip' | 'carry' | 'afterRelease' | 'final'

const FAILURE_LIMIT = 15

/**
 * 独立于规划器的可审计回放检查（不调用生产 validateCompiledSequence）：
 * 逐样本 + 相邻样本中点，按抓取前 / 夹持 / 释放后 / 最终阶段重建碰撞上下文并列出任何命中。
 * 语义与生产校验一致：抓取前忽略夹爪对活动工件，夹持段忽略机械臂对活动工件并独立检查夹持物，
 * 释放与抬升段忽略夹爪对已放置工件；最终段检查全部对象。
 */
export function validateSequenceCollisions(options: {
  robot: RobotDefinition
  cell: CellDefinition
  workpieces: readonly AssetInstance[]
  obstacles: readonly AssetInstance[]
  activeWorkpieceId: string
  target: { position: Vec3; quaternion: Quat }
  sequence: CompiledSequence
}): string[] {
  const { robot, cell, sequence } = options
  const all = [...options.workpieces, ...options.obstacles]
  const active = all.find((asset) => asset.id === options.activeWorkpieceId && asset.category === 'workpiece')
  if (!active) return ['missing active workpiece']
  const otherAssets = all.filter((asset) => asset.id !== active.id)
  const placedActive: AssetInstance = {
    ...active,
    position: [...options.target.position] as Vec3,
    quaternion: [...options.target.quaternion] as Quat,
  }
  const staticColliders = buildStaticColliders(cell)
  const attachment: CarriedAttachment | undefined =
    sequence.pickToolQuaternion && sequence.pickObjectQuaternion
      ? {
          instance: active,
          pickToolQuaternion: sequence.pickToolQuaternion,
          pickObjectQuaternion: sequence.pickObjectQuaternion,
        }
      : undefined
  const gripStepIndex = sequence.steps.findIndex(
    (step) => step.spec.kind === 'Gripper' && step.spec.endWorkpieceState === 'gripped',
  )
  const releaseStepIndex = sequence.steps.findIndex(
    (step) => step.spec.kind === 'Gripper' && step.spec.endWorkpieceState === 'placed',
  )

  const phaseOf = (stepIndex: number, workpiece: WorkpieceState): ReplayPhase => {
    if (gripStepIndex >= 0 && stepIndex <= gripStepIndex) return 'beforeGrip'
    if (releaseStepIndex >= 0 && stepIndex < releaseStepIndex) return 'carry'
    if (releaseStepIndex >= 0 && stepIndex <= releaseStepIndex + 1) return 'afterRelease'
    if (releaseStepIndex >= 0) return 'final'
    if (workpiece === 'bin') return 'beforeGrip'
    if (workpiece === 'gripped') return 'carry'
    return 'final'
  }

  const failures: string[] = []
  const report = (message: string): void => {
    if (failures.length < FAILURE_LIMIT) failures.push(message)
  }

  const replay = (
    label: string,
    stepIndex: number,
    workpiece: WorkpieceState,
    joints: readonly number[],
    aperture: number,
  ): void => {
    if (joints.length !== robot.joints.length || joints.some((value) => !Number.isFinite(value))) {
      report(`${label} 关节角数量或数值非法`)
      return
    }
    if (!isWithinLimits(robot, joints)) {
      report(`${label} joint-limits`)
      return
    }
    const phase = phaseOf(stepIndex, workpiece)
    const base = { robot, cell, staticColliders, ignoreStaticIds: ['robot-base'] as const }
    let check: ArmCollisionOptions
    if (phase === 'beforeGrip') {
      check = {
        ...base,
        joints,
        aperture,
        assets: [active, ...otherAssets],
        ignoreGripperAssetIds: [active.id],
      }
    } else if (phase === 'carry') {
      if (!attachment) {
        report(`${label} carried-attachment-missing`)
        return
      }
      check = {
        ...base,
        joints,
        aperture,
        assets: otherAssets,
        ignoreArmAssetIds: [active.id],
        carried: attachment,
      }
    } else if (phase === 'afterRelease') {
      check = {
        ...base,
        joints,
        aperture,
        assets: [placedActive, ...otherAssets],
        ignoreGripperAssetIds: [active.id],
      }
    } else {
      check = { ...base, joints, aperture, assets: [placedActive, ...otherAssets] }
    }
    for (const hit of inspectArmCollisions(check)) {
      report(`${label} ${hit.source}×${hit.targetId} (${hit.targetKind})`)
    }
  }

  const samples = sequence.samples
  for (let index = 0; index < samples.length; index += 1) {
    const sample = samples[index]
    replay(
      `step=${sample.stepIndex} sampleTime=${sample.time.toFixed(3)}`,
      sample.stepIndex,
      sample.workpiece,
      sample.joints,
      sample.aperture,
    )
    if (failures.length >= FAILURE_LIMIT) return failures
    const next = samples[index + 1]
    if (!next) continue
    const midJoints = sample.joints.map((value, axis) => value + ((next.joints[axis] ?? value) - value) * 0.5)
    const midStepIndex = next.stepIndex >= sample.stepIndex ? next.stepIndex : sample.stepIndex
    const midWorkpiece = next.stepIndex >= sample.stepIndex ? next.workpiece : sample.workpiece
    replay(
      `midpoint step=${sample.stepIndex}->${next.stepIndex} sampleTime=${((sample.time + next.time) / 2).toFixed(3)}`,
      midStepIndex,
      midWorkpiece,
      midJoints,
      (sample.aperture + next.aperture) / 2,
    )
    if (failures.length >= FAILURE_LIMIT) return failures
  }
  return failures
}
