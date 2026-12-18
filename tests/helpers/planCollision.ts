import type { AssetInstance } from '../../src/domain/assets'
import type { CellDefinition } from '../../src/domain/cell'
import type { Quat, Vec3 } from '../../src/domain/math'
import type { CompiledSequence } from '../../src/domain/motion'
import type { RobotDefinition } from '../../src/domain/robot'
import {
  buildStaticColliders,
  inspectArmCollisions,
  type ArmCollisionOptions,
  type CarriedAttachment,
} from '../../src/simulation/collision'

/** 独立于规划器的可审计回放检查：逐样本按阶段重建碰撞上下文并列出任何命中。 */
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
  const active = all.find((asset) => asset.id === options.activeWorkpieceId)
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
  const failures: string[] = []

  for (const sample of sequence.samples) {
    const step = sample.stepIndex
    const base: Omit<ArmCollisionOptions, 'joints' | 'aperture' | 'assets'> = {
      robot,
      cell,
      staticColliders,
      ignoreStaticIds: ['robot-base'],
    }
    let check: ArmCollisionOptions
    if (step <= 2) {
      check = {
        ...base,
        joints: sample.joints,
        aperture: sample.aperture,
        assets: [active, ...otherAssets],
        ignoreGripperAssetIds: [active.id],
      }
    } else if (step <= 6) {
      check = {
        ...base,
        joints: sample.joints,
        aperture: sample.aperture,
        assets: otherAssets,
        ignoreArmAssetIds: [active.id],
        carried: attachment,
      }
    } else if (step <= 8) {
      check = {
        ...base,
        joints: sample.joints,
        aperture: sample.aperture,
        assets: [placedActive, ...otherAssets],
        ignoreGripperAssetIds: [active.id],
      }
    } else {
      check = {
        ...base,
        joints: sample.joints,
        aperture: sample.aperture,
        assets: [placedActive, ...otherAssets],
      }
    }
    for (const hit of inspectArmCollisions(check)) {
      failures.push(
        `step=${step} sampleTime=${sample.time.toFixed(3)} ${hit.source}×${hit.targetId} (${hit.targetKind})`,
      )
      if (failures.length >= 15) return failures
    }
  }
  return failures
}
