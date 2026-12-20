import { Quaternion } from 'three'
import { assetDefinition, type AssetInstance } from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import { degToRad, type Quat, type Vec3 } from '../domain/math'
import { worldHalfHeight } from './collision'
import { quatFromTuple, quatToTuple, vecFromTuple } from './math'
import { getSupportSurfaces, type SupportSurface } from './support'

/** 旋转轴：yaw 绕世界 Y，pitch 绕世界 X，roll 绕世界 Z。 */
export type RotateAxis = 'yaw' | 'pitch' | 'roll'

/** 单次键盘/滚轮旋转步长（度），与设计约定的 ±15° 一致。 */
export const ROTATION_STEP_DEG = 15
/** 倾斜旋转后物体底部与支撑面之间预留的沉降间隙（m）。 */
export const ROTATION_CLEARANCE = 0.012

const WORLD_AXES: Readonly<Record<RotateAxis, Vec3>> = {
  yaw: [0, 1, 0],
  pitch: [1, 0, 0],
  roll: [0, 0, 1],
}

/** 旋转轴对应的世界坐标轴向量：偏航=+Y，俯仰=+X，翻滚=+Z。 */
export function worldAxisForRotation(axis: RotateAxis): Vec3 {
  return [...WORLD_AXES[axis]] as Vec3
}

export interface RotatedAssetPose {
  position: Vec3
  quaternion: Quat
}

/**
 * 当前位置正下方最高的承托面（台面/带面/料箱内底/其他物体顶面）。
 * 只考虑顶面不高于物体当前中心的承托面，避免把叠在物体上方的物体误当成支撑而把物体顶飞。
 */
function supportBelow(asset: AssetInstance, cell: CellDefinition, assets: readonly AssetInstance[]): SupportSurface | null {
  const surfaces = getSupportSurfaces(cell, assets, asset.id)
  const [x, , z] = asset.position
  const limitY = asset.position[1] + 0.02
  let best: SupportSurface | null = null
  for (const surface of surfaces) {
    if (surface.topY > limitY) continue
    if (x < surface.minX || x > surface.maxX || z < surface.minZ || z > surface.maxZ) continue
    if (!best || surface.topY > best.topY) best = surface
  }
  return best
}

/**
 * 绕世界轴旋转资产位姿（四元数左乘：q' = deltaQ · q，旋转轴始终在世界系）。
 * - `yaw`：仅改变偏航，保持位置与高度；
 * - `pitch` / `roll`：按当前位置最高支撑面抬升，使旋转后 AABB 底部至少为
 *   `supportTop + worldHalfHeight(dims, q') + 0.012`；若原本悬空/高于该高度则保持当前 y，
 *   绝不把物体压进支撑面。旋转后的微小悬空由随后物理沉降消除。
 */
export function rotateAssetPose(
  asset: AssetInstance,
  cell: CellDefinition,
  assets: readonly AssetInstance[],
  axis: RotateAxis,
  deltaDeg: number,
): RotatedAssetPose {
  const definition = assetDefinition(asset.kind)
  const current = quatFromTuple(asset.quaternion)
  const delta = new Quaternion().setFromAxisAngle(
    vecFromTuple(worldAxisForRotation(axis)),
    degToRad(deltaDeg),
  )
  const quaternion = quatToTuple(delta.multiply(current))
  const position: Vec3 = [...asset.position] as Vec3
  if (axis === 'yaw' || deltaDeg === 0) return { position, quaternion }

  const support = supportBelow(asset, cell, assets)
  if (!support) return { position, quaternion }
  const liftedY = support.topY + worldHalfHeight(definition.dims, quaternion) + ROTATION_CLEARANCE
  position[1] = Math.max(asset.position[1], liftedY)
  return { position, quaternion }
}
