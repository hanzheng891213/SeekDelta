import { assetDefinition, type AssetInstance } from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import type { Vec3 } from '../domain/math'
import { uprightCosine, worldHalfHeight } from './collision'

/** 皮带沿 +X 的输送速度（m/s）。 */
export const BELT_SPEED_MPS = 0.28
/** 工件中心越过 `endX - BELT_COLLECT_EPS` 即被末端容器收集。 */
export const BELT_COLLECT_EPS = 0.04
/** 工件底面与带面（beltTopY）的贴合容差（m）。 */
export const BELT_CONTACT_TOLERANCE = 0.03
/** 带面 X 起始端 / 末端之外的判定宽容（m）。 */
export const BELT_X_START_TOLERANCE = 0.02
export const BELT_X_END_TOLERANCE = 0.03
/** 带面 Z 向（带宽）内外的判定宽容（m）。 */
export const BELT_Z_TOLERANCE = 0.03
/** 基本直立判定：物体局部 Y 轴与世界 Y 轴夹角的余弦下限。 */
export const BELT_UPRIGHT_MIN_COSINE = 0.85

export interface BeltStepResult {
  /** 输送后的世界中心位置（仅 X 改变）。 */
  position: Vec3
  /** 是否已到达容器入口、应由调用方收集并删除该工件。 */
  collected: boolean
}

/**
 * 工件是否正落在传送带带面上、处于可被皮带带动/收集的状态：
 * - 仅工件（`category === 'workpiece'`）参与，障碍物永不被输送；
 * - 底面贴近带面（容差 ±0.03 m），基本直立（uprightCosine > 0.85）；
 * - 中心落在带面 X 范围 `[startX - 0.02, endX + 0.03]`、Z 在带宽内（±0.03 m 宽容）。
 * 传送带偏移通过派生 cell 体现。
 */
export function isAssetOnBelt(asset: AssetInstance, cell: CellDefinition): boolean {
  if (asset.category !== 'workpiece') return false
  const definition = assetDefinition(asset.kind)
  const [x, y, z] = asset.position
  const bottom = y - worldHalfHeight(definition.dims, asset.quaternion)
  if (Math.abs(bottom - cell.conveyor.beltTopY) > BELT_CONTACT_TOLERANCE) return false
  if (x < cell.conveyor.startX - BELT_X_START_TOLERANCE) return false
  if (x > cell.conveyor.endX + BELT_X_END_TOLERANCE) return false
  if (Math.abs(z - cell.conveyor.centerZ) > cell.conveyor.width / 2 + BELT_Z_TOLERANCE) return false
  return uprightCosine(asset.quaternion) > BELT_UPRIGHT_MIN_COSINE
}

/**
 * 推进一个皮带步长：在带面上的工件沿 +X 移动 `BELT_SPEED_MPS * dt`；
 * 中心到达 `endX - BELT_COLLECT_EPS` 时标记 `collected`。
 * 不在带面上（或 dt 非法）时返回 null，调用方应保持原位。
 */
export function stepAssetOnBelt(
  asset: AssetInstance,
  cell: CellDefinition,
  dt: number,
): BeltStepResult | null {
  if (!Number.isFinite(dt) || dt < 0) return null
  if (!isAssetOnBelt(asset, cell)) return null
  const nextX = asset.position[0] + BELT_SPEED_MPS * dt
  return {
    position: [nextX, asset.position[1], asset.position[2]],
    collected: nextX >= cell.conveyor.endX - BELT_COLLECT_EPS,
  }
}
