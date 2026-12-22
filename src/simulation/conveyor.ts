import { assetDefinition, type AssetInstance } from '../domain/assets'
import { getConveyorFrame, type CellDefinition } from '../domain/cell'
import type { Vec3 } from '../domain/math'
import { uprightCosine, worldHalfHeight } from './collision'

/** 皮带沿带体起点→末端方向的输送速度（m/s）。 */
export const BELT_SPEED_MPS = 0.28
/** 工件沿带坐标越过 `length - BELT_COLLECT_EPS` 即被末端容器收集。 */
export const BELT_COLLECT_EPS = 0.04
/** 工件底面与带面（beltTopY）的贴合容差（m）。 */
export const BELT_CONTACT_TOLERANCE = 0.03
/** 带面 along 起始端 / 末端之外的判定宽容（m）；yaw=0 时即旧版 X 向宽容。 */
export const BELT_X_START_TOLERANCE = 0.02
export const BELT_X_END_TOLERANCE = 0.03
/** 带面 across 方向（带宽）内外的判定宽容（m）；yaw=0 时即旧版 Z 向宽容。 */
export const BELT_Z_TOLERANCE = 0.03
/** 基本直立判定：物体局部 Y 轴与世界 Y 轴夹角的余弦下限。 */
export const BELT_UPRIGHT_MIN_COSINE = 0.85

export interface BeltStepResult {
  /** 输送后的世界中心位置（沿当前朝向的 `direction` 推进，横向与高度不变）。 */
  position: Vec3
  /** 是否已到达容器入口、应由调用方收集并删除该工件。 */
  collected: boolean
}

/**
 * 工件是否正落在传送带带面上、处于可被皮带带动/收集的状态：
 * - 仅工件（`category === 'workpiece'`）参与，障碍物永不被输送；
 * - 底面贴近带面（容差 ±0.03 m），基本直立（uprightCosine > 0.85）；
 * - 用 `getConveyorFrame(cell).toLocal` 把中心换算为带局部 `along/across`：
 *   `along ∈ [-0.02, length + 0.03]`、`|across| ≤ width/2 + 0.03`。yaw=0 时等价于旧版 X/Z 范围。
 * 传送带偏移与四向朝向都通过派生 cell 的 frame 体现。
 */
export function isAssetOnBelt(asset: AssetInstance, cell: CellDefinition): boolean {
  if (asset.category !== 'workpiece') return false
  const definition = assetDefinition(asset.kind)
  const [x, y, z] = asset.position
  const bottom = y - worldHalfHeight(definition.dims, asset.quaternion)
  if (Math.abs(bottom - cell.conveyor.beltTopY) > BELT_CONTACT_TOLERANCE) return false
  const frame = getConveyorFrame(cell)
  const { along, across } = frame.toLocal(x, z)
  if (along < -BELT_X_START_TOLERANCE) return false
  if (along > frame.length + BELT_X_END_TOLERANCE) return false
  if (Math.abs(across) > frame.width / 2 + BELT_Z_TOLERANCE) return false
  return uprightCosine(asset.quaternion) > BELT_UPRIGHT_MIN_COSINE
}

/**
 * 推进一个皮带步长：在带面上的工件沿当前朝向 `frame.direction` 移动 `BELT_SPEED_MPS * dt`（保持 across 与高度）；
 * 带局部 `along >= length - BELT_COLLECT_EPS` 时标记 `collected`。yaw=0 时退化为沿 +X 推进、在 `endX - 0.04` 收集。
 * 不在带面上（或 dt 非法）时返回 null，调用方应保持原位。
 */
export function stepAssetOnBelt(
  asset: AssetInstance,
  cell: CellDefinition,
  dt: number,
): BeltStepResult | null {
  if (!Number.isFinite(dt) || dt < 0) return null
  if (!isAssetOnBelt(asset, cell)) return null
  const frame = getConveyorFrame(cell)
  const [x, y, z] = asset.position
  const { along } = frame.toLocal(x, z)
  const distance = BELT_SPEED_MPS * dt
  const nextAlong = along + distance
  return {
    position: [x + frame.direction[0] * distance, y, z + frame.direction[1] * distance],
    collected: nextAlong >= frame.length - BELT_COLLECT_EPS,
  }
}
