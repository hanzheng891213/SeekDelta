import {
  assetDefinition,
  getWorkbenchBackEdge,
  getWorkbenchFrontEdge,
  getWorkbenchLeftEdge,
  getWorkbenchRightEdge,
  type AssetInstance,
} from '../domain/assets'
import { getConveyorFrame, type CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import { obbAxes, type OBB } from './collision'

export interface SupportSurface {
  id: string
  kind: 'table' | 'conveyor' | 'bin' | 'asset'
  topY: number
  minX: number
  maxX: number
  minZ: number
  maxZ: number
}

export interface WorldRay {
  origin: Vec3
  direction: Vec3
}

/**
 * 所有可承托物体的水平顶面：台面（随 Z 向宽度）、传送带（随传送带偏移与四向朝向）、料箱内底（随料箱偏移）
 * 与场景中其余物体的顶面。容器只参与碰撞、不参与支撑，因此不在列表中。
 * 传入派生 cell（`getCellForWidth` / `getCellForState`）即可让移动后的传送带/料箱与加宽台面生效。
 * 传送带支撑面取 `getConveyorFrame(cell).beltBounds`（yaw 仅 90° 倍数，AABB 与旋转后带面精确一致）。
 */
export function getSupportSurfaces(
  cell: CellDefinition,
  assets: readonly AssetInstance[],
  excludeAssetId?: string,
): SupportSurface[] {
  const conveyor = getConveyorFrame(cell)
  const surfaces: SupportSurface[] = [
    {
      id: 'table',
      kind: 'table',
      topY: cell.tableTopY,
      minX: getWorkbenchLeftEdge(cell),
      maxX: getWorkbenchRightEdge(cell),
      minZ: getWorkbenchBackEdge(cell),
      maxZ: getWorkbenchFrontEdge(cell),
    },
    {
      id: 'conveyor',
      kind: 'conveyor',
      topY: conveyor.beltTopY,
      minX: conveyor.beltBounds.minX,
      maxX: conveyor.beltBounds.maxX,
      minZ: conveyor.beltBounds.minZ,
      maxZ: conveyor.beltBounds.maxZ,
    },
    {
      id: 'bin-floor',
      kind: 'bin',
      topY: cell.tableTopY + cell.bin.floor,
      minX: cell.bin.position[0] - (cell.bin.outer[0] / 2 - cell.bin.wall),
      maxX: cell.bin.position[0] + (cell.bin.outer[0] / 2 - cell.bin.wall),
      minZ: cell.bin.position[2] - (cell.bin.outer[2] / 2 - cell.bin.wall),
      maxZ: cell.bin.position[2] + (cell.bin.outer[2] / 2 - cell.bin.wall),
    },
  ]
  for (const asset of assets) {
    if (asset.id === excludeAssetId) continue
    const aabb = assetWorldAABB(asset)
    surfaces.push({
      id: asset.id,
      kind: 'asset',
      topY: aabb.maxY,
      minX: aabb.minX,
      maxX: aabb.maxX,
      minZ: aabb.minZ,
      maxZ: aabb.maxZ,
    })
  }
  return surfaces
}

export function assetWorldAABB(asset: AssetInstance): {
  minX: number
  maxX: number
  minY: number
  maxY: number
  minZ: number
  maxZ: number
} {
  const definition = assetDefinition(asset.kind)
  const half = [definition.dims[0] / 2, definition.dims[1] / 2, definition.dims[2] / 2] as Vec3
  const axes = obbAxes({ center: asset.position, halfExtents: half, quaternion: asset.quaternion })
  const hx = Math.abs(axes[0][0]) * half[0] + Math.abs(axes[1][0]) * half[1] + Math.abs(axes[2][0]) * half[2]
  const hy = Math.abs(axes[0][1]) * half[0] + Math.abs(axes[1][1]) * half[1] + Math.abs(axes[2][1]) * half[2]
  const hz = Math.abs(axes[0][2]) * half[0] + Math.abs(axes[1][2]) * half[1] + Math.abs(axes[2][2]) * half[2]
  return {
    minX: asset.position[0] - hx,
    maxX: asset.position[0] + hx,
    minY: asset.position[1] - hy,
    maxY: asset.position[1] + hy,
    minZ: asset.position[2] - hz,
    maxZ: asset.position[2] + hz,
  }
}

export function raycastSupportSurface(
  surfaces: readonly SupportSurface[],
  ray: WorldRay,
): { surface: SupportSurface; point: Vec3 } | null {
  const { origin, direction } = ray
  if (Math.abs(direction[1]) < 1e-9) return null
  let best: { surface: SupportSurface; point: Vec3; t: number } | null = null
  for (const surface of surfaces) {
    const t = (surface.topY - origin[1]) / direction[1]
    if (t <= 0) continue
    const x = origin[0] + direction[0] * t
    const z = origin[2] + direction[2] * t
    if (x < surface.minX || x > surface.maxX || z < surface.minZ || z > surface.maxZ) continue
    if (!best || t < best.t) best = { surface, point: [x, surface.topY, z], t }
  }
  return best ? { surface: best.surface, point: best.point } : null
}

/** 返回指定 XZ 处最高的承托面；可排除某个物体本身。 */
export function findSupportAt(
  surfaces: readonly SupportSurface[],
  x: number,
  z: number,
  kind?: SupportSurface['kind'],
): SupportSurface | null {
  let best: SupportSurface | null = null
  for (const surface of surfaces) {
    if (kind && surface.kind !== kind) continue
    if (x < surface.minX || x > surface.maxX || z < surface.minZ || z > surface.maxZ) continue
    if (!best || surface.topY > best.topY) best = surface
  }
  return best
}

function rotatedLocal(obb: OBB, local: Vec3): Vec3 {
  const axes = obbAxes(obb)
  return [
    obb.center[0] + axes[0][0] * local[0] + axes[1][0] * local[1] + axes[2][0] * local[2],
    obb.center[1] + axes[0][1] * local[0] + axes[1][1] * local[1] + axes[2][1] * local[2],
    obb.center[2] + axes[0][2] * local[0] + axes[1][2] * local[1] + axes[2][2] * local[2],
  ]
}

/**
 * 检查 OBB 的四个底角是否由同一高度的承托面完整托住。
 * 只要任一底角悬空或四角高度不一致，即认为该姿态放在目标处会倾倒，需由物理沉降或重新定位。
 */
export function isSupportedRestPose(obb: OBB, surfaces: readonly SupportSurface[], inset = 0.92): boolean {
  const hx = obb.halfExtents[0] * inset
  const hy = obb.halfExtents[1]
  const hz = obb.halfExtents[2] * inset
  const corners: Vec3[] = []
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) corners.push(rotatedLocal(obb, [sx * hx, -hy, sz * hz]))
  }
  const lowest = Math.min(...corners.map((corner) => corner[1]))
  const highest = Math.max(...corners.map((corner) => corner[1]))
  if (highest - lowest > 0.004) return false

  for (const corner of corners) {
    const surface = findSupportAt(surfaces, corner[0], corner[2])
    if (!surface) return false
    if (Math.abs(surface.topY - corner[1]) > 0.005) return false
  }
  return true
}

/**
 * 为直立目标寻找可稳定放置的中心高度。`quaternion` 只需包含绕 Y 的朝向；
 * 若四个底角没有共同支撑则返回 null。
 */
export function findStableRestCenter(
  centerX: number,
  centerZ: number,
  size: Vec3,
  yawQuaternion: Quat,
  surfaces: readonly SupportSurface[],
): Vec3 | null {
  const half: Vec3 = [size[0] / 2, size[1] / 2, size[2] / 2]
  const axes = obbAxes({ center: [centerX, 0, centerZ], halfExtents: half, quaternion: yawQuaternion })
  let requiredTop: number | null = null
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const lx = sx * half[0] * 0.92
      const lz = sz * half[2] * 0.92
      const x = centerX + axes[0][0] * lx + axes[2][0] * lz
      const z = centerZ + axes[0][2] * lx + axes[2][2] * lz
      const surface = findSupportAt(surfaces, x, z)
      if (!surface) return null
      if (requiredTop === null) requiredTop = surface.topY
      else if (Math.abs(requiredTop - surface.topY) > 0.003) return null
    }
  }
  return requiredTop === null ? null : [centerX, requiredTop + half[1], centerZ]
}

/** 目标对象的放置合法性：四角稳定支撑，并且物体与其他物体/机械臂不穿透。 */
export function isStableObjectPose(
  position: Vec3,
  size: Vec3,
  quaternion: Quat,
  surfaces: readonly SupportSurface[],
): boolean {
  return isSupportedRestPose(
    { center: position, halfExtents: [size[0] / 2, size[1] / 2, size[2] / 2], quaternion },
    surfaces,
  )
}
