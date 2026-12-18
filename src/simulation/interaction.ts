import {
  assetDefinition,
  getWorkbenchLeftEdge,
  getWorkbenchRightEdge,
  yawQuaternion,
  type AssetCategory,
  type AssetDefinition,
} from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import type { RobotDefinition } from '../domain/robot'
import {
  inspectObjectPlacement,
  makeOBB,
  worldHalfHeight,
  type StaticCollider,
} from './collision'
import {
  findStableRestCenter,
  getSupportSurfaces,
  isSupportedRestPose,
  raycastSupportSurface,
  type SupportSurface,
  type WorldRay,
} from './support'
import type { AssetInstance } from '../domain/assets'

export const DRAG_HOVER_LIFT = 0.025
export const SPAWN_DROP_LIFT = 0.055

function pointOnPlaneY(ray: WorldRay, planeY: number): Vec3 | null {
  if (Math.abs(ray.direction[1]) < 1e-8) return null
  const t = (planeY - ray.origin[1]) / ray.direction[1]
  if (t <= 0) return null
  return [ray.origin[0] + ray.direction[0] * t, planeY, ray.origin[2] + ray.direction[2] * t]
}

/**
 * 拖拽悬停位置：先用相机射线命中当前可见支撑面（台面、带面、料箱底、其他物体顶面），
 * 让物体可以自然叠到另一物体顶部；没有命中任何支撑面时把预览落到台面平面并交给调用方判非法。
 */
export function resolveAssetDragPosition(
  ray: WorldRay,
  instance: AssetInstance,
  surfaces: readonly SupportSurface[],
  fallbackY: number,
): { position: Vec3; surfaceY: number; onSupport: boolean } {
  const definition = assetDefinition(instance.kind)
  const halfHeight = worldHalfHeight(definition.dims, instance.quaternion)
  const hit = raycastSupportSurface(surfaces, ray)
  if (hit) {
    return {
      position: [hit.point[0], hit.surface.topY + halfHeight + DRAG_HOVER_LIFT, hit.point[2]],
      surfaceY: hit.surface.topY,
      onSupport: true,
    }
  }
  const fallback = pointOnPlaneY(ray, fallbackY) ?? [
    instance.position[0],
    fallbackY,
    instance.position[2],
  ]
  return {
    position: [fallback[0], surfaceYFallback(surfaces, fallbackY) + halfHeight + DRAG_HOVER_LIFT, fallback[2]],
    surfaceY: fallbackY,
    onSupport: false,
  }
}

function surfaceYFallback(surfaces: readonly SupportSurface[], fallbackY: number): number {
  return surfaces.find((surface) => surface.kind === 'table')?.topY ?? fallbackY
}

export interface TargetDragResult {
  hoverPosition: Vec3
  restPosition: Vec3
  yawQuaternion: Quat
  surfaceY: number
  onSupport: boolean
  supported: boolean
}

/**
 * 目标标记的拖拽位置：标记中心悬停在目标面上方，松手时提交到 restPosition。
 * 四个底角没有共同承托时仍返回候选（用于红色非法反馈），但 supported=false。
 */
export function resolveTargetDragPosition(
  ray: WorldRay,
  definition: AssetDefinition,
  yawDeg: number,
  surfaces: readonly SupportSurface[],
  fallbackY: number,
  currentWorldPosition: Vec3,
): TargetDragResult {
  const quat = yawQuaternion((yawDeg * Math.PI) / 180)
  const hit = raycastSupportSurface(surfaces, ray)
  const tableY = surfaceYFallback(surfaces, fallbackY)
  const halfHeight = definition.dims[1] / 2
  const xy =
    hit?.point ??
    pointOnPlaneY(ray, tableY) ?? [
      currentWorldPosition[0],
      tableY,
      currentWorldPosition[2],
    ]
  const surfaceY = hit?.surface.topY ?? tableY
  const restPosition: Vec3 = [xy[0], surfaceY + halfHeight, xy[2]]
  const hoverPosition: Vec3 = [xy[0], surfaceY + halfHeight + DRAG_HOVER_LIFT, xy[2]]
  const supported =
    hit !== null &&
    isSupportedRestPose(
      makeOBB(restPosition, definition.dims, quat),
      surfaces,
    )
  return { hoverPosition, restPosition, yawQuaternion: quat, surfaceY, onSupport: hit !== null, supported }
}

/**
 * 在工作台上寻找一个确定性的空闲落点。工件优先放在机械臂较易到达的左侧空区，
 * 障碍物优先放在远离夹爪作业线的右侧空区；只接受台面单独承托且不碰撞固定环境/其他物体的位置。
 */
export function findSpawnPosition(
  definition: AssetDefinition,
  cell: CellDefinition,
  assets: readonly AssetInstance[],
  staticColliders: readonly StaticCollider[],
  robot: RobotDefinition,
  joints: readonly number[],
  category: AssetCategory,
): Vec3 | null {
  const left = getWorkbenchLeftEdge(cell) + 0.15
  const right = getWorkbenchRightEdge(cell) - 0.15
  const depthHalf = cell.workbench.topSize[2] / 2 - 0.13
  const xs: number[] = []
  for (let x = left; x <= right + 1e-9; x += 0.14) xs.push(x)
  const zs: number[] = []
  for (let z = -depthHalf; z <= depthHalf + 1e-9; z += 0.13) zs.push(z)

  const preferences =
    category === 'workpiece'
      ? [
          [-0.48, -0.52],
          [-0.48, 0.5],
          [-0.32, 0.48],
          [-0.48, 0.2],
          [-0.3, 0.22],
          [-0.1, 0.56],
        ]
      : [
          [right - 0.05, 0.55],
          [right - 0.05, -0.58],
          [right - 0.25, 0.58],
          [right - 0.25, -0.58],
          [right - 0.45, 0.3],
        ]
  const candidates: Array<{ x: number; z: number; score: number }> = []
  for (const x of xs) {
    for (const z of zs) {
      let score = Number.POSITIVE_INFINITY
      for (let index = 0; index < preferences.length; index += 1) {
        const [px, pz] = preferences[index]
        const distance = Math.hypot(x - px, z - pz)
        score = Math.min(score, distance + index * 0.012)
      }
      candidates.push({ x, z, score })
    }
  }
  candidates.sort((a, b) => a.score - b.score || b.x - a.x || b.z - a.z)

  const surfaces = getSupportSurfaces(cell, assets)
  const quat = yawQuaternion(0)
  for (const candidate of candidates) {
    const restCenter = findStableRestCenter(candidate.x, candidate.z, definition.dims, quat, surfaces)
    if (!restCenter) continue
    if (Math.abs(restCenter[1] - definition.dims[1] / 2 - cell.tableTopY) > 0.001) continue
    const restObb = makeOBB(restCenter, definition.dims, quat)
    const blockers = inspectObjectPlacement({
      robot,
      cell,
      joints,
      aperture: 1,
      candidate: restObb,
      assets,
      staticColliders,
    })
    if (blockers.length > 0) continue
    return [restCenter[0], restCenter[1] + SPAWN_DROP_LIFT, restCenter[2]]
  }
  return null
}
