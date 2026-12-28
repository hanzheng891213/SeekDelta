import { assetDefinition, type AssetInstance } from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import type { Vec3 } from '../domain/math'
import { gripperApertureForWidth, type RobotDefinition } from '../domain/robot'
import {
  FALL_MOTION_CONFIG,
  postureOfQuaternion,
  type FallMotionConfig,
  type GraspAssessment,
  type WorkpieceMotionState,
  type WorkpieceRuntimeState,
  type WorkpieceSupport,
  type WorkpieceSupportKind,
} from '../domain/workpieceRuntime'
import { assetWorldAABB, getSupportSurfaces, type SupportSurface } from './support'

/** 运行时支撑面：把 support.ts 的静态面与地面 / 设备归并到“支撑”语义。 */
export interface RuntimeSupportSurface {
  kind: WorkpieceSupportKind
  objectId: string
  topY: number
  minX: number
  maxX: number
  minZ: number
  maxZ: number
  contactFace: string
}

function supportKindOf(surface: SupportSurface): WorkpieceSupportKind {
  if (surface.kind === 'table') return 'table'
  if (surface.kind === 'asset') return 'workpiece'
  return 'equipment'
}

/**
 * 全部可承托面：台面、传送带、料箱内底、其他工件顶面，加上有限世界地面。
 * 地面是 V2.0-2A 新增：物体跌落后不再立即删除，而由有限区域与地面接住。
 */
export function gatherRuntimeSupportSurfaces(
  cell: CellDefinition,
  assets: readonly AssetInstance[],
  excludeAssetId?: string,
  config: FallMotionConfig = FALL_MOTION_CONFIG,
): RuntimeSupportSurface[] {
  const surfaces = getSupportSurfaces(cell, assets, excludeAssetId).map((surface) => ({
    kind: supportKindOf(surface),
    objectId: surface.id,
    topY: surface.topY,
    minX: surface.minX,
    maxX: surface.maxX,
    minZ: surface.minZ,
    maxZ: surface.maxZ,
    contactFace: surface.kind === 'asset' ? 'top(+Y) of object' : `${surface.kind} top(+Y)`,
  }))
  surfaces.push({
    kind: 'ground',
    objectId: 'ground',
    topY: 0,
    minX: -config.worldHalfExtentM,
    maxX: config.worldHalfExtentM,
    minZ: -config.worldHalfExtentM,
    maxZ: config.worldHalfExtentM,
    contactFace: 'ground top(+Y)',
  })
  return surfaces
}

/**
 * 用当前实际位姿判断物体由什么承托：AABB 底面与某支撑面高度一致且水平投影有重叠。
 * 没有支撑时返回 kind='none'，不猜测“空中支撑”。
 */
export function detectWorkpieceSupport(
  asset: AssetInstance,
  cell: CellDefinition,
  assets: readonly AssetInstance[],
  config: FallMotionConfig = FALL_MOTION_CONFIG,
): WorkpieceSupport {
  const aabb = assetWorldAABB(asset)
  const bottom = aabb.minY
  let best: RuntimeSupportSurface | null = null
  let bestArea = 0
  for (const surface of gatherRuntimeSupportSurfaces(cell, assets, asset.id, config)) {
    if (Math.abs(surface.topY - bottom) > config.supportToleranceM) continue
    const overlapX = Math.max(0, Math.min(aabb.maxX, surface.maxX) - Math.max(aabb.minX, surface.minX))
    const overlapZ = Math.max(0, Math.min(aabb.maxZ, surface.maxZ) - Math.max(aabb.minZ, surface.minZ))
    const area = overlapX * overlapZ
    if (area <= 1e-6) continue
    if (!best || surface.topY > best.topY) {
      best = surface
      bestArea = area
    }
  }
  if (!best) {
    return { kind: 'none', objectId: null, normal: null, topY: null, contactAreaM2: null, contactFace: null }
  }
  return {
    kind: best.kind,
    objectId: best.objectId,
    normal: [0, 1, 0] as Vec3,
    topY: best.topY,
    contactAreaM2: Math.round(bestArea * 1e6) / 1e6,
    contactFace: best.contactFace,
  }
}

/** 物理速度 → 运动状态分类；静态未稳与真正静止明确区分。 */
export function classifyMotion(
  linear: Vec3,
  angular: Vec3,
  config: FallMotionConfig = FALL_MOTION_CONFIG,
): WorkpieceMotionState {
  const linearSpeed = Math.hypot(linear[0], linear[1], linear[2])
  const angularSpeed = Math.hypot(angular[0], angular[1], angular[2])
  if (linearSpeed <= config.restLinearSpeedMps && angularSpeed <= config.restAngularSpeedRadps) return 'resting'
  if (angularSpeed > config.rollSpeedRadps) return 'rolling'
  const horizontal = Math.hypot(linear[0], linear[2])
  if (horizontal > config.slideSpeedMps) return 'sliding'
  return 'falling'
}

export function sameSupport(a: WorkpieceSupport, b: WorkpieceSupport): boolean {
  return a.kind === b.kind && a.objectId === b.objectId && Math.abs((a.topY ?? 0) - (b.topY ?? 0)) < 1e-6
}

/** 是否位于有限世界边界之内；越界后必须停止积分、保留 ID 与最后状态。 */
export function isOutsideWorld(
  position: Vec3,
  config: FallMotionConfig = FALL_MOTION_CONFIG,
): { outside: boolean; reason: string } {
  const [x, y, z] = position
  if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
    return { outside: true, reason: '位置包含非有限值' }
  }
  if (Math.abs(x) > config.worldHalfExtentM || Math.abs(z) > config.worldHalfExtentM) {
    return { outside: true, reason: `水平越出世界边界 ±${config.worldHalfExtentM} m` }
  }
  if (y < config.worldMinY) return { outside: true, reason: `低于世界最低高度 ${config.worldMinY} m` }
  return { outside: false, reason: '' }
}

/**
 * 静止工件的静态抓取前置评估（不调用规划器，不授予许可）：
 * 等待稳定 → 姿态/策略 → 开度；其余留给任务求解的真实候选检查。
 */
export function assessRestingGrasp(
  asset: AssetInstance,
  runtime: WorkpieceRuntimeState,
  robot: RobotDefinition,
  evaluatedAtRevision: number | null = null,
): GraspAssessment {
  if (runtime.outOfBounds) {
    return {
      status: 'not-evaluated',
      reason: `已越界（${runtime.outOfBounds.reason}），不作为正常抓取目标`,
      evaluatedAtRevision,
    }
  }
  if (runtime.motion !== 'resting' || runtime.stableSeconds < FALL_MOTION_CONFIG.restHoldSeconds) {
    return {
      status: 'waiting-stable',
      reason: `工件仍在运动或尚未连续稳定 ${FALL_MOTION_CONFIG.restHoldSeconds.toFixed(2)} s（${runtime.motion}），等待稳定后再评估；不是永久拒绝`,
      evaluatedAtRevision,
    }
  }
  if (runtime.posture !== 'upright') {
    return {
      status: 'strategy-unsupported',
      reason: `当前标准竖直抓取策略未覆盖此姿态（${runtime.posture}）；需要有限候选或人工示教`,
      evaluatedAtRevision,
    }
  }
  if (runtime.support.kind === 'ground') {
    return {
      status: 'strategy-unsupported',
      reason:
        '当前标准竖直抓取策略仅覆盖台面作业高度，未覆盖地面高度；这是策略限制提示，不据此宣称运动学不可达。',
      evaluatedAtRevision,
    }
  }
  const definition = assetDefinition(asset.kind)
  if (gripperApertureForWidth(robot, definition.gripWidth) === null) {
    return {
      status: 'insufficient-opening',
      reason: `夹持宽度 ${definition.gripWidth.toFixed(3)} m 超出 ${robot.shortName} 夹爪开度范围`,
      evaluatedAtRevision,
    }
  }
  return {
    status: 'not-evaluated',
    reason: '静态前置检查通过；抓取全过程仍需任务求解的真实候选验证',
    evaluatedAtRevision,
  }
}

export function postureForAsset(asset: AssetInstance): WorkpieceRuntimeState['posture'] {
  return postureOfQuaternion(asset.quaternion)
}

/** 仅当运行时状态允许静态抓取时，才允许任务求解把它作为活动工件。 */
export function runtimeGraspGuard(runtime: WorkpieceRuntimeState): string | null {
  if (runtime.outOfBounds) return `活动工件已越界：${runtime.outOfBounds.reason}`
  if (runtime.motion !== 'resting') return `活动工件仍在运动（${runtime.motion}），等待稳定`
  return null
}
