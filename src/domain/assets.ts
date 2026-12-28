import type { CellDefinition } from './cell'
import { getWorkpieceRestPose, normalizeConveyorYawDeg } from './cell'
import { degToRad, type Quat, type Vec3 } from './math'

export type AssetCategory = 'workpiece' | 'obstacle'
export type AssetShape = 'box' | 'prism' | 'cylinder'
export type AssetTone = 'primary' | 'alt' | 'warm'

export type AssetKind =
  | 'cube'
  | 'mini'
  | 'slab'
  | 'bar'
  | 'prism'
  | 'cylinder'
  | 'bollard'
  | 'lowBarrier'
  | 'tower'
  | 'wall'

export interface AssetDefinition {
  kind: AssetKind
  category: AssetCategory
  shape: AssetShape
  /** 外包络尺寸（X/Y/Z，m）；物理碰撞使用同尺寸 OBB。 */
  dims: Vec3
  /** 质量（kg），仅用于浏览器内刚体物理。 */
  mass: number
  tone: AssetTone
  /** 夹爪接触面沿夹爪局部 Z 轴的宽度（m）。 */
  gripWidth: number
}

/** 资产库：6 种工件（含原有标准立方体）与 4 种障碍物（含原有固定墩）。 */
export const ASSET_CATALOG: readonly AssetDefinition[] = [
  { kind: 'cube', category: 'workpiece', shape: 'box', dims: [0.052, 0.052, 0.052], mass: 0.12, tone: 'primary', gripWidth: 0.052 },
  { kind: 'mini', category: 'workpiece', shape: 'box', dims: [0.034, 0.034, 0.04], mass: 0.055, tone: 'alt', gripWidth: 0.04 },
  { kind: 'slab', category: 'workpiece', shape: 'box', dims: [0.078, 0.022, 0.05], mass: 0.075, tone: 'warm', gripWidth: 0.05 },
  { kind: 'bar', category: 'workpiece', shape: 'box', dims: [0.096, 0.036, 0.05], mass: 0.13, tone: 'alt', gripWidth: 0.05 },
  { kind: 'prism', category: 'workpiece', shape: 'prism', dims: [0.056, 0.06, 0.05], mass: 0.11, tone: 'primary', gripWidth: 0.05 },
  { kind: 'cylinder', category: 'workpiece', shape: 'cylinder', dims: [0.058, 0.064, 0.058], mass: 0.1, tone: 'alt', gripWidth: 0.058 },
  { kind: 'bollard', category: 'obstacle', shape: 'box', dims: [0.2, 0.2, 0.17], mass: 4, tone: 'primary', gripWidth: 0.17 },
  { kind: 'lowBarrier', category: 'obstacle', shape: 'box', dims: [0.34, 0.1, 0.1], mass: 3.2, tone: 'warm', gripWidth: 0.1 },
  { kind: 'tower', category: 'obstacle', shape: 'box', dims: [0.1, 0.34, 0.1], mass: 3.8, tone: 'alt', gripWidth: 0.1 },
  { kind: 'wall', category: 'obstacle', shape: 'box', dims: [0.34, 0.26, 0.08], mass: 4.6, tone: 'primary', gripWidth: 0.08 },
]

const CATALOG_BY_KIND = new Map<AssetKind, AssetDefinition>(ASSET_CATALOG.map((item) => [item.kind, item]))

export const WORKPIECE_CATALOG = ASSET_CATALOG.filter((item) => item.category === 'workpiece')
export const OBSTACLE_CATALOG = ASSET_CATALOG.filter((item) => item.category === 'obstacle')

/** 工作台宽度为 Z 向深度；“变宽”沿前后对称扩展，X 长度保持 2.80 m。 */
export const MIN_WORKBENCH_WIDTH = 1.5
export const MAX_WORKBENCH_WIDTH = 4

export interface AssetInstance {
  id: string
  /** 工作台内稳定编号，例如 P-01 / O-02。 */
  code: string
  kind: AssetKind
  category: AssetCategory
  /** 外包络中心的世界坐标（m）。 */
  position: Vec3
  /** [x,y,z,w]；拖拽和物理求解都会更新它。 */
  quaternion: Quat
}

export interface WorkcellState {
  workbenchWidth: number
  /** 传送带在台面 XZ 上的附加平移（m），容器随传送带一起移动。 */
  conveyorOffset: [number, number]
  /** 传送带绕 Y 轴的水平朝向（度）：仅 0/90/180/270；写入派生 cell 的 `conveyor.yawDeg`。 */
  conveyorYawDeg: number
  /** 物料箱在台面 XZ 上的附加平移（m）。 */
  binOffset: [number, number]
  conveyorLocked: boolean
  binLocked: boolean
  containerCount: number
  workpieces: AssetInstance[]
  obstacles: AssetInstance[]
  activeWorkpieceId: string | null
  /**
   * V2.0-2A 工件运行状态（跌落 / 静止 / 支撑 / 姿态 / 抓取评估 / 历史事件）。
   * 可选：旧快照与夹具没有该字段时按“未评估”处理，不伪造历史。
   */
  assetStates?: Record<string, import('./workpieceRuntime').WorkpieceRuntimeState>
}

export function assetDefinition(kind: AssetKind): AssetDefinition {
  const definition = CATALOG_BY_KIND.get(kind)
  if (!definition) throw new Error(`未知资产类型：${kind}`)
  return definition
}

/** 绕世界 Y 轴旋转的纯四元数；用于拖拽朝向与目标位姿。 */
export function yawQuaternion(yawRad: number): Quat {
  return [0, Math.sin(yawRad / 2), 0, Math.cos(yawRad / 2)]
}

/**
 * 世界 XZ 点相对机械臂基座的方位角（rad）：`atan2(-(z - bz), x - bx)`。
 * 这是“工具朝下、夹爪正对目标”的取件/放置工具偏航；初始标准立方体与新增工件落点都按该方位角朝向。
 */
export function azimuthFromBase(cell: CellDefinition, x: number, z: number): number {
  return Math.atan2(-(z - cell.robotBase[2]), x - cell.robotBase[0])
}

/** 默认料箱内工件的取件方位角（rad）；与初始 cube 偏航、3R 取件工具偏航一致。 */
export function getPickAzimuthRad(cell: CellDefinition): number {
  return azimuthFromBase(cell, cell.bin.position[0], cell.bin.position[2])
}

export function createAssetInstance(
  kind: AssetKind,
  index: number,
  position: Vec3,
  quaternion: Quat = [0, 0, 0, 1],
): AssetInstance {
  const definition = assetDefinition(kind)
  const prefix = definition.category === 'workpiece' ? 'P' : 'O'
  const number = String(index).padStart(2, '0')
  return {
    id: `${prefix}-${number}`,
    code: `${prefix}-${number}`,
    kind,
    category: definition.category,
    position: [...position] as Vec3,
    quaternion: [...quaternion] as Quat,
  }
}

export function createInitialWorkcellState(cell: CellDefinition): WorkcellState {
  const rest = getWorkpieceRestPose(cell).bin
  const cube = assetDefinition('cube')
  const bollard = assetDefinition('bollard')
  // 初始 cube 偏航 = 取件方位角，使 3R 的取件工具偏航与工件朝向一致、6R 在取件位无需额外对向。
  const pickYawRad = getPickAzimuthRad(cell)
  return {
    workbenchWidth: cell.workbench.topSize[2],
    conveyorOffset: [0, 0],
    conveyorYawDeg: 0,
    binOffset: [0, 0],
    conveyorLocked: false,
    binLocked: false,
    containerCount: 0,
    workpieces: [
      createAssetInstance(
        'cube',
        1,
        [rest[0], cell.tableTopY + cell.bin.floor + cube.dims[1] / 2, rest[2]],
        yawQuaternion(pickYawRad),
      ),
    ],
    obstacles: [
      createAssetInstance('bollard', 1, [
        cell.obstacle.position[0],
        cell.tableTopY + bollard.dims[1] / 2,
        cell.obstacle.position[2],
      ]),
    ],
    activeWorkpieceId: 'P-01',
    assetStates: {},
  }
}

export function allAssets(state: WorkcellState): AssetInstance[] {
  return [...state.workpieces, ...state.obstacles]
}

export function findAsset(state: WorkcellState, id: string): AssetInstance | null {
  return allAssets(state).find((item) => item.id === id) ?? null
}

/**
 * 工作台“变宽”：X 向长度、台面中心与机器人基座保持 2.80 m 场景不变，
 * Z 向宽度（`workbench.topSize[2]`）在 1.50–4.00 m 内以 Z=0 为中心向正负两侧对称扩展；
 * 传送带与料箱只按各自偏移平移，不随宽度改变相对位置。
 * 作业区域 X 边界保持原值，Z 边界对称扩展（至少比台面宽 0.27 m）。
 */
export type CellOffsets = {
  conveyorOffset?: readonly [number, number]
  /** 传送带朝向（度，0/90/180/270）；缺省沿用 base 的 yawDeg（默认 0）。 */
  conveyorYawDeg?: number
  binOffset?: readonly [number, number]
}

function clampWidth(base: CellDefinition, width: number): number {
  const requested = Number.isFinite(width) ? width : base.workbench.topSize[2]
  return Math.min(MAX_WORKBENCH_WIDTH, Math.max(MIN_WORKBENCH_WIDTH, requested))
}

export function getCellForWidth(
  base: CellDefinition,
  width: number,
  offsets: CellOffsets = {},
): CellDefinition {
  const clamped = clampWidth(base, width)
  const cell = structuredClone(base)
  // X 长度与中心保持 2.80 m 不变；Z 向（宽度）以台面中心对称扩展。
  cell.workbench.topSize[2] = clamped
  const workAreaHalfZ = Math.max(
    Math.abs(base.workArea.minZ),
    Math.abs(base.workArea.maxZ),
    clamped / 2 + 0.27,
  )
  cell.workArea.minZ = -workAreaHalfZ
  cell.workArea.maxZ = workAreaHalfZ
  const [conveyorDx, conveyorDz] = offsets.conveyorOffset ?? [0, 0]
  if (conveyorDx !== 0 || conveyorDz !== 0) {
    cell.conveyor.startX += conveyorDx
    cell.conveyor.endX += conveyorDx
    cell.conveyor.centerZ += conveyorDz
  }
  // 朝向只绕皮带中心旋转：startX/endX/centerZ 保持未旋转基准位移，由 getConveyorFrame 换算世界坐标。
  cell.conveyor.yawDeg = normalizeConveyorYawDeg(offsets.conveyorYawDeg ?? base.conveyor.yawDeg ?? 0)
  const [binDx, binDz] = offsets.binOffset ?? [0, 0]
  if (binDx !== 0 || binDz !== 0) {
    cell.bin.position[0] += binDx
    cell.bin.position[2] += binDz
  }
  return cell
}

/** 兼容别名：带偏移地生成派生工作台。 */
export const getCellForWidthWithOffsets = getCellForWidth

export function getCellForState(
  base: CellDefinition,
  state: Pick<WorkcellState, 'workbenchWidth' | 'conveyorOffset' | 'binOffset'> & {
    /** 旧调用可省略，缺省按 0 处理。 */
    conveyorYawDeg?: number
  },
): CellDefinition {
  return getCellForWidth(base, state.workbenchWidth, {
    conveyorOffset: state.conveyorOffset,
    conveyorYawDeg: state.conveyorYawDeg ?? 0,
    binOffset: state.binOffset,
  })
}

export function getWorkbenchLeftEdge(cell: CellDefinition): number {
  return cell.workbench.centerX - cell.workbench.topSize[0] / 2
}

export function getWorkbenchRightEdge(cell: CellDefinition): number {
  return cell.workbench.centerX + cell.workbench.topSize[0] / 2
}

export function getWorkbenchBackEdge(cell: CellDefinition): number {
  return -cell.workbench.topSize[2] / 2
}

export function getWorkbenchFrontEdge(cell: CellDefinition): number {
  return cell.workbench.topSize[2] / 2
}

export function getTargetWorldPose(positionBase: Vec3, yawDeg: number, cell: CellDefinition): { position: Vec3; quaternion: Quat } {
  return {
    position: [cell.robotBase[0] + positionBase[0], cell.robotBase[1] + positionBase[1], cell.robotBase[2] + positionBase[2]],
    quaternion: yawQuaternion(degToRad(yawDeg)),
  }
}

export function worldToTargetBase(positionWorld: Vec3, yawDeg: number, cell: CellDefinition): { position: Vec3; yawDeg: number } {
  return {
    position: [
      positionWorld[0] - cell.robotBase[0],
      positionWorld[1] - cell.robotBase[1],
      positionWorld[2] - cell.robotBase[2],
    ],
    yawDeg,
  }
}
