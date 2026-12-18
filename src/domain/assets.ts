import type { CellDefinition } from './cell'
import { getWorkpieceRestPose } from './cell'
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

export const MIN_WORKBENCH_WIDTH = 2.8
export const MAX_WORKBENCH_WIDTH = 5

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
  workpieces: AssetInstance[]
  obstacles: AssetInstance[]
  activeWorkpieceId: string | null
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
  return {
    workbenchWidth: cell.workbench.topSize[0],
    workpieces: [createAssetInstance('cube', 1, [rest[0], cell.tableTopY + cell.bin.floor + cube.dims[1] / 2, rest[2]])],
    obstacles: [
      createAssetInstance('bollard', 1, [
        cell.obstacle.position[0],
        cell.tableTopY + bollard.dims[1] / 2,
        cell.obstacle.position[2],
      ]),
    ],
    activeWorkpieceId: 'P-01',
  }
}

export function allAssets(state: WorkcellState): AssetInstance[] {
  return [...state.workpieces, ...state.obstacles]
}

export function findAsset(state: WorkcellState, id: string): AssetInstance | null {
  return allAssets(state).find((item) => item.id === id) ?? null
}

/**
 * 工作台从左侧固定边向右加宽，避免机器人基座、料箱与传送带在改变宽度时相对漂移。
 * 作业区域随台面右边界延伸，左侧与后 / 前边界保持原值。
 */
export function getCellForWidth(base: CellDefinition, width: number): CellDefinition {
  const clamped = Math.min(MAX_WORKBENCH_WIDTH, Math.max(MIN_WORKBENCH_WIDTH, width))
  const baseWidth = base.workbench.topSize[0]
  const leftEdge = base.workbench.centerX - baseWidth / 2
  const rightEdge = leftEdge + clamped
  const cell = structuredClone(base)
  cell.workbench.topSize[0] = clamped
  cell.workbench.centerX = leftEdge + clamped / 2
  cell.workArea.maxX = Math.max(base.workArea.maxX, rightEdge + 0.25)
  return cell
}

export function getWorkbenchLeftEdge(cell: CellDefinition): number {
  return cell.workbench.centerX - cell.workbench.topSize[0] / 2
}

export function getWorkbenchRightEdge(cell: CellDefinition): number {
  return cell.workbench.centerX + cell.workbench.topSize[0] / 2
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
