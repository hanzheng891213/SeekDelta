import {
  assetDefinition,
  type AssetInstance,
} from '../domain/assets'
import {
  WORKCELL,
  getTaskPoints,
  getWorkpieceRestPose,
  type CellDefinition,
} from '../domain/cell'
import { radToDeg, type Vec3 } from '../domain/math'
import { AXIS_6R, type RobotDefinition } from '../domain/robot'

/** 仅用于默认场景的兼容常量；页面中的轨迹、目标预设与视频回放全部由当前场景动态生成。 */
export const TASK_POINTS = getTaskPoints(WORKCELL)
export const PICK_YAW_DEG = radToDeg(Math.atan2(-TASK_POINTS.pick[2], TASK_POINTS.pick[0]))

export type TargetPresetKey = 'pick' | 'place' | 'high'

export interface TargetPreset {
  key: TargetPresetKey
  label: string
  hint: string
  values: TargetFields
}

export interface TargetFields {
  x: number
  y: number
  z: number
  yawDeg: number
}

export type TargetField = keyof TargetFields

export interface TargetFieldDefinition {
  key: TargetField
  label: string
  unit: string
  min: number
  max: number
  step: number
  decimals: number
}

/**
 * 输入范围：基座坐标系，平移 m、方位角 deg；Y 下限为台面安全高度附近。
 * X/Z 随台面宽度与机械臂臂展动态扩展，这样目标既能放在工作台面上，也能被广域 6R 放到更远处。
 */
export function getTargetFields(cell: CellDefinition, robot: RobotDefinition = AXIS_6R): TargetFieldDefinition[] {
  const baseX = cell.robotBase[0]
  const baseZ = cell.robotBase[2]
  const leftEdge = cell.workbench.centerX - cell.workbench.topSize[0] / 2
  const rightEdge = cell.workbench.centerX + cell.workbench.topSize[0] / 2
  const halfDepth = cell.workbench.topSize[2] / 2
  const xMin = Math.max(0.15, round2(leftEdge + 0.06 - baseX))
  const xMax = Math.max(xMin + 0.05, round2(Math.min(rightEdge - 0.06 - baseX, robot.reachRadius - 0.04)))
  const zMin = round2(-halfDepth + 0.06 - baseZ)
  const zMax = round2(halfDepth - 0.06 - baseZ)
  return [
    { key: 'x', label: 'X', unit: 'm', min: xMin, max: xMax, step: 0.005, decimals: 3 },
    { key: 'y', label: 'Y', unit: 'm', min: -0.17, max: 0.42, step: 0.005, decimals: 3 },
    { key: 'z', label: 'Z', unit: 'm', min: zMin, max: zMax, step: 0.005, decimals: 3 },
    { key: 'yawDeg', label: 'YAW', unit: '°', min: -180, max: 180, step: 1, decimals: 1 },
  ]
}

function round2(value: number): number {
  return Math.round(value * 100) / 100
}

/** 默认 6R / 默认台面下的目标范围；组件通常使用 `getTargetFields(cell, robot)`。 */
export const TARGET_FIELDS: TargetFieldDefinition[] = getTargetFields(WORKCELL, AXIS_6R)

function round1(value: number): number {
  return Math.round(value * 10) / 10
}

function round3(value: number): number {
  return Math.round(value * 1000) / 1000
}

function yawDegFromQuaternion(quaternion: readonly [number, number, number, number]): number {
  const q = quaternion
  return radToDeg(Math.atan2(2 * (q[3] * q[1] + q[0] * q[2]), 1 - 2 * (q[1] * q[1] + q[0] * q[0])))
}

/** 当前场景的取件 / 放置 / 越障高位预设；取件位与放置位随活动工件和带面高度更新。 */
export function getTargetPresets(cell: CellDefinition, active?: AssetInstance | null): TargetPreset[] {
  const base = cell.robotBase
  const activeDefinition = active ? assetDefinition(active.kind) : null
  const rest = getWorkpieceRestPose(cell)
  const pickWorld = active?.position ?? rest.bin
  const pickYaw = active ? yawDegFromQuaternion(active.quaternion) : PICK_YAW_DEG
  // 传送带可移动：放置位预设在带面起点附近取一个随带体移动的落点，z 跟随带中心。
  // 起点 +0.16 m 在默认传送带下即 0.20 m（与原默认目标一致），移动后仍落在 6R / 6RW / 7R 可达范围。
  const placeX = Math.min(cell.conveyor.endX - 0.15, cell.conveyor.startX + 0.16)
  const placeWorld: Vec3 = [
    placeX,
    cell.conveyor.beltTopY + (activeDefinition?.dims[1] ?? cell.workpiece.size) / 2,
    cell.conveyor.centerZ,
  ]
  return [
    {
      key: 'pick',
      label: '取件位',
      hint: '活动工件当前中心，工具垂直向下',
      values: {
        x: round3(pickWorld[0] - base[0]),
        y: round3(pickWorld[1] - base[1]),
        z: round3(pickWorld[2] - base[2]),
        yawDeg: round1(pickYaw),
      },
    },
    {
      key: 'place',
      label: '放置位',
      hint: '传送带目标中心，工具垂直向下',
      values: {
        x: round3(placeWorld[0] - base[0]),
        y: round3(placeWorld[1] - base[1]),
        z: round3(placeWorld[2] - base[2]),
        yawDeg: round1(cell.target.yawDeg),
      },
    },
    {
      key: 'high',
      label: '越障高位',
      hint: '工作区中上部转运点（仅作为手动 IK 参考，不保证可放置）',
      values: { x: 0.64, y: 0.34, z: 0, yawDeg: 0 },
    },
  ]
}

export const TARGET_PRESETS: TargetPreset[] = getTargetPresets(WORKCELL)

export function defaultTargetFields(cell: typeof WORKCELL): TargetFields {
  const placed = getWorkpieceRestPose(cell).placed
  return {
    x: round3(placed[0] - cell.robotBase[0]),
    y: round3(placed[1] - cell.robotBase[1]),
    z: round3(placed[2] - cell.robotBase[2]),
    yawDeg: round1(cell.target.yawDeg),
  }
}
