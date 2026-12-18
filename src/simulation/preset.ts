import {
  assetDefinition,
  type AssetInstance,
} from '../domain/assets'
import { WORKCELL, getTaskPoints, getWorkpieceRestPose } from '../domain/cell'
import { radToDeg, type Vec3 } from '../domain/math'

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

/** 输入范围：基座坐标系，平移 m、方位角 deg；Y 下限为台面安全高度附近。 */
export const TARGET_FIELDS: TargetFieldDefinition[] = [
  { key: 'x', label: 'X', unit: 'm', min: 0.15, max: 0.95, step: 0.005, decimals: 3 },
  { key: 'y', label: 'Y', unit: 'm', min: -0.17, max: 0.42, step: 0.005, decimals: 3 },
  { key: 'z', label: 'Z', unit: 'm', min: -0.55, max: 0.55, step: 0.005, decimals: 3 },
  { key: 'yawDeg', label: 'YAW', unit: '°', min: -180, max: 180, step: 1, decimals: 1 },
]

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
export function getTargetPresets(cell: typeof WORKCELL, active?: AssetInstance | null): TargetPreset[] {
  const base = cell.robotBase
  const activeDefinition = active ? assetDefinition(active.kind) : null
  const rest = getWorkpieceRestPose(cell)
  const pickWorld = active?.position ?? rest.bin
  const pickYaw = active ? yawDegFromQuaternion(active.quaternion) : PICK_YAW_DEG
  const placeWorld: Vec3 = [
    cell.target.position[0],
    cell.conveyor.beltTopY + (activeDefinition?.dims[1] ?? cell.workpiece.size) / 2,
    cell.target.position[2],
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
