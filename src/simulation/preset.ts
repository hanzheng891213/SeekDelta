import type { Vec3 } from '../domain/math'
import { radToDeg } from '../domain/math'
import { WORKCELL, getTaskPoints } from '../domain/cell'
import { AXIS_6R } from '../domain/robot'
import { buildDefaultSequence } from './sequence'

/** 首版默认抓取—放置任务；构建时即完整求解所有 MoveL 样本。 */
export const PRESET_SEQUENCE = buildDefaultSequence(AXIS_6R, WORKCELL)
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

export const TARGET_PRESETS: TargetPreset[] = [
  {
    key: 'pick',
    label: '取件位',
    hint: '料箱内工件中心，工具垂直向下',
    values: {
      x: round3(TASK_POINTS.pick[0]),
      y: round3(TASK_POINTS.pick[1]),
      z: round3(TASK_POINTS.pick[2]),
      yawDeg: round1(PICK_YAW_DEG),
    },
  },
  {
    key: 'place',
    label: '放置位',
    hint: '传送带目标中心，工具垂直向下',
    values: {
      x: round3(TASK_POINTS.place[0]),
      y: round3(TASK_POINTS.place[1]),
      z: round3(TASK_POINTS.place[2]),
      yawDeg: round1(WORKCELL.target.yawDeg),
    },
  },
  {
    key: 'high',
    label: '越障高位',
    hint: '工作区中上部安全转运点',
    values: { x: 0.64, y: 0.34, z: 0, yawDeg: 0 },
  },
]

function round1(value: number): number {
  return Math.round(value * 10) / 10
}

function round3(value: number): number {
  return Math.round(value * 1000) / 1000
}

/** 3D 轨迹线显示的基座系→世界系 TCP 采样点（与离散样本一一对应）。 */
export const PRESET_TRAJECTORY_WORLD: Vec3[] = PRESET_SEQUENCE.samples.map((sample) => [
  WORKCELL.robotBase[0] + sample.tcp.position[0],
  WORKCELL.robotBase[1] + sample.tcp.position[1],
  WORKCELL.robotBase[2] + sample.tcp.position[2],
])
