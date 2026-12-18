import type { Vec3 } from './math'

export type SceneObjectId =
  | 'robot'
  | 'gripper'
  | 'workbench'
  | 'bin'
  | 'conveyor'
  | 'workpiece'
  | 'obstacle'
  | 'target'
  | 'workArea'

export interface SceneObjectMeta {
  id: SceneObjectId
  code: string
  label: string
  english: string
  category: 'robot' | 'workcell'
  /** 是否作为整体场景的常驻部件，隐藏后仍保留坐标与算法定义。 */
  visibleByDefault: boolean
}

export const SCENE_OBJECTS: SceneObjectMeta[] = [
  { id: 'robot', code: 'R-01', label: '六自由度机械臂', english: '6R ARTICULATED ARM', category: 'robot', visibleByDefault: true },
  { id: 'gripper', code: 'G-01', label: '机械夹爪', english: 'PARALLEL GRIPPER', category: 'robot', visibleByDefault: true },
  { id: 'workbench', code: 'W-01', label: '工作台', english: 'WORKBENCH', category: 'workcell', visibleByDefault: true },
  { id: 'bin', code: 'B-01', label: '物料箱', english: 'PART BIN', category: 'workcell', visibleByDefault: true },
  { id: 'conveyor', code: 'C-01', label: '传送带', english: 'OUTFEED CONVEYOR', category: 'workcell', visibleByDefault: true },
  { id: 'workpiece', code: 'P-01', label: '工件', english: 'WORKPIECE', category: 'workcell', visibleByDefault: true },
  { id: 'obstacle', code: 'O-01', label: '障碍物', english: 'FIXED OBSTACLE', category: 'workcell', visibleByDefault: true },
  { id: 'target', code: 'T-01', label: '目标点', english: 'PLACE TARGET', category: 'workcell', visibleByDefault: true },
  { id: 'workArea', code: 'A-01', label: '作业区域', english: 'SAFE WORK ENVELOPE', category: 'workcell', visibleByDefault: true },
]

export interface CellDefinition {
  id: string
  name: string
  robotBase: Vec3
  /** 机器人安装底座相对工作台面的抬高量（m）。 */
  robotPedestalHeight: number
  tableTopY: number
  workbench: {
    centerX: number
    topSize: Vec3
    thickness: number
    topY: number
  }
  bin: {
    position: Vec3
    outer: Vec3
    wall: number
    floor: number
  }
  workpiece: {
    size: number
  }
  conveyor: {
    startX: number
    endX: number
    centerZ: number
    width: number
    beltTopY: number
    height: number
  }
  obstacle: {
    position: Vec3
    size: Vec3
  }
  target: {
    position: Vec3
    yawDeg: number
  }
  workArea: {
    minX: number
    maxX: number
    minZ: number
    maxZ: number
  }
}

/** 全部长度单位 m，方位为世界 Y-up，基座位于工作台面左后侧。 */
export const WORKCELL: CellDefinition = {
  id: 'A-01',
  name: '抓取—放置作业单元',
  robotBase: [-0.58, 0.96, 0.08],
  robotPedestalHeight: 0.18,
  tableTopY: 0.78,
  workbench: {
    centerX: 0.25,
    topSize: [2.8, 0.06, 1.5],
    thickness: 0.065,
    topY: 0.78,
  },
  bin: {
    position: [-0.08, 0.78, -0.34],
    outer: [0.42, 0.084, 0.34],
    wall: 0.014,
    floor: 0.014,
  },
  workpiece: {
    size: 0.052,
  },
  conveyor: {
    startX: 0.04,
    endX: 1.36,
    centerZ: 0.36,
    width: 0.34,
    beltTopY: 0.86,
    height: 0.055,
  },
  obstacle: {
    position: [0.36, 0.78, 0.035],
    size: [0.2, 0.2, 0.17],
  },
  target: {
    position: [0.2, 0.86, 0.36],
    yawDeg: -19.8,
  },
  workArea: {
    minX: -1.42,
    maxX: 1.9,
    minZ: -1.02,
    maxZ: 1.02,
  },
}

export function getWorkpieceRestPose(cell: CellDefinition): { bin: Vec3; placed: Vec3 } {
  const bin = [
    cell.bin.position[0],
    cell.tableTopY + cell.bin.floor + cell.workpiece.size / 2,
    cell.bin.position[2],
  ] as Vec3
  const placed = [
    cell.target.position[0],
    cell.conveyor.beltTopY + cell.workpiece.size / 2,
    cell.target.position[2],
  ] as Vec3
  return { bin, placed }
}

/** 机械臂基座系内的取件与放置 TCP 位置（m）。 */
export function getTaskPoints(cell: CellDefinition): {
  pick: Vec3
  place: Vec3
  pickApproach: Vec3
  placeApproach: Vec3
} {
  const rest = getWorkpieceRestPose(cell)
  const toBase = (world: Vec3): Vec3 => [
    world[0] - cell.robotBase[0],
    world[1] - cell.robotBase[1],
    world[2] - cell.robotBase[2],
  ]
  const pick = toBase(rest.bin)
  const place = toBase(rest.placed)
  return {
    pick,
    place,
    pickApproach: [pick[0], pick[1] + 0.15, pick[2]],
    placeApproach: [place[0], place[1] + 0.14, place[2]],
  }
}
