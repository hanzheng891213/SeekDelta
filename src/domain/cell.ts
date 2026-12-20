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
    /** 传送带末端固定容器：属于传送带的一部分，随传送带平移。 */
    container: ConveyorContainerDefinition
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

/** 传送带末端收集容器尺寸（m）。中心位于 endX + offsetX，贴台面放置。 */
export interface ConveyorContainerDefinition {
  offsetX: number
  length: number
  width: number
  height: number
  wall: number
}

/** 传送带末端容器几何常量；随传送带整体平移，贴在工作台面上（baseY = tableTopY）。 */
export const CONVEYOR_CONTAINER = {
  offsetX: 0.12,
  length: 0.24,
  width: 0.38,
  height: 0.3,
  wall: 0.016,
} as const satisfies ConveyorContainerDefinition

export interface ConveyorContainerLayout {
  center: Vec3
  size: Vec3
  inletX: number
  inletY: number
  topY: number
  baseY: number
  wall: number
}

/**
 * 容器世界几何；渲染、碰撞、支撑与收集判定共用。
 * 容器中心位于传送带末端外侧 `endX + offsetX`，与传送带同中心 Z，随传送带偏移一起移动；
 * `inletX`/`inletY` 是皮带把工件送进容器的入口位置，`topY` 为容器顶面（不参与支撑面）。
 */
export function getConveyorContainerLayout(cell: CellDefinition): ConveyorContainerLayout {
  const container = cell.conveyor.container
  const baseY = cell.tableTopY
  const centerX = cell.conveyor.endX + container.offsetX
  const centerZ = cell.conveyor.centerZ
  return {
    center: [centerX, baseY + container.height / 2, centerZ],
    size: [container.length, container.height, container.width],
    inletX: cell.conveyor.endX,
    inletY: cell.conveyor.beltTopY,
    topY: baseY + container.height,
    baseY,
    wall: container.wall,
  }
}

/** 工作台台面 X 向长度固定 2.80 m；“变宽”只沿 Z 向前后对称扩展。 */
export const WORKBENCH_LENGTH_X = 2.8

/** 全部长度单位 m，方位为世界 Y-up，基座位于工作台面左后侧。 */
export const WORKCELL: CellDefinition = {
  id: 'A-01',
  name: '抓取—放置作业单元',
  robotBase: [-0.58, 0.96, 0.08],
  robotPedestalHeight: 0.18,
  tableTopY: 0.78,
  workbench: {
    centerX: 0.25,
    topSize: [WORKBENCH_LENGTH_X, 0.06, 1.5],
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
    container: CONVEYOR_CONTAINER,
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

/**
 * 兼容默认场景的工件静止位置：料箱内底与默认目标（传送带带面）中心。
 * 目标允许放在台面后，实际规划以调用方传入的目标位姿为准，这里仅用于默认场景与旧入口。
 */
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
