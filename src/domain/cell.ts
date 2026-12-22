import { degToRad, type Quat, type Vec3 } from './math'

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
    /**
     * 传送带绕 Y 轴的水平朝向（度），只允许 0/90/180/270。
     * `startX`/`endX`/`centerZ` 仍是未旋转基准坐标系下的位移/长度，由 `getConveyorFrame` 换算世界坐标；
     * yaw=0 时与旧语义完全一致。
     */
    yawDeg: number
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
  /** OBB 局部尺寸 `[length, height, width]`；世界朝向由 `quaternion` 给出。 */
  size: Vec3
  /** 世界入料口 X（= `inlet[0]`）；yaw=0 时等于旧版 `endX`。 */
  inletX: number
  /** 世界入料口 Y（= `inlet[1]` = `beltTopY`）。 */
  inletY: number
  topY: number
  baseY: number
  wall: number
  /** 容器绕 Y 的世界朝向四元数；yaw=0 时为 `[0, 0, 0, 1]`。 */
  quaternion: Quat
  /** 皮带末端入料口的世界坐标 `[x, y, z]`。 */
  inlet: Vec3
}

/** 传送带允许的水平朝向（度）：仅 0/90/180/270。 */
export type ConveyorYawDeg = 0 | 90 | 180 | 270

/** 把任意角度吸附到最近 90° 并模 360；非法/非有限输入按 0 处理。 */
export function normalizeConveyorYawDeg(value: number): ConveyorYawDeg {
  if (!Number.isFinite(value)) return 0
  const quarter = Math.round(value / 90)
  const mod = ((quarter % 4) + 4) % 4
  return (mod * 90) as ConveyorYawDeg
}

export interface ConveyorBounds {
  minX: number
  maxX: number
  minZ: number
  maxZ: number
}

export interface ConveyorFrameContainer {
  /** 容器中心世界坐标；yaw=0 时为 `[endX + offsetX, baseY + height/2, centerZ]`。 */
  center: Vec3
  /** 容器 OBB 局部尺寸 `[length, height, width]`，配合 frame.quaternion 使用。 */
  size: Vec3
  topY: number
  baseY: number
  wall: number
  /** 皮带末端入料口世界坐标。 */
  inlet: Vec3
}

/**
 * 传送带世界坐标系（只读快照）：渲染、碰撞、支撑、输送与拖拽夹取共用。
 * 旋转中心 `pivot` 是皮带中心 `[(startX+endX)/2, 0, centerZ]`（已含 conveyorOffset 平移）；
 * `point(along, y, across)` 满足 `along=0` 为带起点、`along=length` 为带末端，
 * 即 `pivot + R_y(yawRad)·(along - length/2, across)`，`toLocal` 为其逆变换。
 */
export interface ConveyorFrame {
  yawDeg: ConveyorYawDeg
  yawRad: number
  /** 绕世界 Y 轴的四元数 `[0, sin(yaw/2), 0, cos(yaw/2)]`。 */
  quaternion: Quat
  /** 皮带中心（旋转中心）`[(startX+endX)/2, 0, centerZ]`。 */
  pivot: Vec3
  /** 带长 `endX - startX`。 */
  length: number
  width: number
  beltTopY: number
  /** 沿带 +X（起点→末端）的世界单位方向 `[cosθ, -sinθ]`（Three.js Y 旋转）。 */
  direction: [number, number]
  /** 带面中心线起点/末端世界坐标（y = beltTopY）。 */
  startCenter: Vec3
  endCenter: Vec3
  /** 带面水平轴对齐包围盒（不含容器）；对 90° 倍数 yaw 与旋转后矩形精确一致。 */
  beltBounds: ConveyorBounds
  /** 带体 + 末端容器的水平轴对齐包围盒（拖拽夹取 / 旋转后适配用）。 */
  footprintBounds: ConveyorBounds
  container: ConveyorFrameContainer
  /** belt-local → 世界；`along` 从带起点 0 到 `length`，`across` 相对带中心线（+Z 侧为正）。 */
  point(along: number, y: number, across: number): Vec3
  /** 世界 XZ → belt-local（`point` 逆变换）；返回 `along` 与 `across`。 */
  toLocal(x: number, z: number): { along: number; across: number }
}

/**
 * 传送带世界几何。约定：
 * - `startX/endX/centerZ` 是未旋转基准系下的带体范围与中心线；绕皮带中心 pivot 旋转 `yawDeg` 后得到世界坐标；
 * - `container`/`beltBounds`/`footprintBounds` 均为世界坐标，yaw=0 时与旧版数值一致；
 * - 容器位于带末端外侧 `endX + offsetX`（随朝向旋转），中心高 `baseY + height/2`。
 */
export function getConveyorFrame(cell: CellDefinition): ConveyorFrame {
  const conveyor = cell.conveyor
  const yawDeg = normalizeConveyorYawDeg(conveyor.yawDeg ?? 0)
  const yawRad = degToRad(yawDeg)
  const startX = conveyor.startX
  const endX = conveyor.endX
  const centerZ = conveyor.centerZ
  const length = endX - startX
  const width = conveyor.width
  const beltTopY = conveyor.beltTopY
  const pivot: Vec3 = [(startX + endX) / 2, 0, centerZ]
  const quaternion: Quat =
    yawDeg === 0
      ? [0, 0, 0, 1]
      : yawDeg === 180
        ? [0, 1, 0, 0]
        : [0, Math.sin(yawRad / 2), 0, Math.cos(yawRad / 2)]
  // 沿带 +X（起点→末端）的世界方向；逐朝向写死避免 -0。
  const direction: [number, number] =
    yawDeg === 0 ? [1, 0] : yawDeg === 90 ? [0, -1] : yawDeg === 180 ? [-1, 0] : [0, 1]
  const containerDef = conveyor.container
  const baseY = cell.tableTopY

  // belt-local (along 从起点 0 到 length，across 相对带中心线 +Z 侧为正) ↔ 世界 XZ。
  // 等价于绕 pivot 的 Three.js Y 旋转：局部偏移 (along - length/2, across) → (x cos + z sin, -x sin + z cos)。
  // 四向逐一定义：yaw=0 的坐标与旧版逐位一致，90/270 的轴向分量精确为 ±1/0（无 1e-17 残差）。
  const pivotX = pivot[0]
  let point: (along: number, y: number, across: number) => Vec3
  let toLocal: (x: number, z: number) => { along: number; across: number }
  if (yawDeg === 0) {
    point = (along, y, across) => [startX + along, y, centerZ + across]
    toLocal = (x, z) => ({ along: x - startX, across: z - centerZ })
  } else if (yawDeg === 90) {
    const startZ = centerZ + length / 2
    point = (along, y, across) => [pivotX + across, y, startZ - along]
    toLocal = (x, z) => ({ along: startZ - z, across: x - pivotX })
  } else if (yawDeg === 180) {
    // 180° 时跨带 +Z 侧指向世界 -Z（局部 +Z 方向 = (sinθ, cosθ) = (0, -1)）。
    point = (along, y, across) => [startX + (length - along), y, centerZ - across]
    toLocal = (x, z) => ({ along: length - (x - startX), across: centerZ - z })
  } else {
    const startZ = centerZ - length / 2
    point = (along, y, across) => [pivotX - across, y, startZ + along]
    toLocal = (x, z) => ({ along: z - startZ, across: pivotX - x })
  }
  const horizontalBounds = (points: ReadonlyArray<readonly [number, number]>): ConveyorBounds => {
    let minX = Infinity
    let maxX = -Infinity
    let minZ = Infinity
    let maxZ = -Infinity
    for (const [x, z] of points) {
      minX = Math.min(minX, x)
      maxX = Math.max(maxX, x)
      minZ = Math.min(minZ, z)
      maxZ = Math.max(maxZ, z)
    }
    return { minX, maxX, minZ, maxZ }
  }
  const beltCorners: Array<[number, number]> = []
  for (const along of [0, length]) {
    for (const across of [-width / 2, width / 2]) {
      const p = point(along, 0, across)
      beltCorners.push([p[0], p[2]])
    }
  }
  const beltBounds = horizontalBounds(beltCorners)
  const containerStart = length + containerDef.offsetX - containerDef.length / 2
  const containerEnd = length + containerDef.offsetX + containerDef.length / 2
  const footprintCorners: Array<[number, number]> = [...beltCorners]
  for (const along of [containerStart, containerEnd]) {
    for (const across of [-containerDef.width / 2, containerDef.width / 2]) {
      const p = point(along, 0, across)
      footprintCorners.push([p[0], p[2]])
    }
  }
  const footprintBounds = horizontalBounds(footprintCorners)
  const containerCenter = point(
    length + containerDef.offsetX,
    baseY + containerDef.height / 2,
    0,
  )
  const inlet = point(length, beltTopY, 0)
  const container: ConveyorFrameContainer = {
    center: containerCenter,
    size: [containerDef.length, containerDef.height, containerDef.width],
    topY: baseY + containerDef.height,
    baseY,
    wall: containerDef.wall,
    inlet,
  }
  return {
    yawDeg,
    yawRad,
    quaternion,
    pivot,
    length,
    width,
    beltTopY,
    direction,
    startCenter: point(0, beltTopY, 0),
    endCenter: point(length, beltTopY, 0),
    beltBounds,
    footprintBounds,
    container,
    point,
    toLocal,
  }
}

export interface ConveyorPivotRange extends ConveyorBounds {
  /** 相对当前 cell 未旋转 pivot 的 X 偏移范围（可直接用于 conveyorOffset 夹取）。 */
  minOffsetX: number
  maxOffsetX: number
  minOffsetZ: number
  maxOffsetZ: number
  /** 给定 overhang 内是否能完整放下带体+容器；false 时范围退化为台面中心单点（min===max）。 */
  feasible: boolean
}

/**
 * 令带体 + 末端容器的水平包围盒落在当前台面内（允许四边各外探 `overhang` 米）的 pivot 世界坐标范围。
 * 返回的 `minX/maxX/minZ/maxZ` 是 `frame.pivot` 的允许范围；`minOffsetX…` 是相对当前 cell pivot 的偏移范围。
 * 若给定朝向在台面上放不下（例如默认 1.5 m 深台面、overhang=0 时 yaw=90/270 的沿带总长 1.56 m > 1.50 m；
 * 默认 overhang=0.04 时恰好可容纳，Z 范围窄至 2 cm），范围退化为台面中心单点（min===max，`feasible=false`），
 * 保证调用方 `clamp(value, min, max)` 始终安全可用。
 */
export function getConveyorPivotRange(
  cell: CellDefinition,
  yawDeg: number,
  overhang = 0.04,
): ConveyorPivotRange {
  const allowedOverhang = Number.isFinite(overhang) ? Math.max(0, overhang) : 0
  const yaw = normalizeConveyorYawDeg(yawDeg)
  const frame = getConveyorFrame({
    ...cell,
    conveyor: { ...cell.conveyor, yawDeg: yaw },
  })
  const pivotX = frame.pivot[0]
  const pivotZ = frame.pivot[2]
  const left = cell.workbench.centerX - cell.workbench.topSize[0] / 2 - allowedOverhang
  const right = cell.workbench.centerX + cell.workbench.topSize[0] / 2 + allowedOverhang
  const back = -cell.workbench.topSize[2] / 2 - allowedOverhang
  const front = cell.workbench.topSize[2] / 2 + allowedOverhang
  let minX = left - (frame.footprintBounds.minX - pivotX)
  let maxX = right - (frame.footprintBounds.maxX - pivotX)
  let minZ = back - (frame.footprintBounds.minZ - pivotZ)
  let maxZ = front - (frame.footprintBounds.maxZ - pivotZ)
  const feasible = minX <= maxX + 1e-9 && minZ <= maxZ + 1e-9
  if (minX > maxX) {
    const center = (minX + maxX) / 2
    minX = center
    maxX = center
  }
  if (minZ > maxZ) {
    const center = (minZ + maxZ) / 2
    minZ = center
    maxZ = center
  }
  return {
    minX,
    maxX,
    minZ,
    maxZ,
    minOffsetX: minX - pivotX,
    maxOffsetX: maxX - pivotX,
    minOffsetZ: minZ - pivotZ,
    maxOffsetZ: maxZ - pivotZ,
    feasible,
  }
}

/**
 * 容器世界布局；渲染、碰撞、支撑与收集判定共用。
 * 容器中心位于传送带末端外侧（随 yaw 旋转），随传送带偏移一起移动；
 * `inletX`/`inletY`/`inlet` 是皮带把工件送进容器的入口位置，`topY` 为容器顶面（不参与支撑面）。
 * `center`/`inlet` 为世界坐标；`size` 为 OBB 局部尺寸，用 `quaternion` 旋转。yaw=0 时数值与旧版一致。
 */
export function getConveyorContainerLayout(cell: CellDefinition): ConveyorContainerLayout {
  const frame = getConveyorFrame(cell)
  const container = frame.container
  return {
    center: [...container.center] as Vec3,
    size: [...container.size] as Vec3,
    inletX: container.inlet[0],
    inletY: container.inlet[1],
    topY: container.topY,
    baseY: container.baseY,
    wall: container.wall,
    quaternion: [...frame.quaternion] as Quat,
    inlet: [...container.inlet] as Vec3,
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
    yawDeg: 0,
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
