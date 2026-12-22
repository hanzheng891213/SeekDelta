import { describe, expect, it } from 'vitest'
import {
  CONVEYOR_CONTAINER,
  SCENE_OBJECTS,
  WORKBENCH_LENGTH_X,
  WORKCELL,
  getConveyorContainerLayout,
  getConveyorFrame,
  getConveyorPivotRange,
  normalizeConveyorYawDeg,
  getTaskPoints,
  getWorkpieceRestPose,
  type ConveyorYawDeg,
} from '../src/domain/cell'
import {
  getCellForWidth,
  getWorkbenchBackEdge,
  getWorkbenchFrontEdge,
  getWorkbenchLeftEdge,
  getWorkbenchRightEdge,
  yawQuaternion,
} from '../src/domain/assets'
import type { Vec3 } from '../src/domain/math'

describe('作业单元 A-01 场景定义', () => {
  it('声明全部 9 类场景对象，ID、编号和显示名唯一', () => {
    expect(SCENE_OBJECTS.map((object) => object.id)).toEqual([
      'robot',
      'gripper',
      'workbench',
      'bin',
      'conveyor',
      'workpiece',
      'obstacle',
      'target',
      'workArea',
    ])
    expect(new Set(SCENE_OBJECTS.map((object) => object.code)).size).toBe(9)
    expect(new Set(SCENE_OBJECTS.map((object) => object.label)).size).toBe(9)
    expect(SCENE_OBJECTS.every((object) => object.visibleByDefault)).toBe(true)
    expect(SCENE_OBJECTS.filter((object) => object.category === 'robot')).toHaveLength(2)
  })

  it('工件静止位置与料箱底面、传送带顶面一致；任务点均在基座系', () => {
    const rest = getWorkpieceRestPose(WORKCELL)
    const size = WORKCELL.workpiece.size
    expect(rest.bin[0]).toBeCloseTo(WORKCELL.bin.position[0], 12)
    expect(rest.bin[1]).toBeCloseTo(WORKCELL.tableTopY + WORKCELL.bin.floor + size / 2, 12)
    expect(rest.bin[2]).toBeCloseTo(WORKCELL.bin.position[2], 12)
    expect(rest.placed[0]).toBeCloseTo(WORKCELL.target.position[0], 12)
    expect(rest.placed[1]).toBeCloseTo(WORKCELL.conveyor.beltTopY + size / 2, 12)
    expect(rest.placed[2]).toBeCloseTo(WORKCELL.target.position[2], 12)

    const points = getTaskPoints(WORKCELL)
    for (const [name, world] of [['pick', rest.bin], ['place', rest.placed]] as const) {
      const local = points[name]
      for (let axis = 0; axis < 3; axis += 1) {
        expect(local[axis]).toBeCloseTo(world[axis] - WORKCELL.robotBase[axis], 12)
      }
      expect(points[name === 'pick' ? 'pickApproach' : 'placeApproach'][1]).toBeGreaterThan(local[1])
    }
    expect(WORKCELL.robotBase[1]).toBeCloseTo(WORKCELL.tableTopY + WORKCELL.robotPedestalHeight, 12)
    expect(WORKCELL.workArea.minX).toBeLessThan(WORKCELL.workbench.centerX - WORKCELL.workbench.topSize[0] / 2)
    expect(WORKCELL.workArea.maxX).toBeGreaterThan(WORKCELL.workbench.centerX + WORKCELL.workbench.topSize[0] / 2)
  })

  it('工作台 X 长度固定 2.80 m、以 Z=0 对称默认宽 1.50 m；基座、传送带、料箱与容器都在台面上', () => {
    expect(WORKBENCH_LENGTH_X).toBe(2.8)
    expect(WORKCELL.workbench.topSize[0]).toBe(2.8)
    expect(WORKCELL.workbench.topSize[2]).toBe(1.5)
    expect(WORKCELL.workbench.centerX).toBeCloseTo(0.25, 12)
    expect(getWorkbenchLeftEdge(WORKCELL)).toBeCloseTo(-1.15, 12)
    expect(getWorkbenchRightEdge(WORKCELL)).toBeCloseTo(1.65, 12)
    expect(getWorkbenchBackEdge(WORKCELL)).toBeCloseTo(-0.75, 12)
    expect(getWorkbenchFrontEdge(WORKCELL)).toBeCloseTo(0.75, 12)
    // 传送带与容器、料箱、固定障碍物均处于默认台面 XZ 范围内。
    expect(WORKCELL.conveyor.startX).toBeGreaterThan(getWorkbenchLeftEdge(WORKCELL))
    expect(WORKCELL.conveyor.endX).toBeLessThan(getWorkbenchRightEdge(WORKCELL))
    expect(WORKCELL.conveyor.centerZ - WORKCELL.conveyor.width / 2).toBeGreaterThan(getWorkbenchBackEdge(WORKCELL))
    expect(WORKCELL.conveyor.centerZ + WORKCELL.conveyor.width / 2).toBeLessThan(getWorkbenchFrontEdge(WORKCELL))
    expect(WORKCELL.bin.position[0] - WORKCELL.bin.outer[0] / 2).toBeGreaterThan(getWorkbenchLeftEdge(WORKCELL))
    expect(WORKCELL.bin.position[0] + WORKCELL.bin.outer[0] / 2).toBeLessThan(getWorkbenchRightEdge(WORKCELL))
    expect(WORKCELL.bin.position[2] - WORKCELL.bin.outer[2] / 2).toBeGreaterThan(getWorkbenchBackEdge(WORKCELL))
    expect(WORKCELL.bin.position[2] + WORKCELL.bin.outer[2] / 2).toBeLessThan(getWorkbenchFrontEdge(WORKCELL))
    const container = getConveyorContainerLayout(WORKCELL)
    // 容器入口与传送带末端重合：容器左端 = endX（浮点误差内）。
    expect(container.center[0] - container.size[0] / 2).toBeCloseTo(WORKCELL.conveyor.endX, 12)
    expect(container.center[0] + container.size[0] / 2).toBeLessThan(getWorkbenchRightEdge(WORKCELL))
    expect(container.center[2] - container.size[2] / 2).toBeGreaterThan(getWorkbenchBackEdge(WORKCELL))
    expect(container.center[2] + container.size[2] / 2).toBeLessThan(getWorkbenchFrontEdge(WORKCELL))
  })

  it('末端容器贴台面固定于传送带末端外侧，随传送带偏移整体平移', () => {
    expect(CONVEYOR_CONTAINER).toEqual({ offsetX: 0.12, length: 0.24, width: 0.38, height: 0.3, wall: 0.016 })
    const layout = getConveyorContainerLayout(WORKCELL)
    expect(layout.size).toEqual([0.24, 0.3, 0.38])
    expect(layout.wall).toBe(0.016)
    expect(layout.baseY).toBeCloseTo(WORKCELL.tableTopY, 12)
    expect(layout.topY).toBeCloseTo(WORKCELL.tableTopY + 0.3, 12)
    expect(layout.inletX).toBeCloseTo(WORKCELL.conveyor.endX, 12)
    expect(layout.inletY).toBeCloseTo(WORKCELL.conveyor.beltTopY, 12)
    expect(layout.center[0]).toBeCloseTo(WORKCELL.conveyor.endX + 0.12, 12)
    expect(layout.center[1]).toBeCloseTo(WORKCELL.tableTopY + 0.15, 12)
    expect(layout.center[2]).toBeCloseTo(WORKCELL.conveyor.centerZ, 12)

    // 移动传送带后：容器随 endX / centerZ 一起平移，尺寸与贴台面高度不变。
    const moved = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [-0.08, -0.12] })
    const movedLayout = getConveyorContainerLayout(moved)
    expect(movedLayout.inletX).toBeCloseTo(WORKCELL.conveyor.endX - 0.08, 12)
    expect(movedLayout.center[0]).toBeCloseTo(layout.center[0] - 0.08, 12)
    expect(movedLayout.center[2]).toBeCloseTo(layout.center[2] - 0.12, 12)
    expect(movedLayout.center[1]).toBeCloseTo(layout.center[1], 12)
    expect(movedLayout.size).toEqual(layout.size)
    expect(movedLayout.baseY).toBeCloseTo(WORKCELL.tableTopY, 12)
    expect(movedLayout.topY).toBeCloseTo(WORKCELL.tableTopY + 0.3, 12)
    // 容器与移动后的传送带仍位于加宽台面内。
    expect(movedLayout.center[0] + movedLayout.size[0] / 2).toBeLessThan(getWorkbenchRightEdge(moved))
    expect(movedLayout.center[2] + movedLayout.size[2] / 2).toBeLessThan(getWorkbenchFrontEdge(moved))
    expect(movedLayout.center[2] - movedLayout.size[2] / 2).toBeGreaterThan(getWorkbenchBackEdge(moved))
  })

  it('加宽只改变 Z 向台面与作业区边界：X 边界、基座、传送带、料箱与默认静止位保持不变', () => {
    const wide = getCellForWidth(WORKCELL, 3.2)
    expect(wide.workbench.topSize[0]).toBe(WORKCELL.workbench.topSize[0])
    expect(wide.workbench.topSize[2]).toBe(3.2)
    expect(getWorkbenchLeftEdge(wide)).toBeCloseTo(getWorkbenchLeftEdge(WORKCELL), 12)
    expect(getWorkbenchRightEdge(wide)).toBeCloseTo(getWorkbenchRightEdge(WORKCELL), 12)
    expect(getWorkbenchBackEdge(wide)).toBeCloseTo(-1.6, 12)
    expect(getWorkbenchFrontEdge(wide)).toBeCloseTo(1.6, 12)
    expect(getWorkbenchBackEdge(wide) - getWorkbenchBackEdge(WORKCELL)).toBeCloseTo(-0.85, 12)
    expect(getWorkbenchFrontEdge(wide) - getWorkbenchFrontEdge(WORKCELL)).toBeCloseTo(0.85, 12)
    expect(wide.robotBase).toEqual(WORKCELL.robotBase)
    expect(wide.conveyor).toEqual(WORKCELL.conveyor)
    expect(wide.bin).toEqual(WORKCELL.bin)
    expect(wide.target).toEqual(WORKCELL.target)
    expect(getWorkpieceRestPose(wide)).toEqual(getWorkpieceRestPose(WORKCELL))
    expect(getConveyorContainerLayout(wide)).toEqual(getConveyorContainerLayout(WORKCELL))
    expect(wide.workArea.minX).toBe(WORKCELL.workArea.minX)
    expect(wide.workArea.maxX).toBe(WORKCELL.workArea.maxX)
    expect(wide.workArea.minZ).toBeCloseTo(-(3.2 / 2 + 0.27), 12)
    expect(wide.workArea.maxZ).toBeCloseTo(3.2 / 2 + 0.27, 12)
    expect(wide.workArea.minZ).toBeLessThan(WORKCELL.workArea.minZ)
    expect(wide.workArea.maxZ).toBeGreaterThan(WORKCELL.workArea.maxZ)
  })
})

const YAWS: ConveyorYawDeg[] = [0, 90, 180, 270]
/** 基准台面（零偏移）上指定朝向的派生 cell；需要“合法落位”时再叠加 conveyorOffset。 */
function yawCell(yawDeg: number, width = 1.5, conveyorOffset: readonly [number, number] = [0, 0]) {
  return getCellForWidth(WORKCELL, width, { conveyorYawDeg: yawDeg, conveyorOffset })
}

describe('传送带四向朝向模型（2.3）', () => {
  it('normalizeConveyorYawDeg 吸附最近 90° 并模 360；非有限输入按 0', () => {
    const cases: Array<[number, ConveyorYawDeg]> = [
      [0, 0],
      [44, 0],
      [-44, 0],
      [45, 90],
      [46, 90],
      [90, 90],
      [134, 90],
      [135, 180],
      [180, 180],
      [225, 270],
      [270, 270],
      [315, 0],
      [360, 0],
      [450, 90],
      [540, 180],
      [-90, 270],
      [-180, 180],
      [-270, 90],
      [720, 0],
      [Number.NaN, 0],
      [Number.POSITIVE_INFINITY, 0],
      [Number.NEGATIVE_INFINITY, 0],
    ]
    for (const [input, expected] of cases) {
      const result = normalizeConveyorYawDeg(input)
      expect(result, `normalize(${input})`).toBe(expected)
      expect(YAWS, `normalize(${input})`).toContain(result)
    }
  })

  it('WORKCELL 默认 yawDeg=0；yaw=0 的 frame 与旧版语义完全一致', () => {
    expect(WORKCELL.conveyor.yawDeg).toBe(0)
    const frame = getConveyorFrame(WORKCELL)
    expect(frame.yawDeg).toBe(0)
    expect(frame.yawRad).toBe(0)
    expect(frame.quaternion).toEqual([0, 0, 0, 1])
    expect(frame.pivot).toEqual([(WORKCELL.conveyor.startX + WORKCELL.conveyor.endX) / 2, 0, WORKCELL.conveyor.centerZ])
    expect(frame.length).toBeCloseTo(1.32, 12)
    expect(frame.width).toBe(0.34)
    expect(frame.beltTopY).toBe(0.86)
    expect(frame.direction).toEqual([1, 0])
    expect(frame.startCenter).toEqual([WORKCELL.conveyor.startX, WORKCELL.conveyor.beltTopY, WORKCELL.conveyor.centerZ])
    expect(frame.endCenter).toEqual([WORKCELL.conveyor.endX, WORKCELL.conveyor.beltTopY, WORKCELL.conveyor.centerZ])
    // 带面 AABB = 旧版 X∈[startX,endX]、Z∈[centerZ±width/2]；footprint 额外含末端容器。
    expect(frame.beltBounds.minX).toBeCloseTo(0.04, 12)
    expect(frame.beltBounds.maxX).toBeCloseTo(1.36, 12)
    expect(frame.beltBounds.minZ).toBeCloseTo(0.19, 12)
    expect(frame.beltBounds.maxZ).toBeCloseTo(0.53, 12)
    expect(frame.footprintBounds.minX).toBeCloseTo(0.04, 12)
    expect(frame.footprintBounds.maxX).toBeCloseTo(1.6, 12)
    expect(frame.footprintBounds.minZ).toBeCloseTo(0.17, 12)
    expect(frame.footprintBounds.maxZ).toBeCloseTo(0.55, 12)
    // 容器：沿带末端外侧 offsetX=0.12，跨向带中心；inlet 即旧版 endX/beltTopY/centerZ。
    expect(frame.container.center).toEqual([1.48, 0.93, 0.36])
    expect(frame.container.size).toEqual([0.24, 0.3, 0.38])
    expect(frame.container.inlet).toEqual([1.36, 0.86, 0.36])
    expect(frame.container.topY).toBeCloseTo(1.08, 12)
    expect(frame.container.baseY).toBeCloseTo(0.78, 12)
    expect(frame.container.wall).toBe(0.016)
    // 旧版容器布局字段全部保留，新增 quaternion/inlet。
    const layout = getConveyorContainerLayout(WORKCELL)
    expect(layout.center).toEqual([1.48, 0.93, 0.36])
    expect(layout.size).toEqual([0.24, 0.3, 0.38])
    expect(layout.inletX).toBeCloseTo(1.36, 12)
    expect(layout.inletY).toBeCloseTo(0.86, 12)
    expect(layout.topY).toBeCloseTo(1.08, 12)
    expect(layout.baseY).toBeCloseTo(0.78, 12)
    expect(layout.wall).toBe(0.016)
    expect(layout.quaternion).toEqual([0, 0, 0, 1])
    expect(layout.inlet).toEqual([1.36, 0.86, 0.36])
  })

  it('point(along,y,across) / toLocal(x,z) 互逆：along=0 为带起点、along=length 为带末端，across=+Z 侧', () => {
    for (const yaw of YAWS) {
      const frame = getConveyorFrame(yawCell(yaw))
      for (const [along, across] of [[0, 0], [0.5, 0], [0.5, 0.12], [1.32, 0], [0.2, -0.15], [1.1, 0.08]] as const) {
        const p = frame.point(along, 0.9, across)
        expect(p[1]).toBe(0.9)
        const local = frame.toLocal(p[0], p[2])
        expect(local.along, `yaw=${yaw} along`).toBeCloseTo(along, 12)
        expect(local.across, `yaw=${yaw} across`).toBeCloseTo(across, 12)
      }
      expect(frame.point(0, frame.beltTopY, 0)).toEqual(frame.startCenter)
      expect(frame.point(frame.length, frame.beltTopY, 0)).toEqual(frame.endCenter)
      const startLocal = frame.toLocal(frame.startCenter[0], frame.startCenter[2])
      expect(startLocal.along, `yaw=${yaw} start along`).toBeCloseTo(0, 12)
      expect(startLocal.across, `yaw=${yaw} start across`).toBeCloseTo(0, 12)
      // 沿带 +1 个单位即 direction。
      const a = frame.point(0.4, 0.86, 0.05)
      const b = frame.point(0.5, 0.86, 0.05)
      expect(b[0] - a[0]).toBeCloseTo(frame.direction[0] * 0.1, 12)
      expect(b[2] - a[2]).toBeCloseTo(frame.direction[1] * 0.1, 12)
      // across=+Z 侧的世界方向 = (sinθ, cosθ)：0°→+Z、90°→+X、180°→-Z、270°→-X。
      const center = frame.point(0.5, 0.86, 0)
      const plusAcross = frame.point(0.5, 0.86, 0.1)
      expect(plusAcross[0] - center[0], `yaw=${yaw} across→X`).toBeCloseTo(0.1 * Math.sin(frame.yawRad), 12)
      expect(plusAcross[2] - center[2], `yaw=${yaw} across→Z`).toBeCloseTo(0.1 * Math.cos(frame.yawRad), 12)
    }
  })

  it('yaw=90：带体沿 -Z，起点/末端、容器与 footprint 随朝向换算（yaw=0 的 X/Z 范围不再适用）', () => {
    const frame = getConveyorFrame(yawCell(90))
    expect(frame.yawDeg).toBe(90)
    expect(frame.yawRad).toBeCloseTo(Math.PI / 2, 12)
    expect(frame.quaternion).toEqual(yawQuaternion(Math.PI / 2))
    expect(frame.direction).toEqual([0, -1])
    expect(frame.pivot[0]).toBeCloseTo(0.7, 12)
    expect(frame.pivot[1]).toBe(0)
    expect(frame.pivot[2]).toBeCloseTo(0.36, 12)
    // 绕 pivot 旋转 90°：起点从 (0.04,0.36) → (0.70,1.02)，末端从 (1.36,0.36) → (0.70,-0.30)。
    expect(frame.startCenter[0]).toBeCloseTo(0.7, 12)
    expect(frame.startCenter[2]).toBeCloseTo(1.02, 12)
    expect(frame.endCenter[0]).toBeCloseTo(0.7, 12)
    expect(frame.endCenter[2]).toBeCloseTo(-0.3, 12)
    // 带面 AABB：X=centerZ±width/2，Z 从末端 -0.30 到起点 1.02。
    expect(frame.beltBounds.minX).toBeCloseTo(0.53, 12)
    expect(frame.beltBounds.maxX).toBeCloseTo(0.87, 12)
    expect(frame.beltBounds.minZ).toBeCloseTo(-0.3, 12)
    expect(frame.beltBounds.maxZ).toBeCloseTo(1.02, 12)
    // 容器位于带末端外侧：along=length+offsetX=1.44 → 世界 (0.70, -0.42)，跨向宽度沿 X。
    expect(frame.container.center[0]).toBeCloseTo(0.7, 12)
    expect(frame.container.center[1]).toBeCloseTo(0.93, 12)
    expect(frame.container.center[2]).toBeCloseTo(-0.42, 12)
    expect(frame.container.inlet[0]).toBeCloseTo(0.7, 12)
    expect(frame.container.inlet[2]).toBeCloseTo(-0.3, 12)
    expect(frame.container.size).toEqual([0.24, 0.3, 0.38])
    // footprint = 带体 + 容器（容器宽 0.38 > 带宽 0.34）：X∈[0.51,0.89]、Z∈[-0.54,1.02]。
    expect(frame.footprintBounds.minX).toBeCloseTo(0.51, 12)
    expect(frame.footprintBounds.maxX).toBeCloseTo(0.89, 12)
    expect(frame.footprintBounds.minZ).toBeCloseTo(-0.54, 12)
    expect(frame.footprintBounds.maxZ).toBeCloseTo(1.02, 12)
    // across=+Z 侧在 yaw=90 时指向世界 +X。
    const p = frame.point(0.5, 0.86, 0.1)
    expect(p[0]).toBeCloseTo(0.8, 12)
    expect(p[2]).toBeCloseTo(0.52, 12)
    const layout = getConveyorContainerLayout(yawCell(90))
    expect(layout.center).toEqual(frame.container.center)
    expect(layout.quaternion).toEqual(frame.quaternion)
    expect(layout.inlet).toEqual(frame.container.inlet)
    expect(layout.inletX).toBeCloseTo(0.7, 12)
    expect(layout.inletY).toBeCloseTo(0.86, 12)
  })

  it('yaw=180：带体反向（起点在世界 X=endX）；容器转到带末端外侧 X=endX-0.24 一侧', () => {
    const frame = getConveyorFrame(yawCell(180))
    expect(frame.quaternion).toEqual([0, 1, 0, 0])
    expect(frame.direction).toEqual([-1, 0])
    expect(frame.startCenter[0]).toBeCloseTo(1.36, 12)
    expect(frame.endCenter[0]).toBeCloseTo(0.04, 12)
    expect(frame.beltBounds.minX).toBeCloseTo(0.04, 12)
    expect(frame.beltBounds.maxX).toBeCloseTo(1.36, 12)
    expect(frame.beltBounds.minZ).toBeCloseTo(0.19, 12)
    expect(frame.beltBounds.maxZ).toBeCloseTo(0.53, 12)
    expect(frame.container.center[0]).toBeCloseTo(-0.08, 12)
    expect(frame.container.center[2]).toBeCloseTo(0.36, 12)
    expect(frame.container.inlet[0]).toBeCloseTo(0.04, 12)
    // footprint X 从容器左缘 -0.20 到带起点 1.36。
    expect(frame.footprintBounds.minX).toBeCloseTo(-0.2, 12)
    expect(frame.footprintBounds.maxX).toBeCloseTo(1.36, 12)
    expect(frame.footprintBounds.minZ).toBeCloseTo(0.17, 12)
    expect(frame.footprintBounds.maxZ).toBeCloseTo(0.55, 12)
    // 180° 时跨带 +Z 侧指向世界 -Z：across=+0.05 → z=centerZ-0.05。
    const acrossPoint = frame.point(0.5, 0.86, 0.05)
    expect(acrossPoint[0]).toBeCloseTo(0.86, 12)
    expect(acrossPoint[2]).toBeCloseTo(0.31, 12)
    expect(frame.toLocal(acrossPoint[0], acrossPoint[2]).across).toBeCloseTo(0.05, 12)
    const layout = getConveyorContainerLayout(yawCell(180))
    expect(layout.inletX).toBeCloseTo(0.04, 12)
    expect(layout.inlet).toEqual(frame.container.inlet)
    expect(layout.quaternion).toEqual([0, 1, 0, 0])
  })

  it('yaw=270：带体沿 +Z，容器在 +Z 末端外侧', () => {
    const frame = getConveyorFrame(yawCell(270))
    // 与 three.js `rotation.y = yawRad`（setFromAxisAngle(+Y, yawRad)）同一四元数。
    expect(frame.quaternion).toEqual(yawQuaternion((3 * Math.PI) / 2))
    expect(frame.direction).toEqual([0, 1])
    expect(frame.startCenter[2]).toBeCloseTo(-0.3, 12)
    expect(frame.endCenter[2]).toBeCloseTo(1.02, 12)
    expect(frame.beltBounds.minX).toBeCloseTo(0.53, 12)
    expect(frame.beltBounds.maxX).toBeCloseTo(0.87, 12)
    expect(frame.beltBounds.minZ).toBeCloseTo(-0.3, 12)
    expect(frame.beltBounds.maxZ).toBeCloseTo(1.02, 12)
    expect(frame.container.center[0]).toBeCloseTo(0.7, 12)
    expect(frame.container.center[2]).toBeCloseTo(1.14, 12)
    expect(frame.container.inlet[2]).toBeCloseTo(1.02, 12)
    expect(frame.footprintBounds.minZ).toBeCloseTo(-0.3, 12)
    expect(frame.footprintBounds.maxZ).toBeCloseTo(1.26, 12)
  })

  it('容器始终位于带末端沿 direction 偏移 offsetX 处、入料口与带末端重合，且沿带局部偏移不随 yaw 改变', () => {
    for (const yaw of YAWS) {
      const cell = yawCell(yaw, 1.5, [0.08, -0.06])
      const frame = getConveyorFrame(cell)
      const { offsetX } = cell.conveyor.container
      expect(frame.container.inlet).toEqual(frame.endCenter)
      expect(frame.container.center[0]).toBeCloseTo(frame.endCenter[0] + frame.direction[0] * offsetX, 12)
      expect(frame.container.center[2]).toBeCloseTo(frame.endCenter[2] + frame.direction[1] * offsetX, 12)
      expect(frame.container.center[1]).toBeCloseTo(cell.tableTopY + cell.conveyor.container.height / 2, 12)
      // pivot 随 conveyorOffset 平移（平移方向不随 yaw 旋转）。
      expect(frame.pivot[0]).toBeCloseTo(0.7 + 0.08, 12)
      expect(frame.pivot[2]).toBeCloseTo(0.36 - 0.06, 12)
      // 带面 AABB / 容器尺寸独立于 yaw：仅位置与朝向改变。
      const widthExtent = yaw % 180 === 0 ? frame.length : frame.width
      const depthExtent = yaw % 180 === 0 ? frame.width : frame.length
      expect(frame.beltBounds.maxX - frame.beltBounds.minX).toBeCloseTo(widthExtent, 12)
      expect(frame.beltBounds.maxZ - frame.beltBounds.minZ).toBeCloseTo(depthExtent, 12)
    }
  })

  it('四向旋转的随带局部坐标保持：旧 frame.toLocal → 新 frame.point 得到同一 along/across 的新世界位置', () => {
    // 旧朝向 yaw=0，带面上一个带横向偏移的工件中心（along=0.5, across=+0.08）。
    const oldFrame = getConveyorFrame(WORKCELL)
    const riding: Vec3 = oldFrame.point(0.5, oldFrame.beltTopY + 0.026, 0.08)
    const local = oldFrame.toLocal(riding[0], riding[2])
    expect(local.along).toBeCloseTo(0.5, 12)
    expect(local.across).toBeCloseTo(0.08, 12)
    for (const yaw of YAWS) {
      // 每个朝向取合法落位偏移，验证“保持同一带局部位置”与朝向/落位无关。
      const offset: [number, number] = yaw === 90 ? [0, -0.24] : yaw === 270 ? [0, -0.48] : [0, 0]
      const nextFrame = getConveyorFrame(yawCell(yaw, 1.5, offset))
      const next = nextFrame.point(local.along, riding[1], local.across)
      expect(next[1], `yaw=${yaw} height`).toBe(riding[1])
      const nextLocal = nextFrame.toLocal(next[0], next[2])
      expect(nextLocal.along, `yaw=${yaw} along`).toBeCloseTo(local.along, 12)
      expect(nextLocal.across, `yaw=${yaw} across`).toBeCloseTo(local.across, 12)
      // 与通式 pivot + R_y(yaw)·(along - length/2, across) 一致（Three.js Y 旋转：x'=x cos+z sin，z'=-x sin+z cos）。
      const lx = local.along - nextFrame.length / 2
      const lz = local.across
      const theta = nextFrame.yawRad
      expect(next[0], `yaw=${yaw} world X`).toBeCloseTo(
        nextFrame.pivot[0] + lx * Math.cos(theta) + lz * Math.sin(theta),
        12,
      )
      expect(next[2], `yaw=${yaw} world Z`).toBeCloseTo(
        nextFrame.pivot[2] - lx * Math.sin(theta) + lz * Math.cos(theta),
        12,
      )
      // 新位置仍在旋转后的带面 AABB 内。
      expect(next[0]).toBeGreaterThanOrEqual(nextFrame.beltBounds.minX - 1e-12)
      expect(next[0]).toBeLessThanOrEqual(nextFrame.beltBounds.maxX + 1e-12)
      expect(next[2]).toBeGreaterThanOrEqual(nextFrame.beltBounds.minZ - 1e-12)
      expect(next[2]).toBeLessThanOrEqual(nextFrame.beltBounds.maxZ + 1e-12)
    }
  })

  it('getConveyorPivotRange：默认 1.5 m 台面四向均有解，边界恰好让 footprint 外探 ≤ overhang', () => {
    const left = getWorkbenchLeftEdge(WORKCELL)
    const right = getWorkbenchRightEdge(WORKCELL)
    const back = getWorkbenchBackEdge(WORKCELL)
    const front = getWorkbenchFrontEdge(WORKCELL)
    const expected: Record<ConveyorYawDeg, { minX: number; maxX: number; minZ: number; maxZ: number }> = {
      0: { minX: -0.53, maxX: 0.79, minZ: -0.6, maxZ: 0.6 },
      90: { minX: -1.0, maxX: 1.5, minZ: 0.11, maxZ: 0.13 },
      180: { minX: -0.29, maxX: 1.03, minZ: -0.6, maxZ: 0.6 },
      270: { minX: -1.0, maxX: 1.5, minZ: -0.13, maxZ: -0.11 },
    }
    for (const yaw of YAWS) {
      const range = getConveyorPivotRange(WORKCELL, yaw)
      expect(range.feasible, `yaw=${yaw}`).toBe(true)
      expect(range.minX, `yaw=${yaw} minX`).toBeCloseTo(expected[yaw].minX, 12)
      expect(range.maxX, `yaw=${yaw} maxX`).toBeCloseTo(expected[yaw].maxX, 12)
      expect(range.minZ, `yaw=${yaw} minZ`).toBeCloseTo(expected[yaw].minZ, 12)
      expect(range.maxZ, `yaw=${yaw} maxZ`).toBeCloseTo(expected[yaw].maxZ, 12)
      expect(range.minX).toBeLessThanOrEqual(range.maxX)
      expect(range.minZ).toBeLessThanOrEqual(range.maxZ)
      // 基准 pivot (0.70, 0.36) 下的 offset 范围（可直接给 conveyorOffset 夹取）。
      expect(range.minOffsetX).toBeCloseTo(range.minX - 0.7, 12)
      expect(range.maxOffsetX).toBeCloseTo(range.maxX - 0.7, 12)
      expect(range.minOffsetZ).toBeCloseTo(range.minZ - 0.36, 12)
      expect(range.maxOffsetZ).toBeCloseTo(range.maxZ - 0.36, 12)
      // 取范围下界 / 上界落位后：footprint 恰好贴到台面 ± overhang。
      const atMin = getConveyorFrame(yawCell(yaw, 1.5, [range.minOffsetX, range.minOffsetZ]))
      const atMax = getConveyorFrame(yawCell(yaw, 1.5, [range.maxOffsetX, range.maxOffsetZ]))
      expect(atMin.footprintBounds.minX, `yaw=${yaw} min edge X`).toBeCloseTo(left - 0.04, 10)
      expect(atMin.footprintBounds.minZ, `yaw=${yaw} min edge Z`).toBeCloseTo(back - 0.04, 10)
      expect(atMax.footprintBounds.maxX, `yaw=${yaw} max edge X`).toBeCloseTo(right + 0.04, 10)
      expect(atMax.footprintBounds.maxZ, `yaw=${yaw} max edge Z`).toBeCloseTo(front + 0.04, 10)
    }
    // 90/270 需要把整条带沿 Z 居中（pivot Z≈±0.12）才能容纳 1.56 m 的沿带总长。
    expect(getConveyorPivotRange(WORKCELL, 90).minOffsetZ).toBeCloseTo(-0.25, 12)
    expect(getConveyorPivotRange(WORKCELL, 90).maxOffsetZ).toBeCloseTo(-0.23, 12)
    expect(getConveyorPivotRange(WORKCELL, 270).minOffsetZ).toBeCloseTo(-0.49, 12)
    expect(getConveyorPivotRange(WORKCELL, 270).maxOffsetZ).toBeCloseTo(-0.47, 12)
  })

  it('getConveyorPivotRange：加宽台面扩大范围；overhang 可调；无解时退化为台面中心单点；不修改入参', () => {
    const base = structuredClone(WORKCELL)
    // 加宽到 2.4 m：yaw=90 的 Z 范围从 [0.11,0.13] 扩大到 [-0.34,0.58]。
    const wideRange = getConveyorPivotRange(yawCell(0, 2.4), 90)
    expect(wideRange.feasible).toBe(true)
    expect(wideRange.minZ).toBeCloseTo(-0.34, 12)
    expect(wideRange.maxZ).toBeCloseTo(0.58, 12)
    expect(wideRange.minX).toBeCloseTo(-1.0, 12)
    expect(wideRange.maxX).toBeCloseTo(1.5, 12)
    // overhang 越大范围越宽。
    const loose = getConveyorPivotRange(WORKCELL, 90, 0.1)
    expect(loose.minZ).toBeCloseTo(0.05, 12)
    expect(loose.maxZ).toBeCloseTo(0.19, 12)
    // overhang=0 时 1.56 m > 1.50 m，Z 无解：退化为台面中心 z=0.12 单点，X 仍有解。
    const strict = getConveyorPivotRange(WORKCELL, 90, 0)
    expect(strict.feasible).toBe(false)
    expect(strict.minZ).toBeCloseTo(0.12, 12)
    expect(strict.maxZ).toBeCloseTo(0.12, 12)
    expect(strict.minX).toBeCloseTo(-0.96, 12)
    expect(strict.maxX).toBeCloseTo(1.46, 12)
    // 已平移的 cell：世界 pivot 范围不变，offset 字段相对当前 pivot 平移。
    const shifted = getCellForWidth(WORKCELL, 1.5, { conveyorOffset: [0.1, 0.2] })
    const shiftedRange = getConveyorPivotRange(shifted, 0)
    expect(shiftedRange.minX).toBeCloseTo(-0.53, 12)
    expect(shiftedRange.maxX).toBeCloseTo(0.79, 12)
    expect(shiftedRange.minOffsetX).toBeCloseTo(-1.33, 12)
    expect(shiftedRange.maxOffsetX).toBeCloseTo(-0.01, 12)
    expect(shiftedRange.minOffsetZ).toBeCloseTo(-1.16, 12)
    expect(shiftedRange.maxOffsetZ).toBeCloseTo(0.04, 12)
    // 不修改传入的 cell。
    expect(WORKCELL).toEqual(base)
    const probe = getCellForWidth(WORKCELL, 1.5, { conveyorOffset: [0.1, 0.2] })
    const probeBefore = structuredClone(probe)
    getConveyorPivotRange(probe, 270)
    expect(probe).toEqual(probeBefore)
  })
})
