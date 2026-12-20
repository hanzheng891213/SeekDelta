import { describe, expect, it } from 'vitest'
import {
  CONVEYOR_CONTAINER,
  SCENE_OBJECTS,
  WORKBENCH_LENGTH_X,
  WORKCELL,
  getConveyorContainerLayout,
  getTaskPoints,
  getWorkpieceRestPose,
} from '../src/domain/cell'
import {
  getCellForWidth,
  getWorkbenchBackEdge,
  getWorkbenchFrontEdge,
  getWorkbenchLeftEdge,
  getWorkbenchRightEdge,
} from '../src/domain/assets'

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
