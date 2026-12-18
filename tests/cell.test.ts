import { describe, expect, it } from 'vitest'
import {
  SCENE_OBJECTS,
  WORKCELL,
  getTaskPoints,
  getWorkpieceRestPose,
} from '../src/domain/cell'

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
})
