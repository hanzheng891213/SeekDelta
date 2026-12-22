import { describe, expect, it } from 'vitest'
import { assetDefinition, createInitialWorkcellState, getCellForWidth } from '../src/domain/assets'
import { WORKCELL, getConveyorFrame, type CellDefinition } from '../src/domain/cell'
import type { Vec3 } from '../src/domain/math'
import { AXIS_3R, AXIS_6R, AXIS_6RW, AXIS_7R } from '../src/domain/robot'
import { getTargetFields, getTargetPresets, TARGET_FIELDS, TARGET_X_RANGE_MARGIN } from '../src/simulation/preset'

describe('动态目标范围与预设', () => {
  it('目标 X 不再按当前臂展收紧：覆盖台面并在两侧留冗余，四机型一致；Z 随台面加宽扩展', () => {
    const fields = getTargetFields(WORKCELL, AXIS_6R)
    const byKey = Object.fromEntries(fields.map((field) => [field.key, field]))
    const width = getCellForWidth(WORKCELL, 4)
    const wideFields = Object.fromEntries(getTargetFields(width, AXIS_6R).map((field) => [field.key, field]))
    const tableMinBase = WORKCELL.workbench.centerX - WORKCELL.workbench.topSize[0] / 2 - WORKCELL.robotBase[0]
    const tableMaxBase = WORKCELL.workbench.centerX + WORKCELL.workbench.topSize[0] / 2 - WORKCELL.robotBase[0]
    expect(byKey.x.min).toBeCloseTo(WORKCELL.workArea.minX - WORKCELL.robotBase[0] - TARGET_X_RANGE_MARGIN, 2)
    expect(byKey.x.max).toBeCloseTo(WORKCELL.workArea.maxX - WORKCELL.robotBase[0] + TARGET_X_RANGE_MARGIN, 2)
    expect(byKey.x.min).toBeLessThan(tableMinBase - 0.5)
    expect(byKey.x.max).toBeGreaterThan(tableMaxBase + 0.5)
    expect(byKey.x.max - byKey.x.min).toBeGreaterThan(4)
    for (const robot of [AXIS_3R, AXIS_6R, AXIS_6RW, AXIS_7R]) {
      const range = getTargetFields(WORKCELL, robot).find((field) => field.key === 'x')!
      expect(range.max, robot.id).toBeGreaterThanOrEqual(robot.reachRadius + 0.5)
      expect(range.min, robot.id).toBe(byKey.x.min)
      expect(range.max, robot.id).toBe(byKey.x.max)
    }
    expect(byKey.y.min).toBeLessThanOrEqual(-0.17)
    expect(byKey.z.min).toBeLessThan(-0.55)
    expect(byKey.z.max).toBeGreaterThan(0.55)
    expect(wideFields.z.min).toBeLessThan(byKey.z.min)
    expect(wideFields.z.max).toBeGreaterThan(byKey.z.max)
    expect(wideFields.x.min).toBe(byKey.x.min)
    expect(wideFields.x.max).toBe(byKey.x.max)
    expect(TARGET_FIELDS.map((field) => field.key)).toEqual(['x', 'y', 'z', 'yawDeg'])
  })

  it('放置位预设随移动后的传送带中心与带面高度更新', () => {
    const active = createInitialWorkcellState(WORKCELL).workpieces[0]
    const moved = getCellForWidth(WORKCELL, 3.2, { conveyorOffset: [-0.2, 0.4] })
    const preset = getTargetPresets(moved, active).find((item) => item.key === 'place')
    expect(preset).toBeDefined()
    if (!preset) return
    expect(moved.robotBase[0] + preset.values.x).toBeGreaterThan(moved.conveyor.startX)
    expect(moved.robotBase[0] + preset.values.x).toBeLessThan(moved.conveyor.endX)
    expect(moved.robotBase[2] + preset.values.z).toBeCloseTo(moved.conveyor.centerZ, 3)
    expect(moved.robotBase[1] + preset.values.y).toBeCloseTo(
      moved.conveyor.beltTopY + assetDefinition(active.kind).dims[1] / 2,
      2,
    )
  })

  it('取件位预设跟随活动工件当前位姿与偏航', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const active = state.workpieces[0]
    const preset = getTargetPresets(WORKCELL, active).find((item) => item.key === 'pick')
    expect(preset).toBeDefined()
    if (!preset) return
    expect(WORKCELL.robotBase[0] + preset.values.x).toBeCloseTo(active.position[0], 2)
    expect(WORKCELL.robotBase[1] + preset.values.y).toBeCloseTo(active.position[1], 2)
    expect(WORKCELL.robotBase[2] + preset.values.z).toBeCloseTo(active.position[2], 2)
  })

  it('放置位预设在四向朝向下始终落在带起点 +0.16 m 的带中心线上，世界坐标随 yaw 旋转', () => {
    const active = createInitialWorkcellState(WORKCELL).workpieces[0]
    const halfHeight = assetDefinition(active.kind).dims[1] / 2
    const placePreset = (cell: CellDefinition) => {
      const preset = getTargetPresets(cell, active).find((item) => item.key === 'place')
      expect(preset).toBeDefined()
      return preset!
    }
    const placeWorld = (cell: CellDefinition): Vec3 => {
      const { values } = placePreset(cell)
      return [cell.robotBase[0] + values.x, cell.robotBase[1] + values.y, cell.robotBase[2] + values.z]
    }
    // yaw=0 未平移：旧位置 (0.20, 0.886, 0.36) 不变。
    const baseWorld = placeWorld(WORKCELL)
    expect(baseWorld[0]).toBeCloseTo(0.2, 3)
    expect(baseWorld[1]).toBeCloseTo(WORKCELL.conveyor.beltTopY + halfHeight, 3)
    expect(baseWorld[2]).toBeCloseTo(0.36, 3)
    // 四向：默认台面下取合法落位偏移（pivot 在 getConveyorPivotRange 内），放置位随带体旋转/平移。
    const cases: Array<{ yaw: number; offset: [number, number]; world: Vec3 }> = [
      { yaw: 0, offset: [0, 0], world: [0.2, 0.886, 0.36] },
      { yaw: 90, offset: [0, -0.24], world: [0.7, 0.886, 0.62] },
      { yaw: 180, offset: [0, 0], world: [1.2, 0.886, 0.36] },
      { yaw: 270, offset: [0, -0.48], world: [0.7, 0.886, -0.62] },
    ]
    for (const item of cases) {
      const cell = getCellForWidth(WORKCELL, 1.5, { conveyorOffset: item.offset, conveyorYawDeg: item.yaw })
      const frame = getConveyorFrame(cell)
      const world = placeWorld(cell)
      expect(world[0], `yaw=${item.yaw} x`).toBeCloseTo(item.world[0], 3)
      expect(world[1], `yaw=${item.yaw} y`).toBeCloseTo(item.world[1], 3)
      expect(world[2], `yaw=${item.yaw} z`).toBeCloseTo(item.world[2], 3)
      expect(world[1], `yaw=${item.yaw} belt top`).toBeCloseTo(frame.beltTopY + halfHeight, 3)
      // 在带局部系中恒为 along=0.16、across=0（不受 yaw / offset 影响）。
      const local = frame.toLocal(world[0], world[2])
      expect(local.along, `yaw=${item.yaw} along`).toBeCloseTo(0.16, 3)
      expect(local.across, `yaw=${item.yaw} across`).toBeCloseTo(0, 3)
      // 落在带面 AABB 内且位于台面范围内（合法落位）。
      expect(world[0]).toBeGreaterThanOrEqual(frame.beltBounds.minX - 1e-3)
      expect(world[0]).toBeLessThanOrEqual(frame.beltBounds.maxX + 1e-3)
      expect(world[2]).toBeGreaterThanOrEqual(frame.beltBounds.minZ - 1e-3)
      expect(world[2]).toBeLessThanOrEqual(frame.beltBounds.maxZ + 1e-3)
      expect(world[2]).toBeGreaterThan(-1.5 / 2)
      expect(world[2]).toBeLessThan(1.5 / 2)
      // 朝向字段保持目标偏航（预设只移动落点，不改工具偏航）。
      expect(placePreset(cell).values.yawDeg).toBeCloseTo(WORKCELL.target.yawDeg, 6)
    }
    // 纯旋转（不做落位适配）时预设也随带体旋转：yaw=90 零偏移 → 起点 z=1.02，along=0.16 → z=0.86。
    const raw90 = getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: 90 })
    const rawWorld = placeWorld(raw90)
    expect(rawWorld[0]).toBeCloseTo(0.7, 3)
    expect(rawWorld[2]).toBeCloseTo(0.86, 3)
    expect(rawWorld[1]).toBeCloseTo(0.886, 3)
    // 宽台面不改变预设相对带体的局部位置。
    const wide90 = getCellForWidth(WORKCELL, 3.2, { conveyorOffset: [0, -0.24], conveyorYawDeg: 90 })
    expect(placeWorld(wide90)[2]).toBeCloseTo(0.62, 3)
  })
})
