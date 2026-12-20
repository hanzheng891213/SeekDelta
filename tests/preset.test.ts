import { describe, expect, it } from 'vitest'
import { assetDefinition, createInitialWorkcellState, getCellForWidth } from '../src/domain/assets'
import { WORKCELL } from '../src/domain/cell'
import { AXIS_6R } from '../src/domain/robot'
import { getTargetFields, getTargetPresets, TARGET_FIELDS } from '../src/simulation/preset'

describe('动态目标范围与预设', () => {
  it('默认 6R 目标范围覆盖传送带与台面，并随台面加宽扩展 Z', () => {
    const fields = getTargetFields(WORKCELL, AXIS_6R)
    const byKey = Object.fromEntries(fields.map((field) => [field.key, field]))
    const width = getCellForWidth(WORKCELL, 4)
    const wideFields = Object.fromEntries(getTargetFields(width, AXIS_6R).map((field) => [field.key, field]))
    expect(byKey.x.min).toBeLessThanOrEqual(0.15)
    expect(byKey.x.max).toBeGreaterThanOrEqual(0.95)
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
})
