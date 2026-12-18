import { describe, expect, it } from 'vitest'
import {
  WORKPIECE_CATALOG,
  allAssets,
  assetDefinition,
  createAssetInstance,
  createInitialWorkcellState,
} from '../src/domain/assets'
import { WORKCELL } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import { AXIS_6R, HOME_JOINTS_DEG } from '../src/domain/robot'
import { buildStaticColliders } from '../src/simulation/collision'
import {
  findSpawnPosition,
  resolveAssetDragPosition,
  resolveTargetDragPosition,
} from '../src/simulation/interaction'
import { getSupportSurfaces } from '../src/simulation/support'

const home = HOME_JOINTS_DEG.map(degToRad)

describe('工作台射线拖拽与新增物体落点', () => {
  it('竖直射线先命中最高支撑面，可把工件悬停预览到另一个工件顶部实现叠加', () => {
    const base = createAssetInstance('cube', 1, [-0.3, 0.806, 0.55])
    const top = createAssetInstance('cube', 2, [-0.3, 0.858, 0.55])
    const surfaces = getSupportSurfaces(WORKCELL, [base, top], 'P-02')
    const topHit = resolveAssetDragPosition(
      { origin: [-0.3, 2, 0.55], direction: [0, -1, 0] },
      top,
      surfaces,
      WORKCELL.tableTopY,
    )
    expect(topHit.onSupport).toBe(true)
    // 被拖拽的 P-02 本身不参与支撑面；它当前正位于 P-01 正上方，因此先命中的是 P-01 顶面。
    expect(topHit.surfaceY).toBeCloseTo(0.832, 6)
    expect(topHit.position[1]).toBeCloseTo(0.832 + 0.026 + 0.025, 6)
    const tableHit = resolveAssetDragPosition(
      { origin: [0.9, 2, 0.6], direction: [0, -1, 0] },
      top,
      surfaces,
      WORKCELL.tableTopY,
    )
    expect(tableHit.onSupport).toBe(true)
    expect(tableHit.surfaceY).toBeCloseTo(WORKCELL.tableTopY, 6)
    const outside = resolveAssetDragPosition(
      { origin: [4, 2, 4], direction: [0, -1, 0] },
      top,
      surfaces,
      WORKCELL.tableTopY,
    )
    expect(outside.onSupport).toBe(false)
  })

  it('目标标记吸附到支撑面并保持四角稳定；越出台面时返回不支持', () => {
    const cube = assetDefinition('cube')
    const surfaces = getSupportSurfaces(WORKCELL, [])
    const table = resolveTargetDragPosition(
      { origin: [-0.35, 2, 0.45], direction: [0, -1, 0] },
      cube,
      -19.8,
      surfaces,
      WORKCELL.tableTopY,
      [0.2, 0.886, 0.36],
    )
    expect(table.onSupport).toBe(true)
    expect(table.supported).toBe(true)
    expect(table.restPosition[1]).toBeCloseTo(WORKCELL.tableTopY + 0.026, 6)
    const outside = resolveTargetDragPosition(
      { origin: [3.5, 2, 0], direction: [0, -1, 0] },
      cube,
      -19.8,
      surfaces,
      WORKCELL.tableTopY,
      [0.2, 0.886, 0.36],
    )
    expect(outside.onSupport).toBe(false)
    expect(outside.supported).toBe(false)
  })

  it('跳过被占位置，为六种工件在机械臂可达一侧找到不同的空闲落点', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const colliders = buildStaticColliders(WORKCELL)
    const spawns: Array<[number, number, number] | null> = []
    for (const definition of WORKPIECE_CATALOG) {
      const spawn = findSpawnPosition(definition, WORKCELL, allAssets(state), colliders, AXIS_6R, home, 'workpiece')
      spawns.push(spawn)
      if (spawn) {
        state.workpieces.push(
          createAssetInstance(definition.kind, state.workpieces.length + 1, [
            spawn[0],
            spawn[1] - 0.055,
            spawn[2],
          ]),
        )
      }
    }
    for (const spawn of spawns) {
      expect(spawn).not.toBeNull()
      expect(spawn![0]).toBeLessThan(0.4)
      expect(spawn![1]).toBeGreaterThan(WORKCELL.tableTopY)
    }
    expect(new Set(spawns.map((spawn) => spawn ? `${spawn[0].toFixed(3)},${spawn[2].toFixed(3)}` : '')).size).toBe(6)
  })
})
