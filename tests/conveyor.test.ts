import { describe, expect, it } from 'vitest'
import {
  assetDefinition,
  createAssetInstance,
  getCellForWidth,
} from '../src/domain/assets'
import { WORKCELL } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import { worldHalfHeight } from '../src/simulation/collision'
import {
  BELT_COLLECT_EPS,
  BELT_SPEED_MPS,
  isAssetOnBelt,
  stepAssetOnBelt,
} from '../src/simulation/conveyor'

const beltY = WORKCELL.conveyor.beltTopY
const beltZ = WORKCELL.conveyor.centerZ
const half = assetDefinition('cube').dims[1] / 2

/** 把立方体放在带面指定中心 XZ 上（底面贴带面）。 */
function onBelt(x: number, z = beltZ, kind: 'cube' | 'bar' = 'cube') {
  const halfHeight = assetDefinition(kind).dims[1] / 2
  return createAssetInstance(kind, 1, [x, beltY + halfHeight, z])
}

function tiltedCube(angleDeg: number, x = 0.5, z = beltZ) {
  const q = [Math.sin(degToRad(angleDeg) / 2), 0, 0, Math.cos(degToRad(angleDeg) / 2)] as [number, number, number, number]
  const halfHeight = worldHalfHeight(assetDefinition('cube').dims, q)
  return createAssetInstance('cube', 1, [x, beltY + halfHeight, z], q)
}

describe('传送带运输与末端收集', () => {
  it('皮带速度 0.28 m/s、收集阈值 0.04 m', () => {
    expect(BELT_SPEED_MPS).toBe(0.28)
    expect(BELT_COLLECT_EPS).toBe(0.04)
  })

  it('工件底面贴带面、中心在带面范围内且基本直立时判定在带面上', () => {
    expect(isAssetOnBelt(onBelt(0.5), WORKCELL)).toBe(true)
    // X 范围 [startX - 0.02, endX + 0.03]。
    expect(isAssetOnBelt(onBelt(WORKCELL.conveyor.startX - 0.01), WORKCELL)).toBe(true)
    expect(isAssetOnBelt(onBelt(WORKCELL.conveyor.startX - 0.03), WORKCELL)).toBe(false)
    expect(isAssetOnBelt(onBelt(WORKCELL.conveyor.endX + 0.02), WORKCELL)).toBe(true)
    expect(isAssetOnBelt(onBelt(WORKCELL.conveyor.endX + 0.04), WORKCELL)).toBe(false)
    // Z 在带宽内（±0.03 m 宽容）。
    expect(isAssetOnBelt(onBelt(0.5, beltZ + 0.19), WORKCELL)).toBe(true)
    expect(isAssetOnBelt(onBelt(0.5, beltZ - 0.19), WORKCELL)).toBe(true)
    expect(isAssetOnBelt(onBelt(0.5, beltZ + 0.22), WORKCELL)).toBe(false)
    expect(isAssetOnBelt(onBelt(0.5, beltZ - 0.22), WORKCELL)).toBe(false)
    // 底面贴近带面（容差 ±0.03 m）。
    const lifted = createAssetInstance('cube', 1, [0.5, beltY + half + 0.02, beltZ])
    expect(isAssetOnBelt(lifted, WORKCELL)).toBe(true)
    const tooHigh = createAssetInstance('cube', 1, [0.5, beltY + half + 0.04, beltZ])
    expect(isAssetOnBelt(tooHigh, WORKCELL)).toBe(false)
    const sunk = createAssetInstance('cube', 1, [0.5, beltY + half - 0.02, beltZ])
    expect(isAssetOnBelt(sunk, WORKCELL)).toBe(true)
    const beneath = createAssetInstance('cube', 1, [0.5, beltY + half - 0.04, beltZ])
    expect(isAssetOnBelt(beneath, WORKCELL)).toBe(false)
  })

  it('仅工件被输送：障碍物、非带面上的工件与倾倒工件都不在带面上', () => {
    // 障碍物即使几何上贴在带面也不输送。
    const bollard = createAssetInstance('bollard', 1, [0.5, beltY + assetDefinition('bollard').dims[1] / 2, beltZ])
    expect(isAssetOnBelt(bollard, WORKCELL)).toBe(false)
    expect(stepAssetOnBelt(bollard, WORKCELL, 0.5)).toBeNull()
    // 台面上的工件（低于带面）与带面外侧的工件。
    const onTable = createAssetInstance('cube', 1, [0.5, WORKCELL.tableTopY + half, 0.6])
    expect(isAssetOnBelt(onTable, WORKCELL)).toBe(false)
    expect(stepAssetOnBelt(onTable, WORKCELL, 0.5)).toBeNull()
    const underBelt = createAssetInstance('cube', 2, [0.5, WORKCELL.tableTopY + half, beltZ])
    expect(isAssetOnBelt(underBelt, WORKCELL)).toBe(false)
    const besideBelt = createAssetInstance('cube', 3, [0.5, beltY + half, beltZ + 0.3])
    expect(isAssetOnBelt(besideBelt, WORKCELL)).toBe(false)
    // 绕世界 X 倾斜 30°：uprightCosine≈0.866>0.85 仍算在带面；倾斜 60° 不算。
    expect(isAssetOnBelt(tiltedCube(30), WORKCELL)).toBe(true)
    expect(isAssetOnBelt(tiltedCube(60), WORKCELL)).toBe(false)
    // 偏航不改变直立程度。
    const yawed = createAssetInstance('cube', 4, [0.5, beltY + half, beltZ], [0, Math.sin(0.4), 0, Math.cos(0.4)])
    expect(isAssetOnBelt(yawed, WORKCELL)).toBe(true)
  })

  it('带面上的工件沿 +X 以 0.28 m/s 移动，高度与 Z 不变', () => {
    const cube = onBelt(0.5)
    const step = stepAssetOnBelt(cube, WORKCELL, 0.5)
    expect(step).not.toBeNull()
    expect(step!.position[0]).toBeCloseTo(0.5 + BELT_SPEED_MPS * 0.5, 12)
    expect(step!.position[1]).toBeCloseTo(cube.position[1], 12)
    expect(step!.position[2]).toBeCloseTo(cube.position[2], 12)
    expect(step!.collected).toBe(false)
    expect(isAssetOnBelt(cube, WORKCELL)).toBe(true)
    // 多次步进累加；非法 dt 不推进。
    const first = stepAssetOnBelt(cube, WORKCELL, 0.1)!
    const next = { ...cube, position: first.position }
    const second = stepAssetOnBelt(next, WORKCELL, 0.1)!
    expect(second.position[0]).toBeCloseTo(0.5 + BELT_SPEED_MPS * 0.2, 12)
    expect(stepAssetOnBelt(cube, WORKCELL, -0.1)).toBeNull()
    expect(stepAssetOnBelt(cube, WORKCELL, Number.NaN)).toBeNull()
  })

  it('中心到达 endX - 0.04 时标记收集，之前不收集', () => {
    const threshold = WORKCELL.conveyor.endX - BELT_COLLECT_EPS
    expect(threshold).toBeCloseTo(1.32, 12)
    // 距阈值 0.015 m：一步 0.05 s 只走 0.014 m，不足以收集。
    const almost = onBelt(threshold - 0.015)
    const before = stepAssetOnBelt(almost, WORKCELL, 0.05)
    expect(before).not.toBeNull()
    expect(before!.position[0]).toBeLessThan(threshold)
    expect(before!.collected).toBe(false)
    // 再走一步 0.1 s（0.028 m）越过阈值 → 收集。
    const after = stepAssetOnBelt({ ...almost, position: before!.position }, WORKCELL, 0.1)
    expect(after).not.toBeNull()
    expect(after!.position[0]).toBeGreaterThanOrEqual(threshold)
    expect(after!.collected).toBe(true)
    // 从带面中段长步长越过阈值也标记收集。
    const far = stepAssetOnBelt(onBelt(1.2), WORKCELL, 1)
    expect(far!.collected).toBe(true)
    expect(far!.position[0]).toBeCloseTo(1.2 + BELT_SPEED_MPS, 12)
    // 距阈值仍远时 1 秒也不收集。
    const mid = stepAssetOnBelt(onBelt(0.9), WORKCELL, 1)
    expect(mid!.collected).toBe(false)
    expect(mid!.position[0]).toBeCloseTo(0.9 + BELT_SPEED_MPS, 12)
    // 已经越过阈值但尚未被删除的工件，下一步立即收集。
    const overdue = stepAssetOnBelt(onBelt(threshold + 0.01), WORKCELL, 0.01)
    expect(overdue!.collected).toBe(true)
  })

  it('移动传送带后判定与收集阈值跟随派生 cell；旧带面位置不再输送', () => {
    const moved = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [0.1, 0.25] })
    expect(moved.conveyor.startX).toBeCloseTo(WORKCELL.conveyor.startX + 0.1, 12)
    expect(moved.conveyor.endX).toBeCloseTo(WORKCELL.conveyor.endX + 0.1, 12)
    expect(moved.conveyor.centerZ).toBeCloseTo(WORKCELL.conveyor.centerZ + 0.25, 12)
    // 新带面中心可输送。
    const movedCube = onBelt(0.7, moved.conveyor.centerZ)
    expect(isAssetOnBelt(movedCube, moved)).toBe(true)
    const step = stepAssetOnBelt(movedCube, moved, 0.5)!
    expect(step.position[0]).toBeCloseTo(0.7 + BELT_SPEED_MPS * 0.5, 12)
    expect(step.collected).toBe(false)
    // 旧带面中心（z=0.36）不再在移动后的带宽内。
    const oldCube = onBelt(0.7, WORKCELL.conveyor.centerZ)
    expect(isAssetOnBelt(oldCube, moved)).toBe(false)
    expect(stepAssetOnBelt(oldCube, moved, 0.5)).toBeNull()
    // 同一个工件仍在原位（默认传送带）上时仍算在带面上，说明判定确实随派生 cell 改变。
    expect(isAssetOnBelt(oldCube, WORKCELL)).toBe(true)
    // 收集阈值跟随 endX：新阈值 = 1.46 - 0.04 = 1.42。
    const newThreshold = moved.conveyor.endX - BELT_COLLECT_EPS
    expect(newThreshold).toBeCloseTo(1.42, 12)
    const nearOldThreshold = onBelt(1.4, moved.conveyor.centerZ)
    expect(isAssetOnBelt(nearOldThreshold, moved)).toBe(true)
    const stillMoving = stepAssetOnBelt(nearOldThreshold, moved, 0.02)!
    expect(stillMoving.collected).toBe(false)
    expect(stillMoving.position[0]).toBeLessThan(newThreshold)
    const collected = stepAssetOnBelt({ ...nearOldThreshold, position: stillMoving.position }, moved, 0.1)!
    expect(collected.collected).toBe(true)
    expect(collected.position[0]).toBeGreaterThanOrEqual(newThreshold)
    // 仅加宽台面（无偏移）不改变带面判定与阈值。
    const wide = getCellForWidth(WORKCELL, 4.0)
    expect(isAssetOnBelt(onBelt(1.31), wide)).toBe(true)
    expect(stepAssetOnBelt(onBelt(1.31), wide, 0.05)!.collected).toBe(true)
  })
})
