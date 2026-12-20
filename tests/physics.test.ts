import { describe, expect, it } from 'vitest'
import { createAssetInstance, getCellForWidth } from '../src/domain/assets'
import { WORKCELL, getConveyorContainerLayout } from '../src/domain/cell'
import { uprightCosine } from '../src/simulation/collision'
import { AssetPhysicsWorld, simulateSettle } from '../src/simulation/physics'
import { getSupportSurfaces } from '../src/simulation/support'

describe('浏览器内刚体物理：叠加、稳定支撑与越界倾倒', () => {
  it('高窄障碍物居中叠在低位挡条上会保持竖直并停在挡条顶面', () => {
    const rail = createAssetInstance('lowBarrier', 1, [0.8, 0.78 + 0.05, -0.4])
    const tower = createAssetInstance('tower', 2, [0.8, 0.78 + 0.1 + 0.17 + 0.006, -0.4])
    const world = new AssetPhysicsWorld(WORKCELL, [rail, tower])
    const poses = world.simulate(480)
    expect(world.isSettled()).toBe(true)
    expect(world.elapsed).toBeLessThan(2)
    expect(poses['O-01'].position[1]).toBeCloseTo(0.83, 3)
    expect(poses['O-02'].position[1]).toBeCloseTo(1.05, 2)
    expect(Math.abs(poses['O-02'].position[0] - 0.8)).toBeLessThan(0.02)
    expect(uprightCosine(poses['O-02'].quaternion)).toBeGreaterThan(0.98)
  })

  it('重心移出支撑面后高窄块不会悬空，会绕边倾倒并落到台面', () => {
    const rail = createAssetInstance('lowBarrier', 1, [0.8, 0.78 + 0.05, -0.4])
    // 挡条沿 X 的半长 0.17；75 mm 高块大半悬出，重心 X=0.99 已越过支撑边 0.97。
    const tower = createAssetInstance('tower', 2, [0.99, 0.78 + 0.1 + 0.17 + 0.006, -0.4])
    const world = new AssetPhysicsWorld(WORKCELL, [rail, tower])
    const poses = world.simulate(480)
    expect(world.isSettled()).toBe(true)
    expect(uprightCosine(poses['O-02'].quaternion)).toBeLessThan(0.35)
    expect(poses['O-02'].position[0]).toBeGreaterThan(1.08)
    expect(poses['O-02'].position[1]).toBeLessThan(0.93)
    // 挡条自身没有被高块带倒，仍平放在台面。
    expect(uprightCosine(poses['O-01'].quaternion)).toBeGreaterThan(0.99)
    expect(poses['O-01'].position[1]).toBeCloseTo(0.83, 2)
  })

  it('两个工件对齐叠加时上层停在下方顶面；同样输入得到相同沉降结果', () => {
    const lower = createAssetInstance('cube', 1, [-0.2, 0.78 + 0.026, 0.55])
    const upper = createAssetInstance('cube', 2, [-0.2, 0.78 + 0.026 + 0.052 + 0.012, 0.55])
    const first = simulateSettle(WORKCELL, [lower, upper], 480)
    const second = simulateSettle(WORKCELL, [lower, upper], 480)
    expect(first['P-01'].position[1]).toBeCloseTo(0.806, 2)
    expect(first['P-02'].position[1]).toBeCloseTo(0.858, 2)
    expect(uprightCosine(first['P-02'].quaternion)).toBeGreaterThan(0.99)
    for (const id of ['P-01', 'P-02']) {
      for (let axis = 0; axis < 3; axis += 1) {
        expect(second[id].position[axis]).toBeCloseTo(first[id].position[axis], 6)
      }
    }
  })

  it('Z 向加宽后的台面在扩展区承托物体（默认 1.5 m 台面上同位置会落到地面）', () => {
    const wide = getCellForWidth(WORKCELL, 3.0)
    const cube = createAssetInstance('cube', 1, [0.3, WORKCELL.tableTopY + 0.026 + 0.03, 1.25])
    const wideWorld = new AssetPhysicsWorld(wide, [cube])
    const widePoses = wideWorld.simulate(480)
    expect(wideWorld.isSettled()).toBe(true)
    expect(widePoses['P-01'].position[1]).toBeCloseTo(WORKCELL.tableTopY + 0.026, 2)
    expect(widePoses['P-01'].position[2]).toBeCloseTo(1.25, 2)
    expect(uprightCosine(widePoses['P-01'].quaternion)).toBeGreaterThan(0.99)
    // 同一位置在默认台面（Z 边界 ±0.75 m）之外：没有台面承托，落到地面。
    const baseWorld = new AssetPhysicsWorld(WORKCELL, [cube])
    const basePoses = baseWorld.simulate(480)
    expect(baseWorld.isSettled()).toBe(true)
    expect(basePoses['P-01'].position[1]).toBeLessThan(0.1)
  })

  it('移动后的传送带静态体随派生 cell 生效：新带面承托，旧带面位置只剩台面', () => {
    const moved = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [0, 0.25] })
    expect(moved.conveyor.centerZ).toBeCloseTo(WORKCELL.conveyor.centerZ + 0.25, 12)
    const onNewBelt = createAssetInstance('cube', 1, [0.7, WORKCELL.conveyor.beltTopY + 0.026 + 0.03, moved.conveyor.centerZ])
    const onOldBelt = createAssetInstance('cube', 2, [0.7, WORKCELL.conveyor.beltTopY + 0.026 + 0.04, WORKCELL.conveyor.centerZ])
    const world = new AssetPhysicsWorld(moved, [onNewBelt, onOldBelt])
    const poses = world.simulate(480)
    expect(world.isSettled()).toBe(true)
    // 新带面：停在 0.86 + 0.026。
    expect(poses['P-01'].position[1]).toBeCloseTo(WORKCELL.conveyor.beltTopY + 0.026, 2)
    expect(poses['P-01'].position[2]).toBeCloseTo(moved.conveyor.centerZ, 2)
    // 旧带面位置：没有传送带体，落到台面 0.78 + 0.026。
    expect(poses['P-02'].position[1]).toBeCloseTo(WORKCELL.tableTopY + 0.026, 2)
    expect(poses['P-02'].position[2]).toBeCloseTo(WORKCELL.conveyor.centerZ, 2)
  })

  it('移动后的料箱静态体随派生 cell 生效：新箱内底承托，旧料箱位置落到台面', () => {
    const moved = getCellForWidth(WORKCELL, 2.4, { binOffset: [-0.3, 0.15] })
    expect(moved.bin.position[0]).toBeCloseTo(WORKCELL.bin.position[0] - 0.3, 12)
    expect(moved.bin.position[2]).toBeCloseTo(WORKCELL.bin.position[2] + 0.15, 12)
    const floorTop = WORKCELL.tableTopY + WORKCELL.bin.floor
    const inMovedBin = createAssetInstance('cube', 1, [
      moved.bin.position[0],
      floorTop + 0.026 + 0.02,
      moved.bin.position[2],
    ])
    const inOldBin = createAssetInstance('cube', 2, [
      WORKCELL.bin.position[0],
      floorTop + 0.026 + 0.04,
      WORKCELL.bin.position[2],
    ])
    const world = new AssetPhysicsWorld(moved, [inMovedBin, inOldBin])
    const poses = world.simulate(480)
    expect(world.isSettled()).toBe(true)
    // 移动后的料箱内底 = 0.794，立方体停在 0.794 + 0.026 = 0.82。
    expect(poses['P-01'].position[1]).toBeCloseTo(floorTop + 0.026, 2)
    expect(poses['P-01'].position[0]).toBeCloseTo(moved.bin.position[0], 2)
    expect(poses['P-01'].position[2]).toBeCloseTo(moved.bin.position[2], 2)
    // 旧料箱位置此时只有台面，立方体停在 0.78 + 0.026 = 0.806。
    expect(poses['P-02'].position[1]).toBeCloseTo(WORKCELL.tableTopY + 0.026, 2)
    expect(poses['P-02'].position[0]).toBeCloseTo(WORKCELL.bin.position[0], 2)
    expect(poses['P-02'].position[2]).toBeCloseTo(WORKCELL.bin.position[2], 2)
  })

  it('末端容器作为实心碰撞体随传送带平移：工件停在其顶面而不穿过，且容器不进入支撑面列表', () => {
    const moved = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [-0.2, 0.2] })
    const layout = getConveyorContainerLayout(moved)
    expect(layout.center[0]).toBeCloseTo(WORKCELL.conveyor.endX - 0.2 + 0.12, 12)
    expect(layout.center[2]).toBeCloseTo(0.56, 12)
    expect(layout.topY).toBeCloseTo(WORKCELL.tableTopY + 0.3, 12)
    // 容器不参与支撑面：其正上方 XZ 的最高支撑仍是台面（不用于吸附/规划），但物理碰撞体存在。
    const support = getSupportSurfaces(moved, []).find(
      (surface) => layout.center[0] >= surface.minX && layout.center[0] <= surface.maxX && layout.center[2] >= surface.minZ && layout.center[2] <= surface.maxZ,
    )
    expect(support?.kind).not.toBe('container')
    if (support) expect(support.topY).toBeLessThan(layout.topY)

    const onContainer = createAssetInstance('cube', 1, [layout.center[0], layout.topY + 0.026 + 0.04, layout.center[2]])
    const world = new AssetPhysicsWorld(moved, [onContainer])
    const poses = world.simulate(480)
    expect(world.isSettled()).toBe(true)
    // 实心容器把立方体挡在顶面：0.78 + 0.30 + 0.026 = 1.106。
    expect(poses['P-01'].position[1]).toBeCloseTo(layout.topY + 0.026, 2)
    expect(poses['P-01'].position[0]).toBeCloseTo(layout.center[0], 2)
    expect(poses['P-01'].position[2]).toBeCloseTo(layout.center[2], 2)

    // 旧容器位置（移动前 endX+0.12=1.48, z=0.36）远离移动后的容器（x≤1.40 且 z≥0.37），立方体落到台面。
    const oldContainerX = WORKCELL.conveyor.endX + 0.12
    const oldPos = createAssetInstance('cube', 2, [oldContainerX, WORKCELL.tableTopY + 0.3 + 0.026 + 0.04, WORKCELL.conveyor.centerZ])
    const oldWorld = new AssetPhysicsWorld(moved, [oldPos])
    const oldPoses = oldWorld.simulate(480)
    expect(oldWorld.isSettled()).toBe(true)
    expect(oldPoses['P-02'].position[1]).toBeCloseTo(WORKCELL.tableTopY + 0.026, 2)
  })
})
