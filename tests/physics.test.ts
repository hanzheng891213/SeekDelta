import { describe, expect, it } from 'vitest'
import { createAssetInstance } from '../src/domain/assets'
import { WORKCELL } from '../src/domain/cell'
import { uprightCosine } from '../src/simulation/collision'
import { AssetPhysicsWorld, simulateSettle } from '../src/simulation/physics'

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
})
