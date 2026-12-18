import { Quaternion, Vector3 } from 'three'
import { describe, expect, it } from 'vitest'
import { WORKCELL, getTaskPoints } from '../src/domain/cell'
import { degToRad, radToDeg, type Vec3 } from '../src/domain/math'
import { AXIS_6R, HOME_JOINTS_DEG, isWithinLimits, toolDownQuaternion } from '../src/domain/robot'
import {
  evaluatePoseError,
  forwardKinematics,
  generateDefaultSeeds,
  geometricJacobian,
  orientationErrorVector,
  solveIK,
} from '../src/simulation/kinematics'

const POSITION_TOLERANCE = 5e-4
const ORIENTATION_TOLERANCE = 2e-3
const MIN_Y = WORKCELL.tableTopY - WORKCELL.robotBase[1] - 0.005

function expectVecClose(actual: readonly number[], expected: readonly number[], tolerance = 1e-7): void {
  expect(actual).toHaveLength(expected.length)
  actual.forEach((value, index) => expect(Math.abs(value - expected[index])).toBeLessThanOrEqual(tolerance))
}

function expectQuatEquivalent(actual: readonly number[], expected: readonly number[], tolerance = 1e-7): void {
  const dot = Math.abs(actual.reduce((sum, value, index) => sum + value * expected[index], 0))
  expect(Math.abs(dot - 1)).toBeLessThanOrEqual(tolerance)
}

/**
 * 独立参考实现：用四元数逐次累积局部旋转与平移，不调用生产 FK 的矩阵链。
 * 与解析手算样例一起作为双重独立核验。
 */
function independentTcp(joints: readonly number[]): { position: Vector3; quaternion: Quaternion } {
  const position = new Vector3()
  const quaternion = new Quaternion()
  AXIS_6R.joints.forEach((joint, index) => {
    position.add(new Vector3(...joint.offset).applyQuaternion(quaternion))
    const localRotation = new Quaternion().setFromAxisAngle(new Vector3(...joint.axis).normalize(), joints[index])
    quaternion.multiply(localRotation).normalize()
  })
  position.add(new Vector3(...AXIS_6R.toolOffset).applyQuaternion(quaternion))
  return { position, quaternion }
}

describe('6R 模型、FK 与几何雅可比', () => {
  it('零位具有解析可核验的 TCP：[1.080, 0.340, 0.000] m', () => {
    const fk = forwardKinematics(AXIS_6R, Array(6).fill(0))
    expectVecClose(fk.tcp.position, [1.08, 0.34, 0], 1e-12)
    expectQuatEquivalent(fk.tcp.quaternion, [0, 0, 0, 1], 1e-12)
    expect(AXIS_6R.reachRadius).toBeCloseTo(1.08, 12)
    expect(fk.joints).toHaveLength(6)
    expect(fk.joints[1].position).toEqual([0, 0.34, 0])
  })

  it('J1、J2 的单轴解析算例验证旋转方向与轴映射', () => {
    const yaw = forwardKinematics(AXIS_6R, [Math.PI / 2, 0, 0, 0, 0, 0])
    expectVecClose(yaw.tcp.position, [0, 0.34, -1.08], 1e-12)
    const shoulder = forwardKinematics(AXIS_6R, [0, Math.PI / 2, 0, 0, 0, 0])
    expectVecClose(shoulder.tcp.position, [0, 1.42, 0], 1e-12)
  })

  it('J4 / J6 为零位工具滚转轴：只改变姿态，不改变 TCP 位置', () => {
    const base = forwardKinematics(AXIS_6R, Array(6).fill(0))
    const rolled = forwardKinematics(AXIS_6R, [0, 0, 0, Math.PI / 2, 0, Math.PI / 2])
    expectVecClose(rolled.tcp.position, base.tcp.position, 1e-12)
    expect(Math.abs(orientationErrorVector(rolled.tcp.quaternion, base.tcp.quaternion)[0])).toBeGreaterThan(1)
  })

  it('三组一般位形与独立四元数参考实现一致', () => {
    const samples = [
      [20, -35, 60, 15, -45, 30],
      [-28, -24, 72, 0, -68, 28],
      [140, -55, 80, -100, -120, 170],
    ].map((degrees) => degrees.map(degToRad))
    for (const joints of samples) {
      const actual = forwardKinematics(AXIS_6R, joints)
      const reference = independentTcp(joints)
      expectVecClose(actual.tcp.position, reference.position.toArray(), 1e-10)
      expectQuatEquivalent(actual.tcp.quaternion, reference.quaternion.toArray(), 1e-10)
      expect(isWithinLimits(AXIS_6R, joints)).toBe(true)
    }
  })

  it('几何雅可比与中心差分一致（线速度与角速度）', () => {
    const joints = [0.35, -0.6, 1.05, 0.25, -0.9, 0.4]
    const jacobian = geometricJacobian(AXIS_6R, joints)
    const epsilon = 1e-6
    for (let index = 0; index < 6; index += 1) {
      const plus = [...joints]
      const minus = [...joints]
      plus[index] += epsilon
      minus[index] -= epsilon
      const fkPlus = forwardKinematics(AXIS_6R, plus)
      const fkMinus = forwardKinematics(AXIS_6R, minus)
      const linear = new Vector3(...fkPlus.tcp.position).sub(new Vector3(...fkMinus.tcp.position)).divideScalar(2 * epsilon)
      const angular = orientationErrorVector(fkPlus.tcp.quaternion, fkMinus.tcp.quaternion).map((value) => value / (2 * epsilon))
      for (let row = 0; row < 3; row += 1) {
        expect(Math.abs(jacobian[row][index] - linear.getComponent(row))).toBeLessThan(2e-6)
        expect(Math.abs(jacobian[row + 3][index] - angular[row])).toBeLessThan(2e-5)
      }
    }
  })
})

describe('阻尼最小二乘位置 + 姿态联合 IK', () => {
  function targetAt(position: Vec3, yawDeg: number) {
    return { position, quaternion: toolDownQuaternion(degToRad(yawDeg)) }
  }

  it('取件位、放置位与高位目标均可回代满足 0.5 mm / 0.115° 容差', () => {
    const points = getTaskPoints(WORKCELL)
    const pickYaw = radToDeg(Math.atan2(-points.pick[2], points.pick[0]))
    const cases = [
      { label: 'pick', target: targetAt(points.pick, pickYaw) },
      { label: 'place', target: targetAt(points.place, WORKCELL.target.yawDeg) },
      { label: 'high', target: targetAt([0.64, 0.34, 0], 0) },
    ]
    for (const item of cases) {
      const result = solveIK(AXIS_6R, item.target, { minY: MIN_Y })
      expect(result.status, item.label).toBe('solved')
      expect(result.joints, item.label).not.toBeNull()
      const solution = result.joints as number[]
      expect(isWithinLimits(AXIS_6R, solution)).toBe(true)
      const residual = evaluatePoseError(AXIS_6R, solution, item.target)
      expect(residual.positionError, item.label).toBeLessThanOrEqual(POSITION_TOLERANCE)
      expect(residual.orientationError, item.label).toBeLessThanOrEqual(ORIENTATION_TOLERANCE)
      expect(result.positionError).toBeLessThanOrEqual(POSITION_TOLERANCE)
      expect(result.orientationError).toBeLessThanOrEqual(ORIENTATION_TOLERANCE)
    }
  })

  it('由任意关节位形生成的 FK 位姿可由邻近种子联合收敛', () => {
    const seed = [0.52, -0.6, 1.12, 0.25, -1.1, 0.3]
    const target = forwardKinematics(AXIS_6R, seed).tcp
    const result = solveIK(AXIS_6R, target, {
      seeds: [seed.map((value) => value + 0.08)],
      minY: MIN_Y,
    })
    expect(result.status).toBe('solved')
    const residual = evaluatePoseError(AXIS_6R, result.joints as number[], target)
    expect(residual.positionError).toBeLessThanOrEqual(POSITION_TOLERANCE)
    expect(residual.orientationError).toBeLessThanOrEqual(ORIENTATION_TOLERANCE)
    expect(result.usedSeedIndex).toBe(0)
  })

  it('重复调用逐字段一致，种子生成与默认求解确定可复现', () => {
    const target = targetAt(getTaskPoints(WORKCELL).place, WORKCELL.target.yawDeg)
    const first = solveIK(AXIS_6R, target, { minY: MIN_Y })
    const second = solveIK(AXIS_6R, target, { minY: MIN_Y })
    expect(second).toEqual(first)
    const seedsA = generateDefaultSeeds(AXIS_6R, target)
    const seedsB = generateDefaultSeeds(AXIS_6R, target)
    expect(seedsA).toEqual(seedsB)
    expect(seedsA.length).toBeGreaterThan(10)
    for (const seed of seedsA) expect(isWithinLimits(AXIS_6R, seed)).toBe(true)

    const currentSeed = HOME_JOINTS_DEG.map(degToRad)
    const withCurrent = solveIK(AXIS_6R, target, { seeds: [currentSeed, ...seedsA], minY: MIN_Y })
    expect(withCurrent.status).toBe('solved')
    expect(withCurrent.usedSeedIndex).toBe(0)
  })

  it('明显超界在进入迭代前判为几何不可达，不返回候选关节', () => {
    const far = targetAt([2.2, 1, 0], 0)
    const farResult = solveIK(AXIS_6R, far, { minY: MIN_Y })
    expect(farResult.status).toBe('unreachable')
    expect(farResult.reason).toBe('beyond-reach')
    expect(farResult.joints).toBeNull()
    expect(farResult.iterations).toBe(0)
    expect(farResult.positionError).toBeGreaterThan(1)

    const below = targetAt([0.5, -0.3, -0.4], 0)
    const belowResult = solveIK(AXIS_6R, below, { minY: MIN_Y })
    expect(belowResult.status).toBe('unreachable')
    expect(belowResult.reason).toBe('below-mount-plane')
    expect(belowResult.joints).toBeNull()
  })

  it('迭代上限导致数值未收敛时与几何不可达分类不同，且不返回解', () => {
    const target = targetAt([0.64, 0.34, 0], 0)
    const result = solveIK(AXIS_6R, target, {
      seeds: [HOME_JOINTS_DEG.map(degToRad)],
      minY: MIN_Y,
      maxIterations: 0,
    })
    expect(result.status).toBe('not-converged')
    expect(result.reason).toBe('iteration-limit')
    expect(result.joints).toBeNull()
    expect(result.iterations).toBe(0)
    expect(result.positionError).toBeGreaterThan(POSITION_TOLERANCE)
    expect(result.orientationError).toBeGreaterThan(ORIENTATION_TOLERANCE)
  })
})
