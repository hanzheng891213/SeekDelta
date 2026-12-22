import { Quaternion, Vector3 } from 'three'
import { describe, expect, it } from 'vitest'
import { WORKCELL, getTaskPoints } from '../src/domain/cell'
import { degToRad, radToDeg, type Vec3 } from '../src/domain/math'
import {
  AXIS_3R,
  AXIS_6R,
  AXIS_6RW,
  AXIS_7R,
  HOME_JOINTS_DEG,
  isWithinLimits,
  toolDownQuaternion,
} from '../src/domain/robot'
import {
  IK_AT_LIMIT_EPS,
  IK_UNCOMPUTED_RESIDUAL,
  computeSingularityMetrics,
  evaluatePoseError,
  forwardKinematics,
  generateDefaultSeeds,
  geometricJacobian,
  jointLimitMargin,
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

describe('3R / 6RW / 7R 的运动学扩展', () => {
  it('零位 TCP 与完整链：3R 被动腕心、6RW/7R 零位解析值', () => {
    const three = forwardKinematics(AXIS_3R, [0, 0, 0])
    expectVecClose(three.tcp.position, [0.96, 0.24, 0], 1e-12)
    expectQuatEquivalent(three.tcp.quaternion, toolDownQuaternion(0), 1e-12)
    expect(three.joints).toHaveLength(3)
    expect(three.chain).toHaveLength(4)
    expectVecClose(three.chain[3].position, [0.96, 0.38, 0], 1e-12)
    expectVecClose(three.chain[3].axis, [0, 0, 1], 1e-12)

    const wide = forwardKinematics(AXIS_6RW, Array(6).fill(0))
    expectVecClose(wide.tcp.position, [1.46, 0.4, 0], 1e-12)
    expectQuatEquivalent(wide.tcp.quaternion, [0, 0, 0, 1], 1e-12)
    expect(AXIS_6RW.reachRadius).toBeCloseTo(1.46, 12)

    const seven = forwardKinematics(AXIS_7R, Array(7).fill(0))
    expectVecClose(seven.tcp.position, [1.23, 0.38, 0], 1e-12)
    expectQuatEquivalent(seven.tcp.quaternion, [0, 0, 0, 1], 1e-12)
    expect(seven.joints).toHaveLength(7)
    expect(seven.chain).toHaveLength(7)
    expect(AXIS_7R.reachRadius).toBeCloseTo(1.23, 12)
  })

  it('3R 工具始终朝下且偏航 = J1；有限差分雅可比与中心差分一致', () => {
    for (const degrees of [[0, -35, 100], [40, 6, -76], [-110, 40, 130]]) {
      const joints = degrees.map(degToRad)
      const fk = forwardKinematics(AXIS_3R, joints)
      const toolAxis = new Vector3(1, 0, 0).applyQuaternion(new Quaternion(...fk.tcp.quaternion))
      expectVecClose(toolAxis.toArray(), [0, -1, 0], 1e-12)
      const down = new Quaternion(...toolDownQuaternion(joints[0]))
      const angle = 2 * Math.acos(Math.min(1, Math.abs(down.dot(new Quaternion(...fk.tcp.quaternion)))))
      expect(angle).toBeLessThan(1e-12)
    }
    const joints = [0.55, -0.6, 1.05]
    const jacobian = geometricJacobian(AXIS_3R, joints)
    expect(jacobian).toHaveLength(6)
    expect(jacobian[0]).toHaveLength(3)
    const epsilon = 1e-6
    for (let index = 0; index < 3; index += 1) {
      const plus = [...joints]
      const minus = [...joints]
      plus[index] += epsilon
      minus[index] -= epsilon
      const fkPlus = forwardKinematics(AXIS_3R, plus)
      const fkMinus = forwardKinematics(AXIS_3R, minus)
      const linear = new Vector3(...fkPlus.tcp.position).sub(new Vector3(...fkMinus.tcp.position)).divideScalar(2 * epsilon)
      const angular = orientationErrorVector(fkPlus.tcp.quaternion, fkMinus.tcp.quaternion).map((value) => value / (2 * epsilon))
      for (let row = 0; row < 3; row += 1) {
        expect(Math.abs(jacobian[row][index] - linear.getComponent(row))).toBeLessThan(2e-6)
        expect(Math.abs(jacobian[row + 3][index] - angular[row])).toBeLessThan(2e-5)
      }
    }
  })

  it('7R 解析雅可比与中心差分一致', () => {
    const joints = [0.3, -0.5, 0.9, 0.35, 0.2, -0.8, 0.45]
    const jacobian = geometricJacobian(AXIS_7R, joints)
    expect(jacobian[0]).toHaveLength(7)
    const epsilon = 1e-6
    for (let index = 0; index < 7; index += 1) {
      const plus = [...joints]
      const minus = [...joints]
      plus[index] += epsilon
      minus[index] -= epsilon
      const fkPlus = forwardKinematics(AXIS_7R, plus)
      const fkMinus = forwardKinematics(AXIS_7R, minus)
      const linear = new Vector3(...fkPlus.tcp.position).sub(new Vector3(...fkMinus.tcp.position)).divideScalar(2 * epsilon)
      const angular = orientationErrorVector(fkPlus.tcp.quaternion, fkMinus.tcp.quaternion).map((value) => value / (2 * epsilon))
      for (let row = 0; row < 3; row += 1) {
        expect(Math.abs(jacobian[row][index] - linear.getComponent(row))).toBeLessThan(2e-6)
        expect(Math.abs(jacobian[row + 3][index] - angular[row])).toBeLessThan(2e-5)
      }
    }
  })

  it('3R 的 reach 预判按肩→被动腕心计算：低位目标可解，超出 0.98 m 判为不可达', () => {
    // 肩→TCP 距离 0.986 m（大于 0.98），但肩→腕心距离仅 0.918 m，应能求解。
    const lowTarget = {
      position: [0.78, -0.154, 0.28] as Vec3,
      quaternion: toolDownQuaternion(Math.atan2(-0.28, 0.78)),
    }
    const solved = solveIK(AXIS_3R, lowTarget, { minY: MIN_Y })
    expect(solved.status).toBe('solved')
    expect(solved.joints).not.toBeNull()
    const residual = evaluatePoseError(AXIS_3R, solved.joints as number[], lowTarget)
    expect(residual.positionError).toBeLessThanOrEqual(POSITION_TOLERANCE)
    expect(residual.orientationError).toBeLessThanOrEqual(ORIENTATION_TOLERANCE)

    const far = solveIK(AXIS_3R, { position: [2.2, 1, 0], quaternion: toolDownQuaternion(0) }, { minY: MIN_Y })
    expect(far.status).toBe('unreachable')
    expect(far.reason).toBe('beyond-reach')
    expect(far.joints).toBeNull()
  })
})

describe('V0.1-3 IK 诊断契约（向后兼容扩展）', () => {
  function targetAt(position: Vec3, yawDeg: number) {
    return { position, quaternion: toolDownQuaternion(degToRad(yawDeg)) }
  }

  it('默认结果保留既有字段并附带可序列化诊断；attempts 默认不出现', () => {
    const target = targetAt([0.64, 0.34, 0], 0)
    const result = solveIK(AXIS_6R, target, { minY: MIN_Y })
    expect(result.status).toBe('solved')
    expect(result.reason).toBe('converged')
    expect(result.joints).not.toBeNull()
    expect(result.failurePhase).toBeNull()
    // 默认不开启 recordAttempts：不得多出 attempts 字段
    expect('attempts' in result).toBe(false)
    expect(result.attempts).toBeUndefined()
    const solution = result.joints as number[]
    expect(result.lastJoints).toEqual(solution)
    expect(result.limitMarginRad).toBeCloseTo(jointLimitMargin(AXIS_6R, solution), 12)
    expect(result.limitMarginRad as number).toBeGreaterThan(0)
    const expectedSingularity = computeSingularityMetrics(AXIS_6R, solution)
    expect(result.singularity).toEqual(expectedSingularity)
    expect(result.singularity?.singularValues).toHaveLength(6)
    expect(result.singularity?.singularValues.every((value) => Number.isFinite(value))).toBe(true)
    expect(Number.isFinite(result.singularity?.manipulability as number)).toBe(true)
    expect([true, false]).toContain(result.singularity?.nearSingular)
    expect(result.singularity?.conditionNumber).not.toBeNull()
    // 普通 JSON 往返（无 Three 对象 / 无穷大 / NaN）
    const roundTripped = JSON.parse(JSON.stringify(result)) as typeof result
    expect(roundTripped).toEqual(result)
  })

  it('无效目标（非有限值、零/近零四元数）与非法种子归为 invalid-input，不混作 unreachable', () => {
    const validTarget = targetAt([0.64, 0.34, 0], 0)
    const nonFinite = solveIK(AXIS_6R, { position: [0.64, Number.NaN, 0], quaternion: toolDownQuaternion(0) }, { minY: MIN_Y })
    expect(nonFinite.status).toBe('invalid-input')
    expect(nonFinite.reason).toBe('invalid-target')
    expect(nonFinite.failurePhase).toBe('precheck')
    expect(nonFinite.joints).toBeNull()
    expect(nonFinite.lastJoints).toBeNull()
    expect(nonFinite.limitMarginRad).toBeNull()
    expect(nonFinite.singularity).toBeNull()
    expect(nonFinite.iterations).toBe(0)
    expect(nonFinite.seedsTried).toBe(0)
    expect(nonFinite.positionError).toBe(IK_UNCOMPUTED_RESIDUAL)
    expect(Number.isFinite(nonFinite.positionError)).toBe(true)

    for (const quaternion of [
      [0, 0, 0, 0],
      [0, 0, 0, 1e-9],
      [0, Number.POSITIVE_INFINITY, 0, 1],
    ] as const) {
      const invalidTarget = solveIK(AXIS_6R, { position: [0.64, 0.34, 0], quaternion: [...quaternion] as [number, number, number, number] }, { minY: MIN_Y })
      expect(invalidTarget.status).toBe('invalid-input')
      expect(invalidTarget.reason).toBe('invalid-target')
      expect(invalidTarget.joints).toBeNull()
      expect(invalidTarget.lastJoints).toBeNull()
    }

    // 合法目标 + 非法种子：invalid-seed，种子错误不静默过滤/钳位
    const badSeeds: (readonly number[])[] = [
      [NaN, 0, 0, 0, 0, 0],
      [0, 0, 0],
      [0, 0, 3.0, 0, -0.8, 0], // J3 上限 155° ≈ 2.7053 rad
      [],
    ]
    for (const seeds of badSeeds) {
      const invalidSeed = solveIK(AXIS_6R, validTarget, { seeds: [seeds], minY: MIN_Y })
      expect(invalidSeed.status).toBe('invalid-input')
      expect(invalidSeed.reason).toBe('invalid-seed')
      expect(invalidSeed.failurePhase).toBe('seed-validation')
      expect(invalidSeed.joints).toBeNull()
      expect(invalidSeed.lastJoints).toBeNull()
      expect(invalidSeed.iterations).toBe(0)
      expect(invalidSeed.seedsTried).toBe(0)
      expect(invalidSeed.usedSeedIndex).toBe(-1)
      expect(invalidSeed.positionError).toBe(IK_UNCOMPUTED_RESIDUAL)
    }
    // 同一目标用合法种子仍可解，证明非法种子分类与几何不可达无关
    expect(solveIK(AXIS_6R, validTarget, { seeds: [[0, -0.4, 0.7, 0, -0.9, 0]], minY: MIN_Y }).status).toBe('solved')
  })

  it('recordAttempts 保留被拒候选与末态；失败时取 weightedError 最小的失败尝试', () => {
    // J6 接近上限的 FK 目标：默认种子前 18 个失败（多为 joint-limit），第 19 个成功。
    const target = forwardKinematics(AXIS_6R, [20, -35, 60, 15, -45, 178].map(degToRad)).tcp
    const result = solveIK(AXIS_6R, target, { minY: MIN_Y, recordAttempts: true })
    expect(result.status).toBe('solved')
    expect(result.usedSeedIndex).toBeGreaterThanOrEqual(1)
    expect(result.attempts).toHaveLength(result.seedsTried)
    const attempts = result.attempts as NonNullable<typeof result.attempts>
    expect(attempts.map((attempt) => attempt.seedIndex)).toEqual(attempts.map((_, index) => index))
    expect(attempts.filter((attempt) => attempt.solved)).toHaveLength(1)
    expect(attempts[result.usedSeedIndex].solved).toBe(true)
    expect(attempts[result.usedSeedIndex].lastJoints).toEqual(result.joints)
    expect(attempts.slice(0, result.usedSeedIndex).every((attempt) => !attempt.solved && attempt.reason !== 'converged')).toBe(true)
    for (const attempt of attempts) {
      expect(attempt.lastJoints).toHaveLength(6)
      expect(isWithinLimits(AXIS_6R, attempt.lastJoints)).toBe(true)
      expect(attempt.limitMarginRad).toBeCloseTo(jointLimitMargin(AXIS_6R, attempt.lastJoints), 12)
      expect(attempt.atJointLimit).toBe(attempt.limitMarginRad <= IK_AT_LIMIT_EPS)
      expect(isWithinLimits(AXIS_6R, attempt.lastJoints)).toBe(true)
    }
    // 关闭 recordAttempts 时求解结果（除 attempts）不变
    const without = solveIK(AXIS_6R, target, { minY: MIN_Y })
    expect('attempts' in without).toBe(false)
    expect(without.status).toBe(result.status)
    expect(without.joints).toEqual(result.joints)
    expect(without.iterations).toBe(result.iterations)
    expect(without.usedSeedIndex).toBe(result.usedSeedIndex)
    expect(without.seedsTried).toBe(result.seedsTried)

    // 多种子全部失败：attempts 保留所有被拒候选，结果取 weightedError 最小者作诊断末态（不是解）
    const home = HOME_JOINTS_DEG.map(degToRad)
    const allFail = solveIK(
      AXIS_6R,
      targetAt([0.64, 0.34, 0], 0),
      {
        minY: MIN_Y,
        maxIterations: 1,
        seeds: [[0.5, 0.5, 0.5, 0.2, 0.2, 0.2], home, [0.2, -0.2, 0.7, 0, -0.8, 0]],
        recordAttempts: true,
      },
    )
    expect(allFail.status).toBe('not-converged')
    expect(allFail.reason).toBe('iteration-limit')
    expect(allFail.joints).toBeNull()
    expect(allFail.seedsTried).toBe(3)
    expect(allFail.attempts).toHaveLength(3)
    const failedAttempts = allFail.attempts as NonNullable<typeof allFail.attempts>
    const best = failedAttempts.reduce((left, right) => (right.weightedError < left.weightedError ? right : left))
    expect(allFail.usedSeedIndex).toBe(best.seedIndex)
    expect(allFail.lastJoints).toEqual(best.lastJoints)
    expect(allFail.positionError).toBeCloseTo(best.positionError, 12)
    expect(allFail.orientationError).toBeCloseTo(best.orientationError, 12)
    expect(allFail.iterations).toBe(best.iterations)
    expect(allFail.failurePhase).toBe('iteration')
    expect(allFail.limitMarginRad).toBeCloseTo(jointLimitMargin(AXIS_6R, best.lastJoints), 12)
    expect(allFail.singularity).toEqual(computeSingularityMetrics(AXIS_6R, best.lastJoints))
    expect(failedAttempts.every((attempt) => !attempt.solved)).toBe(true)
    expect(failedAttempts.every((attempt) => attempt.weightedError >= best.weightedError - 1e-12)).toBe(true)
  })
})
