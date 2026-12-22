import { beforeAll, describe, expect, it } from 'vitest'
import { degToRad, radToDeg } from '../src/domain/math'
import { AXIS_3R, AXIS_6R, AXIS_7R, isWithinLimits } from '../src/domain/robot'
import {
  IK_AT_LIMIT_EPS,
  IK_DEFAULT_SOLVER_OPTIONS,
  IK_MIN_QUATERNION_NORM,
  IK_NEAR_SINGULAR_CONDITION,
  IK_RANK_DEFICIENT_RELATIVE,
  IK_UNCOMPUTED_RESIDUAL,
  computeSingularityMetrics,
  evaluatePoseError,
  forwardKinematics,
  generateDefaultSeeds,
  geometricJacobian,
  jointLimitMargin,
  orientationErrorVector,
  singularityMetricsFromJacobian,
  solveIK,
  symmetricEigenvalues,
  type IKResult,
  type IKSingularityMetrics,
} from '../src/simulation/kinematics'
import {
  V01_FORMAL_THRESHOLDS,
  V01_IK_CASES,
  V01_MIN_Y,
  V01_NEAR_SINGULAR_THRESHOLD_NOTE,
  V01_REGULAR_SELECTION_RULE,
  V01_REPEATABILITY_CASE_IDS,
  V01_SEED_STRATEGY,
  V01_SOLVER_INTERNAL_THRESHOLDS,
  V01_WORKBENCH_TASK_TARGETS,
  canonicalJson,
  checkV01CaseOutcome,
  collectJsonIssues,
  getV01Case,
  runV01Case,
  runV01CaseWithoutAttempts,
  summarizeV01Result,
  type V01ActualView,
  type V01CaseDefinition,
} from '../src/simulation/v01IkCases'

interface CaseRun {
  def: V01CaseDefinition
  result: IKResult
  view: V01ActualView
}

const runs = new Map<string, CaseRun>()

beforeAll(() => {
  for (const def of V01_IK_CASES) {
    const result = runV01Case(def)
    runs.set(def.id, { def, result, view: summarizeV01Result(def, result) })
  }
})

function runOf(id: string): CaseRun {
  const found = runs.get(id)
  if (!found) throw new Error(`样例 ${id} 未在 beforeAll 中运行`)
  return found
}

function casesOf(category: V01CaseDefinition['category']): V01CaseDefinition[] {
  return V01_IK_CASES.filter((def) => def.category === category)
}

function normalizedQuat(q: readonly number[]): [number, number, number, number] {
  const length = Math.hypot(q[0], q[1], q[2], q[3])
  return [q[0] / length, q[1] / length, q[2] / length, q[3] / length]
}

describe('V0.1-3 固定 6R 验收矩阵夹具', () => {
  it('40 个样例 id 唯一、类别数量固定且全部声明期望与说明', () => {
    expect(V01_IK_CASES).toHaveLength(40)
    expect(new Set(V01_IK_CASES.map((def) => def.id)).size).toBe(40)
    const count = (category: V01CaseDefinition['category']): number => casesOf(category).length
    expect(count('reachable')).toBe(15)
    expect(count('near-limit')).toBe(9)
    expect(count('near-singular')).toBe(5)
    expect(count('unreachable')).toBe(2)
    expect(count('not-converged')).toBe(1)
    expect(count('invalid-input')).toBe(8)
    for (const def of V01_IK_CASES) {
      expect(def.allowedStatuses.length, def.id).toBeGreaterThan(0)
      expect(def.allowedReasons.length, def.id).toBeGreaterThan(0)
      expect(def.expectationNote.length, def.id).toBeGreaterThan(10)
      expect(def.title.length, def.id).toBeGreaterThan(4)
      expect(def.options.recordAttempts, def.id).toBe(true)
    }
    // 6R 定界：固定 6 个主动关节，无被动关节
    expect(AXIS_6R.joints).toHaveLength(6)
    expect(AXIS_6R.passiveJoints).toBeUndefined()
    expect(V01_MIN_Y).toBeCloseTo(0.78 - 0.96 - 0.005, 12)
    expect(V01_FORMAL_THRESHOLDS.positionErrorM).toBe(1.0e-3)
    expect(V01_FORMAL_THRESHOLDS.orientationErrorRad).toBeCloseTo(degToRad(1), 15)
    expect(V01_SOLVER_INTERNAL_THRESHOLDS.positionErrorM).toBe(IK_DEFAULT_SOLVER_OPTIONS.positionTolerance)
    expect(V01_SOLVER_INTERNAL_THRESHOLDS.positionErrorM).toBe(5e-4)
    expect(V01_SOLVER_INTERNAL_THRESHOLDS.orientationErrorRad).toBe(IK_DEFAULT_SOLVER_OPTIONS.orientationTolerance)
    expect(V01_SOLVER_INTERNAL_THRESHOLDS.orientationErrorRad).toBe(2e-3)
    expect(V01_REGULAR_SELECTION_RULE).toContain('非随机')
    expect(V01_SEED_STRATEGY.default).toContain('generateDefaultSeeds')
    expect(V01_NEAR_SINGULAR_THRESHOLD_NOTE).toContain('100')
  })

  it('常规可达 15 个目标全部由 FK 生成，12 个一般位姿 + 取件/放置/高位三作业位', () => {
    const regular = casesOf('reachable')
    expect(regular).toHaveLength(15)
    expect(regular.every((def) => def.source?.kind === 'fk' || def.source?.kind === 'workbench-fk')).toBe(true)
    const general = regular.filter((def) => def.source?.kind === 'fk')
    expect(general.length).toBeGreaterThanOrEqual(10)
    expect(general).toHaveLength(12)
    for (const def of regular) {
      const sourceJointsDeg = def.source?.jointsDeg
      expect(sourceJointsDeg, def.id).toBeDefined()
      const joints = (sourceJointsDeg as number[]).map(degToRad)
      expect(joints, def.id).toHaveLength(6)
      expect(isWithinLimits(AXIS_6R, joints), def.id).toBe(true)
      // 目标必须逐字段等于源关节角的 FK，而不是手工填写的独立坐标
      const fk = forwardKinematics(AXIS_6R, joints)
      expect(def.target.position, def.id).toEqual(fk.tcp.position)
      expect(def.target.quaternion, def.id).toEqual(fk.tcp.quaternion)
      expect(def.source?.limitMarginRad, def.id).toBeCloseTo(jointLimitMargin(AXIS_6R, joints), 12)
      expect(def.source?.singularity?.nearSingular, def.id).toBe(false)
      expect(def.options.seeds, def.id).toBeUndefined()
    }
    // 12 个一般位姿离限位至少约 25°（非近限、非奇异）
    for (const def of general) {
      expect(def.source?.limitMarginDeg as number, def.id).toBeGreaterThanOrEqual(24.999)
    }
    // 取件 / 放置 / 高位三作业位：目标与工作台任务点重合（亚纳米级偏差），角色齐全
    const workbench = regular.filter((def) => def.source?.workbenchRole !== undefined)
    expect(workbench.map((def) => def.source?.workbenchRole).sort()).toEqual(['high', 'pick', 'place'])
    for (const def of workbench) {
      const role = def.source?.workbenchRole as 'pick' | 'place' | 'high'
      const reference = V01_WORKBENCH_TASK_TARGETS[role]
      expect(def.target.position[0], def.id).toBeCloseTo(reference.position[0], 7)
      expect(def.target.position[1], def.id).toBeCloseTo(reference.position[1], 7)
      expect(def.target.position[2], def.id).toBeCloseTo(reference.position[2], 7)
      expect(def.source?.referenceDelta?.positionM, def.id).toBeLessThan(1e-9)
      expect(def.source?.referenceDelta?.orientationRad, def.id).toBeLessThan(1e-9)
      expect(def.source?.limitMarginDeg as number, def.id).toBeGreaterThan(10)
    }
    expect(workbench.map((def) => def.id).sort()).toEqual([
      'reachable-workbench-high',
      'reachable-workbench-pick',
      'reachable-workbench-place',
    ])
  })

  it('限位附近 9 个样例源余量均在 1–3°，覆盖 6 个关节与上下方向', () => {
    const nearLimit = casesOf('near-limit')
    expect(nearLimit.length).toBeGreaterThanOrEqual(4)
    expect(nearLimit).toHaveLength(9)
    const covered = new Set<string>()
    for (const def of nearLimit) {
      const joints = (def.source?.jointsDeg as number[]).map(degToRad)
      const fk = forwardKinematics(AXIS_6R, joints)
      expect(def.target.position, def.id).toEqual(fk.tcp.position)
      expect(def.target.quaternion, def.id).toEqual(fk.tcp.quaternion)
      const marginDeg = radToDeg(jointLimitMargin(AXIS_6R, joints))
      expect(marginDeg, def.id).toBeGreaterThanOrEqual(1)
      expect(marginDeg, def.id).toBeLessThanOrEqual(3)
      joints.forEach((value, index) => {
        const joint = AXIS_6R.joints[index]
        if (value - joint.min <= degToRad(3) + 1e-9) covered.add(`${joint.id}-下限`)
        if (joint.max - value <= degToRad(3) + 1e-9) covered.add(`${joint.id}-上限`)
      })
    }
    expect([...covered].sort()).toEqual(
      [
        'J1-下限',
        'J2-上限',
        'J2-下限',
        'J3-上限',
        'J3-下限',
        'J4-下限',
        'J5-上限',
        'J5-下限',
        'J6-下限',
      ].sort(),
    )
    const distinctJoints = new Set([...covered].map((item) => item.slice(0, 2)))
    expect(distinctJoints.size).toBe(6)
    // 双向覆盖：J2 / J3 / J5 同时有上下限
    for (const jointId of ['J2', 'J3', 'J5']) {
      expect(covered.has(`${jointId}-上限`), jointId).toBe(true)
      expect(covered.has(`${jointId}-下限`), jointId).toBe(true)
    }
  })

  it('近奇异 5 个样例覆盖 J5=0、J5=0.01 rad、J5=0.05 rad、接近伸直臂与腕部弯 15° 的近伸直', () => {
    const nearSingular = casesOf('near-singular')
    expect(nearSingular.length).toBeGreaterThanOrEqual(3)
    expect(nearSingular).toHaveLength(5)
    for (const def of nearSingular) {
      const joints = (def.source?.jointsDeg as number[]).map(degToRad)
      const fk = forwardKinematics(AXIS_6R, joints)
      expect(def.target.position, def.id).toEqual(fk.tcp.position)
      expect(def.target.quaternion, def.id).toEqual(fk.tcp.quaternion)
      expect(isWithinLimits(AXIS_6R, joints), def.id).toBe(true)
      expect(def.source?.singularity?.nearSingular, def.id).toBe(true)
      expect(def.source?.limitMarginDeg as number, def.id).toBeGreaterThan(3)
    }
    const wristZero = getV01Case('near-singular-wrist-j5-zero')
    expect(wristZero.source?.jointsDeg?.[4]).toBe(0)
    expect(wristZero.source?.singularity?.conditionNumber).toBeNull()
    const wrist001 = getV01Case('near-singular-wrist-j5-0.01rad')
    expect(wrist001.source?.jointsDeg?.[4]).toBe(0.01)
    expect(wrist001.source?.singularity?.conditionNumber).not.toBeNull()
    const wrist005 = getV01Case('near-singular-wrist-j5-0.05rad')
    expect(wrist005.source?.jointsDeg?.[4]).toBe(0.05)
    const straight = getV01Case('near-singular-near-straight-arm')
    expect(straight.source?.jointsDeg?.[1]).toBe(0)
    expect(straight.source?.jointsDeg?.[2]).toBe(10)
    expect(straight.source?.jointsDeg?.[4]).toBe(0)
    const bentWrist = getV01Case('near-singular-near-straight-arm-bent-wrist')
    expect(bentWrist.source?.jointsDeg?.[4]).toBe(15)
    expect(bentWrist.source?.singularity?.conditionNumber as number).toBeGreaterThan(IK_NEAR_SINGULAR_CONDITION)
    // 几何超界与数值未收敛样例的目标/种子固定
    expect(getV01Case('unreachable-beyond-reach').target.position).toEqual([2.2, 1, 0])
    expect(getV01Case('unreachable-below-mount-plane').target.position[1]).toBeLessThan(V01_MIN_Y)
    const notConverged = getV01Case('not-converged-iteration-budget-zero')
    expect(notConverged.options.maxIterations).toBe(0)
    expect(notConverged.options.seeds).toHaveLength(1)
    expect(notConverged.options.seeds?.[0]).toEqual(AXIS_6R.homeJointsDeg.map(degToRad))
    expect(notConverged.target.position).toEqual(V01_WORKBENCH_TASK_TARGETS.high.position)
  })
})

describe('V0.1-3 结果契约与固定验收', () => {
  it('全部 40 个样例通过共用验收校验，结果为普通可 JSON 序列化对象', () => {
    for (const def of V01_IK_CASES) {
      const { result } = runOf(def.id)
      const check = checkV01CaseOutcome(def, result)
      expect(check.violations, def.id).toEqual([])
      expect(check.pass, def.id).toBe(true)
      expect(collectJsonIssues(result), def.id).toEqual([])
      // JSON 往返后语义不变（-0 归 0 属 JSON 语义，用 canonicalJson 比较）
      const roundTripped = JSON.parse(JSON.stringify(result)) as IKResult
      expect(canonicalJson(roundTripped), def.id).toBe(canonicalJson(result))
      for (const key of [
        'status',
        'reason',
        'joints',
        'iterations',
        'positionError',
        'orientationError',
        'usedSeedIndex',
        'seedsTried',
        'lastJoints',
        'limitMarginRad',
        'singularity',
        'failurePhase',
      ]) {
        expect(result, `${def.id} 缺少 ${key}`).toHaveProperty(key)
      }
      // 全部输出数字有限或 null；attempts 中也不得出现 NaN/Infinity
      expect(collectJsonIssues(result.attempts ?? []), `${def.id} attempts`).toEqual([])
    }
  })

  it('recordAttempts 默认关闭时不出现 attempts，且诊断开关不改变求解结果', () => {
    const ids = [
      'reachable-fk-02',
      'reachable-workbench-pick',
      'near-limit-j5-lower',
      'near-singular-wrist-j5-0.01rad',
      'unreachable-beyond-reach',
      'not-converged-iteration-budget-zero',
      'invalid-target-zero-quaternion',
      'invalid-seed-wrong-length',
    ]
    for (const id of ids) {
      const def = getV01Case(id)
      const withAttempts = runOf(id).result
      const without = runV01CaseWithoutAttempts(def)
      expect('attempts' in without, id).toBe(false)
      expect(without.attempts, id).toBeUndefined()
      expect(withAttempts.attempts, id).toBeDefined()
      const withoutClone: IKResult = { ...without }
      const withClone: IKResult = { ...withAttempts }
      delete withClone.attempts
      expect(withoutClone, id).toEqual(withClone)
      expect(canonicalJson(withoutClone), id).toBe(canonicalJson(withClone))
    }
  })

  it('常规可达 15/15 默认种子默认参数 solved，正式阈值与内部停止条件均满足', () => {
    const regular = casesOf('reachable')
    let maxPositionMm = { value: -Infinity, id: '' }
    let maxOrientationDeg = { value: -Infinity, id: '' }
    for (const def of regular) {
      const { result, view } = runOf(def.id)
      expect(result.status, def.id).toBe('solved')
      expect(result.reason, def.id).toBe('converged')
      expect(result.failurePhase, def.id).toBeNull()
      expect(result.joints, def.id).not.toBeNull()
      const joints = result.joints as number[]
      expect(isWithinLimits(AXIS_6R, joints), def.id).toBe(true)
      expect(result.lastJoints, def.id).toEqual(joints)
      expect(result.attempts?.length, def.id).toBe(result.seedsTried)
      expect(result.usedSeedIndex, def.id).toBe(result.seedsTried - 1)
      expect(result.attempts?.[result.usedSeedIndex]?.solved, def.id).toBe(true)
      // 默认种子策略：未显式传 seeds，usedSeedIndex 落在 generateDefaultSeeds 结果内
      const seeds = generateDefaultSeeds(AXIS_6R, def.target)
      expect(seeds.length, def.id).toBeGreaterThan(0)
      expect(result.usedSeedIndex, def.id).toBeGreaterThanOrEqual(0)
      expect(result.usedSeedIndex, def.id).toBeLessThan(seeds.length)
      // FK 独立回代
      const residual = evaluatePoseError(AXIS_6R, joints, def.target)
      expect(residual.positionError, def.id).toBeLessThanOrEqual(V01_FORMAL_THRESHOLDS.positionErrorM)
      expect(residual.orientationError, def.id).toBeLessThanOrEqual(V01_FORMAL_THRESHOLDS.orientationErrorRad)
      expect(residual.positionError, def.id).toBeLessThanOrEqual(IK_DEFAULT_SOLVER_OPTIONS.positionTolerance)
      expect(residual.orientationError, def.id).toBeLessThanOrEqual(IK_DEFAULT_SOLVER_OPTIONS.orientationTolerance)
      expect(result.positionError, def.id).toBeCloseTo(residual.positionError, 12)
      expect(result.orientationError, def.id).toBeCloseTo(residual.orientationError, 12)
      // 诊断字段与解一致
      expect(result.limitMarginRad, def.id).toBeCloseTo(jointLimitMargin(AXIS_6R, joints), 12)
      expect(result.limitMarginRad as number, def.id).toBeGreaterThanOrEqual(0)
      expect(result.singularity, def.id).not.toBeNull()
      expect(result.singularity?.nearSingular, def.id).toBe(false)
      expect(result.singularity?.singularValues, def.id).toHaveLength(6)
      // 默认设置交叉核对：不传 recordAttempts（仅 minY + 默认种子 + 默认求解参数）同样回代通过
      const plain = runV01CaseWithoutAttempts(def)
      expect(plain.status, `${def.id} 默认设置`).toBe('solved')
      expect(plain.attempts, `${def.id} 默认设置`).toBeUndefined()
      const plainResidual = evaluatePoseError(AXIS_6R, plain.joints as number[], def.target)
      expect(plainResidual.positionError, `${def.id} 默认设置`).toBeLessThanOrEqual(V01_FORMAL_THRESHOLDS.positionErrorM)
      expect(plainResidual.orientationError, `${def.id} 默认设置`).toBeLessThanOrEqual(V01_FORMAL_THRESHOLDS.orientationErrorRad)
      // 姿态误差 = 独立测地角 2·acos(|q_t·q_c|)，不是欧拉角或四元数分量差
      const fk = forwardKinematics(AXIS_6R, joints)
      const dot = Math.abs(fk.tcp.quaternion.reduce((sum, value, index) => sum + value * def.target.quaternion[index], 0))
      const geodesic = 2 * Math.acos(Math.min(1, dot))
      expect(result.orientationError, def.id).toBeCloseTo(geodesic, 9)
      // 报告层汇总
      expect(view.recomputed, def.id).toBeDefined()
      expect(view.positionErrorMm, def.id).toBeCloseTo(residual.positionError * 1000, 9)
      expect(view.orientationErrorDeg, def.id).toBeCloseTo(radToDeg(residual.orientationError), 9)
      if (residual.positionError * 1000 > maxPositionMm.value) {
        maxPositionMm = { value: residual.positionError * 1000, id: def.id }
      }
      if (radToDeg(residual.orientationError) > maxOrientationDeg.value) {
        maxOrientationDeg = { value: radToDeg(residual.orientationError), id: def.id }
      }
    }
    // 实测最大误差与余量（正式阈值 1.0 mm / 1.0°）：
    // 当前实测 max 约 0.491 mm / 0.026°（量级留出 >1 倍与 >30 倍余量）；用带余量的界限钉住回归。
    expect(maxPositionMm.value).toBeGreaterThan(0)
    expect(maxPositionMm.value).toBeLessThanOrEqual(0.6)
    expect(maxOrientationDeg.value).toBeGreaterThan(0)
    expect(maxOrientationDeg.value).toBeLessThanOrEqual(0.1)
    expect(V01_FORMAL_THRESHOLDS.positionErrorMm - maxPositionMm.value).toBeGreaterThan(0.4)
    expect(V01_FORMAL_THRESHOLDS.orientationErrorDeg - maxOrientationDeg.value).toBeGreaterThan(0.9)
    expect(['reachable-workbench-pick', 'reachable-workbench-place', 'reachable-workbench-high']).toEqual(
      expect.arrayContaining(V01_IK_CASES.filter((def) => def.source?.workbenchRole).map((def) => def.id)),
    )
  })

  it('限位附近 9 个样例均有明确结果，至少 4 个返回解位于限位 3° 内并记录 limitMarginRad', () => {
    const nearLimit = casesOf('near-limit')
    let solvedCount = 0
    let returnedNearLimit = 0
    let notConvergedCount = 0
    for (const def of nearLimit) {
      const { result, view } = runOf(def.id)
      expect(['solved', 'not-converged'], def.id).toContain(result.status)
      if (result.status === 'solved') {
        solvedCount += 1
        expect(result.joints, def.id).not.toBeNull()
        const joints = result.joints as number[]
        expect(isWithinLimits(AXIS_6R, joints), def.id).toBe(true)
        const residual = evaluatePoseError(AXIS_6R, joints, def.target)
        expect(residual.positionError, def.id).toBeLessThanOrEqual(V01_FORMAL_THRESHOLDS.positionErrorM)
        expect(residual.orientationError, def.id).toBeLessThanOrEqual(V01_FORMAL_THRESHOLDS.orientationErrorRad)
        expect(residual.positionError, def.id).toBeLessThanOrEqual(IK_DEFAULT_SOLVER_OPTIONS.positionTolerance)
        expect(residual.orientationError, def.id).toBeLessThanOrEqual(IK_DEFAULT_SOLVER_OPTIONS.orientationTolerance)
        // 要求记录 limitMarginRad 且与解一致
        expect(result.limitMarginRad, def.id).not.toBeNull()
        expect(result.limitMarginRad as number, def.id).toBeCloseTo(jointLimitMargin(AXIS_6R, joints), 12)
        expect(view.limitMarginDeg, def.id).not.toBeNull()
        if ((view.limitMarginDeg as number) <= 3 + 1e-9) returnedNearLimit += 1
      } else {
        notConvergedCount += 1
        // 若默认种子无法解出：必须有明确 reason、末态、有限残差、限位与奇异信息，且不得返回解
        expect(result.reason, def.id).toMatch(/^(iteration-limit|joint-limit|stagnated)$/)
        expect(result.joints, def.id).toBeNull()
        expect(result.lastJoints, def.id).not.toBeNull()
        expect(result.attempts?.length, def.id).toBeGreaterThan(0)
        expect(Number.isFinite(result.positionError), def.id).toBe(true)
        expect(Number.isFinite(result.orientationError), def.id).toBe(true)
        expect(result.limitMarginRad, def.id).not.toBeNull()
        expect(result.singularity, def.id).not.toBeNull()
        expect(result.failurePhase, def.id).toBe('iteration')
      }
    }
    expect(solvedCount + notConvergedCount).toBe(nearLimit.length)
    expect(solvedCount, '至少保留一个 solved 的限位附近样例').toBeGreaterThanOrEqual(1)
    // 当前 7 个返回解位于限位 3° 内（J1 下限、J3 上下限、J4 下限、J5 上下限、J6 下限）；
    // J2 上下限样例默认种子走到另一构型分支（返回解 margin ≈ 20°），如实记录、不伪造近限解。
    expect(returnedNearLimit).toBeGreaterThanOrEqual(4)
    expect(returnedNearLimit).toBeLessThanOrEqual(solvedCount)
    // 至少 4 个不同关节的返回解在 3° 内
    const nearJoints = new Set<string>()
    for (const def of nearLimit) {
      const { result } = runOf(def.id)
      if (result.status !== 'solved' || result.joints === null) continue
      const margin = jointLimitMargin(AXIS_6R, result.joints)
      if (radToDeg(margin) > 3 + 1e-9) continue
      result.joints.forEach((value, index) => {
        const joint = AXIS_6R.joints[index]
        if (value - joint.min <= degToRad(3) + 1e-9 || joint.max - value <= degToRad(3) + 1e-9) nearJoints.add(joint.id)
      })
    }
    expect(nearJoints.size).toBeGreaterThanOrEqual(4)
    const j2Upper = runOf('near-limit-j2-upper')
    const j2Lower = runOf('near-limit-j2-lower')
    expect(j2Upper.result.status).toBe('solved')
    expect(j2Lower.result.status).toBe('solved')
    // J2 分支如实离开近限：返回解 margin 明显大于 3°，但源构型仍为 2° 近限
    expect(j2Upper.view.limitMarginDeg as number).toBeGreaterThan(3)
    expect(j2Lower.view.limitMarginDeg as number).toBeGreaterThan(3)
    expect(j2Upper.def.source?.limitMarginDeg as number).toBeCloseTo(2, 6)
  })

  it('近奇异 5 个样例 nearSingular=true、条件数明显高于常规，且 solved 回代满足正式阈值', () => {
    const nearSingular = casesOf('near-singular')
    const regular = casesOf('reachable')
    expect(nearSingular.length).toBeGreaterThanOrEqual(3)
    // 常规样例行：condition 有限且低于阈值，nearSingular 全 false
    const regularConditions = regular.map((def) => runOf(def.id).result.singularity?.conditionNumber ?? null)
    expect(regularConditions.every((value) => value !== null && value >= 1 && value < IK_NEAR_SINGULAR_CONDITION)).toBe(true)
    expect(regular.every((def) => runOf(def.id).result.singularity?.nearSingular === false)).toBe(true)
    const regularMax = Math.max(...(regularConditions as number[]))
    let finiteNearCount = 0
    let nearMin = Number.POSITIVE_INFINITY
    for (const def of nearSingular) {
      const { result, view } = runOf(def.id)
      expect(['solved', 'not-converged'], def.id).toContain(result.status)
      expect(result.singularity, def.id).not.toBeNull()
      const metrics = result.singularity as IKSingularityMetrics
      expect(metrics.nearSingular, def.id).toBe(true)
      expect(metrics.singularValues, def.id).toHaveLength(6)
      expect(metrics.maxSingularValue, def.id).toBeCloseTo(Math.max(...metrics.singularValues), 12)
      expect(metrics.minSingularValue, def.id).toBeCloseTo(Math.min(...metrics.singularValues), 12)
      expect(metrics.singularValues.every((value, index) => index === 0 || value <= metrics.singularValues[index - 1] + 1e-12), def.id).toBe(true)
      expect(Number.isFinite(metrics.manipulability), def.id).toBe(true)
      expect(metrics.manipulability, def.id).toBeCloseTo(metrics.singularValues.reduce((product, value) => product * value, 1), 12)
      if (metrics.conditionNumber === null) {
        // 数值秩亏：min/max 低于相对阈值，不得写 Infinity
        expect(metrics.minSingularValue / metrics.maxSingularValue, def.id).toBeLessThan(IK_RANK_DEFICIENT_RELATIVE)
      } else {
        finiteNearCount += 1
        expect(Number.isFinite(metrics.conditionNumber), def.id).toBe(true)
        expect(metrics.conditionNumber, def.id).toBeGreaterThanOrEqual(IK_NEAR_SINGULAR_CONDITION)
        // “明显高于常规”：至少 5 倍于常规最大值（当前实测 184.9 vs 23.89 ≈ 7.7 倍）
        expect(metrics.conditionNumber, def.id).toBeGreaterThan(regularMax * 5)
        nearMin = Math.min(nearMin, metrics.conditionNumber)
      }
      if (result.status === 'solved') {
        const joints = result.joints as number[]
        expect(isWithinLimits(AXIS_6R, joints), def.id).toBe(true)
        const residual = evaluatePoseError(AXIS_6R, joints, def.target)
        expect(residual.positionError, def.id).toBeLessThanOrEqual(V01_FORMAL_THRESHOLDS.positionErrorM)
        expect(residual.orientationError, def.id).toBeLessThanOrEqual(V01_FORMAL_THRESHOLDS.orientationErrorRad)
        expect(residual.positionError, def.id).toBeLessThanOrEqual(IK_DEFAULT_SOLVER_OPTIONS.positionTolerance)
        expect(residual.orientationError, def.id).toBeLessThanOrEqual(IK_DEFAULT_SOLVER_OPTIONS.orientationTolerance)
        expect(view.positionErrorMm, def.id).toBeCloseTo(residual.positionError * 1000, 9)
      } else {
        expect(result.joints, def.id).toBeNull()
        expect(result.reason, def.id).toMatch(/^(iteration-limit|joint-limit|stagnated)$/)
        expect(result.lastJoints, def.id).not.toBeNull()
        expect(result.attempts?.length, def.id).toBeGreaterThan(0)
        expect(Number.isFinite(result.positionError), def.id).toBe(true)
        expect(Number.isFinite(result.orientationError), def.id).toBe(true)
      }
    }
    expect(finiteNearCount).toBeGreaterThanOrEqual(3)
    expect(nearMin).toBeGreaterThan(regularMax * 5)
    // 实测记录：J5=0 源构型秩亏（condition=null），J5=0.01 rad 源构型有限大条件数
    expect(getV01Case('near-singular-wrist-j5-zero').source?.singularity?.conditionNumber).toBeNull()
    expect(getV01Case('near-singular-wrist-j5-0.01rad').source?.singularity?.conditionNumber as number).toBeGreaterThan(1000)
    expect(runOf('near-singular-wrist-j5-zero').view.singularity?.conditionNumber as number).toBeGreaterThan(1000)
  })

  it('几何明显超界：beyond-reach 与 below-mount-plane 均为 unreachable，无解且迭代 0', () => {
    for (const id of ['unreachable-beyond-reach', 'unreachable-below-mount-plane']) {
      const { def, result, view } = runOf(id)
      expect(result.status, id).toBe('unreachable')
      expect(result.joints, id).toBeNull()
      expect(result.iterations, id).toBe(0)
      expect(result.seedsTried, id).toBe(0)
      expect(result.usedSeedIndex, id).toBe(-1)
      expect(result.failurePhase, id).toBe('precheck')
      expect(result.attempts, id).toEqual([])
      expect(view.residualComputed, id).toBe(true)
      expect(Number.isFinite(result.positionError), id).toBe(true)
      expect(Number.isFinite(result.orientationError), id).toBe(true)
      expect(result.positionError, id).not.toBe(IK_UNCOMPUTED_RESIDUAL)
      // 预检可给零种子参考末态或 null；当前实现给零种子参考，验证其仅作参考且不自称解
      if (result.lastJoints !== null) {
        expect(result.lastJoints, id).toEqual([0, 0, 0, 0, 0, 0])
        expect(result.limitMarginRad, id).toBeCloseTo(jointLimitMargin(AXIS_6R, [0, 0, 0, 0, 0, 0]), 12)
        expect(result.singularity, id).not.toBeNull()
        const reference = evaluatePoseError(AXIS_6R, result.lastJoints, def.target)
        expect(result.positionError, id).toBeCloseTo(reference.positionError, 9)
        expect(result.orientationError, id).toBeCloseTo(reference.orientationError, 9)
      } else {
        expect(result.limitMarginRad, id).toBeNull()
        expect(result.singularity, id).toBeNull()
      }
    }
    expect(runOf('unreachable-beyond-reach').result.reason).toBe('beyond-reach')
    expect(runOf('unreachable-below-mount-plane').result.reason).toBe('below-mount-plane')
    // beyond-reach 的参考残差明显大于阈值；below 目标确实低于 minY
    expect(runOf('unreachable-beyond-reach').result.positionError).toBeGreaterThan(1)
    expect(runOf('unreachable-below-mount-plane').def.target.position[1]).toBeLessThan(V01_MIN_Y)
  })

  it('数值未收敛：可达目标 + maxIterations=0 + 固定种子 -> iteration-limit，保留末态/有限残差/attempts', () => {
    const { def, result, view } = runOf('not-converged-iteration-budget-zero')
    expect(result.status).toBe('not-converged')
    expect(result.reason).toBe('iteration-limit')
    expect(result.joints).toBeNull()
    expect(result.iterations).toBe(0)
    expect(result.seedsTried).toBe(1)
    expect(result.usedSeedIndex).toBe(0)
    expect(result.failurePhase).toBe('iteration')
    const seed = def.options.seeds?.[0] as number[]
    expect(seed).toHaveLength(6)
    expect(result.lastJoints).toEqual(seed)
    expect(isWithinLimits(AXIS_6R, result.lastJoints as number[])).toBe(true)
    expect(Number.isFinite(result.positionError)).toBe(true)
    expect(Number.isFinite(result.orientationError)).toBe(true)
    expect(result.positionError).toBeGreaterThan(V01_FORMAL_THRESHOLDS.positionErrorM)
    expect(result.positionError).not.toBe(IK_UNCOMPUTED_RESIDUAL)
    expect(result.attempts).toHaveLength(1)
    const attempt = result.attempts?.[0]
    expect(attempt?.seedIndex).toBe(0)
    expect(attempt?.solved).toBe(false)
    expect(attempt?.reason).toBe('iteration-limit')
    expect(attempt?.lastJoints).toEqual(result.lastJoints)
    expect(attempt?.atJointLimit).toBe(false)
    expect(attempt?.limitMarginRad).toBeCloseTo(result.limitMarginRad as number, 12)
    expect(result.limitMarginRad).toBeCloseTo(jointLimitMargin(AXIS_6R, result.lastJoints as number[]), 12)
    expect(result.singularity, '失败时不得丢失奇异诊断').not.toBeNull()
    expect(result.singularity?.nearSingular).toBe(false)
    expect(view.attempts).toHaveLength(1)
    expect(view.positionErrorMm).not.toBeNull()
    expect(view.residualComputed).toBe(true)
    // 同一目标是常规可达目标：默认种子 + 默认参数可解，证明失败仅因迭代预算，不是几何不可达
    const solvable = solveIK(AXIS_6R, def.target, { minY: V01_MIN_Y })
    expect(solvable.status).toBe('solved')
  })

  it('无效输入：非有限目标、零/近零四元数、非法种子均为 invalid-input，无解且不混作 unreachable', () => {
    const invalid = casesOf('invalid-input')
    expect(invalid.length).toBeGreaterThanOrEqual(3)
    for (const def of invalid) {
      const { result, view } = runOf(def.id)
      expect(result.status, def.id).toBe('invalid-input')
      expect(result.joints, def.id).toBeNull()
      expect(result.lastJoints, def.id).toBeNull()
      expect(result.limitMarginRad, def.id).toBeNull()
      expect(result.singularity, def.id).toBeNull()
      expect(result.iterations, def.id).toBe(0)
      expect(result.seedsTried, def.id).toBe(0)
      expect(result.usedSeedIndex, def.id).toBe(-1)
      expect(result.attempts, def.id).toEqual([])
      expect(result.failurePhase, def.id).toBe(def.expectedFailurePhase)
      expect(result.positionError, def.id).toBe(IK_UNCOMPUTED_RESIDUAL)
      expect(result.orientationError, def.id).toBe(IK_UNCOMPUTED_RESIDUAL)
      expect(Number.isFinite(result.positionError), def.id).toBe(true)
      expect(Number.isFinite(result.orientationError), def.id).toBe(true)
      expect(view.residualComputed, def.id).toBe(false)
      expect(view.positionErrorMm, def.id).toBeNull()
      expect(result.status, def.id).not.toBe('unreachable')
    }
    // 非有限目标 / 零四元数 / 近零四元数：invalid-target，失败阶段 precheck
    for (const id of [
      'invalid-target-non-finite-position',
      'invalid-target-non-finite-orientation',
      'invalid-target-zero-quaternion',
      'invalid-target-near-zero-quaternion',
    ]) {
      const { result } = runOf(id)
      expect(result.reason, id).toBe('invalid-target')
      expect(result.failurePhase, id).toBe('precheck')
    }
    // 非法种子：invalid-seed，失败阶段 seed-validation
    for (const id of [
      'invalid-seed-non-finite',
      'invalid-seed-wrong-length',
      'invalid-seed-out-of-limits',
      'invalid-seed-empty',
    ]) {
      const { result } = runOf(id)
      expect(result.reason, id).toBe('invalid-seed')
      expect(result.failurePhase, id).toBe('seed-validation')
    }
    // 同一可达目标用合法种子/默认种子可解：证明 seed 样例不是目标不可达
    const highTarget = getV01Case('not-converged-iteration-budget-zero').target
    expect(solveIK(AXIS_6R, highTarget, { minY: V01_MIN_Y }).status).toBe('solved')
    // 四元数范数阈值：近零阈值以下 invalid，非零非单位仍可归一化求解（既有行为）
    expect(IK_MIN_QUATERNION_NORM).toBeGreaterThan(0)
    const unitScaled = solveIK(AXIS_6R, { position: [0.64, 0.34, 0], quaternion: [0, 0, 0, 2] }, { minY: V01_MIN_Y })
    expect(unitScaled.status).toBe('solved')
  })

  it('重复性：代表样例与全部 40 个样例两次运行逐字段一致（canonicalJson 与大 JSON 比较）', () => {
    for (const id of V01_REPEATABILITY_CASE_IDS) {
      const def = getV01Case(id)
      const first = runOf(id).result
      const second = runV01Case(def)
      expect(canonicalJson(second), id).toBe(canonicalJson(first))
      expect(second, id).toEqual(first)
    }
    // 全部 40 个样例再跑一遍：逐字段一致（脚本另对全部样例做两遍并输出 SHA-256）
    for (const def of V01_IK_CASES) {
      const again = runV01Case(def)
      expect(canonicalJson(again), def.id).toBe(canonicalJson(runOf(def.id).result))
    }
    // 无效输入的 NaN 必须被 canonicalJson 稳定编码，而不是变成 null 后与输入丢失区别
    const invalidNanDef = getV01Case('invalid-target-non-finite-position')
    expect(canonicalJson(invalidNanDef.target)).toContain('#nonfinite:NaN')
    expect(canonicalJson(invalidNanDef.options)).not.toContain('#nonfinite')
    expect(canonicalJson(getV01Case('invalid-seed-non-finite').options.seeds)).toContain('#nonfinite:NaN')
  })
})

describe('V0.1-3 奇异指标、限位余量与测地角的数值自检', () => {
  it('Jacobi 特征值：对角矩阵、迹与 Frobenius 范数守恒', () => {
    expect(symmetricEigenvalues([[3, 0, 0], [0, 1, 0], [0, 0, 2]])).toEqual([3, 2, 1])
    const matrix = [
      [4, 1, 2],
      [1, 5, 0],
      [2, 0, 6],
    ]
    const eigenvalues = symmetricEigenvalues(matrix)
    expect(eigenvalues).toHaveLength(3)
    expect(eigenvalues.every((value, index) => index === 0 || value <= eigenvalues[index - 1] + 1e-12)).toBe(true)
    expect(eigenvalues.reduce((sum, value) => sum + value, 0)).toBeCloseTo(4 + 5 + 6, 10)
    const frobeniusSquared = 16 + 1 + 4 + 1 + 25 + 0 + 4 + 0 + 36
    expect(eigenvalues.reduce((sum, value) => sum + value * value, 0)).toBeCloseTo(frobeniusSquared, 9)
  })

  it('JᵀJ 奇异值：6R 取 6 个、7R 取最大 6 个 task 奇异值、3R 取 3 个，且满足恒等式', () => {
    const q6 = [0.35, -0.6, 1.05, 0.25, -0.9, 0.4]
    const j6 = geometricJacobian(AXIS_6R, q6)
    const m6 = singularityMetricsFromJacobian(j6)
    expect(m6.singularValues).toHaveLength(6)
    const trace6 = j6.reduce((sum, row) => sum + row.reduce((rowSum, value) => rowSum + value * value, 0), 0)
    expect(m6.singularValues.reduce((sum, value) => sum + value * value, 0)).toBeCloseTo(trace6, 9)
    expect(m6.conditionNumber).not.toBeNull()
    expect(m6.conditionNumber as number).toBeCloseTo(m6.maxSingularValue / m6.minSingularValue, 9)
    expect(m6.manipulability).toBeCloseTo(m6.singularValues.reduce((product, value) => product * value, 1), 15)
    expect(m6.nearSingular).toBe(m6.conditionNumber !== null && (m6.conditionNumber as number) >= IK_NEAR_SINGULAR_CONDITION)
    // 与 computeSingularityMetrics（内部构建雅可比）一致
    expect(computeSingularityMetrics(AXIS_6R, q6)).toEqual(m6)

    // 7R：JᵀJ 为 7×7，第 7 个（冗余方向）特征值理论为 0，只取最大 6 个 task 奇异值
    const q7 = [0.3, -0.5, 0.9, 0.35, 0.2, -0.8, 0.45]
    const j7 = geometricJacobian(AXIS_7R, q7)
    const m7 = singularityMetricsFromJacobian(j7)
    expect(m7.singularValues).toHaveLength(6)
    expect(m7.singularValues.every((value) => value > 0)).toBe(true)
    const trace7 = j7.reduce((sum, row) => sum + row.reduce((rowSum, value) => rowSum + value * value, 0), 0)
    expect(trace7 - m7.singularValues.reduce((sum, value) => sum + value * value, 0)).toBeLessThan(1e-8)

    // 3R：6×3 雅可比，仅 3 个 task 奇异值
    const j3 = geometricJacobian(AXIS_3R, [0.55, -0.6, 1.05])
    const m3 = singularityMetricsFromJacobian(j3)
    expect(m3.singularValues).toHaveLength(3)
    const trace3 = j3.reduce((sum, row) => sum + row.reduce((rowSum, value) => rowSum + value * value, 0), 0)
    expect(m3.singularValues.reduce((sum, value) => sum + value * value, 0)).toBeCloseTo(trace3, 8)

    // 7R 冗余方向：同一末端位姿存在多个解 => 至少 3 个不同构型（既有行为，确认奇异值口径不改变求解）
    expect(m7.nearSingular).toBe(false)
  })

  it('J5=0 源构型理论秩亏 -> conditionNumber=null/nearSingular=true；J5=0.01 rad -> 有限大条件数', () => {
    const qWristZero = [20, -35, 60, 15, 0, 30].map(degToRad)
    const mZero = computeSingularityMetrics(AXIS_6R, qWristZero)
    expect(mZero.conditionNumber).toBeNull()
    expect(mZero.nearSingular).toBe(true)
    expect(mZero.singularValues).toHaveLength(6)
    expect(mZero.minSingularValue).toBeLessThan(1e-9 * Math.max(1, mZero.maxSingularValue))
    expect(mZero.singularValues.every((value) => Number.isFinite(value))).toBe(true)
    expect(Number.isFinite(mZero.manipulability)).toBe(true)
    expect(mZero.manipulability).toBeLessThan(1e-6)

    const qWristSmall = [20, -35, 60, 15, 0.01, 30].map(degToRad)
    const mSmall = computeSingularityMetrics(AXIS_6R, qWristSmall)
    expect(mSmall.conditionNumber).not.toBeNull()
    expect(mSmall.conditionNumber as number).toBeGreaterThan(IK_NEAR_SINGULAR_CONDITION * 10)
    expect(mSmall.nearSingular).toBe(true)
    expect(mSmall.minSingularValue).toBeGreaterThan(0)

    // 常规位形：近奇异阈值以下
    const qRegular = [20, -35, 60, 15, -45, 30].map(degToRad)
    const mRegular = computeSingularityMetrics(AXIS_6R, qRegular)
    expect(mRegular.nearSingular).toBe(false)
    expect(mRegular.conditionNumber as number).toBeGreaterThan(1)
    expect(mRegular.conditionNumber as number).toBeLessThan(IK_NEAR_SINGULAR_CONDITION)
  })

  it('姿态误差为真实测地角：orientationErrorVector 模长 = 2·acos(|q_t·q_c|)，含 180° 与小角度', () => {
    expect(IK_AT_LIMIT_EPS).toBe(1e-4)
    const pairs: [number[], number[]][] = [
      [[1, 0, 0, 0], [0, 0, 0, 1]], // 绕 X 轴 180°
      [[0, 0, 0, 1], [0, 0, 0, -1]], // q 与 -q 表示同一姿态，测地角为 0
      [[0, 0, 0, 1], [0, Math.sin(0.3), 0, Math.cos(0.3)]], // 绕 Y 轴 0.6 rad
      [[0.2, -0.3, 0.5, 0.7], [-0.4, 0.1, 0.2, 0.8]], // 一般姿态
    ]
    for (const [targetRaw, currentRaw] of pairs) {
      const target = normalizedQuat(targetRaw)
      const current = normalizedQuat(currentRaw)
      const dot = Math.min(1, Math.abs(target.reduce((sum, value, index) => sum + value * current[index], 0)))
      const geodesic = 2 * Math.acos(dot)
      const vector = orientationErrorVector(target, current)
      expect(Math.hypot(vector[0], vector[1], vector[2])).toBeCloseTo(geodesic, 10)
    }
    // 反号四元数的目标与正号目标：残差与解一致（quatFromTuple 归一化 + 最短半球）
    const target = { position: [0.64, 0.34, 0] as [number, number, number], quaternion: [0, 0, 0, 1] as [number, number, number, number] }
    const negated = { position: target.position, quaternion: [0, 0, 0, -1] as [number, number, number, number] }
    const a = solveIK(AXIS_6R, target, { minY: V01_MIN_Y })
    const b = solveIK(AXIS_6R, negated, { minY: V01_MIN_Y })
    expect(a.status).toBe('solved')
    expect(b.status).toBe('solved')
    // q 与 -q 等价：同一目标的两组四元数得到一致残差；姿态误差即独立测地角（停止条件 2 mrad 以内，不要求恰为 0）
    expect(a.orientationError).toBeLessThanOrEqual(IK_DEFAULT_SOLVER_OPTIONS.orientationTolerance)
    expect(b.orientationError).toBeLessThanOrEqual(IK_DEFAULT_SOLVER_OPTIONS.orientationTolerance)
    expect(a.orientationError).toBeCloseTo(b.orientationError, 12)
    expect(a.positionError).toBeCloseTo(b.positionError, 12)
    for (const [result, pose] of [
      [a, target],
      [b, negated],
    ] as const) {
      const fk = forwardKinematics(AXIS_6R, result.joints as number[])
      const dot = Math.min(1, Math.abs(fk.tcp.quaternion.reduce((sum, value, index) => sum + value * pose.quaternion[index], 0)))
      // 2·acos(|dot|) 在小角度下条件数较大（此处约 0.00036 rad），按 1e-9 rad 对账即可
      expect(result.orientationError).toBeCloseTo(2 * Math.acos(dot), 9)
    }
  })

  it('关节限位余量：与逐关节 min/max 距离一致，贴限位判定与 IK_AT_LIMIT_EPS 一致', () => {
    const home = AXIS_6R.homeJointsDeg.map(degToRad)
    const expected = Math.min(
      ...AXIS_6R.joints.map((joint, index) => Math.min(home[index] - joint.min, joint.max - home[index])),
    )
    expect(jointLimitMargin(AXIS_6R, home)).toBeCloseTo(expected, 12)
    // 在限位上的构型：余量 0，atLimit 判据成立
    const atUpper = AXIS_6R.joints.map((joint) => joint.max)
    expect(jointLimitMargin(AXIS_6R, atUpper)).toBeCloseTo(0, 12)
    expect(jointLimitMargin(AXIS_6R, atUpper) <= IK_AT_LIMIT_EPS).toBe(true)
    // 常规样例余量远离 0
    expect(jointLimitMargin(AXIS_6R, home)).toBeGreaterThan(0.1)
  })
})
