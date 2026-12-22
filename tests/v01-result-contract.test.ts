import { describe, expect, it } from 'vitest'
import {
  createAssetInstance,
  createInitialWorkcellState,
  getCellForWidth,
  yawQuaternion,
  type WorkcellState,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose, type CellDefinition } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import type { CompiledSequence } from '../src/domain/motion'
import { AXIS_6R, HOME_JOINTS_DEG } from '../src/domain/robot'
import { planWorkcellMotion, validateCompiledSequence, type PlanResult } from '../src/simulation/planner'
import {
  classifyEvaluation,
  createEvaluation,
  createTruncatedDiagnosticFixture,
  findNonFiniteNumbers,
  hashCandidateEvidence,
  hashCompiledSequence,
  notValidatedRecord,
  validateEvaluationInvariants,
  type CandidateEvaluation,
  type CandidateRecord,
  type ValidationRecord,
} from '../src/simulation/resultContract'
import { candidateFromPlanResult, candidateIdForSequence, simulate, type SimulationScenario } from '../src/simulation/simulate'

/**
 * V0.1-6 受控样例与契约门禁。
 * 所有“受控样例”都由真实 planner / validateCompiledSequence / simulate 运行得到；
 * 只有“门禁”组直接构造非法组合（明确标为 contract probe），用来证明许可不可绕过。
 * 重资源样例（默认 6R 规划）在文件内缓存共享；不要在此文件跑全量矩阵。
 */

const home = HOME_JOINTS_DEG.map(degToRad)
const initialState = createInitialWorkcellState(WORKCELL)
const restPlaced = getWorkpieceRestPose(WORKCELL).placed
const defaultTarget = (): { position: Vec3; quaternion: Quat } => ({
  position: [...restPlaced] as Vec3,
  quaternion: yawQuaternion(degToRad(WORKCELL.target.yawDeg)),
})

function scenarioOf(
  state: WorkcellState,
  cell: CellDefinition = WORKCELL,
  target: { position: Vec3; quaternion: Quat } = defaultTarget(),
): SimulationScenario {
  return {
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: state.activeWorkpieceId ?? '',
    target,
  }
}

function requestOf(
  state: WorkcellState,
  options: {
    cell?: CellDefinition
    target?: { position: Vec3; quaternion: Quat }
    searchBudget?: { approach?: number; transit?: number; return?: number }
    ikMaxIterations?: number
    startJoints?: readonly number[]
  } = {},
) {
  return {
    robot: AXIS_6R,
    cell: options.cell ?? WORKCELL,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: state.activeWorkpieceId ?? '',
    target: options.target ?? defaultTarget(),
    startJoints: options.startJoints ?? home,
    homeJoints: home,
    ...(options.searchBudget ? { searchBudget: options.searchBudget } : {}),
    ...(options.ikMaxIterations !== undefined ? { ikMaxIterations: options.ikMaxIterations } : {}),
  }
}

function expectOk(result: PlanResult): asserts result is Extract<PlanResult, { ok: true }> {
  if (!result.ok) throw new Error(`planner failed: ${result.error.code} ${result.error.detail}`)
}

function expectJsonRoundtrip(value: unknown): void {
  const text = JSON.stringify(value)
  expect(typeof text).toBe('string')
  expect(findNonFiniteNumbers(value)).toEqual([])
  // JSON 丢弃 undefined 字段会让两轮序列化结果一致但丢证据；这里同时检查不存在 undefined 叶子。
  expect(findUndefinedLeaves(value)).toEqual([])
  expect(JSON.stringify(JSON.parse(text))).toBe(text)
}

function findUndefinedLeaves(value: unknown, path = '$'): string[] {
  if (value === undefined) return [path]
  if (Array.isArray(value)) return value.flatMap((item, index) => findUndefinedLeaves(item, `${path}[${index}]`))
  if (value && typeof value === 'object') {
    return Object.entries(value as Record<string, unknown>).flatMap(([key, item]) => findUndefinedLeaves(item, `${path}.${key}`))
  }
  return []
}

function expectValidEvaluation(evaluation: CandidateEvaluation): void {
  const invariants = validateEvaluationInvariants(evaluation)
  expect(invariants.issues, JSON.stringify(invariants.issues)).toEqual([])
  expect(invariants.ok).toBe(true)
  expect(evaluation.issues).toEqual([])
  expectJsonRoundtrip(evaluation)
}

/** 默认场景 6R 完整规划：文件内缓存，供 normal / collision / partial / gate 共享。 */
let normalCache: {
  result: Extract<PlanResult, { ok: true }>
  evaluation: CandidateEvaluation
  sequenceBefore: string
} | null = null

function normalCase(): NonNullable<typeof normalCache> {
  if (!normalCache) {
    const result = planWorkcellMotion(requestOf(initialState))
    expectOk(result)
    const sequenceBefore = JSON.stringify(result.sequence)
    const evaluation = simulate(result, { robot: AXIS_6R }, scenarioOf(initialState), {
      source: 'auto-planner',
      provenance: {
        origin: 'planWorkcellMotion（自动规划器）成功返回',
        construction: 'V0.1-6 受控样例：默认 6R 场景真实规划成功，未修改候选样本。',
      },
    })
    normalCache = { result, evaluation, sequenceBefore }
  }
  return normalCache
}

/** 默认场景 6R 规划 + 仅校验场景额外加入 O-02 高塔（tower）：真实完整候选 + 真实碰撞验证失败。 */
let collisionCache: { evaluation: CandidateEvaluation; towerId: string; sequenceBefore: string } | null = null

function collisionCase(): NonNullable<typeof collisionCache> {
  if (!collisionCache) {
    const normal = normalCase()
    const state = structuredClone(initialState)
    const tower = createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0])
    state.obstacles.push(tower)
    const scenario = scenarioOf(state)
    const evaluation = simulate(normal.evaluation.candidate, { robot: AXIS_6R }, scenario, {
      provenance: undefined,
    })
    collisionCache = {
      evaluation,
      towerId: tower.id,
      sequenceBefore: normal.sequenceBefore,
    }
  }
  return collisionCache
}

describe('V0.1-6 受控样例：真实算法结果与结果契约', () => {
  it('正常完整候选：默认 6R 规划成功 → complete + passed + permit=true + full-candidate 回放', () => {
    const { result, evaluation, sequenceBefore } = normalCase()
    const candidate = evaluation.candidate
    const validation = evaluation.validation

    expect(result.ok).toBe(true)
    expect(candidate.source).toBe('auto-planner')
    expect(candidate.generation).toBe('complete')
    expect(candidate.id).toBe(candidateIdForSequence(result.sequence, 'auto-planner'))
    // PlanResult → CandidateRecord 转换与 simulate(PlanResult) 产生同一候选身份/完整序列。
    const converted = candidateFromPlanResult(result)
    expect(converted.generation).toBe('complete')
    expect(converted.id).toBe(candidate.id)
    expect(converted.sequence?.samples.length).toBe(result.sequence.samples.length)
    expect(converted.sequence).toBe(result.sequence)
    expect(candidate.provenance.modifiedAfterGeneration).toBe(false)
    expect(candidate.sequence).not.toBeNull()
    expect(candidate.sequence?.samples.length).toBe(result.sequence.samples.length)
    expect(candidate.sequence?.samples.length).toBeGreaterThan(400)
    expect(candidate.partial).toBeNull()
    expect(candidate.failure).toBeNull()

    // 验证记录来自真实 validateCompiledSequence，检查配置与计数齐备。
    expect(validation.candidateId).toBe(candidate.id)
    expect(validation.status).toBe('passed')
    expect(validation.samples).toBe(candidate.sequence?.samples.length)
    expect(validation.substeps).toBeGreaterThanOrEqual(validation.samples - 1)
    expect(validation.violations).toEqual([])
    expect(validation.events).toEqual([])
    expect(validation.checks).not.toBeNull()
    expect(validation.checks?.validator).toBe('validateCompiledSequence')
    expect(validation.checks?.robotId).toBe(AXIS_6R.id)
    expect(validation.checks?.samplesChecked).toBe(validation.samples)
    expect(validation.checks?.substepsChecked).toBe(validation.substeps)
    expect(validation.checks?.midpointChecks).toBe(true)
    expect(validation.checks?.adaptiveSubsteps).toBe(true)
    expect(validation.checks?.maxSubstepAngleRad).toBe(0.006)
    expect(validation.checks?.maxSubstepLinearM).toBe(0.006)
    expect(validation.checks?.contactToleranceM).toBe(0.0008)
    expect(validation.checks?.collisionModel).toContain('GJK')
    expect(validation.checks?.jointLimitsChecked).toBe(true)
    expect(validation.checks?.activeWorkpieceId).toBe('P-01')

    // 四层结果分离 + 许可/回放。
    expect(evaluation.permit.normalExecution).toBe(true)
    expect(evaluation.permit.reason).toContain('完整生成且约束验证通过')
    expect(evaluation.replay.eligibility).toBe('full-candidate')
    expect(evaluation.replay.eligibility).not.toBe('none')
    expect(classifyEvaluation(evaluation)).toEqual({ category: null, phase: null, reason: null, source: 'none' })
    expectValidEvaluation(evaluation)

    // 哈希确定、候选样本数/哈希对应；验证器不得修改候选（与模拟前原始序列逐字节一致）。
    expect(hashCandidateEvidence(candidate)).toBe(hashCompiledSequence(result.sequence))
    expect(JSON.stringify(result.sequence)).toBe(sequenceBefore)
    expect(JSON.stringify(evaluation.candidate.sequence)).toBe(sequenceBefore)
    expect(JSON.stringify(candidate.sequence?.samples.map((sample) => sample.joints))).toBe(
      JSON.stringify(result.sequence.samples.map((sample) => sample.joints)),
    )
  }, 120000)

  it('已知碰撞完整候选：候选由真实规划器生成，加入高塔后真实校验失败 → 保留完整原候选与全部 violations/可定位事件', () => {
    const normal = normalCase()
    const { evaluation, towerId, sequenceBefore } = collisionCase()
    const candidate = evaluation.candidate
    const validation = evaluation.validation

    // 候选未被丢弃、未被修改：完整 sequence 与非零样本仍在，且与规划成功时逐字节一致。
    expect(candidate.generation).toBe('complete')
    expect(candidate.source).toBe('auto-planner')
    expect(candidate.sequence).not.toBeNull()
    expect(candidate.sequence?.samples.length).toBeGreaterThan(400)
    expect(JSON.stringify(candidate.sequence)).toBe(sequenceBefore)
    expect(JSON.stringify(candidate.sequence)).toBe(JSON.stringify(normal.result.sequence))
    expect(candidate.sequence?.diagnostics.validated).toBe(true) // 基线场景内部校验的历史标记，非本验证场景的结论

    // 验证失败：不是“丢弃候选”，也不能正常执行；完整原候选允许诊断回放。
    expect(validation.status).toBe('failed')
    expect(validation.candidateId).toBe(candidate.id)
    expect(validation.samples).toBe(candidate.sequence?.samples.length)
    expect(validation.substeps).toBe(0) // 样本级命中后沿用既有语义不继续子步细扫；checks.notes 披露
    expect(validation.checks?.samplesChecked).toBe(candidate.sequence?.samples.length)
    expect(validation.checks?.substepsChecked).toBe(0)
    expect(validation.checks?.midpointChecks).toBe(false)
    expect(validation.checks?.notes.join(' ')).toContain('样本级违反')
    expect(validation.checks?.assetIds).toContain(towerId)
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.permit.reason).toContain('验证失败')
    expect(evaluation.replay.eligibility).toBe('full-candidate')
    expect(classifyEvaluation(evaluation)).toMatchObject({
      category: 'candidate-validation-failed',
      phase: 'candidate-validation',
      source: 'validation',
    })
    expectValidEvaluation(evaluation)

    // 不再只有 15 条截断字符串：结构化 violations 多于 15 条、可定位对象对/样本/时间/stepId/phase。
    expect(validation.failures.length).toBeLessThanOrEqual(15)
    expect(validation.violations.length).toBeGreaterThan(15)
    expect(validation.events.length).toBeGreaterThan(0)
    expect(validation.checks?.notes.join(' ')).toContain('legacy failures 仅保留前 15 条')
    const towerViolations = validation.violations.filter((violation) => violation.targetId === towerId)
    expect(towerViolations.length).toBeGreaterThan(0)
    expect(towerViolations.length).toBe(validation.violations.length) // 全部命中均来自新增高塔
    for (const violation of validation.violations) {
      expect(violation.code).toBe('collision')
      expect(typeof violation.source).toBe('string')
      expect(violation.targetId).toBe(towerId)
      // 机械臂/夹爪/夹持物对同一新增高塔的命中：targetKind 为 asset（机械臂/夹爪）或 carried（夹持物 P-01）。
      expect(['asset', 'carried']).toContain(violation.targetKind)
      expect(violation.diagnostic).toContain(`${violation.source}×${towerId} (${violation.targetKind})`)
      expect(Number.isFinite(violation.time)).toBe(true)
      expect(Number.isFinite(violation.intervalStartTime)).toBe(true)
      expect(Number.isFinite(violation.intervalEndTime)).toBe(true)
      expect(violation.intervalEndTime).toBeGreaterThanOrEqual(violation.intervalStartTime)
      expect(violation.stepId).toMatch(/^step-\d\d$/)
      expect([4, 5]).toContain(violation.stepIndex) // step-05 / step-06 转运段
      expect(violation.phase).toBe('transport')
      expect(violation.validationPhase).toBe('carry')
      expect(['sample', 'substep'].includes(violation.substep === null ? 'sample' : 'substep')).toBe(true)
      expect(Number.isInteger(violation.sampleIndex)).toBe(true)
      expect(violation.diagnostic).toContain(`${violation.source}×${violation.targetId}`)
      expect(violation.diagnostic).toContain(towerId)
      if (violation.substep !== null) {
        expect(violation.substep).toBeGreaterThanOrEqual(1)
        expect(violation.substeps).not.toBeNull()
        expect(violation.ratio).not.toBeNull()
      }
    }
    // 至少一条样本级 violation 的 sampleIndex 落在原候选样本范围内；且事件给出首末样本/time 区间。
    const sampleLevel = validation.violations.filter((violation) => violation.substep === null)
    expect(sampleLevel.length).toBeGreaterThan(15)
    expect(sampleLevel.every((violation) => violation.sampleIndex !== null && violation.sampleIndex < candidate.sequence!.samples.length)).toBe(true)
    const firstCollisionSample = sampleLevel[0]
    expect(candidate.sequence?.samples[firstCollisionSample.sampleIndex as number].stepIndex).toBe(firstCollisionSample.stepIndex)
    expect(candidate.sequence?.samples[firstCollisionSample.sampleIndex as number].time).toBeCloseTo(firstCollisionSample.time, 12)

    const towerEvents = validation.events.filter((event) => event.targetId === towerId)
    expect(towerEvents.length).toBeGreaterThan(0)
    for (const event of towerEvents) {
      expect(event.kind).toBe('collision')
      expect(event.targetId).toBe(towerId)
      expect(event.sampleKind).toBe('sample')
      expect(event.firstTime).toBeLessThanOrEqual(event.lastTime)
      expect(event.violationCount).toBeGreaterThanOrEqual(1)
      expect(event.label).toContain(towerId)
      expect(event.stepId).toMatch(/^step-\d\d$/)
      expect(event.note).toContain('不代表连续时间精确起止')
      expect(event.fromSampleIndex).not.toBeNull()
      expect(event.toSampleIndex).not.toBeNull()
    }
    // 最早事件的首样本与对应 violation 首样本一致；连续样本的 violationCount 与匹配 violations 数一致。
    const sortedTowerViolations = towerViolations
      .slice()
      .sort((a, b) => (a.sampleIndex ?? -1) - (b.sampleIndex ?? -1) || (a.substep ?? 0) - (b.substep ?? 0))
    const earliest = towerEvents[0]
    expect(earliest.fromSampleIndex).toBe(sortedTowerViolations[0].sampleIndex)
    const matched = towerViolations.filter(
      (violation) =>
        violation.stepId === earliest.stepId &&
        violation.source === earliest.source &&
        violation.targetId === earliest.targetId &&
        (violation.sampleIndex ?? -1) >= (earliest.fromSampleIndex ?? -1) &&
        (violation.sampleIndex ?? -1) <= (earliest.toSampleIndex ?? -1),
    )
    expect(matched.length).toBe(earliest.violationCount)
  }, 120000)

  it('输入无效：错误 startJoints / NaN 目标 / 非法预算都明确返回 input-invalid，不生成任何轨迹', () => {
    const wrongStart = planWorkcellMotion(requestOf(initialState, { startJoints: [0, 0, 0] }))
    expect(wrongStart.ok).toBe(false)
    if (wrongStart.ok) return
    expect(wrongStart.error.code).toBe('invalid-start')
    expect(wrongStart.error.diagnostics?.category).toBe('input-invalid')
    expect(wrongStart.error.diagnostics?.phase).toBe('input')
    expect(wrongStart.error.diagnostics?.reason).toBe('invalid-start-joints')
    expect(wrongStart.error.candidate).toBeUndefined()
    const wrongStartEval = simulate(wrongStart, { robot: AXIS_6R }, scenarioOf(initialState))
    expect(wrongStartEval.candidate.generation).toBe('none')
    expect(wrongStartEval.candidate.sequence).toBeNull()
    expect(wrongStartEval.candidate.partial).toBeNull()
    expect(wrongStartEval.validation.status).toBe('not-validated')
    expect(wrongStartEval.permit.normalExecution).toBe(false)
    expect(wrongStartEval.replay.eligibility).toBe('none')
    expect(classifyEvaluation(wrongStartEval).category).toBe('input-invalid')
    expectValidEvaluation(wrongStartEval)

    // NaN 目标：非有限数值进入输入校验，错误信息与正式分类不依赖 JSON 序列化。
    const nanTarget = { position: [Number.NaN, 0.886, 0.36] as Vec3, quaternion: yawQuaternion(0) }
    const nanResult = planWorkcellMotion(requestOf(initialState, { target: nanTarget }))
    expect(nanResult.ok).toBe(false)
    if (!nanResult.ok) {
      expect(nanResult.error.code).toBe('invalid-target')
      expect(nanResult.error.diagnostics?.category).toBe('input-invalid')
      expect(nanResult.error.diagnostics?.reason).toBe('non-finite-target')
    }
    const nanEval = simulate(nanResult, { robot: AXIS_6R }, scenarioOf(initialState))
    expect(nanEval.candidate.generation).toBe('none')
    expect(nanEval.candidate.sequence).toBeNull()
    expect(nanEval.permit.normalExecution).toBe(false)
    expect(nanEval.replay.eligibility).toBe('none')
    expectValidEvaluation(nanEval)

    // 非法预算不得被静默替换为默认值。
    for (const bad of [{ transit: -1 }, { approach: Number.NaN }, { return: 1.5 }]) {
      const badResult = planWorkcellMotion(requestOf(initialState, { searchBudget: bad }))
      expect(badResult.ok).toBe(false)
      if (badResult.ok) continue
      expect(badResult.error.code).toBe('invalid-start')
      expect(badResult.error.diagnostics?.category).toBe('input-invalid')
      expect(badResult.error.diagnostics?.stage).toBe('config')
      expect(badResult.error.diagnostics?.reason).toMatch(/^invalid-search-budget-/)
      expect(badResult.error.diagnostics?.notes.join(' ')).toContain('非法预算不会被静默替换')
    }
    const badIk = planWorkcellMotion(requestOf(initialState, { ikMaxIterations: -1 }))
    expect(badIk.ok).toBe(false)
    if (!badIk.ok) {
      expect(badIk.error.diagnostics?.category).toBe('input-invalid')
      expect(badIk.error.diagnostics?.reason).toBe('invalid-ik-max-iterations')
    }

    // 缺失输入：统一入口也必须给出无许可、无回放的评估，不伪造任何候选。
    const missing = simulate(null, { robot: AXIS_6R }, scenarioOf(initialState))
    expect(missing.candidate.generation).toBe('none')
    expect(missing.candidate.sequence).toBeNull()
    expect(missing.permit.normalExecution).toBe(false)
    expect(missing.replay.eligibility).toBe('none')
    expectValidEvaluation(missing)
  }, 20000)

  it('几何不可达：moved conveyor far target → 解析臂展上界证明，legacy 粗码仍为 place-unreachable', () => {
    const movedCell = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [-0.08, 0.2] })
    const movedState = createInitialWorkcellState(movedCell)
    const movedTarget = {
      position: [0.2, 0.886, 0.56] as Vec3,
      quaternion: yawQuaternion(degToRad(-31.6)),
    }
    const result = planWorkcellMotion(requestOf(movedState, { cell: movedCell, target: movedTarget }))
    expect(result.ok).toBe(false)
    if (result.ok) return
    const failure = result.error
    const diagnostics = failure.diagnostics

    // legacy 粗码保持不变；正式分类来自解析臂展上界证据，而不是“9 个种子没收敛”。
    expect(failure.code).toBe('place-unreachable')
    expect(failure.candidate).toBeUndefined()
    expect(failure.validation).toBeUndefined()
    expect(diagnostics).toBeDefined()
    expect(diagnostics?.category).toBe('geometric-unreachable')
    expect(diagnostics?.phase).toBe('ik-solve')
    expect(diagnostics?.reason).toBe('shoulder-to-wrist-center-upper-bound-exceeded')
    expect(diagnostics?.geometric).not.toBeNull()
    const geometric = diagnostics?.geometric
    expect(geometric?.kind).toBe('shoulder-to-wrist-center-upper-bound')
    expect(geometric?.basis).toBe('analytic-upper-bound')
    expect(geometric?.robotId).toBe(AXIS_6R.id)
    expect(geometric?.requiredReachM).toBeGreaterThan(geometric?.maxReachM as number)
    expect(geometric?.maxReachM).toBeCloseTo(0.88, 9) // |J3.offset|0.41 + |J4.offset|0.355 + |J5.offset|0.115
    expect(geometric?.marginM).toBeGreaterThan(0.05)
    expect(geometric?.marginM).toBeCloseTo((geometric?.requiredReachM as number) - (geometric?.maxReachM as number), 12)
    expect(geometric?.wristCenterBaseFrame.every((value) => Number.isFinite(value))).toBe(true)
    expect(geometric?.formula).toContain('J5')
    expect(diagnostics?.wording).toContain('几何不可达')
    expect(diagnostics?.wording).toContain('解析')
    expect(failure.detail).toContain('解析臂展上界')

    // 同时保留真实 IK 末态：有限种子确实只是 not-converged，不能拿它当不可达依据。
    expect(diagnostics?.ik).not.toBeNull()
    expect(diagnostics?.ik?.status).toBe('not-converged')
    expect(diagnostics?.ik?.reason).toBe('stagnated')
    expect(diagnostics?.ik?.iterations).not.toBeNull()
    expect(diagnostics?.ik?.positionError).not.toBeNull()
    expect(diagnostics?.ik?.orientationError).not.toBeNull()
    expect(diagnostics?.ik?.seedsTried).toBeGreaterThan(0)
    expect(Array.isArray(diagnostics?.ik?.lastJoints)).toBe(true)
    expect(diagnostics?.ik?.lastJoints?.length).toBe(6)
    expect(diagnostics?.ik?.maxIterations).toBe(180)
    expect(diagnostics?.ikAttempts).not.toBeNull()
    expect(diagnostics?.ikAttempts?.total).toBeGreaterThan(0)
    expect(diagnostics?.ikAttempts?.byStatusReason.some((item) => item.status === 'not-converged')).toBe(true)
    expect(diagnostics?.notes.join(' ')).toContain('解析臂展上界')
    expect(diagnostics?.relatedObjects.some((obj) => obj.role === 'active-workpiece' && obj.id === 'P-01')).toBe(true)

    const evaluation = simulate(result, { robot: AXIS_6R }, scenarioOf(movedState, movedCell, movedTarget))
    expect(evaluation.candidate.generation).toBe('none')
    expect(evaluation.candidate.sequence).toBeNull()
    expect(evaluation.candidate.partial).toBeNull()
    expect(evaluation.validation.status).toBe('not-validated')
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('none')
    expect(classifyEvaluation(evaluation)).toMatchObject({
      category: 'geometric-unreachable',
      phase: 'ik-solve',
      source: 'generation-failure',
    })
    expectValidEvaluation(evaluation)
  }, 90000)

  it('IK 未收敛：默认场景 + ikMaxIterations=0 → iteration-limit 证据 + lastJoints/残差/种子/预算，不写不可达', () => {
    const result = planWorkcellMotion(requestOf(initialState, { ikMaxIterations: 0 }))
    expect(result.ok).toBe(false)
    if (result.ok) return
    const failure = result.error
    const diagnostics = failure.diagnostics
    expect(failure.code).toBe('pick-unreachable')
    expect(failure.candidate).toBeUndefined()
    expect(diagnostics?.category).toBe('ik-not-converged')
    expect(diagnostics?.phase).toBe('ik-solve')
    expect(diagnostics?.reason).toBe('ik-iteration-limit')
    expect(diagnostics?.geometric).toBeNull()
    expect(diagnostics?.search).toBeNull()
    expect(diagnostics?.convergedButBlocked).toBe(0)
    expect(diagnostics?.rejectedCandidates).toEqual([])

    const ik = diagnostics?.ik
    expect(ik).toBeDefined()
    expect(ik?.status).toBe('not-converged')
    expect(ik?.reason).toBe('iteration-limit')
    expect(ik?.outcome).toBe('not-converged')
    expect(ik?.iterations).toBe(0)
    expect(ik?.maxIterations).toBe(0)
    expect(ik?.seedsTried).toBeGreaterThan(0)
    expect(ik?.seedCount).toBeGreaterThan(0)
    expect(ik?.usedSeedIndex).not.toBeNull()
    expect(ik?.positionError).toBeGreaterThan(0)
    expect(ik?.positionError).toBeLessThan(1)
    expect(ik?.orientationError).not.toBeNull()
    expect(ik?.lastJoints).not.toBeNull()
    expect(ik?.lastJoints?.length).toBe(6)
    expect(ik?.lastJoints?.every((value) => Number.isFinite(value))).toBe(true)
    // 并行中的 kinematics 已提供 lastJoints 时读 IKResult；未落盘时以 0 次迭代的 clamp(seed) 兜底。
    expect(['ik-result', 'clamped-seed-at-zero-iterations']).toContain(ik?.lastJointsSource)
    expect(diagnostics?.ikAttempts).not.toBeNull()
    expect(diagnostics?.ikAttempts?.total).toBe(5) // 5 个取件接近高度
    expect(diagnostics?.ikAttempts?.maxIterations).toBe(0)
    expect(diagnostics?.ikAttempts?.byStatusReason).toEqual([
      { status: 'not-converged', reason: 'iteration-limit', count: 5 },
    ])

    // 措辞边界：只写“当前规划条件下未找到”，不写不可达/不存在。
    expect(diagnostics?.wording).toContain('当前规划条件下未找到')
    expect(diagnostics?.wording).not.toMatch(/不可达|不存在/)
    expect(failure.detail).toContain('当前规划条件下未找到')
    expect(failure.detail).not.toMatch(/不可达|不存在/)
    expect(failure.detail).toContain('最大迭代 0')

    const evaluation = simulate(result, { robot: AXIS_6R }, scenarioOf(initialState))
    expect(evaluation.candidate.generation).toBe('none')
    expect(evaluation.candidate.sequence).toBeNull()
    expect(evaluation.candidate.partial).toBeNull()
    expect(evaluation.candidate.failure?.category).toBe('ik-not-converged')
    expect(evaluation.validation.status).toBe('not-validated')
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('none')
    expect(classifyEvaluation(evaluation).category).toBe('ik-not-converged')
    expectValidEvaluation(evaluation)
  }, 30000)

  it('搜索预算耗尽：高塔阻断 + 经安全位绕行也被阻断，transit=1 → search-budget-exhausted（不是碰撞事件、不是无解证明）', () => {
    // 原始 tower 固定场景在 viaHome 确定性绕行下不会消耗 RRT 迭代（transit=0/1 仍成功）。
    // 因此在同一场景再固定加入第二座 O-03 高塔，阻断“经安全位”的转运绕行，使转运搜索真正依赖 RRT-Connect。
    const state = structuredClone(initialState)
    const tower1 = createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0])
    const tower2 = createAssetInstance('tower', 3, [0.4, 1.103, 0.198])
    state.obstacles.push(tower1, tower2)
    const scenario = scenarioOf(state)
    const result = planWorkcellMotion(requestOf(state, { searchBudget: { transit: 1 } }))
    expect(result.ok).toBe(false)
    if (result.ok) return
    const failure = result.error
    const diagnostics = failure.diagnostics

    expect(failure.code).toBe('path-blocked')
    expect(failure.stage).toBe('carry-transit')
    expect(failure.candidate).toBeUndefined()
    expect(failure.validation).toBeUndefined()
    expect(diagnostics?.category).toBe('search-budget-exhausted')
    expect(diagnostics?.phase).toBe('path-search')
    expect(diagnostics?.reason).toBe('rrt-budget-exhausted')
    expect(diagnostics?.ik).toBeNull()
    expect(diagnostics?.geometric).toBeNull()
    expect(diagnostics?.rejectedCandidates).toEqual([])

    const search = diagnostics?.search
    expect(search).not.toBeNull()
    expect(search?.stage).toBe('carry-transit')
    expect(search?.route).toBe('transit')
    expect(search?.algorithm).toBe('RRT-Connect')
    expect(search?.seed).toBe(0x5eed6a1b)
    expect(search?.seedHex).toBe('0x5eed6a1b')
    expect(search?.configuredBudget).toBe(1)
    expect(search?.actualIterations).toBe(1)
    expect(search?.outcome).toBe('budget-exhausted')
    expect(search?.budgetExhausted).toBe(true)
    expect(search?.directPathAvailable).toBe(false)
    expect(search?.viaHomeRequested).toBe(true)
    expect(search?.viaHomeAvailable).toBe(false)
    expect(search?.nodesTreeA).toBeGreaterThanOrEqual(1)
    expect(search?.nodesTreeB).toBeGreaterThanOrEqual(1)
    expect(search?.note).toContain('未找到')
    // 搜索尝试记录：第一段直接路径成功且 0 次 RRT 迭代；第二段在预算 1 处耗尽。
    expect(diagnostics?.searchAttempts.length).toBe(2)
    expect(diagnostics?.searchAttempts[0]).toMatchObject({
      stage: 'start-to-pick',
      route: 'approach',
      outcome: 'direct-path',
      actualIterations: 0,
      configuredBudget: 1500,
    })
    expect(diagnostics?.searchAttempts[1]).toMatchObject({
      stage: 'carry-transit',
      outcome: 'budget-exhausted',
      actualIterations: 1,
    })

    // 只写“当前规划条件下未找到”；不是碰撞事件（没有 violations），也不是无解证明。
    expect(diagnostics?.wording).toContain('当前规划条件下未找到')
    expect(diagnostics?.wording).not.toMatch(/不可达|不存在/)
    expect(failure.detail).toContain('当前规划条件下未找到')
    expect(failure.detail).not.toMatch(/不可达|不存在/)
    expect(failure.detail).toContain('RRT-Connect')
    expect(failure.detail).toContain('0x5eed6a1b')
    expect(diagnostics?.relatedObjects.some((obj) => obj.id === tower2.id)).toBe(true)

    const evaluation = simulate(result, { robot: AXIS_6R }, scenario)
    expect(evaluation.candidate.generation).toBe('none')
    expect(evaluation.candidate.sequence).toBeNull()
    expect(evaluation.candidate.partial).toBeNull()
    expect(evaluation.validation.status).toBe('not-validated')
    expect(evaluation.validation.violations).toEqual([]) // 规划搜索失败不会被写成一条碰撞事件
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('none')
    expect(classifyEvaluation(evaluation)).toMatchObject({
      category: 'search-budget-exhausted',
      phase: 'path-search',
      source: 'generation-failure',
    })
    // 不把“没有完整候选”的求解诊断混入最终方案事件 / 碰撞事件。
    expect(evaluation.candidate.failure?.search?.outcome).toBe('budget-exhausted')
    expectValidEvaluation(evaluation)
  }, 60000)

  it('预算对照：原始 tower 固定场景 + transit=1 仍由 viaHome 安全位绕行成功（不消耗 RRT 迭代）', () => {
    // 这是为什么 search-budget-exhausted 样例需要第二座固定塔：原始 tower 场景实测不触发 RRT 预算瓶颈。
    const state = structuredClone(initialState)
    state.obstacles.push(createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0]))
    const result = planWorkcellMotion(requestOf(state, { searchBudget: { transit: 1 } }))
    expectOk(result)
    expect(result.sequence.samples.length).toBeGreaterThan(400)
    const transitBWaypoints = result.sequence.steps[5].waypoints ?? []
    expect(transitBWaypoints.length).toBeGreaterThan(2) // step-06 路点包含安全位 home
    expect(transitBWaypoints.some((point) => point.every((value, index) => Math.abs(value - home[index]) < 1e-9))).toBe(true)
    expect(result.sequence.diagnostics.validated).toBe(true) // 场景可解且内部校验通过，不是“无解场景”
  }, 120000)

  it('IK 收敛但被碰撞排除：moved bin [-0.2,0.2] → ik-collision-blocked，带被拒对象对与候选数', () => {
    const binCell = getCellForWidth(WORKCELL, 2.4, { binOffset: [-0.2, 0.2] })
    const binState = createInitialWorkcellState(binCell)
    const binTarget = {
      position: [0.2, 0.886, 0.36] as Vec3,
      quaternion: yawQuaternion(degToRad(-19.8)),
    }
    const result = planWorkcellMotion(requestOf(binState, { cell: binCell, target: binTarget }))
    expect(result.ok).toBe(false)
    if (result.ok) return
    const failure = result.error
    const diagnostics = failure.diagnostics
    expect(failure.code).toBe('pick-unreachable')
    expect(failure.candidate).toBeUndefined()
    expect(diagnostics?.category).toBe('ik-collision-blocked')
    expect(diagnostics?.phase).toBe('collision-screening')
    expect(diagnostics?.reason).toBe('converged-solutions-collision-rejected')
    expect(diagnostics?.geometric).toBeNull() // 没有几何证据，绝不写成不可达
    expect(diagnostics?.convergedButBlocked).toBeGreaterThan(0)
    expect(diagnostics?.rejectedCandidateCount).toBe(diagnostics?.convergedButBlocked)
    expect(diagnostics?.rejectedCandidates.length).toBeGreaterThan(0)
    expect(diagnostics?.rejectedCandidates.length).toBeLessThanOrEqual(64)
    expect(diagnostics?.rejectedCandidates[0].kind).toBe('ik-collision')
    expect(diagnostics?.rejectedCandidates[0].joints?.length).toBe(6)
    expect(diagnostics?.rejectedCandidates[0].hits.length).toBeGreaterThan(0)
    expect(diagnostics?.rejectedCandidates[0].detail).toContain('碰撞排除')
    expect(diagnostics?.ikAttempts).not.toBeNull()
    expect(diagnostics?.ikAttempts?.convergedButBlocked).toBe(diagnostics?.convergedButBlocked)
    expect(diagnostics?.ikAttempts?.total).toBeGreaterThan(0)
    expect(diagnostics?.ikAttempts?.rejectedPairCounts.some((pair) => pair.source === 'upperArm' && pair.targetId === 'forearm')).toBe(true)
    expect(diagnostics?.ikAttempts?.rejectedPairCounts.find((pair) => pair.source === 'upperArm' && pair.targetId === 'forearm')?.count).toBeGreaterThan(0)
    expect(failure.detail).toContain('upperArm×forearm')
    expect(failure.detail).toContain('当前规划条件下未找到')
    expect(diagnostics?.wording).toContain('当前规划条件下未找到')
    expect(diagnostics?.wording).not.toMatch(/不可达|不存在/)
    expect(failure.detail).not.toMatch(/不可达|不存在/)
    expect(diagnostics?.notes.join(' ')).toContain('不等同于几何不可达')

    const evaluation = simulate(result, { robot: AXIS_6R }, scenarioOf(binState, binCell, binTarget))
    expect(evaluation.candidate.generation).toBe('none')
    expect(evaluation.candidate.sequence).toBeNull()
    expect(evaluation.validation.status).toBe('not-validated')
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('none')
    expect(classifyEvaluation(evaluation).category).toBe('ik-collision-blocked')
    expectValidEvaluation(evaluation)
  }, 60000)

  it('部分候选诊断夹具：从真实完整轨迹显式截断（diagnostic-fixture）→ partial / sequence=null / 仅 partial-samples 回放', () => {
    const normal = normalCase()
    const complete = normal.evaluation.candidate.sequence as CompiledSequence
    const firstTransitIndex = complete.samples.findIndex((sample) => sample.stepIndex === 4)
    expect(firstTransitIndex).toBeGreaterThan(0)
    const cutIndex = firstTransitIndex + 10
    expect(cutIndex).toBeLessThan(complete.samples.length)

    const partialCandidate: CandidateRecord = createTruncatedDiagnosticFixture(complete, {
      cutIndex,
      sourceCandidateId: normal.evaluation.candidate.id,
    })
    expect(partialCandidate.source).toBe('diagnostic-fixture')
    expect(partialCandidate.generation).toBe('partial')
    expect(partialCandidate.sequence).toBeNull()
    expect(partialCandidate.partial).not.toBeNull()
    expect(partialCandidate.partial?.samples.length).toBe(cutIndex)
    // 部分样本与真实轨迹逐位一致（未伪造、未重算）。
    expect(partialCandidate.partial?.samples).toEqual(complete.samples.slice(0, cutIndex))
    const lastOriginal = complete.samples[cutIndex - 1]
    const lastValid = partialCandidate.partial?.lastValidPose
    expect(lastValid).not.toBeNull()
    expect(lastValid?.sampleIndex).toBe(cutIndex - 1)
    expect(lastValid?.time).toBe(lastOriginal.time)
    expect(lastValid?.joints).toEqual(lastOriginal.joints)
    expect(lastValid?.tcp).toEqual(lastOriginal.tcp)
    expect(lastValid?.stepIndex).toBe(lastOriginal.stepIndex)
    expect(lastValid?.stepId).toBe(complete.steps[lastOriginal.stepIndex]?.spec.id)
    expect(partialCandidate.partial?.failureIndex).toBe(cutIndex)
    expect(partialCandidate.partial?.failureAtTime).toBe(lastOriginal.time)
    expect(partialCandidate.partial?.nextMissingTime).toBe(complete.samples[cutIndex].time)
    expect(partialCandidate.failure?.category).toBe('partial-candidate')
    expect(partialCandidate.failure?.phase).toBe('diagnostic-fixture')
    expect(partialCandidate.failure?.wording).toContain('部分样本')
    expect(partialCandidate.provenance.modifiedAfterGeneration).toBe(true)
    expect(partialCandidate.provenance.derivedFromCandidateId).toBe(normal.evaluation.candidate.id)
    expect(partialCandidate.provenance.construction).toContain('截断')
    expect(partialCandidate.provenance.origin).toContain('diagnostic-fixture')
    expect(partialCandidate.provenance.notes.join(' ')).toContain('不冒充 auto-planner')
    // 部分候选绝不是伪装成完整序列：没有 CompiledSequence 结构（无 steps / duration / diagnostics）。
    expect('steps' in (partialCandidate as unknown as Record<string, unknown>)).toBe(false)
    expect('diagnostics' in (partialCandidate as unknown as Record<string, unknown>)).toBe(false)

    const evaluation = simulate(partialCandidate, { robot: AXIS_6R }, scenarioOf(initialState))
    expect(evaluation.candidate).toBe(partialCandidate)
    expect(evaluation.validation.status).toBe('incomplete')
    expect(evaluation.validation.samples).toBe(0)
    expect(evaluation.validation.substeps).toBe(0)
    expect(evaluation.validation.violations).toEqual([])
    expect(evaluation.validation.checks).toBeNull()
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('partial-samples')
    expect(evaluation.replay.eligibility).not.toBe('full-candidate')
    expect(evaluation.replay.reason).toContain('不能声称完整回放')
    expect(classifyEvaluation(evaluation)).toMatchObject({ category: 'partial-candidate', phase: 'diagnostic-fixture' })
    expectValidEvaluation(evaluation)
    expect(hashCandidateEvidence(partialCandidate)).not.toBeNull()
    expect(hashCandidateEvidence(partialCandidate)).not.toBe(hashCompiledSequence(complete))
  }, 120000)
})

describe('V0.1-6 契约门禁：直接构造非法组合不可绕过', () => {
  it('完整 + not-validated：未验证不得通过，但仍可 full-candidate 查看；伪造 permit=true 会被拒绝', () => {
    const normal = normalCase()
    const unvalidated = notValidatedRecord(normal.evaluation.candidate.id, 'not-validated', '契约探针：未验证的完整候选')
    expect(unvalidated.status).toBe('not-validated')
    const evaluation = createEvaluation(normal.evaluation.candidate, unvalidated)
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.permit.reason).toContain('尚未验证')
    expect(evaluation.replay.eligibility).toBe('full-candidate') // 完整候选可查看，但不等于可执行
    expect(evaluation.issues).toEqual([])
    expect(validateEvaluationInvariants(evaluation).ok).toBe(true)
    expect(classifyEvaluation(evaluation).category).toBeNull()

    const forged = structuredClone(evaluation)
    forged.permit = { normalExecution: true, reason: 'forged' }
    const forgedInvariants = validateEvaluationInvariants(forged)
    expect(forgedInvariants.ok).toBe(false)
    expect(forgedInvariants.issues.map((issue) => issue.code)).toContain('permit-escalation')
    expect(forgedInvariants.issues.map((issue) => issue.code)).toContain('execution-without-complete-passed')
  }, 120000)

  it('none + passed：无候选不能借 passed 获得任何许可或回放；手工改 permit 也会被拒绝', () => {
    const normal = normalCase()
    const wrongStart = planWorkcellMotion(requestOf(initialState, { startJoints: [0, 0, 0] }))
    expect(wrongStart.ok).toBe(false)
    const noneEvaluation = simulate(wrongStart, { robot: AXIS_6R }, scenarioOf(initialState))
    const noneCandidate = noneEvaluation.candidate
    expect(noneCandidate.generation).toBe('none')
    expect(noneCandidate.sequence).toBeNull()

    // 直接拼接：none 候选 + 从真实通过验证复制来的 passed 记录（只改 candidateId 以模拟自洽伪造）。
    const fakePassed: ValidationRecord = {
      ...normal.evaluation.validation,
      candidateId: noneCandidate.id,
      status: 'passed',
    }
    expect(fakePassed.samples).toBeGreaterThan(0)
    const evaluation = createEvaluation(noneCandidate, fakePassed)
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.permit.reason).toContain('结果契约不一致')
    expect(evaluation.replay.eligibility).toBe('none')
    const invariants = validateEvaluationInvariants(evaluation)
    expect(invariants.ok).toBe(false)
    expect(invariants.issues.map((issue) => issue.code)).toContain('passed-without-complete-generation')
    expect(evaluation.issues.map((issue) => issue.code)).toContain('passed-without-complete-generation')

    const forged = structuredClone(evaluation)
    forged.permit = { normalExecution: true, reason: 'forged' }
    const forgedInvariants = validateEvaluationInvariants(forged)
    expect(forgedInvariants.ok).toBe(false)
    expect(forgedInvariants.issues.map((issue) => issue.code)).toContain('permit-escalation')
  }, 120000)

  it('partial + passed：部分候选不得声称完整验证通过或 full-candidate 回放', () => {
    const normal = normalCase()
    const complete = normal.evaluation.candidate.sequence as CompiledSequence
    const cutIndex = complete.samples.findIndex((sample) => sample.stepIndex === 4) + 10
    const partial = createTruncatedDiagnosticFixture(complete, {
      cutIndex,
      sourceCandidateId: normal.evaluation.candidate.id,
    })
    expect(partial.generation).toBe('partial')
    expect(partial.sequence).toBeNull()

    const fakePassed: ValidationRecord = {
      ...normal.evaluation.validation,
      candidateId: partial.id,
      status: 'passed',
    }
    const evaluation = createEvaluation(partial, fakePassed)
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('partial-samples')
    expect(evaluation.replay.eligibility).not.toBe('full-candidate')
    const invariants = validateEvaluationInvariants(evaluation)
    expect(invariants.ok).toBe(false)
    const codes = invariants.issues.map((issue) => issue.code)
    expect(codes).toContain('passed-without-complete-generation')
    expect(codes).toContain('validation-sample-count-mismatch')

    const forged = structuredClone(evaluation)
    forged.permit = { normalExecution: true, reason: 'forged' }
    forged.replay = { eligibility: 'full-candidate', reason: 'forged' }
    const forgedInvariants = validateEvaluationInvariants(forged)
    expect(forgedInvariants.ok).toBe(false)
    expect(forgedInvariants.issues.map((issue) => issue.code)).toContain('permit-escalation')
    expect(forgedInvariants.issues.map((issue) => issue.code)).toContain('replay-escalation')
  }, 120000)

  it('candidateId 不匹配：验证结果不得套用到其他候选；许可与回放均降级', () => {
    const normal = normalCase()
    const mismatched: ValidationRecord = {
      ...normal.evaluation.validation,
      candidateId: 'candidate:someone-else:0000000000000000',
    }
    const evaluation = createEvaluation(normal.evaluation.candidate, mismatched)
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.permit.reason).toContain('结果契约不一致')
    expect(evaluation.replay.eligibility).toBe('none')
    const invariants = validateEvaluationInvariants(evaluation)
    expect(invariants.ok).toBe(false)
    expect(invariants.issues.map((issue) => issue.code)).toContain('validation-candidate-mismatch')
    expect(evaluation.issues.map((issue) => issue.code)).toContain('validation-candidate-mismatch')

    // 即使把 validation 伪造成另一个真实通过结果的副本，身份不匹配仍拒绝。
    const wrongPassed = { ...normal.evaluation.validation, candidateId: 'candidate:other' }
    const forged = createEvaluation(normal.evaluation.candidate, wrongPassed)
    forged.permit = { normalExecution: true, reason: 'forged' }
    expect(validateEvaluationInvariants(forged).ok).toBe(false)
  }, 120000)

  it('planner validation-failed 返回形状：error.candidate + error.validation 保留完整候选与验证证据（经 simulate 仍得到 full-candidate 失败评估）', () => {
    const normal = normalCase()
    const sequence = normal.evaluation.candidate.sequence as CompiledSequence
    const state = structuredClone(initialState)
    state.obstacles.push(createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0]))
    const rawValidation = validateCompiledSequence({
      robot: AXIS_6R,
      cell: WORKCELL,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: 'P-01',
      target: defaultTarget(),
      sequence,
    })
    expect(rawValidation.ok).toBe(false)
    expect(rawValidation.violations.length).toBeGreaterThan(15)

    // 按 planner 在解后校验失败时的 PlanFailure 形状重建：候选与 validation 均为真实运行结果；
    // 这里只验证“保留字段 → simulate”这一契约通路，不声称该形状来自本次 planner 实际返回。
    const failedResult: PlanResult = {
      ok: false,
      error: {
        code: 'validation-failed',
        stage: 'validation',
        objectId: 'P-01',
        detail: `解后碰撞校验失败：${rawValidation.detail}`,
        diagnostics: {
          category: 'candidate-validation-failed',
          phase: 'candidate-validation',
          stage: 'validation',
          reason: 'complete-candidate-failed-validation',
          wording: '完整候选已生成，但约束验证失败；保留原候选与原样本，禁止正常执行，允许 full-candidate 诊断回放。',
          relatedObjects: [],
          ik: null,
          ikAttempts: null,
          search: null,
          searchAttempts: [],
          geometric: null,
          rejectedCandidates: [],
          rejectedCandidateCount: 0,
          convergedButBlocked: 0,
          notes: ['contract probe：由真实 validateCompiledSequence 结果重建的 validation-failed 保留形状。'],
        },
        candidate: sequence,
        validation: rawValidation,
      },
    }
    const evaluation = simulate(failedResult, { robot: AXIS_6R }, scenarioOf(state))
    expect(evaluation.candidate.generation).toBe('complete')
    expect(evaluation.candidate.sequence).toBe(sequence)
    expect(evaluation.candidate.sequence?.samples.length).toBe(sequence.samples.length)
    expect(evaluation.candidate.sequence?.samples.length).toBeGreaterThan(400)
    expect(evaluation.validation.status).toBe('failed')
    expect(evaluation.validation.samples).toBe(sequence.samples.length)
    expect(evaluation.validation.violations.length).toBe(rawValidation.violations.length)
    expect(evaluation.validation.events.length).toBe(rawValidation.events.length)
    expect(evaluation.validation.checks).not.toBeNull()
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('full-candidate')
    expect(classifyEvaluation(evaluation)).toMatchObject({
      category: 'candidate-validation-failed',
      phase: 'candidate-validation',
    })
    // 原候选与传入样本保持逐字节一致（没有被验证/转换改写或丢弃）。
    expect(JSON.stringify(evaluation.candidate.sequence)).toBe(JSON.stringify(sequence))
    expect(evaluation.candidate.sequence?.samples.length).toBe(normal.result.sequence.samples.length)
    expectValidEvaluation(evaluation)
  }, 120000)

  it('校验器只读：单独调用 validateCompiledSequence 不修改候选样本、目标与资产', () => {
    const normal = normalCase()
    const sequence = normal.evaluation.candidate.sequence as CompiledSequence
    const state = structuredClone(initialState)
    state.obstacles.push(createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0]))
    const target = defaultTarget()
    const before = JSON.stringify({ sequence, state, target })
    const first = validateCompiledSequence({
      robot: AXIS_6R,
      cell: WORKCELL,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: 'P-01',
      target,
      sequence,
    })
    const second = validateCompiledSequence({
      robot: AXIS_6R,
      cell: WORKCELL,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: 'P-01',
      target,
      sequence,
    })
    expect(JSON.stringify({ sequence, state, target })).toBe(before)
    expect(first.ok).toBe(false)
    expect(first.samples).toBe(sequence.samples.length)
    expect(first.violations.length).toBeGreaterThan(15)
    expect(first.failures.length).toBeLessThanOrEqual(15)
    expect(second.violations).toEqual(first.violations)
    expect(second.events).toEqual(first.events)
    expect(second.substeps).toBe(first.substeps)
  }, 120000)
})
