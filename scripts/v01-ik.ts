/**
 * V0.1-3「位置与姿态联合 IK」固定 6R 验收矩阵脚本。
 *
 * 运行：npx tsx scripts/v01-ik.ts
 * 输出：test-results/v01/ik-matrix.json（可用环境变量 V01_OUT 覆盖；相对路径按当前工作目录解析）。
 *
 * 全部数值来自本次真实调用 solveIK / forwardKinematics / evaluatePoseError，不手填；
 * 每个样例跑两遍做逐字段重复性比较，报告包含输入、期望、实际结果、诊断、分类判定与耗时。
 */
import { createHash } from 'node:crypto'
import { mkdirSync, writeFileSync } from 'node:fs'
import os from 'node:os'
import path from 'node:path'
import { performance } from 'node:perf_hooks'
import { fileURLToPath } from 'node:url'
import { WORKCELL } from '../src/domain/cell'
import { radToDeg } from '../src/domain/math'
import { AXIS_6R } from '../src/domain/robot'
import {
  IK_AT_LIMIT_EPS,
  IK_DEFAULT_SOLVER_OPTIONS,
  IK_MIN_QUATERNION_NORM,
  IK_NEAR_SINGULAR_CONDITION,
  IK_RANK_DEFICIENT_RELATIVE,
  IK_UNCOMPUTED_RESIDUAL,
  type IKResult,
} from '../src/simulation/kinematics'
import {
  V01_ALL_CATEGORIES,
  V01_CATEGORY_TITLES,
  V01_FORMAL_THRESHOLDS,
  V01_IK_CASES,
  V01_IK_SCHEMA,
  V01_MIN_Y,
  V01_NEAR_SINGULAR_THRESHOLD_NOTE,
  V01_REGULAR_SELECTION_RULE,
  V01_REPEATABILITY_CASE_IDS,
  V01_SEED_STRATEGY,
  V01_SOLVER_INTERNAL_THRESHOLDS,
  V01_WORKBENCH_TASK_TARGETS,
  canonicalJson,
  checkV01CaseOutcome,
  describeV01CaseInput,
  runV01Case,
  runV01CaseWithoutAttempts,
  summarizeV01Result,
  type V01ActualView,
  type V01CaseCategory,
  type V01CaseDefinition,
} from '../src/simulation/v01IkCases'

interface RunRecord {
  def: V01CaseDefinition
  result: IKResult
  view: V01ActualView
  check: { pass: boolean; violations: string[] }
  timingMs: number
}

interface CategoryReport {
  id: V01CaseCategory | 'repeatability'
  title: string
  caseCount: number
  passedCount: number
  pass: boolean
  failedCaseIds: string[]
  solvedCount?: number
  notConvergedCount?: number
  statusCounts?: Record<string, number>
}

interface MaxErrorReport {
  solvedCount: number
  fkRecomputed: {
    positionErrorMm: number | null
    positionErrorCaseId: string | null
    orientationErrorDeg: number | null
    orientationErrorCaseId: string | null
  }
  solverReported: {
    positionErrorMm: number | null
    positionErrorCaseId: string | null
    orientationErrorDeg: number | null
    orientationErrorCaseId: string | null
  }
  formalThreshold: { positionErrorMm: number; orientationErrorDeg: number }
  headroom: {
    positionMm: number | null
    positionPercent: number | null
    orientationDeg: number | null
    orientationPercent: number | null
  }
  withinFormalThreshold: boolean
}

function roundMs(value: number): number {
  return Math.round(value * 1000) / 1000
}

function sha256(text: string): string {
  return createHash('sha256').update(text).digest('hex')
}

function countBy(values: readonly string[]): Record<string, number> {
  const counts: Record<string, number> = {}
  for (const value of values) counts[value] = (counts[value] ?? 0) + 1
  return counts
}

function maxEntry(records: readonly RunRecord[], select: (record: RunRecord) => number | null): { value: number; caseId: string } | null {
  let best: { value: number; caseId: string } | null = null
  for (const record of records) {
    const value = select(record)
    if (value === null || !Number.isFinite(value)) continue
    if (best === null || value > best.value) best = { value, caseId: record.def.id }
  }
  return best
}

function minNumber(values: readonly (number | null)[]): number | null {
  let best: number | null = null
  for (const value of values) {
    if (value === null || !Number.isFinite(value)) continue
    if (best === null || value < best) best = value
  }
  return best
}

function maxNumber(values: readonly (number | null)[]): number | null {
  let best: number | null = null
  for (const value of values) {
    if (value === null || !Number.isFinite(value)) continue
    if (best === null || value > best) best = value
  }
  return best
}

/** 将报告中的非有限数字（只可能来自无效输入样例的输入）转为可读字符串标记。 */
function jsonReplacer(_key: string, value: unknown): unknown {
  if (typeof value === 'number' && !Number.isFinite(value)) {
    return Number.isNaN(value) ? 'NaN' : value > 0 ? 'Infinity' : '-Infinity'
  }
  return value
}

// ---------------------------------------------------------------------------
// 运行矩阵：第一遍（产出 + 计时 + 校验）与第二遍（重复性）
// ---------------------------------------------------------------------------
const startedAt = new Date().toISOString()
const firstPassStart = performance.now()
const firstPass: RunRecord[] = V01_IK_CASES.map((def) => {
  const start = performance.now()
  // 与 tests/v01-ik.test.ts 共用同一夹具入口：solveIK(V01_ROBOT, def.target, def.options)。
  const result = runV01Case(def)
  const timingMs = performance.now() - start
  return {
    def,
    result,
    view: summarizeV01Result(def, result),
    check: checkV01CaseOutcome(def, result),
    timingMs,
  }
})
const firstPassElapsedMs = performance.now() - firstPassStart

const secondPassStart = performance.now()
const secondPassResults: IKResult[] = V01_IK_CASES.map((def) => runV01Case(def))
const secondPassElapsedMs = performance.now() - secondPassStart

// ---------------------------------------------------------------------------
// 重复性
// ---------------------------------------------------------------------------
const repeatMismatches: string[] = []
V01_IK_CASES.forEach((def, index) => {
  if (canonicalJson(firstPass[index].result) !== canonicalJson(secondPassResults[index])) repeatMismatches.push(def.id)
})
const allCasesRepeatable = repeatMismatches.length === 0

const subsetPerCase = V01_REPEATABILITY_CASE_IDS.map((id) => {
  const index = V01_IK_CASES.findIndex((item) => item.id === id)
  if (index < 0) throw new Error(`重复性样例 ${id} 不存在`)
  const canonical = canonicalJson(firstPass[index].result)
  return {
    id,
    equal: canonical === canonicalJson(secondPassResults[index]),
    canonicalSha256: sha256(canonical),
  }
})
const subsetMismatches = subsetPerCase.filter((item) => !item.equal).map((item) => item.id)
const subsetAllEqual = subsetMismatches.length === 0

const canonicalDigestSource: Record<string, unknown> = {}
V01_IK_CASES.forEach((def, index) => {
  canonicalDigestSource[def.id] = JSON.parse(canonicalJson(firstPass[index].result) || 'null')
})
const repeatabilityDigest = sha256(canonicalJson(canonicalDigestSource))

const repeatability = {
  runs: 2,
  comparator: 'canonicalJson：对象键排序；非有限输入以 #nonfinite:<值> 字符串标记（仅无效输入样例的输入含 NaN/Infinity）',
  allCases: {
    caseCount: V01_IK_CASES.length,
    allEqual: allCasesRepeatable,
    mismatches: repeatMismatches,
  },
  caseIds: [...V01_REPEATABILITY_CASE_IDS],
  subsetAllEqual,
  subsetMismatches,
  subsetPerCase,
  canonicalSha256: repeatabilityDigest,
  note: '两次运行按样例顺序各自独立执行；耗时字段不参与比较。',
}

// ---------------------------------------------------------------------------
// 汇总统计
// ---------------------------------------------------------------------------
const recordsByCategory = (category: V01CaseCategory): RunRecord[] => firstPass.filter((record) => record.def.category === category)

const regular = recordsByCategory('reachable')
const nearLimit = recordsByCategory('near-limit')
const nearSingular = recordsByCategory('near-singular')
const unreachable = recordsByCategory('unreachable')
const notConverged = recordsByCategory('not-converged')
const invalidInput = recordsByCategory('invalid-input')

const allSolved = firstPass.filter((record) => record.result.status === 'solved')

const regularPositionMax = maxEntry(regular, (record) => record.view.recomputed?.positionErrorMm ?? null)
const regularOrientationMax = maxEntry(regular, (record) => record.view.recomputed?.orientationErrorDeg ?? null)
const regularSolverPositionMax = maxEntry(regular, (record) => (record.result.positionError * 1000))
const regularSolverOrientationMax = maxEntry(regular, (record) => radToDeg(record.result.orientationError))

const allSolvedPositionMax = maxEntry(allSolved, (record) => record.view.recomputed?.positionErrorMm ?? null)
const allSolvedOrientationMax = maxEntry(allSolved, (record) => record.view.recomputed?.orientationErrorDeg ?? null)

function maxErrorReport(
  positionMax: { value: number; caseId: string } | null,
  orientationMax: { value: number; caseId: string } | null,
  solvedSolverPositionMax: { value: number; caseId: string } | null,
  solvedSolverOrientationMax: { value: number; caseId: string } | null,
): MaxErrorReport {
  const position = positionMax?.value ?? null
  const orientation = orientationMax?.value ?? null
  const posThreshold = V01_FORMAL_THRESHOLDS.positionErrorMm
  const oriThreshold = V01_FORMAL_THRESHOLDS.orientationErrorDeg
  return {
    solvedCount: allSolved.length,
    fkRecomputed: {
      positionErrorMm: position,
      positionErrorCaseId: positionMax?.caseId ?? null,
      orientationErrorDeg: orientation,
      orientationErrorCaseId: orientationMax?.caseId ?? null,
    },
    solverReported: {
      positionErrorMm: solvedSolverPositionMax?.value ?? null,
      positionErrorCaseId: solvedSolverPositionMax?.caseId ?? null,
      orientationErrorDeg: solvedSolverOrientationMax?.value ?? null,
      orientationErrorCaseId: solvedSolverOrientationMax?.caseId ?? null,
    },
    formalThreshold: { positionErrorMm: posThreshold, orientationErrorDeg: oriThreshold },
    headroom: {
      positionMm: position === null ? null : posThreshold - position,
      positionPercent: position === null ? null : (1 - position / posThreshold) * 100,
      orientationDeg: orientation === null ? null : oriThreshold - orientation,
      orientationPercent: orientation === null ? null : (1 - orientation / oriThreshold) * 100,
    },
    withinFormalThreshold: position !== null && orientation !== null && position <= posThreshold && orientation <= oriThreshold,
  }
}

const regularMaxError = maxErrorReport(
  regularPositionMax,
  regularOrientationMax,
  regularSolverPositionMax,
  regularSolverOrientationMax,
)
// 修正 solvedCount 为常规样例数（maxErrorReport 默认使用全部 solved 数）。
regularMaxError.solvedCount = regular.filter((record) => record.result.status === 'solved').length

const allSolvedMaxError = maxErrorReport(
  allSolvedPositionMax,
  allSolvedOrientationMax,
  maxEntry(allSolved, (record) => record.result.positionError * 1000),
  maxEntry(allSolved, (record) => radToDeg(record.result.orientationError)),
)

// 限位附近
const nearLimitSolved = nearLimit.filter((record) => record.result.status === 'solved')
const nearLimitSolvedNear = nearLimitSolved.filter(
  (record) => record.view.limitMarginDeg !== null && record.view.limitMarginDeg <= 3 + 1e-9,
)
const nearLimitSummary = {
  caseCount: nearLimit.length,
  solvedCount: nearLimitSolved.length,
  notConvergedCount: nearLimit.filter((record) => record.result.status === 'not-converged').length,
  solvedReturnedNearLimitCount: nearLimitSolvedNear.length,
  solvedReturnedNearLimitCaseIds: nearLimitSolvedNear.map((record) => record.def.id),
  solvedReturnedNotNearLimitCaseIds: nearLimitSolved
    .filter((record) => record.view.limitMarginDeg === null || record.view.limitMarginDeg > 3 + 1e-9)
    .map((record) => record.def.id),
  solvedReturnedNearLimitThresholdDeg: 3,
  sourceLimitMarginsDeg: nearLimit.map((record) => ({
    id: record.def.id,
    sourceMarginDeg: record.def.source?.limitMarginDeg ?? null,
  })),
  returnedLimitMarginsDeg: nearLimit.map((record) => ({
    id: record.def.id,
    status: record.result.status,
    limitMarginDeg: record.view.limitMarginDeg,
  })),
  maxSolvedPositionErrorMm: maxEntry(nearLimitSolved, (record) => record.view.recomputed?.positionErrorMm ?? null)?.value ?? null,
  maxSolvedOrientationErrorDeg: maxEntry(nearLimitSolved, (record) => record.view.recomputed?.orientationErrorDeg ?? null)?.value ?? null,
  minReturnedLimitMarginDeg: minNumber(nearLimitSolved.map((record) => record.view.limitMarginDeg)),
  notConvergedCaseIds: nearLimit
    .filter((record) => record.result.status === 'not-converged')
    .map((record) => record.def.id),
}

// 近奇异
const regularConditions = regular
  .map((record) => record.view.singularity?.conditionNumber ?? null)
  .filter((value): value is number => value !== null)
const nearSingularConditions = nearSingular.map((record) => record.view.singularity?.conditionNumber ?? null)
const nearSingularNumeric = nearSingularConditions.filter((value): value is number => value !== null)
const nearSingularMin = minNumber(nearSingularNumeric)
const nearSingularMax = maxNumber(nearSingularNumeric)
const regularConditionMax = maxNumber(regularConditions)
const regularConditionMin = minNumber(regularConditions)
const nearSingularSummary = {
  caseCount: nearSingular.length,
  solvedCount: nearSingular.filter((record) => record.result.status === 'solved').length,
  notConvergedCount: nearSingular.filter((record) => record.result.status === 'not-converged').length,
  conditionThreshold: IK_NEAR_SINGULAR_CONDITION,
  rankDeficientRelativeThreshold: IK_RANK_DEFICIENT_RELATIVE,
  thresholdBasis: V01_NEAR_SINGULAR_THRESHOLD_NOTE,
  regularConditionMax,
  regularConditionMin,
  regularNearSingularCount: regular.filter((record) => record.view.singularity?.nearSingular === true).length,
  nearSingularConditionMin: nearSingularMin,
  nearSingularConditionMax: nearSingularMax,
  nearSingularRankDeficientLastJointsCount: nearSingularConditions.filter((value) => value === null).length,
  nearSingularRankDeficientSourceCount: nearSingular.filter((record) => record.def.source?.singularity?.conditionNumber === null).length,
  allNearSingular: nearSingular.every((record) => record.view.singularity?.nearSingular === true),
  allRegularNotNearSingular: regular.every((record) => record.view.singularity?.nearSingular === false),
  minNearToRegularMaxRatio:
    nearSingularMin !== null && regularConditionMax !== null && regularConditionMax > 0 ? nearSingularMin / regularConditionMax : null,
  perCase: nearSingular.map((record) => ({
    id: record.def.id,
    status: record.result.status,
    reason: record.result.reason,
    sourceConditionNumber: record.def.source?.singularity?.conditionNumber ?? null,
    sourceMinSingularValue: record.def.source?.singularity?.minSingularValue ?? null,
    conditionNumber: record.view.singularity?.conditionNumber ?? null,
    minSingularValue: record.view.singularity?.minSingularValue ?? null,
    maxSingularValue: record.view.singularity?.maxSingularValue ?? null,
    manipulability: record.view.singularity?.manipulability ?? null,
    nearSingular: record.view.singularity?.nearSingular ?? null,
    positionErrorMm: record.view.positionErrorMm,
    orientationErrorDeg: record.view.orientationErrorDeg,
  })),
}

const unreachableSummary = {
  caseCount: unreachable.length,
  reasons: countBy(unreachable.map((record) => record.result.reason)),
  allIterationsZero: unreachable.every((record) => record.result.iterations === 0),
  allSeedsTriedZero: unreachable.every((record) => record.result.seedsTried === 0),
  allJointsNull: unreachable.every((record) => record.result.joints === null),
  lastJointsReferenceCaseIds: unreachable.filter((record) => record.result.lastJoints !== null).map((record) => record.def.id),
  lastJointsNullCaseIds: unreachable.filter((record) => record.result.lastJoints === null).map((record) => record.def.id),
}

const notConvergedSummary = {
  caseCount: notConverged.length,
  reasons: countBy(notConverged.map((record) => record.result.reason)),
  attemptsNonEmpty: notConverged.every((record) => (record.result.attempts?.length ?? 0) > 0),
  attemptsCounts: notConverged.map((record) => ({ id: record.def.id, attempts: record.result.attempts?.length ?? 0 })),
  finiteResidual: notConverged.every(
    (record) => Number.isFinite(record.result.positionError) && Number.isFinite(record.result.orientationError),
  ),
}

const invalidInputSummary = {
  caseCount: invalidInput.length,
  statuses: countBy(invalidInput.map((record) => record.result.status)),
  reasons: countBy(invalidInput.map((record) => record.result.reason)),
  failurePhases: countBy(invalidInput.map((record) => String(record.result.failurePhase))),
  allNoSolution: invalidInput.every((record) => record.result.joints === null && record.result.lastJoints === null),
  allIterationsZero: invalidInput.every((record) => record.result.iterations === 0),
}

// 默认设置交叉核对：不传 recordAttempts（诊断摘要默认关闭）、仅传 minY，常规可达 15 个目标逐一复核；
// 并与诊断开启时的求解结果逐项比较（status / reason / iterations / seeds / 残差）。
const defaultSettingsCrossCheck = (() => {
  const checked = regular.map((record) => {
    const result = runV01CaseWithoutAttempts(record.def)
    const view = summarizeV01Result(record.def, result)
    return {
      id: record.def.id,
      status: result.status,
      attemptsOmitted: !('attempts' in result),
      sameSolveAsDiagnosticRun:
        result.status === record.result.status &&
        result.reason === record.result.reason &&
        result.iterations === record.result.iterations &&
        result.usedSeedIndex === record.result.usedSeedIndex &&
        result.seedsTried === record.result.seedsTried &&
        result.positionError === record.result.positionError &&
        result.orientationError === record.result.orientationError,
      positionErrorMm: view.recomputed?.positionErrorMm ?? null,
      orientationErrorDeg: view.recomputed?.orientationErrorDeg ?? null,
    }
  })
  const positionMax = maxNumber(checked.map((item) => item.positionErrorMm))
  const orientationMax = maxNumber(checked.map((item) => item.orientationErrorDeg))
  return {
    description:
      '不传 recordAttempts（诊断摘要默认关闭）、仅传 minY 的 solveIK 调用，对常规可达 15 个目标（默认种子 + 默认求解参数）逐一复核；并与诊断开启时的求解结果逐字段比较。',
    caseCount: checked.length,
    solvedCount: checked.filter((item) => item.status === 'solved').length,
    allSolved: checked.every((item) => item.status === 'solved'),
    attemptsOmittedForAll: checked.every((item) => item.attemptsOmitted),
    sameSolveAsDiagnosticRunForAll: checked.every((item) => item.sameSolveAsDiagnosticRun),
    maxPositionErrorMm: positionMax,
    maxOrientationErrorDeg: orientationMax,
    withinFormalThreshold:
      positionMax !== null &&
      orientationMax !== null &&
      positionMax <= V01_FORMAL_THRESHOLDS.positionErrorMm &&
      orientationMax <= V01_FORMAL_THRESHOLDS.orientationErrorDeg,
  }
})()

// 每类判定（含重复性）
const categoryReports: CategoryReport[] = V01_ALL_CATEGORIES.map((category) => {
  const records = recordsByCategory(category)
  const failed = records.filter((record) => !record.check.pass).map((record) => record.def.id)
  return {
    id: category,
    title: V01_CATEGORY_TITLES[category],
    caseCount: records.length,
    passedCount: records.length - failed.length,
    pass: failed.length === 0,
    failedCaseIds: failed,
    solvedCount: records.filter((record) => record.result.status === 'solved').length,
    notConvergedCount: records.filter((record) => record.result.status === 'not-converged').length,
    statusCounts: countBy(records.map((record) => record.result.status)),
  }
})
categoryReports.push({
  id: 'repeatability',
  title: '重复性',
  caseCount: V01_REPEATABILITY_CASE_IDS.length,
  passedCount: subsetPerCase.filter((item) => item.equal).length,
  pass: allCasesRepeatable && subsetAllEqual,
  failedCaseIds: [...new Set([...repeatMismatches, ...subsetMismatches])],
})

const failedCaseIds = firstPass.filter((record) => !record.check.pass).map((record) => record.def.id)
const defaultSettingsOk =
  defaultSettingsCrossCheck.allSolved &&
  defaultSettingsCrossCheck.attemptsOmittedForAll &&
  defaultSettingsCrossCheck.sameSolveAsDiagnosticRunForAll &&
  defaultSettingsCrossCheck.withinFormalThreshold
const allPassed = failedCaseIds.length === 0 && allCasesRepeatable && subsetAllEqual && defaultSettingsOk

// ---------------------------------------------------------------------------
// 每样例报告
// ---------------------------------------------------------------------------
const cases = firstPass.map((record, index) => {
  const def = record.def
  const input = describeV01CaseInput(def)
  return {
    id: def.id,
    category: def.category,
    categoryTitle: V01_CATEGORY_TITLES[def.category],
    title: def.title,
    description: def.description,
    input: {
      target: input.target,
      options: input.options,
      defaultSeedCount: input.nextDefaultSeedCount,
      minY: V01_MIN_Y,
    },
    source: input.source,
    expected: {
      allowedStatuses: [...def.allowedStatuses],
      allowedReasons: [...def.allowedReasons],
      failurePhase: def.expectedFailurePhase ?? null,
      note: def.expectationNote,
    },
    actual: record.view,
    check: record.check,
    repeatable: canonicalJson(record.result) === canonicalJson(secondPassResults[index]),
    timingMs: roundMs(record.timingMs),
  }
})

// ---------------------------------------------------------------------------
// 模型 / 环境 / 选项摘要
// ---------------------------------------------------------------------------
const environment = {
  node: process.version,
  platform: process.platform,
  arch: process.arch,
  cpuCount: os.cpus().length,
  osRelease: os.release(),
  typescriptExecution: 'tsx / Node.js 运行时直接执行（非浏览器）',
}

const model = {
  id: AXIS_6R.id,
  name: AXIS_6R.name,
  shortName: AXIS_6R.shortName,
  model: AXIS_6R.model,
  dof: AXIS_6R.dof,
  family: AXIS_6R.family,
  orientationMode: AXIS_6R.orientationMode,
  toolOffsetM: [...AXIS_6R.toolOffset],
  reachRadiusM: AXIS_6R.reachRadius,
  homeJointsDeg: [...AXIS_6R.homeJointsDeg],
  jointLimits: AXIS_6R.joints.map((joint) => ({
    id: joint.id,
    name: joint.name,
    axis: [...joint.axis],
    offsetM: [...joint.offset],
    minRad: joint.min,
    maxRad: joint.max,
    minDeg: radToDeg(joint.min),
    maxDeg: radToDeg(joint.max),
  })),
  workcell: {
    tableTopY: WORKCELL.tableTopY,
    robotBaseY: WORKCELL.robotBase[1],
    minYFormula: 'minY = WORKCELL.tableTopY - WORKCELL.robotBase[1] - 0.005',
    minY: V01_MIN_Y,
  },
  units: {
    position: 'm（基座系；robotBase 已从世界坐标换算为基座系目标）',
    joints: 'rad（source.jointsDeg / limitMarginDeg 另给度）',
    quaternion: '[x, y, z, w] Hamilton 顺序、世界系；输入非单位四元数按既有逻辑归一化，零/近零范数判 invalid-target',
    jacobian: 'geometricJacobian 行 0–2 为线速度（m/rad），行 3–5 为角速度（rad/rad）',
    singularity:
      '奇异值由 JᵀJ 的 Jacobi 特征值开方得到（6R 6 个、7R 取最大 6 个 task 奇异值、3R 3 个）；' +
      '线/角量纲按 geometricJacobian 原样混合、未做长度归一化，因此条件数与可操作度只在同一模型与量纲约定下做相对比较。',
  },
  workbenchTaskTargets: V01_WORKBENCH_TASK_TARGETS,
}

const thresholds = {
  formal: V01_FORMAL_THRESHOLDS,
  solverInternal: V01_SOLVER_INTERNAL_THRESHOLDS,
  nearSingular: {
    conditionThreshold: IK_NEAR_SINGULAR_CONDITION,
    rankDeficientRelative: IK_RANK_DEFICIENT_RELATIVE,
    atJointLimitEpsRad: IK_AT_LIMIT_EPS,
    minQuaternionNorm: IK_MIN_QUATERNION_NORM,
    note: V01_NEAR_SINGULAR_THRESHOLD_NOTE,
  },
  note:
    '正式阈值 1.0 mm / 1.0° 用于 FK 独立回代复核；求解器内部停止条件为 0.5 mm / 2 mrad（≈0.1146°）。' +
    '常规可达样例的 solver 报告残差应同时不超过内部停止条件；近奇异/限位样例的 solved 结果同样须满足正式阈值。',
}

const solverOptions = {
  defaults: IK_DEFAULT_SOLVER_OPTIONS,
  matrixCommon: { minY: V01_MIN_Y, recordAttempts: true, seeds: '省略（使用默认确定性种子），显式种子样例除外' },
  perCaseExplicitOptions: Object.fromEntries(
    V01_IK_CASES.map((def) => [def.id, { ...def.options, seeds: def.options.seeds ? def.options.seeds.map((seed) => [...seed]) : null }]),
  ),
  note:
    '所有样例均未改动默认 damping/maxIterations/maxStepRad/权重/容差；仅 not-converged 样例覆盖 maxIterations=0 与固定种子，' +
    'invalid-seed 样例显式给出非法种子，unreachable/invalid-target 样例只使用默认参数 + minY。recordAttempts=true 仅追加诊断。',
}

const report = {
  schema: V01_IK_SCHEMA,
  command: 'npx tsx scripts/v01-ik.ts',
  generatedAt: startedAt,
  environment,
  model,
  thresholds,
  solverOptions,
  seedStrategy: V01_SEED_STRATEGY,
  regularSelectionRule: V01_REGULAR_SELECTION_RULE,
  workbenchTaskTargets: V01_WORKBENCH_TASK_TARGETS,
  encoding: {
    nonFiniteNumbers: '仅出现在无效输入样例的 input（目标/种子）中；JSON 中以字符串 "NaN"/"Infinity"/"-Infinity" 标记（canonicalJson 中为 "#nonfinite:<值>"）。',
    invalidInputResiduals: `原始 IKResult 的残差为有限占位值 IK_UNCOMPUTED_RESIDUAL=${IK_UNCOMPUTED_RESIDUAL}；报告 actual 中记为 null 并给出 residualComputed=false，不代表收敛。`,
    jointUnits: '关节角在 actual/source 中为弧度；source.jointsDeg 与 limitMarginDeg 另给度。',
  },
  pass: allPassed,
  summary: {
    totalCases: V01_IK_CASES.length,
    passedCases: V01_IK_CASES.length - failedCaseIds.length,
    failedCases: failedCaseIds.length,
    failedCaseIds,
    allPassed,
    maxError: { regular: regularMaxError, allSolved: allSolvedMaxError },
    nearLimit: nearLimitSummary,
    nearSingular: nearSingularSummary,
    unreachable: unreachableSummary,
    notConverged: notConvergedSummary,
    invalidInput: invalidInputSummary,
    defaultSettingsCrossCheck,
    repeatability: {
      allCasesEqual: allCasesRepeatable,
      allCasesCompared: V01_IK_CASES.length,
      subsetAllEqual,
      subsetCaseCount: V01_REPEATABILITY_CASE_IDS.length,
      canonicalSha256: repeatabilityDigest,
    },
  },
  categoryChecks: categoryReports,
  repeatability,
  cases,
  timing: {
    firstPassElapsedMs: roundMs(firstPassElapsedMs),
    secondPassElapsedMs: roundMs(secondPassElapsedMs),
    totalElapsedMs: roundMs(performance.now() - firstPassStart),
    perCaseMs: Object.fromEntries(firstPass.map((record) => [record.def.id, roundMs(record.timingMs)])),
    note: 'perCaseMs 为单次 solveIK（含诊断与奇异性计算）耗时，不含 JSON 组装/写文件；墙钟耗时随机器负载变化，不参与重复性比较。',
  },
}

// ---------------------------------------------------------------------------
// 写出
// ---------------------------------------------------------------------------
const scriptDir = path.dirname(fileURLToPath(import.meta.url))
const repoRoot = path.resolve(scriptDir, '..')
const outPath = process.env.V01_OUT
  ? path.resolve(process.cwd(), process.env.V01_OUT)
  : path.join(repoRoot, 'test-results', 'v01', 'ik-matrix.json')
mkdirSync(path.dirname(outPath), { recursive: true })
const text = `${JSON.stringify(report, jsonReplacer, 2)}\n`
writeFileSync(outPath, text, 'utf8')

// ---------------------------------------------------------------------------
// 控制台摘要（事实来自上面的本次运行）
// ---------------------------------------------------------------------------
console.log(`[v01-ik] schema=${V01_IK_SCHEMA} totalCases=${V01_IK_CASES.length} pass=${allPassed}`)
for (const category of categoryReports) {
  console.log(`[v01-ik] 类别 ${category.id} (${category.title}) pass=${category.pass} ${category.passedCount}/${category.caseCount}${category.failedCaseIds.length ? ` failed=${category.failedCaseIds.join(',')}` : ''}`)
}
console.log(
  `[v01-ik] 常规可达最大回代误差: 位置 ${regularMaxError.fkRecomputed.positionErrorMm?.toFixed(4)} mm (${String(regularMaxError.fkRecomputed.positionErrorCaseId)}), ` +
    `姿态 ${regularMaxError.fkRecomputed.orientationErrorDeg?.toFixed(4)}° (${String(regularMaxError.fkRecomputed.orientationErrorCaseId)}); ` +
    `余量 ${String((regularMaxError.headroom.positionMm as number | null)?.toFixed(4))} mm / ${String((regularMaxError.headroom.orientationDeg as number | null)?.toFixed(4))}°`,
)
console.log(
  `[v01-ik] 限位附近: solved=${nearLimitSummary.solvedCount}/${nearLimitSummary.caseCount}, 返回解在限位3°内=${nearLimitSummary.solvedReturnedNearLimitCount}, ` +
    `not-converged=${nearLimitSummary.notConvergedCount}, 最大回代位置=${nearLimitSummary.maxSolvedPositionErrorMm?.toFixed(4)} mm`,
)
console.log(
  `[v01-ik] 近奇异: 常规 condition 最大=${regularConditionMax?.toFixed(2)}, 近奇异 condition 最小=${nearSingularMin === null ? 'null' : nearSingularMin.toFixed(2)}, ` +
    `最大=${nearSingularMax === null ? 'null' : nearSingularMax.toFixed(2)}; allNearSingular=${nearSingularSummary.allNearSingular}, allRegularNotNear=${nearSingularSummary.allRegularNotNearSingular}`,
)
console.log(`[v01-ik] 重复性: 全部 ${V01_IK_CASES.length} 样例两次运行一致=${allCasesRepeatable}; sha256=${repeatabilityDigest}`)
console.log(
  `[v01-ik] 默认设置交叉核对（不传 recordAttempts，仅 minY）: 常规 ${defaultSettingsCrossCheck.solvedCount}/${defaultSettingsCrossCheck.caseCount} solved, ` +
    `max=${defaultSettingsCrossCheck.maxPositionErrorMm?.toFixed(4)} mm / ${defaultSettingsCrossCheck.maxOrientationErrorDeg?.toFixed(4)}°, ` +
    `attemptsOmitted=${defaultSettingsCrossCheck.attemptsOmittedForAll}, sameSolve=${defaultSettingsCrossCheck.sameSolveAsDiagnosticRunForAll}`,
)
console.log(`[v01-ik] 输出: ${outPath} (${text.length} bytes, ${roundMs(performance.now() - firstPassStart)} ms)`)

if (!allPassed) {
  console.error('[v01-ik] 存在未通过样例:')
  for (const record of firstPass.filter((item) => !item.check.pass)) {
    console.error(`  - ${record.def.id}: ${record.check.violations.join('；')}`)
  }
  process.exitCode = 1
}
