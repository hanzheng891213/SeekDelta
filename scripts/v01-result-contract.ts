import { mkdir, readFile, writeFile } from 'node:fs/promises'
import { release } from 'node:os'
import path from 'node:path'
import process from 'node:process'
import { performance } from 'node:perf_hooks'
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
import { planWorkcellMotion, type PlanResult } from '../src/simulation/planner'
import {
  RESULT_CONTRACT_VERSION,
  classifyEvaluation,
  createEvaluation,
  createTruncatedDiagnosticFixture,
  findNonFiniteNumbers,
  hashCandidateEvidence,
  notValidatedRecord,
  validateEvaluationInvariants,
  type CandidateEvaluation,
  type CandidateRecord,
  type DiagnosticReplayEligibility,
  type FailureCategory,
  type GenerationStatus,
  type ValidationRecord,
  type ValidationStatus,
} from '../src/simulation/resultContract'
import { simulate, type SimulationScenario } from '../src/simulation/simulate'

/**
 * V0.1-6 结果契约与受控失败证据脚本。
 * 运行：npx tsx scripts/v01-result-contract.ts
 * 输出：test-results/v01/result-contract.json（可用 V01_OUT 覆盖，相对当前工作目录解析）。
 * 所有算法样例都由真实 planner / validateCompiledSequence / simulate 实际运行得到；
 * 标记为 contract-probe 的条目是直接构造的非法组合，仅用于证明门禁不可绕过。
 */

const ROBOT = AXIS_6R
const home = HOME_JOINTS_DEG.map(degToRad)
const initialState = createInitialWorkcellState(WORKCELL)
const restPlaced = getWorkpieceRestPose(WORKCELL).placed
const defaultTarget = (): { position: Vec3; quaternion: Quat } => ({
  position: [...restPlaced] as Vec3,
  quaternion: yawQuaternion(degToRad(WORKCELL.target.yawDeg)),
})

const TOWER_1_POSITION: Vec3 = [0.25, WORKCELL.tableTopY + 0.17, 0]
// 第二座塔固定放在原 tower 场景“经安全位（viaHome）绕行”时夹持物经过的位置（home→placeAbove t=0.5），
// 用于阻断确定性 viaHome 绕行，使 carry-transit 搜索真正依赖 RRT-Connect。坐标由真实 carriedOBB 采样得到并固定。
const TOWER_2_POSITION: Vec3 = [0.4, 1.103, 0.198]

const DEFAULT_SEARCH_BUDGET = { approach: 1500, transit: 1800, return: 1600 }
const DEFAULT_IK_MAX_ITERATIONS = 180
const RRT_SEED_HEX = '0x5eed6a1b'

function round(value: number, digits = 3): number {
  return Number(value.toFixed(digits))
}

function elapsed(since: number): number {
  return round(performance.now() - since)
}

function countBy(values: readonly string[]): Record<string, number> {
  const counts: Record<string, number> = {}
  for (const value of values) counts[value] = (counts[value] ?? 0) + 1
  return counts
}

function describeAssets(state: WorkcellState): Record<string, unknown> {
  const project = (asset: (typeof state.workpieces)[number]) => ({
    id: asset.id,
    code: asset.code,
    kind: asset.kind,
    category: asset.category,
    position: [...asset.position],
    quaternion: [...asset.quaternion],
  })
  return {
    activeWorkpieceId: state.activeWorkpieceId,
    workpieces: state.workpieces.map(project),
    obstacles: state.obstacles.map(project),
  }
}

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

function baseRequest(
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
    robot: ROBOT,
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

function fixedInputs(state: WorkcellState, target: { position: Vec3; quaternion: Quat }, extra: Record<string, unknown> = {}): Record<string, unknown> {
  return {
    robotId: ROBOT.id,
    robotModel: ROBOT.model,
    startJointsDeg: [...HOME_JOINTS_DEG],
    target: {
      position: [...target.position],
      quaternion: [...target.quaternion],
      yawDeg: round(
        (Math.atan2(
          2 * (target.quaternion[3] * target.quaternion[1] + target.quaternion[0] * target.quaternion[2]),
          1 - 2 * (target.quaternion[1] * target.quaternion[1] + target.quaternion[0] * target.quaternion[0]),
        ) *
          180) /
          Math.PI,
        4,
      ),
    },
    ...describeAssets(state),
    ...extra,
  }
}

function findUndefinedLeaves(value: unknown, path = '$'): string[] {
  if (value === undefined) return [path]
  if (Array.isArray(value)) return value.flatMap((item, index) => findUndefinedLeaves(item, `${path}[${index}]`))
  if (value && typeof value === 'object') {
    return Object.entries(value as Record<string, unknown>).flatMap(([key, item]) => findUndefinedLeaves(item, `${path}.${key}`))
  }
  return []
}

interface LegacyEvidence {
  errorCode: string | null
  equivalentErrorCode: string | null
  stage: string | null
  detail: string | null
  objectId: string | null
  note: string | null
}

interface CaseExpectation {
  legacyErrorCode?: string | null
  category: FailureCategory | null
  phase?: string | null
  generation: GenerationStatus
  validationStatus: ValidationStatus
  permit: boolean
  replay: DiagnosticReplayEligibility
}

interface RawCase {
  id: string
  title: string
  description: string
  inputs: Record<string, unknown>
  construction: string
  legacy: LegacyEvidence
  evaluation: CandidateEvaluation
  durationMs: number
  timings: Record<string, number | null>
  expected: CaseExpectation
  extra?: Record<string, unknown>
}

function legacyFromResult(result: PlanResult): LegacyEvidence {
  if (result.ok) {
    return {
      errorCode: null,
      equivalentErrorCode: null,
      stage: null,
      detail: null,
      objectId: null,
      note: '规划成功，无 legacy error code。',
    }
  }
  return {
    errorCode: result.error.code,
    equivalentErrorCode: null,
    stage: result.error.stage ?? null,
    detail: result.error.detail,
    objectId: result.error.objectId ?? null,
    note: null,
  }
}

function buildCaseEntry(raw: RawCase): Record<string, unknown> {
  const { evaluation } = raw
  const { candidate, validation } = evaluation
  const classification = classifyEvaluation(evaluation)
  const invariants = validateEvaluationInvariants(evaluation)
  const jsonText = JSON.stringify(evaluation)
  let jsonRoundtripEqual = false
  try {
    jsonRoundtripEqual = JSON.stringify(JSON.parse(jsonText)) === jsonText
  } catch {
    jsonRoundtripEqual = false
  }
  const nonFinitePaths = findNonFiniteNumbers(evaluation)
  const undefinedPaths = findUndefinedLeaves(evaluation)
  const sampleCount =
    candidate.generation === 'complete'
      ? (candidate.sequence?.samples.length ?? 0)
      : candidate.generation === 'partial'
        ? (candidate.partial?.samples.length ?? 0)
        : 0
  const expectationChecks = {
    legacyErrorCode: (raw.legacy.errorCode ?? null) === (raw.expected.legacyErrorCode ?? null),
    category: classification.category === raw.expected.category,
    phase: raw.expected.phase === undefined ? true : classification.phase === raw.expected.phase,
    generation: candidate.generation === raw.expected.generation,
    validationStatus: validation.status === raw.expected.validationStatus,
    permit: evaluation.permit.normalExecution === raw.expected.permit,
    replay: evaluation.replay.eligibility === raw.expected.replay,
  }
  const allExpectationsPassed = Object.values(expectationChecks).every(Boolean)
  return {
    id: raw.id,
    title: raw.title,
    description: raw.description,
    inputs: raw.inputs,
    construction: raw.construction,
    legacy: raw.legacy,
    classification,
    generation: candidate.generation,
    validationStatus: validation.status,
    permit: evaluation.permit,
    replay: evaluation.replay,
    candidate: {
      id: candidate.id,
      source: candidate.source,
      generation: candidate.generation,
      sequencePresent: candidate.sequence !== null,
      sampleCount,
      sampleHash: hashCandidateEvidence(candidate),
      partial:
        candidate.partial === null
          ? null
          : {
              sampleCount: candidate.partial.samples.length,
              failureIndex: candidate.partial.failureIndex,
              failureAtTime: candidate.partial.failureAtTime,
              nextMissingTime: candidate.partial.nextMissingTime,
              nextMissingStepId: candidate.partial.nextMissingStepId,
              lastValidPose: candidate.partial.lastValidPose,
              note: candidate.partial.note,
            },
      failure: candidate.failure,
      provenance: candidate.provenance,
    },
    validation: {
      candidateId: validation.candidateId,
      status: validation.status,
      samples: validation.samples,
      substeps: validation.substeps,
      legacyFailuresCount: validation.failures.length,
      legacyFailuresPreview: validation.failures.slice(0, 5),
      violationCount: validation.violations.length,
      violationCodes: countBy(validation.violations.map((violation) => violation.code)),
      eventCount: validation.events.length,
      violationSamples: validation.violations.slice(0, 5),
      eventSamples: validation.events.slice(0, 3),
      checks: validation.checks,
      note: validation.note,
    },
    diagnostics: candidate.failure,
    durationMs: round(raw.durationMs),
    timings: raw.timings,
    invariants: {
      ok: invariants.ok,
      issues: invariants.issues,
      creationIssues: evaluation.issues,
      contract: evaluation.contract,
      expectedContract: RESULT_CONTRACT_VERSION,
      jsonRoundtripEqual,
      nonFinitePaths,
      undefinedPaths,
    },
    expectations: { ...expectationChecks, allPassed: allExpectationsPassed },
    ...(raw.extra ?? {}),
  }
}

async function main(): Promise<void> {
  const runStartedAt = performance.now()
  const outPath = path.resolve(process.cwd(), process.env.V01_OUT ?? path.join('test-results', 'v01', 'result-contract.json'))
  const packageJson = JSON.parse(await readFile(path.resolve(process.cwd(), 'package.json'), 'utf8')) as { version?: string }

  const rawCases: RawCase[] = []

  /* ---------------------------------------------------------------------- */
  /* 1. 正常完整候选                                                          */
  /* ---------------------------------------------------------------------- */
  const defaultScenario = scenarioOf(initialState)
  const tNormalPlan = performance.now()
  const normalResult = planWorkcellMotion(baseRequest(initialState))
  const normalPlanMs = elapsed(tNormalPlan)
  if (!normalResult.ok) throw new Error(`normal plan unexpectedly failed: ${normalResult.error.code} ${normalResult.error.detail}`)
  const tNormalSim = performance.now()
  const normalEvaluation = simulate(normalResult, { robot: ROBOT }, defaultScenario, {
    source: 'auto-planner',
    provenance: {
      origin: 'planWorkcellMotion（自动规划器）成功返回',
      construction: 'V0.1-6 受控样例：默认 6R 场景真实规划成功；simulate(PlanResult) 对同一完整候选调用真实 validateCompiledSequence 复验。',
    },
  })
  const normalSimMs = elapsed(tNormalSim)
  rawCases.push({
    id: 'normal-complete-6r',
    title: '正常完整候选：默认场景 6R 规划成功',
    description: '默认 WORKCELL + P-01 + 默认带面目标；真实 planWorkcellMotion 成功，真实校验通过；complete + passed + permit=true + full-candidate 诊断回放。',
    inputs: fixedInputs(initialState, defaultTarget(), {
      sampleInterval: 0.02,
      solver: {
        ikMaxIterations: DEFAULT_IK_MAX_ITERATIONS,
        searchBudget: DEFAULT_SEARCH_BUDGET,
        rrtSeedHex: RRT_SEED_HEX,
      },
    }),
    construction: '固定默认场景调用 planWorkcellMotion；成功后 simulate(PlanResult) 重新验证同一完整候选（不修改样本）。',
    legacy: legacyFromResult(normalResult),
    evaluation: normalEvaluation,
    durationMs: normalPlanMs + normalSimMs,
    timings: { planMs: normalPlanMs, simulateMs: normalSimMs },
    expected: {
      legacyErrorCode: null,
      category: null,
      phase: null,
      generation: 'complete',
      validationStatus: 'passed',
      permit: true,
      replay: 'full-candidate',
    },
  })

  /* ---------------------------------------------------------------------- */
  /* 2. 已知碰撞完整候选：真实规划器候选 + 校验场景额外加入 O-02 高塔           */
  /* ---------------------------------------------------------------------- */
  const collisionState = structuredClone(initialState)
  const tower1 = createAssetInstance('tower', 2, TOWER_1_POSITION)
  collisionState.obstacles.push(tower1)
  const collisionScenario = scenarioOf(collisionState)
  const tCollision = performance.now()
  const collisionEvaluation = simulate(normalEvaluation.candidate, ROBOT, collisionScenario)
  const collisionMs = elapsed(tCollision)
  rawCases.push({
    id: 'known-collision-complete',
    title: '已知碰撞完整候选：真实规划器候选在校验场景发现碰撞',
    description:
      '候选来自真实规划器在基线场景的成功输出（完整 sequence，样本来自 planner）；校验场景仅额外加入 O-02 高塔 [0.25, 0.95, 0]，由真实 validateCompiledSequence 复验并发现样本级碰撞。未改候选、未放宽校验。',
    inputs: fixedInputs(initialState, defaultTarget(), {
      candidateFrom: 'normal-complete-6r（真实规划器输出，未重新规划、未修改样本）',
      validationSceneExtraObstacles: [
        { id: tower1.id, kind: tower1.kind, position: [...TOWER_1_POSITION], note: '仅加入校验场景，不加入候选生成场景' },
      ],
    }),
    construction:
      '先由真实 planner 在默认场景生成完整候选；再在仅用于校验的场景副本中追加 O-02 tower [0.25, tableTopY + 0.17, 0] 得到校验场景；simulate(candidate, robot, collisionScenario) 调用真实 validateCompiledSequence。候选未被验证器修改，overlay 属于校验场景构造，不属于候选修改。',
    legacy: {
      errorCode: null,
      equivalentErrorCode: 'validation-failed',
      stage: 'validation',
      detail: null,
      objectId: 'P-01',
      note: '本样例通过 simulate 的校验场景复验产生，不是本次 planner 调用直接返回的错误；对同一类边界，planner 的 legacy PlanFailureCode 等价码为 validation-failed（并保留 candidate/validation）。',
    },
    evaluation: collisionEvaluation,
    durationMs: collisionMs,
    timings: { planMs: null, simulateMs: collisionMs },
    expected: {
      legacyErrorCode: null,
      category: 'candidate-validation-failed',
      phase: 'candidate-validation',
      generation: 'complete',
      validationStatus: 'failed',
      permit: false,
      replay: 'full-candidate',
    },
    extra: {
      collisionConstruction: {
        tower: { id: tower1.id, kind: tower1.kind, position: [...TOWER_1_POSITION] },
        candidateSampleCount: collisionEvaluation.candidate.sequence?.samples.length ?? 0,
        retainedSequenceUnchanged: hashCandidateEvidence(collisionEvaluation.candidate) === hashCandidateEvidence(normalEvaluation.candidate),
        candidateId: collisionEvaluation.candidate.id,
        equivalentLegacyErrorCode: 'validation-failed',
      },
    },
  })

  /* ---------------------------------------------------------------------- */
  /* 3. 输入无效                                                              */
  /* ---------------------------------------------------------------------- */
  {
    const t = performance.now()
    const result = planWorkcellMotion(baseRequest(initialState, { startJoints: [0, 0, 0] }))
    const planMs = elapsed(t)
    expectFailure(result)
    const tSim = performance.now()
    const evaluation = simulate(result, ROBOT, defaultScenario)
    const simMs = elapsed(tSim)
    rawCases.push({
      id: 'input-invalid-start-joints',
      title: '输入无效：错误长度的 startJoints',
      description: '真实 planner 收到 startJoints=[0,0,0]（机器人有 6 个关节）→ legacy invalid-start，正式分类 input-invalid；generation=none、无 sequence、无执行许可、无回放。',
      inputs: fixedInputs(initialState, defaultTarget(), {
        startJoints: [0, 0, 0],
        expectedJointCount: ROBOT.joints.length,
      }),
      construction: '固定错误 startJoints 调用真实 planWorkcellMotion；失败结果经 simulate 转成 none 候选（不生成任何轨迹样本）。',
      legacy: legacyFromResult(result),
      evaluation,
      durationMs: planMs + simMs,
      timings: { planMs, simulateMs: simMs },
      expected: {
        legacyErrorCode: 'invalid-start',
        category: 'input-invalid',
        phase: 'input',
        generation: 'none',
        validationStatus: 'not-validated',
        permit: false,
        replay: 'none',
      },
    })
  }

  /* ---------------------------------------------------------------------- */
  /* 4. 几何不可达：moved conveyor far target                                 */
  /* ---------------------------------------------------------------------- */
  {
    const movedCell = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [-0.08, 0.2] })
    const movedState = createInitialWorkcellState(movedCell)
    const movedTarget = { position: [0.2, 0.886, 0.56] as Vec3, quaternion: yawQuaternion(degToRad(-31.6)) }
    const t = performance.now()
    const result = planWorkcellMotion(baseRequest(movedState, { cell: movedCell, target: movedTarget }))
    const planMs = elapsed(t)
    expectFailure(result)
    const tSim = performance.now()
    const evaluation = simulate(result, ROBOT, scenarioOf(movedState, movedCell, movedTarget))
    const simMs = elapsed(tSim)
    const diagnostics = result.error.diagnostics
    rawCases.push({
      id: 'geometric-unreachable-conveyor-far',
      title: '几何不可达：传送带远移后的 far target（解析腕心臂展上界）',
      description:
        'moved conveyor（2.4 m 宽，conveyorOffset [-0.08, 0.2]）目标 [0.2, 0.886, 0.56] yaw -31.6°：6R 请求位姿的 J5 腕心到肩距离需求 0.941 m 超过解析上界 0.880 m → 几何不可达；legacy 仍为 place-unreachable。IK 有限种子自身为 not-converged/stagnated，不作为不可达依据。',
      inputs: fixedInputs(movedState, movedTarget, {
        cellLayout: 'getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [-0.08, 0.2] })',
        solver: { ikMaxIterations: DEFAULT_IK_MAX_ITERATIONS, searchBudget: DEFAULT_SEARCH_BUDGET },
      }),
      construction:
        '固定 moved conveyor 场景调用真实 planWorkcellMotion；失败诊断中的 geometric 由 analyzeWristReachBound 对请求目标位姿计算（6R/6RW 链结构 Y–Z–Z–X–Z–X 的必要条件上界），IK 末态与全部失败尝试汇总一并保留。',
      legacy: legacyFromResult(result),
      evaluation,
      durationMs: planMs + simMs,
      timings: { planMs, simulateMs: simMs },
      expected: {
        legacyErrorCode: 'place-unreachable',
        category: 'geometric-unreachable',
        phase: 'ik-solve',
        generation: 'none',
        validationStatus: 'not-validated',
        permit: false,
        replay: 'none',
      },
      extra: {
        geometricEvidence: diagnostics?.geometric ?? null,
        terminalIk: diagnostics?.ik
          ? {
              stage: diagnostics.ik.stage,
              poseKind: diagnostics.ik.poseKind,
              status: diagnostics.ik.status,
              reason: diagnostics.ik.reason,
              outcome: diagnostics.ik.outcome,
              iterations: diagnostics.ik.iterations,
              positionError: diagnostics.ik.positionError,
              orientationError: diagnostics.ik.orientationError,
              seedsTried: diagnostics.ik.seedsTried,
              maxIterations: diagnostics.ik.maxIterations,
              lastJointsSource: diagnostics.ik.lastJointsSource,
            }
          : null,
        boundaryNote:
          '最终分类依据是解析臂展上界（requiredReachM - maxReachM = marginM > 0），不是有限种子/迭代结果；若去掉该解析证据，仅凭 IK not-converged 只能判为 ik-not-converged。',
      },
    })
  }

  /* ---------------------------------------------------------------------- */
  /* 5. IK 未收敛：默认场景 + ikMaxIterations=0                               */
  /* ---------------------------------------------------------------------- */
  {
    const t = performance.now()
    const result = planWorkcellMotion(baseRequest(initialState, { ikMaxIterations: 0 }))
    const planMs = elapsed(t)
    expectFailure(result)
    const tSim = performance.now()
    const evaluation = simulate(result, ROBOT, defaultScenario)
    const simMs = elapsed(tSim)
    const diagnostics = result.error.diagnostics
    rawCases.push({
      id: 'ik-not-converged-zero-iterations',
      title: 'IK 未收敛：默认场景 + ikMaxIterations=0',
      description:
        '同一默认 6R 请求只把点位 IK 最大迭代设为 0（受控实验；默认 180 不变）→ 5 个取件接近高度全部 iteration-limit、iterations=0；类别 ik-not-converged；保留末态 lastJoints/残差/种子/预算；generation=none、无 sequence、无许可、无回放。',
      inputs: fixedInputs(initialState, defaultTarget(), {
        ikMaxIterations: 0,
        ikMaxIterationsDefault: DEFAULT_IK_MAX_ITERATIONS,
        solverNote: '仅 solveAtPose（取件/放置点位 IK）使用 ikMaxIterations；MoveL 连续逆解保持 120。',
        searchBudget: DEFAULT_SEARCH_BUDGET,
      }),
      construction: '固定默认场景，仅设置 ikMaxIterations=0 调用真实 planWorkcellMotion；不修改算法、不修改目标或碰撞检查。',
      legacy: legacyFromResult(result),
      evaluation,
      durationMs: planMs + simMs,
      timings: { planMs, simulateMs: simMs },
      expected: {
        legacyErrorCode: 'pick-unreachable',
        category: 'ik-not-converged',
        phase: 'ik-solve',
        generation: 'none',
        validationStatus: 'not-validated',
        permit: false,
        replay: 'none',
      },
      extra: {
        terminalIk: diagnostics?.ik
          ? {
              stage: diagnostics.ik.stage,
              poseKind: diagnostics.ik.poseKind,
              status: diagnostics.ik.status,
              reason: diagnostics.ik.reason,
              outcome: diagnostics.ik.outcome,
              iterations: diagnostics.ik.iterations,
              positionError: diagnostics.ik.positionError,
              orientationError: diagnostics.ik.orientationError,
              seedsTried: diagnostics.ik.seedsTried,
              seedCount: diagnostics.ik.seedCount,
              usedSeedIndex: diagnostics.ik.usedSeedIndex,
              maxIterations: diagnostics.ik.maxIterations,
              lastJoints: diagnostics.ik.lastJoints,
              lastJointsSource: diagnostics.ik.lastJointsSource,
            }
          : null,
        ikAttempts: diagnostics?.ikAttempts ?? null,
        boundaryNote: '仅表示当前规划条件（ikMaxIterations=0）下未找到；不写不可达/不存在。',
      },
    })
  }

  /* ---------------------------------------------------------------------- */
  /* 6. 搜索预算耗尽：tower + 阻断 viaHome 的第二座塔，transit=1                */
  /* ---------------------------------------------------------------------- */
  let budgetState: WorkcellState | null = null
  {
    const state = structuredClone(initialState)
    state.obstacles.push(createAssetInstance('tower', 2, TOWER_1_POSITION), createAssetInstance('tower', 3, TOWER_2_POSITION))
    budgetState = state
    const target = defaultTarget()
    const t = performance.now()
    const result = planWorkcellMotion(baseRequest(state, { searchBudget: { transit: 1 } }))
    const planMs = elapsed(t)
    expectFailure(result)
    const tSim = performance.now()
    const evaluation = simulate(result, ROBOT, scenarioOf(state))
    const simMs = elapsed(tSim)
    const diagnostics = result.error.diagnostics
    rawCases.push({
      id: 'search-budget-exhausted-tower-transit-1',
      title: '搜索预算耗尽：双塔阻断 + transit=1（carry-transit RRT-Connect 1 次迭代耗尽）',
      description:
        '在 tests/planner.test.ts 的 tower 固定场景（O-02 at [0.25, 0.95, 0]）基础上，再固定加入第二座 O-03 高塔 [0.4, 1.103, 0.198] 阻断经安全位（viaHome）的确定性绕行，使夹持转运搜索必须依赖 RRT-Connect。searchBudget.transit=1 → path-blocked / carry-transit；search-budget-exhausted；无完整候选；不写成碰撞事件或已证明无解。',
      inputs: fixedInputs(state, target, {
        searchBudget: { transit: 1 },
        searchBudgetDefault: DEFAULT_SEARCH_BUDGET,
        rrt: { algorithm: 'RRT-Connect', seed: RRT_SEED_HEX, stepSizeRad: 0.24, searchMaxRadStep: 0.006, shortcutAttempts: 70 },
      }),
      construction:
        '在默认场景追加 O-02 [0.25, 0.95, 0] 与 O-03 [0.4, 1.103, 0.198] 两座固定高塔；真实 planWorkcellMotion 使用 searchBudget={transit:1}（approach 1500 / return 1600 默认）。searchAttempts 实证 approach 为 direct-path（0 次迭代），carry-transit 跑满 1 次 RRT 迭代后预算耗尽。',
      legacy: legacyFromResult(result),
      evaluation,
      durationMs: planMs + simMs,
      timings: { planMs, simulateMs: simMs },
      expected: {
        legacyErrorCode: 'path-blocked',
        category: 'search-budget-exhausted',
        phase: 'path-search',
        generation: 'none',
        validationStatus: 'not-validated',
        permit: false,
        replay: 'none',
      },
      extra: {
        rrtSearch: diagnostics?.search ?? null,
        searchAttempts: diagnostics?.searchAttempts ?? [],
        boundaryNote: '预算耗尽时 actualIterations === configuredBudget；detail/wording 统一使用“当前规划条件下未找到”，并注明不构成全局无解证明。',
      },
    })
  }

  /* ---------------------------------------------------------------------- */
  /* 7. IK 收敛但被碰撞排除：moved bin [-0.2, 0.2]                            */
  /* ---------------------------------------------------------------------- */
  {
    const binCell = getCellForWidth(WORKCELL, 2.4, { binOffset: [-0.2, 0.2] })
    const binState = createInitialWorkcellState(binCell)
    const binTarget = { position: [0.2, 0.886, 0.36] as Vec3, quaternion: yawQuaternion(degToRad(-19.8)) }
    const t = performance.now()
    const result = planWorkcellMotion(baseRequest(binState, { cell: binCell, target: binTarget }))
    const planMs = elapsed(t)
    expectFailure(result)
    const tSim = performance.now()
    const evaluation = simulate(result, ROBOT, scenarioOf(binState, binCell, binTarget))
    const simMs = elapsed(tSim)
    const diagnostics = result.error.diagnostics
    rawCases.push({
      id: 'ik-collision-blocked-moved-bin',
      title: 'IK 收敛但被碰撞排除：moved bin [-0.2, 0.2]',
      description:
        'moved bin（binOffset [-0.2, 0.2]）取件：多组 IK 种子收敛但夹爪/腕部被障碍与自身关节折叠边界排除；IK 收敛解全部被碰撞筛选拒绝 → ik-collision-blocked；legacy 仍为 pick-unreachable；不写成几何不可达或已证明无解。',
      inputs: fixedInputs(binState, binTarget, {
        cellLayout: 'getCellForWidth(WORKCELL, 2.4, { binOffset: [-0.2, 0.2] })',
        solver: { ikMaxIterations: DEFAULT_IK_MAX_ITERATIONS, searchBudget: DEFAULT_SEARCH_BUDGET },
      }),
      construction: '固定 moved bin 场景调用真实 planWorkcellMotion；被拒候选摘要来自真实 solveIK 收敛解与碰撞筛选 hits（joints + 对象对）。',
      legacy: legacyFromResult(result),
      evaluation,
      durationMs: planMs + simMs,
      timings: { planMs, simulateMs: simMs },
      expected: {
        legacyErrorCode: 'pick-unreachable',
        category: 'ik-collision-blocked',
        phase: 'collision-screening',
        generation: 'none',
        validationStatus: 'not-validated',
        permit: false,
        replay: 'none',
      },
      extra: {
        rejectedCandidateCount: diagnostics?.rejectedCandidateCount ?? null,
        rejectedCandidatesRecorded: diagnostics?.rejectedCandidates.length ?? null,
        convergedButBlocked: diagnostics?.convergedButBlocked ?? null,
        rejectedPairCounts: diagnostics?.ikAttempts?.rejectedPairCounts ?? [],
        ikAttemptsSummary: diagnostics?.ikAttempts ?? null,
        boundaryNote: '“IK 收敛解被碰撞排除”不等同于几何不可达；detail/wording 使用“当前规划条件下未找到”。',
      },
    })
  }

  /* ---------------------------------------------------------------------- */
  /* 8. 部分候选诊断夹具：显式截断，不冒充规划器输出                            */
  /* ---------------------------------------------------------------------- */
  let partialCandidate: CandidateRecord | null = null
  {
    const complete = normalEvaluation.candidate.sequence as CompiledSequence
    const firstTransitIndex = complete.samples.findIndex((sample) => sample.stepIndex === 4)
    if (firstTransitIndex <= 0) throw new Error('unexpected default sequence layout: no transit step')
    const cutIndex = firstTransitIndex + 10
    partialCandidate = createTruncatedDiagnosticFixture(complete, {
      cutIndex,
      sourceCandidateId: normalEvaluation.candidate.id,
    })
    const t = performance.now()
    const evaluation = simulate(partialCandidate, ROBOT, defaultScenario)
    const ms = elapsed(t)
    rawCases.push({
      id: 'partial-candidate-diagnostic-fixture',
      title: '部分候选诊断夹具：从真实完整轨迹显式截断（diagnostic-fixture）',
      description:
        '由 normal-complete-6r 的真实完整轨迹截断得到：保留前 cutIndex 个样本（进入 step-05 转运段 10 个样本），source=diagnostic-fixture、generation=partial、sequence=null；保留部分样本 + 最后有效姿态 + 失败位置；仅 partial-samples 诊断回放、无执行许可；不冒充 auto-planner 实际输出。',
      inputs: {
        sourceCandidateId: normalEvaluation.candidate.id,
        sourceSampleCount: complete.samples.length,
        cutIndex,
        keptSampleCount: cutIndex,
        keptStepRange: [0, complete.samples[cutIndex - 1].stepIndex],
        nextMissingStepId: partialCandidate.partial?.nextMissingStepId ?? null,
        note: 'diagnostic-fixture（非规划器错误返回）；legacy error code 不适用。',
      },
      construction: `由真实完整轨迹（${complete.samples.length} 样本）在第 ${cutIndex} 个样本处截断：保留前 ${cutIndex} 个样本（与原始样本逐位一致），丢弃其余样本；不生成任何 CompiledSequence，不修改验证器。`,
      legacy: {
        errorCode: null,
        equivalentErrorCode: null,
        stage: 'diagnostic-fixture',
        detail: partialCandidate.failure?.wording ?? null,
        objectId: null,
        note: '显式构造的 diagnostic-fixture，不是 planner 实际输出，因此没有 legacy PlanFailureCode。',
      },
      evaluation,
      durationMs: ms,
      timings: { planMs: null, simulateMs: ms },
      expected: {
        legacyErrorCode: null,
        category: 'partial-candidate',
        phase: 'diagnostic-fixture',
        generation: 'partial',
        validationStatus: 'incomplete',
        permit: false,
        replay: 'partial-samples',
      },
      extra: {
        sourceCandidateId: normalEvaluation.candidate.id,
        cutIndex,
        lastValidPose: partialCandidate.partial?.lastValidPose ?? null,
        failureIndex: partialCandidate.partial?.failureIndex ?? null,
        failureAtTime: partialCandidate.partial?.failureAtTime ?? null,
        nextMissingTime: partialCandidate.partial?.nextMissingTime ?? null,
        fixtureDisclosure: 'diagnostic-fixture：明确披露来源与截断过程；sequence 字段为 null，仅 partial.samples 保留部分证据。',
      },
    })
  }

  /* ---------------------------------------------------------------------- */
  /* 9. 控制组：证明“预算耗尽”场景在默认预算下可解，且原 tower 场景不依赖 RRT     */
  /* ---------------------------------------------------------------------- */
  const controls: Record<string, unknown>[] = []
  {
    // 9a. 原始 tower 固定场景 + transit=1：仍成功（viaHome 确定性绕行，不消耗 RRT 迭代）。
    const state = structuredClone(initialState)
    state.obstacles.push(createAssetInstance('tower', 2, TOWER_1_POSITION))
    const t = performance.now()
    const result = planWorkcellMotion(baseRequest(state, { searchBudget: { transit: 1 } }))
    const ms = elapsed(t)
    controls.push({
      id: 'control-original-tower-transit-1',
      description:
        '原始 tests/planner.test.ts tower 固定场景 + transit=1：实测仍成功；step-05/06 路点经安全位 home（deterministic viaHome detour），未消耗 RRT 迭代。因此预算耗尽样例不能直接由原始 tower 场景构造，需要阻断 viaHome 的固定第二座塔。',
      plannerOk: result.ok,
      legacyErrorCode: result.ok ? null : result.error.code,
      sampleCount: result.ok ? result.sequence.samples.length : null,
      waypointCounts: result.ok ? result.sequence.steps.map((step) => step.waypoints?.length ?? 0) : null,
      transitUsesHomeWaypoint: result.ok ? result.sequence.steps[5].waypoints?.some((point) => point.every((value, index) => Math.abs(value - home[index]) < 1e-9)) ?? false : null,
      durationMs: ms,
      note: result.ok ? 'transit=1 仍成功，说明原 tower 场景经 viaHome 绕行；预算未成为瓶颈。' : 'unexpected failure',
    })
  }
  {
    // 9b. 预算耗尽样例同场景 + 默认预算：实际规划成功（证明不是无解场景）。
    if (!budgetState) throw new Error('budget state missing')
    const t = performance.now()
    const result = planWorkcellMotion(baseRequest(budgetState))
    const ms = elapsed(t)
    controls.push({
      id: 'control-budget-scene-default-budget',
      description:
        'search-budget-exhausted-tower-transit-1 的同一双塔场景改用默认预算（approach 1500 / transit 1800 / return 1600）：真实规划器成功并完成内部解后校验，说明 transit=1 的失败是预算耗尽而非场景无解。',
      plannerOk: result.ok,
      legacyErrorCode: result.ok ? null : result.error.code,
      sampleCount: result.ok ? result.sequence.samples.length : null,
      waypointCounts: result.ok ? result.sequence.steps.map((step) => step.waypoints?.length ?? 0) : null,
      durationMs: ms,
      note: result.ok ? 'planner returned ok；其内部 validateCompiledSequence 已通过（未在此控制组再次 simulate）。' : result.error.detail,
    })
  }

  /* ---------------------------------------------------------------------- */
  /* 10. 契约门禁探针：直接构造非法组合（明确不是算法样例）                     */
  /* ---------------------------------------------------------------------- */
  interface ProbeResult {
    id: string
    kind: 'contract-probe'
    description: string
    candidateId: string
    validationCandidateId: string
    expected: {
      permit: boolean
      replay: DiagnosticReplayEligibility
      invariantsOk: boolean
      requiredIssueCodes: string[]
    }
    actual: {
      permit: boolean
      replay: DiagnosticReplayEligibility
      invariantsOk: boolean
      issueCodes: string[]
      permitReason: string
      replayReason: string
    }
    forgedPermitTrue: { invariantsOk: boolean; issueCodes: string[] }
    passed: boolean
  }

  function probe(
    id: string,
    description: string,
    candidate: CandidateRecord,
    validation: ValidationRecord,
    expected: ProbeResult['expected'],
    forgeReplay?: DiagnosticReplayEligibility,
  ): ProbeResult {
    const evaluation = createEvaluation(candidate, validation)
    const invariants = validateEvaluationInvariants(evaluation)
    const issueCodes = invariants.issues.map((issue) => issue.code)
    const forged = structuredClone(evaluation)
    forged.permit = { normalExecution: true, reason: 'forged by contract probe' }
    if (forgeReplay) forged.replay = { eligibility: forgeReplay, reason: 'forged by contract probe' }
    const forgedInvariants = validateEvaluationInvariants(forged)
    const forgedCodes = forgedInvariants.issues.map((issue) => issue.code)
    const actual = {
      permit: evaluation.permit.normalExecution,
      replay: evaluation.replay.eligibility,
      invariantsOk: invariants.ok,
      issueCodes,
      permitReason: evaluation.permit.reason,
      replayReason: evaluation.replay.reason,
    }
    const passed =
      actual.permit === expected.permit &&
      actual.replay === expected.replay &&
      actual.invariantsOk === expected.invariantsOk &&
      expected.requiredIssueCodes.every((code) => issueCodes.includes(code)) &&
      forgedInvariants.ok === false &&
      forgedCodes.includes('permit-escalation') &&
      (forgeReplay ? forgedCodes.includes('replay-escalation') : true)
    return {
      id,
      kind: 'contract-probe',
      description,
      candidateId: candidate.id,
      validationCandidateId: validation.candidateId,
      expected,
      actual,
      forgedPermitTrue: { invariantsOk: forgedInvariants.ok, issueCodes: forgedCodes },
      passed,
    }
  }

  const gateProbes: ProbeResult[] = []
  {
    const normalCandidate = normalEvaluation.candidate
    const normalValidation = normalEvaluation.validation

    // P1: 完整 + not-validated → 未验证不得通过（但完整候选可见）；伪造 permit=true 被拒。
    gateProbes.push(
      probe(
        'probe-complete-not-validated',
        '完整候选 + not-validated：permit=false、replay=full-candidate（仅查看）；伪造 permit=true 触发 permit-escalation。',
        normalCandidate,
        notValidatedRecord(normalCandidate.id, 'not-validated', '契约探针：完整候选未验证'),
        { permit: false, replay: 'full-candidate', invariantsOk: true, requiredIssueCodes: [] },
      ),
    )

    // P2: none + passed（借用真实通过验证的形状，但 candidateId 指向 none 候选）。
    const wrongStartResult = planWorkcellMotion(baseRequest(initialState, { startJoints: [0, 0, 0] }))
    if (wrongStartResult.ok) throw new Error('expected invalid start probe to fail')
    const noneCandidate = simulate(wrongStartResult, ROBOT, defaultScenario).candidate
    gateProbes.push(
      probe(
        'probe-none-passed',
        'none 候选 + passed 验证：不能借 passed 获得许可；issues 含 passed-without-complete-generation；replay=none；伪造 permit=true 被拒。',
        noneCandidate,
        { ...normalValidation, candidateId: noneCandidate.id, status: 'passed' },
        {
          permit: false,
          replay: 'none',
          invariantsOk: false,
          requiredIssueCodes: ['passed-without-complete-generation'],
        },
      ),
    )

    // P3: partial + passed。
    if (!partialCandidate) throw new Error('partial candidate missing')
    gateProbes.push(
      probe(
        'probe-partial-passed',
        'partial 候选 + passed 验证：不能声称完整通过或 full-candidate；issues 含 passed-without-complete-generation 与 validation-sample-count-mismatch；同时伪造 permit 与 replay 均被拒。',
        partialCandidate,
        { ...normalValidation, candidateId: partialCandidate.id, status: 'passed' },
        {
          permit: false,
          replay: 'partial-samples',
          invariantsOk: false,
          requiredIssueCodes: ['passed-without-complete-generation', 'validation-sample-count-mismatch'],
        },
        'full-candidate',
      ),
    )

    // P4: candidateId 不匹配。
    gateProbes.push(
      probe(
        'probe-candidate-id-mismatch',
        'candidateId 不匹配：验证结果不得套用到其他候选；permit=false、replay 降级 none；issues 含 validation-candidate-mismatch；伪造 permit=true 被拒。',
        normalCandidate,
        { ...normalValidation, candidateId: 'candidate:someone-else:0000000000000000' },
        {
          permit: false,
          replay: 'none',
          invariantsOk: false,
          requiredIssueCodes: ['validation-candidate-mismatch'],
        },
      ),
    )
  }

  /* ---------------------------------------------------------------------- */
  /* 组装输出                                                                  */
  /* ---------------------------------------------------------------------- */
  const cases = rawCases.map(buildCaseEntry)
  const allInvariantsOk = cases.every((entry) => {
    const invariants = (entry as { invariants?: { ok?: boolean; jsonRoundtripEqual?: boolean; nonFinitePaths?: unknown[]; undefinedPaths?: unknown[] } }).invariants
    return (
      invariants?.ok === true &&
      invariants?.jsonRoundtripEqual === true &&
      invariants?.nonFinitePaths?.length === 0 &&
      invariants?.undefinedPaths?.length === 0
    )
  })
  const allExpectationsPassed = rawCases.every((_raw, index) => {
    const entry = cases[index] as { expectations?: { allPassed?: boolean } }
    return entry.expectations?.allPassed === true
  })
  const allGateProbesPassed = gateProbes.every((item) => item.passed)
  const normalEntry = cases[0] as {
    validation: { checks: { collisionModel: string; maxSubstepAngleRad: number; maxSubstepLinearM: number; contactToleranceM: number } }
  }
  const normalChecks = normalEntry.validation.checks

  const payload = {
    schema: 'seekdelta.v01.result-contract-evidence/1',
    contractVersion: RESULT_CONTRACT_VERSION,
    generatedAt: new Date().toISOString(),
    environment: {
      node: process.version,
      platform: process.platform,
      arch: process.arch,
      osRelease: release(),
      cwd: process.cwd(),
      packageName: 'seekdelta',
      packageVersion: packageJson.version ?? null,
      command: 'npx tsx scripts/v01-result-contract.ts',
      argv: process.argv.slice(2),
      outputPath: outPath,
      V01_OUT: process.env.V01_OUT ?? null,
    },
    contract: {
      module: 'src/simulation/resultContract.ts',
      contractVersion: RESULT_CONTRACT_VERSION,
      simulateEntry: 'simulate(plan, model, scenario, settings) in src/simulation/simulate.ts',
      planner: 'planWorkcellMotion / validateCompiledSequence in src/simulation/planner.ts',
      layers: ['generation', 'validation', 'permit.normalExecution', 'replay.eligibility'],
      hardRules: [
        'permit.normalExecution=true 仅当 generation=complete 且 validation.status=passed 且 candidateId 匹配且验证覆盖全部候选样本且无 violations/events',
        '完整但验证失败保留完整原候选与原样本；permit=false，replay=full-candidate',
        'partial/none 不得携带 CompiledSequence；partial 仅 partial-samples 回放；none 回放为 none',
        'not-validated 不得视为通过；failed 必须有结构化 violations/events；passed 不得有 violations',
        'candidateId 不匹配时许可与回放均降级；存储的 permit/replay 与推导值不一致会被 validateEvaluationInvariants 拒绝',
      ],
    },
    fixedInputs: {
      robot: {
        id: ROBOT.id,
        name: ROBOT.name,
        model: ROBOT.model,
        dof: ROBOT.dof,
        homeJointsDeg: [...HOME_JOINTS_DEG],
        toolOffset: [...ROBOT.toolOffset],
        reachRadius: ROBOT.reachRadius,
      },
      defaultScene: fixedInputs(initialState, defaultTarget()),
      movedConveyorCell: 'getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [-0.08, 0.2] })',
      movedBinCell: 'getCellForWidth(WORKCELL, 2.4, { binOffset: [-0.2, 0.2] })',
      fixedTowers: [
        { id: 'O-02', kind: 'tower', position: [...TOWER_1_POSITION], note: 'tests/planner.test.ts 新增高障碍固定坐标' },
        { id: 'O-03', kind: 'tower', position: [...TOWER_2_POSITION], note: '阻断 viaHome 确定性绕行的第二座固定塔，来自 carriedOBB(home→placeAbove t=0.5) 实测采样并固定' },
      ],
      solverDefaults: {
        ikMaxIterations: DEFAULT_IK_MAX_ITERATIONS,
        moveLMaxIterations: 120,
        searchBudget: DEFAULT_SEARCH_BUDGET,
        rrt: { algorithm: 'RRT-Connect', seed: RRT_SEED_HEX, seedDecimal: 0x5eed6a1b, stepSizeRad: 0.24, searchMaxRadStep: 0.006, shortcutAttempts: 70 },
      },
      validationPolicy: {
        sampleIntervalDefault: 0.02,
        adaptiveSubsteps: true,
        maxSubstepAngleRad: normalChecks.maxSubstepAngleRad,
        maxSubstepLinearM: normalChecks.maxSubstepLinearM,
        contactToleranceM: normalChecks.contactToleranceM,
        collisionModel: normalChecks.collisionModel,
        sampleLevelFailureSubstepPolicy:
          '样本级违反出现时沿用既有流程不继续子步细扫（substepsChecked=0）；此时结构化 violations 保留全部样本级违例并聚合事件；样本级均安全而子步失败时保留全部子步级违例。',
      },
    },
    cases,
    controls,
    gateProbes,
    summary: {
      caseCount: cases.length,
      gateProbeCount: gateProbes.length,
      allInvariantsOk,
      allExpectationsPassed,
      allGateProbesPassed,
      allPassed: allInvariantsOk && allExpectationsPassed && allGateProbesPassed,
      snapshot: rawCases.map((raw) => {
        const classification = classifyEvaluation(raw.evaluation)
        return {
          id: raw.id,
          legacyErrorCode: raw.legacy.errorCode,
          equivalentLegacyErrorCode: raw.legacy.equivalentErrorCode,
          category: classification.category,
          failurePhase: classification.phase,
          generation: raw.evaluation.candidate.generation,
          validationStatus: raw.evaluation.validation.status,
          permit: raw.evaluation.permit.normalExecution,
          replay: raw.evaluation.replay.eligibility,
          candidateId: raw.evaluation.candidate.id,
          samples: raw.evaluation.candidate.generation === 'complete' ? (raw.evaluation.candidate.sequence?.samples.length ?? 0) : raw.evaluation.candidate.generation === 'partial' ? (raw.evaluation.candidate.partial?.samples.length ?? 0) : 0,
          durationMs: round(raw.durationMs),
        }
      }),
      totalDurationMs: elapsed(runStartedAt),
      limitations: [
        '本证据只覆盖 V0.1-6「失败证据与验证结果边界」的最小契约、受控样例与统一执行入口；不声称整个 V0.1 已通过，也不替代碰撞采样敏感性、近奇异/限位 IK 矩阵、固定种子工作空间采样与正式验收记录。',
        '原始 tests/planner.test.ts tower 固定场景实测由 viaHome 确定性绕行解决（searchBudget 全 0/transit=1 仍成功），不消耗 RRT 迭代；因此 search-budget-exhausted 样例在同一固定场景追加第二座固定 O-03 高塔 [0.4, 1.103, 0.198] 阻断 viaHome 绕行，使 carry-transit 真正依赖 RRT-Connect。control-original-tower-transit-1 与 control-budget-scene-default-budget 给出实测对照。',
        'known-collision-complete 不是 planner 的 validation-failed 错误返回：候选由真实 planner 在基线场景成功生成，再在仅用于校验的场景副本中追加 O-02 高塔后由 simulate 复验失败；legacy 等价错误码为 validation-failed，errorCode 字段如实为 null（本次 planner 调用未返回该码）。',
        '搜索预算耗尽、IK 未收敛与碰撞排除只表述为“当前规划条件下未找到”；geometric-unreachable 仅由 6R/6R WIDE 链结构的解析腕心臂展上界（requiredReach > maxReach）证明。有限种子/迭代失败本身不构成不可达证据。',
        '验证器在样本级违反出现时沿用既有流程跳过子步细扫（substepsChecked=0），结构化 violations 保留全部样本级违例并聚合为可定位事件；纯子步碰撞场景会执行完整子步细扫并保留全部子步级违例。事件区间是“检测到违反的首末样本时刻”，不代表连续时间精确起止。',
        'diagnostics.ik 保留最终决定的 solveAtPose 尝试的完整末态；所有失败尝试的汇总在 diagnostics.ikAttempts；被拒候选列表 diagnostics.rejectedCandidates 最多记录 64 条（rejectedCandidateCount 为实际总数）。',
        '示例坐标/预算均为固定输入；执行耗时与 generatedAt 随机器/运行变化，其余候选 identity 由内容哈希确定，可重复。',
      ],
    },
  }

  await mkdir(path.dirname(outPath), { recursive: true })
  await writeFile(outPath, `${JSON.stringify(payload, null, 2)}\n`, 'utf8')

  // 终端摘要（完整内容在 JSON 中）。
  process.stdout.write(`V0.1-6 result-contract evidence → ${outPath}\n`)
  for (const item of payload.summary.snapshot) {
    process.stdout.write(
      `  ${item.id}: legacy=${item.legacyErrorCode ?? '—'}${item.equivalentLegacyErrorCode ? ` (≈${item.equivalentLegacyErrorCode})` : ''} category=${item.category ?? '—'} phase=${item.failurePhase ?? '—'} | gen=${item.generation} val=${item.validationStatus} permit=${item.permit} replay=${item.replay} samples=${item.samples} ${item.durationMs}ms\n`,
    )
  }
  process.stdout.write(
    `  controls: original-tower-transit-1 ok=${String(controls[0]?.plannerOk)}; budget-scene-default-budget ok=${String(controls[1]?.plannerOk)}\n`,
  )
  process.stdout.write(
    `  gate probes: ${gateProbes.map((item) => `${item.id}=${item.passed ? 'pass' : 'FAIL'}`).join(', ')}\n`,
  )
  process.stdout.write(
    `  invariants=${allInvariantsOk} expectations=${allExpectationsPassed} gateProbes=${allGateProbesPassed} total=${payload.summary.totalDurationMs}ms\n`,
  )
  if (!payload.summary.allPassed) {
    process.exitCode = 1
    process.stderr.write('V0.1-6 evidence contains failed invariants/expectations/gate probes.\n')
  }
}

function expectFailure(result: PlanResult): asserts result is Extract<PlanResult, { ok: false }> {
  if (result.ok) throw new Error('expected planner failure but got ok')
}

main().catch((error: unknown) => {
  process.stderr.write(`${error instanceof Error ? (error.stack ?? error.message) : String(error)}\n`)
  process.exitCode = 1
})
