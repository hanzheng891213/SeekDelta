import { describe, expect, it } from 'vitest'
import {
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  yawQuaternion,
  type WorkcellState,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { SOLVER_SEARCH_BUDGET } from '../src/domain/experimentLog'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import { planFingerprint } from '../src/domain/planLibrary'
import type { MotionPlan } from '../src/domain/motionPlan'
import {
  createDefaultProjectConfig,
  createProjectPackage,
  createProjectRunRecord,
  importProjectPackage,
  parseProjectPackage,
  projectPackageFingerprint,
  projectRunFingerprint,
  runsForPlan,
  serializeProjectPackage,
  validateProjectPackage,
  type CreateProjectRunRecordInput,
  type ProjectPackage,
  type ProjectPackageIndex,
  type ProjectRunFailureInterval,
  type ProjectSceneSnapshot,
} from '../src/domain/projectPackage'
import { AXIS_6R } from '../src/domain/robot'
import {
  classifyEvaluation,
  createEvaluation,
  hashCompiledSequence,
  hashValue,
  validateEvaluationInvariants,
  type CandidateEvaluation,
  type SearchDiagnostic,
} from '../src/simulation/resultContract'
import {
  planWorkcellMotionPlan,
  type PlanFailure,
  type PlanRequest,
  type PlanResult,
} from '../src/simulation/planner'
import { buildTaskBinding, reviewPlanAgainstScenario } from '../src/simulation/planReview'
import { simulate, type SimulationScenario, type SimulationSettings } from '../src/simulation/simulate'

/**
 * V2.0-7 业务案例 5「严重阻挡」的 Node 级（真实规划 + 真实编译/验证 + 项目包往返）证据。
 *
 * 不是浏览器 / UI 归档证据，也不作为 V2.0 阶段通过依据。固定输入如下：
 * - 模型 / 场景：AXIS_6R + 默认工作单元 A-01；在默认 O-01 之上固定加入两座高塔
 *   O-02 [0.25, 0.95, 0]（阻断转运直连）与 O-03 [0.4, 1.103, 0.198]（阻断经安全位绕行）。
 *   这是 v01-result-contract 中已校准过的“高塔阻断 + 经安全位绕行也被阻断”受控场景。
 * - 种子：RRT-Connect 固定种子 0x5eed6a1b（planner 内部常量，与 SOLVER_RANDOM_SEED 一致；
 *   PlanRequest 并不接受 seed 参数，本测试只从真实 search 诊断 / config.solver.randomSeed 记录它）。
 * - 配置：sampleInterval 0.02；solver.searchBudget 保持默认 IK / MoveL / shortcut / seedLimit，
 *   只把三条路径搜索预算（rrtApproachMaxIterations / rrtTransitMaxIterations / rrtReturnMaxIterations）
 *   固定为 1（对应 PlanRequest.searchBudget = { approach: 1, transit: 1, return: 1 }）。
 * - 自动失败尝试：同一请求重复执行，结果应逐位一致。
 * - 人工失败尝试：在“同场景、同种子、仅预算提高到 40”的敏感性对照方案（可解底稿）副本上，
 *   手工把 step-05 / step-06 改成直连关节转运（不绕行 O-02/O-03），其余 8 条指令不动，再交统一 simulate。
 *   对照只为证明“预算 1 耗尽”不是无解证明，绝不是被保存的成功运行；失败尝试只有 RUN-0001 / RUN-0002。
 *
 * 模型表达缺口（按最小合法字段记录，不伪造）：
 * 1. SearchDiagnostic 有 configuredBudget / actualIterations，没有名为 actualBudget 的字段；实际消耗用
 *    actualIterations 表达（预算耗尽时二者相等），不另造同义字段。
 * 2. ProjectRunRecord 只保存预算 map、seed、采样摘要、事件、失败区间与四层结果摘要，不保存逐次
 *    searchAttempts（route/outcome/actualIterations/nodes）或完整轨迹样本；自动失败的原因区间用
 *    failureIntervals（null 边界 + 完整 detail 文案）表达，人工失败的轨迹用 samples.trajectoryFingerprint 引用。
 * 3. 项目包没有独立的“规划请求输入”字段：场景与目标在 scene，方案在 plans（人工输入），配置在 config；
 *    自动失败尝试的固定请求（startJoints/homeJoints/搜索预算）由 scene + config 与固定常量复现。
 * 4. ProjectRunRecord 的 result 没有单独的 formal classification 字段：failureCategory 取 classifyEvaluation
 *    的正式分类；failureCode / failureStage / failureDetail 在有真实 PlanFailure 时取 diagnostics.reason /
 *    stage / 完整 detail（无 candidate.failure 的完整候选验证失败取 classification.reason / phase 与
 *    validation.detail）。失败的完整候选不写入任何 normalExecution=true。
 */

/** 与 planner 的 RRT_SEED / experimentLog 的 SOLVER_RANDOM_SEED 一致。 */
const RRT_SEED = 0x5eed6a1b
const SAMPLE_INTERVAL = 0.02
/** 固定低预算：每条路径搜索最多 1 次 RRT-Connect 迭代。 */
const FIXED_LOW_BUDGET = { approach: 1, transit: 1, return: 1 } as const
/** 仅用于敏感性对照的预算：同场景、同种子、同其余配置下找到绕行路径。 */
const CONTROL_HIGH_BUDGET = { approach: 40, transit: 40, return: 40 } as const
const AUTO_RUN_ID = 'RUN-0001'
const MANUAL_RUN_ID = 'RUN-0002'
const AUTO_RUN_AT = '2026-12-25T04:00:00.000Z'
const MANUAL_RUN_AT = '2026-12-25T04:01:00.000Z'
const PACKAGE_EXPORTED_AT = '2026-12-25T04:02:00.000Z'
const MANUAL_PLAN_ID = 'plan-s1-manual-direct'
const AUTO_UNDETERMINED_PREFIX = '未判定区间（generation=none，未生成任何样本，无法给出样本/时间边界）：'
const MANUAL_FAILURE_PREFIX = '人工直连尝试（底稿为同场景预算 40 的可行方案，手改 step-05/step-06 为直连；验证不消耗搜索预算）：'

function solverBudgetFor(searchBudget: { approach: number; transit: number; return: number }): Record<string, number> {
  return {
    ...SOLVER_SEARCH_BUDGET,
    rrtApproachMaxIterations: searchBudget.approach,
    rrtTransitMaxIterations: searchBudget.transit,
    rrtReturnMaxIterations: searchBudget.return,
  }
}

const FIXED_SOLVER_BUDGET: Record<string, number> = solverBudgetFor(FIXED_LOW_BUDGET)
const CONTROL_SOLVER_BUDGET: Record<string, number> = solverBudgetFor(CONTROL_HIGH_BUDGET)

const AUTO_SIMULATION_SETTINGS: SimulationSettings = {
  source: 'auto-planner',
  provenance: {
    origin: 'V2.0-7 案例 5 自动失败尝试：planWorkcellMotionPlan 在 S1 严重阻挡场景、固定低预算 1 下返回失败（无完整候选）',
    construction:
      'planWorkcellMotionPlan → PlanResult{ok:false} → simulate；不生成任何轨迹样本，只把真实失败诊断与 searchAttempts 写入统一结果契约。',
    modifiedAfterGeneration: false,
    notes: ['搜索预算耗尽不是碰撞事件，也不是无解证明；未授予任何正常执行许可。'],
  },
}

const MANUAL_SIMULATION_SETTINGS: SimulationSettings = {
  source: 'manual',
  provenance: {
    origin:
      'V2.0-7 案例 5 人工失败尝试：在 S1 预算 40 可解底稿副本上手改 step-05/step-06 为直连关节转运（未绕行 O-02/O-03）',
    construction:
      '复制预算 40 的 S1 可解方案 → 手改 step-05/step-06 的 waypoints / targetJoints 为 qPickAbove→中点→qPlaceAbove 直连，其余 8 条指令保持底稿原值 → simulate 编译 + 真实验证。',
    modifiedAfterGeneration: true,
    notes: ['人工编辑输入；不是自动规划输出，不得冒充自动规划；验证失败后不产生正常执行许可。'],
  },
}

interface SevereBlockingFixture {
  state: WorkcellState
  cell: ReturnType<typeof getCellForState>
  target: { position: Vec3; quaternion: Quat }
  home: number[]
  scenario: SimulationScenario
  sceneSnapshot: ProjectSceneSnapshot
  sceneFingerprint: string
  lowRequest: PlanRequest
  lowFailure: PlanFailure
  autoEvaluation: CandidateEvaluation
  controlPlan: MotionPlan
  controlPlanSnapshot: string
  controlSearchAttempts: SearchDiagnostic[]
  controlReview: CandidateEvaluation
  controlBinding: ReturnType<typeof buildTaskBinding>
  manualPlan: MotionPlan
  manualEvaluation: CandidateEvaluation
}

function sceneFingerprintOf(scene: ProjectSceneSnapshot): string {
  return `scene-${hashValue(scene)}`
}

function fixedExperimentConfig() {
  const config = createDefaultProjectConfig()
  config.solver.searchBudget = { ...FIXED_SOLVER_BUDGET }
  return config
}

/**
 * 人工失败输入：在预算 40 的可解底稿副本上只改 step-05 / step-06。
 * 直连路径 = 取件上方关节解（step-04 终点）→ 中点 → 放置上方关节解（step-06 原点），
 * 不经过安全位，也不绕行 O-02 / O-03；其余 8 条指令逐位保持底稿原值。
 */
function buildManualDirectTransitPlan(controlPlan: MotionPlan): MotionPlan {
  const pickAboveCommand = controlPlan.commands.find((command) => command.id === 'step-04')
  const placeAboveCommand = controlPlan.commands.find((command) => command.id === 'step-06')
  if (!pickAboveCommand || pickAboveCommand.kind !== 'MoveL' || !pickAboveCommand.targetJoints) {
    throw new Error('预算 40 底稿缺少 step-04 的取件上方关节解')
  }
  if (!placeAboveCommand || placeAboveCommand.kind !== 'MoveJ') {
    throw new Error('预算 40 底稿缺少 step-06 的 MoveJ 目标关节')
  }
  const pickAbove = [...pickAboveCommand.targetJoints]
  const placeAbove = [...placeAboveCommand.targetJoints]
  const middle = pickAbove.map((value, index) => value + ((placeAbove[index] ?? value) - value) / 2)
  const manualPlan = structuredClone(controlPlan)
  manualPlan.id = MANUAL_PLAN_ID
  manualPlan.name = '人工直连转运尝试（S1 严重阻挡）'
  manualPlan.description =
    '人工手改底稿：step-05 / step-06 改为从取件上方到放置上方的直连关节路径，不绕行新增高塔 O-02 / O-03；其余 8 条指令保持底稿原值。'
  manualPlan.source = 'manual'
  manualPlan.commands = manualPlan.commands.map((command) => {
    if (command.id === 'step-05' && command.kind === 'MoveJ') {
      return {
        ...command,
        targetJoints: [...middle],
        waypoints: [pickAbove.map((value) => value), middle.map((value) => value)],
      }
    }
    if (command.id === 'step-06' && command.kind === 'MoveJ') {
      return {
        ...command,
        targetJoints: [...placeAbove],
        waypoints: [middle.map((value) => value), placeAbove.map((value) => value)],
      }
    }
    return command
  })
  return manualPlan
}

function buildSevereBlockingFixture(): SevereBlockingFixture {
  // S1：默认工作单元 + 两座高塔（O-02 阻断转运直连，O-03 阻断经安全位绕行）。
  const state = createInitialWorkcellState(WORKCELL)
  state.obstacles = [
    ...state.obstacles,
    createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0]),
    createAssetInstance('tower', 3, [0.4, 1.103, 0.198]),
  ]
  const activeWorkpieceId = state.activeWorkpieceId
  if (!activeWorkpieceId) throw new Error('默认工作单元缺少活动工件')
  const cell = getCellForState(WORKCELL, state)
  const rest = getWorkpieceRestPose(cell).placed
  const target = {
    position: [...rest] as Vec3,
    quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as Quat,
  }
  const home = AXIS_6R.homeJointsDeg.map(degToRad)
  const scenario: SimulationScenario = {
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId,
    target,
  }
  // 项目包内的场景快照保持与规划时相同的值（与界面 scene 结构一致：robotId + WorkcellState + target）。
  const sceneSnapshot: ProjectSceneSnapshot = {
    robotId: AXIS_6R.id,
    state: structuredClone(state),
    target: { x: target.position[0], y: target.position[1], z: target.position[2], yawDeg: cell.target.yawDeg },
  }
  const sceneFingerprint = sceneFingerprintOf(sceneSnapshot)
  const baseRequest: PlanRequest = {
    robot: AXIS_6R,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId,
    target,
    startJoints: home,
    homeJoints: home,
    sampleInterval: SAMPLE_INTERVAL,
    assetStates: { [activeWorkpieceId]: { motion: 'resting', outOfBounds: null } },
  }

  // 自动失败尝试：固定低预算 1。只调用一次真实 planner，失败后不再回退默认预算。
  const lowRequest: PlanRequest = { ...baseRequest, searchBudget: { ...FIXED_LOW_BUDGET } }
  const lowAttempt = planWorkcellMotionPlan(lowRequest)
  if (lowAttempt.ok) throw new Error('S1 在固定低预算 1 下不应自动规划成功')
  const lowFailure = lowAttempt.error
  if (!lowFailure.diagnostics?.search) throw new Error('自动失败尝试缺少 search 诊断')
  const autoCandidateInput: PlanResult = { ok: false, error: lowFailure }
  const autoEvaluation = simulate(autoCandidateInput, AXIS_6R, scenario, AUTO_SIMULATION_SETTINGS)

  // 敏感性对照（不是被保存的“成功运行”）：同场景 / 同种子 / 同其余配置，只把预算提高到 40。
  const controlAttempt = planWorkcellMotionPlan({ ...baseRequest, searchBudget: { ...CONTROL_HIGH_BUDGET } })
  if (!controlAttempt.ok) throw new Error(`S1 在预算 40 下应可解：${controlAttempt.error.detail}`)
  const controlPlan = controlAttempt.plan
  const controlPlanSnapshot = JSON.stringify(controlPlan)
  const controlBinding = buildTaskBinding(AXIS_6R, scenario)
  const controlReview = reviewPlanAgainstScenario({
    plan: controlPlan,
    robot: AXIS_6R,
    scenario,
    binding: controlBinding,
  }).evaluation

  // 人工失败尝试：手改完整底稿，再走统一 simulate（真实 compileMotionPlan + validateCompiledSequence）。
  const manualPlan = buildManualDirectTransitPlan(controlPlan)
  const manualEvaluation = simulate(manualPlan, AXIS_6R, scenario, MANUAL_SIMULATION_SETTINGS)

  return {
    state,
    cell,
    target,
    home,
    scenario,
    sceneSnapshot,
    sceneFingerprint,
    lowRequest,
    lowFailure,
    autoEvaluation,
    controlPlan,
    controlPlanSnapshot,
    controlSearchAttempts: controlAttempt.searchAttempts.map((item) => ({ ...item })),
    controlReview,
    controlBinding,
    manualPlan,
    manualEvaluation,
  }
}

let cachedFixture: SevereBlockingFixture | null = null

/** 延迟构建一次真实规划 / 验证夹具，供同一文件内各用例复用（避免重复的大搜索）。 */
function severeBlockingFixture(): SevereBlockingFixture {
  cachedFixture ??= buildSevereBlockingFixture()
  return cachedFixture
}

function autoFailureRunRecordInput(fixture: SevereBlockingFixture): CreateProjectRunRecordInput {
  const { lowFailure, autoEvaluation } = fixture
  const diagnostics = lowFailure.diagnostics
  if (!diagnostics?.search) throw new Error('自动失败尝试缺少 search 诊断')
  const classification = classifyEvaluation(autoEvaluation)
  if (classification.category !== 'search-budget-exhausted') {
    throw new Error(`自动失败尝试应归类为 search-budget-exhausted，实际 ${String(classification.category)}`)
  }
  if (autoEvaluation.permit.normalExecution) throw new Error('自动失败尝试不得带正常执行许可')
  const search = diagnostics.search
  return {
    runId: AUTO_RUN_ID,
    // 无完整方案：planId / planFingerprint 均为 null（运行身份 runId / fingerprint 另算）。
    planId: null,
    planFingerprint: null,
    sceneFingerprint: fixture.sceneFingerprint,
    createdAt: AUTO_RUN_AT,
    trigger: 'auto',
    executionMode: 'normal',
    softwareVersion: '2.0.0',
    seed: search.seed,
    // 固定实验配置预算（rrt* 三条路径各 1 次）；与本 run 的真实 configuredBudget 一致。
    budget: { ...FIXED_SOLVER_BUDGET },
    samples: null,
    events: [],
    failureIntervals: [
      {
        // 未判定区间：generation=none，没有任何样本，时间/样本边界只能诚实为 null。
        code: 'search-budget-exhausted',
        detail: `${AUTO_UNDETERMINED_PREFIX}${lowFailure.detail}`,
        stage: lowFailure.stage ?? null,
        stepId: null,
        fromTime: null,
        toTime: null,
        fromSample: null,
        toSample: null,
      },
    ],
    result: {
      status: 'failure',
      generation: autoEvaluation.candidate.generation,
      validation: autoEvaluation.validation.status,
      normalExecution: autoEvaluation.permit.normalExecution,
      replay: autoEvaluation.replay.eligibility,
      failureCategory: classification.category,
      failureCode: diagnostics.reason,
      failureStage: diagnostics.stage,
      failureDetail: lowFailure.detail,
    },
  }
}

function manualFailureRunRecordInput(fixture: SevereBlockingFixture): CreateProjectRunRecordInput {
  const { manualPlan, manualEvaluation, controlSearchAttempts } = fixture
  const candidate = manualEvaluation.candidate
  const sequence = candidate.sequence
  const validation = manualEvaluation.validation
  const classification = classifyEvaluation(manualEvaluation)
  if (!sequence || candidate.generation !== 'complete') throw new Error('人工失败尝试应为完整候选')
  if (validation.status !== 'failed') throw new Error('人工失败尝试应经真实验证失败')
  if (manualEvaluation.permit.normalExecution) throw new Error('人工失败尝试不得带正常执行许可')
  if (classification.category !== 'candidate-validation-failed') {
    throw new Error(`人工失败尝试应归类为 candidate-validation-failed，实际 ${String(classification.category)}`)
  }
  // 人工方案的底稿来自预算 40 的敏感性对照；用该次运行真实 search 的种子 / 预算记录“底稿生成输入”。
  const baseTransitSearch = controlSearchAttempts.find((item) => item.route === 'transit' && item.outcome === 'rrt-path')
  const baseReturnSearch = controlSearchAttempts.find((item) => item.route === 'return' && item.outcome === 'rrt-path')
  if (!baseTransitSearch || !baseReturnSearch) throw new Error('预算 40 对照缺少真实 rrt-path 搜索记录')
  if (classification.reason === null) throw new Error('完整候选验证失败缺少正式 reason')

  const events = validation.events.map((event) => ({
    id: event.id,
    time: event.firstTime,
    kind: event.kind,
    objectId: event.targetId,
    stepId: event.stepId,
  }))
  const failureIntervals: ProjectRunFailureInterval[] = validation.events.map((event) => ({
    code: event.kind,
    detail: event.label || event.note || event.kind,
    stage: 'candidate-validation',
    stepId: event.stepId,
    fromTime: event.firstTime,
    toTime: event.lastTime,
    fromSample: event.fromSampleIndex,
    toSample: event.toSampleIndex,
  }))
  return {
    runId: MANUAL_RUN_ID,
    // 人工方案已实际保存进 plans[]；planId 指向方案身份，planFingerprint 是方案内容指纹（与 runId / run fingerprint 分离）。
    planId: manualPlan.id,
    planFingerprint: planFingerprint(manualPlan),
    sceneFingerprint: fixture.sceneFingerprint,
    createdAt: MANUAL_RUN_AT,
    trigger: 'manual',
    executionMode: 'normal',
    softwareVersion: '2.0.0',
    seed: baseTransitSearch.seed,
    // 人工方案底稿的生成预算（预算 40 对照），不是“验证消耗”；验证不调用 RRT。
    budget: { ...CONTROL_SOLVER_BUDGET },
    samples: {
      count: sequence.samples.length,
      duration: sequence.duration,
      sampleInterval: sequence.sampleInterval,
      // 轨迹摘要只引用内容指纹（不把完整样本内嵌进运行记录）。
      trajectoryFingerprint: `traj-${hashCompiledSequence(sequence)}`,
    },
    events,
    failureIntervals,
    result: {
      status: 'failure',
      generation: candidate.generation,
      validation: validation.status,
      normalExecution: manualEvaluation.permit.normalExecution,
      replay: manualEvaluation.replay.eligibility,
      failureCategory: classification.category,
      failureCode: classification.reason,
      failureStage: classification.phase,
      failureDetail: `${MANUAL_FAILURE_PREFIX}${validation.detail}`,
    },
  }
}

interface Case5PackageBuild {
  pkg: ProjectPackage
  autoInput: CreateProjectRunRecordInput
  manualInput: CreateProjectRunRecordInput
}

/** 构造业务案例 5 的存档：人工失败方案进 plans[]，两条失败尝试进 runRecords[]；无任何成功运行记录。 */
function buildCase5Package(fixture: SevereBlockingFixture): Case5PackageBuild {
  const autoInput = autoFailureRunRecordInput(fixture)
  const manualInput = manualFailureRunRecordInput(fixture)
  // 独立记录级校验：每条运行记录先由 createProjectRunRecord 规范化并自算运行指纹。
  const autoRecord = createProjectRunRecord(autoInput)
  const manualRecord = createProjectRunRecord(manualInput)
  const index: ProjectPackageIndex = {
    baselineId: null,
    workingId: MANUAL_PLAN_ID,
    reviewId: MANUAL_PLAN_ID,
    entries: [
      {
        id: MANUAL_PLAN_ID,
        parentId: null,
        origin: 'manual',
        note: 'V2.0-7 案例 5 人工失败尝试：S1 严重阻挡下手改直连转运；方案已保存但未通过验证、无正常许可。底稿为同场景预算 40 的可行方案（仅作敏感性对照，不记为成功运行）。',
        taskBinding: fixture.controlBinding,
        createdSeq: 1,
        passed: false,
        passedSeq: null,
      },
    ],
  }
  const pkg = createProjectPackage({
    exportedAt: PACKAGE_EXPORTED_AT,
    softwareVersion: '2.0.0',
    index,
    scene: fixture.sceneSnapshot,
    plans: [fixture.manualPlan],
    runRecords: [autoRecord, manualRecord],
    config: fixedExperimentConfig(),
  })
  return { pkg, autoInput, manualInput }
}

function expectValidPackage(result: ReturnType<typeof parseProjectPackage>): ProjectPackage {
  if (!result.ok) {
    const issues = result.issues.map((issue) => `${issue.path} [${issue.code}] ${issue.message}`).join(' | ')
    throw new Error(`项目包校验失败（${result.issues.length} 项）：${issues}`)
  }
  return result.package
}

describe('V2.0-7 案例 5 严重阻挡：自动与人工失败尝试 Node 级验收', () => {
  it('自动失败：S1 严重阻挡 + 固定低预算 1 → search-budget-exhausted（真实 RRT 迭代耗尽，未判定/无候选/无许可/不伪造碰撞事件），同输入重复执行一致', () => {
    const fixture = severeBlockingFixture()
    const lowFailure = fixture.lowFailure
    const diagnostics = lowFailure.diagnostics
    expect(diagnostics).toBeDefined()
    if (!diagnostics) return
    const search = diagnostics.search
    expect(search).not.toBeNull()
    if (!search) return

    // 1) 自动规划真实返回失败：无完整候选、无残留验证结论。
    expect(lowFailure.code).toBe('path-blocked')
    expect(lowFailure.stage).toBe('carry-transit')
    expect(lowFailure.candidate).toBeUndefined()
    expect(lowFailure.validation).toBeUndefined()
    expect(diagnostics.category).toBe('search-budget-exhausted')
    expect(diagnostics.phase).toBe('path-search')
    expect(diagnostics.reason).toBe('rrt-budget-exhausted')
    expect(diagnostics.ik).toBeNull()
    expect(diagnostics.geometric).toBeNull()
    expect(diagnostics.rejectedCandidates).toEqual([])

    // 2) 措辞边界：当前规划条件下未找到、不构成无解证明、不是碰撞事件。
    expect(diagnostics.wording).toContain('当前规划条件下未找到')
    expect(diagnostics.wording).toContain('不构成全局无解证明')
    expect(diagnostics.wording).not.toMatch(/不可达|不存在/)
    expect(lowFailure.detail).toContain('夹持转运')
    expect(lowFailure.detail).toContain('RRT-Connect 预算 1 次迭代已耗尽，实际迭代 1')
    expect(lowFailure.detail).toContain('seed 0x5eed6a1b')
    expect(lowFailure.detail).toContain('不构成全局无解证明')

    // 3) 真实 searchAttempts：approach 直连成功(0 次)；carry-transit 在固定预算 1 处真正耗尽。
    expect(diagnostics.searchAttempts).toHaveLength(2)
    expect(diagnostics.searchAttempts[0]).toMatchObject({
      stage: 'start-to-pick',
      route: 'approach',
      algorithm: 'RRT-Connect',
      seed: RRT_SEED,
      seedHex: '0x5eed6a1b',
      configuredBudget: FIXED_LOW_BUDGET.approach,
      actualIterations: 0,
      outcome: 'direct-path',
      budgetExhausted: false,
      directPathAvailable: true,
      viaHomeRequested: true,
    })
    expect(diagnostics.searchAttempts[1]).toMatchObject({
      stage: 'carry-transit',
      route: 'transit',
      algorithm: 'RRT-Connect',
      seed: RRT_SEED,
      seedHex: '0x5eed6a1b',
      configuredBudget: FIXED_LOW_BUDGET.transit,
      actualIterations: 1,
      outcome: 'budget-exhausted',
      budgetExhausted: true,
      directPathAvailable: false,
      viaHomeRequested: true,
      viaHomeAvailable: false,
    })
    // 预算耗尽时 configuredBudget === actualIterations（实际循环次数），搜索树确实被扩展过。
    expect(search.configuredBudget).toBe(FIXED_LOW_BUDGET.transit)
    expect(search.actualIterations).toBe(search.configuredBudget)
    expect(search.nodesTreeA).toBeGreaterThan(1)
    expect(search.nodesTreeB).toBeGreaterThan(1)
    expect(diagnostics.searchAttempts[1]).toEqual(search)
    // 契约没有名为 actualBudget 的字段：实际消耗只以 actualIterations 表达（缺口见文件头）。
    expect(Object.prototype.hasOwnProperty.call(search, 'actualBudget')).toBe(false)

    // 4) 统一结果契约：generation=none、not-validated、permit=false、replay=none；
    //    未判定区间不伪造样本、不伪造碰撞事件、不伪造通过。
    const evaluation = fixture.autoEvaluation
    expect(evaluation.candidate.generation).toBe('none')
    expect(evaluation.candidate.source).toBe('auto-planner')
    expect(evaluation.candidate.sequence).toBeNull()
    expect(evaluation.candidate.partial).toBeNull()
    expect(evaluation.candidate.failure).toEqual(diagnostics)
    expect(evaluation.validation.status).toBe('not-validated')
    expect(evaluation.validation.samples).toBe(0)
    expect(evaluation.validation.substeps).toBe(0)
    expect(evaluation.validation.violations).toEqual([])
    expect(evaluation.validation.events).toEqual([])
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('none')
    expect(evaluation.issues).toEqual([])
    expect(validateEvaluationInvariants(evaluation)).toEqual({ ok: true, issues: [] })
    expect(classifyEvaluation(evaluation)).toEqual({
      category: 'search-budget-exhausted',
      phase: 'path-search',
      reason: 'rrt-budget-exhausted',
      source: 'generation-failure',
    })

    // 5) 固定预算 + 固定种子 + 固定输入重复执行：失败诊断与搜索统计逐位一致。
    const repeat = planWorkcellMotionPlan(fixture.lowRequest)
    expect(repeat.ok).toBe(false)
    if (!repeat.ok) expect(JSON.stringify(repeat.error)).toBe(JSON.stringify(lowFailure))
    if (repeat.ok) return
    const repeatEvaluation = simulate(
      { ok: false, error: repeat.error } satisfies PlanResult,
      AXIS_6R,
      fixture.scenario,
      AUTO_SIMULATION_SETTINGS,
    )
    expect(JSON.stringify(repeatEvaluation)).toBe(JSON.stringify(evaluation))
  }, 240000)

  it('敏感性对照：同场景 / 同种子 / 同其余配置仅预算提高到 40 → RRT 找到绕行并整体复核通过；证明预算 1 的失败不是无解证明（对照不记为成功运行）', () => {
    const fixture = severeBlockingFixture()
    const attempts = fixture.controlSearchAttempts
    expect(attempts).toHaveLength(3)
    expect(attempts[0]).toMatchObject({
      stage: 'start-to-pick',
      route: 'approach',
      outcome: 'direct-path',
      configuredBudget: CONTROL_HIGH_BUDGET.approach,
      actualIterations: 0,
      budgetExhausted: false,
    })
    expect(attempts[1]).toMatchObject({
      stage: 'carry-transit',
      route: 'transit',
      algorithm: 'RRT-Connect',
      seed: RRT_SEED,
      seedHex: '0x5eed6a1b',
      configuredBudget: CONTROL_HIGH_BUDGET.transit,
      actualIterations: 40,
      outcome: 'rrt-path',
      budgetExhausted: false,
    })
    expect(attempts[1].nodesTreeA).toBeGreaterThan(1)
    expect(attempts[1].nodesTreeB).toBeGreaterThan(1)
    expect(attempts[2]).toMatchObject({
      stage: 'return-home',
      route: 'return',
      outcome: 'rrt-path',
      configuredBudget: CONTROL_HIGH_BUDGET.return,
      actualIterations: 36,
      budgetExhausted: false,
    })
    // 与低预算失败是同一算法、同一种子、同一场景；唯一改动是预算上限。
    expect(attempts[1].seed).toBe(fixture.lowFailure.diagnostics?.search?.seed)
    expect(attempts[1].seedHex).toBe('0x5eed6a1b')
    expect(attempts[1].configuredBudget).toBe(CONTROL_HIGH_BUDGET.transit)
    expect(attempts[1].actualIterations).toBeLessThanOrEqual(attempts[1].configuredBudget)
    expect(attempts[1].actualIterations).toBeGreaterThan(1)

    // 同场景（O-02/O-03 仍在）复核：完整候选 + 验证通过 + 正常许可（仅作为对照，不进入 runRecords）。
    const review = fixture.controlReview
    expect(review.candidate.generation).toBe('complete')
    expect(review.validation.status).toBe('passed')
    expect(review.permit.normalExecution).toBe(true)
    expect(review.replay.eligibility).toBe('full-candidate')
    expect(review.validation.violations).toEqual([])
    expect(review.validation.events).toEqual([])
    expect(review.issues).toEqual([])
    expect(validateEvaluationInvariants(review).ok).toBe(true)
    expect(review.validation.checks?.assetIds).toEqual(expect.arrayContaining(['O-01', 'O-02', 'O-03']))
    expect(review.validation.checks?.target?.position).toEqual(fixture.target.position)
    // 复核只读：对照方案与场景未被改写。
    expect(fixture.controlPlanSnapshot).toBe(JSON.stringify(fixture.controlPlan))
    expect(fixture.state.obstacles.map((item) => item.id)).toEqual(['O-01', 'O-02', 'O-03'])
  }, 120000)

  it('人工失败：手改完整底稿 step-05/step-06 为直连转运 → 统一 simulate 完整生成但验证失败（碰撞事件可定位、permit=false、replay=full-candidate）；输入/原因与自动失败不同', () => {
    const fixture = severeBlockingFixture()
    const { manualPlan, controlPlan, manualEvaluation, autoEvaluation } = fixture

    // 1) 人工输入：source=manual，仅 step-05/step-06 与底稿不同，其余 8 条指令逐位保持原值。
    expect(manualPlan.id).toBe(MANUAL_PLAN_ID)
    expect(manualPlan.source).toBe('manual')
    expect(controlPlan.source).toBe('auto-planner')
    expect(manualPlan.commands.map((command) => command.id)).toEqual(controlPlan.commands.map((command) => command.id))
    expect(manualPlan.commands.map((command) => command.id)).toEqual([
      'step-01',
      'step-02',
      'step-03',
      'step-04',
      'step-05',
      'step-06',
      'step-07',
      'step-08',
      'step-09',
      'step-10',
    ])
    for (const id of ['step-01', 'step-02', 'step-03', 'step-04', 'step-07', 'step-08', 'step-09', 'step-10']) {
      expect(manualPlan.commands.find((command) => command.id === id)).toEqual(
        controlPlan.commands.find((command) => command.id === id),
      )
    }
    expect(manualPlan.commands.find((command) => command.id === 'step-05')).not.toEqual(
      controlPlan.commands.find((command) => command.id === 'step-05'),
    )
    expect(manualPlan.commands.find((command) => command.id === 'step-06')).not.toEqual(
      controlPlan.commands.find((command) => command.id === 'step-06'),
    )
    const step05 = manualPlan.commands.find((command) => command.id === 'step-05')
    const step06 = manualPlan.commands.find((command) => command.id === 'step-06')
    expect(step05?.kind).toBe('MoveJ')
    expect(step06?.kind).toBe('MoveJ')
    if (step05?.kind === 'MoveJ' && step06?.kind === 'MoveJ') {
      expect(step05.waypoints).toHaveLength(2)
      expect(step06.waypoints).toHaveLength(2)
      expect(step06.waypoints?.[0]).toEqual(step05.waypoints?.[1])
      expect(step06.waypoints?.[1]).toEqual(step06.targetJoints)
    }
    // 原始底稿未被手改污染。
    expect(fixture.controlPlanSnapshot).toBe(JSON.stringify(controlPlan))

    // 2) 统一结果契约：完整候选、真实碰撞事件、验证 failed、permit=false、replay=full-candidate。
    const candidate = manualEvaluation.candidate
    const sequence = candidate.sequence
    expect(candidate.generation).toBe('complete')
    expect(candidate.source).toBe('manual')
    expect(candidate.failure).toBeNull()
    expect(candidate.provenance.modifiedAfterGeneration).toBe(true)
    expect(sequence).not.toBeNull()
    if (!sequence) return
    expect(manualEvaluation.issues).toEqual([])
    expect(validateEvaluationInvariants(manualEvaluation)).toEqual({ ok: true, issues: [] })
    expect(manualEvaluation.validation.status).toBe('failed')
    expect(manualEvaluation.validation.samples).toBe(sequence.samples.length)
    expect(manualEvaluation.validation.samples).toBe(475)
    expect(manualEvaluation.validation.substeps).toBe(0)
    expect(manualEvaluation.validation.violations).toHaveLength(37)
    expect(manualEvaluation.validation.events).toHaveLength(26)
    expect(manualEvaluation.validation.violations.every((violation) => violation.code === 'collision')).toBe(true)
    expect(manualEvaluation.permit.normalExecution).toBe(false)
    expect(manualEvaluation.permit.reason).toContain('完整候选验证失败')
    expect(manualEvaluation.replay.eligibility).toBe('full-candidate')
    expect(classifyEvaluation(manualEvaluation)).toEqual({
      category: 'candidate-validation-failed',
      phase: 'candidate-validation',
      reason: 'complete-candidate-failed-validation',
      source: 'validation',
    })

    // 3) 已知碰撞可定位：首个真实事件 = gripper × O-02（step-05，样本 222–229，t=4.325–4.462 s）。
    const firstEvent = manualEvaluation.validation.events[0]
    expect(firstEvent).toMatchObject({
      id: 'EV-01',
      kind: 'collision',
      source: 'gripper',
      targetId: 'O-02',
      targetKind: 'asset',
      stepId: 'step-05',
      stepIndex: 4,
      fromSampleIndex: 222,
      toSampleIndex: 229,
      violationCount: 8,
      sampleKind: 'sample',
    })
    expect(firstEvent.firstTime).toBeCloseTo(4.324916645849632, 9)
    expect(firstEvent.lastTime).toBeCloseTo(4.462416645849633, 9)
    expect(firstEvent.label).toContain('gripper×O-02')
    expect(firstEvent.phases).toEqual(['transport'])
    expect(firstEvent.validationPhases).toEqual(['carry'])
    expect(sequence.samples[222]?.stepIndex).toBe(4)
    // 碰撞对象是高塔 O-02，不是伪造成的搜索失败/工件自身。
    expect(firstEvent.targetId).toBe('O-02')

    // 4) 自动 vs 人工：失败输入、原因分类、回放资格均不同，且都无许可。
    expect(autoEvaluation.candidate.generation).toBe('none')
    expect(autoEvaluation.candidate.source).toBe('auto-planner')
    expect(autoEvaluation.candidate.failure?.category).toBe('search-budget-exhausted')
    expect(autoEvaluation.validation.events).toEqual([])
    expect(autoEvaluation.permit.normalExecution).toBe(false)
    expect(autoEvaluation.replay.eligibility).toBe('none')
    expect(manualEvaluation.candidate.generation).toBe('complete')
    expect(manualEvaluation.candidate.failure).toBeNull()
    expect(manualEvaluation.validation.events.length).toBeGreaterThan(0)
    expect(manualEvaluation.permit.normalExecution).toBe(false)
    expect(manualEvaluation.replay.eligibility).toBe('full-candidate')

    // 5) 重复执行：同一人工输入再次 simulate，样本 / 事件 / 许可 / 回放逐位一致。
    const repeat = simulate(manualPlan, AXIS_6R, fixture.scenario, MANUAL_SIMULATION_SETTINGS)
    expect(JSON.stringify(repeat)).toBe(JSON.stringify(manualEvaluation))
  }, 180000)

  it('保存与重载：两条失败尝试写入 runRecords → serialize → parse/import → validate 后 runId、四层摘要、失败原因、碰撞事件、失败区间、输入与预算保持一致；指纹稳定且无成功/许可记录', () => {
    const fixture = severeBlockingFixture()
    const built = buildCase5Package(fixture)
    const rebuilt = buildCase5Package(fixture)

    // 1) 项目包构造是确定性的（固定导出时间 / 固定 runId / 固定场景与输入）。
    expect(rebuilt.pkg).toEqual(built.pkg)
    expect(projectPackageFingerprint(rebuilt.pkg)).toBe(projectPackageFingerprint(built.pkg))
    expect(serializeProjectPackage(rebuilt.pkg)).toBe(serializeProjectPackage(built.pkg))
    expect(validateProjectPackage(built.pkg).ok).toBe(true)

    const json = serializeProjectPackage(built.pkg)
    const parsedPkg = expectValidPackage(parseProjectPackage(json))
    const importedPkg = expectValidPackage(importProjectPackage(json))
    expect(importedPkg).toEqual(parsedPkg)
    expect(importedPkg).toEqual(built.pkg)
    expect(projectPackageFingerprint(importedPkg)).toBe(projectPackageFingerprint(built.pkg))
    expect(serializeProjectPackage(importedPkg)).toBe(json)

    // 2) runId / 身份：RUN-0001 自动失败（无方案），RUN-0002 人工失败（planId 指向已保存方案）。
    expect(importedPkg.format).toBe('seekdelta.project/1')
    expect(importedPkg.runRecords.map((run) => run.runId)).toEqual([AUTO_RUN_ID, MANUAL_RUN_ID])
    expect(importedPkg.runRecords.map((run) => run.fingerprint)).toEqual(
      built.pkg.runRecords.map((run) => run.fingerprint),
    )
    for (const run of importedPkg.runRecords) {
      expect(run.fingerprint).toMatch(/^run-/)
      expect(projectRunFingerprint(run)).toBe(run.fingerprint)
      // 两条都是失败尝试：绝不把失败记为成功，也不携带任何正常执行许可。
      expect(run.result.status).toBe('failure')
      expect(run.result.normalExecution).toBe(false)
      expect(run.planId === null ? run.planFingerprint === null : run.planFingerprint !== null).toBe(true)
      expect(run.sceneFingerprint).toBe(sceneFingerprintOf(importedPkg.scene))
    }
    expect(importedPkg.runRecords[0].fingerprint).not.toBe(importedPkg.runRecords[1].fingerprint)

    const auto = importedPkg.runRecords[0]
    const manual = importedPkg.runRecords[1]

    // 3) RUN-0001 自动失败：planId/planFingerprint 为 null；固定预算 + 种子 + 真实失败原因；
    //    无采样无碰撞事件；未判定区间（null 边界）与完整 detail 保留。
    expect(auto.planId).toBeNull()
    expect(auto.planFingerprint).toBeNull()
    expect(auto.trigger).toBe('auto')
    expect(auto.executionMode).toBe('normal')
    expect(auto.seed).toBe(RRT_SEED)
    expect(auto.budget).toEqual(FIXED_SOLVER_BUDGET)
    expect(auto.budget?.rrtTransitMaxIterations).toBe(FIXED_LOW_BUDGET.transit)
    expect(auto.samples).toBeNull()
    expect(auto.events).toEqual([])
    expect(auto.failureIntervals).toHaveLength(1)
    expect(auto.failureIntervals[0]).toMatchObject({
      code: 'search-budget-exhausted',
      stage: 'carry-transit',
      stepId: null,
      fromTime: null,
      toTime: null,
      fromSample: null,
      toSample: null,
    })
    expect(auto.failureIntervals[0].detail).toContain(AUTO_UNDETERMINED_PREFIX)
    expect(auto.failureIntervals[0].detail).toContain('RRT-Connect 预算 1 次迭代已耗尽，实际迭代 1')
    expect(auto.failureIntervals[0].detail).toContain('seed 0x5eed6a1b')
    expect(auto.failureIntervals[0].detail).toContain('不构成全局无解证明')
    expect(auto.result).toEqual({
      status: 'failure',
      generation: 'none',
      validation: 'not-validated',
      normalExecution: false,
      replay: 'none',
      failureCategory: 'search-budget-exhausted',
      failureCode: 'rrt-budget-exhausted',
      failureStage: 'carry-transit',
      failureDetail: fixture.lowFailure.detail,
    })
    expect(auto.result.failureDetail).toContain('实际迭代 1')

    // 4) RUN-0002 人工失败：planId / planFingerprint 指向 plans[] 中实际保存的人工方案；
    //    四层摘要 = failure / complete / failed / normalExecution=false / replay=full-candidate。
    expect(manual.planId).toBe(MANUAL_PLAN_ID)
    const savedPlan = importedPkg.plans.find((plan) => plan.id === MANUAL_PLAN_ID)
    expect(savedPlan).toBeDefined()
    if (!savedPlan) return
    expect(importedPkg.plans).toHaveLength(1)
    expect(importedPkg.index.entries.map((entry) => entry.id)).toEqual([MANUAL_PLAN_ID])
    expect(importedPkg.index.entries[0]).toMatchObject({
      id: MANUAL_PLAN_ID,
      parentId: null,
      origin: 'manual',
      passed: false,
      passedSeq: null,
    })
    expect(importedPkg.index.baselineId).toBeNull()
    expect(importedPkg.index.workingId).toBe(MANUAL_PLAN_ID)
    expect(importedPkg.index.reviewId).toBe(MANUAL_PLAN_ID)
    expect(importedPkg.index.entries[0].taskBinding).toEqual(fixture.controlBinding)
    expect(runsForPlan(importedPkg, MANUAL_PLAN_ID).map((run) => run.runId)).toEqual([MANUAL_RUN_ID])

    expect(manual.planFingerprint).toBe(planFingerprint(savedPlan))
    expect(manual.planFingerprint).toBe(planFingerprint(fixture.manualPlan))
    expect(manual.planFingerprint).not.toBe(manual.fingerprint)
    expect(manual.planFingerprint).not.toBe(manual.planId)
    expect(manual.trigger).toBe('manual')
    expect(manual.executionMode).toBe('normal')
    expect(manual.seed).toBe(RRT_SEED)
    expect(manual.budget).toEqual(CONTROL_SOLVER_BUDGET)
    expect(manual.budget?.rrtTransitMaxIterations).toBe(CONTROL_HIGH_BUDGET.transit)
    expect(manual.result).toMatchObject({
      status: 'failure',
      generation: 'complete',
      validation: 'failed',
      normalExecution: false,
      replay: 'full-candidate',
      failureCategory: 'candidate-validation-failed',
      failureCode: 'complete-candidate-failed-validation',
      failureStage: 'candidate-validation',
    })
    expect(manual.result.failureDetail).toContain(MANUAL_FAILURE_PREFIX)
    expect(manual.result.failureDetail).toContain('gripper×O-02')
    expect(manual.result).toEqual(built.manualInput.result)

    // 采样摘要 / 轨迹指纹 / 碰撞事件 / 失败区间（全部来自真实验证器，不是手写 fixture）。
    expect(manual.samples).toEqual({
      count: 475,
      duration: 9.185771148816219,
      sampleInterval: SAMPLE_INTERVAL,
      trajectoryFingerprint: 'traj-d7d3a93f7b623ad5',
    })
    expect(manual.events).toHaveLength(26)
    expect(manual.events[0]).toEqual({
      id: 'EV-01',
      time: 4.324916645849632,
      kind: 'collision',
      objectId: 'O-02',
      stepId: 'step-05',
    })
    expect(manual.failureIntervals).toHaveLength(26)
    expect(manual.failureIntervals[0]).toMatchObject({
      code: 'collision',
      stage: 'candidate-validation',
      stepId: 'step-05',
      fromTime: 4.324916645849632,
      toTime: 4.462416645849633,
      fromSample: 222,
      toSample: 229,
    })
    expect(manual.failureIntervals[0].detail).toContain('gripper×O-02')
    expect(manual.failureIntervals[0].detail).toContain('样本 222–229')
    expect(manual.failureIntervals[0].detail).toContain('8 条')
    // 每个 failure interval 的时间 / 样本边界都合法有序。
    for (const interval of manual.failureIntervals) {
      expect(interval.fromSample).not.toBeNull()
      expect(interval.toSample).not.toBeNull()
      if (interval.fromSample !== null && interval.toSample !== null) {
        expect(interval.fromSample).toBeLessThanOrEqual(interval.toSample)
      }
      expect(interval.fromTime).not.toBeNull()
      expect(interval.toTime).not.toBeNull()
      if (interval.fromTime !== null && interval.toTime !== null) {
        expect(interval.fromTime).toBeLessThanOrEqual(interval.toTime)
      }
      expect(interval.stepId).not.toBeNull()
    }

    // 5) 输入保留：人工方案的 10 条指令 / 直连 waypoints / 来源原样；场景快照（含两座阻挡塔）与目标一致；
    //    配置（固定种子 + 低预算 + 采样间隔）保留。
    expect(savedPlan).toEqual(fixture.manualPlan)
    expect(savedPlan.source).toBe('manual')
    expect(savedPlan.commands.map((command) => command.id)).toEqual([
      'step-01',
      'step-02',
      'step-03',
      'step-04',
      'step-05',
      'step-06',
      'step-07',
      'step-08',
      'step-09',
      'step-10',
    ])
    expect(savedPlan.commands.find((command) => command.id === 'step-05')).toEqual(
      fixture.manualPlan.commands.find((command) => command.id === 'step-05'),
    )
    expect(savedPlan.commands.find((command) => command.id === 'step-06')).toEqual(
      fixture.manualPlan.commands.find((command) => command.id === 'step-06'),
    )
    expect(savedPlan.initialJoints).toEqual(fixture.home)
    expect(savedPlan.homeJoints).toEqual(fixture.home)
    expect(savedPlan.workpieceId).toBe('P-01')
    expect(savedPlan.sampleInterval).toBe(SAMPLE_INTERVAL)

    expect(importedPkg.scene.robotId).toBe(AXIS_6R.id)
    expect(importedPkg.scene.state.obstacles.map((item) => item.id)).toEqual(['O-01', 'O-02', 'O-03'])
    const savedTower2 = importedPkg.scene.state.obstacles.find((item) => item.id === 'O-02')
    const savedTower3 = importedPkg.scene.state.obstacles.find((item) => item.id === 'O-03')
    expect(savedTower2).toMatchObject({ kind: 'tower', position: [0.25, WORKCELL.tableTopY + 0.17, 0] })
    expect(savedTower3).toMatchObject({ kind: 'tower', position: [0.4, 1.103, 0.198] })
    expect(importedPkg.scene.state.workpieces.map((item) => item.id)).toEqual(['P-01'])
    expect(importedPkg.scene.state.activeWorkpieceId).toBe('P-01')
    expect(importedPkg.scene.target).toEqual({
      x: fixture.target.position[0],
      y: fixture.target.position[1],
      z: fixture.target.position[2],
      yawDeg: fixture.cell.target.yawDeg,
    })
    expect(importedPkg.config.solver.randomSeed).toBe(RRT_SEED)
    expect(importedPkg.config.solver.searchBudget).toEqual(FIXED_SOLVER_BUDGET)
    expect(importedPkg.config.solver.searchBudget.rrtTransitMaxIterations).toBe(FIXED_LOW_BUDGET.transit)
    expect(importedPkg.config.solver.sampleInterval).toBe(SAMPLE_INTERVAL)
    expect(importedPkg.config.validation.sampleInterval).toBe(SAMPLE_INTERVAL)
    expect(importedPkg.config.validation.midpointChecks).toBe(true)
  }, 120000)

  it('重载后复核与反伪造：仅用导入包还原场景 / 人工方案 → simulate 仍验证失败且碰撞逐位一致；用包内固定配置重跑自动规划仍预算耗尽；篡改许可 / 运行记录 / 契约许可均被拒', () => {
    const fixture = severeBlockingFixture()
    const built = buildCase5Package(fixture)
    const importedPkg = expectValidPackage(importProjectPackage(serializeProjectPackage(built.pkg)))
    const scene = importedPkg.scene
    const state = scene.state
    const activeWorkpieceId = state.activeWorkpieceId
    if (!activeWorkpieceId) throw new Error('导入包缺少活动工件')
    // 只从项目包内容还原：模型、工作单元状态、目标、固定配置、方案。
    const cell = getCellForState(WORKCELL, state)
    const restoredTarget = {
      position: [scene.target.x, scene.target.y, scene.target.z] as Vec3,
      quaternion: yawQuaternion(degToRad(scene.target.yawDeg)) as Quat,
    }
    const restoredScenario: SimulationScenario = {
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId,
      target: restoredTarget,
    }
    expect(restoredScenario.obstacles.map((item) => item.id)).toEqual(['O-01', 'O-02', 'O-03'])
    expect(restoredTarget.position).toEqual(fixture.target.position)

    // 1) 重载人工方案 + 重载场景复核：仍 complete + validation failed + permit=false，样本/碰撞逐位一致。
    const savedPlan = importedPkg.plans.find((plan) => plan.id === MANUAL_PLAN_ID)
    if (!savedPlan) throw new Error('导入包缺少人工失败方案')
    const manualRecord = importedPkg.runRecords[1]
    const replay = simulate(savedPlan, AXIS_6R, restoredScenario, MANUAL_SIMULATION_SETTINGS)
    expect(replay.candidate.generation).toBe('complete')
    expect(replay.candidate.source).toBe('manual')
    expect(replay.validation.status).toBe('failed')
    expect(replay.permit.normalExecution).toBe(false)
    expect(replay.replay.eligibility).toBe('full-candidate')
    expect(replay.issues).toEqual([])
    expect(validateEvaluationInvariants(replay)).toEqual({ ok: true, issues: [] })
    expect(replay.validation.violations).toEqual(fixture.manualEvaluation.validation.violations)
    expect(replay.validation.events).toEqual(fixture.manualEvaluation.validation.events)
    expect(replay.candidate.sequence?.samples).toEqual(fixture.manualEvaluation.candidate.sequence?.samples)
    // 运行记录引用的轨迹指纹可被重载后的真实复核重现；方案指纹同样可重算且一致。
    expect(replay.candidate.sequence).not.toBeNull()
    if (!replay.candidate.sequence) return
    expect(`traj-${hashCompiledSequence(replay.candidate.sequence)}`).toBe(manualRecord.samples?.trajectoryFingerprint)
    expect(planFingerprint(savedPlan)).toBe(manualRecord.planFingerprint)

    // 2) 仅用导入包场景 + 固定配置重跑自动规划：同种子、同固定低预算 1 → 仍真实耗尽且诊断一致。
    const budget = importedPkg.config.solver.searchBudget
    const rerunBudget = {
      approach: budget.rrtApproachMaxIterations,
      transit: budget.rrtTransitMaxIterations,
      return: budget.rrtReturnMaxIterations,
    }
    expect(rerunBudget).toEqual(FIXED_LOW_BUDGET)
    const rerun = planWorkcellMotionPlan({
      robot: AXIS_6R,
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId,
      target: restoredTarget,
      startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      sampleInterval: importedPkg.config.solver.sampleInterval,
      assetStates: { [activeWorkpieceId]: { motion: 'resting', outOfBounds: null } },
      searchBudget: rerunBudget,
    })
    expect(rerun.ok).toBe(false)
    if (!rerun.ok) {
      expect(rerun.error).toEqual(fixture.lowFailure)
      expect(rerun.error.diagnostics?.search?.actualIterations).toBe(1)
      expect(rerun.error.diagnostics?.search?.configuredBudget).toBe(
        importedPkg.runRecords[0].budget?.rrtTransitMaxIterations,
      )
      const rerunEvaluation = simulate(
        { ok: false, error: rerun.error } satisfies PlanResult,
        AXIS_6R,
        restoredScenario,
        AUTO_SIMULATION_SETTINGS,
      )
      expect(rerunEvaluation.candidate.failure).toEqual(fixture.autoEvaluation.candidate.failure)
      expect(rerunEvaluation.permit.normalExecution).toBe(false)
      expect(rerunEvaluation.replay.eligibility).toBe('none')
      expect(rerunEvaluation.issues).toEqual([])
    }

    // 3) 反伪造 A：把自动失败运行记录改成 normalExecution=true → 项目包校验拒绝（许可与四层摘要矛盾 + 指纹不匹配）。
    const forgedPermitPkg = structuredClone(importedPkg)
    forgedPermitPkg.runRecords[0].result.normalExecution = true
    const forgedPermitCheck = validateProjectPackage(forgedPermitPkg)
    expect(forgedPermitCheck.ok).toBe(false)
    if (!forgedPermitCheck.ok) {
      expect(
        forgedPermitCheck.issues.some(
          (issue) => issue.path === '$.runRecords[0].result.normalExecution' && issue.code === 'run.result.inconsistent',
        ),
      ).toBe(true)
      expect(
        forgedPermitCheck.issues.some(
          (issue) => issue.path === '$.runRecords[0].fingerprint' && issue.code === 'run.fingerprint.mismatch',
        ),
      ).toBe(true)
    }

    // 4) 反伪造 B：把人工失败运行记录改成 success + normalExecution=true → 未重算指纹则被拒，且四层摘要矛盾。
    const tamperedPkg = structuredClone(importedPkg)
    tamperedPkg.runRecords[1].result.status = 'success'
    tamperedPkg.runRecords[1].result.normalExecution = true
    const tamperedCheck = validateProjectPackage(tamperedPkg)
    expect(tamperedCheck.ok).toBe(false)
    if (!tamperedCheck.ok) {
      expect(
        tamperedCheck.issues.some(
          (issue) => issue.path === '$.runRecords[1].fingerprint' && issue.code === 'run.fingerprint.mismatch',
        ),
      ).toBe(true)
      expect(
        tamperedCheck.issues.some(
          (issue) => issue.path === '$.runRecords[1].result.normalExecution' && issue.code === 'run.result.inconsistent',
        ),
      ).toBe(true)
    }

    // 5) 反伪造 C：即使绕过项目包、直接篡改统一结果契约里的许可 / 验证状态，许可也会被硬规则降级。
    const forgedContractPermit: CandidateEvaluation = {
      ...fixture.manualEvaluation,
      permit: { ...fixture.manualEvaluation.permit, normalExecution: true },
    }
    const forgedContractCheck = validateEvaluationInvariants(forgedContractPermit)
    expect(forgedContractCheck.ok).toBe(false)
    expect(forgedContractCheck.issues.map((issue) => issue.code)).toContain('permit-escalation')
    const forgedPassedEvaluation = createEvaluation(fixture.manualEvaluation.candidate, {
      ...fixture.manualEvaluation.validation,
      status: 'passed',
    })
    expect(forgedPassedEvaluation.permit.normalExecution).toBe(false)
    expect(forgedPassedEvaluation.issues.some((issue) => issue.code === 'passed-with-violations')).toBe(true)
  }, 180000)
})
