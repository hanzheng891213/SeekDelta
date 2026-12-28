import { describe, expect, it } from 'vitest'
import {
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import { MOTION_PLAN_FORMAT, type MotionPlan } from '../src/domain/motionPlan'
import { AXIS_6R } from '../src/domain/robot'
import {
  addPlanEntry,
  createPlanLibrary,
  findPlanEntry,
  markPlanEntryPassed,
  markReviewsStale,
  planFingerprint,
  reviewNormalExecution,
  setBaselinePlan,
  setPlanReviewTarget,
  setWorkingPlan,
  type PlanLibraryEntry,
  type PlanReviewRecord,
} from '../src/domain/planLibrary'
import { planWorkcellMotionPlan, type PlanRequest } from '../src/simulation/planner'
import {
  buildTaskBinding,
  diffTaskBinding,
  gateEvaluationByBinding,
  reviewPlanAgainstScenario,
} from '../src/simulation/planReview'
import { simulate, type SimulationScenario } from '../src/simulation/simulate'

const state = createInitialWorkcellState(WORKCELL)
const cell = getCellForState(WORKCELL, state)
const rest = getWorkpieceRestPose(cell).placed
const target = {
  position: [...rest] as [number, number, number],
  quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as [number, number, number, number],
}
const scenario: SimulationScenario = {
  cell,
  workpieces: state.workpieces,
  obstacles: state.obstacles,
  activeWorkpieceId: state.activeWorkpieceId!,
  target,
}
const request: PlanRequest = {
  robot: AXIS_6R,
  cell,
  workpieces: state.workpieces,
  obstacles: state.obstacles,
  activeWorkpieceId: state.activeWorkpieceId!,
  target,
  startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
  homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
}

let cache: MotionPlan | null = null
function defaultPlan(): MotionPlan {
  if (!cache) {
    const result = planWorkcellMotionPlan(request)
    if (!result.ok) throw new Error(`default plan failed: ${result.error.code}`)
    cache = result.plan
  }
  return cache
}

function binding(): ReturnType<typeof buildTaskBinding> {
  return buildTaskBinding(AXIS_6R, scenario)
}

function reviewRecord(plan: MotionPlan, evaluation: PlanReviewRecord['evaluation']): PlanReviewRecord {
  return {
    id: 'RV-0001',
    planId: plan.id,
    planLabel: plan.name,
    planSource: plan.source,
    planFingerprint: planFingerprint(plan),
    evaluation,
    taskBinding: binding(),
    mismatch: null,
    sceneRevision: 0,
    trigger: 'revalidate',
    stale: false,
    staleReason: null,
    computedAtSeq: 1,
    note: null,
  }
}

describe('V2.0-0 独立复核：显式初态 + 当前场景 + simulate，不重规划', () => {
  it('默认方案按当前场景复核为 complete/passed/permit=true；方案文本逐字节不变', () => {
    const plan = defaultPlan()
    const before = JSON.stringify(plan)
    const out = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario, binding: binding() })
    expect(out.mismatch.match).toBe(true)
    expect(out.evaluation.candidate.generation).toBe('complete')
    expect(out.evaluation.validation.status).toBe('passed')
    expect(out.evaluation.permit.normalExecution).toBe(true)
    expect(out.evaluation.candidate.sequence?.samples.length).toBeGreaterThan(400)
    expect(out.evaluation.candidate.sequence?.samples[0].joints).toEqual(plan.initialJoints)
    expect(JSON.stringify(plan)).toBe(before)
    expect(planFingerprint(plan)).toBe(planFingerprint(structuredClone(plan)))
  }, 120000)

  it('加入高塔后复核同一方案：完整候选仍保留、验证失败、无正常许可、可诊断回放', () => {
    const plan = defaultPlan()
    const before = JSON.stringify(plan)
    const tower = createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0])
    // 与 V1.0 已知碰撞输入对照：同一初始场景、同一方案、只改障碍物。
    const original = simulate(plan, { robot: AXIS_6R }, scenario, { source: 'auto-planner' })
    const collisionScenario: SimulationScenario = { ...scenario, obstacles: [...scenario.obstacles, tower] }
    const out = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario: collisionScenario, binding: binding() })
    expect(out.evaluation.candidate.generation).toBe('complete')
    expect(out.evaluation.validation.status).toBe('failed')
    expect(out.evaluation.permit.normalExecution).toBe(false)
    expect(out.evaluation.replay.eligibility).toBe('full-candidate')
    // 轨迹完全未改写。
    expect(out.evaluation.candidate.sequence?.samples).toEqual(original.candidate.sequence?.samples)
    expect(JSON.stringify(plan)).toBe(before)
    // 事件带区间 / 指令定位，且碰撞时间与编译中断无关。
    const event = out.evaluation.validation.events[0]
    expect(event.kind).toBe('collision')
    expect(event.stepId).toBeTruthy()
    expect(event.lastTime).toBeGreaterThanOrEqual(event.firstTime)
    expect(event.violationCount).toBeGreaterThan(0)
    expect(out.evaluation.candidate.interruption).toBeUndefined()
  }, 120000)

  it('取放目标被移动 → 绑定不一致，复核许可被撤销并给出差异；方案本身不变', () => {
    const plan = defaultPlan()
    const movedScenario: SimulationScenario = {
      ...scenario,
      target: { ...scenario.target, position: [rest[0] + 0.05, rest[1], rest[2]] },
    }
    const diff = diffTaskBinding(binding(), buildTaskBinding(AXIS_6R, movedScenario))
    expect(diff.match).toBe(false)
    expect(diff.targetMoved).toBe(true)
    expect(diff.activeWorkpieceChanged).toBe(false)
    expect(diff.targetDistanceM).toBeGreaterThan(0.049)
    expect(diff.notes.join(' ')).toContain('取放目标')

    const raw = simulate(plan, { robot: AXIS_6R }, scenario)
    expect(raw.permit.normalExecution).toBe(true)
    const gated = gateEvaluationByBinding(raw, diff)
    expect(gated.permit.normalExecution).toBe(false)
    expect(gated.permit.reason).toContain('任务绑定不一致')
    expect(gated.issues.some((issue) => issue.code === 'task-binding-mismatch')).toBe(true)
    // 原评估不变（复制件，不改写共享引用）。
    expect(raw.permit.normalExecution).toBe(true)

    const out = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario: movedScenario, binding: binding() })
    expect(out.evaluation.permit.normalExecution).toBe(false)
    expect(out.mismatch?.targetMoved).toBe(true)
  }, 120000)

  it('相同场景重复复核得到相同轨迹与事件；绑定缺失时保留说明但不伪造不一致', () => {
    const plan = defaultPlan()
    const a = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario, binding: binding() })
    const b = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario, binding: binding() })
    expect(JSON.stringify(a.evaluation)).toBe(JSON.stringify(b.evaluation))
    const missing = diffTaskBinding(null, binding())
    expect(missing.match).toBe(true)
    expect(missing.notes.join(' ')).toContain('没有保存取放绑定')
  }, 120000)
})

describe('V2.0-0 方案库与过期隔离（最小字段）', () => {
  it('候选进入方案库不会自动成为基准或工作方案；基准/工作方案/复核对象均由用户动作指定', () => {
    const plan = defaultPlan()
    const evaluation = simulate(plan, { robot: AXIS_6R }, scenario, { source: 'auto-planner' })
    let library = createPlanLibrary()
    expect(library.baselineId).toBeNull()
    const entry: PlanLibraryEntry = {
      id: plan.id,
      plan,
      parentId: null,
      origin: 'auto-planner',
      note: '候选',
      taskBinding: binding(),
      createdSeq: 1,
      passed: true,
      passedSeq: 1,
    }
    library = addPlanEntry(library, entry)
    expect(library.entries).toHaveLength(1)
    expect(library.baselineId).toBeNull()
    expect(library.workingId).toBeNull()
    expect(library.reviewId).toBe(plan.id)
    library = setPlanReviewTarget(library, null)
    library = setBaselinePlan(library, plan.id)
    expect(library.baselineId).toBe(plan.id)
    library = setWorkingPlan(library, plan.id)
    expect(library.workingId).toBe(plan.id)
    expect(findPlanEntry(library, plan.id)?.passed).toBe(true)

    library = markPlanEntryPassed(library, plan.id, 3)
    expect(library.entries[0].passedSeq).toBe(3)
    expect(library.baselineId).toBe(plan.id)
    // 未知 ID 不污染库。
    expect(setBaselinePlan(library, 'not-there').baselineId).toBe(plan.id)
    expect(evaluation.permit.normalExecution).toBe(true)
  })

  it('场景变化只把旧复核记录标 stale，保留原评估与轨迹；stale/绑定不一致都没有正常许可', () => {
    const plan = defaultPlan()
    const evaluation = simulate(plan, { robot: AXIS_6R }, scenario, { source: 'auto-planner' })
    const record = reviewRecord(plan, evaluation)
    expect(reviewNormalExecution(record)).toBe(true)
    const stale = markReviewsStale([record], 1, '场景已改变')
    expect(stale[0].stale).toBe(true)
    expect(stale[0].staleReason).toBe('场景已改变')
    expect(stale[0].evaluation).toBe(evaluation)
    expect(stale[0].evaluation.candidate.sequence?.samples.length).toBe(
      evaluation.candidate.sequence?.samples.length,
    )
    expect(reviewNormalExecution(stale[0])).toBe(false)
    // 已 stale 的记录在后续版本中不被重复改写。
    const again = markReviewsStale(stale, 2, '第二次')
    expect(again[0].staleReason).toBe('场景已改变')
    // 同版本场景变化不会误标新记录（只有更旧版本被标）。
    expect(markReviewsStale([{ ...record, sceneRevision: 2, stale: false }], 2, 'x')[0].stale).toBe(false)
    // 绑定不一致的记录也没有正常许可。
    const diff = diffTaskBinding(binding(), buildTaskBinding(AXIS_6R, { ...scenario, target: { ...scenario.target, position: [0, 0, 0] } }))
    const mismatchRecord = { ...record, mismatch: diff }
    expect(reviewNormalExecution(mismatchRecord)).toBe(false)
    expect(reviewNormalExecution(null)).toBe(false)
  })
})

describe('V2.0-0 中断信息：受控 MoveJ → 不可达 MoveL 恰好 90 个真实样本', () => {
  const home = AXIS_6R.homeJointsDeg.map(degToRad)
  const partialPlan: MotionPlan = {
    format: MOTION_PLAN_FORMAT,
    id: 'v20-partial-90',
    name: 'v20 partial 90',
    description: '受控部分轨迹样例：MoveJ 后接不可达 MoveL',
    source: 'manual',
    robotId: AXIS_6R.id,
    initialJoints: home,
    homeJoints: home,
    sampleInterval: 0.02,
    commands: [
      {
        id: 'v20-movej',
        label: 'MoveJ 90 样本',
        kind: 'MoveJ',
        phase: 'approach',
        duration: 1.78,
        targetJoints: [10, -25, 40, 5, -50, 15].map(degToRad),
      },
      {
        id: 'v20-movel',
        label: '不可达 MoveL',
        kind: 'MoveL',
        phase: 'approach',
        targetPose: { position: [5, 1.2, 0], quaternion: [0, 0, 0, 1] },
      },
    ],
  }

  it('同配置得到 90 个样本、正确末态、结构化中断与首个缺失时间；未验证区间不被通过', () => {
    const evaluation = simulate(partialPlan, { robot: AXIS_6R }, scenario, { source: 'manual' })
    const candidate = evaluation.candidate
    expect(candidate.generation).toBe('partial')
    expect(candidate.sequence).toBeNull()
    expect(candidate.partial?.samples.length).toBe(90)
    expect(candidate.partial?.samples[0].joints).toEqual(home)
    expect(candidate.partial?.failureIndex).toBe(90)
    expect(candidate.partial?.lastValidPose?.sampleIndex).toBe(89)
    expect(candidate.partial?.lastValidPose?.time).toBeCloseTo(1.78, 9)
    expect(candidate.partial?.lastValidPose?.stepId).toBe('v20-movej')
    expect(candidate.partial?.lastValidPose?.stepIndex).toBe(0)
    expect(candidate.partial?.failureAtTime).toBeCloseTo(1.78, 9)
    expect(candidate.partial?.nextMissingTime).toBeCloseTo(1.78, 9)
    expect(candidate.partial?.nextMissingStepId).toBe('v20-movel')
    expect(candidate.interruption).toEqual({
      commandId: 'v20-movel',
      commandIndex: 1,
      frame: 0,
      frames: 0,
    })
    expect(candidate.failure?.stage).toBe('v20-movel')
    expect(candidate.failure?.category).toMatch(/geometric-unreachable|ik-not-converged/)
    expect(evaluation.validation.status).toBe('incomplete')
    expect(evaluation.validation.samples).toBe(0)
    expect(evaluation.validation.substeps).toBe(0)
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('partial-samples')
    expect(evaluation.validation.events).toEqual([])
  }, 60000)

  it('无候选样例不产生伪轨迹：generation=none、无 partial/sequence、无中断样本', () => {
    const noSamples: MotionPlan = {
      ...partialPlan,
      id: 'v20-none',
      commands: [partialPlan.commands[1]],
    }
    const evaluation = simulate(noSamples, { robot: AXIS_6R }, scenario, { source: 'manual' })
    expect(evaluation.candidate.generation).toBe('none')
    expect(evaluation.candidate.partial).toBeNull()
    expect(evaluation.candidate.sequence).toBeNull()
    expect(evaluation.validation.status).toBe('not-validated')
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('none')
    expect(evaluation.candidate.interruption).toEqual({
      commandId: 'v20-movel',
      commandIndex: 0,
      frame: 0,
      frames: 0,
    })
  }, 60000)
})
