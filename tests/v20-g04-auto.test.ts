import { describe, expect, it } from 'vitest'
import {
  assetDefinition,
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import { AXIS_6R } from '../src/domain/robot'
import { planWorkcellMotionPlan, type PlanRequest } from '../src/simulation/planner'
import { searchBoxGraspCandidates } from '../src/simulation/graspStrategies'
import { buildTaskBinding, reviewPlanAgainstScenario } from '../src/simulation/planReview'
import { assetWorldAABB } from '../src/simulation/support'
import { detectWorkpieceSupport } from '../src/simulation/workpieceRuntime'
import { uprightCosine } from '../src/simulation/collision'

/**
 * V2.0 G04 · 侧放长方体自动有限候选整体成功（Node 级）。
 *
 * 受控输入：bar 96×36×50 mm 绕局部 Z 轴侧立 90°（世界高度 = 96 mm），稳定放在
 * 双层 tower 的顶面（O-02 顶面 1.46 m）；取件位在塔顶（x=0.34 m, z=0.15 m），
 * 目标为传送带默认落点、竖直姿态。标准竖直策略不适用（uprightCosine≈0）；
 * top-approach 候选因取件位可达性失败，最终自动选中 side-approach-c3-a2+-d0，
 * 整段 planner 成功且统一复核 complete / passed / permit=true / violations=[]。
 *
 * 没有修改规划 / 碰撞 / 接触规则或阈值，也没有使用 manualGrasp 或外部路径。
 * 这是受控场景的自动有限候选整体成功；默认场景侧放立方体仍为负例，见 probe。
 */

const ROT_Z90: Quat = [0, 0, Math.SQRT1_2, Math.SQRT1_2]
const TOWER_X = 0.36
const TOWER_Z = 0.15
const BAR_PICK_X = 0.34
const SIDE_CANDIDATE_ID = 'side-approach-c3-a2+-d0'

function buildSetup() {
  const state = createInitialWorkcellState(WORKCELL)
  const cell = getCellForState(WORKCELL, state)
  const tower = assetDefinition('tower')
  const obstacles = []
  let topY = cell.tableTopY
  for (let index = 0; index < 2; index += 1) {
    topY += tower.dims[1]
    obstacles.push(
      createAssetInstance('tower', index + 1, [TOWER_X, topY - tower.dims[1] / 2, TOWER_Z]),
    )
  }
  state.obstacles = obstacles
  const active = state.workpieces[0]
  const bar = assetDefinition('bar')
  active.kind = 'bar'
  active.position = [BAR_PICK_X, topY + bar.dims[0] / 2, TOWER_Z]
  active.quaternion = [...ROT_Z90]
  state.activeWorkpieceId = active.id

  const target = {
    position: [0.2, cell.conveyor.beltTopY + bar.dims[1] / 2, 0.36] as Vec3,
    quaternion: yawQuaternion(degToRad(-19.8)) as Quat,
  }
  const home = AXIS_6R.homeJointsDeg.map(degToRad)
  const request: PlanRequest = {
    robot: AXIS_6R,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: active.id,
    target,
    startJoints: home,
    homeJoints: home,
    assetStates: { [active.id]: { motion: 'resting', outOfBounds: null } },
  }
  return { state, cell, active, target, request, topY }
}

describe('V2.0 G04 侧放长方体自动有限候选整体成功', () => {
  it('稳定侧立 bar 于双层 tower 顶 → 标准竖直策略不适用；自动 side-approach 选中并整段通过（真实 planner + review）', () => {
    const setup = buildSetup()
    const { active, state, cell, target, request, topY } = setup
    const barDims = assetDefinition('bar').dims

    // 稳定支撑：bar 的世界 AABB 底面正好落在 O-02 顶面，四角投影面积全部落在塔顶内。
    expect(topY).toBeCloseTo(1.46, 9)
    const aabb = assetWorldAABB(active)
    expect(aabb.minY).toBeCloseTo(topY, 9)
    expect(aabb.maxY).toBeCloseTo(topY + barDims[0], 9)
    expect(aabb.minX).toBeGreaterThanOrEqual(TOWER_X - assetDefinition('tower').dims[0] / 2)
    expect(aabb.maxX).toBeLessThanOrEqual(TOWER_X + assetDefinition('tower').dims[0] / 2)
    expect(aabb.minZ).toBeGreaterThanOrEqual(TOWER_Z - assetDefinition('tower').dims[2] / 2)
    expect(aabb.maxZ).toBeLessThanOrEqual(TOWER_Z + assetDefinition('tower').dims[2] / 2)
    const support = detectWorkpieceSupport(active, cell, [...state.obstacles, ...state.workpieces])
    expect(support.kind).not.toBe('none')
    expect(support.objectId).toBe('O-02')
    expect(support.topY).toBeCloseTo(topY, 9)
    expect(support.contactAreaM2).toBeCloseTo(barDims[1] * barDims[2], 6)
    // 姿态：局部 X 被竖起来（uprightCosine≈0），不再是标准竖直策略；有限候选 18 个。
    expect(Math.abs(uprightCosine(active.quaternion))).toBeLessThan(1e-9)
    const search = searchBoxGraspCandidates({ robot: AXIS_6R, active })
    expect(search.strategy).toBe('finite-box')
    expect(search.candidates).toHaveLength(18)
    expect(search.candidates[0].strategy).toBe('top-approach')
    const sideOrder = search.candidates.findIndex((candidate) => candidate.id === SIDE_CANDIDATE_ID)
    expect(sideOrder).toBe(9)
    expect(search.candidates[sideOrder].strategy).toBe('side-approach')
    expect(search.candidates[sideOrder].width).toBeCloseTo(barDims[2], 12)
    expect(search.candidates[sideOrder].aperture).toBeGreaterThan(0)

    // 真实自动规划（无 manualGrasp / 无 manualGraspOnly）。
    const planned = planWorkcellMotionPlan(request)
    expect(planned.ok).toBe(true)
    if (!planned.ok) return
    const plan = planned.plan
    const attempts = planned.graspSearch?.attempts ?? []
    expect(planned.graspSearch?.strategy).toBe('finite-box')
    expect(attempts.length).toBeGreaterThan(sideOrder)
    expect(attempts[0].candidateId).toBe('top-approach-c2-a2+-d0')
    expect(attempts[0].outcome).not.toBe('selected')
    expect(attempts.some((attempt) => attempt.candidateId === SIDE_CANDIDATE_ID && attempt.outcome === 'selected')).toBe(true)
    const selected = attempts.filter((attempt) => attempt.outcome === 'selected')
    expect(selected).toHaveLength(1)
    expect(selected[0].candidateId).toBe(SIDE_CANDIDATE_ID)
    expect(attempts.some((attempt) => attempt.outcome === 'lift-collision' || attempt.outcome === 'approach-collision' || attempt.outcome === 'ik-grasp-failed' || attempt.outcome === 'ik-above-failed')).toBe(true)
    expect(plan.workpieceId).toBe(active.id)
    expect(plan.source).toBe('auto-planner')
    expect(plan.commands.map((command) => `${command.id}:${command.kind}`)).toEqual([
      'step-01:MoveJ', 'step-02:MoveL', 'step-03:Gripper', 'step-04:MoveL', 'step-05:MoveJ',
      'step-06:MoveJ', 'step-07:MoveL', 'step-08:Gripper', 'step-09:MoveL', 'step-10:MoveJ',
    ])
    expect(plan.commands).toHaveLength(10)
    expect(plan.pickToolQuaternion).toBeDefined()
    expect(Math.abs(plan.pickToolQuaternion![3])).toBeCloseTo(1, 9)
    expect(Math.hypot(...plan.pickToolQuaternion!)).toBeCloseTo(1, 9)

    // 统一复核：完整候选、验证通过、正常许可；无 violation / event；绑定与场景匹配。
    const scenario = {
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: active.id,
      target,
    }
    const binding = buildTaskBinding(AXIS_6R, scenario)
    const reviewed = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario, binding })
    const evaluation = reviewed.evaluation
    expect(reviewed.mismatch.match).toBe(true)
    expect(evaluation.candidate.generation).toBe('complete')
    expect(evaluation.candidate.source).toBe('auto-planner')
    expect(evaluation.validation.status).toBe('passed')
    expect(evaluation.validation.violations).toEqual([])
    expect(evaluation.validation.events).toEqual([])
    expect(evaluation.permit.normalExecution).toBe(true)
    expect(evaluation.replay.eligibility).toBe('full-candidate')
    expect(evaluation.issues).toEqual([])
    expect(evaluation.candidate.sequence?.samples.length ?? 0).toBeGreaterThan(0)
    expect(evaluation.validation.samples).toBeGreaterThan(0)

    // 可复现性：方案 JSON 往返后再次复核，样本 / 结论 / 许可逐位一致。
    const reloaded = JSON.parse(JSON.stringify(plan)) as typeof plan
    const again = reviewPlanAgainstScenario({ plan: reloaded, robot: AXIS_6R, scenario, binding })
    expect(JSON.stringify(again.evaluation.candidate.sequence?.samples)).toBe(
      JSON.stringify(evaluation.candidate.sequence?.samples),
    )
    expect(again.evaluation.validation.status).toBe('passed')
    expect(again.evaluation.permit.normalExecution).toBe(true)
    expect(again.evaluation.validation.violations).toEqual([])
  }, 300000)
})
