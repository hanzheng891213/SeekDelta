import { describe, expect, it } from 'vitest'
import {
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import { AXIS_6R } from '../src/domain/robot'
import { planManualJointPath, planWorkcellMotionPlan, type PlanRequest } from '../src/simulation/planner'
import { buildTaskBinding, reviewPlanAgainstScenario } from '../src/simulation/planReview'
import type { SimulationScenario } from '../src/simulation/simulate'
import { planFingerprint } from '../src/domain/planLibrary'
import {
  inspectReplaceableRange,
  mapSampleRangeToCommands,
  planLocalReplacement,
} from '../src/domain/localReplacement'
import { addTeachPoint, teachPointFromJog } from '../src/domain/teachPoints'

/**
 * V2.0-7 业务验收案例 2 / 6 的 Node（真实规划 + 真实复核）级证据。
 * 不是浏览器证据；不作为 V2.0 阶段通过依据。
 */
function defaultSetup() {
  const state = createInitialWorkcellState(WORKCELL)
  const cell = getCellForState(WORKCELL, state)
  const rest = getWorkpieceRestPose(cell).placed
  const target = {
    position: [...rest] as Vec3,
    quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as Quat,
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
  return { state, cell, target, scenario, request }
}

describe('V2.0-7 案例 2：远处添加设备后复核 A（未重规划、A 保持通过）', () => {
  it('远处加设备 → 复核仍 passed / permit=true，候选样本与基线逐位相同，且新设备进入验证 assetIds', () => {
    const { scenario, request } = defaultSetup()
    const planned = planWorkcellMotionPlan(request)
    expect(planned.ok).toBe(true)
    if (!planned.ok) return
    const plan = planned.plan
    const binding = buildTaskBinding(AXIS_6R, scenario)
    const baseline = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario, binding })
    expect(baseline.evaluation.candidate.generation).toBe('complete')
    expect(baseline.evaluation.validation.status).toBe('passed')
    expect(baseline.evaluation.permit.normalExecution).toBe(true)

    // 台面最右侧远离搬运路径的角落设备（x = 1.35, z = 0）。
    const far = createAssetInstance('tower', 2, [1.35, WORKCELL.tableTopY + 0.17, 0])
    const farScenario: SimulationScenario = { ...scenario, obstacles: [...scenario.obstacles, far] }
    const out = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario: farScenario, binding })
    expect(out.mismatch.match).toBe(true)
    expect(out.evaluation.candidate.generation).toBe('complete')
    expect(out.evaluation.validation.status).toBe('passed')
    expect(out.evaluation.permit.normalExecution).toBe(true)
    // 未重规划的证据：复核结果与原候选样本逐位一致（review 只做 simulate，不调用规划器）。
    expect(out.evaluation.candidate.sequence?.samples).toEqual(baseline.evaluation.candidate.sequence?.samples)
    expect(out.evaluation.candidate.id).toBe(baseline.evaluation.candidate.id)
    // 新设备确实进入了验证所用资产列表（不是被忽略）。
    expect(out.evaluation.validation.checks?.assetIds).toContain('O-01')
    expect(out.evaluation.validation.checks?.assetIds).toContain(far.id)
    expect(out.evaluation.validation.violations).toEqual([])
  }, 180000)
})

describe('V2.0-7 案例 6：取放异常（运动学无解 vs 有解但碰撞）', () => {
  it('运动学无解：取件位置可达范围外 → pick-unreachable + 臂展解析证据', () => {
    const { state, cell, target } = defaultSetup()
    const farState = createInitialWorkcellState(WORKCELL)
    farState.workpieces[0].position = [0.5, WORKCELL.tableTopY + 0.026, -0.25]
    const result = planWorkcellMotionPlan({
      robot: AXIS_6R,
      cell,
      workpieces: farState.workpieces,
      obstacles: farState.obstacles,
      activeWorkpieceId: farState.activeWorkpieceId!,
      target,
      startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      assetStates: { [farState.workpieces[0].id]: { motion: 'resting', outOfBounds: null } },
    })
    expect(result.ok).toBe(false)
    if (result.ok) return
    expect(result.error.code).toBe('pick-unreachable')
    expect(result.error.detail).toContain('不可达')
    expect(result.error.detail).toMatch(/臂展|超出/)
    expect(result.error.diagnostics?.notes.join(' ')).toContain('解析臂展上界')
    // 没有生成“可通过”的候选/许可。
    expect(state).toBeDefined()
  }, 180000)

  it('有解但碰撞：原 A 方案在加塔后复核 → 完整候选 + 验证 failed + 事件定位；移除塔可独立复核通过', () => {
    const { scenario, request } = defaultSetup()
    const planned = planWorkcellMotionPlan(request)
    expect(planned.ok).toBe(true)
    if (!planned.ok) return
    const plan = planned.plan
    const binding = buildTaskBinding(AXIS_6R, scenario)

    const tower = createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0])
    const blockedScenario: SimulationScenario = { ...scenario, obstacles: [...scenario.obstacles, tower] }
    const blocked = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario: blockedScenario, binding })
    expect(blocked.evaluation.candidate.generation).toBe('complete')
    expect(blocked.evaluation.validation.status).toBe('failed')
    expect(blocked.evaluation.permit.normalExecution).toBe(false)
    expect(blocked.evaluation.validation.violations.some((violation) => violation.code === 'collision')).toBe(true)
    expect(blocked.evaluation.validation.events.length).toBeGreaterThan(0)
    expect(blocked.evaluation.validation.events.some((event) => event.kind === 'collision')).toBe(true)

    // 旧方案仍可独立复核：去掉塔（原场景）重新 review 通过，且无需重新规划。
    const again = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario, binding })
    expect(again.evaluation.validation.status).toBe('passed')
    expect(again.evaluation.permit.normalExecution).toBe(true)
  }, 180000)
})

describe('V2.0-7 案例 1：建立基准与 A/S0 重载一致', () => {
  it('A 方案 JSON 往返重载后方案身份指纹一致；同一场景重放样本 / 验证 / 许可一致', () => {
    const { scenario, request } = defaultSetup()
    const planned = planWorkcellMotionPlan(request)
    expect(planned.ok).toBe(true)
    if (!planned.ok) return
    const plan = planned.plan
    const binding = buildTaskBinding(AXIS_6R, scenario)
    const before = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario, binding })
    expect(before.evaluation.validation.status).toBe('passed')
    expect(before.evaluation.permit.normalExecution).toBe(true)

    // 模拟 A/S0 重载：仅经 JSON 往返，不保留任何内存对象。
    const reloaded = JSON.parse(JSON.stringify(plan)) as typeof plan
    expect(planFingerprint(reloaded)).toBe(planFingerprint(plan))
    expect(reloaded.id).toBe(plan.id)
    expect(JSON.stringify(reloaded)).toBe(JSON.stringify(plan))

    const after = reviewPlanAgainstScenario({ plan: reloaded, robot: AXIS_6R, scenario, binding })
    expect(after.evaluation.candidate.generation).toBe('complete')
    expect(after.evaluation.validation.status).toBe('passed')
    expect(after.evaluation.permit.normalExecution).toBe(true)
    expect(JSON.stringify(after.evaluation.candidate.sequence?.samples)).toBe(
      JSON.stringify(before.evaluation.candidate.sequence?.samples),
    )
    expect(after.evaluation.validation.violations).toEqual(before.evaluation.validation.violations)
    expect(after.evaluation.validation.events).toEqual(before.evaluation.validation.events)
  }, 180000)
})

describe('V2.0-7 案例 3：局部干涉（A/S1 碰撞，事件可回放并定位指令）', () => {
  it('设备移入原搬运路径 → review 完整候选但 validation failed；collision 事件带 stepId / 样本区间并可映射到指令', () => {
    const { scenario, request } = defaultSetup()
    const planned = planWorkcellMotionPlan(request)
    expect(planned.ok).toBe(true)
    if (!planned.ok) return
    const plan = planned.plan
    const binding = buildTaskBinding(AXIS_6R, scenario)
    const tower = createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0])
    const blockedScenario: SimulationScenario = { ...scenario, obstacles: [...scenario.obstacles, tower] }
    const blocked = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario: blockedScenario, binding })
    expect(blocked.evaluation.candidate.generation).toBe('complete')
    expect(blocked.evaluation.validation.status).toBe('failed')
    expect(blocked.evaluation.permit.normalExecution).toBe(false)

    const sequence = blocked.evaluation.candidate.sequence
    expect(sequence).not.toBeNull()
    if (!sequence) return
    const collision = blocked.evaluation.validation.events.find((event) => event.kind === 'collision')
    expect(collision).toBeDefined()
    if (!collision) return
    expect(collision.stepId).toBeTruthy()
    expect(collision.fromSampleIndex).not.toBeNull()
    expect(collision.toSampleIndex).not.toBeNull()
    expect(collision.fromSampleIndex!).toBeLessThanOrEqual(collision.toSampleIndex!)
    expect(collision.firstTime).toBeGreaterThanOrEqual(0)
    expect(collision.lastTime).toBeGreaterThanOrEqual(collision.firstTime)
    // 事件样本区间可映射回相关指令（定位指令 / 支撑后续局部替换的输入）。
    const mapped = mapSampleRangeToCommands(sequence, collision.fromSampleIndex!, collision.toSampleIndex!)
    expect(mapped.ok).toBe(true)
    expect(mapped.commandIds.length).toBeGreaterThan(0)
    if (collision.stepId) expect(mapped.commandIds).toContain(collision.stepId)
    // 仅局部干涉：原 A 方案文件本身未被改写。
    expect(plan.commands.length).toBe(planned.plan.commands.length)
  }, 180000)
})

describe('V2.0-7 案例 4：人工绕行（事件区间 → 手动路径重规划 → B/S1 整体通过，A 不变）', () => {
  it('设备移入路径 → 从碰撞事件定位运输区间并扩大到相邻运输段 → 规划器给出区间内关节路点 → 局部替换 → 整体验证通过', () => {
    const { state, scenario, request } = defaultSetup()
    const planned = planWorkcellMotionPlan(request)
    expect(planned.ok).toBe(true)
    if (!planned.ok) return
    const planA = planned.plan
    const planABefore = JSON.stringify(planA)
    const binding = buildTaskBinding(AXIS_6R, scenario)
    const tower = createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0])
    const blockedScenario: SimulationScenario = { ...scenario, obstacles: [...scenario.obstacles, tower] }
    const blocked = reviewPlanAgainstScenario({ plan: planA, robot: AXIS_6R, scenario: blockedScenario, binding })
    expect(blocked.evaluation.validation.status).toBe('failed')
    const sequence = blocked.evaluation.candidate.sequence
    expect(sequence).not.toBeNull()
    if (!sequence) return
    const collision = blocked.evaluation.validation.events.find((event) => event.kind === 'collision')
    expect(collision).toBeDefined()
    if (!collision || collision.fromSampleIndex === null || collision.toSampleIndex === null) return
    // 从事件首末样本定位到指令（案例 3 的能力）。
    const mapped = mapSampleRangeToCommands(sequence, collision.fromSampleIndex, collision.toSampleIndex)
    expect(mapped.ok).toBe(true)
    const eventCommandIds = mapped.commandIds
    expect(eventCommandIds.length).toBeGreaterThan(0)

    // 用户把区间边界扩到相邻运输段（step-05..step-06，均为 transport MoveJ 且夹持固定，不跨夹爪）。
    const interval = ['step-05', 'step-06']
    expect(eventCommandIds.every((id) => interval.includes(id))).toBe(true)
    const inspection = inspectReplaceableRange(planA, interval)
    expect(inspection.ok).toBe(true)
    expect(inspection.errors).toEqual([])
    if (!inspection.boundary) return
    // 原区间在轨迹里的时间（来自编译样本的 step 起止），保持名义时长不变 → timeShift = 0。
    const stepDuration = (id: string): number => {
      const step = sequence.steps.find((item) => item.spec.id === id)
      return step ? step.endTime - step.startTime : 0
    }
    const originalDuration = stepDuration('step-05') + stepDuration('step-06')
    expect(originalDuration).toBeGreaterThan(0)

    // “经示教点分段规划 / 仅重规划区间”的路径来源：真实路径规划器给出区间内关节路点（避开新设备）。
    const path = planManualJointPath({
      robot: AXIS_6R,
      cell: scenario.cell,
      assets: [...state.workpieces, ...blockedScenario.obstacles],
      activeWorkpieceId: 'P-01',
      start: inspection.boundary.startJoints,
      goal: inspection.boundary.endJoints,
      homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
    })
    expect(path).not.toBeNull()
    if (!path) return
    // 规划器路径包含起终点；作为区间内 viaJoints 使用时去掉起终点避免重复。
    const near = (a: readonly number[], b: readonly number[]): boolean =>
      a.length === b.length && a.every((value, index) => Math.abs(value - b[index]) < 1e-9)
    const viaJoints =
      path.length > 2 && near(path[0], inspection.boundary.startJoints) && near(path[path.length - 1], inspection.boundary.endJoints)
        ? path.slice(1, -1)
        : path
    const replacement = planLocalReplacement(planA, {
      commandIds: interval,
      mode: 'replan-only',
      viaJoints,
      duration: originalDuration,
    })
    expect(replacement.ok).toBe(true)
    if (!replacement.ok || !replacement.plan) return
    const planB = replacement.plan
    expect(replacement.preview?.newCommandId).toBe('cmd-repl-1')
    // 规划器生成的指令没有显式 duration（由采样器按路径计算）；局部替换写入名义时长
    // 取原区间在编译样本里的实际时长（1.1 s），因此报告相对“显式 duration 之和(0)”的变化。
    expect(replacement.preview?.durationAfter).toBeCloseTo(originalDuration, 9)
    expect(replacement.preview?.durationBefore).toBe(0)
    expect(replacement.preview?.timeShiftSeconds).toBeCloseTo(originalDuration, 9)
    expect(planB.commands.map((command) => command.id)).toEqual([
      'step-01', 'step-02', 'step-03', 'step-04', 'cmd-repl-1', 'step-07', 'step-08', 'step-09', 'step-10',
    ])
    // 区间外指令 / 参数 / ID 逐位不变；原 A 方案不变。
    for (const id of ['step-01', 'step-02', 'step-03', 'step-04', 'step-07', 'step-08', 'step-09', 'step-10']) {
      expect(planB.commands.find((command) => command.id === id)).toEqual(planA.commands.find((command) => command.id === id))
    }
    expect(JSON.stringify(planA)).toBe(planABefore)
    const replacementCommand = planB.commands.find((command) => command.id === 'cmd-repl-1')
    expect(replacementCommand?.sourceCommandIds).toEqual(interval)

    // B/S1 整体验证通过（真实 review + 同场景 / 同绑定 / 仍含新设备）。
    const out = reviewPlanAgainstScenario({ plan: planB, robot: AXIS_6R, scenario: blockedScenario, binding })
    expect(out.evaluation.candidate.generation).toBe('complete')
    expect(out.evaluation.validation.status).toBe('passed')
    expect(out.evaluation.permit.normalExecution).toBe(true)
    expect(out.evaluation.validation.violations).toEqual([])

    // A 在 S1 仍碰撞；A 在 S0 仍通过（旧方案可独立复核，未被覆盖）。
    const aStillBlocked = reviewPlanAgainstScenario({ plan: planA, robot: AXIS_6R, scenario: blockedScenario, binding })
    expect(aStillBlocked.evaluation.validation.status).toBe('failed')
    const aOriginal = reviewPlanAgainstScenario({ plan: planA, robot: AXIS_6R, scenario, binding })
    expect(aOriginal.evaluation.validation.status).toBe('passed')
    expect(aOriginal.evaluation.permit.normalExecution).toBe(true)

    // 第二种方式：经示教点分段（via-teach-points）。把规划器绕行路径的内部关节记为示教点，
    // 再显式转换为区间 MoveJ 路点；同样应整体通过 B/S1。
    const detourJoints = viaJoints[Math.floor(viaJoints.length / 2)]
    const teachPoint = teachPointFromJog({
      id: 'tp-001',
      name: '绕行示教点',
      joints: detourJoints,
      rawInput: { from: 'manual-path-interior' },
    })
    const withTeachPoint = addTeachPoint(planA, teachPoint).plan
    const teachReplacement = planLocalReplacement(withTeachPoint, {
      commandIds: interval,
      mode: 'via-teach-points',
      teachPointIds: ['tp-001'],
      duration: originalDuration,
    })
    expect(teachReplacement.ok).toBe(true)
    if (!teachReplacement.ok || !teachReplacement.plan) return
    const teachPlan = teachReplacement.plan
    expect(teachReplacement.preview?.addedTeachPointIds).toEqual(['tp-001'])
    expect(teachReplacement.preview?.newCommandId).toBe('cmd-repl-1')
    const teachCmd = teachPlan.commands.find((command) => command.id === 'cmd-repl-1')
    expect(teachCmd?.kind).toBe('MoveJ')
    if (teachCmd && teachCmd.kind === 'MoveJ') {
      expect(teachCmd.waypointIds).toContain('tp-001')
      expect(teachCmd.waypoints?.length).toBe((teachCmd.waypointIds?.length ?? 0))
    }
    expect(teachPlan.teachPoints?.find((point) => point.id === 'tp-001')?.commandId).toBe('cmd-repl-1')
    expect(teachPlan.commands.map((command) => command.id)).toEqual([
      'step-01', 'step-02', 'step-03', 'step-04', 'cmd-repl-1', 'step-07', 'step-08', 'step-09', 'step-10',
    ])
    for (const id of ['step-01', 'step-02', 'step-03', 'step-04', 'step-07', 'step-08', 'step-09', 'step-10']) {
      const original = withTeachPoint.commands.find((command) => command.id === id)
      const now = teachPlan.commands.find((command) => command.id === id)
      if (id === 'step-05' || id === 'step-06') continue
      expect(now).toEqual(original)
    }
    const teachOut = reviewPlanAgainstScenario({ plan: teachPlan, robot: AXIS_6R, scenario: blockedScenario, binding })
    expect(teachOut.evaluation.candidate.generation).toBe('complete')
    expect(teachOut.evaluation.validation.status).toBe('passed')
    expect(teachOut.evaluation.permit.normalExecution).toBe(true)
    expect(teachOut.evaluation.validation.violations).toEqual([])
  }, 300000)
})
