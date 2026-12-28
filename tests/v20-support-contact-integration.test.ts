import { describe, expect, it } from 'vitest'
import { createInitialWorkcellState, getCellForState, yawQuaternion } from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import { AXIS_6R } from '../src/domain/robot'
import { planWorkcellMotion, planWorkcellMotionPlan, validateCompiledSequence } from '../src/simulation/planner'
import { buildTaskBinding, reviewPlanAgainstScenario } from '../src/simulation/planReview'
import { solveIK } from '../src/simulation/kinematics'

/**
 * V2.0 G09 接入验证器：正常支撑只记 notes（合法接触），过量穿透记 support-contact violation。
 * 场景：默认正放工件由真实规划器生成完整 sequence，再改变传入的放置目标高度做对照。
 */
describe('G09 支撑接触接入 validateCompiledSequence', () => {
  it('正常支撑：验证通过、无 support-contact 违反，notes 记录 allowed-support 判定；下移 4 mm：检出 excessive-penetration', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const cell = getCellForState(WORKCELL, state)
    const rest = getWorkpieceRestPose(cell).placed
    const target = {
      position: [...rest] as Vec3,
      quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as Quat,
    }
    const result = planWorkcellMotion({
      robot: AXIS_6R,
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: state.activeWorkpieceId!,
      target,
      startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
    })
    expect(result.ok).toBe(true)
    if (!result.ok) return
    const sequence = result.sequence

    const valid = validateCompiledSequence({
      robot: AXIS_6R,
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: state.activeWorkpieceId!,
      target,
      sequence,
    })
    expect(valid.ok).toBe(true)
    expect(valid.violations.some((violation) => violation.code === 'support-contact')).toBe(false)
    const validNotes = (valid.checks?.notes ?? []).join(' ')
    expect(validNotes).toContain('支撑接触判定')
    expect(validNotes).toContain('allowed-support')
    expect(validNotes).toContain('seekdelta.support-contact/1')

    // 过量穿透：目标高度下移 4 mm（远超 0.8 mm 穿透容差）→ 支撑接触违反。
    const lowered = {
      ...target,
      position: [target.position[0], target.position[1] - 0.004, target.position[2]] as Vec3,
    }
    const bad = validateCompiledSequence({
      robot: AXIS_6R,
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: state.activeWorkpieceId!,
      target: lowered,
      sequence,
    })
    expect(bad.ok).toBe(false)
    const supportViolations = bad.violations.filter((violation) => violation.code === 'support-contact')
    expect(supportViolations.length).toBeGreaterThan(0)
    expect(supportViolations[0].diagnostic).toContain('excessive-penetration')
    expect(supportViolations[0].diagnostic).toContain('支撑')
    expect(supportViolations[0].diagnostic).toContain('seekdelta.support-contact/1')
    expect(['afterRelease', 'final']).toContain(supportViolations[0].validationPhase)
    expect(bad.failures.some((failure) => failure.includes('支撑接触违反'))).toBe(true)
    // 合法支撑接触不因这次违规而被伪造成 violation；同一序列在合法目标下仍通过。
    expect(valid.ok).toBe(true)
  }, 120000)
})

describe('G09 规划与验证一致：目标支撑接触共用同一规则', () => {
  it('目标下移 4 mm（过量穿透）→ 规划入口即被 target-unsupported 拒绝（与验证器 excessive-penetration 同源）；正常目标仍可规划', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const cell = getCellForState(WORKCELL, state)
    const rest = getWorkpieceRestPose(cell).placed
    const target = { position: [...rest] as Vec3, quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as Quat }
    const request = {
      robot: AXIS_6R,
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: state.activeWorkpieceId!,
      startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
    }
    const normal = planWorkcellMotionPlan({ ...request, target })
    expect(normal.ok).toBe(true)

    const lowered = { ...target, position: [target.position[0], target.position[1] - 0.004, target.position[2]] as Vec3 }
    const rejected = planWorkcellMotionPlan({ ...request, target: lowered })
    expect(rejected.ok).toBe(false)
    if (rejected.ok) return
    expect(rejected.error.code).toBe('target-unsupported')
    expect(rejected.error.detail).toContain('支撑接触违反')
    expect(rejected.error.detail).toContain('excessive-penetration')
    expect(rejected.error.detail).toContain('seekdelta.support-contact/1')
    expect(rejected.error.diagnostics?.notes.join(' ')).toContain('规划与验证共用规则')
  }, 180000)
})

describe('G09 脱离后再干涉：placed 之后把 return 改成碰撞姿态 → collision 检出', () => {
  it('正常 A 方案 review 通过；把最终 return MoveJ 改成把夹爪压入放置点一侧（去掉 waypoints）→ collision（final），无许可；原方案仍通过', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const cell = getCellForState(WORKCELL, state)
    const rest = getWorkpieceRestPose(cell).placed
    const target = { position: [...rest] as Vec3, quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as Quat }
    const planned = planWorkcellMotionPlan({
      robot: AXIS_6R,
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: state.activeWorkpieceId!,
      target,
      startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
    })
    expect(planned.ok).toBe(true)
    if (!planned.ok) return
    const plan = planned.plan
    const scenario = {
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: state.activeWorkpieceId!,
      target,
    }
    const binding = buildTaskBinding(AXIS_6R, scenario)
    const baseline = reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario, binding })
    expect(baseline.evaluation.validation.status).toBe('passed')
    const sequence = baseline.evaluation.candidate.sequence
    expect(sequence).not.toBeNull()
    if (!sequence) return
    const placeStep = sequence.steps.find((step) => step.spec.id === 'step-09')
    expect(placeStep).toBeDefined()
    if (!placeStep) return

    // 脱离（release）之后：最终 return MoveJ 被改成把夹爪压向放置点一侧（偏移 -5 cm / 下移 6 cm）。
    // 该姿态在验证中触发最终阶段的碰撞（自碰撞），证明 placed 之后仍执行完整碰撞检查、无豁免。
    const buried = {
      position: [target.position[0] - 0.05, target.position[1] - 0.06, target.position[2]] as Vec3,
      quaternion: target.quaternion,
    }
    const ik = solveIK(AXIS_6R, buried, {
      seeds: [placeStep.endJoint],
      maxIterations: 180,
      positionTolerance: 5e-4,
      orientationTolerance: 2e-3,
    })
    expect(ik.status).toBe('solved')
    expect(ik.joints).not.toBeNull()
    if (!ik.joints) return
    const mutated = JSON.parse(JSON.stringify(plan)) as typeof plan
    const last = mutated.commands.find((command) => command.id === 'step-10') as
      | (typeof plan.commands[number] & { waypoints?: number[][]; waypointIds?: string[]; targetJoints?: number[] })
      | undefined
    expect(last?.kind).toBe('MoveJ')
    if (!last) return
    last.targetJoints = ik.joints.map((value) => value)
    delete last.waypoints
    delete last.waypointIds

    const out = reviewPlanAgainstScenario({ plan: mutated, robot: AXIS_6R, scenario, binding })
    expect(out.evaluation.candidate.generation).toBe('complete')
    expect(out.evaluation.validation.status).toBe('failed')
    expect(out.evaluation.permit.normalExecution).toBe(false)
    const reinterference = out.evaluation.validation.violations.filter((violation) => violation.code === 'collision')
    expect(reinterference.length).toBeGreaterThan(0)
    expect(reinterference.some((violation) => violation.validationPhase === 'final')).toBe(true)
    expect(reinterference.every((violation) => violation.validationPhase !== 'beforeGrip' && violation.validationPhase !== 'carry')).toBe(true)
    // 正常 A 方案未被改写：原基线仍通过。
    expect(plan.commands.find((command) => command.id === 'step-10')).not.toBe(last)
    expect(reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario, binding }).evaluation.validation.status).toBe('passed')
  }, 180000)
})
