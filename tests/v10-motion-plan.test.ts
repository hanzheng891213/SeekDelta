import { describe, expect, it } from 'vitest'
import {
  createInitialWorkcellState,
  createAssetInstance,
  getCellForState,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, radToDeg } from '../src/domain/math'
import {
  MOTION_PLAN_FORMAT,
  isMotionPlan,
  motionPlanCommandCounts,
  motionPlanFromSequence,
  type MotionPlan,
} from '../src/domain/motionPlan'
import type { CompiledSequence } from '../src/domain/motion'
import { AXIS_6R } from '../src/domain/robot'
import { forwardKinematics } from '../src/simulation/kinematics'
import { compileMotionPlan } from '../src/simulation/motionPlanCompiler'
import { planWorkcellMotion, planWorkcellMotionPlan, type PlanRequest } from '../src/simulation/planner'
import { simulate, type SimulationScenario } from '../src/simulation/simulate'
import { validateEvaluationInvariants } from '../src/simulation/resultContract'

const state = createInitialWorkcellState(WORKCELL)
const cell = getCellForState(WORKCELL, state)
const placed = getWorkpieceRestPose(cell).placed
const target = {
  position: [...placed] as [number, number, number],
  quaternion: yawQuaternion(degToRad(cell.target.yawDeg)),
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
const scenario: SimulationScenario = {
  cell,
  workpieces: state.workpieces,
  obstacles: state.obstacles,
  activeWorkpieceId: state.activeWorkpieceId!,
  target,
}

let cache: {
  plan: MotionPlan
  evaluation: ReturnType<typeof simulate>
  sequence: CompiledSequence
} | null = null

function solvedPlan(): NonNullable<typeof cache> {
  if (!cache) {
    const result = planWorkcellMotionPlan(request)
    if (!result.ok) throw new Error(`default plan failed: ${result.error.code} ${result.error.detail}`)
    const evaluation = simulate(result.plan, { robot: AXIS_6R }, scenario, { source: 'auto-planner' })
    if (evaluation.candidate.sequence === null) throw new Error('expected complete candidate')
    cache = { plan: result.plan, evaluation, sequence: evaluation.candidate.sequence }
  }
  return cache
}

describe('V1.0 结构化 MotionPlan → compileMotionPlan → simulate', () => {
  it('默认 6R 任务求解产出 10 条有序结构化指令，并经 simulate 得到完整通过的四层评估', () => {
    const { plan, evaluation, sequence } = solvedPlan()
    expect(plan.format).toBe(MOTION_PLAN_FORMAT)
    expect(isMotionPlan(plan)).toBe(true)
    expect(plan.source).toBe('auto-planner')
    expect(plan.robotId).toBe(AXIS_6R.id)
    expect(plan.commands).toHaveLength(10)
    expect(motionPlanCommandCounts(plan)).toEqual({ total: 10, moveJ: 4, moveL: 4, gripper: 2 })
    expect(plan.commands.map((command) => command.kind)).toEqual([
      'MoveJ', 'MoveL', 'Gripper', 'MoveL', 'MoveJ', 'MoveJ', 'MoveL', 'Gripper', 'MoveL', 'MoveJ',
    ])
    expect(new Set(plan.commands.map((command) => command.id)).size).toBe(10)
    expect(plan.initialJoints).toEqual(request.startJoints)
    expect(plan.sampleInterval).toBe(0.02)

    expect(evaluation.candidate.generation).toBe('complete')
    expect(evaluation.candidate.source).toBe('auto-planner')
    expect(evaluation.candidate.sequence).toBe(sequence)
    expect(evaluation.validation.status).toBe('passed')
    expect(evaluation.validation.samples).toBe(sequence.samples.length)
    expect(evaluation.validation.substeps).toBeGreaterThanOrEqual(sequence.samples.length - 1)
    expect(evaluation.validation.violations).toEqual([])
    expect(evaluation.validation.events).toEqual([])
    expect(evaluation.permit.normalExecution).toBe(true)
    expect(evaluation.replay.eligibility).toBe('full-candidate')
    expect(evaluation.issues).toEqual([])
    expect(validateEvaluationInvariants(evaluation).ok).toBe(true)
  }, 120000)

  it('同一 MotionPlan 重复编译逐样本一致；planWorkcellMotion 旧入口与 structured 路径产物一致', () => {
    const { plan, sequence } = solvedPlan()
    const again = compileMotionPlan(plan, { robot: AXIS_6R, cell })
    expect(again.ok).toBe(true)
    if (!again.ok) return
    expect(again.sequence.samples).toEqual(sequence.samples)
    expect(again.sequence.steps).toEqual(sequence.steps)
    expect(JSON.stringify(again.sequence)).toBe(JSON.stringify(sequence))

    // 兼容入口仍走同一套编译与验证：同一请求得到相同序列。
    const legacy = planWorkcellMotion(request)
    expect(legacy.ok).toBe(true)
    if (legacy.ok) {
      expect(legacy.sequence.samples).toEqual(sequence.samples)
      expect(legacy.sequence.diagnostics.validated).toBe(true)
      expect(legacy.sequence.diagnostics.validationSamples).toBe(sequence.samples.length)
    }
  }, 120000)

  it('motionPlanFromSequence 还原的 MotionPlan 再交给 simulate 仍为完整通过', () => {
    const { evaluation, sequence } = solvedPlan()
    const plan = motionPlanFromSequence(sequence, {
      source: 'auto-planner',
      robotId: AXIS_6R.id,
    })
    expect(isMotionPlan(plan)).toBe(true)
    expect(plan.commands).toHaveLength(10)
    expect(plan.initialJoints).toEqual(sequence.samples[0].joints)
    expect(plan.sampleInterval).toBe(sequence.sampleInterval)
    expect(plan.pickToolQuaternion).toEqual(sequence.pickToolQuaternion)
    expect(plan.pickObjectQuaternion).toEqual(sequence.pickObjectQuaternion)
    const second = simulate(plan, { robot: AXIS_6R }, scenario, { source: 'auto-planner' })
    expect(second.candidate.generation).toBe('complete')
    expect(second.validation.status).toBe('passed')
    expect(second.permit.normalExecution).toBe(true)
    expect(second.candidate.sequence?.samples.length).toBe(sequence.samples.length)
    expect(evaluation.permit.normalExecution).toBe(true)
  }, 120000)

  it('MoveJ 遵循三次时间标度；MoveL 样本回代满足位置/姿态容差；末样本到达目标关节', () => {
    const { sequence } = solvedPlan()
    const moveJ = sequence.steps.find((step) => step.spec.kind === 'MoveJ' && (step.waypoints?.length ?? 0) <= 2)
    expect(moveJ, '需要一段直线关节路点的 MoveJ 来核对时间标度').toBeDefined()
    if (moveJ) {
      const stepSamples = sequence.samples.filter((sample) => sample.stepIndex === moveJ.index)
      expect(stepSamples.length).toBeGreaterThan(2)
      const start = moveJ.startJoint
      const goal = moveJ.endJoint
      const duration = moveJ.endTime - moveJ.startTime
      let previousProgress = -1
      for (const sample of stepSamples) {
        const u = (sample.time - moveJ.startTime) / duration
        const s = u * u * (3 - 2 * u)
        for (let axis = 0; axis < start.length; axis += 1) {
          expect(sample.joints[axis]).toBeCloseTo(start[axis] + (goal[axis] - start[axis]) * s, 6)
        }
        expect(sample.progress).toBeGreaterThanOrEqual(previousProgress)
        previousProgress = sample.progress
      }
      expect(stepSamples.at(-1)?.joints).toEqual(goal)
    }

    const moveLSteps = sequence.steps.filter((step) => step.spec.kind === 'MoveL')
    expect(moveLSteps.length).toBe(4)
    for (const step of moveLSteps) {
      const samplesStep = sequence.samples.filter((sample) => sample.stepIndex === step.index)
      expect(samplesStep.length).toBeGreaterThan(1)
      expect(samplesStep.at(-1)?.joints).toEqual(step.endJoint)
      expect(samplesStep[0].joints).toEqual(step.startJoint)
      for (const sample of samplesStep) {
        const fk = forwardKinematics(AXIS_6R, sample.joints).tcp
        expect(sample.tcp.position[0]).toBeCloseTo(fk.position[0], 9)
        expect(sample.tcp.position[1]).toBeCloseTo(fk.position[1], 9)
        expect(sample.tcp.position[2]).toBeCloseTo(fk.position[2], 9)
      }
      const last = samplesStep[samplesStep.length - 1]
      const goalPose = step.spec.targetPose
      expect(goalPose).toBeDefined()
      if (goalPose) {
        expect(Math.abs(last.tcp.position[0] - goalPose.position[0])).toBeLessThanOrEqual(5e-4)
        expect(Math.abs(last.tcp.position[1] - goalPose.position[1])).toBeLessThanOrEqual(5e-4)
        expect(Math.abs(last.tcp.position[2] - goalPose.position[2])).toBeLessThanOrEqual(5e-4)
        const dot = Math.abs(
          last.tcp.quaternion.reduce((sum, value, index) => sum + value * goalPose.quaternion[index], 0),
        )
        expect(2 * Math.acos(Math.min(1, dot))).toBeLessThanOrEqual(2e-3)
      }
    }
    expect(sequence.diagnostics.moveLMaxPositionError).toBeLessThanOrEqual(5e-4)
    expect(sequence.diagnostics.moveLMaxOrientationError).toBeLessThanOrEqual(2e-3)
    expect(sequence.samples.at(-1)?.joints).toEqual(sequence.steps.at(-1)?.endJoint)
    expect(sequence.duration).toBeGreaterThan(6)
  }, 120000)

  it('已知碰撞受控输入：完整候选保留、验证失败、禁止正常执行但可 full-candidate 诊断回放', () => {
    const { plan, sequence } = solvedPlan()
    const collisionState = structuredClone(state)
    collisionState.obstacles.push(createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0]))
    const collisionScenario: SimulationScenario = { ...scenario, obstacles: collisionState.obstacles }
    const failed = simulate(plan, { robot: AXIS_6R }, collisionScenario, { source: 'auto-planner' })

    expect(failed.candidate.generation).toBe('complete')
    expect(failed.candidate.sequence?.samples.length).toBe(sequence.samples.length)
    expect(failed.candidate.sequence?.samples).toEqual(sequence.samples)
    expect(failed.validation.status).toBe('failed')
    expect(failed.validation.violations.length).toBeGreaterThan(0)
    expect(failed.validation.events.length).toBeGreaterThan(0)
    expect(failed.validation.checks).not.toBeNull()
    expect(failed.permit.normalExecution).toBe(false)
    expect(failed.permit.reason).toContain('诊断回放')
    expect(failed.replay.eligibility).toBe('full-candidate')
    expect(failed.issues).toEqual([])
    expect(validateEvaluationInvariants(failed).ok).toBe(true)

    const event = failed.validation.events[0]
    expect(event.kind).toBe('collision')
    expect(event.id).toMatch(/^EV-/)
    expect(event.source).toBeTruthy()
    expect(event.targetId).toBeTruthy()
    expect(event.stepId).toBeTruthy()
    expect(event.stepIndex).toBeGreaterThanOrEqual(0)
    expect(event.fromSampleIndex).not.toBeNull()
    expect(event.toSampleIndex).not.toBeNull()
    expect(Number.isFinite(event.firstTime)).toBe(true)
    expect(Number.isFinite(event.lastTime)).toBe(true)
    expect(event.lastTime).toBeGreaterThanOrEqual(event.firstTime)
    expect(event.violationCount).toBeGreaterThan(0)
    expect(event.label).toContain(event.stepId ?? '')
  }, 120000)

  it('无完整候选受控输入：几何不可达 → generation=none、无 sequence、无许可、无回放', () => {
    // 把目标推到极远 X：几何上界不能满足（经真实 planner 的结构化入口，不手写失败样例）。
    const farRequest: PlanRequest = {
      ...request,
      target: {
        position: [1.5, WORKCELL.tableTopY + 0.026, 0],
        quaternion: target.quaternion,
      },
    }
    const result = planWorkcellMotionPlan(farRequest)
    expect(result.ok).toBe(false)
    if (result.ok) return
    expect(result.error.diagnostics?.category).toBe('geometric-unreachable')
    const evaluation = simulate({ ok: false, error: result.error }, { robot: AXIS_6R }, scenario, {
      source: 'auto-planner',
    })
    expect(evaluation.candidate.generation).toBe('none')
    expect(evaluation.candidate.sequence).toBeNull()
    expect(evaluation.candidate.partial).toBeNull()
    expect(evaluation.validation.status).toBe('not-validated')
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('none')
    expect(evaluation.validation.samples).toBe(0)
    expect(evaluation.validation.events).toEqual([])
  }, 120000)

  it('编译中断：MoveL 目标不可解时保留此前真实 MoveJ 样本为 partial，不生成完整 sequence', () => {
    const { plan } = solvedPlan()
    // 保留第一条 MoveJ（样本已生成），再给一条明确不可达的 MoveL。
    const broken: MotionPlan = {
      ...plan,
      id: 'v10-partial-probe',
      commands: [
        plan.commands[0],
        {
          id: 'step-02-broken',
          label: '远距离不可达 MoveL',
          kind: 'MoveL',
          phase: 'approach',
          targetPose: { position: [5, 1.2, 0], quaternion: plan.commands[1].kind === 'MoveL' ? plan.commands[1].targetPose.quaternion : [0, 0, 0, 1] },
        },
      ],
    }
    const evaluation = simulate(broken, { robot: AXIS_6R }, scenario, { source: 'auto-planner' })
    const candidate = evaluation.candidate
    expect(candidate.generation).toBe('partial')
    expect(candidate.sequence).toBeNull()
    expect(candidate.partial).not.toBeNull()
    expect(candidate.partial?.samples.length).toBeGreaterThan(0)
    expect(candidate.partial?.lastValidPose?.sampleIndex).toBe((candidate.partial?.samples.length ?? 0) - 1)
    expect(candidate.partial?.samples.length).toBeLessThan(solvedPlan().sequence.samples.length)
    expect(candidate.failure?.category).toMatch(/geometric-unreachable|ik-not-converged/)
    expect(candidate.failure?.stage).toBe('step-02-broken')
    expect(candidate.failure?.notes.join(' ')).toContain('已保留')
    expect(evaluation.validation.status).toBe('incomplete')
    expect(evaluation.validation.samples).toBe(0)
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('partial-samples')
    expect(evaluation.replay.reason).toContain('部分')
    expect(evaluation.issues).toEqual([])
    // 部分样本来自真实 MoveJ 编译，共享同一份样本数据（不是补造）。
    expect(candidate.partial?.samples[0]).toEqual(solvedPlan().sequence.samples[0])
  }, 120000)

  it('非法 MotionPlan 输入（缺字段 / 空指令 / 机器人不匹配）返回 none 而非抛出', () => {
    const invalidEmpty: MotionPlan = {
      ...solvedPlan().plan,
      id: 'empty',
      commands: [],
    }
    const empty = simulate(invalidEmpty, { robot: AXIS_6R }, scenario)
    expect(empty.candidate.generation).toBe('none')
    expect(empty.candidate.failure?.category).toBe('input-invalid')
    expect(empty.permit.normalExecution).toBe(false)
    expect(empty.replay.eligibility).toBe('none')

    const mismatch = simulate({ ...solvedPlan().plan, robotId: 'axis-7r' }, { robot: AXIS_6R }, scenario)
    expect(mismatch.candidate.generation).toBe('none')
    expect(mismatch.candidate.failure?.reason).toBe('robot-mismatch')
    expect(mismatch.validation.status).toBe('not-validated')

    const nul = simulate(null, { robot: AXIS_6R }, scenario)
    expect(nul.candidate.generation).toBe('none')
    expect(nul.permit.normalExecution).toBe(false)
  })
})

describe('MotionPlan 结构字段与 3R/7R 可扩展性', () => {
  it('MoveJ 的 waypoints 保留显式路径；Gripper 开度/工件状态显式写入；没有被验证器改写', () => {
    const { plan } = solvedPlan()
    const moveJ = plan.commands.find((command) => command.kind === 'MoveJ')
    expect(moveJ?.kind).toBe('MoveJ')
    if (moveJ?.kind === 'MoveJ') {
      expect(moveJ.waypoints?.[0]).toEqual(plan.initialJoints)
      expect(moveJ.waypoints?.at(-1)).toEqual(moveJ.targetJoints)
    }
    const moveJs = plan.commands.filter((command) => command.kind === 'MoveJ')
    expect(moveJs).toHaveLength(4)
    for (const command of moveJs) {
      if (command.kind !== 'MoveJ') continue
      expect(command.waypoints, `${command.id} 必须保留显式路点`).toBeDefined()
      expect(command.waypoints?.at(-1)).toEqual(command.targetJoints)
    }
    const gripperCommands = plan.commands.filter((command) => command.kind === 'Gripper')
    expect(gripperCommands).toHaveLength(2)
    expect(gripperCommands[0].kind === 'Gripper' && gripperCommands[0].endWorkpieceState).toBe('gripped')
    expect(gripperCommands[1].kind === 'Gripper' && gripperCommands[1].endWorkpieceState).toBe('placed')
    expect(gripperCommands[1].kind === 'Gripper' && gripperCommands[1].targetAperture).toBe(1)
    const before = JSON.stringify(plan)
    simulate(plan, { robot: AXIS_6R }, scenario)
    expect(JSON.stringify(plan)).toBe(before)
  }, 120000)

  it('radToDeg/degToRad 仅为界面边界；MoveJ 目标关节由度换算不改变计划（数值自检）', () => {
    const joints = [10, -20, 35, 0, -40, 25]
    expect(joints.map((value) => radToDeg(degToRad(value)))).toEqual(joints)
  })
})
