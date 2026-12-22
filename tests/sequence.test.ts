import { Quaternion, Vector3 } from 'three'
import { describe, expect, it } from 'vitest'
import { createInitialWorkcellState, yawQuaternion } from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, type Pose } from '../src/domain/math'
import { AXIS_3R, AXIS_6R, HOME_JOINTS_DEG, isWithinLimits } from '../src/domain/robot'
import { forwardKinematics } from '../src/simulation/kinematics'
import { emptySequence, resolveTaskOrientations } from '../src/simulation/planner'
import { buildDefaultSequence, sampleSequence } from '../src/simulation/sequence'
import { validateSequenceCollisions } from './helpers/planCollision'

const sequence = buildDefaultSequence(AXIS_6R, WORKCELL)
const state = createInitialWorkcellState(WORKCELL)
const target = {
  position: [...getWorkpieceRestPose(WORKCELL).placed] as [number, number, number],
  quaternion: yawQuaternion(degToRad(WORKCELL.target.yawDeg)),
}

describe('动态编译的抓取—放置序列与时间采样', () => {
  it('编译为 10 条指令与 50 Hz 离散样本，不依赖固定样本数或固定时长', () => {
    expect(sequence.steps).toHaveLength(10)
    expect(sequence.sampleInterval).toBe(0.02)
    expect(sequence.samples.length).toBeGreaterThan(400)
    expect(sequence.duration).toBeGreaterThan(8)
    expect(sequence.duration).not.toBe(10.1)
    const kinds = sequence.steps.reduce<Record<string, number>>((counts, step) => {
      counts[step.spec.kind] = (counts[step.spec.kind] ?? 0) + 1
      return counts
    }, {})
    expect(kinds).toEqual({ MoveJ: 4, MoveL: 4, Gripper: 2 })
    expect(sequence.diagnostics.warnings).toEqual([])
    expect(sequence.diagnostics.moveLMaxPositionError).toBeLessThanOrEqual(5e-4)
    expect(sequence.diagnostics.moveLMaxOrientationError).toBeLessThanOrEqual(2e-3)

    for (const sample of sequence.samples) {
      expect(sample.joints).toHaveLength(6)
      expect(isWithinLimits(AXIS_6R, sample.joints)).toBe(true)
      expect(sample.time).toBeGreaterThanOrEqual(-1e-9)
      expect(sample.time).toBeLessThanOrEqual(sequence.duration + 1e-9)
      expect(Math.abs(Math.hypot(...sample.tcp.quaternion) - 1)).toBeLessThan(1e-7)
    }
    for (let index = 1; index < sequence.samples.length; index += 1) {
      expect(sequence.samples[index].time + 1e-9).toBeGreaterThanOrEqual(sequence.samples[index - 1].time)
    }
    expect(sequence.samples[0].time).toBe(0)
    expect(sequence.samples.at(-1)?.time).toBeCloseTo(sequence.duration, 10)
  })

  it('每个样本都通过独立的连杆/夹爪/夹持工件碰撞回放检查', () => {
    const failures = validateSequenceCollisions({
      robot: AXIS_6R,
      cell: WORKCELL,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: 'P-01',
      target,
      sequence,
    })
    expect(failures).toEqual([])
  })

  it('起点与终点均为安全位，逐步边界连续且边界读取后一条指令起点', () => {
    const home = HOME_JOINTS_DEG.map(degToRad)
    for (let axis = 0; axis < 6; axis += 1) {
      expect(sequence.samples[0].joints[axis]).toBeCloseTo(home[axis], 9)
      expect(sequence.samples.at(-1)?.joints[axis]).toBeCloseTo(home[axis], 7)
    }
    for (let index = 1; index < sequence.steps.length; index += 1) {
      const previous = sequence.steps[index - 1]
      const current = sequence.steps[index]
      for (let axis = 0; axis < 6; axis += 1) {
        expect(current.startJoint[axis]).toBeCloseTo(previous.endJoint[axis], 9)
      }
      expect(current.startTime).toBeCloseTo(previous.endTime, 10)
      const boundary = sampleSequence(sequence, current.startTime, AXIS_6R)
      expect(boundary.joints).toEqual(current.startJoint)
      expect(boundary.stepIndex).toBe(index)
    }
  })

  it('MoveL 的每个离散样本保持在直线与姿态球面插值的容差内', () => {
    for (const step of sequence.steps.filter((item) => item.spec.kind === 'MoveL')) {
      const end = step.spec.targetPose as Pose
      const start = forwardKinematics(AXIS_6R, step.startJoint).tcp
      const startQuat = new Quaternion(...start.quaternion)
      const targetQuat = new Quaternion(...end.quaternion)
      const stepSamples = sequence.samples.filter((sample) => sample.stepIndex === step.index)
      expect(stepSamples.length).toBeGreaterThan(1)
      let worstPosition = 0
      let worstOrientation = 0
      for (const sample of stepSamples) {
        const expectedPosition = new Vector3(...start.position).lerp(new Vector3(...end.position), sample.progress)
        worstPosition = Math.max(worstPosition, new Vector3(...sample.tcp.position).distanceTo(expectedPosition))
        const expectedQuaternion = startQuat.clone().slerp(targetQuat, sample.progress)
        const angle = 2 * Math.acos(Math.min(1, Math.abs(expectedQuaternion.dot(new Quaternion(...sample.tcp.quaternion)))))
        worstOrientation = Math.max(worstOrientation, angle)
      }
      expect(worstPosition, step.spec.label).toBeLessThanOrEqual(5.2e-4)
      expect(worstOrientation, step.spec.label).toBeLessThanOrEqual(2.1e-3)
      expect(new Vector3(...stepSamples[0].tcp.position).distanceTo(new Vector3(...start.position))).toBeLessThan(1e-9)
      expect(new Vector3(...stepSamples.at(-1)!.tcp.position).distanceTo(new Vector3(...end.position))).toBeLessThan(1e-9)
    }
  })

  it('夹爪按工件宽度闭合，夹持/放置状态在各自指令末帧切换', () => {
    const closeStep = sequence.steps.find((step) => step.spec.id === 'step-03')!
    const releaseStep = sequence.steps.find((step) => step.spec.id === 'step-08')!
    expect(closeStep.spec.targetAperture).toBeGreaterThan(0)
    expect(closeStep.spec.targetAperture).toBeLessThan(1)
    expect(releaseStep.spec.targetAperture).toBe(1)

    const beforeClose = sampleSequence(sequence, closeStep.endTime - 0.001, AXIS_6R)
    expect(beforeClose.stepIndex).toBe(2)
    expect(beforeClose.workpiece).toBe('bin')
    const closed = sampleSequence(sequence, closeStep.endTime, AXIS_6R)
    expect(closed.stepIndex).toBe(3)
    expect(closed.workpiece).toBe('gripped')
    expect(closed.aperture).toBeCloseTo(closeStep.spec.targetAperture!, 3)

    const beforeRelease = sampleSequence(sequence, releaseStep.endTime - 0.001, AXIS_6R)
    expect(beforeRelease.workpiece).toBe('gripped')
    const released = sampleSequence(sequence, releaseStep.endTime, AXIS_6R)
    expect(released.workpiece).toBe('placed')
    expect(released.stepIndex).toBe(8)
    expect(released.aperture).toBeCloseTo(1, 3)
    expect(sequence.samples.at(-1)?.workpiece).toBe('placed')
  })

  it('按模拟时间采样确定、限制在区间内，并与相邻离散样本连续', () => {
    const left = sampleSequence(sequence, 4.37, AXIS_6R)
    const right = sampleSequence(sequence, 4.37, AXIS_6R)
    expect(right).toEqual(left)
    expect(sampleSequence(sequence, -5, AXIS_6R).time).toBe(0)
    expect(sampleSequence(sequence, 99, AXIS_6R).time).toBe(sequence.duration)
    expect(sampleSequence(sequence, 99, AXIS_6R).workpiece).toBe('placed')
    const exact = sequence.samples.find((sample) => sample.stepIndex === 5 && sample.progress > 0.45 && sample.progress < 0.55)
    expect(exact).toBeDefined()
    const sampled = sampleSequence(sequence, exact!.time, AXIS_6R)
    expect(sampled.joints).toEqual(exact?.joints)
    expect(sampled.tcp).toEqual(exact?.tcp)
    const midpoint = sampleSequence(sequence, (exact!.time + sequence.samples[sequence.samples.indexOf(exact!) - 1].time) / 2, AXIS_6R)
    for (let axis = 0; axis < 6; axis += 1) expect(Number.isFinite(midpoint.joints[axis])).toBe(true)
  })

  it('相同输入重复编译得到同一动态轨迹', () => {
    const again = buildDefaultSequence(AXIS_6R, WORKCELL)
    expect(again.duration).toBe(sequence.duration)
    expect(again.steps.map((step) => step.endJoint)).toEqual(sequence.steps.map((step) => step.endJoint))
    expect(again.samples.map((sample) => sample.joints)).toEqual(sequence.samples.map((sample) => sample.joints))
    expect(again.samples.map((sample) => sample.workpiece)).toEqual(sequence.samples.map((sample) => sample.workpiece))
  }, 30000)

  it('自定义采样周期改变样本数量而不改路径，目标不可达时编译抛出诊断', () => {
    const coarse = buildDefaultSequence(AXIS_6R, WORKCELL, { sampleInterval: 0.04 })
    expect(coarse.samples.length).toBeLessThan(sequence.samples.length)
    expect(coarse.duration).toBeCloseTo(sequence.duration, 9)
    expect(coarse.steps.at(-1)?.endJoint[0]).toBeCloseTo(sequence.steps.at(-1)!.endJoint[0], 7)
    const farCell = structuredClone(WORKCELL)
    farCell.target.position[0] = 1.7
    expect(() => buildDefaultSequence(AXIS_6R, farCell)).toThrow(/构建预设序列失败/)
  }, 30000)

  it('编译后解后校验：默认序列带 validated 与样本/子步计数，空序列标记未校验', () => {
    expect(sequence.diagnostics.validated).toBe(true)
    expect(sequence.diagnostics.validationSamples).toBe(sequence.samples.length)
    expect(sequence.diagnostics.validationSubsteps).toBeGreaterThanOrEqual(sequence.samples.length - 1)
    const empty = emptySequence(HOME_JOINTS_DEG.map(degToRad))
    expect(empty.samples).toEqual([])
    expect(empty.diagnostics.validated).toBe(false)
    expect(empty.diagnostics.validationSamples).toBe(0)
    expect(empty.diagnostics.validationSubsteps).toBe(0)
    expect(empty.diagnostics.warnings).not.toEqual([])
  })

  it('3R 默认场景生成 10 步三关节序列，工具朝下放置且独立回放通过', () => {
    const robot = AXIS_3R
    const home = robot.homeJointsDeg.map(degToRad)
    const threeSequence = buildDefaultSequence(robot, WORKCELL)
    expect(threeSequence.steps).toHaveLength(10)
    expect(threeSequence.diagnostics.validated).toBe(true)
    expect(threeSequence.diagnostics.validationSamples).toBe(threeSequence.samples.length)
    expect(threeSequence.samples.length).toBeGreaterThan(400)
    for (const sample of threeSequence.samples) {
      expect(sample.joints).toHaveLength(3)
      expect(isWithinLimits(robot, sample.joints)).toBe(true)
    }
    for (let axis = 0; axis < 3; axis += 1) {
      expect(threeSequence.samples[0].joints[axis]).toBeCloseTo(home[axis], 9)
      expect(threeSequence.samples.at(-1)!.joints[axis]).toBeCloseTo(home[axis], 7)
    }
    const active = state.workpieces[0]
    const orientations = resolveTaskOrientations(robot, WORKCELL, active, target.position, degToRad(WORKCELL.target.yawDeg))
    const effectiveTarget = {
      position: [...target.position] as [number, number, number],
      quaternion: yawQuaternion(orientations.targetObjectYaw),
    }
    expect(
      validateSequenceCollisions({
        robot,
        cell: WORKCELL,
        workpieces: state.workpieces,
        obstacles: state.obstacles,
        activeWorkpieceId: 'P-01',
        target: effectiveTarget,
        sequence: threeSequence,
      }),
    ).toEqual([])
    const placeTcp = forwardKinematics(robot, threeSequence.steps[6].endJoint).tcp
    for (let axis = 0; axis < 3; axis += 1) {
      expect(placeTcp.position[axis]).toBeCloseTo(
        target.position[axis] - WORKCELL.robotBase[axis],
        3,
      )
    }
  }, 30000)
})
