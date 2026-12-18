import { Quaternion, Vector3 } from 'three'
import { describe, expect, it } from 'vitest'
import { WORKCELL } from '../src/domain/cell'
import { degToRad, type Vec3 } from '../src/domain/math'
import type { Pose } from '../src/domain/math'
import { AXIS_6R, HOME_JOINTS_DEG, isWithinLimits } from '../src/domain/robot'
import { forwardKinematics } from '../src/simulation/kinematics'
import { buildDefaultSequence, sampleSequence } from '../src/simulation/sequence'

const sequence = buildDefaultSequence(AXIS_6R, WORKCELL)

function positionDistance(a: readonly number[], b: readonly number[]): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])
}

function expectJointsClose(actual: readonly number[] | undefined, expected: readonly number[], tolerance = 1e-12): void {
  expect(actual).toBeDefined()
  expect(actual).toHaveLength(expected.length)
  expected.forEach((value, index) => expect(actual![index]).toBeCloseTo(value, tolerance === 1e-12 ? 11 : 8))
}

function segmentIntersectsBox(start: readonly number[], end: readonly number[], min: readonly number[], max: readonly number[]): boolean {
  let t0 = 0
  let t1 = 1
  for (let axis = 0; axis < 3; axis += 1) {
    const delta = end[axis] - start[axis]
    if (Math.abs(delta) < 1e-12) {
      if (start[axis] < min[axis] || start[axis] > max[axis]) return false
      continue
    }
    let near = (min[axis] - start[axis]) / delta
    let far = (max[axis] - start[axis]) / delta
    if (near > far) [near, far] = [far, near]
    t0 = Math.max(t0, near)
    t1 = Math.min(t1, far)
    if (t0 > t1) return false
  }
  return true
}

function worldPoint(position: readonly number[]): Vec3 {
  return [position[0] + WORKCELL.robotBase[0], position[1] + WORKCELL.robotBase[1], position[2] + WORKCELL.robotBase[2]]
}

describe('抓取—放置预置运动序列', () => {
  it('编译为 10 条指令、50 Hz 离散样本并覆盖 MoveJ / MoveL / Gripper', () => {
    expect(sequence.steps).toHaveLength(10)
    expect(sequence.samples).toHaveLength(519)
    expect(sequence.duration).toBeCloseTo(10.1, 10)
    expect(sequence.sampleInterval).toBe(0.02)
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
      expect(Number.isFinite(sample.time)).toBe(true)
      expect(sample.time).toBeGreaterThanOrEqual(-1e-9)
      expect(sample.time).toBeLessThanOrEqual(sequence.duration + 1e-9)
      const quatLength = Math.hypot(...sample.tcp.quaternion)
      expect(Math.abs(quatLength - 1)).toBeLessThan(1e-7)
    }
    for (let index = 1; index < sequence.samples.length; index += 1) {
      expect(sequence.samples[index].time + 1e-9).toBeGreaterThanOrEqual(sequence.samples[index - 1].time)
    }
    expect(sequence.samples[0].time).toBe(0)
    expect(sequence.samples.at(-1)?.time).toBeCloseTo(sequence.duration, 10)
  })

  it('起点与终点均为同一安全位，且逐步边界连续', () => {
    const home = HOME_JOINTS_DEG.map(degToRad)
    expect(sequence.homeJoints).toEqual(home)
    expect(sequence.samples[0].joints).toEqual(home)
    expectJointsClose(sequence.samples.at(-1)?.joints, home)
    for (let index = 1; index < sequence.steps.length; index += 1) {
      const previous = sequence.steps[index - 1]
      const current = sequence.steps[index]
      expect(current.startJoint).toEqual(previous.endJoint)
      expect(current.startTime).toBeCloseTo(previous.endTime, 10)
      const boundary = sampleSequence(sequence, current.startTime, AXIS_6R)
      expect(boundary.joints).toEqual(current.startJoint)
      expect(boundary.stepIndex).toBe(index)
    }
  })

  it('MoveL 每个离散样本保持在直线/姿态球面插值目标容差内', () => {
    for (const step of sequence.steps.filter((item) => item.spec.kind === 'MoveL')) {
      const target = step.spec.targetPose as Pose
      const start = forwardKinematics(AXIS_6R, step.startJoint).tcp
      const startQuat = new Quaternion(...start.quaternion)
      const targetQuat = new Quaternion(...target.quaternion)
      const stepSamples = sequence.samples.filter((sample) => sample.stepIndex === step.index)
      expect(stepSamples.length).toBeGreaterThan(1)
      let worstPosition = 0
      let worstOrientation = 0
      for (const sample of stepSamples) {
        const expectedPosition = new Vector3(...start.position).lerp(new Vector3(...target.position), sample.progress)
        worstPosition = Math.max(worstPosition, new Vector3(...sample.tcp.position).distanceTo(expectedPosition))
        const expectedQuaternion = startQuat.clone().slerp(targetQuat, sample.progress)
        const angle = 2 * Math.acos(Math.min(1, Math.abs(expectedQuaternion.dot(new Quaternion(...sample.tcp.quaternion)))))
        worstOrientation = Math.max(worstOrientation, angle)
      }
      expect(worstPosition, step.spec.label).toBeLessThanOrEqual(5.2e-4)
      expect(worstOrientation, step.spec.label).toBeLessThanOrEqual(2.1e-3)
      expect(positionDistance(stepSamples[0].tcp.position, start.position)).toBeLessThan(1e-9)
      expect(positionDistance(stepSamples.at(-1)!.tcp.position, target.position)).toBeLessThanOrEqual(5.2e-4)
    }
  })

  it('工件状态在夹爪闭合结束时夹持，在张开释放结束时放置', () => {
    const firstGripped = sequence.samples.find((sample) => sample.workpiece === 'gripped')
    const firstPlaced = sequence.samples.find((sample) => sample.workpiece === 'placed')
    // 边界时刻同时保留上一条指令末帧与新指令首帧；首个 gripped 样本是闭合指令末帧。
    expect(firstGripped?.stepIndex).toBe(2)
    expect(firstGripped?.time).toBeCloseTo(3.0, 10)
    expect(firstPlaced?.stepIndex).toBe(7)
    expect(firstPlaced?.time).toBeCloseTo(7.6, 10)
    expect(sequence.samples.at(-1)?.workpiece).toBe('placed')
    expect(sequence.samples[0].workpiece).toBe('bin')

    expect(sampleSequence(sequence, 2.55, AXIS_6R)).toMatchObject({ stepIndex: 2, progress: 0, workpiece: 'bin' })
    expect(sampleSequence(sequence, 2.99, AXIS_6R)).toMatchObject({ stepIndex: 2, workpiece: 'bin' })
    expect(sampleSequence(sequence, 3.0, AXIS_6R)).toMatchObject({ stepIndex: 3, progress: 0, workpiece: 'gripped' })
    expect(sampleSequence(sequence, 7.59, AXIS_6R).workpiece).toBe('gripped')
    expect(sampleSequence(sequence, 7.6, AXIS_6R)).toMatchObject({ stepIndex: 8, progress: 0, workpiece: 'placed' })
    expect(sampleSequence(sequence, 5.25, AXIS_6R)).toMatchObject({ stepIndex: 5, workpiece: 'gripped', aperture: 0 })
  })

  it('按模拟时间采样确定、限制在区间内，并与预计算关节样本一致', () => {
    const left = sampleSequence(sequence, 4.37, AXIS_6R)
    const right = sampleSequence(sequence, 4.37, AXIS_6R)
    expect(right).toEqual(left)
    expect(left.joints).toHaveLength(6)
    expect(sampleSequence(sequence, -5, AXIS_6R).time).toBe(0)
    expect(sampleSequence(sequence, 99, AXIS_6R).time).toBe(sequence.duration)
    expect(sampleSequence(sequence, 99, AXIS_6R).workpiece).toBe('placed')

    const exact = sequence.samples.find((sample) => sample.stepIndex === 5 && sample.progress > 0.45 && sample.progress < 0.55)
    expect(exact).toBeDefined()
    const sampled = sampleSequence(sequence, exact!.time, AXIS_6R)
    expect(sampled.joints).toEqual(exact?.joints)
    expect(sampled.tcp).toEqual(exact?.tcp)
  })

  it('相同输入重复编译得到同一轨迹', () => {
    const again = buildDefaultSequence(AXIS_6R, WORKCELL)
    expect(again.duration).toBe(sequence.duration)
    expect(again.steps.map((step) => step.endJoint)).toEqual(sequence.steps.map((step) => step.endJoint))
    expect(again.samples.map((sample) => sample.joints)).toEqual(sequence.samples.map((sample) => sample.joints))
    expect(again.samples.map((sample) => sample.workpiece)).toEqual(sequence.samples.map((sample) => sample.workpiece))
  })

  it('骨架连杆—障碍物 AABB 分离检查与台面净空（离散采样的几何筛选）', () => {
    const obstacle = WORKCELL.obstacle
    const minimum = obstacle.position.map((value, index) => value - obstacle.size[index] / 2)
    const maximum = obstacle.position.map((value, index) => value + obstacle.size[index] / 2)
    let intersections = 0
    let lowestArmPoint = Number.POSITIVE_INFINITY
    for (const sample of sequence.samples) {
      const fk = forwardKinematics(AXIS_6R, sample.joints)
      const path = [...fk.joints.map((joint) => worldPoint(joint.position)), worldPoint(fk.tcp.position)]
      for (let link = 0; link < path.length - 1; link += 1) {
        if (segmentIntersectsBox(path[link], path[link + 1], minimum, maximum)) intersections += 1
      }
      // 除基座外的连杆中心点（J3 起）与 TCP 均需高于台面。
      for (const point of path.slice(2)) lowestArmPoint = Math.min(lowestArmPoint, point[1])
    }
    expect(intersections).toBe(0)
    expect(lowestArmPoint).toBeGreaterThan(WORKCELL.tableTopY + 0.03)
  })

  it('目标超出可达范围时编译直接失败并报告原因，不静默吞掉失败样本', () => {
    const farCell = structuredClone(WORKCELL)
    farCell.target.position[0] = 1.7
    expect(() => buildDefaultSequence(AXIS_6R, farCell)).toThrow(/构建预设序列失败|MoveL 连续逆解中断/)
  })

  it('所有最终关节解仍处于限位内，且安全位的工具姿态数据可复算', () => {
    for (const step of sequence.steps) {
      expect(isWithinLimits(AXIS_6R, step.endJoint)).toBe(true)
      const tcp = forwardKinematics(AXIS_6R, step.endJoint).tcp
      expect(tcp.position.every((value) => Number.isFinite(value))).toBe(true)
    }
    const finalTcp = forwardKinematics(AXIS_6R, sequence.homeJoints).tcp
    // 安全位设计为近垂直向下（工具 +X 轴与 -Y 的夹角小于 15°）。
    const toolAxis = new Vector3(1, 0, 0).applyQuaternion(new Quaternion(...finalTcp.quaternion))
    const downwardCosine = -toolAxis.y
    expect(Math.acos(Math.min(1, Math.max(-1, downwardCosine))) * (180 / Math.PI)).toBeLessThan(15)
    expect(sequence.homeJoints[1]).toBeCloseTo(degToRad(-16), 12)
  })
})
