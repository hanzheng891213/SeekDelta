/**
 * V0.1-5 轨迹、连续逆解与工作空间采样验收测试（新增研究模块的固定断言）。
 *
 * 固定样例（不只依赖随机偶然）：
 * - 关节空间 MoveJ：6R，pickApproach → pick 两个合法构型（由默认 IK 对产品取件位姿求解后四舍五入到 0.001°），
 *   时长 1 s，采样间隔 0.02 / 0.01 / 0.05 s，profile = smoothstep / linear。
 * - 成功 MoveL：上述两构型的 FK 位姿，0.6 s / 0.01 s（61 帧，近垂直线段约 0.15 m）。
 * - 失败 MoveL：从同一可达起点沿基座系直线朝 +X/+Y/+Z 远处移动 0.85 / 0.05 / 0.15 m；在 frame 21 首次 IK 未收敛。
 * - 工作空间：AXIS_6R，seed = 0x5eed6a1b，默认 8192 点；另用 1024 点做不同 seed / 前缀检查。
 *
 * 只验证运动学研究函数本身：不包含碰撞、任务可达性、执行许可，也不代表产品 planner 已切换。
 */
import { Quaternion } from 'three'
import { describe, expect, it } from 'vitest'
import { WORKCELL } from '../src/domain/cell'
import { degToRad, type Pose, type Quat, type Vec3 } from '../src/domain/math'
import { AXIS_6R, HOME_JOINTS_DEG, isWithinLimits } from '../src/domain/robot'
import { evaluatePoseError, forwardKinematics, orientationErrorVector } from '../src/simulation/kinematics'
import {
  LINEAR_IK_SETTINGS,
  interpolatePose,
  jointSampleAtTime,
  sampleJointTrajectory,
  sampleLinearCartesianPath,
  smoothStep,
} from '../src/simulation/trajectoryStudy'
import {
  WORKSPACE_BOUND_TOLERANCE,
  WORKSPACE_DISTRIBUTION,
  WORKSPACE_SAMPLE_COUNT,
  WORKSPACE_SEED,
  mulberry32,
  sampleWorkspace,
} from '../src/simulation/workspaceStudy'

/** 与 planner.ts 中 MoveL 使用的 minY 相同：台面顶 - 基座高度 - 5 mm（基座系 Y，m）。 */
const MIN_Y = WORKCELL.tableTopY - WORKCELL.robotBase[1] - 0.005

/** 由默认 IK 对 getTaskPoints(WORKCELL).pickApproach / pick（工具朝下）求解后取 0.001° 的固定构型。 */
const START_DEG = [40.03, -55.601, 81.899, 0, -116.301, 0] as const
const END_DEG = [40.03, -62.38, 72.625, 0, -100.235, 0] as const
const START = START_DEG.map(degToRad)
const END = END_DEG.map(degToRad)
const START_POSE = forwardKinematics(AXIS_6R, START).tcp
const END_POSE = forwardKinematics(AXIS_6R, END).tcp

const SUCCESS = { duration: 0.6, sampleInterval: 0.01 } as const
const FAILURE = { duration: 0.6, sampleInterval: 0.01 } as const
/** 失败样例的直线终点：起点位姿位置 + [0.85, 0.05, 0.15] m，姿态不变。 */
const FAILURE_END_DELTA: Vec3 = [0.85, 0.05, 0.15]
const FAILURE_END_POSE: Pose = {
  position: [
    START_POSE.position[0] + FAILURE_END_DELTA[0],
    START_POSE.position[1] + FAILURE_END_DELTA[1],
    START_POSE.position[2] + FAILURE_END_DELTA[2],
  ],
  quaternion: [...START_POSE.quaternion] as Quat,
}

const ACCEPTANCE_POSITION_M = 1e-3
const ACCEPTANCE_ORIENTATION_RAD = degToRad(1)

/** 独立参考插值：位置线性 + three Quaternion.slerp（与产品 lerpPose 同式，但不调用研究模块）。 */
function referencePoseAt(start: Pose, end: Pose, progress: number): Pose {
  const u = Math.min(1, Math.max(0, progress))
  const qa = new Quaternion(start.quaternion[0], start.quaternion[1], start.quaternion[2], start.quaternion[3]).normalize()
  const qb = new Quaternion(end.quaternion[0], end.quaternion[1], end.quaternion[2], end.quaternion[3]).normalize()
  const q = qa.clone().slerp(qb, u)
  return {
    position: [
      start.position[0] + (end.position[0] - start.position[0]) * u,
      start.position[1] + (end.position[1] - start.position[1]) * u,
      start.position[2] + (end.position[2] - start.position[2]) * u,
    ],
    quaternion: [q.x, q.y, q.z, q.w] as Quat,
  }
}

function rotationResidualRad(a: readonly number[], b: readonly number[]): number {
  const vec = orientationErrorVector(a as Quat, b as Quat)
  return Math.hypot(vec[0], vec[1], vec[2])
}

/** 断言位姿在给定容差内；同时检查四元数为单位长度。 */
function expectPoseClose(actual: Pose, expected: Pose, positionTolerance = 1e-12, orientationTolerance = 1e-12): void {
  expect(actual.position).toHaveLength(3)
  expect(actual.quaternion).toHaveLength(4)
  for (let axis = 0; axis < 3; axis += 1) {
    expect(Math.abs(actual.position[axis] - expected.position[axis])).toBeLessThanOrEqual(positionTolerance)
  }
  expect(Math.abs(Math.hypot(...actual.quaternion) - 1)).toBeLessThanOrEqual(1e-12)
  expect(rotationResidualRad(actual.quaternion, expected.quaternion)).toBeLessThanOrEqual(orientationTolerance)
}

/* -------------------------------------------------------------------------- */
/* 关节空间 MoveJ 采样                                                         */
/* -------------------------------------------------------------------------- */

describe('V0.1-5 关节空间 MoveJ 采样', () => {
  const duration = 1
  const intervals = [0.02, 0.01, 0.05] as const

  it('固定时间步：样本数可预见、起止精确、时间/进度严格单调、中间点为凸组合且在限位内', () => {
    for (const interval of intervals) {
      const frames = Math.round(duration / interval)
      const result = sampleJointTrajectory(START, END, { robot: AXIS_6R, duration, sampleInterval: interval })

      expect(result.profile).toBe('smoothstep')
      expect(result.robotId).toBe(AXIS_6R.id)
      expect(result.duration).toBe(duration)
      expect(result.sampleInterval).toBe(interval)
      expect(result.frames).toBe(frames)
      expect(result.sampleCount).toBe(frames + 1)
      expect(result.samples).toHaveLength(frames + 1)

      const first = result.samples[0]
      const last = result.samples[frames]
      expect(first.index).toBe(0)
      expect(first.time).toBe(0)
      expect(first.progress).toBe(0)
      expect(first.pathProgress).toBe(0)
      expect(first.joints).toEqual(START)
      expect(last.index).toBe(frames)
      expect(last.time).toBe(duration)
      expect(last.progress).toBe(1)
      expect(last.pathProgress).toBe(1)
      expect(last.joints).toEqual(END)

      for (let k = 0; k <= frames; k += 1) {
        const sample = result.samples[k]
        expect(sample.index).toBe(k)
        expect(sample.time).toBeCloseTo(k * interval, 12)
        expect(sample.progress).toBeCloseTo(k / frames, 12)
        expect(sample.joints).toHaveLength(START.length)
        expect(sample.joints.every((value) => Number.isFinite(value))).toBe(true)
        expect(isWithinLimits(AXIS_6R, sample.joints)).toBe(true)
        // smoothstep 路径进度 = 3u² - 2u³（端点直接取 0/1）。
        const expectedPath = k === 0 ? 0 : k === frames ? 1 : smoothStep(k / frames)
        expect(sample.pathProgress).toBeCloseTo(expectedPath, 14)
        // 凸组合：每一轴都落在起止关节角之间。
        for (let axis = 0; axis < START.length; axis += 1) {
          const low = Math.min(START[axis], END[axis])
          const high = Math.max(START[axis], END[axis])
          expect(sample.joints[axis]).toBeGreaterThanOrEqual(low - 1e-15)
          expect(sample.joints[axis]).toBeLessThanOrEqual(high + 1e-15)
        }
        if (k > 0) {
          expect(sample.time).toBeGreaterThan(result.samples[k - 1].time)
          expect(sample.progress).toBeGreaterThan(result.samples[k - 1].progress)
          expect(sample.pathProgress).toBeGreaterThan(result.samples[k - 1].pathProgress)
        }
      }

      // 默认 smoothstep 的 1/4 时刻：s = 0.15625，而不是 linear 的 0.25。
      if (frames % 4 === 0) {
        expect(smoothStep(0.25)).toBe(0.15625)
        const quarter = result.samples[frames / 4]
        for (let axis = 0; axis < START.length; axis += 1) {
          expect(quarter.joints[axis]).toBeCloseTo(START[axis] + (END[axis] - START[axis]) * 0.15625, 14)
        }
      }
    }
  })

  it('linear 与 smoothstep 两种映射都可用；默认值等于显式 smoothstep；细采样在粗采样时刻与粗采样一致', () => {
    const defaultProfile = sampleJointTrajectory(START, END, { robot: AXIS_6R, duration, sampleInterval: 0.01 })
    const explicitSmooth = sampleJointTrajectory(START, END, {
      robot: AXIS_6R,
      duration,
      sampleInterval: 0.01,
      profile: 'smoothstep',
    })
    expect(explicitSmooth).toEqual(defaultProfile)

    for (const profile of ['smoothstep', 'linear'] as const) {
      const fine = sampleJointTrajectory(START, END, { robot: AXIS_6R, duration, sampleInterval: 0.01, profile })
      expect(fine.samples).toHaveLength(101)
      for (const interval of [0.02, 0.05] as const) {
        const coarse = sampleJointTrajectory(START, END, { robot: AXIS_6R, duration, sampleInterval: interval, profile })
        let compared = 0
        let maxJointDelta = 0
        let maxProgressDelta = 0
        for (const coarseSample of coarse.samples) {
          const fineSample = jointSampleAtTime(fine, coarseSample.time)
          expect(fineSample, `${profile} ${interval}s @ ${coarseSample.time}s`).not.toBeNull()
          if (!fineSample) continue
          compared += 1
          maxProgressDelta = Math.max(maxProgressDelta, Math.abs(fineSample.progress - coarseSample.progress))
          for (let axis = 0; axis < START.length; axis += 1) {
            maxJointDelta = Math.max(maxJointDelta, Math.abs(fineSample.joints[axis] - coarseSample.joints[axis]))
          }
        }
        expect(compared).toBe(coarse.samples.length)
        expect(maxProgressDelta).toBeLessThanOrEqual(1e-12)
        expect(maxJointDelta).toBeLessThanOrEqual(1e-12)
      }
    }

    // linear 在 u=0.25 时仍是 0.25；smoothstep 为 0.15625，两者必须不同（不是同一个轨迹函数）。
    const linear = sampleJointTrajectory(START, END, { robot: AXIS_6R, duration, sampleInterval: 0.01, profile: 'linear' })
    const smooth = sampleJointTrajectory(START, END, { robot: AXIS_6R, duration, sampleInterval: 0.01, profile: 'smoothstep' })
    expect(linear.samples[25].pathProgress).toBeCloseTo(0.25, 14)
    expect(smooth.samples[25].pathProgress).toBeCloseTo(0.15625, 14)
    expect(linear.samples[25].joints).not.toEqual(smooth.samples[25].joints)
    expect(linear.samples[25].joints[0]).toBeCloseTo(START[0] + (END[0] - START[0]) * 0.25, 14)

    // 同一输入重复调用逐字段一致；结果可 JSON 往返（无不可序列化字段）。
    const repeat = sampleJointTrajectory(START, END, { robot: AXIS_6R, duration, sampleInterval: 0.01 })
    expect(repeat).toEqual(defaultProfile)
    expect(JSON.parse(JSON.stringify(defaultProfile))).toEqual(defaultProfile)

    // 未落在采样网格上的时刻返回 null，不插值造值。
    expect(jointSampleAtTime(defaultProfile, 0.005)).toBeNull()
  })

  it('参数校验：长度/有限性/限位/时间网格/未知 profile', () => {
    const shortStart = START.slice(0, 5)
    expect(() => sampleJointTrajectory(shortStart, END, { robot: AXIS_6R, duration, sampleInterval: 0.01 })).toThrow(
      /关节角数量/,
    )
    const nonFinite = [...START]
    nonFinite[1] = Number.NaN
    expect(() => sampleJointTrajectory(nonFinite, END, { robot: AXIS_6R, duration, sampleInterval: 0.01 })).toThrow(/非有限/)
    const outOfLimits = [...START]
    outOfLimits[2] = AXIS_6R.joints[2].max + 0.01
    expect(() => sampleJointTrajectory(outOfLimits, END, { robot: AXIS_6R, duration, sampleInterval: 0.01 })).toThrow(
      /超出关节限位/,
    )
    expect(() => sampleJointTrajectory(START, END, { robot: AXIS_6R, duration, sampleInterval: 0.03 })).toThrow(/整数倍/)
    expect(() =>
      sampleJointTrajectory(START, END, { robot: AXIS_6R, duration, sampleInterval: 0.01, profile: 'cubic' as 'linear' }),
    ).toThrow(/未知的关节采样 profile/)
  })
})

/* -------------------------------------------------------------------------- */
/* 末端直线连续逆解：成功样例                                                  */
/* -------------------------------------------------------------------------- */

describe('V0.1-5 末端直线连续逆解（6R 成功样例）', () => {
  it('0.6 s / 0.01 s = 61 帧全部 solved，最大误差优于 solver 阈值与 1 mm / 1° 验收限，起终点命中', () => {
    const options = {
      robot: AXIS_6R,
      startJoints: START,
      endPose: END_POSE,
      duration: SUCCESS.duration,
      sampleInterval: SUCCESS.sampleInterval,
      minY: MIN_Y,
    } as const
    const first = sampleLinearCartesianPath(options)
    const second = sampleLinearCartesianPath(options)

    expect(first.complete).toBe(true)
    expect(first.failure).toBeNull()
    expect(first.totalFrames).toBe(61)
    expect(first.samples).toHaveLength(61)
    expect(first.seedChain).toHaveLength(60)
    expect(first.config.robotId).toBe(AXIS_6R.id)
    expect(first.config.endpointMode).toBe('endPose')
    expect(first.config.duration).toBe(SUCCESS.duration)
    expect(first.config.sampleInterval).toBe(SUCCESS.sampleInterval)
    expect(first.config.minY).toBe(MIN_Y)
    expect(first.config.ik).toEqual(LINEAR_IK_SETTINGS)
    expect(first.config.ik.positionTolerance).toBe(5e-4)
    expect(first.config.ik.orientationTolerance).toBe(2e-3)
    expect(first.config.ik.maxIterations).toBe(120)
    expect(first.config.positionInterpolation).toBe('linear')
    expect(first.config.orientationInterpolation).toBe('slerp')
    expect(first.config.quaternionOrder).toBe('xyzw')
    expect(first.config.endPose.quaternion).toHaveLength(4)

    let maxPositionError = 0
    let maxOrientationError = 0
    let maxTargetPositionDeviation = 0
    let maxTargetRotationDeviation = 0
    for (let k = 0; k < 61; k += 1) {
      const sample = first.samples[k]
      const progress = k / 60
      expect(sample.frameIndex).toBe(k)
      expect(sample.time).toBeCloseTo(k * SUCCESS.sampleInterval, 12)
      expect(sample.progress).toBeCloseTo(progress, 12)
      expect(sample.joints).toHaveLength(6)
      expect(sample.joints.every((value) => Number.isFinite(value))).toBe(true)
      expect(isWithinLimits(AXIS_6R, sample.joints)).toBe(true)
      expect(sample.status).toBe('solved')
      expect(sample.reason).toBe(k === 0 ? 'start-joints' : 'converged')
      expect(sample.seedSource).toBe(k === 0 ? 'given-start-joints' : 'continuous-seed')
      expect(sample.fallbackUsed).toBe(false)
      expect(sample.seedsTried).toBe(k === 0 ? 0 : 1)
      expect(sample.seedIndex).toBe(0)

      // targetPose 与独立参考（线性位置 + three slerp）一致，且四元数为单位长度。
      const expectedTarget = referencePoseAt(START_POSE, END_POSE, progress)
      expectPoseClose(sample.targetPose, expectedTarget, 1e-12, 1e-12)
      maxTargetPositionDeviation = Math.max(
        maxTargetPositionDeviation,
        Math.hypot(
          sample.targetPose.position[0] - expectedTarget.position[0],
          sample.targetPose.position[1] - expectedTarget.position[1],
          sample.targetPose.position[2] - expectedTarget.position[2],
        ),
      )
      maxTargetRotationDeviation = Math.max(
        maxTargetRotationDeviation,
        rotationResidualRad(sample.targetPose.quaternion, expectedTarget.quaternion),
      )
      // 目标位置严格落在起止点连成的直线上（点到直线距离为 0）。
      const direction: Vec3 = [
        END_POSE.position[0] - START_POSE.position[0],
        END_POSE.position[1] - START_POSE.position[1],
        END_POSE.position[2] - START_POSE.position[2],
      ]
      const rel: Vec3 = [
        sample.targetPose.position[0] - START_POSE.position[0],
        sample.targetPose.position[1] - START_POSE.position[1],
        sample.targetPose.position[2] - START_POSE.position[2],
      ]
      const directionLength = Math.hypot(...direction)
      const along = (rel[0] * direction[0] + rel[1] * direction[1] + rel[2] * direction[2]) / directionLength
      const perpendicular = Math.hypot(
        rel[0] - (along * direction[0]) / directionLength,
        rel[1] - (along * direction[1]) / directionLength,
        rel[2] - (along * direction[2]) / directionLength,
      )
      expect(perpendicular).toBeLessThanOrEqual(1e-12)

      // 样本残差由 FK 回代重算：与字段一致，且满足 solver 内部阈值与验收阈值。
      const residual = evaluatePoseError(AXIS_6R, sample.joints, sample.targetPose)
      expect(sample.positionError).toBeCloseTo(residual.positionError, 14)
      expect(sample.orientationError).toBeCloseTo(residual.orientationError, 14)
      expect(sample.positionError).toBeLessThanOrEqual(LINEAR_IK_SETTINGS.positionTolerance + 1e-15)
      expect(sample.orientationError).toBeLessThanOrEqual(LINEAR_IK_SETTINGS.orientationTolerance + 1e-15)
      expect(sample.positionError).toBeLessThanOrEqual(ACCEPTANCE_POSITION_M)
      expect(sample.orientationError).toBeLessThanOrEqual(ACCEPTANCE_ORIENTATION_RAD)
      maxPositionError = Math.max(maxPositionError, sample.positionError)
      maxOrientationError = Math.max(maxOrientationError, sample.orientationError)
    }

    // 固定基线实测：最大位置误差约 1.79e-5 m（0.0179 mm），最大姿态误差约 1.46e-5 rad（0.00084°）。
    // 这里锁定量级：相对 solver 0.5 mm / 2 mrad 阈值仍有明显余量；验收限 1 mm / 1° 更宽。
    expect(maxPositionError).toBeLessThan(1e-4)
    expect(maxOrientationError).toBeLessThan(1e-4)
    expect(LINEAR_IK_SETTINGS.positionTolerance - maxPositionError).toBeGreaterThan(4e-4)
    expect(LINEAR_IK_SETTINGS.orientationTolerance - maxOrientationError).toBeGreaterThan(1.9e-3)
    expect(maxTargetPositionDeviation).toBeLessThanOrEqual(1e-12)
    expect(maxTargetRotationDeviation).toBeLessThanOrEqual(1e-12)

    // 起终点命中：起点精确等于给定构型与 FK 位姿；终点（IK 求解）在 solver 阈值内命中 END_POSE。
    expect(first.samples[0].joints).toEqual(START)
    expect(first.samples[0].targetPose).toEqual(START_POSE)
    expect(first.samples[0].positionError).toBe(0)
    expect(first.samples[0].orientationError).toBe(0)
    const lastSample = first.samples[60]
    expect(lastSample.time).toBe(SUCCESS.duration)
    expect(lastSample.progress).toBe(1)
    expectPoseClose(lastSample.targetPose, END_POSE, 1e-12, 1e-12)
    const endResidual = evaluatePoseError(AXIS_6R, lastSample.joints, END_POSE)
    expect(endResidual.positionError).toBeLessThanOrEqual(ACCEPTANCE_POSITION_M)
    expect(endResidual.orientationError).toBeLessThanOrEqual(ACCEPTANCE_ORIENTATION_RAD)
    expect(endResidual.positionError).toBeLessThanOrEqual(LINEAR_IK_SETTINGS.positionTolerance)
    expect(endResidual.orientationError).toBeLessThanOrEqual(LINEAR_IK_SETTINGS.orientationTolerance)
    expect(lastSample.positionError).toBeCloseTo(endResidual.positionError, 14)
    // 终点关节角与给定 END 构型很接近（同一姿态附近，非强制相等）。
    const endJointDelta = Math.max(...lastSample.joints.map((value, index) => Math.abs(value - END[index])))
    expect(endJointDelta).toBeLessThan(1e-3)

    // 初始种子链：第 k 帧的首种子 = 第 k-1 帧成功解（第 1 帧 = startJoints），全部连续种子一次成功。
    for (let k = 1; k <= 60; k += 1) {
      const record = first.seedChain[k - 1]
      expect(record.frameIndex).toBe(k)
      expect(record.initialSeedSource).toBe(k === 1 ? 'start-joints' : 'previous-frame-solution')
      expect(record.initialSeed).toEqual(first.samples[k - 1].joints)
      expect(record.initialAttempt.status).toBe('solved')
      expect(record.initialAttempt.reason).toBe('converged')
      expect(record.initialAttempt.usedSeedIndex).toBe(0)
      expect(record.initialAttempt.seedsTried).toBe(1)
      expect(record.initialAttempt.failurePhase).toBeNull()
      // 并行增量的可选诊断（未就绪时模块返回 null）：若存在则应与采用解一致。
      if (record.initialAttempt.lastJoints !== null) {
        expect(record.initialAttempt.lastJoints).toEqual(first.samples[k].joints)
      }
      if (record.initialAttempt.attempts !== null) {
        expect(record.initialAttempt.attempts).toHaveLength(1)
        expect(record.initialAttempt.attempts[0].solved).toBe(true)
        expect(record.initialAttempt.attempts[0].seedIndex).toBe(0)
      }
      expect(record.fallbackAttempt).toBeNull()
      expect(record.outcome).toBe('solved')
      expect(record.adoptedSeedSource).toBe('continuous-seed')
      expect(record.adoptedSeedIndex).toBe(0)
      expect(record.adoptedJoints).toEqual(first.samples[k].joints)
      expect(record.targetPose).toEqual(first.samples[k].targetPose)
    }

    // 重复运行逐字段一致；可 JSON 往返（普通可序列化对象、无 NaN/Infinity）。
    expect(second).toEqual(first)
    expect(JSON.stringify(second)).toBe(JSON.stringify(first))
    expect(JSON.parse(JSON.stringify(first))).toEqual(first)
  })

  it('endJoints 模式：起止精确取给定构型，中间帧仍走连续 IK（同产品 planner 的端点策略）', () => {
    const result = sampleLinearCartesianPath({
      robot: AXIS_6R,
      startJoints: START,
      endJoints: END,
      duration: 0.2,
      sampleInterval: 0.01,
      minY: MIN_Y,
    })
    expect(result.complete).toBe(true)
    expect(result.failure).toBeNull()
    expect(result.totalFrames).toBe(21)
    expect(result.samples).toHaveLength(21)
    expect(result.seedChain).toHaveLength(19)
    expect(result.config.endpointMode).toBe('endJoints')
    expect(result.config.endJoints).toEqual(END)
    expect(result.samples[0].joints).toEqual(START)
    expect(result.samples[0].reason).toBe('start-joints')
    const last = result.samples[20]
    expect(last.joints).toEqual(END)
    expect(last.reason).toBe('end-joints')
    expect(last.seedSource).toBe('given-end-joints')
    expect(last.iterations).toBe(0)
    expect(last.seedsTried).toBe(0)
    expect(last.positionError).toBeLessThanOrEqual(1e-12)
    expect(last.orientationError).toBeLessThanOrEqual(1e-12)
    expectPoseClose(last.targetPose, END_POSE, 1e-12, 1e-12)
    for (let k = 1; k < 20; k += 1) {
      expect(result.samples[k].reason).toBe('converged')
      expect(result.samples[k].seedSource).toBe('continuous-seed')
      expect(result.samples[k].fallbackUsed).toBe(false)
      expect(result.seedChain[k - 1].initialSeed).toEqual(result.samples[k - 1].joints)
    }
    expect(result.seedChain[0].initialSeedSource).toBe('start-joints')
    expect(result.seedChain[18].initialSeed).toEqual(result.samples[18].joints)
    expect(JSON.parse(JSON.stringify(result))).toEqual(result)
  })

  it('参数与插值校验：endPose/endJoints 二选一、时间网格、四元数、起点 minY；端点插值精确', () => {
    expect(() =>
      sampleLinearCartesianPath({
        robot: AXIS_6R,
        startJoints: START,
        endPose: END_POSE,
        endJoints: END,
        duration: 0.6,
        sampleInterval: 0.01,
        minY: MIN_Y,
      }),
    ).toThrow(/只能提供/)
    expect(() =>
      sampleLinearCartesianPath({ robot: AXIS_6R, startJoints: START, duration: 0.6, sampleInterval: 0.01, minY: MIN_Y }),
    ).toThrow(/只能提供/)
    expect(() =>
      sampleLinearCartesianPath({
        robot: AXIS_6R,
        startJoints: START,
        endPose: END_POSE,
        duration: 0.6,
        sampleInterval: 0.07,
        minY: MIN_Y,
      }),
    ).toThrow(/整数倍/)
    expect(() =>
      sampleLinearCartesianPath({
        robot: AXIS_6R,
        startJoints: START,
        endPose: { position: [...END_POSE.position] as Vec3, quaternion: [0, 0, 0, 0] },
        duration: 0.6,
        sampleInterval: 0.01,
        minY: MIN_Y,
      }),
    ).toThrow(/四元数/)
    expect(() =>
      sampleLinearCartesianPath({
        robot: AXIS_6R,
        startJoints: START,
        endPose: END_POSE,
        duration: 0.6,
        sampleInterval: 0.01,
        minY: START_POSE.position[1] + 0.01,
      }),
    ).toThrow(/低于 minY/)

    // 插值函数端点精确，中点与独立 slerp 参考一致。
    expect(interpolatePose(START_POSE, END_POSE, 0)).toEqual(START_POSE)
    expect(interpolatePose(START_POSE, END_POSE, 1)).toEqual(END_POSE)
    expectPoseClose(interpolatePose(START_POSE, END_POSE, 0.37), referencePoseAt(START_POSE, END_POSE, 0.37), 1e-12, 1e-12)
  })
})

/* -------------------------------------------------------------------------- */
/* 末端直线连续逆解：中途失败样例                                              */
/* -------------------------------------------------------------------------- */

describe('V0.1-5 末端直线连续逆解（6R 中途失败样例）', () => {
  const options = {
    robot: AXIS_6R,
    startJoints: START,
    endPose: FAILURE_END_POSE,
    duration: FAILURE.duration,
    sampleInterval: FAILURE.sampleInterval,
    minY: MIN_Y,
  } as const

  it('在 frame 21（progress 0.35、time 0.21 s）首次 IK 未收敛；失败后不再采样、不补造关节角', () => {
    const first = sampleLinearCartesianPath(options)
    const second = sampleLinearCartesianPath(options)

    expect(first.complete).toBe(false)
    expect(first.totalFrames).toBe(61)
    expect(first.samples).toHaveLength(21)
    expect(first.samples.map((sample) => sample.frameIndex)).toEqual(Array.from({ length: 21 }, (_, index) => index))
    expect(first.samples.every((sample) => sample.status === 'solved')).toBe(true)
    expect(first.samples.every((sample) => sample.frameIndex < 21)).toBe(true)
    expect(first.samples.some((sample) => sample.frameIndex >= 21)).toBe(false)

    const failure = first.failure
    expect(failure).not.toBeNull()
    if (!failure) throw new Error('预期该直线样例在 frame 21 失败，但 result.failure 为 null')

    // 首次失败位置：frame 21（0 基），u = 21/60 = 0.35，t = 0.21 s。
    expect(failure.frameIndex).toBe(21)
    expect(failure.progress).toBeCloseTo(0.35, 12)
    expect(failure.time).toBeCloseTo(0.21, 12)
    expect(failure.stage).toBe('continuous-ik-frame')
    expect(failure.attemptedFramesAfterFailure).toBe(0)

    // 失败原因：DLS-IK 在连续种子 + 120 个默认种子上数值未收敛，不是几何不可达，也不写成“无解”。
    expect(failure.ikStatus).toBe('not-converged')
    expect(failure.reason).toBe('stagnated')
    expect(failure.ikStatus).not.toBe('unreachable')
    expect(failure.failureCategory).toBe('ik-not-converged')
    expect(failure.iterations).toBe(9)
    expect(failure.seedsTried).toBe(120)
    expect(failure.totalSeedsTried).toBe(121)
    expect(failure.positionError).toBeGreaterThan(LINEAR_IK_SETTINGS.positionTolerance)
    expect(failure.orientationError).toBeGreaterThan(LINEAR_IK_SETTINGS.orientationTolerance)
    expect(failure.positionError).toBeCloseTo(0.004152155512836592, 7)
    expect(failure.orientationError).toBeCloseTo(0.0056998673950767915, 7)

    // 失败帧目标位姿 = 起点位姿 + 0.35 × 直线位移；位置在直线上、姿态保持起点单位四元数。
    const expectedFailurePose = referencePoseAt(START_POSE, FAILURE_END_POSE, 0.35)
    expectPoseClose(failure.targetPose, expectedFailurePose, 1e-12, 1e-12)
    expect(failure.targetPose.position[0]).toBeCloseTo(START_POSE.position[0] + 0.35 * FAILURE_END_DELTA[0], 12)
    expect(failure.targetPose.position[1]).toBeCloseTo(START_POSE.position[1] + 0.35 * FAILURE_END_DELTA[1], 12)
    expect(failure.targetPose.position[2]).toBeCloseTo(START_POSE.position[2] + 0.35 * FAILURE_END_DELTA[2], 12)

    // 失败帧目标仍在几何预检范围内（不是 beyond-reach / below-mount-plane），因此属于迭代阶段数值未收敛。
    const zeroShoulder = forwardKinematics(AXIS_6R, Array<number>(6).fill(0)).joints[1].position
    const failureTargetShoulderDistance = Math.hypot(
      failure.targetPose.position[0] - zeroShoulder[0],
      failure.targetPose.position[1] - zeroShoulder[1],
      failure.targetPose.position[2] - zeroShoulder[2],
    )
    expect(failureTargetShoulderDistance).toBeLessThanOrEqual(
      AXIS_6R.reachRadius + LINEAR_IK_SETTINGS.positionTolerance,
    )
    expect(failure.targetPose.position[1]).toBeGreaterThanOrEqual(MIN_Y)

    // 失败帧之前的 21 帧（0..20）全部有效：残差由 FK 回代重算且满足 solver 阈值。
    for (const sample of first.samples) {
      const residual = evaluatePoseError(AXIS_6R, sample.joints, sample.targetPose)
      expect(sample.positionError).toBeCloseTo(residual.positionError, 14)
      expect(sample.orientationError).toBeCloseTo(residual.orientationError, 14)
      expect(sample.positionError).toBeLessThanOrEqual(LINEAR_IK_SETTINGS.positionTolerance + 1e-15)
      expect(sample.orientationError).toBeLessThanOrEqual(LINEAR_IK_SETTINGS.orientationTolerance + 1e-15)
      expect(isWithinLimits(AXIS_6R, sample.joints)).toBe(true)
    }

    // 失败帧本身不在 samples 中；最后一个有效帧 frame 20 的记录可用于定位中断位置。
    expect(first.samples).toHaveLength(failure.frameIndex)
    expect(first.totalFrames - first.samples.length).toBe(40)
    const lastSolved = failure.lastSolvedFrame
    expect(lastSolved).not.toBeNull()
    if (lastSolved) {
      expect(lastSolved.frameIndex).toBe(20)
      expect(lastSolved.progress).toBeCloseTo(20 / 60, 12)
      expect(lastSolved.time).toBeCloseTo(0.2, 12)
      expect(lastSolved.joints).toEqual(first.samples[20].joints)
      expect(lastSolved.targetPose).toEqual(first.samples[20].targetPose)
    }

    // 种子链：frame 21 首种子 = frame 20 的成功解；连续种子失败；回退到 120 个默认种子后仍失败。
    const lastRecord = first.seedChain[first.seedChain.length - 1]
    expect(first.seedChain).toHaveLength(21)
    expect(lastRecord).toEqual(failure.seedRecord)
    expect(lastRecord.frameIndex).toBe(21)
    expect(lastRecord.initialSeed).toEqual(first.samples[20].joints)
    expect(lastRecord.initialSeedSource).toBe('previous-frame-solution')
    expect(lastRecord.initialAttempt.status).toBe('not-converged')
    expect(lastRecord.initialAttempt.seedsTried).toBe(1)
    expect(lastRecord.initialAttempt.lastJoints).not.toEqual(lastRecord.initialSeed)
    expect(lastRecord.fallbackAttempt).not.toBeNull()
    const fallback = lastRecord.fallbackAttempt
    if (!fallback) throw new Error('预期 frame 21 触发 generateDefaultSeeds 回退')
    expect(fallback.seedCount).toBe(120)
    expect(fallback.seedsTried).toBe(120)
    expect(fallback.status).toBe('not-converged')
    expect(fallback.reason).toBe('stagnated')
    expect(fallback.usedSeedIndex).toBeGreaterThanOrEqual(0)
    expect(fallback.usedSeedIndex).toBeLessThan(120)
    expect(lastRecord.outcome).toBe('failed')
    expect(lastRecord.adoptedSeedSource).toBeNull()
    expect(lastRecord.adoptedSeedIndex).toBeNull()
    expect(lastRecord.adoptedJoints).toBeNull()

    // 并行增量的诊断字段若已就绪：失败阶段为 iteration，末态/奇异/逐种子尝试摘要应与失败一致。
    const hasDiagnostics =
      failure.failurePhase !== null ||
      failure.lastJoints !== null ||
      failure.lastJointsLimitMarginRad !== null ||
      failure.lastJointsSingularity !== null ||
      fallback.attempts !== null
    if (hasDiagnostics) {
      expect(failure.failurePhase).toBe('iteration')
      expect(lastRecord.initialAttempt.failurePhase).toBe('iteration')
      expect(failure.lastJoints).not.toBeNull()
      const lastJoints = failure.lastJoints
      if (lastJoints) {
        expect(lastJoints).toHaveLength(6)
        expect(lastJoints.every((value) => Number.isFinite(value))).toBe(true)
        expect(isWithinLimits(AXIS_6R, lastJoints)).toBe(true)
        // 末次残差应与诊断末态 lastJoints 的 FK 回代一致（不是伪造的拟合值）。
        const recomputed = evaluatePoseError(AXIS_6R, lastJoints, failure.targetPose)
        expect(recomputed.positionError).toBeCloseTo(failure.positionError, 9)
        expect(recomputed.orientationError).toBeCloseTo(failure.orientationError, 9)
      }
      expect(failure.lastJointsLimitMarginRad).not.toBeNull()
      const singularity = failure.lastJointsSingularity
      expect(singularity).not.toBeNull()
      if (singularity) {
        // 失败末态 J3 贴近 0，实测处于近奇异/秩亏附近；仅作诊断说明，不当作无解证明。
        expect(singularity.nearSingular).toBe(true)
        expect(singularity.singularValues.length).toBeGreaterThan(0)
      }
      expect(fallback.attempts).not.toBeNull()
      if (fallback.attempts) {
        expect(fallback.attempts).toHaveLength(120)
        expect(fallback.attempts.every((attempt) => !attempt.solved)).toBe(true)
        expect(fallback.attempts.map((attempt) => attempt.seedIndex)).toEqual(Array.from({ length: 120 }, (_, index) => index))
      }
    }

    // 重复运行逐字段一致；可 JSON 往返。
    expect(second).toEqual(first)
    expect(JSON.stringify(second)).toBe(JSON.stringify(first))
    expect(JSON.parse(JSON.stringify(first))).toEqual(first)
  })

  it('失败分类对照：向下的直线先触发 beyond-reach 几何预检（unreachable），与数值未收敛区分', () => {
    const home = HOME_JOINTS_DEG.map(degToRad)
    const homePose = forwardKinematics(AXIS_6R, home).tcp
    const result = sampleLinearCartesianPath({
      robot: AXIS_6R,
      startJoints: home,
      endPose: {
        position: [homePose.position[0], homePose.position[1] - 0.75, homePose.position[2]],
        quaternion: [...homePose.quaternion] as Quat,
      },
      duration: 0.6,
      sampleInterval: 0.01,
      minY: MIN_Y,
    })
    expect(result.complete).toBe(false)
    expect(result.totalFrames).toBe(61)
    expect(result.samples).toHaveLength(26)
    expect(result.samples.every((sample) => sample.frameIndex < 26)).toBe(true)
    const failure = result.failure
    expect(failure).not.toBeNull()
    if (!failure) throw new Error('预期向下的直线在 frame 26 触发 beyond-reach 预检失败')
    expect(failure.frameIndex).toBe(26)
    expect(failure.progress).toBeCloseTo(26 / 60, 12)
    expect(failure.ikStatus).toBe('unreachable')
    expect(failure.reason).toBe('beyond-reach')
    expect(failure.failureCategory).toBe('geometric-precheck-beyond-reach')
    expect(failure.iterations).toBe(0)
    expect(failure.seedsTried).toBe(0)
    expect(failure.totalSeedsTried).toBe(0)
    expect(failure.stage).toBe('continuous-ik-frame')
    expect(failure.attemptedFramesAfterFailure).toBe(0)
    expect(result.samples).toHaveLength(failure.frameIndex)

    // 该帧目标 TCP 到肩部的距离确实超出 6R 解析最大伸直长度 + solver 位置容差（这是几何预检的前提）。
    const shoulder = forwardKinematics(AXIS_6R, Array<number>(6).fill(0)).joints[1].position
    const distance = Math.hypot(
      failure.targetPose.position[0] - shoulder[0],
      failure.targetPose.position[1] - shoulder[1],
      failure.targetPose.position[2] - shoulder[2],
    )
    expect(distance).toBeGreaterThan(AXIS_6R.reachRadius + LINEAR_IK_SETTINGS.positionTolerance)

    // 若并行诊断字段已就绪：失败阶段为 precheck，lastJoints 为零种子参考末态（仅诊断，不是解）。
    if (failure.failurePhase !== null) {
      expect(failure.failurePhase).toBe('precheck')
      expect(failure.lastJoints).toEqual([0, 0, 0, 0, 0, 0])
    }
    expect(JSON.parse(JSON.stringify(result))).toEqual(result)
  })
})

/* -------------------------------------------------------------------------- */
/* 固定种子工作空间采样                                                        */
/* -------------------------------------------------------------------------- */

describe('V0.1-5 固定种子工作空间采样（AXIS-6R）', () => {
  it('默认 8192 点：同 seed 重复逐点一致、全在限位内、TCP 有限，肩距/基座距满足解析上界与统计自洽', () => {
    expect(WORKSPACE_SEED).toBe(0x5eed6a1b)
    expect(WORKSPACE_SAMPLE_COUNT).toBe(8192)
    expect(WORKSPACE_DISTRIBUTION).toBe('joint-space-uniform')

    const first = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_SEED })
    const second = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_SEED })
    expect(first.seed).toBe(WORKSPACE_SEED)
    expect(first.sampleCount).toBe(WORKSPACE_SAMPLE_COUNT)
    expect(first.sampleCount).toBe(8192)
    expect(first.robotId).toBe(AXIS_6R.id)
    expect(first.distribution).toBe('joint-space-uniform')
    expect(first.prng).toBe('mulberry32')
    expect(first.points).toHaveLength(8192)
    expect(first.summary).toBeTruthy()

    // 默认 options 与显式默认 seed 相同（sampleCount 默认 8192）。
    const defaults = sampleWorkspace(AXIS_6R)
    expect(defaults.seed).toBe(WORKSPACE_SEED)
    expect(defaults.sampleCount).toBe(WORKSPACE_SAMPLE_COUNT)
    expect(defaults.points[0]).toEqual(first.points[0])
    expect(defaults.summary.shoulderDistance.max).toBe(first.summary.shoulderDistance.max)

    const points = first.points
    const shoulder = first.summary.shoulder.position
    expect(shoulder[0]).toBeCloseTo(0, 12)
    expect(shoulder[1]).toBeCloseTo(0.34, 12)
    expect(shoulder[2]).toBeCloseTo(0, 12)

    let allJointsFinite = true
    let allWithinLimits = true
    let allTcpFinite = true
    let allShoulderWithinBound = true
    let allBaseWithinBound = true
    const jointMin = Array.from({ length: 6 }, () => Number.POSITIVE_INFINITY)
    const jointMax = Array.from({ length: 6 }, () => Number.NEGATIVE_INFINITY)
    let minX = Number.POSITIVE_INFINITY
    let maxX = Number.NEGATIVE_INFINITY
    let minY = Number.POSITIVE_INFINITY
    let maxY = Number.NEGATIVE_INFINITY
    let minZ = Number.POSITIVE_INFINITY
    let maxZ = Number.NEGATIVE_INFINITY
    let minShoulderDistance = Number.POSITIVE_INFINITY
    let maxShoulderDistance = Number.NEGATIVE_INFINITY
    let minBaseDistance = Number.POSITIVE_INFINITY
    let maxBaseDistance = Number.NEGATIVE_INFINITY
    let xMinIndex = -1
    let xMaxIndex = -1
    let yMinIndex = -1
    let yMaxIndex = -1
    let zMinIndex = -1
    let zMaxIndex = -1
    let shoulderMinIndex = -1
    let shoulderMaxIndex = -1
    let baseMinIndex = -1
    let baseMaxIndex = -1

    for (let index = 0; index < points.length; index += 1) {
      const point = points[index]
      allJointsFinite = allJointsFinite && point.joints.length === 6 && point.joints.every((value) => Number.isFinite(value))
      allWithinLimits = allWithinLimits && isWithinLimits(AXIS_6R, point.joints)
      allTcpFinite = allTcpFinite && point.tcp.length === 3 && point.tcp.every((value) => Number.isFinite(value))
      for (let axis = 0; axis < 6; axis += 1) {
        if (point.joints[axis] < jointMin[axis]) jointMin[axis] = point.joints[axis]
        if (point.joints[axis] > jointMax[axis]) jointMax[axis] = point.joints[axis]
      }
      const [x, y, z] = point.tcp
      if (x < minX) {
        minX = x
        xMinIndex = index
      }
      if (x > maxX) {
        maxX = x
        xMaxIndex = index
      }
      if (y < minY) {
        minY = y
        yMinIndex = index
      }
      if (y > maxY) {
        maxY = y
        yMaxIndex = index
      }
      if (z < minZ) {
        minZ = z
        zMinIndex = index
      }
      if (z > maxZ) {
        maxZ = z
        zMaxIndex = index
      }
      const shoulderDistance = Math.hypot(x - shoulder[0], y - shoulder[1], z - shoulder[2])
      const baseDistance = Math.hypot(x, y, z)
      if (shoulderDistance < minShoulderDistance) {
        minShoulderDistance = shoulderDistance
        shoulderMinIndex = index
      }
      if (shoulderDistance > maxShoulderDistance) {
        maxShoulderDistance = shoulderDistance
        shoulderMaxIndex = index
      }
      if (baseDistance < minBaseDistance) {
        minBaseDistance = baseDistance
        baseMinIndex = index
      }
      if (baseDistance > maxBaseDistance) {
        maxBaseDistance = baseDistance
        baseMaxIndex = index
      }
      allShoulderWithinBound = allShoulderWithinBound && shoulderDistance <= 1.08 + WORKSPACE_BOUND_TOLERANCE
      allBaseWithinBound = allBaseWithinBound && baseDistance <= 1.42 + WORKSPACE_BOUND_TOLERANCE
    }

    expect(allJointsFinite).toBe(true)
    expect(allWithinLimits).toBe(true)
    expect(allTcpFinite).toBe(true)
    expect(allShoulderWithinBound).toBe(true)
    expect(allBaseWithinBound).toBe(true)

    // 解析上界：肩→TCP ≤ 1.08 m（= AXIS_6R.reachRadius = Σ|offset_i, i≥2| + |toolOffset|），基座距 ≤ 0.34 + 1.08 = 1.42 m。
    expect(first.summary.shoulderDistance.upperBound).toBeCloseTo(1.08, 12)
    expect(first.summary.shoulderDistance.upperBound).toBeCloseTo(AXIS_6R.reachRadius, 12)
    expect(first.summary.shoulderDistance.max).toBeCloseTo(maxShoulderDistance, 12)
    expect(first.summary.shoulderDistance.min).toBeCloseTo(minShoulderDistance, 12)
    expect(first.summary.shoulderDistance.max).toBeLessThanOrEqual(1.08 + WORKSPACE_BOUND_TOLERANCE)
    expect(first.summary.shoulderDistance.withinUpperBound).toBe(true)
    expect(first.summary.shoulderDistance.maxExcess).toBe(0)
    expect(first.summary.shoulderDistance.headroom).toBeGreaterThan(0)
    expect(first.summary.shoulderDistance.headroom).toBeCloseTo(1.08 - maxShoulderDistance, 12)
    expect(first.summary.baseDistance.upperBound).toBeCloseTo(1.42, 12)
    expect(first.summary.baseDistance.max).toBeCloseTo(maxBaseDistance, 12)
    expect(first.summary.baseDistance.min).toBeCloseTo(minBaseDistance, 12)
    expect(first.summary.baseDistance.withinUpperBound).toBe(true)
    expect(first.summary.baseDistance.maxExcess).toBe(0)

    // x / y / z 范围与均值、关节观测范围与统计自洽。
    expect(first.summary.tcpBounds).toEqual({
      x: { min: minX, max: maxX },
      y: { min: minY, max: maxY },
      z: { min: minZ, max: maxZ },
    })
    first.summary.jointRanges.forEach((range, axis) => {
      expect(range.id).toBe(AXIS_6R.joints[axis].id)
      expect(range.min).toBe(AXIS_6R.joints[axis].min)
      expect(range.max).toBe(AXIS_6R.joints[axis].max)
      expect(range.observedMin).toBeCloseTo(jointMin[axis], 12)
      expect(range.observedMax).toBeCloseTo(jointMax[axis], 12)
      expect(range.observedMin).toBeGreaterThanOrEqual(range.min)
      expect(range.observedMax).toBeLessThanOrEqual(range.max)
      expect(range.mean).toBeGreaterThanOrEqual(range.min)
      expect(range.mean).toBeLessThanOrEqual(range.max)
    })

    // 极值抽头：指向真实样本下标与原始 joints/tcp，值等于独立重算的极值。
    const extremes = first.summary.extremes
    const extremeChecks: { extreme: (typeof extremes)['xMin']; value: number; index: number }[] = [
      { extreme: extremes.xMin, value: minX, index: xMinIndex },
      { extreme: extremes.xMax, value: maxX, index: xMaxIndex },
      { extreme: extremes.yMin, value: minY, index: yMinIndex },
      { extreme: extremes.yMax, value: maxY, index: yMaxIndex },
      { extreme: extremes.zMin, value: minZ, index: zMinIndex },
      { extreme: extremes.zMax, value: maxZ, index: zMaxIndex },
      { extreme: extremes.shoulderDistanceMin, value: minShoulderDistance, index: shoulderMinIndex },
      { extreme: extremes.shoulderDistanceMax, value: maxShoulderDistance, index: shoulderMaxIndex },
      { extreme: extremes.baseDistanceMin, value: minBaseDistance, index: baseMinIndex },
      { extreme: extremes.baseDistanceMax, value: maxBaseDistance, index: baseMaxIndex },
    ]
    for (const check of extremeChecks) {
      expect(check.extreme.pointIndex).toBe(check.index)
      expect(check.extreme.value).toBeCloseTo(check.value, 12)
      expect(points[check.extreme.pointIndex].joints).toEqual(check.extreme.joints)
      expect(points[check.extreme.pointIndex].tcp).toEqual(check.extreme.tcp)
      expect(check.extreme.pointIndex).toBeGreaterThanOrEqual(0)
      expect(check.extreme.pointIndex).toBeLessThan(points.length)
    }

    // 重复调用逐点一致（深比较），可 JSON 往返。
    expect(second).toEqual(first)
    expect(second.points).toEqual(first.points)
    expect(JSON.stringify(second)).toBe(JSON.stringify(first))
    expect(JSON.parse(JSON.stringify(first))).toEqual(first)
    expect(first.notes.length).toBeGreaterThan(0)
  })

  it('不同 seed 产生不同点集与边界；同 seed 的样本数变化只截断前缀（PRNG 流固定）；mulberry32 可复现', () => {
    const base = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_SEED, sampleCount: 1024 })
    const baseAgain = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_SEED, sampleCount: 1024 })
    expect(baseAgain).toEqual(base)

    // 8192 点运行的前 1024 点必须与 1024 点运行完全相同（顺序采样、无样本数相关分支）。
    const full = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_SEED })
    expect(full.points.slice(0, 1024)).toEqual(base.points)

    // 逐轴独立 uniform[min,max]：第一点的各关节角等于按固定 PRNG 顺序抽取的 min + r*(max-min)。
    const stream = mulberry32(WORKSPACE_SEED)
    const expectedFirstJoints = AXIS_6R.joints.map((joint) => {
      const unit = stream()
      const raw = joint.min + unit * (joint.max - joint.min)
      return Math.min(joint.max, Math.max(joint.min, raw))
    })
    expect(base.points[0].joints).toEqual(expectedFirstJoints)

    const alt = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_SEED + 1, sampleCount: 1024 })
    expect(alt.seed).toBe(WORKSPACE_SEED + 1)
    expect(alt.sampleCount).toBe(1024)
    expect(alt.points[0]).not.toEqual(base.points[0])
    expect(alt.points).not.toEqual(base.points)
    expect(alt.summary.tcpBounds).not.toEqual(base.summary.tcpBounds)
    expect(alt.summary.jointRanges[0].observedMin).not.toBe(base.summary.jointRanges[0].observedMin)
    // 两个 seed 的样本都满足同一解析上界（上界由模型决定，与 seed 无关）。
    expect(alt.summary.shoulderDistance.max).toBeLessThanOrEqual(1.08 + WORKSPACE_BOUND_TOLERANCE)
    expect(alt.summary.shoulderDistance.upperBound).toBeCloseTo(1.08, 12)

    // mulberry32 确定性：同 seed 同序列、输出位于 [0,1)；首值固定（锁定 PRNG 实现）。
    const streamA = mulberry32(WORKSPACE_SEED)
    const streamB = mulberry32(WORKSPACE_SEED)
    const valuesA = Array.from({ length: 5 }, () => streamA())
    const valuesB = Array.from({ length: 5 }, () => streamB())
    expect(valuesA).toEqual(valuesB)
    expect(valuesA[0]).toBeCloseTo(0.019759004935622215, 15)
    expect(valuesA.every((value) => value >= 0 && value < 1)).toBe(true)
    const valuesAlt = Array.from({ length: 5 }, () => mulberry32(WORKSPACE_SEED + 1)())
    expect(valuesAlt).not.toEqual(valuesA)
  })

  it('参数校验：seed 须为 32 位无符号整数，sampleCount 须为正整数', () => {
    expect(() => sampleWorkspace(AXIS_6R, { seed: -1 })).toThrow(/seed/)
    expect(() => sampleWorkspace(AXIS_6R, { seed: 1.5 })).toThrow(/seed/)
    expect(() => sampleWorkspace(AXIS_6R, { seed: 0x100000000 })).toThrow(/seed/)
    expect(() => sampleWorkspace(AXIS_6R, { sampleCount: 0 })).toThrow(/sampleCount/)
    expect(() => sampleWorkspace(AXIS_6R, { sampleCount: 2.5 })).toThrow(/sampleCount/)
    const single = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_SEED, sampleCount: 1 })
    expect(single.points).toHaveLength(1)
    expect(single.summary.shoulderDistance.min).toBe(single.summary.shoulderDistance.max)
  })
})
