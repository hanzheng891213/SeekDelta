import type { Pose, Vec3 } from '../domain/math'
import { clamp, degToRad, radToDeg } from '../domain/math'
import type { CellDefinition } from '../domain/cell'
import { getTaskPoints } from '../domain/cell'
import type {
  CompiledSequence,
  CompiledStep,
  MotionPhase,
  MotionStepSpec,
  SequenceSample,
  WorkpieceState,
} from '../domain/motion'
import type { RobotDefinition } from '../domain/robot'
import { HOME_JOINTS_DEG, clampToLimits, isWithinLimits, toolDownQuaternion } from '../domain/robot'
import { forwardKinematics, solveIK } from './kinematics'
import { quatFromTuple, quatToTuple } from './math'

export interface SequenceBuildOptions {
  /** 离散样本步长（s），默认 0.02（50 Hz）。 */
  sampleInterval?: number
}

/** 高位置越障转运关节角（度）：自设计的肘上、近工具朝下姿态。 */
export const TRANSIT_JOINTS_DEG: readonly number[] = [6, -16, 78, 0, -142, 0]

function smoothStep(u: number): number {
  return u * u * (3 - 2 * u)
}

function lerpVector(a: readonly number[], b: readonly number[], t: number): number[] {
  return a.map((value, index) => value + (b[index] - value) * t)
}

function lerpVec3(a: Vec3, b: Vec3, t: number): Vec3 {
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

function lerpPose(a: Pose, b: Pose, t: number): Pose {
  const qa = quatFromTuple(a.quaternion)
  const qb = quatFromTuple(b.quaternion)
  const quaternion = quatToTuple(qa.slerp(qb, t))
  return { position: lerpVec3(a.position, b.position, t), quaternion }
}

function toolDownPose(position: Vec3, yawRad: number): Pose {
  return { position: [...position] as Vec3, quaternion: toolDownQuaternion(yawRad) }
}

function requireSolution(
  robot: RobotDefinition,
  label: string,
  target: Pose,
  seeds: readonly (readonly number[])[],
  minY: number,
): number[] {
  const result = solveIK(robot, target, {
    seeds,
    minY,
    positionTolerance: 5e-4,
    orientationTolerance: 2e-3,
    maxIterations: 200,
    maxStepRad: 0.3,
  })
  if (result.status !== 'solved' || !result.joints) {
    throw new Error(
      `构建预设序列失败：${label} 未求解成功（${result.status}/${result.reason}，` +
        `位置误差 ${(result.positionError * 1000).toFixed(3)} mm，姿态误差 ${radToDeg(result.orientationError).toFixed(3)}°）`,
    )
  }
  return result.joints
}

/**
 * 将固定的抓取—放置流程编译为可确定性重放的关节轨迹样本。
 * MoveJ 使用三次平滑标量插值；MoveL 每 20 ms 对直线/球面插值位姿做一次连续逆解。
 * 编译失败直接抛出可诊断错误，不用静默回退掩盖。
 */
export function buildDefaultSequence(
  robot: RobotDefinition,
  cell: CellDefinition,
  options: SequenceBuildOptions = {},
): CompiledSequence {
  const sampleInterval = options.sampleInterval ?? 0.02
  if (!Number.isFinite(sampleInterval) || sampleInterval <= 0) {
    throw new Error('sampleInterval 必须为正的有限秒数')
  }

  const home = clampToLimits(robot, HOME_JOINTS_DEG.map(degToRad))
  if (!isWithinLimits(robot, home)) throw new Error('默认安全位超出关节限位')
  const points = getTaskPoints(cell)
  const pick = points.pick
  const place = points.place
  const pickLift = points.pickApproach
  const placeLift = points.placeApproach
  const pickYaw = Math.atan2(-pick[2], pick[0])
  const placeYaw = degToRad(cell.target.yawDeg)
  const minY = cell.tableTopY - cell.robotBase[1] - 0.005

  const pickPose = toolDownPose(pick, pickYaw)
  const pickLiftPose = toolDownPose(pickLift, pickYaw)
  const placePose = toolDownPose(place, placeYaw)
  const placeLiftPose = toolDownPose(placeLift, placeYaw)

  const qPickLift = requireSolution(robot, '取件上方', pickLiftPose, [home], minY)
  const qTransit = clampToLimits(robot, TRANSIT_JOINTS_DEG.map(degToRad))
  if (!isWithinLimits(robot, qTransit)) throw new Error('转运高位关节角超出限位')
  const qPlaceLift = requireSolution(robot, '放置上方', placeLiftPose, [qTransit], minY)

  const specs: MotionStepSpec[] = [
    {
      id: 'step-01',
      label: '转移至取件位',
      kind: 'MoveJ',
      duration: 1.7,
      targetJoints: qPickLift,
      phase: 'approach',
    },
    {
      id: 'step-02',
      label: '垂直下降取件',
      kind: 'MoveL',
      duration: 0.85,
      targetPose: pickPose,
      phase: 'approach',
    },
    {
      id: 'step-03',
      label: '夹爪闭合',
      kind: 'Gripper',
      duration: 0.45,
      targetAperture: 0,
      phase: 'grasp',
      endWorkpieceState: 'gripped',
    },
    {
      id: 'step-04',
      label: '夹持垂直抬升',
      kind: 'MoveL',
      duration: 0.8,
      targetPose: pickLiftPose,
      phase: 'grasp',
    },
    {
      id: 'step-05',
      label: '高位置越障转运',
      kind: 'MoveJ',
      duration: 1.15,
      targetJoints: qTransit,
      phase: 'transport',
    },
    {
      id: 'step-06',
      label: '回转对准目标',
      kind: 'MoveJ',
      duration: 1.35,
      targetJoints: qPlaceLift,
      phase: 'transport',
    },
    {
      id: 'step-07',
      label: '垂直下降放料',
      kind: 'MoveL',
      duration: 0.85,
      targetPose: placePose,
      phase: 'place',
    },
    {
      id: 'step-08',
      label: '夹爪张开释放',
      kind: 'Gripper',
      duration: 0.45,
      targetAperture: 1,
      phase: 'place',
      endWorkpieceState: 'placed',
    },
    {
      id: 'step-09',
      label: '放置后抬升',
      kind: 'MoveL',
      duration: 0.75,
      targetPose: placeLiftPose,
      phase: 'place',
    },
    {
      id: 'step-10',
      label: '返回安全位',
      kind: 'MoveJ',
      duration: 1.75,
      targetJoints: [...home],
      phase: 'return',
    },
  ]

  let cursorTime = 0
  let cursorJoint = [...home]
  let cursorAperture = 1
  let cursorWorkpiece: WorkpieceState = 'bin'
  let maxPositionError = 0
  let maxOrientationError = 0
  const warnings: string[] = []
  const compiledSteps: CompiledStep[] = []
  const samples: SequenceSample[] = []

  specs.forEach((spec, index) => {
    const startTime = cursorTime
    const endTime = startTime + spec.duration
    const startJoint = [...cursorJoint]
    const startAperture = cursorAperture
    const startWorkpiece = cursorWorkpiece

    if (spec.kind === 'MoveJ') {
      if (!spec.targetJoints || spec.targetJoints.length !== robot.joints.length) {
        throw new Error(`${spec.id} MoveJ 缺少有效的目标关节角`)
      }
      const endJoint = clampToLimits(robot, spec.targetJoints)
      const frames = Math.max(1, Math.ceil(spec.duration / sampleInterval))
      for (let k = 0; k <= frames; k += 1) {
        const u = k / frames
        const s = smoothStep(u)
        const joints = lerpVector(startJoint, endJoint, s)
        const workpiece = k === frames && spec.endWorkpieceState ? spec.endWorkpieceState : startWorkpiece
        const phase: MotionPhase = spec.phase
        samples.push({
          time: startTime + u * spec.duration,
          stepIndex: index,
          progress: u,
          joints,
          tcp: forwardKinematics(robot, joints).tcp,
          aperture: startAperture,
          workpiece,
          phase,
        })
      }
      compiledSteps.push({ spec, index, startTime, endTime, startJoint, endJoint })
      cursorJoint = endJoint
      cursorTime = endTime
      cursorWorkpiece = spec.endWorkpieceState ?? startWorkpiece
      return
    }

    if (spec.kind === 'Gripper') {
      const targetAperture = spec.targetAperture ?? startAperture
      const frames = Math.max(1, Math.ceil(spec.duration / sampleInterval))
      for (let k = 0; k <= frames; k += 1) {
        const u = k / frames
        const s = smoothStep(u)
        const aperture = startAperture + (targetAperture - startAperture) * s
        const workpiece = k === frames && spec.endWorkpieceState ? spec.endWorkpieceState : startWorkpiece
        const joints = [...startJoint]
        samples.push({
          time: startTime + u * spec.duration,
          stepIndex: index,
          progress: u,
          joints,
          tcp: forwardKinematics(robot, joints).tcp,
          aperture,
          workpiece,
          phase: spec.phase,
        })
      }
      compiledSteps.push({ spec, index, startTime, endTime, startJoint, endJoint: startJoint })
      cursorAperture = targetAperture
      cursorTime = endTime
      cursorWorkpiece = spec.endWorkpieceState ?? startWorkpiece
      return
    }

    if (!spec.targetPose) throw new Error(`${spec.id} MoveL 缺少目标位姿`)
    const startPose = forwardKinematics(robot, startJoint).tcp
    const frames = Math.max(1, Math.ceil(spec.duration / sampleInterval))
    let lineSeed = [...startJoint]
    let lastJoint = [...startJoint]
    for (let k = 0; k <= frames; k += 1) {
      const u = k / frames
      let joints: number[]
      if (k === 0) {
        joints = [...startJoint]
      } else {
        const target = lerpPose(startPose, spec.targetPose, u)
        const result = solveIK(robot, target, {
          seeds: [lineSeed],
          minY,
          maxIterations: 120,
          maxStepRad: 0.18,
          positionTolerance: 5e-4,
          orientationTolerance: 2e-3,
        })
        if (result.status !== 'solved' || !result.joints) {
          throw new Error(
            `MoveL 连续逆解中断：${spec.id}「${spec.label}」第 ${k}/${frames} 帧 ` +
              `(${result.status}/${result.reason})，位置误差 ${(result.positionError * 1000).toFixed(3)} mm，` +
              `姿态误差 ${radToDeg(result.orientationError).toFixed(3)}°`,
          )
        }
        joints = result.joints
        maxPositionError = Math.max(maxPositionError, result.positionError)
        maxOrientationError = Math.max(maxOrientationError, result.orientationError)
        lineSeed = [...joints]
      }
      lastJoint = joints
      const workpiece = k === frames && spec.endWorkpieceState ? spec.endWorkpieceState : startWorkpiece
      samples.push({
        time: startTime + u * spec.duration,
        stepIndex: index,
        progress: u,
        joints,
        tcp: forwardKinematics(robot, joints).tcp,
        aperture: startAperture,
        workpiece,
        phase: spec.phase,
      })
    }
    compiledSteps.push({ spec, index, startTime, endTime, startJoint, endJoint: [...lastJoint] })
    cursorJoint = [...lastJoint]
    cursorTime = endTime
    cursorWorkpiece = spec.endWorkpieceState ?? startWorkpiece
  })

  if (samples.length === 0) warnings.push('序列为空')
  const duration = compiledSteps[compiledSteps.length - 1]?.endTime ?? 0
  for (const sample of samples) {
    if (!isWithinLimits(robot, sample.joints)) {
      throw new Error('编译后的轨迹样本超出关节限位')
    }
  }

  return {
    id: 'pick-place-v1',
    name: '抓取—放置 · PICK / PLACE',
    description: '物料箱取件 → 夹爪闭合 → 越障抬升 → 传送带放置 → 安全位',
    homeJoints: [...home],
    steps: compiledSteps,
    samples,
    duration,
    sampleInterval,
    diagnostics: {
      moveLMaxPositionError: maxPositionError,
      moveLMaxOrientationError: maxOrientationError,
      warnings,
    },
  }
}

/**
 * 按模拟时间读取已编译离散样本；渲染层不得再用另一套运动公式改变轨迹。
 * 同一时间重复的边界样本遵循“后一条指令起点”语义；插值只在同一条指令的样本间进行。
 */
export function sampleSequence(sequence: CompiledSequence, time: number, robot: RobotDefinition): SequenceSample {
  const rawSamples = sequence.samples
  if (rawSamples.length === 0) throw new Error('无法从不含样本的序列读取轨迹')
  const t = clamp(time, 0, sequence.duration)

  let low = 0
  let high = rawSamples.length - 1
  while (low <= high) {
    const mid = (low + high) >> 1
    if (rawSamples[mid].time <= t + 1e-9) low = mid + 1
    else high = mid - 1
  }
  const currentIndex = Math.max(0, high)
  const current = rawSamples[currentIndex]
  const previous = currentIndex > 0 ? rawSamples[currentIndex - 1] : null
  if (!previous || current.time - previous.time <= 1e-12 || previous.stepIndex !== current.stepIndex) {
    return {
      ...current,
      time: t,
      joints: [...current.joints],
      tcp: forwardKinematics(robot, current.joints).tcp,
    }
  }

  const span = current.time - previous.time
  const w = clamp((t - previous.time) / span, 0, 1)
  const joints = lerpVector(previous.joints, current.joints, w)
  return {
    time: t,
    stepIndex: current.stepIndex,
    progress: previous.progress + (current.progress - previous.progress) * w,
    joints,
    tcp: forwardKinematics(robot, joints).tcp,
    aperture: previous.aperture + (current.aperture - previous.aperture) * w,
    workpiece: current.workpiece,
    phase: current.phase,
  }
}
