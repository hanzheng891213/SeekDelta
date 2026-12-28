import type { CellDefinition } from '../domain/cell'
import { clampToLimits, isWithinLimits, toolDownQuaternion, type RobotDefinition } from '../domain/robot'
import type { Pose, Quat, Vec3 } from '../domain/math'
import type {
  CompiledSequence,
  CompiledStep,
  MotionPhase,
  MotionStepSpec,
  SequenceSample,
  WorkpieceState,
} from '../domain/motion'
import type { MotionPlan, MotionPlanCommand } from '../domain/motionPlan'
import { forwardKinematics, generateDefaultSeeds, solveIK } from './kinematics'
import { quatFromTuple, quatToTuple } from './math'
import {
  finiteOrNull,
  type FailureDiagnostics,
  type IkDiagnostic,
  type PartialCandidateRecord,
  type PartialLastValidPose,
} from './resultContract'

/**
 * V1.0 结构化运动方案编译器。
 *
 * 把有序的 MoveJ / MoveL / Gripper 指令变成离散样本（CompiledSequence）：
 * - MoveJ：沿关节路点累计弧长，按三次时间标度 smoothStep(u)=3u²-2u³ 推进；用时 = max(0.55 s, 路径长度 / 1.35 rad/s)；
 * - MoveL：TCP 位置线性插值、姿态四元数 slerp，逐帧用上一帧解作种子做 IK；
 *   末帧若给出与 targetPose 一致的 targetJoints 则直接采用该并核验的关节角；
 * - Gripper：0.4 s 开度插值，末帧切换工件状态。
 * 采样间隔显式取自方案；样本在本文件生成，尚未验证。
 *
 * 本文件不依赖 Vue / Three.js 渲染对象；验证只由 `simulate` 调用 `validateCompiledSequence` 完成。
 * 编译中断（例如 MoveL 第 k 帧 IK 未收敛）保留此前已产生的真实样本为 partial 候选 —— 不补造、
 * 不改写，失败指令 / 帧 / 残差与原因全部写入结构化诊断。
 */
const MOVEJ_SPEED_RAD_S = 1.35
const MOVEL_LINEAR_SPEED_M_S = 0.16
const GRIPPER_STEP_SECONDS = 0.4
const MOVEL_IK_MAX_ITERATIONS = 120
const MOVEL_POSITION_TOLERANCE = 5e-4
const MOVEL_ORIENTATION_TOLERANCE = 2e-3

export interface CompileMotionPlanContext {
  robot: RobotDefinition
  cell: CellDefinition
}

export interface CompileInterruption {
  commandId: string | null
  commandIndex: number | null
  frame: number | null
  frames: number | null
}

export type CompileMotionPlanResult =
  | { ok: true; sequence: CompiledSequence }
  | {
      ok: false
      failure: FailureDiagnostics
      partial: PartialCandidateRecord | null
      interruption: CompileInterruption
    }

function cloneJoints(joints: readonly number[]): number[] {
  return joints.map((value) => value)
}

function sameJoints(a: readonly number[], b: readonly number[]): boolean {
  return a.length === b.length && a.every((value, index) => Math.abs(value - (b[index] ?? 0)) <= 1e-7)
}

function jointDistance(a: readonly number[], b: readonly number[]): number {
  let sum = 0
  for (let index = 0; index < a.length; index += 1) {
    const delta = (a[index] ?? 0) - (b[index] ?? 0)
    sum += delta * delta
  }
  return Math.sqrt(sum)
}

function lerpJoints(a: readonly number[], b: readonly number[], t: number): number[] {
  return a.map((value, index) => value + ((b[index] ?? value) - value) * t)
}

function pathLength(points: readonly (readonly number[])[]): number {
  let total = 0
  for (let index = 1; index < points.length; index += 1) total += jointDistance(points[index - 1], points[index])
  return total
}

function pointAtPathDistance(points: readonly (readonly number[])[], distance: number): number[] {
  if (points.length === 0) return []
  if (points.length === 1 || distance <= 0) return cloneJoints(points[0])
  let remaining = distance
  for (let index = 1; index < points.length; index += 1) {
    const segment = jointDistance(points[index - 1], points[index])
    if (remaining <= segment || index === points.length - 1) {
      const t = segment <= 1e-12 ? 1 : Math.min(1, remaining / segment)
      return lerpJoints(points[index - 1], points[index], t)
    }
    remaining -= segment
  }
  return cloneJoints(points[points.length - 1])
}

function smoothStep(u: number): number {
  return u * u * (3 - 2 * u)
}

function inverseSmoothStep(s: number): number {
  const value = Math.min(1, Math.max(0, s))
  return 0.5 - Math.sin(Math.asin(1 - 2 * value) / 3)
}

function lerpPose(a: Pose, b: Pose, t: number): Pose {
  const qa = quatFromTuple(a.quaternion)
  const qb = quatFromTuple(b.quaternion)
  return {
    position: [
      a.position[0] + (b.position[0] - a.position[0]) * t,
      a.position[1] + (b.position[1] - a.position[1]) * t,
      a.position[2] + (b.position[2] - a.position[2]) * t,
    ],
    quaternion: quatToTuple(qa.slerp(qb, t)),
  }
}

function poseAngleBetween(a: Quat, b: Quat): number {
  const dot = Math.min(
    1,
    Math.abs(a.reduce((sum, value, index) => sum + value * (b[index] ?? 0), 0)),
  )
  return 2 * Math.acos(dot)
}

function emptyDiagnostics(input: {
  category: FailureDiagnostics['category']
  phase: FailureDiagnostics['phase']
  stage: string
  reason: string
  wording: string
  notes?: string[]
}): FailureDiagnostics {
  return {
    category: input.category,
    phase: input.phase,
    stage: input.stage,
    reason: input.reason,
    wording: input.wording,
    relatedObjects: [],
    ik: null,
    ikAttempts: null,
    search: null,
    searchAttempts: [],
    geometric: null,
    rejectedCandidates: [],
    rejectedCandidateCount: 0,
    convergedButBlocked: 0,
    notes: input.notes ? [...input.notes] : [],
  }
}

function lastValidPoseFromSample(sample: SequenceSample, sampleIndex: number, stepId: string | null): PartialLastValidPose {
  return {
    sampleIndex,
    time: sample.time,
    stepIndex: sample.stepIndex,
    stepId,
    phase: sample.phase,
    joints: [...sample.joints],
    tcp: { position: [...sample.tcp.position] as Vec3, quaternion: [...sample.tcp.quaternion] as Quat },
    aperture: sample.aperture,
    workpiece: sample.workpiece,
  }
}

export function compileMotionPlan(plan: MotionPlan, context: CompileMotionPlanContext): CompileMotionPlanResult {
  const { robot, cell } = context
  const fail = (
    failure: FailureDiagnostics,
    stage: Omit<CompileInterruption, 'commandId'> & { commandId: string | null },
  ): CompileMotionPlanResult => ({ ok: false, failure, partial: null, interruption: stage })

  if (plan.robotId && plan.robotId !== robot.id) {
    return fail(
      emptyDiagnostics({
        category: 'input-invalid',
        phase: 'input',
        stage: 'motion-plan',
        reason: 'robot-mismatch',
        wording: `方案机器人 ${plan.robotId} 与当前模型 ${robot.id} 不一致，未编译。`,
      }),
      { commandId: null, commandIndex: null, frame: null, frames: null },
    )
  }
  if (plan.initialJoints.length !== robot.joints.length || !plan.initialJoints.every((value) => Number.isFinite(value))) {
    return fail(
      emptyDiagnostics({
        category: 'input-invalid',
        phase: 'input',
        stage: 'motion-plan',
        reason: 'invalid-initial-joints',
        wording: '方案初始关节角数量错误或包含非有限值，未编译。',
      }),
      { commandId: null, commandIndex: null, frame: null, frames: null },
    )
  }
  if (!isWithinLimits(robot, plan.initialJoints)) {
    return fail(
      emptyDiagnostics({
        category: 'input-invalid',
        phase: 'input',
        stage: 'motion-plan',
        reason: 'initial-joints-out-of-limits',
        wording: '方案初始关节角超出关节限位，未编译。',
      }),
      { commandId: null, commandIndex: null, frame: null, frames: null },
    )
  }
  const sampleInterval = plan.sampleInterval
  if (!Number.isFinite(sampleInterval) || sampleInterval <= 0) {
    return fail(
      emptyDiagnostics({
        category: 'input-invalid',
        phase: 'input',
        stage: 'motion-plan',
        reason: 'invalid-sample-interval',
        wording: '方案采样间隔必须为正数，未编译。',
      }),
      { commandId: null, commandIndex: null, frame: null, frames: null },
    )
  }
  if (plan.commands.length === 0) {
    return fail(
      emptyDiagnostics({
        category: 'input-invalid',
        phase: 'input',
        stage: 'motion-plan',
        reason: 'empty-command-list',
        wording: '方案不包含任何指令，未编译。',
      }),
      { commandId: null, commandIndex: null, frame: null, frames: null },
    )
  }
  const seenIds = new Set<string>()
  for (const command of plan.commands) {
    if (seenIds.has(command.id)) {
      return fail(
        emptyDiagnostics({
          category: 'input-invalid',
          phase: 'input',
          stage: 'motion-plan',
          reason: 'duplicate-command-id',
          wording: `方案指令 ID 重复：${command.id}。`,
        }),
        { commandId: command.id, commandIndex: null, frame: null, frames: null },
      )
    }
    seenIds.add(command.id)
  }

  let cursorTime = 0
  let cursorJoint = cloneJoints(plan.initialJoints)
  let cursorAperture = 1
  let cursorWorkpiece: WorkpieceState = 'bin'
  let maxPositionError = 0
  let maxOrientationError = 0
  const compSteps: CompiledStep[] = []
  const samples: SequenceSample[] = []

  const buildPartial = (
    command: MotionPlanCommand | null,
    _commandIndex: number | null,
    nextMissingTime: number | null,
    note: string,
  ): PartialCandidateRecord | null => {
    if (samples.length === 0) return null
    const last = samples[samples.length - 1]
    return {
      samples: samples.map((sample) => ({
        ...sample,
        joints: [...sample.joints],
        tcp: { position: [...sample.tcp.position] as Vec3, quaternion: [...sample.tcp.quaternion] as Quat },
      })),
      // lastValidPose.stepId 是承载最后一个真实样本的指令（不是失败指令）。
      lastValidPose: lastValidPoseFromSample(
        last,
        samples.length - 1,
        compSteps[last.stepIndex]?.spec.id ?? command?.id ?? null,
      ),
      failureIndex: samples.length,
      failureAtTime: last.time,
      nextMissingTime,
      nextMissingStepId: command?.id ?? null,
      note,
    }
  }

  const assertLimits = (joints: readonly number[], command: MotionPlanCommand): FailureDiagnostics | null => {
    if (isWithinLimits(robot, joints)) return null
    return emptyDiagnostics({
      category: 'other',
      phase: 'candidate-compile',
      stage: command.id,
      reason: 'compiled-sample-out-of-limits',
      wording: '编译样本超出关节限位，候选未能完整生成；不构成对目标可达性的证明。',
      notes: ['编译中断发生在样本生成阶段；不产生完整候选，不进行诊断回放。'],
    })
  }

  const pushSample = (
    spec: MotionStepSpec,
    index: number,
    startTime: number,
    duration: number,
    progress: number,
    joints: number[],
    aperture: number,
    workpiece: WorkpieceState,
  ): void => {
    samples.push({
      time: startTime + progress * duration,
      stepIndex: index,
      progress,
      joints: cloneJoints(joints),
      tcp: forwardKinematics(robot, joints).tcp,
      aperture,
      workpiece,
      phase: spec.phase,
    })
  }

  for (let commandIndex = 0; commandIndex < plan.commands.length; commandIndex += 1) {
    const command = plan.commands[commandIndex]
    if (command.kind === 'MoveJ') {
      const points = (command.waypoints?.length ? command.waypoints : [cursorJoint, command.targetJoints]).map(
        (point) => cloneJoints(point),
      )
      if (points.length === 0 || !points.every((point) => point.length === robot.joints.length && point.every(Number.isFinite))) {
        return fail(
          emptyDiagnostics({
            category: 'input-invalid',
            phase: 'input',
            stage: command.id,
            reason: 'invalid-movej-waypoints',
            wording: `${command.label ?? command.id}: MoveJ 路点缺失或关节数量错误。`,
          }),
          { commandId: command.id, commandIndex, frame: null, frames: null },
        )
      }
      if (!sameJoints(points[0], cursorJoint)) points.unshift(cloneJoints(cursorJoint))
      const goal = points[points.length - 1]
      if (command.targetJoints && !sameJoints(command.targetJoints, goal)) {
        points.push(cloneJoints(command.targetJoints))
      }
      const finalGoal = points[points.length - 1]
      const totalLength = pathLength(points)
      const duration =
        typeof command.duration === 'number' && Number.isFinite(command.duration) && command.duration > 0
          ? command.duration
          : Math.max(0.55, totalLength / MOVEJ_SPEED_RAD_S)
      const startTime = cursorTime
      const endTime = startTime + duration
      const startJoint = cloneJoints(cursorJoint)
      const spec: MotionStepSpec = {
        id: command.id,
        label: command.label ?? command.id,
        kind: 'MoveJ',
        duration,
        targetJoints: cloneJoints(finalGoal),
        phase: command.phase as MotionPhase,
      }
      const frames = Math.max(1, Math.ceil(duration / sampleInterval))
      const timeline: { time: number; joints: number[] }[] = []
      for (let k = 0; k <= frames; k += 1) {
        const u = k / frames
        const s = smoothStep(u)
        const joints = k === frames ? cloneJoints(finalGoal) : pointAtPathDistance(points, s * totalLength)
        timeline.push({ time: startTime + u * duration, joints })
      }
      // 折点处插入精确采样，使相邻样本（含中点）始终落在同一路径段上，避免解后子步校验因弦切角误报。
      if (totalLength > 1e-9 && points.length > 2) {
        let cumulative = 0
        for (let index = 1; index < points.length - 1; index += 1) {
          cumulative += jointDistance(points[index - 1], points[index])
          const s = Math.min(1, Math.max(0, cumulative / totalLength))
          if (s <= 1e-6 || s >= 1 - 1e-6) continue
          const time = startTime + inverseSmoothStep(s) * duration
          if (timeline.some((item) => Math.abs(item.time - time) <= 1e-6)) continue
          timeline.push({ time, joints: cloneJoints(points[index]) })
        }
        timeline.sort((a, b) => a.time - b.time || a.joints[0] - b.joints[0])
      }
      for (const item of timeline) {
        const limitFailure = assertLimits(item.joints, command)
        if (limitFailure) {
          return {
            ok: false,
            failure: limitFailure,
            partial: buildPartial(command, commandIndex, item.time, `${command.id}: 样本超限，轨迹编译中断。`),
            interruption: { commandId: command.id, commandIndex, frame: null, frames: null },
          }
        }
        const progress = duration <= 1e-12 ? 1 : Math.min(1, Math.max(0, (item.time - startTime) / duration))
        pushSample(spec, compSteps.length, startTime, duration, progress, item.joints, cursorAperture, cursorWorkpiece)
      }
      compSteps.push({
        spec,
        index: compSteps.length,
        startTime,
        endTime,
        startJoint,
        endJoint: cloneJoints(finalGoal),
        waypoints: points.map((point) => cloneJoints(point)),
      })
      cursorJoint = cloneJoints(finalGoal)
      cursorTime = endTime
      continue
    }

    if (command.kind === 'MoveL') {
      const startJoint = cloneJoints(cursorJoint)
      const targetPose = command.targetPose
      if (
        !targetPose ||
        !Array.isArray(targetPose.position) ||
        targetPose.position.length !== 3 ||
        !targetPose.position.every(Number.isFinite) ||
        !Array.isArray(targetPose.quaternion) ||
        targetPose.quaternion.length !== 4 ||
        !targetPose.quaternion.every(Number.isFinite)
      ) {
        return fail(
          emptyDiagnostics({
            category: 'input-invalid',
            phase: 'input',
            stage: command.id,
            reason: 'invalid-movel-target',
            wording: `${command.label ?? command.id}: MoveL 目标位姿缺失或包含非有限值。`,
          }),
          { commandId: command.id, commandIndex, frame: null, frames: null },
        )
      }
      let goalJoints: number[] | null = null
      let goalFromResolved = false
      if (command.targetJoints && command.targetJoints.length === robot.joints.length && command.targetJoints.every(Number.isFinite)) {
        const fk = forwardKinematics(robot, command.targetJoints).tcp
        const positionGap = Math.hypot(
          fk.position[0] - targetPose.position[0],
          fk.position[1] - targetPose.position[1],
          fk.position[2] - targetPose.position[2],
        )
        const orientationGap = poseAngleBetween(fk.quaternion, targetPose.quaternion)
        if (
          isWithinLimits(robot, command.targetJoints) &&
          positionGap <= MOVEL_POSITION_TOLERANCE &&
          orientationGap <= MOVEL_ORIENTATION_TOLERANCE
        ) {
          goalJoints = cloneJoints(command.targetJoints)
          goalFromResolved = true
        }
      }
      if (!goalJoints) {
        const solved = solveIK(robot, targetPose, {
          seeds: [startJoint],
          maxIterations: MOVEL_IK_MAX_ITERATIONS,
          positionTolerance: MOVEL_POSITION_TOLERANCE,
          orientationTolerance: MOVEL_ORIENTATION_TOLERANCE,
        })
        if (solved.status === 'solved' && solved.joints) goalJoints = cloneJoints(solved.joints)
        else {
          // 终点自身不可解时，仍按既有 MoveL 编译策略返回明确失败，绝不生成不完整目标。
          const part = buildPartial(command, commandIndex, cursorTime, `${command.id}: MoveL 终点不可解。`)
          const failure = emptyDiagnostics({
            category: solved.status === 'unreachable' ? 'geometric-unreachable' : 'ik-not-converged',
            phase: 'candidate-compile',
            stage: command.id,
            reason: `movel-target-${solved.status === 'unreachable' ? 'unreachable' : 'unsolved'}`,
            wording: 'MoveL 终点位姿在当前求解条件下未找到满足容差的关节解（不构成全局无解证明）。',
            notes: [
              'MoveL 编译以终点 targetPose 为目标；目标类失败不生成完整候选。',
              ...(part ? [`已保留此前 ${part.samples.length} 个真实样本为 partial 证据；未生成完整候选。`] : []),
            ],
          })
          return { ok: false, failure, partial: part, interruption: { commandId: command.id, commandIndex, frame: 0, frames: 0 } }
        }
      }
      const startPose = forwardKinematics(robot, startJoint).tcp
      const goalPose = forwardKinematics(robot, goalJoints).tcp
      const distance = Math.hypot(
        goalPose.position[0] - startPose.position[0],
        goalPose.position[1] - startPose.position[1],
        goalPose.position[2] - startPose.position[2],
      )
      const angle = poseAngleBetween(startPose.quaternion, goalPose.quaternion)
      const duration =
        typeof command.duration === 'number' && Number.isFinite(command.duration) && command.duration > 0
          ? command.duration
          : Math.max(0.45, distance / MOVEL_LINEAR_SPEED_M_S, angle / 1.2)
      const startTime = cursorTime
      const endTime = startTime + duration
      const spec: MotionStepSpec = {
        id: command.id,
        label: command.label ?? command.id,
        kind: 'MoveL',
        duration,
        targetPose: {
          position: [...goalPose.position] as Vec3,
          quaternion: [...goalPose.quaternion] as Quat,
        },
        phase: command.phase as MotionPhase,
      }
      const frames = Math.max(1, Math.ceil(duration / sampleInterval))
      let seed = cloneJoints(startJoint)
      const minY = cell.tableTopY - cell.robotBase[1] - 0.005
      for (let k = 0; k <= frames; k += 1) {
        const u = k / frames
        let joints: number[]
        if (k === 0) joints = cloneJoints(startJoint)
        else if (k === frames && goalFromResolved) joints = cloneJoints(goalJoints)
        else if (k === frames) joints = cloneJoints(goalJoints)
        else {
          const pose = lerpPose(startPose, goalPose, u)
          if (robot.orientationMode === 'yaw-coupled') {
            // 3R 工具偏航严格等于 TCP / 腕心方位角；通用 slerp 会插出该机型无法实现的姿态。
            pose.quaternion = toolDownQuaternion(Math.atan2(-pose.position[2], pose.position[0]))
          }
          let triedSeeds: readonly (readonly number[])[] = [seed]
          let result = solveIK(robot, pose, {
            seeds: triedSeeds,
            minY,
            maxIterations: MOVEL_IK_MAX_ITERATIONS,
            maxStepRad: 0.18,
            positionTolerance: MOVEL_POSITION_TOLERANCE,
            orientationTolerance: MOVEL_ORIENTATION_TOLERANCE,
          })
          if (result.status !== 'solved') {
            triedSeeds = generateDefaultSeeds(robot, pose)
            result = solveIK(robot, pose, {
              seeds: triedSeeds,
              minY,
              maxIterations: MOVEL_IK_MAX_ITERATIONS,
              maxStepRad: 0.18,
              positionTolerance: MOVEL_POSITION_TOLERANCE,
              orientationTolerance: MOVEL_ORIENTATION_TOLERANCE,
            })
          }
          if (result.status !== 'solved' || !result.joints) {
            const usedIndex = result.usedSeedIndex >= 0 ? result.usedSeedIndex : -1
            const explicitUnreachable =
              result.status === 'unreachable' && (result.reason === 'beyond-reach' || result.reason === 'below-mount-plane')
            const ik: IkDiagnostic = {
              stage: `${command.id} frame ${k}/${frames}`,
              poseKind: 'moveL-frame',
              status: String(result.status),
              reason: String(result.reason),
              outcome: explicitUnreachable ? 'geometrically-unreachable' : 'not-converged',
              iterations: finiteOrNull(result.iterations),
              positionError: finiteOrNull(result.positionError),
              orientationError: finiteOrNull(result.orientationError),
              seedsTried: finiteOrNull(result.seedsTried),
              seedCount: triedSeeds.length,
              usedSeedIndex: usedIndex >= 0 ? usedIndex : null,
              maxIterations: MOVEL_IK_MAX_ITERATIONS,
              lastJoints: result.lastJoints ? [...result.lastJoints] : null,
              lastJointsSource: result.lastJoints ? 'ik-result' : 'unavailable',
              convergedButBlocked: 0,
              rejectedPairs: [],
              rejectedCandidateCount: 0,
              rejectedCandidates: [],
            }
            const missingTime = startTime + u * duration
            const failure: FailureDiagnostics = {
              ...emptyDiagnostics({
                category: explicitUnreachable ? 'geometric-unreachable' : 'ik-not-converged',
                phase: 'candidate-compile',
                stage: command.id,
                reason: explicitUnreachable ? String(result.reason) : `ik-${result.reason}`,
                wording: explicitUnreachable
                  ? 'MoveL 帧的 IK 显式几何预判判定为不可达（明确几何依据）。'
                  : '当前规划条件下未找到满足容差的连续逆解（MoveL 编译失败，不构成全局无解证明）。',
                notes: [
                  `中断指令：${command.id}（${command.label ?? command.id}），第 ${k}/${frames} 帧，u=${u.toFixed(3)}，t=${missingTime.toFixed(3)} s。`,
                  'MoveL 连续逆解先以 seeds=[上一帧解]，失败后回退到该机型确定性默认种子；最大迭代 120 次/帧。',
                  `已保留此前 ${samples.length} 个真实样本为 partial 证据；未生成完整候选。`,
                ],
              }),
              ik,
            }
            return {
              ok: false,
              failure,
              partial: buildPartial(command, commandIndex, missingTime, `${command.id}: 第 ${k}/${frames} 帧 IK 未收敛，编译中断。`),
              interruption: { commandId: command.id, commandIndex, frame: k, frames },
            }
          }
          joints = cloneJoints(result.joints)
          maxPositionError = Math.max(maxPositionError, result.positionError)
          maxOrientationError = Math.max(maxOrientationError, result.orientationError)
          seed = cloneJoints(joints)
        }
        const limitFailure = assertLimits(joints, command)
        if (limitFailure) {
          return {
            ok: false,
            failure: limitFailure,
            partial: buildPartial(command, commandIndex, startTime + u * duration, `${command.id}: 样本超限。`),
            interruption: { commandId: command.id, commandIndex, frame: k, frames },
          }
        }
        pushSample(spec, compSteps.length, startTime, duration, u, joints, cursorAperture, cursorWorkpiece)
      }
      compSteps.push({
        spec,
        index: compSteps.length,
        startTime,
        endTime,
        startJoint,
        endJoint: cloneJoints(goalJoints),
      })
      cursorJoint = cloneJoints(goalJoints)
      cursorTime = endTime
      continue
    }

    // Gripper
    const targetAperture = command.targetAperture
    if (!Number.isFinite(targetAperture) || targetAperture < 0 || targetAperture > 1) {
      return fail(
        emptyDiagnostics({
          category: 'input-invalid',
          phase: 'input',
          stage: command.id,
          reason: 'invalid-gripper-aperture',
          wording: `${command.label ?? command.id}: 夹爪开度必须位于 [0, 1]。`,
        }),
        { commandId: command.id, commandIndex, frame: null, frames: null },
      )
    }
    const startJoint = cloneJoints(cursorJoint)
    const startTime = cursorTime
    const duration =
      typeof command.duration === 'number' && Number.isFinite(command.duration) && command.duration > 0
        ? command.duration
        : GRIPPER_STEP_SECONDS
    const endTime = startTime + duration
    const startAperture = cursorAperture
    const startWorkpiece = cursorWorkpiece
    const spec: MotionStepSpec = {
      id: command.id,
      label: command.label ?? command.id,
      kind: 'Gripper',
      duration,
      targetAperture,
      endWorkpieceState: command.endWorkpieceState,
      phase: command.phase as MotionPhase,
    }
    const frames = Math.max(1, Math.ceil(duration / sampleInterval))
    for (let k = 0; k <= frames; k += 1) {
      const u = k / frames
      const s = smoothStep(u)
      const aperture = startAperture + (targetAperture - startAperture) * s
      const workpiece = k === frames ? command.endWorkpieceState : startWorkpiece
      pushSample(spec, compSteps.length, startTime, duration, u, startJoint, aperture, workpiece)
    }
    compSteps.push({
      spec,
      index: compSteps.length,
      startTime,
      endTime,
      startJoint,
      endJoint: cloneJoints(startJoint),
    })
    cursorAperture = targetAperture
    cursorWorkpiece = command.endWorkpieceState
    cursorTime = endTime
  }

  const sequence: CompiledSequence = {
    id: plan.id,
    name: plan.name,
    description: plan.description,
    homeJoints: plan.homeJoints ? cloneJoints(plan.homeJoints) : cloneJoints(plan.initialJoints),
    steps: compSteps,
    samples,
    duration: cursorTime,
    sampleInterval,
    ...(plan.workpieceId ? { workpieceId: plan.workpieceId } : {}),
    ...(plan.pickToolQuaternion ? { pickToolQuaternion: [...plan.pickToolQuaternion] as Quat } : {}),
    ...(plan.pickObjectQuaternion ? { pickObjectQuaternion: [...plan.pickObjectQuaternion] as Quat } : {}),
    diagnostics: {
      moveLMaxPositionError: maxPositionError,
      moveLMaxOrientationError: maxOrientationError,
      warnings: [],
      validated: false,
    },
  }
  return { ok: true, sequence }
}

/** 供调用方做诊断用：把关节角按模型限位钳制（不改写目标位姿，仅用于安全种子）。 */
export function clampedPlanningSeed(robot: RobotDefinition, joints: readonly number[]): number[] {
  return clampToLimits(robot, [...joints])
}
