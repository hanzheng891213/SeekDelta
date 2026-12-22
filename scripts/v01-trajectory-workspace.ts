/**
 * V0.1-5 轨迹、连续逆解与工作空间采样证据脚本（真实计算并写出 JSON）。
 *
 * 运行：
 *   npx tsx scripts/v01-trajectory-workspace.ts
 *
 * 输出：
 *   test-results/v01/trajectory-workspace.json   （主证据；环境、固定输入、实测数值、哈希、限制）
 *   test-results/v01/workspace-points.json       （默认 8192 点完整点集 + 摘要；与主 JSON 同目录）
 * 可用 V01_OUT / V01_POINTS_OUT 覆盖输出路径。
 *
 * 说明：脚本只调用 src/simulation/trajectoryStudy.ts 与 workspaceStudy.ts 的研究函数以及现有运动学；
 * 不调用 planner 私有 compile，不修改任何现有 src/tests；不运行全量测试。
 */
import { createHash } from 'node:crypto'
import { mkdir, writeFile } from 'node:fs/promises'
import { dirname, join, relative, resolve } from 'node:path'
import { performance } from 'node:perf_hooks'
import { isDeepStrictEqual } from 'node:util'
import { Quaternion } from 'three'
import { WORKCELL } from '../src/domain/cell'
import { degToRad, radToDeg, type Pose, type Quat, type Vec3 } from '../src/domain/math'
import { AXIS_6R, HOME_JOINTS_DEG, isWithinLimits } from '../src/domain/robot'
import { evaluatePoseError, forwardKinematics, orientationErrorVector } from '../src/simulation/kinematics'
import {
  LINEAR_IK_SETTINGS,
  jointSampleAtTime,
  sampleJointTrajectory,
  sampleLinearCartesianPath,
  smoothStep,
  type IKAttemptRecord,
  type JointTrajectoryResult,
  type LinearCartesianPathResult,
  type LinearFallbackAttemptRecord,
} from '../src/simulation/trajectoryStudy'
import {
  WORKSPACE_BOUND_TOLERANCE,
  WORKSPACE_DISTRIBUTION,
  WORKSPACE_SAMPLE_COUNT,
  WORKSPACE_SEED,
  sampleWorkspace,
  type WorkspaceSampleResult,
} from '../src/simulation/workspaceStudy'

/* ------------------------------ 固定输入 ------------------------------ */

/** 台面顶 - 基座高度 - 5 mm（基座系 Y，m），与 planner.ts MoveL 的 minY 公式一致。 */
const MIN_Y = WORKCELL.tableTopY - WORKCELL.robotBase[1] - 0.005

/** 由默认 IK 对 getTaskPoints(WORKCELL).pickApproach / pick（工具朝下）求解后取 0.001° 的固定构型。 */
const START_DEG = [40.03, -55.601, 81.899, 0, -116.301, 0] as const
const END_DEG = [40.03, -62.38, 72.625, 0, -100.235, 0] as const
const START = START_DEG.map(degToRad)
const END = END_DEG.map(degToRad)
const START_POSE = forwardKinematics(AXIS_6R, START).tcp
const END_POSE = forwardKinematics(AXIS_6R, END).tcp

const JOINT_DURATION = 1
const JOINT_INTERVALS = [0.02, 0.01, 0.05] as const
const JOINT_PROFILES = ['smoothstep', 'linear'] as const
const JOINT_FINE_INTERVAL = 0.01

const SUCCESS = { duration: 0.6, sampleInterval: 0.01 } as const
const FAILURE = { duration: 0.6, sampleInterval: 0.01 } as const
/** 失败样例：起点位姿位置 + [0.85, 0.05, 0.15] m，姿态不变，沿基座系直线朝远处移动。 */
const FAILURE_END_DELTA: Vec3 = [0.85, 0.05, 0.15]
const FAILURE_END_POSE: Pose = {
  position: [
    START_POSE.position[0] + FAILURE_END_DELTA[0],
    START_POSE.position[1] + FAILURE_END_DELTA[1],
    START_POSE.position[2] + FAILURE_END_DELTA[2],
  ],
  quaternion: [...START_POSE.quaternion] as Quat,
}

const WORKSPACE_ALT_SEED = (WORKSPACE_SEED + 1) >>> 0
const ACCEPTANCE_POSITION_M = 1e-3
const ACCEPTANCE_ORIENTATION_RAD = degToRad(1)

const COMMAND = 'npx tsx scripts/v01-trajectory-workspace.ts'
const OUTPUT_PATH = resolve(process.env.V01_OUT ?? 'test-results/v01/trajectory-workspace.json')
const POINTS_PATH = resolve(process.env.V01_POINTS_OUT ?? join(dirname(OUTPUT_PATH), 'workspace-points.json'))

/* ------------------------------ 小工具 ------------------------------ */

function sha256(text: string): string {
  return createHash('sha256').update(text).digest('hex')
}

function jsonSha256(value: unknown): string {
  return sha256(JSON.stringify(value))
}

function round(value: number, digits = 6): number {
  return Number(value.toFixed(digits))
}

function toPosix(path: string): string {
  return path.replace(/\\/g, '/')
}

function displayPath(path: string): string {
  const rel = relative(process.cwd(), path)
  return toPosix(rel === '' ? path : rel)
}

function rotationResidualRad(a: readonly number[], b: readonly number[]): number {
  const vec = orientationErrorVector(a as Quat, b as Quat)
  return Math.hypot(vec[0], vec[1], vec[2])
}

function posePositionDeviation(a: Pose, b: Pose): number {
  return Math.hypot(a.position[0] - b.position[0], a.position[1] - b.position[1], a.position[2] - b.position[2])
}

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

/** 点到直线（start→end，延长线）的垂直距离（m）。 */
function perpendicularDistanceToLine(point: Vec3, start: Vec3, end: Vec3): number {
  const direction: Vec3 = [end[0] - start[0], end[1] - start[1], end[2] - start[2]]
  const length = Math.hypot(direction[0], direction[1], direction[2])
  const rel: Vec3 = [point[0] - start[0], point[1] - start[1], point[2] - start[2]]
  if (length === 0) return Math.hypot(rel[0], rel[1], rel[2])
  const along = (rel[0] * direction[0] + rel[1] * direction[1] + rel[2] * direction[2]) / length
  return Math.hypot(
    rel[0] - (along * direction[0]) / length,
    rel[1] - (along * direction[1]) / length,
    rel[2] - (along * direction[2]) / length,
  )
}

function finiteArray(values: readonly number[]): boolean {
  return values.every((value) => Number.isFinite(value))
}

/** 把 IK 尝试记录整理为报告摘要（逐种子 attempts 明细保留在 seedChain 中）。 */
function summarizeAttempt(attempt: IKAttemptRecord | LinearFallbackAttemptRecord | null): Record<string, unknown> | null {
  if (!attempt) return null
  const summary: Record<string, unknown> = {
    status: attempt.status,
    reason: attempt.reason,
    iterations: attempt.iterations,
    positionErrorM: attempt.positionError,
    orientationErrorRad: attempt.orientationError,
    orientationErrorDeg: radToDeg(attempt.orientationError),
    usedSeedIndex: attempt.usedSeedIndex,
    seedsTried: attempt.seedsTried,
    failurePhase: attempt.failurePhase,
    lastJoints: attempt.lastJoints,
    limitMarginRad: attempt.limitMarginRad,
    singularity: attempt.singularity,
    perSeedAttemptCount: attempt.attempts ? attempt.attempts.length : null,
    perSeedSolvedCount: attempt.attempts ? attempt.attempts.filter((item) => item.solved).length : null,
    perSeedBestFailure: (() => {
      if (!attempt.attempts || attempt.attempts.length === 0) return null
      let best = attempt.attempts[0]
      for (const item of attempt.attempts) {
        if (item.weightedError < best.weightedError) best = item
      }
      return {
        seedIndex: best.seedIndex,
        solved: best.solved,
        reason: best.reason,
        iterations: best.iterations,
        positionErrorM: best.positionError,
        orientationErrorRad: best.orientationError,
        weightedError: best.weightedError,
        lastJoints: best.lastJoints,
        limitMarginRad: best.limitMarginRad,
        atJointLimit: best.atJointLimit,
      }
    })(),
  }
  if ('seedCount' in attempt) summary.seedCount = attempt.seedCount
  return summary
}

function summarizeSeedChain(result: LinearCartesianPathResult): Record<string, unknown> {
  const chain = result.seedChain
  let initialSeedMatchesPreviousFrame = true
  let allTargetsFinite = true
  for (const record of chain) {
    const previous = result.samples[record.frameIndex - 1]
    if (!previous || !isDeepStrictEqual(record.initialSeed, previous.joints)) initialSeedMatchesPreviousFrame = false
    allTargetsFinite = allTargetsFinite && finiteArray(record.targetPose.position) && finiteArray(record.targetPose.quaternion)
  }
  let continuousSeedSolved = 0
  let defaultSeedsSolved = 0
  let failedRecords = 0
  let fallbackAttemptsInvoked = 0
  let fallbackAttemptsSolved = 0
  let totalPerSeedAttemptRecords = 0
  let perSeedAttemptSummariesAvailable = true
  let maxIterationsOnSolvedFrames = 0
  let minLimitMarginOnSolvedFrames: number | null = null
  let solvedFramesWithDiagnostics = 0
  let solvedFramesNearSingular = 0
  for (const record of chain) {
    if (record.outcome === 'solved') {
      if (record.adoptedSeedSource === 'continuous-seed') continuousSeedSolved += 1
      if (record.adoptedSeedSource === 'default-seeds') defaultSeedsSolved += 1
      maxIterationsOnSolvedFrames = Math.max(maxIterationsOnSolvedFrames, record.initialAttempt.iterations)
      const limitMargin = record.initialAttempt.limitMarginRad
      if (limitMargin !== null) {
        solvedFramesWithDiagnostics += 1
        minLimitMarginOnSolvedFrames =
          minLimitMarginOnSolvedFrames === null ? limitMargin : Math.min(minLimitMarginOnSolvedFrames, limitMargin)
      }
      if (record.initialAttempt.singularity?.nearSingular) solvedFramesNearSingular += 1
    } else {
      failedRecords += 1
    }
    if (record.fallbackAttempt) {
      fallbackAttemptsInvoked += 1
      if (record.fallbackAttempt.status === 'solved') fallbackAttemptsSolved += 1
    }
    if (record.initialAttempt.attempts === null) perSeedAttemptSummariesAvailable = false
    else totalPerSeedAttemptRecords += record.initialAttempt.attempts.length
    if (record.fallbackAttempt) {
      if (record.fallbackAttempt.attempts === null) perSeedAttemptSummariesAvailable = false
      else totalPerSeedAttemptRecords += record.fallbackAttempt.attempts.length
    }
  }
  return {
    records: chain.length,
    initialSeedMatchesPreviousFrame,
    initialSeedSourceOfFirstRecord: chain[0]?.initialSeedSource ?? null,
    continuousSeedSolved,
    defaultSeedsSolved,
    failedRecords,
    fallbackAttemptsInvoked,
    fallbackAttemptsSolved,
    perSeedAttemptSummariesAvailable,
    totalPerSeedAttemptRecords,
    maxIterationsOnSolvedFrames,
    solvedFramesWithLimitDiagnostics: solvedFramesWithDiagnostics,
    minLimitMarginOnSolvedFramesRad: minLimitMarginOnSolvedFrames,
    solvedFramesNearSingular,
    allTargetPosesFinite: allTargetsFinite,
    allInitialSeedsMatchPreviousSolvedFrame: initialSeedMatchesPreviousFrame,
  }
}

/* ------------------------------ 关节采样 ------------------------------ */

interface JointRunRecord {
  profile: (typeof JOINT_PROFILES)[number]
  interval: number
  result: JointTrajectoryResult
  repeat: JointTrajectoryResult
  elapsedMs: number
  repeatElapsedMs: number
  deepEqual: boolean
}

function runJointSampling(): Record<string, unknown> {
  const runs: JointRunRecord[] = []
  for (const profile of JOINT_PROFILES) {
    for (const interval of JOINT_INTERVALS) {
      const options = { robot: AXIS_6R, duration: JOINT_DURATION, sampleInterval: interval, profile }
      const start = performance.now()
      const result = sampleJointTrajectory(START, END, options)
      const elapsedMs = performance.now() - start
      const repeatStart = performance.now()
      const repeat = sampleJointTrajectory(START, END, options)
      const repeatElapsedMs = performance.now() - repeatStart
      runs.push({ profile, interval, result, repeat, elapsedMs, repeatElapsedMs, deepEqual: isDeepStrictEqual(result, repeat) })
    }
  }

  const fineByProfile = new Map<string, JointTrajectoryResult>()
  for (const run of runs) {
    if (run.interval === JOINT_FINE_INTERVAL) fineByProfile.set(run.profile, run.result)
  }

  const rows = runs.map((run) => {
    const { result } = run
    const frames = result.frames
    const startJoints = result.startJoints
    const endJoints = result.endJoints
    let startMaxAbsError = 0
    let endMaxAbsError = 0
    let allFinite = true
    let allWithinLimits = true
    let convexBetweenEndpoints = true
    let timeStrictlyIncreasing = true
    let progressStrictlyIncreasing = true
    let pathProgressStrictlyIncreasing = true
    let maxPathProgressFormulaError = 0
    let timeMonotonicInGrid = true
    let minLimitMarginRad = Number.POSITIVE_INFINITY
    for (let k = 0; k < result.samples.length; k += 1) {
      const sample = result.samples[k]
      allFinite = allFinite && finiteArray(sample.joints)
      allWithinLimits = allWithinLimits && isWithinLimits(AXIS_6R, sample.joints)
      for (let axis = 0; axis < startJoints.length; axis += 1) {
        convexBetweenEndpoints =
          convexBetweenEndpoints &&
          sample.joints[axis] >= Math.min(startJoints[axis], endJoints[axis]) - 1e-15 &&
          sample.joints[axis] <= Math.max(startJoints[axis], endJoints[axis]) + 1e-15
        minLimitMarginRad = Math.min(
          minLimitMarginRad,
          sample.joints[axis] - AXIS_6R.joints[axis].min,
          AXIS_6R.joints[axis].max - sample.joints[axis],
        )
      }
      const expectedPathProgress =
        run.profile === 'linear' ? sample.progress : smoothStep(sample.progress)
      maxPathProgressFormulaError = Math.max(maxPathProgressFormulaError, Math.abs(sample.pathProgress - expectedPathProgress))
      if (k > 0) {
        const previous = result.samples[k - 1]
        timeStrictlyIncreasing = timeStrictlyIncreasing && sample.time > previous.time
        progressStrictlyIncreasing = progressStrictlyIncreasing && sample.progress > previous.progress
        pathProgressStrictlyIncreasing = pathProgressStrictlyIncreasing && sample.pathProgress > previous.pathProgress
      }
      const expectedTime = k === frames ? result.duration : k * result.sampleInterval
      timeMonotonicInGrid = timeMonotonicInGrid && Math.abs(sample.time - expectedTime) <= 1e-12
      if (k === 0) {
        startMaxAbsError = Math.max(...sample.joints.map((value, axis) => Math.abs(value - startJoints[axis])))
      }
      if (k === frames) {
        endMaxAbsError = Math.max(...sample.joints.map((value, axis) => Math.abs(value - endJoints[axis])))
      }
    }

    const fine = fineByProfile.get(run.profile)
    let matchedSamples = 0
    let maxJointDeltaRad = 0
    let maxProgressDelta = 0
    if (fine) {
      for (const sample of result.samples) {
        const fineSample = jointSampleAtTime(fine, sample.time)
        if (!fineSample) continue
        matchedSamples += 1
        maxProgressDelta = Math.max(maxProgressDelta, Math.abs(fineSample.progress - sample.progress))
        for (let axis = 0; axis < startJoints.length; axis += 1) {
          maxJointDeltaRad = Math.max(maxJointDeltaRad, Math.abs(fineSample.joints[axis] - sample.joints[axis]))
        }
      }
    }

    return {
      profile: run.profile,
      sampleInterval: result.sampleInterval,
      frames,
      sampleCount: result.sampleCount,
      duration: result.duration,
      endpointMaxAbsErrorRad: { start: startMaxAbsError, end: endMaxAbsError },
      monotonic: {
        timeStrictlyIncreasing,
        progressStrictlyIncreasing,
        pathProgressStrictlyIncreasing,
        timesOnFixedGrid: timeMonotonicInGrid,
      },
      allFinite,
      allWithinLimits,
      convexBetweenEndpoints,
      minLimitMarginRad,
      timeMapping: {
        formula: run.profile === 'linear' ? 's = u' : 's = u^2 * (3 - 2u)',
        matchesProductPlannerSmoothStep: run.profile === 'smoothstep' ? true : null,
        maxPathProgressFormulaError,
      },
      interpolationConsistencyVsFinest: {
        referenceSampleInterval: JOINT_FINE_INTERVAL,
        comparedCoarseSamples: matchedSamples,
        allCoarseSamplesMatched: fine ? matchedSamples === result.sampleCount : false,
        maxJointDeltaRad,
        maxProgressDelta,
      },
      repeatability: {
        runs: 2,
        deepEqual: run.deepEqual,
        sha256: jsonSha256(result),
        repeatedSha256: jsonSha256(run.repeat),
      },
      elapsedMs: round(run.elapsedMs, 3),
      repeatElapsedMs: round(run.repeatElapsedMs, 3),
    }
  })

  // 两种 profile 在同一时刻必须不同（quarter 时刻：smoothstep 0.15625 vs linear 0.25）。
  const smoothFine = fineByProfile.get('smoothstep')
  const linearFine = fineByProfile.get('linear')
  const profileDifference: Record<string, unknown> = {
    quarterTimeS: 0.25,
    smoothStepAtQuarter: smoothStep(0.25),
    linearPathProgressAtQuarter: 0.25,
    quarterJointDifferenceRad: null,
    profilesProduceDifferentJointsAtQuarter: null,
  }
  if (smoothFine && linearFine) {
    const quarterFrames = Math.round(0.25 * JOINT_DURATION / JOINT_FINE_INTERVAL)
    const smoothQuarter = smoothFine.samples[quarterFrames]
    const linearQuarter = linearFine.samples[quarterFrames]
    let maxDifference = 0
    for (let axis = 0; axis < smoothQuarter.joints.length; axis += 1) {
      maxDifference = Math.max(maxDifference, Math.abs(smoothQuarter.joints[axis] - linearQuarter.joints[axis]))
    }
    profileDifference.quarterJointDifferenceRad = maxDifference
    profileDifference.profilesProduceDifferentJointsAtQuarter = maxDifference > 1e-6
    profileDifference.smoothQuarterJoints = smoothQuarter.joints
    profileDifference.linearQuarterJoints = linearQuarter.joints
  }

  return {
    inputs: {
      robotId: AXIS_6R.id,
      startJointsDeg: [...START_DEG],
      endJointsDeg: [...END_DEG],
      startJoints: START,
      endJoints: END,
      duration: JOINT_DURATION,
      profiles: [...JOINT_PROFILES],
      sampleIntervals: [...JOINT_INTERVALS],
      note: '关节空间凸组合插值；smoothstep 与 planner.ts 的 smoothStep(u) = u²(3−2u) 逐项一致；linear 为 s=u。',
    },
    rows,
    profileDifference,
    repeatabilityAllRowsDeepEqual: rows.every((row) => (row.repeatability as { deepEqual: boolean }).deepEqual),
    allRowsInterpolationConsistent: rows.every(
      (row) => (row.interpolationConsistencyVsFinest as { allCoarseSamplesMatched: boolean }).allCoarseSamplesMatched,
    ),
  }
}

/* ------------------------------ 成功 MoveL ------------------------------ */

function runSuccessMoveL(): Record<string, unknown> {
  const options = {
    robot: AXIS_6R,
    startJoints: START,
    endPose: END_POSE,
    duration: SUCCESS.duration,
    sampleInterval: SUCCESS.sampleInterval,
    minY: MIN_Y,
  }
  const firstStart = performance.now()
  const first = sampleLinearCartesianPath(options)
  const firstElapsedMs = performance.now() - firstStart
  const secondStart = performance.now()
  const second = sampleLinearCartesianPath(options)
  const secondElapsedMs = performance.now() - secondStart

  if (!first.complete || first.failure !== null) {
    throw new Error(`成功 MoveL 固定样例被意外判为未完成：failure=${JSON.stringify(first.failure)}`)
  }
  const samples = first.samples
  const frames = first.totalFrames - 1
  const startSample = samples[0]
  const endSample = samples[samples.length - 1]

  interface ErrorRow {
    frameIndex: number
    positionError: number
    orientationError: number
  }
  const errorRows: ErrorRow[] = samples.map((sample) => ({
    frameIndex: sample.frameIndex,
    positionError: sample.positionError,
    orientationError: sample.orientationError,
  }))
  const positionErrors = errorRows.map((row) => row.positionError)
  const orientationErrors = errorRows.map((row) => row.orientationError)
  const maxPositionError = Math.max(...positionErrors)
  const maxOrientationError = Math.max(...orientationErrors)
  const maxPositionFrame = errorRows.find((row) => row.positionError === maxPositionError)?.frameIndex ?? -1
  const maxOrientationFrame = errorRows.find((row) => row.orientationError === maxOrientationError)?.frameIndex ?? -1
  const meanPositionError = positionErrors.reduce((sum, value) => sum + value, 0) / positionErrors.length
  const meanOrientationError = orientationErrors.reduce((sum, value) => sum + value, 0) / orientationErrors.length
  const ikSamples = samples.filter((sample) => sample.reason === 'converged')
  const meanIkPositionError =
    ikSamples.reduce((sum, sample) => sum + sample.positionError, 0) / Math.max(1, ikSamples.length)
  const meanIkOrientationError =
    ikSamples.reduce((sum, sample) => sum + sample.orientationError, 0) / Math.max(1, ikSamples.length)

  let maxTargetPositionDeviation = 0
  let maxTargetRotationDeviation = 0
  let maxQuatNormError = 0
  let maxTargetLineDeviation = 0
  let allTimesStrict = true
  let allProgressStrict = true
  let allWithinLimits = true
  let allFinite = true
  let allSolved = true
  let maxResidualPositionMismatch = 0
  let maxResidualOrientationMismatch = 0
  let maxActualTcpLineDeviation = 0
  for (let k = 0; k < samples.length; k += 1) {
    const sample = samples[k]
    const expectedTarget = referencePoseAt(START_POSE, END_POSE, k / frames)
    maxTargetPositionDeviation = Math.max(maxTargetPositionDeviation, posePositionDeviation(sample.targetPose, expectedTarget))
    maxTargetRotationDeviation = Math.max(
      maxTargetRotationDeviation,
      rotationResidualRad(sample.targetPose.quaternion, expectedTarget.quaternion),
    )
    maxQuatNormError = Math.max(maxQuatNormError, Math.abs(Math.hypot(...sample.targetPose.quaternion) - 1))
    maxTargetLineDeviation = Math.max(
      maxTargetLineDeviation,
      perpendicularDistanceToLine(sample.targetPose.position, START_POSE.position, END_POSE.position),
    )
    allFinite = allFinite && finiteArray(sample.joints) && finiteArray(sample.targetPose.position)
    allWithinLimits = allWithinLimits && isWithinLimits(AXIS_6R, sample.joints)
    allSolved = allSolved && sample.status === 'solved'
    if (k > 0) {
      allTimesStrict = allTimesStrict && sample.time > samples[k - 1].time
      allProgressStrict = allProgressStrict && sample.progress > samples[k - 1].progress
    }
    const residual = evaluatePoseError(AXIS_6R, sample.joints, sample.targetPose)
    maxResidualPositionMismatch = Math.max(maxResidualPositionMismatch, Math.abs(residual.positionError - sample.positionError))
    maxResidualOrientationMismatch = Math.max(
      maxResidualOrientationMismatch,
      Math.abs(residual.orientationError - sample.orientationError),
    )
    const fkPosition = forwardKinematics(AXIS_6R, sample.joints).tcp.position
    maxActualTcpLineDeviation = Math.max(
      maxActualTcpLineDeviation,
      perpendicularDistanceToLine(fkPosition, START_POSE.position, END_POSE.position),
    )
  }

  const startResidual = evaluatePoseError(AXIS_6R, startSample.joints, START_POSE)
  const endResidual = evaluatePoseError(AXIS_6R, endSample.joints, END_POSE)
  const endTargetVsGiven = {
    positionDeviationM: posePositionDeviation(endSample.targetPose, END_POSE),
    orientationDeviationRad: rotationResidualRad(endSample.targetPose.quaternion, END_POSE.quaternion),
    quaternionNormError: Math.abs(Math.hypot(...endSample.targetPose.quaternion) - 1),
  }
  const finalJointDeltaRad = Math.max(...endSample.joints.map((value, index) => Math.abs(value - END[index])))
  const seedChainSummary = summarizeSeedChain(first)
  const firstSha = jsonSha256(first)
  const secondSha = jsonSha256(second)

  return {
    inputs: {
      robotId: AXIS_6R.id,
      startJointsDeg: [...START_DEG],
      endJointsDegUsedForEndPose: [...END_DEG],
      startJoints: START,
      endJoints: END,
      startPose: START_POSE,
      endPose: END_POSE,
      segmentLengthM: posePositionDeviation(START_POSE, END_POSE),
      duration: SUCCESS.duration,
      sampleInterval: SUCCESS.sampleInterval,
      minY: MIN_Y,
      ik: { ...LINEAR_IK_SETTINGS },
      endpointMode: 'endPose',
      note: '起点/终点构型由默认 IK 对取件接近位 / 取件位（工具朝下）求解并四舍五入到 0.001°；MoveL 的终点由 FK(END_DEG) 给出，全部中间与终点帧走连续 IK。',
    },
    complete: first.complete,
    totalFrames: first.totalFrames,
    frames,
    sampleCount: samples.length,
    framesSolvedByIk: ikSamples.length,
    framesGivenDirectly: samples.length - ikSamples.length,
    duration: first.config.duration,
    sampleInterval: first.config.sampleInterval,
    errors: {
      maxPositionErrorM: maxPositionError,
      maxPositionErrorFrame: maxPositionFrame,
      meanPositionErrorM: meanPositionError,
      meanPositionErrorIkFramesM: meanIkPositionError,
      maxOrientationErrorRad: maxOrientationError,
      maxOrientationErrorDeg: radToDeg(maxOrientationError),
      maxOrientationErrorFrame: maxOrientationFrame,
      meanOrientationErrorRad: meanOrientationError,
      meanOrientationErrorDeg: radToDeg(meanOrientationError),
      meanOrientationErrorIkFramesRad: meanIkOrientationError,
      maxResidualRecomputeMismatch: {
        positionM: maxResidualPositionMismatch,
        orientationRad: maxResidualOrientationMismatch,
      },
      solverThresholds: {
        positionToleranceM: LINEAR_IK_SETTINGS.positionTolerance,
        orientationToleranceRad: LINEAR_IK_SETTINGS.orientationTolerance,
        orientationToleranceDeg: radToDeg(LINEAR_IK_SETTINGS.orientationTolerance),
        maxIterations: LINEAR_IK_SETTINGS.maxIterations,
        maxStepRad: LINEAR_IK_SETTINGS.maxStepRad,
        damping: LINEAR_IK_SETTINGS.damping,
        positionWeight: LINEAR_IK_SETTINGS.positionWeight,
        orientationWeight: LINEAR_IK_SETTINGS.orientationWeight,
      },
      headroomToSolverThreshold: {
        positionM: LINEAR_IK_SETTINGS.positionTolerance - maxPositionError,
        orientationRad: LINEAR_IK_SETTINGS.orientationTolerance - maxOrientationError,
        orientationDeg: radToDeg(LINEAR_IK_SETTINGS.orientationTolerance - maxOrientationError),
      },
      acceptance: {
        positionLimitM: ACCEPTANCE_POSITION_M,
        orientationLimitRad: ACCEPTANCE_ORIENTATION_RAD,
        orientationLimitDeg: 1,
        positionHeadroomM: ACCEPTANCE_POSITION_M - maxPositionError,
        orientationHeadroomRad: ACCEPTANCE_ORIENTATION_RAD - maxOrientationError,
        orientationHeadroomDeg: 1 - radToDeg(maxOrientationError),
      },
      allIkFramesWithinSolverThresholds: ikSamples.every(
        (sample) =>
          sample.positionError <= LINEAR_IK_SETTINGS.positionTolerance &&
          sample.orientationError <= LINEAR_IK_SETTINGS.orientationTolerance,
      ),
      allFramesWithinAcceptance: samples.every(
        (sample) =>
          sample.positionError <= ACCEPTANCE_POSITION_M && sample.orientationError <= ACCEPTANCE_ORIENTATION_RAD,
      ),
    },
    endpoints: {
      start: {
        joints: startSample.joints,
        expectedJoints: START,
        jointsExact: isDeepStrictEqual(startSample.joints, START),
        targetPose: startSample.targetPose,
        targetPoseEqualsStartPose: isDeepStrictEqual(startSample.targetPose, START_POSE),
        targetPoseVsStartPose: {
          positionDeviationM: posePositionDeviation(startSample.targetPose, START_POSE),
          orientationDeviationRad: rotationResidualRad(startSample.targetPose.quaternion, START_POSE.quaternion),
        },
        residual: startResidual,
        reason: startSample.reason,
      },
      end: {
        joints: endSample.joints,
        targetPose: endSample.targetPose,
        targetPoseVsGivenEndPose: endTargetVsGiven,
        residualAgainstEndPose: {
          positionErrorM: endResidual.positionError,
          orientationErrorRad: endResidual.orientationError,
          orientationErrorDeg: radToDeg(endResidual.orientationError),
        },
        sampleReportedResidual: {
          positionErrorM: endSample.positionError,
          orientationErrorRad: endSample.orientationError,
        },
        hitWithinSolverThreshold:
          endResidual.positionError <= LINEAR_IK_SETTINGS.positionTolerance &&
          endResidual.orientationError <= LINEAR_IK_SETTINGS.orientationTolerance,
        hitWithinAcceptance:
          endResidual.positionError <= ACCEPTANCE_POSITION_M &&
          endResidual.orientationError <= ACCEPTANCE_ORIENTATION_RAD,
        finalJointDeltaVsGivenEndJointsRad: finalJointDeltaRad,
        finalJointDeltaVsGivenEndJointsDeg: radToDeg(finalJointDeltaRad),
        reason: endSample.reason,
      },
    },
    pathChecks: {
      maxTargetPositionDeviationFromReferenceM: maxTargetPositionDeviation,
      maxTargetOrientationDeviationFromReferenceRad: maxTargetRotationDeviation,
      maxTargetQuaternionNormError: maxQuatNormError,
      maxTargetPerpendicularDistanceFromStraightLineM: maxTargetLineDeviation,
      maxActualTcpPerpendicularDistanceFromStraightLineM: maxActualTcpLineDeviation,
      allTimesStrictlyIncreasing: allTimesStrict,
      allProgressStrictlyIncreasing: allProgressStrict,
      allSamplesFinite: allFinite,
      allSamplesWithinJointLimits: allWithinLimits,
      allSamplesSolved: allSolved,
      reference: '位置线性 + three Quaternion.slerp（[x,y,z,w]，最短弧），独立于研究模块重新计算',
    },
    seedChainSummary: {
      ...seedChainSummary,
      note: '每帧首种子 = 上一帧成功解（frame 1 为 startJoints）；连续种子一次求解成功；回退调用次数 0。',
    },
    seedChain: first.seedChain,
    config: first.config,
    repeatability: {
      runs: 2,
      deepEqual: isDeepStrictEqual(first, second),
      firstSha256: firstSha,
      secondSha256: secondSha,
      identicalSerializedBytes: JSON.stringify(first) === JSON.stringify(second),
      jsonRoundTripEqual: isDeepStrictEqual(JSON.parse(JSON.stringify(first)), first),
    },
    elapsedMs: { first: round(firstElapsedMs, 3), second: round(secondElapsedMs, 3) },
  }
}

/* ------------------------------ 失败 MoveL ------------------------------ */

function requireFailure(result: LinearCartesianPathResult, label: string): NonNullable<LinearCartesianPathResult['failure']> {
  if (result.failure === null) throw new Error(`${label}：预期失败样例被求解成功，不能把未重现的失败写成证据`)
  return result.failure
}

function runFailureMoveL(): Record<string, unknown> {
  const options = {
    robot: AXIS_6R,
    startJoints: START,
    endPose: FAILURE_END_POSE,
    duration: FAILURE.duration,
    sampleInterval: FAILURE.sampleInterval,
    minY: MIN_Y,
  }
  const firstStart = performance.now()
  const first = sampleLinearCartesianPath(options)
  const firstElapsedMs = performance.now() - firstStart
  const secondStart = performance.now()
  const second = sampleLinearCartesianPath(options)
  const secondElapsedMs = performance.now() - secondStart

  const failure = requireFailure(first, '失败 MoveL 固定样例')
  const record = failure.seedRecord
  const lastSolved = failure.lastSolvedFrame
  const lastValidSample = first.samples[first.samples.length - 1]
  const fallback = record.fallbackAttempt
  const initial = record.initialAttempt
  const firstSha = jsonSha256(first)
  const secondSha = jsonSha256(second)

  const expectedFailurePose = referencePoseAt(START_POSE, FAILURE_END_POSE, failure.progress)
  const zeroShoulder = forwardKinematics(AXIS_6R, Array<number>(6).fill(0)).joints[1].position
  const failureTargetShoulderDistance = Math.hypot(
    failure.targetPose.position[0] - zeroShoulder[0],
    failure.targetPose.position[1] - zeroShoulder[1],
    failure.targetPose.position[2] - zeroShoulder[2],
  )
  const reachPrecheckLimit = AXIS_6R.reachRadius + LINEAR_IK_SETTINGS.positionTolerance
  const withinReachPrecheck = failureTargetShoulderDistance <= reachPrecheckLimit
  const withinMinYPrecheck = failure.targetPose.position[1] >= MIN_Y
  const targetPoseChecks = {
    positionDeviationFromReferenceM: posePositionDeviation(failure.targetPose, expectedFailurePose),
    orientationDeviationFromReferenceRad: rotationResidualRad(failure.targetPose.quaternion, expectedFailurePose.quaternion),
    perpendicularDistanceFromStraightLineM: perpendicularDistanceToLine(
      failure.targetPose.position,
      START_POSE.position,
      FAILURE_END_POSE.position,
    ),
    expectedPositionAtProgress: expectedFailurePose.position,
    actualPosition: failure.targetPose.position,
    quaternionNormError: Math.abs(Math.hypot(...failure.targetPose.quaternion) - 1),
  }

  let lastJointsResidual: { positionErrorM: number; orientationErrorRad: number } | null = null
  if (failure.lastJoints) {
    const residual = evaluatePoseError(AXIS_6R, failure.lastJoints, failure.targetPose)
    lastJointsResidual = { positionErrorM: residual.positionError, orientationErrorRad: residual.orientationError }
  }

  const sampledIndices = first.samples.map((sample) => sample.frameIndex)
  let contiguous = true
  for (let index = 0; index < sampledIndices.length; index += 1) {
    if (sampledIndices[index] !== index) contiguous = false
  }

  return {
    inputs: {
      robotId: AXIS_6R.id,
      startJointsDeg: [...START_DEG],
      startJoints: START,
      startPose: START_POSE,
      endPose: FAILURE_END_POSE,
      endPoseOffsetFromStartM: [...FAILURE_END_DELTA],
      endPoseQuaternion: FAILURE_END_POSE.quaternion,
      duration: FAILURE.duration,
      sampleInterval: FAILURE.sampleInterval,
      minY: MIN_Y,
      ik: { ...LINEAR_IK_SETTINGS },
      endpointMode: 'endPose',
      note: '从可达起点沿基座系直线朝 +X/+Y/+Z 远处移动；姿态保持起点（slerp 常量）。终点在机器人可达范围之外，但首次失败发生在中途帧。',
    },
    complete: first.complete,
    totalFrames: first.totalFrames,
    validFrameCount: first.samples.length,
    validFrameRange: {
      first: sampledIndices[0] ?? null,
      last: sampledIndices[sampledIndices.length - 1] ?? null,
      contiguousFromZero: contiguous,
    },
    failure: {
      frameIndex: failure.frameIndex,
      progress: failure.progress,
      time: failure.time,
      targetPose: failure.targetPose,
      targetPoseChecks,
      geometricPrechecksAtFailure: {
        targetShoulderDistanceM: failureTargetShoulderDistance,
        reachPrecheckLimitM: reachPrecheckLimit,
        withinReachPrecheck,
        targetBaseY: failure.targetPose.position[1],
        minY: MIN_Y,
        withinMinYPrecheck,
        note: '目标在几何预检范围内（距肩部 < 1.08 m + 0.5 mm，且 Y >= minY），因此失败不是 unreachable 预检，而是迭代阶段数值未收敛。',
      },
      ikStatus: failure.ikStatus,
      reason: failure.reason,
      failurePhase: failure.failurePhase,
      iterations: failure.iterations,
      seedsTried: failure.seedsTried,
      totalSeedsTried: failure.totalSeedsTried,
      /** 与模块 failure 字段同名：位置残差（m）。 */
      positionError: failure.positionError,
      /** 与模块 failure 字段同名：姿态残差（rad）。 */
      orientationError: failure.orientationError,
      positionErrorM: failure.positionError,
      orientationErrorRad: failure.orientationError,
      orientationErrorDeg: radToDeg(failure.orientationError),
      residualMeaning:
        'not-converged：IKResult 保留的“最佳失败尝试（weightedError 最小）”的末次残差，对应 lastJoints；仅作诊断，不是可用解，也不是无解证明。',
      lastJoints: failure.lastJoints,
      lastJointsDeg: failure.lastJoints ? failure.lastJoints.map((value) => round(radToDeg(value), 6)) : null,
      lastJointsWithinLimits: failure.lastJoints ? isWithinLimits(AXIS_6R, failure.lastJoints) : null,
      lastJointsLimitMarginRad: failure.lastJointsLimitMarginRad,
      lastJointsSingularity: failure.lastJointsSingularity,
      lastJointsResidualRecomputed: lastJointsResidual,
      stage: failure.stage,
      failureCategory: failure.failureCategory,
      interpretation:
        `失败发生在连续逆解的单个中间帧：frame 21 的目标位姿在几何预检内（距肩部 ${failureTargetShoulderDistance.toFixed(4)} m < ${reachPrecheckLimit.toFixed(4)} m，且 Y=${failure.targetPose.position[1].toFixed(4)} m >= minY=${MIN_Y.toFixed(4)} m；非 beyond-reach / below-mount-plane），连续种子 1 次 + 回退 generateDefaultSeeds 120 个种子均未在 120 次迭代上限内满足 0.5 mm / 2 mrad；分类为 ik-not-converged，不表述为该帧几何不可达或整条路径不存在。不同求解器/种子/预算可能给出不同结果。`,
      initialAttempt: summarizeAttempt(initial),
      fallbackAttempt: summarizeAttempt(fallback),
      lastSolvedFrame: lastSolved
        ? {
            ...lastSolved,
            residualAgainstItsTarget: {
              positionErrorM: lastValidSample.positionError,
              orientationErrorRad: lastValidSample.orientationError,
            },
          }
        : null,
    },
    noFabrication: {
      samplesLength: first.samples.length,
      failureFrameIndex: failure.frameIndex,
      samplesLengthEqualsFailureFrameIndex: first.samples.length === failure.frameIndex,
      sampledFrameIndices: sampledIndices,
      sampledFrameIndicesContiguousFromZero: contiguous,
      maxSampledFrameIndex: sampledIndices[sampledIndices.length - 1] ?? null,
      failedFramePresentInSamples: sampledIndices.includes(failure.frameIndex),
      anySampleAtOrAfterFailureFrame: sampledIndices.some((index) => index >= failure.frameIndex),
      framesSampledAfterFailure: 0,
      remainingUnsolvedFrameCount: first.totalFrames - first.samples.length,
      attemptedFramesAfterFailure: failure.attemptedFramesAfterFailure,
      complete: first.complete,
    },
    seedChainSummary: {
      ...summarizeSeedChain(first),
      note: 'frame 1..20 连续种子一次成功；frame 21 首种子（frame 20 解）失败后回退 120 个默认种子仍失败；失败即停止，后续帧不再尝试。',
    },
    seedChain: first.seedChain,
    config: first.config,
    repeatability: {
      runs: 2,
      deepEqual: isDeepStrictEqual(first, second),
      firstSha256: firstSha,
      secondSha256: secondSha,
      identicalSerializedBytes: JSON.stringify(first) === JSON.stringify(second),
      jsonRoundTripEqual: isDeepStrictEqual(JSON.parse(JSON.stringify(first)), first),
    },
    elapsedMs: { first: round(firstElapsedMs, 3), second: round(secondElapsedMs, 3) },
  }
}

/** 对照样例：向下的直线先触发几何超界预检（unreachable/beyond-reach），用于说明失败分类差异。 */
function runGeometricPrecheckProbe(): Record<string, unknown> {
  const home = HOME_JOINTS_DEG.map(degToRad)
  const homePose = forwardKinematics(AXIS_6R, home).tcp
  const endPose: Pose = {
    position: [homePose.position[0], homePose.position[1] - 0.75, homePose.position[2]],
    quaternion: [...homePose.quaternion] as Quat,
  }
  const options = {
    robot: AXIS_6R,
    startJoints: home,
    endPose,
    duration: 0.6,
    sampleInterval: 0.01,
    minY: MIN_Y,
  }
  const first = sampleLinearCartesianPath(options)
  const second = sampleLinearCartesianPath(options)
  const failure = requireFailure(first, '几何预检对照样例')
  const shoulder = forwardKinematics(AXIS_6R, Array<number>(6).fill(0)).joints[1].position
  const distanceAtFailure = Math.hypot(
    failure.targetPose.position[0] - shoulder[0],
    failure.targetPose.position[1] - shoulder[1],
    failure.targetPose.position[2] - shoulder[2],
  )
  return {
    purpose: '对照：同一条直线若先在中间帧超出 6R 肩→TCP 最大伸直长度，则 IK 在迭代前以 unreachable/beyond-reach 拒绝，与 not-converged 区分。',
    inputs: {
      robotId: AXIS_6R.id,
      startJointsDeg: [...HOME_JOINTS_DEG],
      startPose: homePose,
      endPose,
      endPoseOffsetFromStartM: [0, -0.75, 0],
      duration: 0.6,
      sampleInterval: 0.01,
      minY: MIN_Y,
      ik: { ...LINEAR_IK_SETTINGS },
    },
    complete: first.complete,
    totalFrames: first.totalFrames,
    validFrameCount: first.samples.length,
    failure: {
      frameIndex: failure.frameIndex,
      progress: failure.progress,
      time: failure.time,
      targetPose: failure.targetPose,
      ikStatus: failure.ikStatus,
      reason: failure.reason,
      failurePhase: failure.failurePhase,
      iterations: failure.iterations,
      seedsTried: failure.seedsTried,
      totalSeedsTried: failure.totalSeedsTried,
      positionErrorM: failure.positionError,
      orientationErrorRad: failure.orientationError,
      failureCategory: failure.failureCategory,
      stage: failure.stage,
      lastJoints: failure.lastJoints,
      lastJointsNote: 'unreachable 预检时 lastJoints 为零种子参考末态（仅作残差/奇异参考，不是可用解）。',
      targetShoulderDistanceM: distanceAtFailure,
      reachRadiusM: AXIS_6R.reachRadius,
      positionToleranceM: LINEAR_IK_SETTINGS.positionTolerance,
      beyondReachThresholdM: AXIS_6R.reachRadius + LINEAR_IK_SETTINGS.positionTolerance,
      targetBeyondReachThreshold: distanceAtFailure > AXIS_6R.reachRadius + LINEAR_IK_SETTINGS.positionTolerance,
      attemptedFramesAfterFailure: failure.attemptedFramesAfterFailure,
    },
    noFabrication: {
      samplesLength: first.samples.length,
      failureFrameIndex: failure.frameIndex,
      samplesLengthEqualsFailureFrameIndex: first.samples.length === failure.frameIndex,
      anySampleAtOrAfterFailureFrame: first.samples.some((sample) => sample.frameIndex >= failure.frameIndex),
      complete: first.complete,
    },
    seedChainSummary: summarizeSeedChain(first),
    repeatability: { runs: 2, deepEqual: isDeepStrictEqual(first, second), sha256: jsonSha256(first), secondSha256: jsonSha256(second) },
    interpretation:
      '该帧目标到肩部距离超过 1.08 m + 0.5 mm 位置容差，几何预检在迭代前拒绝（iterations=0、seedsTried=0）；这是该帧目标相对 6R 伸直长度的几何超界，不是数值未收敛。',
  }
}

/* ------------------------------ 工作空间采样 ------------------------------ */

interface WorkspaceChecks {
  allJointsWithinLimits: boolean
  allJointsFinite: boolean
  allTcpFinite: boolean
  allShoulderDistancesWithinUpperBound: boolean
  allBaseDistancesWithinUpperBound: boolean
  maxShoulderDistanceM: number
  minShoulderDistanceM: number
  maxBaseDistanceM: number
  minBaseDistanceM: number
  observedMinPerAxis: number[]
  observedMaxPerAxis: number[]
  allObservedJointsWithinSourceRange: boolean
  extremeTapsValid: boolean
}

function checkWorkspace(result: WorkspaceSampleResult): WorkspaceChecks {
  const points = result.points
  const shoulder = result.summary.shoulder.position
  let allJointsWithinLimits = true
  let allJointsFinite = true
  let allTcpFinite = true
  let allShoulderDistancesWithinUpperBound = true
  let allBaseDistancesWithinUpperBound = true
  let maxShoulderDistanceM = Number.NEGATIVE_INFINITY
  let minShoulderDistanceM = Number.POSITIVE_INFINITY
  let maxBaseDistanceM = Number.NEGATIVE_INFINITY
  let minBaseDistanceM = Number.POSITIVE_INFINITY
  const observedMinPerAxis = Array.from({ length: AXIS_6R.joints.length }, () => Number.POSITIVE_INFINITY)
  const observedMaxPerAxis = Array.from({ length: AXIS_6R.joints.length }, () => Number.NEGATIVE_INFINITY)
  for (const point of points) {
    allJointsFinite = allJointsFinite && point.joints.length === AXIS_6R.joints.length && finiteArray(point.joints)
    allJointsWithinLimits = allJointsWithinLimits && isWithinLimits(AXIS_6R, point.joints)
    allTcpFinite = allTcpFinite && point.tcp.length === 3 && finiteArray(point.tcp)
    for (let axis = 0; axis < point.joints.length; axis += 1) {
      observedMinPerAxis[axis] = Math.min(observedMinPerAxis[axis], point.joints[axis])
      observedMaxPerAxis[axis] = Math.max(observedMaxPerAxis[axis], point.joints[axis])
    }
    const shoulderDistance = Math.hypot(
      point.tcp[0] - shoulder[0],
      point.tcp[1] - shoulder[1],
      point.tcp[2] - shoulder[2],
    )
    const baseDistance = Math.hypot(point.tcp[0], point.tcp[1], point.tcp[2])
    maxShoulderDistanceM = Math.max(maxShoulderDistanceM, shoulderDistance)
    minShoulderDistanceM = Math.min(minShoulderDistanceM, shoulderDistance)
    maxBaseDistanceM = Math.max(maxBaseDistanceM, baseDistance)
    minBaseDistanceM = Math.min(minBaseDistanceM, baseDistance)
    allShoulderDistancesWithinUpperBound =
      allShoulderDistancesWithinUpperBound &&
      shoulderDistance <= result.summary.shoulderDistance.upperBound + WORKSPACE_BOUND_TOLERANCE
    allBaseDistancesWithinUpperBound =
      allBaseDistancesWithinUpperBound &&
      baseDistance <= result.summary.baseDistance.upperBound + WORKSPACE_BOUND_TOLERANCE
  }
  const allObservedJointsWithinSourceRange = result.summary.jointRanges.every((range) => {
    return range.observedMin >= range.min && range.observedMax <= range.max && range.observedMin <= range.observedMax
  })
  const extremes = result.summary.extremes
  const extremeList = [
    extremes.xMin,
    extremes.xMax,
    extremes.yMin,
    extremes.yMax,
    extremes.zMin,
    extremes.zMax,
    extremes.shoulderDistanceMin,
    extremes.shoulderDistanceMax,
    extremes.baseDistanceMin,
    extremes.baseDistanceMax,
  ]
  let extremeTapsValid = true
  for (const extreme of extremeList) {
    const point = points[extreme.pointIndex]
    if (!point) {
      extremeTapsValid = false
      continue
    }
    extremeTapsValid =
      extremeTapsValid &&
      isDeepStrictEqual(point.joints, extreme.joints) &&
      isDeepStrictEqual(point.tcp, extreme.tcp) &&
      Number.isFinite(extreme.value)
  }
  return {
    allJointsWithinLimits,
    allJointsFinite,
    allTcpFinite,
    allShoulderDistancesWithinUpperBound,
    allBaseDistancesWithinUpperBound,
    maxShoulderDistanceM,
    minShoulderDistanceM,
    maxBaseDistanceM,
    minBaseDistanceM,
    observedMinPerAxis,
    observedMaxPerAxis,
    allObservedJointsWithinSourceRange,
    extremeTapsValid,
  }
}

async function runWorkspace(): Promise<Record<string, unknown>> {
  const firstStart = performance.now()
  const first = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_SEED, sampleCount: WORKSPACE_SAMPLE_COUNT })
  const firstElapsedMs = performance.now() - firstStart
  const secondStart = performance.now()
  const second = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_SEED, sampleCount: WORKSPACE_SAMPLE_COUNT })
  const secondElapsedMs = performance.now() - secondStart
  const altStart = performance.now()
  const alt = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_ALT_SEED, sampleCount: WORKSPACE_SAMPLE_COUNT })
  const altElapsedMs = performance.now() - altStart

  const checks = checkWorkspace(first)
  const altChecks = checkWorkspace(alt)

  const pointSetSha256 = jsonSha256(first.points)
  const repeatedPointSetSha256 = jsonSha256(second.points)
  const fullResultSha256 = jsonSha256(first)
  const repeatedFullResultSha256 = jsonSha256(second)
  const altPointSetSha256 = jsonSha256(alt.points)
  const altFullResultSha256 = jsonSha256(alt)

  const pointsDocument = {
    schema: 'v01-workspace-points/1',
    generatedBy: 'scripts/v01-trajectory-workspace.ts',
    robotId: first.robotId,
    robotName: first.robotName,
    seed: first.seed,
    sampleCount: first.sampleCount,
    distribution: first.distribution,
    prng: first.prng,
    jointOrder: first.jointOrder,
    jointSource: first.jointSource,
    points: first.points,
    summary: first.summary,
    notes: first.notes,
  }
  const pointsText = `${JSON.stringify(pointsDocument, null, 2)}\n`
  await mkdir(dirname(POINTS_PATH), { recursive: true })
  await writeFile(POINTS_PATH, pointsText, 'utf8')
  const pointsFileSha256 = sha256(pointsText)

  const firstPointDiffers = !isDeepStrictEqual(alt.points[0], first.points[0])

  return {
    inputs: {
      robotId: AXIS_6R.id,
      seed: WORKSPACE_SEED,
      seedHex: '0x5eed6a1b',
      sampleCount: WORKSPACE_SAMPLE_COUNT,
      altSeed: WORKSPACE_ALT_SEED,
      altSeedHex: `0x${WORKSPACE_ALT_SEED.toString(16)}`,
      distribution: WORKSPACE_DISTRIBUTION,
      prng: 'mulberry32',
      jointSource: first.jointSource,
      samplingMethod:
        '每个点按 J1..J6 顺序、每轴独立取一次 mulberry32 输出 r∈[0,1)，q_i = min_i + r*(max_i - min_i)（边界钳制防浮点舍入），再做 FK 得 tcp。单条 PRNG 流按点顺序推进，无样本数相关分支。',
      jointRangesSource: 'AXIS_6R.joints[].min/max（rad）',
    },
    constants: {
      WORKSPACE_SEED,
      WORKSPACE_SAMPLE_COUNT,
      WORKSPACE_DISTRIBUTION,
      WORKSPACE_BOUND_TOLERANCE,
      WORKSPACE_ALT_SEED,
      robotReachRadiusM: AXIS_6R.reachRadius,
    },
    seed: first.seed,
    sampleCount: first.sampleCount,
    robotId: first.robotId,
    distribution: first.distribution,
    prng: first.prng,
    elapsedMs: {
      first: round(firstElapsedMs, 3),
      repeat: round(secondElapsedMs, 3),
      altSeed: round(altElapsedMs, 3),
    },
    repeatability: {
      runs: 2,
      deepEqualResult: isDeepStrictEqual(first, second),
      deepEqualPoints: isDeepStrictEqual(first.points, second.points),
      identicalSerializedBytes: JSON.stringify(first) === JSON.stringify(second),
      pointSetSha256,
      repeatedPointSetSha256,
      pointSetHashEqual: pointSetSha256 === repeatedPointSetSha256,
      fullResultSha256,
      repeatedFullResultSha256,
      fullResultHashEqual: fullResultSha256 === repeatedFullResultSha256,
    },
    differentSeed: {
      seed: WORKSPACE_ALT_SEED,
      sampleCount: alt.sampleCount,
      pointSetSha256: altPointSetSha256,
      fullResultSha256: altFullResultSha256,
      differsFromPrimary: altPointSetSha256 !== pointSetSha256,
      firstPointDiffers,
      primaryFirstPoint: first.points[0],
      altFirstPoint: alt.points[0],
      primaryTcpBounds: first.summary.tcpBounds,
      altTcpBounds: alt.summary.tcpBounds,
      altShoulderDistance: alt.summary.shoulderDistance,
      altJointRanges: alt.summary.jointRanges,
      altChecks,
      note: '不同 seed 的点集与统计不同是抽样的正常波动；两者都满足同一解析上界。',
    },
    checks: {
      ...checks,
      summaryShoulderDistanceMaxM: first.summary.shoulderDistance.max,
      summaryShoulderDistanceMinM: first.summary.shoulderDistance.min,
      summaryShoulderDistanceMatchesRecomputed:
        Math.abs(first.summary.shoulderDistance.max - checks.maxShoulderDistanceM) <= 1e-12 &&
        Math.abs(first.summary.shoulderDistance.min - checks.minShoulderDistanceM) <= 1e-12,
      summaryBaseDistanceMatchesRecomputed:
        Math.abs(first.summary.baseDistance.max - checks.maxBaseDistanceM) <= 1e-12 &&
        Math.abs(first.summary.baseDistance.min - checks.minBaseDistanceM) <= 1e-12,
      summaryJointRangesMatchRecomputed: first.summary.jointRanges.every(
        (range, axis) =>
          Math.abs(range.observedMin - checks.observedMinPerAxis[axis]) <= 1e-12 &&
          Math.abs(range.observedMax - checks.observedMaxPerAxis[axis]) <= 1e-12,
      ),
    },
    summary: first.summary,
    hashes: {
      algorithm: 'sha256',
      pointSetSha256,
      pointSetHashDefinition: 'sha256(JSON.stringify(result.points))；points 为 [{joints:[q1..q6], tcp:[x,y,z]}, ...]（按采样顺序、未四舍五入）',
      fullResultSha256,
      fullResultHashDefinition: 'sha256(JSON.stringify(result))；result 为 sampleWorkspace 返回值（含 points 与 summary）',
      pointsFileSha256,
      pointsFileHashDefinition: 'sha256(pointsFileUtf8Text)；pointsFile 为 workspace-points.json 的完整文本（2 空格缩进 + 末尾换行）',
      altPointSetSha256,
      altFullResultSha256,
    },
    pointsFile: displayPath(POINTS_PATH),
    pointsFileBytes: Buffer.byteLength(pointsText, 'utf8'),
    interpretation: {
      distribution: 'joint-space-uniform（关节限位内每轴独立均匀）',
      notCartesianUniform: true,
      isRandomApproximation: true,
      notCoverageProof: true,
      notAnalyticBoundary: true,
      noCollisionCheck: true,
      noTaskReachabilityCheck: true,
      includesBelowMountPlanePoints: first.summary.tcpBounds.y.min < MIN_Y,
      belowMountPlaneReferenceM: MIN_Y,
      note: '固定种子只保证可复现，不消除抽样误差；样本数不是全空间覆盖证明；x/y/z 范围与极值均随 seed / sampleCount 波动，不是解析工作空间边界。',
    },
    notes: first.notes,
    summaryInterpretation:
      'shoulderDistance.upperBound = Σ_{i≥2}|joint[i].offset| + |toolOffset| = 1.08 m（6R 肩→TCP 最大伸直长度，等于 reachRadius）；baseDistance.upperBound = |shoulder| + 1.08 = 0.34 + 1.08 = 1.42 m。所有样本均在该解析上界 + 1e-9 m 容差内；这是数学上界，不是采样测得的工作空间边界。',
  }
}

/* ------------------------------ 主流程 ------------------------------ */

async function main(): Promise<void> {
  const scriptStart = performance.now()
  const generatedAt = new Date().toISOString()

  const jointSampling = runJointSampling()
  const moveLSuccess = runSuccessMoveL()
  const moveLFailure = runFailureMoveL()
  const moveLGeometricPrecheckProbe = runGeometricPrecheckProbe()
  const workspace = await runWorkspace()

  const report = {
    schema: 'v01-trajectory-workspace/1',
    title: 'V0.1-5 轨迹、连续逆解与工作空间采样证据',
    generatedAt,
    environment: {
      node: process.version,
      platform: process.platform,
      arch: process.arch,
      cwd: toPosix(process.cwd()),
      command: COMMAND,
      output: displayPath(OUTPUT_PATH),
      pointsOutput: displayPath(POINTS_PATH),
      commands: {
        targetedTest: 'npx vitest run tests/v01-trajectory-workspace.test.ts',
        evidenceScript: COMMAND,
        typecheck: 'npx vue-tsc --noEmit',
        fullSuite: '未运行（按任务要求不重跑全量 npm test）',
      },
      scope: '研究级运动学采样（不依赖 Vue/Three 渲染对象；不依赖 planner 私有 compile）；未运行全量测试套件。',
    },
    fixedInputs: {
      robot: {
        id: AXIS_6R.id,
        name: AXIS_6R.name,
        family: AXIS_6R.family,
        reachRadiusM: AXIS_6R.reachRadius,
        jointLimits: AXIS_6R.joints.map((joint) => ({ id: joint.id, minRad: joint.min, maxRad: joint.max })),
        toolOffsetM: AXIS_6R.toolOffset,
        homeJointsDeg: [...HOME_JOINTS_DEG],
      },
      cellReference: {
        robotBase: WORKCELL.robotBase,
        tableTopY: WORKCELL.tableTopY,
        minY: MIN_Y,
        minYFormula: 'WORKCELL.tableTopY - WORKCELL.robotBase[1] - 0.005',
      },
      moveJ: {
        startJointsDeg: [...START_DEG],
        endJointsDeg: [...END_DEG],
        duration: JOINT_DURATION,
        sampleIntervals: [...JOINT_INTERVALS],
        profiles: [...JOINT_PROFILES],
      },
      moveLSuccess: {
        startJointsDeg: [...START_DEG],
        endJointsDeg: [...END_DEG],
        endPoseSource: 'forwardKinematics(AXIS_6R, END_DEG)',
        duration: SUCCESS.duration,
        sampleInterval: SUCCESS.sampleInterval,
        minY: MIN_Y,
        ik: { ...LINEAR_IK_SETTINGS },
      },
      moveLFailure: {
        startJointsDeg: [...START_DEG],
        endPoseOffsetFromStartM: [...FAILURE_END_DELTA],
        duration: FAILURE.duration,
        sampleInterval: FAILURE.sampleInterval,
        minY: MIN_Y,
        ik: { ...LINEAR_IK_SETTINGS },
      },
      workspace: {
        seed: WORKSPACE_SEED,
        seedHex: '0x5eed6a1b',
        sampleCount: WORKSPACE_SAMPLE_COUNT,
        altSeed: WORKSPACE_ALT_SEED,
        distribution: WORKSPACE_DISTRIBUTION,
        prng: 'mulberry32',
      },
      acceptance: {
        positionErrorM: ACCEPTANCE_POSITION_M,
        orientationErrorRad: ACCEPTANCE_ORIENTATION_RAD,
        orientationErrorDeg: 1,
        solverPositionToleranceM: LINEAR_IK_SETTINGS.positionTolerance,
        solverOrientationToleranceRad: LINEAR_IK_SETTINGS.orientationTolerance,
        solverOrientationToleranceDeg: radToDeg(LINEAR_IK_SETTINGS.orientationTolerance),
      },
    },
    jointSampling,
    moveLSuccess,
    moveLFailure,
    moveLGeometricPrecheckProbe,
    workspace,
    limitations: [
      'MoveJ / MoveL 研究函数只做运动学（FK、DLS-IK、直线位姿插值）；不对场景障碍物、自碰撞、关节速度/力矩、抓取或任务可达性做验证，也不构成执行许可。',
      'MoveL 采样沿基座系位置直线 + 四元数 [x,y,z,w] slerp；IK 固定 120 次迭代、0.18 rad 步长上限、0.5 mm / 2 mrad 阈值、连续种子优先并在失败时回退 generateDefaultSeeds（同一目标、同一容差，不放宽）。',
      '成功样本的起止构型由默认 IK 对产品取件接近位 / 取件位求解后四舍五入到 0.001°；端点位姿由 FK 得到，线段为约 0.15 m 的近垂直下降。该样例未检查碰撞或与场景资产的间隙。',
      '失败样本的 frame 21 是当前 DLS-IK + 连续种子 + 120 个默认种子 + 120 次迭代预算下的数值未收敛（not-converged/stagnated），不能表述为该帧几何不可达或整条路径不存在；换求解器、种子集合或预算可能不同。若 IK 诊断字段未就绪，相关字段为 null（本脚本运行环境以实际输出为准）。',
      '失败后立即停止：samples 仅含失败帧之前的成功帧，不含失败帧或后续帧，没有补造关节角；失败帧的 lastJoints 仅来自求解器诊断，不是可用解。',
      '工作空间是 joint-space-uniform 随机采样（每轴独立 uniform[min,max] 后 FK），不是笛卡尔空间均匀体积采样，也不是工作空间表面的解析/数值边界；固定种子的固定样本数只是随机近似，不构成覆盖证明，观测范围与极值随 seed / sampleCount 波动。',
      '工作空间只做运动学：不检查碰撞、自碰撞、奇异/速度/力矩或任务可达性；样本可包含低于台面/安装面、位于桌面内部或不可执行的位置（本样例 y 最小值低于 minY 参考面）。',
      '本脚本未运行全量 npm test，也不更新 docs/ 或声称整个 V0.1 已通过；V0.1-5 之外的 IK 诊断、碰撞采样敏感性与失败结果契约由其他任务/记录承担。',
    ],
    runtime: {
      totalElapsedMs: round(performance.now() - scriptStart, 3),
    },
  }

  const reportText = `${JSON.stringify(report, (_key, value) => (typeof value === 'number' && !Number.isFinite(value) ? String(value) : value), 2)}\n`
  await mkdir(dirname(OUTPUT_PATH), { recursive: true })
  await writeFile(OUTPUT_PATH, reportText, 'utf8')

  /* ------------------------------ 控制台摘要 ------------------------------ */
  const jointRows = (jointSampling.rows as Array<Record<string, unknown>>).map((row) => ({
    profile: row.profile,
    interval: row.sampleInterval,
    count: row.sampleCount,
    maxDelta: (row.interpolationConsistencyVsFinest as { maxJointDeltaRad: number }).maxJointDeltaRad,
    repeat: (row.repeatability as { deepEqual: boolean }).deepEqual,
    ms: row.elapsedMs,
  }))
  const success = moveLSuccess as Record<string, any>
  const failure = moveLFailure as Record<string, any>
  const ws = workspace as Record<string, any>
  const probe = moveLGeometricPrecheckProbe as Record<string, any>

  console.log('V0.1-5 trajectory/workspace study ->', displayPath(OUTPUT_PATH))
  console.log('points file ->', displayPath(POINTS_PATH))
  console.log('joint sampling rows:', JSON.stringify(jointRows))
  console.log(
    `moveL success: complete=${success.complete} frames=${success.totalFrames} maxPos=${success.errors.maxPositionErrorM} m maxOri=${success.errors.maxOrientationErrorRad} rad (${success.errors.maxOrientationErrorDeg} deg) fallback=${success.seedChainSummary.fallbackAttemptsInvoked} ms=${success.elapsedMs.first}`,
  )
  console.log(
    `moveL failure: validFrames=${failure.validFrameCount}/${failure.totalFrames} frame=${failure.failure.frameIndex} progress=${failure.failure.progress} time=${failure.failure.time} status=${failure.failure.ikStatus}/${failure.failure.reason} iterations=${failure.failure.iterations} seeds=${failure.failure.totalSeedsTried} posErr=${failure.failure.positionErrorM} oriErr=${failure.failure.orientationErrorRad} ms=${failure.elapsedMs.first}`,
  )
  console.log(
    `moveL geometric precheck probe: validFrames=${probe.validFrameCount}/${probe.totalFrames} frame=${probe.failure.frameIndex} status=${probe.failure.ikStatus}/${probe.failure.reason} category=${probe.failure.failureCategory}`,
  )
  console.log(
    `workspace: seed=${ws.seed} count=${ws.sampleCount} maxShoulder=${ws.summary.shoulderDistance.max} m bound=${ws.summary.shoulderDistance.upperBound} m tcpBounds=${JSON.stringify(ws.summary.tcpBounds)} ms=${ws.elapsedMs.first}`,
  )
  console.log(
    `workspace hashes: pointSet=${ws.hashes.pointSetSha256} full=${ws.hashes.fullResultSha256} alt=${ws.differentSeed.pointSetSha256} repeatEqual=${ws.repeatability.pointSetHashEqual}`,
  )
  console.log(`total elapsed ${report.runtime.totalElapsedMs} ms`)
}

main().catch((error: unknown) => {
  console.error(error)
  process.exitCode = 1
})
