import { Matrix4, Quaternion, Vector3 } from 'three'
import type { Pose, Quat, Vec3 } from '../domain/math'
import { clamp, degToRad, vec3Length, wrapAngle } from '../domain/math'
import { clampToLimits, isWithinLimits, type RobotDefinition } from '../domain/robot'
import { quatFromTuple, quatToTuple, vecFromTuple, vecToTuple } from './math'

export interface JointState {
  id: string
  /** 旋转前关节坐标系原点，位于基座系（m）。 */
  position: Vec3
  /** 当前关节轴方向，位于基座系（单位向量）。 */
  axis: Vec3
  /** 旋转前关节坐标系的姿态。 */
  quaternion: Quat
}

export interface ForwardKinematics {
  joints: JointState[]
  tcp: Pose
}

export function rotationMatrixAxis(axis: Vec3, angle: number): Matrix4 {
  return new Matrix4().makeRotationAxis(vecFromTuple(axis).normalize(), angle)
}

/**
 * 逐节累乘：F_i = F_{i-1} · T(offset_i) · R(axis_i, q_i)，最后乘工具固定平移。
 * 不读取任何渲染对象或 Vue 状态。
 */
export function forwardKinematics(robot: RobotDefinition, joints: readonly number[]): ForwardKinematics {
  if (joints.length !== robot.joints.length) {
    throw new Error(`关节角数量应为 ${robot.joints.length}，实际为 ${joints.length}`)
  }

  let frame = new Matrix4()
  const states: JointState[] = []

  robot.joints.forEach((joint, index) => {
    const offsetMatrix = new Matrix4().makeTranslation(joint.offset[0], joint.offset[1], joint.offset[2])
    const jointFrame = frame.clone().multiply(offsetMatrix)
    const origin = new Vector3(0, 0, 0).applyMatrix4(jointFrame)
    const axis = vecFromTuple(joint.axis).normalize().transformDirection(jointFrame)
    const quaternion = new Quaternion().setFromRotationMatrix(jointFrame)
    states.push({
      id: joint.id,
      position: vecToTuple(origin),
      axis: vecToTuple(axis),
      quaternion: quatToTuple(quaternion),
    })
    const angle = joints[index] ?? 0
    const localAxis = vecFromTuple(joint.axis).normalize()
    frame = jointFrame.multiply(new Matrix4().makeRotationAxis(localAxis, angle))
  })

  const tcpFrame = frame.multiply(
    new Matrix4().makeTranslation(robot.toolOffset[0], robot.toolOffset[1], robot.toolOffset[2]),
  )
  const tcp = {
    position: vecToTuple(new Vector3(0, 0, 0).applyMatrix4(tcpFrame)),
    quaternion: quatToTuple(new Quaternion().setFromRotationMatrix(tcpFrame)),
  }
  return { joints: states, tcp }
}

/** 世界系旋转向量：将当前姿态转到目标姿态的最短旋转，顺序 [x, y, z]（rad）。 */
export function orientationErrorVector(target: Quat, current: Quat): Vec3 {
  const qTarget = quatFromTuple(target)
  const qCurrent = quatFromTuple(current)
  const delta = qTarget.multiply(qCurrent.invert())
  if (delta.w < 0) delta.set(-delta.x, -delta.y, -delta.z, -delta.w)
  const sinHalf = Math.hypot(delta.x, delta.y, delta.z)
  if (sinHalf < 1e-12) {
    return [2 * delta.x, 2 * delta.y, 2 * delta.z]
  }
  const angle = 2 * Math.atan2(sinHalf, delta.w)
  const scale = angle / sinHalf
  return [delta.x * scale, delta.y * scale, delta.z * scale]
}

/** 几何雅可比：行 0–2 为线速度（m/rad），行 3–5 为角速度（rad/rad），均表达在基座系。 */
export function geometricJacobian(
  robot: RobotDefinition,
  joints: readonly number[],
  fk: ForwardKinematics = forwardKinematics(robot, joints),
): number[][] {
  const jacobian = Array.from({ length: 6 }, () => Array<number>(robot.joints.length).fill(0))
  const tcp = vecFromTuple(fk.tcp.position)
  fk.joints.forEach((jointState, index) => {
    const axis = vecFromTuple(jointState.axis)
    const delta = tcp.clone().sub(vecFromTuple(jointState.position))
    const linear = axis.clone().cross(delta)
    jacobian[0][index] = linear.x
    jacobian[1][index] = linear.y
    jacobian[2][index] = linear.z
    jacobian[3][index] = axis.x
    jacobian[4][index] = axis.y
    jacobian[5][index] = axis.z
  })
  return jacobian
}

export interface IKOptions {
  /** 初始种子；不传时使用围绕目标方位生成的确定性种子集合。 */
  seeds?: readonly (readonly number[])[]
  maxIterations?: number
  damping?: number
  positionTolerance?: number
  orientationTolerance?: number
  maxStepRad?: number
  positionWeight?: number
  orientationWeight?: number
  /** 可选的工作平面下限（基座系 Y，m），用于诊断低于安装面的目标。 */
  minY?: number
}

export type IKStatus = 'solved' | 'unreachable' | 'not-converged'
export type IKReason =
  | 'converged'
  | 'beyond-reach'
  | 'below-mount-plane'
  | 'invalid-target'
  | 'invalid-seed'
  | 'joint-limit'
  | 'stagnated'
  | 'iteration-limit'

export interface IKResult {
  status: IKStatus
  reason: IKReason
  /** 仅 status === 'solved' 时给出，调用方不得在失败时应用候选解。 */
  joints: number[] | null
  iterations: number
  positionError: number
  orientationError: number
  usedSeedIndex: number
  seedsTried: number
}

interface ResolvedOptions {
  seeds: readonly (readonly number[])[] | undefined
  maxIterations: number
  damping: number
  positionTolerance: number
  orientationTolerance: number
  maxStepRad: number
  positionWeight: number
  orientationWeight: number
  minY: number | undefined
}

interface AttemptResult {
  solved: boolean
  reason: IKReason
  joints: number[]
  iterations: number
  positionError: number
  orientationError: number
  weightedError: number
  seedIndex: number
}

const PLANAR_SEEDS_DEG: readonly (readonly [number, number])[] = [
  [-55, 80], [-35, 70], [-35, 35], [-15, 55], [-15, 20], [-55, 35],
  [5, 55], [5, 20], [25, 45], [25, 15], [45, 35], [45, 5],
  [-35, -20], [-15, -30], [5, -25], [25, -25],
  [-65, 95], [-65, 45], [-65, -5], [-65, -55],
  [0, 90], [0, 0], [0, -70], [50, 75], [50, -15], [70, 35], [70, -25],
]

/**
 * 为常见的“工具朝下”任务按目标方位生成种子；其他姿态可由调用方显式传入种子。
 * 全部排序与取值固定，重复执行得到相同结果。
 */
export function generateDefaultSeeds(robot: RobotDefinition, target: Pose): number[][] {
  const [x, , z] = target.position
  const azimuth = Math.atan2(-z, x)
  const candidateAngles = [azimuth, azimuth + Math.PI / 2, azimuth - Math.PI / 2, azimuth + Math.PI, 0]
  const seeds: number[][] = []
  const seen = new Set<string>()
  const [j1, j2, j3, j4, j5, j6] = robot.joints

  for (const rawQ1 of candidateAngles) {
    const q1 = wrapAngle(rawQ1)
    if (q1 < j1.min || q1 > j1.max) continue
    for (const [q2d, q3d] of PLANAR_SEEDS_DEG) {
      const q5d = wrapAngle(degToRad(-90 - q2d - q3d)) * (180 / Math.PI)
      const seed = [q1, degToRad(q2d), degToRad(q3d), 0, degToRad(q5d), 0]
      const key = seed.map((value) => value.toFixed(4)).join(',')
      if (seen.has(key)) continue
      if (seed[1] < j2.min || seed[1] > j2.max) continue
      if (seed[2] < j3.min || seed[2] > j3.max) continue
      if (seed[4] < j5.min || seed[4] > j5.max) continue
      if (seed[3] < j4.min || seed[3] > j4.max || seed[5] < j6.min || seed[5] > j6.max) continue
      seen.add(key)
      seeds.push(seed)
    }
  }
  return seeds
}

function weightedError(
  positionError: number,
  orientationError: number,
  options: Pick<ResolvedOptions, 'positionWeight' | 'orientationWeight'>,
): number {
  return Math.hypot(positionError * options.positionWeight, orientationError * options.orientationWeight)
}

function solveLinearSystem(matrix: number[][], vector: number[]): number[] | null {
  const n = vector.length
  const aug = matrix.map((row, index) => [...row, vector[index]])
  for (let column = 0; column < n; column += 1) {
    let pivotRow = column
    for (let row = column + 1; row < n; row += 1) {
      if (Math.abs(aug[row][column]) > Math.abs(aug[pivotRow][column])) pivotRow = row
    }
    if (Math.abs(aug[pivotRow][column]) < 1e-14) return null
    ;[aug[column], aug[pivotRow]] = [aug[pivotRow], aug[column]]
    const pivot = aug[column][column]
    for (let row = column + 1; row < n; row += 1) {
      const factor = aug[row][column] / pivot
      if (factor === 0) continue
      for (let k = column; k <= n; k += 1) aug[row][k] -= factor * aug[column][k]
    }
  }
  const result = Array<number>(n).fill(0)
  for (let row = n - 1; row >= 0; row -= 1) {
    let sum = aug[row][n]
    for (let column = row + 1; column < n; column += 1) sum -= aug[row][column] * result[column]
    result[row] = sum / aug[row][row]
  }
  return result.every((value) => Number.isFinite(value)) ? result : null
}

function solveFromSeed(
  robot: RobotDefinition,
  target: Pose,
  seed: readonly number[],
  seedIndex: number,
  options: ResolvedOptions,
): AttemptResult {
  let q = clampToLimits(robot, seed)
  let lastPositionError = Number.POSITIVE_INFINITY
  let lastOrientationError = Number.POSITIVE_INFINITY
  let lastWeightedError = Number.POSITIVE_INFINITY
  let iterations = 0

  for (let iteration = 0; iteration <= options.maxIterations; iteration += 1) {
    iterations = iteration
    const fk = forwardKinematics(robot, q)
    const positionVec = vecFromTuple(target.position).sub(vecFromTuple(fk.tcp.position))
    const orientationVec = orientationErrorVector(target.quaternion, fk.tcp.quaternion)
    const positionError = positionVec.length()
    const orientationError = vec3Length(orientationVec)
    const errorNorm = weightedError(positionError, orientationError, options)
    lastPositionError = positionError
    lastOrientationError = orientationError
    lastWeightedError = errorNorm

    if (positionError <= options.positionTolerance && orientationError <= options.orientationTolerance) {
      return {
        solved: true,
        reason: 'converged',
        joints: q,
        iterations: iteration,
        positionError,
        orientationError,
        weightedError: errorNorm,
        seedIndex,
      }
    }
    if (iteration === options.maxIterations) break

    const jacobian = geometricJacobian(robot, q, fk)
    const weights = [options.positionWeight, options.positionWeight, options.positionWeight, options.orientationWeight, options.orientationWeight, options.orientationWeight]
    const error = [
      positionVec.x * options.positionWeight,
      positionVec.y * options.positionWeight,
      positionVec.z * options.positionWeight,
      orientationVec[0] * options.orientationWeight,
      orientationVec[1] * options.orientationWeight,
      orientationVec[2] * options.orientationWeight,
    ]
    const weightedJacobian = jacobian.map((row, rowIndex) => row.map((value) => value * weights[rowIndex]))
    const normal = Array.from({ length: 6 }, (_, row) =>
      Array.from({ length: 6 }, (_, column) => {
        let sum = row === column ? options.damping * options.damping : 0
        for (let k = 0; k < 6; k += 1) sum += weightedJacobian[k][row] * weightedJacobian[k][column]
        return sum
      }),
    )
    const rhs = Array.from({ length: 6 }, (_, row) => {
      let sum = 0
      for (let k = 0; k < 6; k += 1) sum += weightedJacobian[k][row] * error[k]
      return sum
    })
    const delta = solveLinearSystem(normal, rhs)
    if (!delta) break

    const deltaNorm = Math.hypot(...delta)
    const stepScale = deltaNorm > options.maxStepRad ? options.maxStepRad / deltaNorm : 1
    let accepted = false
    let nextQ = q
    let alpha = 1
    for (let backtrack = 0; backtrack < 7; backtrack += 1) {
      const candidate = clampToLimits(robot, q.map((value, index) => value + delta[index] * stepScale * alpha))
      const candidateFk = forwardKinematics(robot, candidate)
      const candidatePositionError = vecFromTuple(target.position).sub(vecFromTuple(candidateFk.tcp.position)).length()
      const candidateOrientationError = vec3Length(orientationErrorVector(target.quaternion, candidateFk.tcp.quaternion))
      const candidateNorm = weightedError(candidatePositionError, candidateOrientationError, options)
      if (candidateNorm < errorNorm - 1e-12) {
        accepted = true
        nextQ = candidate
        break
      }
      alpha *= 0.5
    }
    if (!accepted) break
    q = nextQ
  }

  const atLimit = q.some((value, index) => {
    const joint = robot.joints[index]
    return Math.abs(value - joint.min) < 1e-4 || Math.abs(value - joint.max) < 1e-4
  })
  const reason: IKReason = atLimit ? 'joint-limit' : iterations >= options.maxIterations ? 'iteration-limit' : 'stagnated'
  return {
    solved: false,
    reason,
    joints: q,
    iterations,
    positionError: lastPositionError,
    orientationError: lastOrientationError,
    weightedError: lastWeightedError,
    seedIndex,
  }
}

export function solveIK(robot: RobotDefinition, target: Pose, options: IKOptions = {}): IKResult {
  const resolved: ResolvedOptions = {
    seeds: options.seeds,
    maxIterations: options.maxIterations ?? 180,
    damping: options.damping ?? 0.025,
    positionTolerance: options.positionTolerance ?? 5e-4,
    orientationTolerance: options.orientationTolerance ?? 2e-3,
    maxStepRad: options.maxStepRad ?? 0.35,
    positionWeight: options.positionWeight ?? 1,
    orientationWeight: options.orientationWeight ?? 0.38,
    minY: options.minY,
  }

  if (![...target.position, ...target.quaternion].every((value) => Number.isFinite(value))) {
    return {
      status: 'unreachable',
      reason: 'invalid-target',
      joints: null,
      iterations: 0,
      positionError: Number.POSITIVE_INFINITY,
      orientationError: Number.POSITIVE_INFINITY,
      usedSeedIndex: -1,
      seedsTried: 0,
    }
  }

  const normalizedTarget: Pose = {
    position: [...target.position] as Vec3,
    quaternion: quatToTuple(quatFromTuple(target.quaternion)),
  }
  const zeroFk = forwardKinematics(robot, Array(robot.joints.length).fill(0))
  const shoulder = zeroFk.joints[1]?.position ?? ([0, 0, 0] as Vec3)
  const distanceToTarget = vec3Length([
    normalizedTarget.position[0] - shoulder[0],
    normalizedTarget.position[1] - shoulder[1],
    normalizedTarget.position[2] - shoulder[2],
  ])
  if (distanceToTarget > robot.reachRadius + resolved.positionTolerance) {
    const zeroSeed = Array<number>(robot.joints.length).fill(0)
    const reference = solveFromSeed(robot, normalizedTarget, zeroSeed, 0, { ...resolved, maxIterations: 0 })
    return {
      status: 'unreachable',
      reason: 'beyond-reach',
      joints: null,
      iterations: 0,
      positionError: reference.positionError,
      orientationError: reference.orientationError,
      usedSeedIndex: -1,
      seedsTried: 0,
    }
  }
  if (resolved.minY !== undefined && normalizedTarget.position[1] < resolved.minY) {
    return {
      status: 'unreachable',
      reason: 'below-mount-plane',
      joints: null,
      iterations: 0,
      positionError: 0,
      orientationError: 0,
      usedSeedIndex: -1,
      seedsTried: 0,
    }
  }

  const seeds = seedOrDefault(resolved.seeds, normalizedTarget, robot)
  if (seeds.length === 0) {
    return {
      status: 'not-converged',
      reason: 'invalid-seed',
      joints: null,
      iterations: 0,
      positionError: Number.POSITIVE_INFINITY,
      orientationError: Number.POSITIVE_INFINITY,
      usedSeedIndex: -1,
      seedsTried: 0,
    }
  }

  let bestFailure: AttemptResult | null = null
  for (let seedIndex = 0; seedIndex < seeds.length; seedIndex += 1) {
    const attempt = solveFromSeed(robot, normalizedTarget, seeds[seedIndex], seedIndex, resolved)
    if (attempt.solved) {
      return {
        status: 'solved',
        reason: 'converged',
        joints: attempt.joints,
        iterations: attempt.iterations,
        positionError: attempt.positionError,
        orientationError: attempt.orientationError,
        usedSeedIndex: seedIndex,
        seedsTried: seedIndex + 1,
      }
    }
    if (!bestFailure || attempt.weightedError < bestFailure.weightedError) bestFailure = attempt
  }

  const failure = bestFailure as AttemptResult
  return {
    status: 'not-converged',
    reason: failure.reason,
    joints: null,
    iterations: failure.iterations,
    positionError: failure.positionError,
    orientationError: failure.orientationError,
    usedSeedIndex: failure.seedIndex,
    seedsTried: seeds.length,
  }
}

function seedOrDefault(
  seeds: readonly (readonly number[])[] | undefined,
  target: Pose,
  robot: RobotDefinition,
): (readonly number[])[] {
  if (seeds) {
    const valid = seeds.filter((seed) => seed.length === robot.joints.length && seed.every((value) => Number.isFinite(value)))
    return valid.length > 0 ? valid.slice() : []
  }
  return generateDefaultSeeds(robot, target)
}

/** 返回目标位姿与当前解之间的位置和姿态残差，供回代验收。 */
export function evaluatePoseError(robot: RobotDefinition, joints: readonly number[], target: Pose): { positionError: number; orientationError: number } {
  const fk = forwardKinematics(robot, joints)
  const positionVec = vecFromTuple(target.position).sub(vecFromTuple(fk.tcp.position))
  return {
    positionError: positionVec.length(),
    orientationError: vec3Length(orientationErrorVector(target.quaternion, fk.tcp.quaternion)),
  }
}

export function seedWithinLimits(robot: RobotDefinition, seed: readonly number[]): boolean {
  return isWithinLimits(robot, seed.map((value) => clamp(value, -Math.PI * 4, Math.PI * 4)))
}
