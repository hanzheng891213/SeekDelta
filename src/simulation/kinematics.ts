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
  /** 仅主动关节（长度 = robot.joints.length），保持与既有 6R 测试/调用兼容。 */
  joints: JointState[]
  /** 完整链：主动关节 + 被动关节（3R 含被动调平腕），供碰撞/渲染/自碰撞使用。 */
  chain: JointState[]
  tcp: Pose
}

/** 旋转轴矩阵（单位轴）。 */
export function rotationMatrixAxis(axis: Vec3, angle: number): Matrix4 {
  return new Matrix4().makeRotationAxis(vecFromTuple(axis).normalize(), angle)
}

/**
 * 逐节累乘：F_i = F_{i-1} · T(offset_i) · R(axis_i, q_i)，最后乘工具固定平移。
 * 主动关节之后依次追加被动关节（3R 的调平腕），其角度由主动关节角唯一决定。
 * 不读取任何渲染对象或 Vue 状态。
 */
export function forwardKinematics(robot: RobotDefinition, joints: readonly number[]): ForwardKinematics {
  if (joints.length !== robot.joints.length) {
    throw new Error(`关节角数量应为 ${robot.joints.length}，实际为 ${joints.length}`)
  }

  let frame = new Matrix4()
  const active: JointState[] = []
  const chain: JointState[] = []

  const pushJoint = (id: string, axis: Vec3, offset: Vec3, angle: number, activeList: JointState[] | null): void => {
    const offsetMatrix = new Matrix4().makeTranslation(offset[0], offset[1], offset[2])
    const jointFrame = frame.clone().multiply(offsetMatrix)
    const origin = new Vector3(0, 0, 0).applyMatrix4(jointFrame)
    const worldAxis = vecFromTuple(axis).normalize().transformDirection(jointFrame)
    const quaternion = new Quaternion().setFromRotationMatrix(jointFrame)
    const state: JointState = {
      id,
      position: vecToTuple(origin),
      axis: vecToTuple(worldAxis),
      quaternion: quatToTuple(quaternion),
    }
    chain.push(state)
    if (activeList) activeList.push(state)
    const localAxis = vecFromTuple(axis).normalize()
    frame = jointFrame.multiply(new Matrix4().makeRotationAxis(localAxis, angle))
  }

  robot.joints.forEach((joint, index) => {
    pushJoint(joint.id, joint.axis, joint.offset, joints[index] ?? 0, active)
  })
  for (const passive of robot.passiveJoints ?? []) {
    pushJoint(passive.id, passive.axis, passive.offset, passive.angle(joints), null)
  }

  const tcpFrame = frame.multiply(
    new Matrix4().makeTranslation(robot.toolOffset[0], robot.toolOffset[1], robot.toolOffset[2]),
  )
  const tcp = {
    position: vecToTuple(new Vector3(0, 0, 0).applyMatrix4(tcpFrame)),
    quaternion: quatToTuple(new Quaternion().setFromRotationMatrix(tcpFrame)),
  }
  return { joints: active, chain, tcp }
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

/** 有限差分几何雅可比：仅对主动关节求导（3R 的被动调平腕随主动关节联动，解析列不适用）。 */
function finiteDifferenceJacobian(robot: RobotDefinition, joints: readonly number[]): number[][] {
  const epsilon = 1e-6
  const jacobian = Array.from({ length: 6 }, () => Array<number>(robot.joints.length).fill(0))
  for (let index = 0; index < robot.joints.length; index += 1) {
    const plus = [...joints]
    const minus = [...joints]
    plus[index] += epsilon
    minus[index] -= epsilon
    const fkPlus = forwardKinematics(robot, plus)
    const fkMinus = forwardKinematics(robot, minus)
    const linear = vecFromTuple(fkPlus.tcp.position).sub(vecFromTuple(fkMinus.tcp.position)).divideScalar(2 * epsilon)
    const angular = orientationErrorVector(fkPlus.tcp.quaternion, fkMinus.tcp.quaternion).map(
      (value) => value / (2 * epsilon),
    )
    jacobian[0][index] = linear.x
    jacobian[1][index] = linear.y
    jacobian[2][index] = linear.z
    jacobian[3][index] = angular[0]
    jacobian[4][index] = angular[1]
    jacobian[5][index] = angular[2]
  }
  return jacobian
}

/**
 * 几何雅可比：行 0–2 为线速度（m/rad），行 3–5 为角速度（rad/rad），均表达在基座系。
 * 仅对主动关节求导；6R / 6RW / 7R 使用解析列，3R（含被动调平腕）使用中心差分。
 */
export function geometricJacobian(
  robot: RobotDefinition,
  joints: readonly number[],
  fk: ForwardKinematics = forwardKinematics(robot, joints),
): number[][] {
  if ((robot.passiveJoints?.length ?? 0) > 0) return finiteDifferenceJacobian(robot, joints)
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

/** 6R / 6RW 通用平面种子（q2, q3 角度）；q5 由“工具朝下”条件 q2+q3+q5=-90° 补齐。 */
const PLANAR_SEEDS_DEG: readonly (readonly [number, number])[] = [
  [-55, 80], [-35, 70], [-35, 35], [-15, 55], [-15, 20], [-55, 35],
  [5, 55], [5, 20], [25, 45], [25, 15], [45, 35], [45, 5],
  [-35, -20], [-15, -30], [5, -25], [25, -25],
  [-65, 95], [-65, 45], [-65, -5], [-65, -55],
  [0, 90], [0, 0], [0, -70], [50, 75], [50, -15], [70, 35], [70, -25],
]

/** 6R / 6RW：沿用原有“方位角 × 平面种子 + 工具朝下”的确定性种子集合。 */
function sixAxisSeeds(robot: RobotDefinition, target: Pose): number[][] {
  if (robot.joints.length !== 6) return []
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

/**
 * 3R：解析两连杆几何种子（肘上 / 肘下）。
 * 平面臂长 L1 = |J3.offset| = 0.50、L2 = |被动腕.offset| = 0.46；被动腕心 = TCP - R_target·toolOffset。
 * 工具偏航由 J1 决定，故 q1 = 腕心方位角 = 目标工具偏航。
 */
function threeAxisSeeds(robot: RobotDefinition, target: Pose): number[][] {
  const [j1, j2, j3] = robot.joints
  const passive = robot.passiveJoints?.[0]
  if (!passive || robot.joints.length !== 3) return []
  const targetQuat = quatFromTuple(target.quaternion)
  const toolVec = vecFromTuple(robot.toolOffset).applyQuaternion(targetQuat)
  const wrist: Vec3 = [
    target.position[0] - toolVec.x,
    target.position[1] - toolVec.y,
    target.position[2] - toolVec.z,
  ]
  const r = Math.hypot(wrist[0], wrist[2])
  const rawAzimuth = Math.atan2(-wrist[2], wrist[0])
  const q1 = wrapAngle(rawAzimuth)
  if (q1 < j1.min - 1e-9 || q1 > j1.max + 1e-9) return []

  const shoulderY = j2.offset[1]
  const y = wrist[1] - shoulderY
  const l1 = vec3Length(j3.offset)
  const l2 = vec3Length(passive.offset)
  const distance = Math.min(l1 + l2, Math.max(Math.abs(l1 - l2), Math.hypot(r, y)))
  const cosElbow = clamp((distance * distance - l1 * l1 - l2 * l2) / (2 * l1 * l2), -1, 1)
  const elbow = Math.acos(cosElbow)
  const seeds: number[][] = []
  // 肘上（q3 < 0，肘部抬高，取件/越障更安全）优先，其次肘下（q3 > 0）。
  for (const q3 of [-elbow, elbow]) {
    const q2 = Math.atan2(y, r) - Math.atan2(l2 * Math.sin(q3), l1 + l2 * Math.cos(q3))
    const seed = [q1, wrapAngle(q2), q3]
    if (isWithinLimits(robot, seed)) seeds.push(seed)
  }
  return seeds
}

/** 7R 第三段俯仰候选角（度）：覆盖“肩/肘/前臂”三段俯仰的多组冗余构型。 */
const SEVEN_R_THIRD_LINK_DEG: readonly number[] = [0, -20, 20, -40, 40, -60, 60, -80, 80]

/**
 * 7R：三段俯仰平面臂解析种子。
 * 平面臂长 L1=0.42、L2=0.36、L3=0.25（J4→J5→J6），J6→TCP 竖直落差 0.20（J7→TCP + 工具）。
 * 给定第三段绝对角 a3 后，前两段退化为两连杆，枚举肘上/肘下；q6 = -π/2 - (q2+q3+q4)，
 * q7 补偿工具偏航使工具朝下且偏航 = 目标偏航。
 */
function sevenAxisSeeds(robot: RobotDefinition, target: Pose): number[][] {
  if (robot.joints.length !== 7) return []
  const [j1, j2, j3, j4, j5, j6, j7] = robot.joints
  const targetQuat = quatFromTuple(target.quaternion)
  const toolX = vecFromTuple([1, 0, 0]).applyQuaternion(targetQuat)
  const toolY = vecFromTuple([0, 1, 0]).applyQuaternion(targetQuat)
  const toolDown = toolX.y < -0.999
  const drop = vec3Length(j7.offset) + vec3Length(robot.toolOffset)
  // 平面臂末端（J6）= TCP - 落差 × 工具 X 轴；工具朝下时即 TCP + 竖直 0.20 m。
  const planarEnd: Vec3 = [
    target.position[0] - toolX.x * drop,
    target.position[1] - toolX.y * drop,
    target.position[2] - toolX.z * drop,
  ]
  const r = Math.hypot(planarEnd[0], planarEnd[2])
  const q1 = wrapAngle(Math.atan2(-planarEnd[2], planarEnd[0]))
  if (q1 < j1.min - 1e-9 || q1 > j1.max + 1e-9) return []
  const shoulderY = j2.offset[1]
  const y = planarEnd[1] - shoulderY
  const l1 = vec3Length(j3.offset)
  const l2 = vec3Length(j4.offset)
  const l3 = vec3Length(j5.offset) + vec3Length(j6.offset)
  // 工具局部 Y 轴 = Ry(yaw)·Rz(-π/2)·e_y = (cos yaw, 0, -sin yaw)。
  const yaw = toolDown ? Math.atan2(-toolY.z, toolY.x) : q1
  const q7 = wrapAngle(q1 - yaw)
  if (q7 < j7.min - 1e-9 || q7 > j7.max + 1e-9) return []

  const seeds: number[][] = []
  const seen = new Set<string>()
  for (const a3Deg of SEVEN_R_THIRD_LINK_DEG) {
    const a3 = degToRad(a3Deg)
    const rx = r - l3 * Math.cos(a3)
    const ry = y - l3 * Math.sin(a3)
    const d = Math.min(l1 + l2, Math.max(Math.abs(l1 - l2), Math.hypot(rx, ry)))
    const cosElbow = clamp((d * d - l1 * l1 - l2 * l2) / (2 * l1 * l2), -1, 1)
    const elbow = Math.acos(cosElbow)
    // 肘上（q3 < 0，肘部抬高）优先，其次肘下。
    for (const q3 of [-elbow, elbow]) {
      const a1 = Math.atan2(ry, rx) - Math.atan2(l2 * Math.sin(q3), l1 + l2 * Math.cos(q3))
      const a2 = a1 + q3
      const q2 = wrapAngle(a1)
      const q4 = wrapAngle(a3 - a2)
      const q6 = wrapAngle(-Math.PI / 2 - a3)
      const seed = [q1, q2, q3, q4, 0, q6, q7]
      if (!isWithinLimits(robot, seed)) continue
      const key = seed.map((value) => value.toFixed(4)).join(',')
      if (seen.has(key)) continue
      seen.add(key)
      seeds.push(seed)
    }
  }
  return seeds
}

/**
 * 为常见的“工具朝下”任务按目标位姿生成确定性种子；其他姿态可由调用方显式传入种子。
 * 按 family 分派：3R 解析两连杆（肘上/肘下）、7R 三段俯仰组合 + q7 补偿、6R/6RW 沿用原逻辑。
 * 全部排序与取值固定，重复执行得到相同结果。
 */
export function generateDefaultSeeds(robot: RobotDefinition, target: Pose): number[][] {
  switch (robot.family) {
    case '3r-level':
      return threeAxisSeeds(robot, target)
    case '7r':
      return sevenAxisSeeds(robot, target)
    default:
      return sixAxisSeeds(robot, target)
  }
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

/** 关节空间阻尼最小二乘步：Δq = (JᵀJ + λ²I)⁻¹ Jᵀ e，对 3 / 6 / 7 自由度通用。 */
function dampedLeastSquaresStep(jacobian: number[][], error: number[], damping: number): number[] | null {
  const n = jacobian[0]?.length ?? 0
  if (n === 0) return null
  const normal = Array.from({ length: n }, (_, row) =>
    Array.from({ length: n }, (_, column) => {
      let sum = row === column ? damping * damping : 0
      for (let k = 0; k < 6; k += 1) sum += jacobian[k][row] * jacobian[k][column]
      return sum
    }),
  )
  const rhs = Array.from({ length: n }, (_, row) => {
    let sum = 0
    for (let k = 0; k < 6; k += 1) sum += jacobian[k][row] * error[k]
    return sum
  })
  return solveLinearSystem(normal, rhs)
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
    const weights = [
      options.positionWeight,
      options.positionWeight,
      options.positionWeight,
      options.orientationWeight,
      options.orientationWeight,
      options.orientationWeight,
    ]
    const error = [
      positionVec.x * options.positionWeight,
      positionVec.y * options.positionWeight,
      positionVec.z * options.positionWeight,
      orientationVec[0] * options.orientationWeight,
      orientationVec[1] * options.orientationWeight,
      orientationVec[2] * options.orientationWeight,
    ]
    const weightedJacobian = jacobian.map((row, rowIndex) => row.map((value) => value * weights[rowIndex]))
    // 注意：6R（n=6）时该式与原实现逐项一致；3R/7R 时 normal 为 n×n。
    const delta = dampedLeastSquaresStep(weightedJacobian, error, options.damping)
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

/**
 * 明显超界预判用的肩→末端距离。
 * 6R / 6RW / 7R 用肩→TCP 距离（reachRadius 即最大伸直长度）；
 * 3R 的工具由被动调平固定朝下，用肩→被动腕心（TCP - R_target·toolOffset）衡量平面臂展，
 * 否则低位目标会被误判超界。
 */
function reachDistance(robot: RobotDefinition, target: Pose): number {
  const zeroFk = forwardKinematics(robot, Array(robot.joints.length).fill(0))
  const shoulder = zeroFk.joints[1]?.position ?? ([0, 0, 0] as Vec3)
  let probe: Vec3 = target.position
  if ((robot.passiveJoints?.length ?? 0) > 0) {
    const toolVec = vecFromTuple(robot.toolOffset).applyQuaternion(quatFromTuple(target.quaternion))
    probe = [target.position[0] - toolVec.x, target.position[1] - toolVec.y, target.position[2] - toolVec.z]
  }
  return vec3Length([probe[0] - shoulder[0], probe[1] - shoulder[1], probe[2] - shoulder[2]])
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
  if (reachDistance(robot, normalizedTarget) > robot.reachRadius + resolved.positionTolerance) {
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
