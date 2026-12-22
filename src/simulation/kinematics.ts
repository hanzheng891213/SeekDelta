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

/**
 * 世界系旋转向量：将当前姿态转到目标姿态的最短旋转，顺序 [x, y, z]（rad）。
 * 其模长即两姿态间的测地角 θ = 2·atan2(|vec(q_t·q_c⁻¹)|, |w|) = 2·acos(|q_t·q_c|) ∈ [0, π]；
 * 先用 w ≥ 0 取最短半球，再以 atan2 计算，小角度下数值稳定。IK 的 orientationError 即该向量的模长。
 */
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

/**
 * 对称矩阵特征值（循环 Jacobi 旋转，按降序返回）。
 * 仅用于 n ≤ 7 的 JᵀJ；纯数组运算、确定性、不依赖第三方线性代数库。
 * 每轮扫描用正交相似变换逐个消去非对角元，收敛判据为非对角平方和 ≤ 1e-30·max(元素²)，
 * 对 J5→0 这类特征值接近 0 的位形仍可得到非负的数值特征值（负值按 0 截断后开方）。
 */
export function symmetricEigenvalues(matrix: readonly (readonly number[])[]): number[] {
  const n = matrix.length
  if (n === 0) return []
  const a = matrix.map((row) =>
    Array.from({ length: n }, (_, j) => (Number.isFinite(row[j]) ? row[j] : 0)),
  )
  // 显式对称化，避免调用方传入有微小非对称的矩阵。
  for (let i = 0; i < n; i += 1) {
    for (let j = i + 1; j < n; j += 1) {
      const average = (a[i][j] + a[j][i]) / 2
      a[i][j] = average
      a[j][i] = average
    }
  }
  const maxSweeps = 60
  for (let sweep = 0; sweep < maxSweeps; sweep += 1) {
    let off = 0
    let scale = 0
    for (let i = 0; i < n; i += 1) {
      scale = Math.max(scale, Math.abs(a[i][i]))
      for (let j = i + 1; j < n; j += 1) {
        off += a[i][j] * a[i][j]
        scale = Math.max(scale, Math.abs(a[i][j]))
      }
    }
    if (off <= 1e-30 * Math.max(scale * scale, 1e-300)) break
    for (let p = 0; p < n - 1; p += 1) {
      for (let q = p + 1; q < n; q += 1) {
        const apq = a[p][q]
        if (apq === 0) continue
        // 使旋转后 a'[p][q] = 0 的最小角度解：t² + 2τt − 1 = 0，取 |t| ≤ 1 的根。
        const tau = (a[q][q] - a[p][p]) / (2 * apq)
        const t = tau >= 0 ? 1 / (tau + Math.sqrt(1 + tau * tau)) : -1 / (-tau + Math.sqrt(1 + tau * tau))
        const c = 1 / Math.sqrt(1 + t * t)
        const s = t * c
        const app = a[p][p]
        const aqq = a[q][q]
        a[p][p] = app - t * apq
        a[q][q] = aqq + t * apq
        a[p][q] = 0
        a[q][p] = 0
        for (let r = 0; r < n; r += 1) {
          if (r === p || r === q) continue
          const arp = a[r][p]
          const arq = a[r][q]
          const nrp = c * arp - s * arq
          const nrq = s * arp + c * arq
          a[r][p] = nrp
          a[p][r] = nrp
          a[r][q] = nrq
          a[q][r] = nrq
        }
      }
    }
  }
  return a.map((row, index) => row[index]).sort((left, right) => right - left)
}

/**
 * 由几何雅可比 (6×n) 计算 task 空间奇异指标：A = JᵀJ（n×n，对称半正定），
 * 对 A 做 Jacobi 特征值分解，σ = √max(λ, 0)，按降序取前 min(6, n, taskRows) 个。
 * 7R 的 JᵀJ 有 7 个特征值，其中冗余方向对应的最小特征值理论为 0，不计入 task 奇异值。
 * 不把 Infinity/NaN 写入返回字段：秩亏时 conditionNumber = null。
 */
export function singularityMetricsFromJacobian(
  jacobian: readonly (readonly number[])[],
  taskRows = 6,
): IKSingularityMetrics {
  const columns = jacobian[0]?.length ?? 0
  const rows = Math.min(taskRows, jacobian.length)
  if (columns === 0 || rows === 0) {
    return {
      singularValues: [],
      minSingularValue: 0,
      maxSingularValue: 0,
      conditionNumber: null,
      manipulability: 0,
      nearSingular: true,
    }
  }
  const normal = Array.from({ length: columns }, (_, column) =>
    Array.from({ length: columns }, (_, other) => {
      let sum = 0
      for (let row = 0; row < rows; row += 1) sum += (jacobian[row]?.[column] ?? 0) * (jacobian[row]?.[other] ?? 0)
      return sum
    }),
  )
  const taskCount = Math.min(rows, columns)
  const singularValues = symmetricEigenvalues(normal)
    .slice(0, taskCount)
    .map((eigenvalue) => {
      const value = Math.sqrt(Math.max(0, eigenvalue))
      return Number.isFinite(value) ? value : 0
    })
  const maxSingularValue = singularValues[0] ?? 0
  const minSingularValue = singularValues[singularValues.length - 1] ?? 0
  const rankDeficient =
    !(maxSingularValue > 0) ||
    !(minSingularValue > 0) ||
    minSingularValue / maxSingularValue < IK_RANK_DEFICIENT_RELATIVE
  const conditionNumber = rankDeficient ? null : maxSingularValue / minSingularValue
  const manipulability = singularValues.reduce((product, value) => product * value, 1)
  return {
    singularValues,
    minSingularValue,
    maxSingularValue,
    conditionNumber: conditionNumber !== null && Number.isFinite(conditionNumber) ? conditionNumber : null,
    manipulability: Number.isFinite(manipulability) ? manipulability : 0,
    nearSingular: conditionNumber === null || conditionNumber >= IK_NEAR_SINGULAR_CONDITION,
  }
}

/** 在给定位形上由 geometricJacobian 计算奇异指标（3R 自动走中心差分雅可比，取 3 个 task 奇异值）。 */
export function computeSingularityMetrics(
  robot: RobotDefinition,
  joints: readonly number[],
  fk: ForwardKinematics = forwardKinematics(robot, joints),
): IKSingularityMetrics {
  return singularityMetricsFromJacobian(geometricJacobian(robot, joints, fk))
}

/** 关节角到最近关节限位的最小距离（rad，非负）；用于 lastJoints / attempts 的限位诊断。 */
export function jointLimitMargin(robot: RobotDefinition, joints: readonly number[]): number {
  let margin = Number.POSITIVE_INFINITY
  robot.joints.forEach((joint, index) => {
    const value = joints[index] ?? 0
    margin = Math.min(margin, value - joint.min, joint.max - value)
  })
  return Number.isFinite(margin) ? Math.max(0, margin) : 0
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
  /**
   * 是否在结果中附带每次种子的尝试摘要（含被拒候选的末态与残差）。
   * 默认关闭，不改变求解参数、种子策略或既有返回字段。
   */
  recordAttempts?: boolean
}

/**
 * 默认求解参数（与改造前逐项一致；单列出便于验收报告引用与对照，不在矩阵中改动）。
 * 位置容差 5e-4 m = 0.5 mm，姿态容差 2e-3 rad ≈ 0.1146°；两者是求解器内部停止条件，
 * 正式验收另用更宽的 1.0 mm / 1.0° 对 FK 回代结果复核。
 */
export const IK_DEFAULT_SOLVER_OPTIONS = {
  maxIterations: 180,
  damping: 0.025,
  positionTolerance: 5e-4,
  orientationTolerance: 2e-3,
  maxStepRad: 0.35,
  positionWeight: 1,
  orientationWeight: 0.38,
} as const

export type IKStatus = 'solved' | 'unreachable' | 'not-converged' | 'invalid-input'
export type IKReason =
  | 'converged'
  | 'beyond-reach'
  | 'below-mount-plane'
  | 'invalid-target'
  | 'invalid-seed'
  | 'joint-limit'
  | 'stagnated'
  | 'iteration-limit'

/** 失败发生在输入预检、种子校验（含默认种子生成）还是迭代阶段；成功为 null。 */
export type IKFailurePhase = 'precheck' | 'seed-validation' | 'iteration'

/**
 * 近奇异判定阈值：task 空间条件数 σmax/σmin ≥ 100 即判为近奇异。
 * 含义是末端最弱方向相对最强方向被放大至少 100 倍（约 1% 的关节误差放大为末端 100% 偏差），
 * 对 6R 工作空间内常规可达位姿（本矩阵实测 7.42–23.89）留出明显间隔；
 * 条件数无界（数值秩亏）时同样视为近奇异。实测标定见 tests/v01-ik.test.ts 与 ik-matrix.json。
 */
export const IK_NEAR_SINGULAR_CONDITION = 100

/**
 * 相对秩亏阈值：σmin/σmax < 1e-9 视为数值秩亏（conditionNumber 记为 null，不写 Infinity）。
 * 该阈值远高于 double 机器精度（~2e-16）与 Jacobi 特征值误差：J5=0 源构型 σmin/σmax≈0（<1e-9）判为秩亏，
 * 而 J5=0.01 rad 源构型约 3.4e-5、接近伸直臂源构型约 7.9e-9，仍是有限但很大的条件数。
 * 实测见 V0.1-3 矩阵。
 */
export const IK_RANK_DEFICIENT_RELATIVE = 1e-9

/** 贴限位判定：任一关节距上下限 ≤ 1e-4 rad（约 0.006°）与既有 joint-limit 失败原因判定一致。 */
export const IK_AT_LIMIT_EPS = 1e-4

/** 四元数范数低于该值视为无效目标姿态（方向不可靠）；四元数非零但非单位时仍按既有逻辑归一化。 */
export const IK_MIN_QUATERNION_NORM = 1e-6

/**
 * 无可用残差（invalid-input，或默认种子生成结果为空）时 positionError / orientationError 的占位值。
 * 取有限值而非 Infinity/NaN，保证结果可 JSON 往返且不把“未计算”混成真实残差；调用方须先看 status。
 */
export const IK_UNCOMPUTED_RESIDUAL = Number.MAX_VALUE

/**
 * 基于 geometricJacobian 的可序列化奇异指标。
 * 奇异值由 JᵀJ 的对称特征值分解（循环 Jacobi）得到，按降序取前 min(6, 主动关节数) 个 task 奇异值：
 * 6R/6RW 取 6 个，7R 取最大的 6 个（冗余的第 7 个 task 奇异值理论为 0，不计入），3R 取 3 个。
 * 线速度按 m/rad、角速度按 rad/rad 与 geometricJacobian 原样混合，未做长度归一化，
 * 因此条件数/可操作度只在同一模型、同一量纲约定下做相对比较。
 */
export interface IKSingularityMetrics {
  /** 降序 task 奇异值；全部有限。 */
  singularValues: number[]
  minSingularValue: number
  maxSingularValue: number
  /** σmax/σmin；数值秩亏或 max=0 时为 null（不写 Infinity）。 */
  conditionNumber: number | null
  /** Yoshikawa 可操作度：task 奇异值之积（对 6R 为 task 空间体积度量；可能很小但有限）。 */
  manipulability: number
  /** conditionNumber === null（秩亏）或 conditionNumber ≥ IK_NEAR_SINGULAR_CONDITION。 */
  nearSingular: boolean
}

/** 单次种子尝试的可序列化摘要；失败时保留被拒候选的末态，不能当作可用解。 */
export interface IKAttemptSummary {
  seedIndex: number
  solved: boolean
  reason: IKReason
  iterations: number
  positionError: number
  orientationError: number
  weightedError: number
  /** 该次尝试的末态关节角（已按限位钳位）。 */
  lastJoints: number[]
  /** 末态到最近关节限位的最小距离（rad）。 */
  limitMarginRad: number
  /** 末态是否有任一关节贴限位（≤ IK_AT_LIMIT_EPS）。 */
  atJointLimit: boolean
}

export interface IKResult {
  status: IKStatus
  reason: IKReason
  /** 仅 status === 'solved' 时给出，调用方不得在失败时应用候选解。 */
  joints: number[] | null
  iterations: number
  /**
   * 求解器报告的位置残差（m）：solved / not-converged 为真实残差；unreachable 为零种子参考末态残差；
   * invalid-input 时为有限占位值 IK_UNCOMPUTED_RESIDUAL（表示未计算，不能当收敛依据）。
   */
  positionError: number
  /**
   * 姿态测地角残差（rad，= orientationErrorVector 的模长）：solved / not-converged 为真实测地角；
   * unreachable 为零种子参考末态测地角；invalid-input 时为有限占位值 IK_UNCOMPUTED_RESIDUAL。
   */
  orientationError: number
  usedSeedIndex: number
  seedsTried: number
  /**
   * 成功时为解；not-converged 时为最佳失败尝试（weightedError 最小）的末态关节角——仅用于诊断，不是可用解；
   * unreachable 预检时为零种子参考末态；invalid-input 或默认种子为空时为 null。
   */
  lastJoints: number[] | null
  /** lastJoints 到最近关节限位的最小距离（rad）；无末态时为 null。 */
  limitMarginRad: number | null
  /** 在 lastJoints 处计算的奇异指标；无末态时为 null。 */
  singularity: IKSingularityMetrics | null
  /** 失败阶段；success 为 null。 */
  failurePhase: IKFailurePhase | null
  /** 仅 IKOptions.recordAttempts === true 时给出，按尝试顺序包含被拒候选（成功时也含成功项）。 */
  attempts?: IKAttemptSummary[]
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
  recordAttempts: boolean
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
  limitMarginRad: number
  atJointLimit: boolean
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
      const limitMarginRad = jointLimitMargin(robot, q)
      return {
        solved: true,
        reason: 'converged',
        joints: q,
        iterations: iteration,
        positionError,
        orientationError,
        weightedError: errorNorm,
        seedIndex,
        limitMarginRad,
        atJointLimit: limitMarginRad <= IK_AT_LIMIT_EPS,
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

  const limitMarginRad = jointLimitMargin(robot, q)
  const atLimit = limitMarginRad <= IK_AT_LIMIT_EPS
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
    limitMarginRad,
    atJointLimit: atLimit,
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

/** 目标位姿合法性：3 位位置 + 4 位四元数、全部有限、四元数范数不低于 IK_MIN_QUATERNION_NORM。 */
function isValidTarget(target: Pose): boolean {
  const raw = target as Partial<Pose> | null | undefined
  const position = raw?.position
  const quaternion = raw?.quaternion
  if (!Array.isArray(position) || position.length !== 3) return false
  if (!Array.isArray(quaternion) || quaternion.length !== 4) return false
  if (![...position, ...quaternion].every((value) => typeof value === 'number' && Number.isFinite(value))) return false
  const norm = Math.hypot(quaternion[0], quaternion[1], quaternion[2], quaternion[3])
  // 范数上溢为 Infinity（分量均为有限但极大）同样无法归一化出可靠姿态，按 invalid-target 处理。
  // 另外拒绝平方会溢出的分量（>1e150），确保既有 quatFromTuple 的 sqrt 归一化不会退化成零四元数。
  if (quaternion.some((value) => Math.abs(value) > 1e150)) return false
  return Number.isFinite(norm) && norm >= IK_MIN_QUATERNION_NORM
}

/** 残差字段的 JSON 安全化：极端大坐标下若浮点溢出，用有限占位值代替 Infinity/NaN。 */
function finiteResidual(value: number): number {
  return Number.isFinite(value) ? value : IK_UNCOMPUTED_RESIDUAL
}

/**
 * 显式种子校验：长度必须等于主动关节数、各值有限且落在关节限位内（含 1e-9 浮点容差，随后钳回边界）。
 * 任一非法种子都把整次调用归为 invalid-input/invalid-seed，不再静默丢弃坏种子或把越界种子钳成别的初值；
 * 调用方需要先自行 clampToLimits（planner 的 home / 解 / 起点均已满足）。
 */
function validateProvidedSeeds(
  robot: RobotDefinition,
  seeds: readonly (readonly number[])[],
): { valid: boolean; seeds: number[][] } {
  if (!Array.isArray(seeds) || seeds.length === 0) return { valid: false, seeds: [] }
  const validated: number[][] = []
  for (const seed of seeds) {
    if (!Array.isArray(seed) || seed.length !== robot.joints.length) return { valid: false, seeds: [] }
    if (!seed.every((value) => typeof value === 'number' && Number.isFinite(value))) return { valid: false, seeds: [] }
    const withinLimits = seed.every((value, index) => {
      const joint = robot.joints[index]
      return value >= joint.min - 1e-9 && value <= joint.max + 1e-9
    })
    if (!withinLimits) return { valid: false, seeds: [] }
    validated.push(clampToLimits(robot, seed))
  }
  return { valid: true, seeds: validated }
}

/** 由末态关节角生成可序列化诊断三元组（lastJoints / limitMarginRad / singularity）。 */
function buildJointDiagnostics(
  robot: RobotDefinition,
  lastJoints: readonly number[] | null,
): Pick<IKResult, 'lastJoints' | 'limitMarginRad' | 'singularity'> {
  if (!lastJoints) return { lastJoints: null, limitMarginRad: null, singularity: null }
  const joints = [...lastJoints]
  return {
    lastJoints: joints,
    limitMarginRad: jointLimitMargin(robot, joints),
    singularity: computeSingularityMetrics(robot, joints),
  }
}

function attemptSummary(attempt: AttemptResult): IKAttemptSummary {
  return {
    seedIndex: attempt.seedIndex,
    solved: attempt.solved,
    reason: attempt.reason,
    iterations: attempt.iterations,
    positionError: attempt.positionError,
    orientationError: attempt.orientationError,
    weightedError: attempt.weightedError,
    lastJoints: [...attempt.joints],
    limitMarginRad: attempt.limitMarginRad,
    atJointLimit: attempt.atJointLimit,
  }
}

/** invalid-input：没有任何可评估的末态/残差；residual 用有限占位值，避免 Infinity 破坏 JSON 往返。 */
function invalidInputResult(
  reason: 'invalid-target' | 'invalid-seed',
  failurePhase: IKFailurePhase,
  recordAttempts: boolean,
): IKResult {
  const result: IKResult = {
    status: 'invalid-input',
    reason,
    joints: null,
    iterations: 0,
    positionError: IK_UNCOMPUTED_RESIDUAL,
    orientationError: IK_UNCOMPUTED_RESIDUAL,
    usedSeedIndex: -1,
    seedsTried: 0,
    lastJoints: null,
    limitMarginRad: null,
    singularity: null,
    failurePhase,
  }
  if (recordAttempts) result.attempts = []
  return result
}

/**
 * 几何预检不可达：不进入种子迭代（iterations=0、seedsTried=0、joints=null）。
 * 诊断保留零种子参考末态（仅作残差/奇异/限位参考，不能当解）及对应指标。
 */
function unreachablePrecheckResult(
  robot: RobotDefinition,
  target: Pose,
  reason: 'beyond-reach' | 'below-mount-plane',
  resolved: ResolvedOptions,
): IKResult {
  const zeroSeed = Array<number>(robot.joints.length).fill(0)
  const reference = solveFromSeed(robot, target, zeroSeed, 0, { ...resolved, maxIterations: 0 })
  const result: IKResult = {
    status: 'unreachable',
    reason,
    joints: null,
    iterations: 0,
    positionError: finiteResidual(reference.positionError),
    orientationError: finiteResidual(reference.orientationError),
    usedSeedIndex: -1,
    seedsTried: 0,
    ...buildJointDiagnostics(robot, reference.joints),
    failurePhase: 'precheck',
  }
  if (resolved.recordAttempts) result.attempts = []
  return result
}

export function solveIK(robot: RobotDefinition, target: Pose, options: IKOptions = {}): IKResult {
  const resolved: ResolvedOptions = {
    seeds: options.seeds,
    maxIterations: options.maxIterations ?? IK_DEFAULT_SOLVER_OPTIONS.maxIterations,
    damping: options.damping ?? IK_DEFAULT_SOLVER_OPTIONS.damping,
    positionTolerance: options.positionTolerance ?? IK_DEFAULT_SOLVER_OPTIONS.positionTolerance,
    orientationTolerance: options.orientationTolerance ?? IK_DEFAULT_SOLVER_OPTIONS.orientationTolerance,
    maxStepRad: options.maxStepRad ?? IK_DEFAULT_SOLVER_OPTIONS.maxStepRad,
    positionWeight: options.positionWeight ?? IK_DEFAULT_SOLVER_OPTIONS.positionWeight,
    orientationWeight: options.orientationWeight ?? IK_DEFAULT_SOLVER_OPTIONS.orientationWeight,
    minY: options.minY,
    recordAttempts: options.recordAttempts === true,
  }

  // 1. 输入校验先于几何预检：非法目标/非法种子必须是 invalid-input，不能被误归为 unreachable。
  if (!isValidTarget(target)) return invalidInputResult('invalid-target', 'precheck', resolved.recordAttempts)

  let explicitSeeds: number[][] | null = null
  if (resolved.seeds !== undefined) {
    const validation = validateProvidedSeeds(robot, resolved.seeds)
    if (!validation.valid) return invalidInputResult('invalid-seed', 'seed-validation', resolved.recordAttempts)
    explicitSeeds = validation.seeds
  }

  const normalizedTarget: Pose = {
    position: [...target.position] as Vec3,
    quaternion: quatToTuple(quatFromTuple(target.quaternion)),
  }

  // 2. 几何明显超界：预检阶段直接判不可达，保持 iterations=0 且不返回可用解。
  if (reachDistance(robot, normalizedTarget) > robot.reachRadius + resolved.positionTolerance) {
    return unreachablePrecheckResult(robot, normalizedTarget, 'beyond-reach', resolved)
  }
  if (resolved.minY !== undefined && normalizedTarget.position[1] < resolved.minY) {
    return unreachablePrecheckResult(robot, normalizedTarget, 'below-mount-plane', resolved)
  }

  // 3. 种子集合：显式种子已校验；默认种子由确定性生成器给出，全部在限位内。
  const seeds = explicitSeeds ?? generateDefaultSeeds(robot, normalizedTarget)
  if (seeds.length === 0) {
    // 未提供种子的调用中默认生成器无候选：目标输入本身合法，保持既有 not-converged/invalid-seed 语义，
    // 但用 failurePhase 标出失败发生在种子生成阶段，且不伪造末态/奇异信息。
    const result: IKResult = {
      status: 'not-converged',
      reason: 'invalid-seed',
      joints: null,
      iterations: 0,
      positionError: IK_UNCOMPUTED_RESIDUAL,
      orientationError: IK_UNCOMPUTED_RESIDUAL,
      usedSeedIndex: -1,
      seedsTried: 0,
      lastJoints: null,
      limitMarginRad: null,
      singularity: null,
      failurePhase: 'seed-validation',
    }
    if (resolved.recordAttempts) result.attempts = []
    return result
  }

  // 4. 依次尝试种子；首个收敛解立即返回，否则保留 weightedError 最小的失败尝试作为诊断末态。
  const attemptSummaries: IKAttemptSummary[] | undefined = resolved.recordAttempts ? [] : undefined
  let bestFailure: AttemptResult | null = null
  for (let seedIndex = 0; seedIndex < seeds.length; seedIndex += 1) {
    const attempt = solveFromSeed(robot, normalizedTarget, seeds[seedIndex], seedIndex, resolved)
    attemptSummaries?.push(attemptSummary(attempt))
    if (attempt.solved) {
      const result: IKResult = {
        status: 'solved',
        reason: 'converged',
        joints: [...attempt.joints],
        iterations: attempt.iterations,
        positionError: attempt.positionError,
        orientationError: attempt.orientationError,
        usedSeedIndex: seedIndex,
        seedsTried: seedIndex + 1,
        ...buildJointDiagnostics(robot, attempt.joints),
        failurePhase: null,
      }
      if (attemptSummaries) result.attempts = attemptSummaries
      return result
    }
    if (!bestFailure || attempt.weightedError < bestFailure.weightedError) bestFailure = attempt
  }

  const failure = bestFailure as AttemptResult
  const result: IKResult = {
    status: 'not-converged',
    reason: failure.reason,
    joints: null,
    iterations: failure.iterations,
    positionError: finiteResidual(failure.positionError),
    orientationError: finiteResidual(failure.orientationError),
    usedSeedIndex: failure.seedIndex,
    seedsTried: seeds.length,
    // 最佳失败尝试的末态：仅用于诊断，不是可用解；singularity / limitMarginRad 与之一致。
    ...buildJointDiagnostics(robot, failure.joints),
    failurePhase: 'iteration',
  }
  if (attemptSummaries) result.attempts = attemptSummaries
  return result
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
