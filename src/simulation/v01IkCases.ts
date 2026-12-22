/**
 * V0.1-3「位置与姿态联合 IK」固定 6R 验收矩阵（夹具 / 类型 / 校验函数）。
 *
 * 本模块只包含确定性数据与纯函数，供 tests/v01-ik.test.ts 与 scripts/v01-ik.ts 共用：
 * - 所有 6R 样例目标位姿均由固定关节角（度）经 forwardKinematics(AXIS_6R, q) 生成，或用固定任务点构造；
 * - 不读取系统时间、随机数、渲染对象或外部文件，重复运行逐字段一致；
 * - 校验函数只做“结果是否满足矩阵约定”的判断，不修改求解器输入或容忍阈值。
 *
 * 正式验收阈值：位置 1.0 mm、姿态 1.0°（对 FK 回代结果复核）；
 * 求解器内部停止条件：位置 0.5 mm、姿态 2 mrad（≈0.1146°），两者同时记录。
 */
import { WORKCELL, getTaskPoints } from '../domain/cell'
import { degToRad, radToDeg, type Pose, type Quat, type Vec3 } from '../domain/math'
import { AXIS_6R, isWithinLimits, toolDownQuaternion } from '../domain/robot'
import {
  IK_AT_LIMIT_EPS,
  IK_DEFAULT_SOLVER_OPTIONS,
  IK_MIN_QUATERNION_NORM,
  IK_NEAR_SINGULAR_CONDITION,
  IK_RANK_DEFICIENT_RELATIVE,
  IK_UNCOMPUTED_RESIDUAL,
  computeSingularityMetrics,
  evaluatePoseError,
  forwardKinematics,
  generateDefaultSeeds,
  jointLimitMargin,
  solveIK,
  type IKAttemptSummary,
  type IKFailurePhase,
  type IKOptions,
  type IKReason,
  type IKResult,
  type IKSingularityMetrics,
  type IKStatus,
} from './kinematics'

export const V01_IK_SCHEMA = 'seekdelta.v01.ik-matrix/1'
export const V01_ROBOT = AXIS_6R

/** 工作平面下限：工作台面高度 - 机械臂基座高度 - 5 mm 安全余量（与既有规划/验收一致）。 */
export const V01_MIN_Y = WORKCELL.tableTopY - WORKCELL.robotBase[1] - 0.005

/** 正式验收阈值（比求解器内部停止条件宽，用于独立 FK 回代复核）。 */
export const V01_FORMAL_THRESHOLDS = {
  positionErrorM: 1.0e-3,
  positionErrorMm: 1.0,
  orientationErrorRad: degToRad(1),
  orientationErrorDeg: 1.0,
} as const

/** 求解器内部停止条件（默认参数，记录以对照正式阈值）。 */
export const V01_SOLVER_INTERNAL_THRESHOLDS = {
  positionErrorM: IK_DEFAULT_SOLVER_OPTIONS.positionTolerance,
  positionErrorMm: IK_DEFAULT_SOLVER_OPTIONS.positionTolerance * 1000,
  orientationErrorRad: IK_DEFAULT_SOLVER_OPTIONS.orientationTolerance,
  orientationErrorDeg: radToDeg(IK_DEFAULT_SOLVER_OPTIONS.orientationTolerance),
} as const

export type V01CaseCategory =
  | 'reachable'
  | 'near-limit'
  | 'near-singular'
  | 'unreachable'
  | 'not-converged'
  | 'invalid-input'

export const V01_ALL_CATEGORIES: readonly V01CaseCategory[] = [
  'reachable',
  'near-limit',
  'near-singular',
  'unreachable',
  'not-converged',
  'invalid-input',
]

export const V01_CATEGORY_TITLES: Record<V01CaseCategory, string> = {
  reachable: '常规可达',
  'near-limit': '限位附近',
  'near-singular': '近奇异',
  unreachable: '几何明显超界',
  'not-converged': '数值未收敛',
  'invalid-input': '无效输入',
}

/** 常规可达位姿选取规则（非随机）：固定人挑关节角，覆盖左右/高低/前后与不同腕部姿态。 */
export const V01_REGULAR_SELECTION_RULE =
  '常规可达的 12 个一般位姿由固定关节角（度）经 FK 生成（非随机采样、非手填坐标），选取规则：J1∈[-110°,150°] 覆盖左右两侧，' +
  'J2∈[-65°,-20°]、J3∈[40°,110°] 覆盖中低位与高位，J4∈[-20°,45°]、J5∈[-68°,-30°]、J6∈[-60°,155°] ' +
  '覆盖不同腕部姿态；这 12 个位姿均在关节限位内且距限位≥25°（非近限、非奇异）、工作平面以上。' +
  '另 3 个作业位（取件/放置/高位）同样由 FK 生成：先以高精度数值解得到与工作台任务点重合的关节角，再固化为本文件的源构型。'

/** 固定种子策略说明（不改动原默认策略，仅显式记录）。 */
export const V01_SEED_STRATEGY = {
  default:
    '常规可达、限位附近、近奇异与几何超界样例均不传 seeds：调用 generateDefaultSeeds(AXIS_6R, target) 的固定确定性种子，' +
    '按生成顺序逐个尝试，首个满足内部 0.5 mm / 2 mrad 的收敛解立即返回；全部失败时取 weightedError 最小的失败尝试作诊断末态。',
  sixAxis:
    '6R 默认种子：q1 候选 = wrap([atan2(-z, x), atan2(-z, x)+π/2, atan2(-z, x)-π/2, atan2(-z, x)+π, 0])（弧度）；' +
    '对 27 组固定平面种子 (q2, q3)（度）取 q5 = wrap(-90° - q2 - q3)，q4 = q6 = 0；逐一按 J1..J6 限位过滤并按 toFixed(4) 去重，顺序固定，无随机数。',
  explicit:
    '显式种子只用于数值未收敛样例（固定 home 种子 [6,-20,40,0,-45,0]°）与非法种子样例；' +
    '非法种子定义为：空列表、种子长度不等于 6、含非有限值、或越出关节限位（含 1e-9 浮点容差后钳回边界）；任一非法即 invalid-input/invalid-seed。',
  diagnostics: '未改动默认求解参数与默认种子策略；IKOptions.recordAttempts 只追加诊断摘要，不参与求解、种子选择或停止判断。',
} as const

/** 工作台取件 / 放置 / 高位三个语义目标（基座系，m；与既有测试与场景一致）。 */
const taskPoints = getTaskPoints(WORKCELL)
const pickYawRad = Math.atan2(-taskPoints.pick[2], taskPoints.pick[0])

export const V01_WORKBENCH_TASK_TARGETS: Record<'pick' | 'place' | 'high', Pose> = {
  pick: { position: [...taskPoints.pick] as Vec3, quaternion: toolDownQuaternion(pickYawRad) as Quat },
  place: { position: [...taskPoints.place] as Vec3, quaternion: toolDownQuaternion(degToRad(WORKCELL.target.yawDeg)) as Quat },
  high: { position: [0.64, 0.34, 0] as Vec3, quaternion: toolDownQuaternion(0) as Quat },
}

export interface V01CaseSource {
  kind: 'fk' | 'workbench-fk' | 'fixed'
  /** FK 源关节角（度）；只有 kind 为 fk / workbench-fk 时给出。 */
  jointsDeg?: number[]
  /** 工作台作业位角色。 */
  workbenchRole?: 'pick' | 'place' | 'high'
  /** 工作台任务参考目标（基座系）；FK 目标与它的一致性在 referenceDelta 中记录。 */
  referencePosition?: Vec3
  referenceQuaternion?: Quat
  referenceDelta?: { positionM: number; orientationRad: number }
  /** 源构型到最近关节限位的最小距离（rad / deg）。 */
  limitMarginRad?: number
  limitMarginDeg?: number
  /** 源构型的奇异指标（与结果 lastJoints 处的 singularity 区分记录）。 */
  singularity?: IKSingularityMetrics
}

export interface V01CaseDefinition {
  id: string
  category: V01CaseCategory
  title: string
  description: string
  source?: V01CaseSource
  target: Pose
  options: IKOptions
  allowedStatuses: readonly IKStatus[]
  allowedReasons: readonly IKReason[]
  expectedFailurePhase?: IKFailurePhase
  expectationNote: string
}

/** 结果是否满足本样例的验收约定；violations 为空即通过。 */
export interface V01CaseCheck {
  pass: boolean
  violations: string[]
}

const SIX_R_JOINT_COUNT = AXIS_6R.joints.length

function distance(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])
}

function quaternionAngleRad(a: Quat, b: Quat): number {
  const dot = Math.min(1, Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]))
  return 2 * Math.acos(dot)
}

function approxEqual(a: number, b: number, tolerance: number): boolean {
  return Math.abs(a - b) <= tolerance
}

function sameNumbers(a: readonly number[], b: readonly number[], tolerance = 1e-12): boolean {
  return a.length === b.length && a.every((value, index) => approxEqual(value, b[index], tolerance))
}

function clampJoint(robot: typeof AXIS_6R, value: number, index: number): number {
  const joint = robot.joints[index]
  return Math.min(joint.max, Math.max(joint.min, value))
}

// ---------------------------------------------------------------------------
// 固定样例定义
// ---------------------------------------------------------------------------

interface FkSpec {
  id: string
  category: 'reachable' | 'near-limit' | 'near-singular'
  title: string
  description: string
  jointsDeg: readonly number[]
  workbenchRole?: 'pick' | 'place' | 'high'
}

/** 12 个一般可达位姿（固定关节角，度）；选取规则见 V01_REGULAR_SELECTION_RULE。 */
const REGULAR_FK_SPECS: readonly FkSpec[] = [
  { id: 'reachable-fk-01', category: 'reachable', title: '常规可达 · 前伸低肩位', description: 'J2=-35°、J3=40°、J5=-35° 的低肩前伸位姿；验证低位可达与联合收敛。', jointsDeg: [10, -35, 40, 8, -35, 12] },
  { id: 'reachable-fk-02', category: 'reachable', title: '常规可达 · 基准作业位', description: 'J1=20°、J2=-35°、J3=60°、J5=-45° 的基准位姿（非工作台任务点）。', jointsDeg: [20, -35, 60, 15, -45, 30] },
  { id: 'reachable-fk-03', category: 'reachable', title: '常规可达 · 负方位低位', description: 'J1=-28°、J2=-24°、J3=72°、J5=-68° 的负方位位姿。', jointsDeg: [-28, -24, 72, 0, -68, 28] },
  { id: 'reachable-fk-04', category: 'reachable', title: '常规可达 · 大肘角前伸', description: 'J2=-50°、J3=85°、J4=-20° 的大肘角前伸位姿。', jointsDeg: [40, -50, 85, -20, -45, 35] },
  { id: 'reachable-fk-05', category: 'reachable', title: '常规可达 · 负方位滚转 30°', description: 'J1=-55°、J4=30°、J6=-25° 的负方位带滚转位姿。', jointsDeg: [-55, -40, 70, 30, -40, -25] },
  { id: 'reachable-fk-06', category: 'reachable', title: '常规可达 · 正方位抬腕', description: 'J1=65°、J2=-45°、J3=80°、J5=-55° 的正方位位姿。', jointsDeg: [65, -45, 80, 10, -55, 20] },
  { id: 'reachable-fk-07', category: 'reachable', title: '常规可达 · 侧方高 J1 回转', description: 'J1=95°、J3=50°、J6=155° 的侧方位姿（覆盖 J6 大角）。', jointsDeg: [95, -30, 50, 0, -30, 155] },
  { id: 'reachable-fk-08', category: 'reachable', title: '常规可达 · 负侧方位', description: 'J1=-110°、J2=-40°、J3=80° 的负侧方位姿。', jointsDeg: [-110, -40, 80, 15, -50, -20] },
  { id: 'reachable-fk-09', category: 'reachable', title: '常规可达 · 后侧方位', description: 'J1=150°、J2=-50°、J3=90° 的后侧方位姿（J1 接近但远离限位）。', jointsDeg: [150, -50, 90, 5, -50, 25] },
  { id: 'reachable-fk-10', category: 'reachable', title: '常规可达 · 高肘深俯', description: 'J2=-65°、J3=110°、J5=-60° 的高肘位姿。', jointsDeg: [25, -65, 110, -15, -55, 40] },
  { id: 'reachable-fk-11', category: 'reachable', title: '常规可达 · 大滚转负腕', description: 'J4=45°、J5=-50°、J6=-60° 的大滚转位姿。', jointsDeg: [-20, -20, 50, 45, -50, -60] },
  { id: 'reachable-fk-12', category: 'reachable', title: '常规可达 · 正方位深俯', description: 'J1=75°、J2=-60°、J3=100° 的正方位深俯位姿。', jointsDeg: [75, -60, 100, -10, -55, 45] },
]

/**
 * 工作台取件 / 放置 / 高位：源关节角由高精度数值求解得到（与任务目标点残差 < 1e-6 mm），
 * 在此固化为 FK 源构型，因此目标位姿既满足“由 FK 生成”，又对应工作台真实作业位。
 */
const WORKBENCH_FK_SPECS: readonly FkSpec[] = [
  {
    id: 'reachable-workbench-pick',
    category: 'reachable',
    title: '常规可达 · 工作台取件位（FK 精确生成）',
    description: '料箱内工件取件 TCP [0.500, -0.140, -0.420] m，工具朝下、偏航 = 取件方位角；源关节角为高精度求解并固化。',
    jointsDeg: [40.0302592719, -62.3293235721, 72.5143427863, 0, -100.1850192142, 0],
    workbenchRole: 'pick',
  },
  {
    id: 'reachable-workbench-place',
    category: 'reachable',
    title: '常规可达 · 工作台放置位（FK 精确生成）',
    description: '传送带带面放置 TCP [0.780, -0.074, 0.280] m，工具朝下、偏航 = -19.8°；源关节角为高精度求解并固化。',
    jointsDeg: [-19.7468366054, -28.881203612, 26.9337489697, 0, -88.0525453576, 0.0531633946],
    workbenchRole: 'place',
  },
  {
    id: 'reachable-workbench-high',
    category: 'reachable',
    title: '常规可达 · 工作台高位目标（FK 精确生成）',
    description: '基座系高位目标 [0.640, 0.340, 0.000] m，工具朝下、偏航 0°；源关节角为高精度求解并固化。',
    jointsDeg: [0, -26.4526176385, 80.95331247, 0, -144.5006948315, 0],
    workbenchRole: 'high',
  },
]

/**
 * 限位附近：源构型至少一根轴距限位恰为 2.0°（落在 1–3° 验收区间内），
 * 覆盖 J1/J2/J3/J4/J5/J6 六个关节与上下两个方向（J2、J3、J5 双向）。
 */
const NEAR_LIMIT_FK_SPECS: readonly FkSpec[] = [
  { id: 'near-limit-j1-lower', category: 'near-limit', title: '限位附近 · J1 下限（-178°）', description: '源构型 J1=-178°，距下限 -180° 为 2.0°。', jointsDeg: [-178, -35, 60, 15, -45, 30] },
  { id: 'near-limit-j2-upper', category: 'near-limit', title: '限位附近 · J2 上限（178°）', description: '源构型 J2=178°，距上限 180° 为 2.0°；默认种子选择另一构型分支返回（记录实际返回解限位余量）。', jointsDeg: [20, 178, 40, 15, -45, 30] },
  { id: 'near-limit-j2-lower', category: 'near-limit', title: '限位附近 · J2 下限（-178°）', description: '源构型 J2=-178°，距下限 -180° 为 2.0°；默认种子选择另一构型分支返回。', jointsDeg: [20, -178, 40, 15, -45, 30] },
  { id: 'near-limit-j3-upper', category: 'near-limit', title: '限位附近 · J3 上限（153°）', description: '源构型 J3=153°，距上限 155° 为 2.0°；默认种子收敛回近限解。', jointsDeg: [20, -30, 153, 15, -45, 30] },
  { id: 'near-limit-j3-lower', category: 'near-limit', title: '限位附近 · J3 下限（-153°）', description: '源构型 J3=-153°，距下限 -155° 为 2.0°。', jointsDeg: [20, -30, -153, 15, -45, 30] },
  { id: 'near-limit-j4-lower', category: 'near-limit', title: '限位附近 · J4 下限（-178°）', description: '源构型 J4=-178°，距下限 -180° 为 2.0°。', jointsDeg: [20, -35, 60, -178, -45, 30] },
  { id: 'near-limit-j5-lower', category: 'near-limit', title: '限位附近 · J5 下限（-158°）', description: '源构型 J5=-158°，距下限 -160° 为 2.0°。', jointsDeg: [20, -35, 60, 15, -158, 30] },
  { id: 'near-limit-j5-upper', category: 'near-limit', title: '限位附近 · J5 上限（158°）', description: '源构型 J5=158°，距上限 160° 为 2.0°；默认种子收敛到 J4/J5/J6 同时贴限位的另一分支。', jointsDeg: [20, -35, 60, 15, 158, 30] },
  { id: 'near-limit-j6-lower', category: 'near-limit', title: '限位附近 · J6 下限（-178°）', description: '源构型 J6=-178°，距下限 -180° 为 2.0°。', jointsDeg: [20, -35, 60, 15, -45, -178] },
]

/**
 * 近奇异：源构型由 FK 生成，覆盖腕部 J5=0（理论秩亏）、J5=0.01 rad、J5=0.05 rad、
 * 接近伸直臂（J2≈J3≈J5≈0）与接近伸直臂+腕部弯 15°（非腕部 J5=0 主导）。
 */
const NEAR_SINGULAR_FK_SPECS: readonly FkSpec[] = [
  {
    id: 'near-singular-wrist-j5-zero',
    category: 'near-singular',
    title: '近奇异 · 腕部 J5=0（理论秩亏）',
    description: '源构型 J5=0，J4 与 J6 轴共线，JᵀJ 秩亏；源构型 conditionNumber=null，默认种子回到 J5≈0 的 nearSingular 末态。',
    jointsDeg: [20, -35, 60, 15, 0, 30],
  },
  {
    id: 'near-singular-wrist-j5-0.01rad',
    category: 'near-singular',
    title: '近奇异 · 腕部 J5=0.01 rad',
    description: '源构型 J5=0.01 rad（约 0.573°），最小奇异值很小、条件数极大；默认种子收敛在 J5≈0 附近。',
    jointsDeg: [20, -35, 60, 15, 0.01, 30],
  },
  {
    id: 'near-singular-wrist-j5-0.05rad',
    category: 'near-singular',
    title: '近奇异 · 腕部 J5=0.05 rad',
    description: '源构型 J5=0.05 rad（约 2.865°），腕部仍接近奇异但比 J5=0.01 稍缓和。',
    jointsDeg: [20, -35, 60, 15, 0.05, 30],
  },
  {
    id: 'near-singular-near-straight-arm',
    category: 'near-singular',
    title: '近奇异 · 接近伸直臂（J2≈0, J3=10°, J5=0）',
    description: '源构型 J2=0°、J3=10°、J5=0°，末端接近最大伸直；伸直与腕部降秩叠加，源构型 conditionNumber 极大。',
    jointsDeg: [0, 0, 10, 0, 0, 0],
  },
  {
    id: 'near-singular-near-straight-arm-bent-wrist',
    category: 'near-singular',
    title: '近奇异 · 接近伸直臂 + 腕部弯 15°',
    description: '源构型 J2=1°、J3=1°、J5=15°：J5 明显非零（非腕部 J5=0 主导），仍因接近伸直使条件数明显高于常规样例。',
    jointsDeg: [0, 1, 1, 5, 15, 10],
  },
]

function buildFkCase(spec: FkSpec): V01CaseDefinition {
  const joints = spec.jointsDeg.map(degToRad)
  const fk = forwardKinematics(AXIS_6R, joints)
  const target: Pose = {
    position: [...fk.tcp.position] as Vec3,
    quaternion: [...fk.tcp.quaternion] as Quat,
  }
  const limitMarginRad = jointLimitMargin(AXIS_6R, joints)
  const singularity = computeSingularityMetrics(AXIS_6R, joints, fk)
  const source: V01CaseSource = {
    kind: spec.workbenchRole ? 'workbench-fk' : 'fk',
    jointsDeg: [...spec.jointsDeg],
    limitMarginRad,
    limitMarginDeg: radToDeg(limitMarginRad),
    singularity,
  }
  if (spec.workbenchRole) {
    const reference = V01_WORKBENCH_TASK_TARGETS[spec.workbenchRole]
    source.workbenchRole = spec.workbenchRole
    source.referencePosition = [...reference.position] as Vec3
    source.referenceQuaternion = [...reference.quaternion] as Quat
    source.referenceDelta = {
      positionM: distance(target.position, reference.position),
      orientationRad: quaternionAngleRad(target.quaternion, reference.quaternion),
    }
  }
  const expectationNote =
    spec.category === 'reachable'
      ? '默认种子与默认求解参数下必须 solved；FK 回代位置 ≤1.0 mm、姿态 ≤1.0°（同时应满足求解器内部 0.5 mm / 2 mrad）。'
      : spec.category === 'near-limit'
        ? '源构型至少一根轴距限位 1–3°；solved 时须在正式阈值内回代且解满足关节限位并记录 limitMarginRad；' +
          'not-converged 时须保留 reason、末态 lastJoints、有限残差、限位与奇异诊断；矩阵中至少保留一个返回解位于限位 3° 内的 solved 样例。'
        : '源构型接近奇异；须输出 lastJoints 处的 singularity 指标且 nearSingular=true、条件数 ≥100 或秩亏（conditionNumber=null）；' +
          'solved 时须在正式阈值内回代，否则保留 reason、末态、有限残差与奇异/限位诊断。'
  return {
    id: spec.id,
    category: spec.category,
    title: spec.title,
    description: spec.description,
    source,
    target,
    options: { minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: spec.category === 'reachable' ? ['solved'] : ['solved', 'not-converged'],
    allowedReasons: spec.category === 'reachable' ? ['converged'] : ['converged', 'iteration-limit', 'joint-limit', 'stagnated'],
    expectationNote,
  }
}

function fixedSource(position: Vec3, quaternion: Quat): V01CaseSource {
  return { kind: 'fixed', referencePosition: [...position] as Vec3, referenceQuaternion: [...quaternion] as Quat }
}

const beyondReachTarget: Pose = { position: [2.2, 1.0, 0], quaternion: toolDownQuaternion(0) }
const belowMountTarget: Pose = { position: [0.5, -0.3, -0.4], quaternion: toolDownQuaternion(0) }

const UNREACHABLE_CASES: readonly V01CaseDefinition[] = [
  {
    id: 'unreachable-beyond-reach',
    category: 'unreachable',
    title: '几何明显超界 · beyond-reach',
    description: '目标 [2.2, 1.0, 0] m：肩→TCP 距离约 2.30 m，远大于 reachRadius 1.08 m + 0.5 mm；应在迭代前判为几何不可达。',
    source: fixedSource(beyondReachTarget.position, beyondReachTarget.quaternion),
    target: beyondReachTarget,
    options: { minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: ['unreachable'],
    allowedReasons: ['beyond-reach'],
    expectedFailurePhase: 'precheck',
    expectationNote: 'unreachable/beyond-reach，joints=null，iterations=0，seedsTried=0；lastJoints 留零种子参考末态或 null；不得返回可用解。',
  },
  {
    id: 'unreachable-below-mount-plane',
    category: 'unreachable',
    title: '几何明显超界 · below-mount-plane',
    description: '目标 [0.5, -0.3, -0.4] m：肩→TCP 距离约 0.905 m 未超臂展，但 y=-0.30 m 低于工作平面下限 minY=-0.185 m；应判为低于安装面。',
    source: fixedSource(belowMountTarget.position, belowMountTarget.quaternion),
    target: belowMountTarget,
    options: { minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: ['unreachable'],
    allowedReasons: ['below-mount-plane'],
    expectedFailurePhase: 'precheck',
    expectationNote: 'unreachable/below-mount-plane，joints=null，iterations=0，seedsTried=0；lastJoints 留零种子参考末态或 null；不得返回可用解。',
  },
]

const homeSeedRad = AXIS_6R.homeJointsDeg.map(degToRad)

const NOT_CONVERGED_CASES: readonly V01CaseDefinition[] = [
  {
    id: 'not-converged-iteration-budget-zero',
    category: 'not-converged',
    title: '数值未收敛 · 可达目标 + maxIterations=0 + 固定 home 种子',
    description:
      '目标为工作台高位位姿（常规矩阵中可由默认种子解出）；显式固定种子 home=[6,-20,40,0,-45,0]°，maxIterations=0，' +
      '只评估一次即命中迭代预算，不得与几何不可达混同。',
    source: fixedSource(V01_WORKBENCH_TASK_TARGETS.high.position, V01_WORKBENCH_TASK_TARGETS.high.quaternion),
    target: V01_WORKBENCH_TASK_TARGETS.high,
    options: { seeds: [homeSeedRad], maxIterations: 0, minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: ['not-converged'],
    allowedReasons: ['iteration-limit'],
    expectedFailurePhase: 'iteration',
    expectationNote:
      'not-converged/iteration-limit，joints=null，iterations=0，seedsTried=1；lastJoints=固定种子末态（非解），残差有限且大于阈值，attempts 非空且保留失败候选。',
  },
]

/** 非法输入：非有限目标、零/近零四元数、非有限/错长度/越限/空种子。 */
const INVALID_INPUT_CASES: readonly V01CaseDefinition[] = [
  {
    id: 'invalid-target-non-finite-position',
    category: 'invalid-input',
    title: '无效输入 · 目标位置含 NaN',
    description: '目标位置 y 为 NaN；必须在输入校验阶段归为 invalid-input/invalid-target，不能误判为 unreachable。',
    target: { position: [0.64, Number.NaN, 0], quaternion: toolDownQuaternion(0) },
    options: { minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: ['invalid-input'],
    allowedReasons: ['invalid-target'],
    expectedFailurePhase: 'precheck',
    expectationNote: 'invalid-input/invalid-target；joints=null、lastJoints=null、iterations=0、seedsTried=0、singularity=null。',
  },
  {
    id: 'invalid-target-non-finite-orientation',
    category: 'invalid-input',
    title: '无效输入 · 目标四元数含 Infinity',
    description: '目标四元数 x 分量为 Infinity；应归为 invalid-input/invalid-target。',
    target: { position: [0.64, 0.34, 0], quaternion: [0, Number.POSITIVE_INFINITY, 0, 1] },
    options: { minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: ['invalid-input'],
    allowedReasons: ['invalid-target'],
    expectedFailurePhase: 'precheck',
    expectationNote: 'invalid-input/invalid-target；无解、无末态、无奇异信息。',
  },
  {
    id: 'invalid-target-zero-quaternion',
    category: 'invalid-input',
    title: '无效输入 · 零四元数目标',
    description: '目标四元数为 [0,0,0,0]（范数 0）；旧实现会当作单位四元数或产生 NaN 姿态，现归为 invalid-input/invalid-target。',
    target: { position: [0.64, 0.34, 0], quaternion: [0, 0, 0, 0] },
    options: { minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: ['invalid-input'],
    allowedReasons: ['invalid-target'],
    expectedFailurePhase: 'precheck',
    expectationNote: 'invalid-input/invalid-target；不得进入迭代或归为 unreachable。',
  },
  {
    id: 'invalid-target-near-zero-quaternion',
    category: 'invalid-input',
    title: '无效输入 · 近零四元数目标（范数 1e-9）',
    description: '目标四元数为 [0,0,0,1e-9]，范数低于 IK_MIN_QUATERNION_NORM=1e-6；应归为 invalid-input/invalid-target。',
    target: { position: [0.64, 0.34, 0], quaternion: [0, 0, 0, 1e-9] },
    options: { minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: ['invalid-input'],
    allowedReasons: ['invalid-target'],
    expectedFailurePhase: 'precheck',
    expectationNote: 'invalid-input/invalid-target；范数近 0 与零四元数同等处理。',
  },
  {
    id: 'invalid-seed-non-finite',
    category: 'invalid-input',
    title: '无效输入 · 种子含 NaN',
    description: '目标为可达高位位姿，显式种子数组内某元素为 NaN；应归为 invalid-input/invalid-seed。',
    target: V01_WORKBENCH_TASK_TARGETS.high,
    options: { seeds: [[0.1, Number.NaN, 0.7, 0, -0.8, 0]], minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: ['invalid-input'],
    allowedReasons: ['invalid-seed'],
    expectedFailurePhase: 'seed-validation',
    expectationNote: 'invalid-input/invalid-seed；不进入迭代，不得静默丢弃坏种子后继续求解。',
  },
  {
    id: 'invalid-seed-wrong-length',
    category: 'invalid-input',
    title: '无效输入 · 种子长度不足',
    description: '目标为可达高位位姿，显式种子长度 3（应为 6）；应归为 invalid-input/invalid-seed。',
    target: V01_WORKBENCH_TASK_TARGETS.high,
    options: { seeds: [[0.1, -0.3, 0.7]], minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: ['invalid-input'],
    allowedReasons: ['invalid-seed'],
    expectedFailurePhase: 'seed-validation',
    expectationNote: 'invalid-input/invalid-seed；旧实现会过滤掉错长度种子并剩余空列表，现明确为输入非法。',
  },
  {
    id: 'invalid-seed-out-of-limits',
    category: 'invalid-input',
    title: '无效输入 · 种子越出关节限位',
    description: '目标为可达高位位姿，显式种子 J3=3.0 rad 超过上限 155°（2.7053 rad）；应归为 invalid-input/invalid-seed（不再静默钳位）。',
    target: V01_WORKBENCH_TASK_TARGETS.high,
    options: { seeds: [[0.1, -0.3, 3.0, 0, -0.8, 0]], minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: ['invalid-input'],
    allowedReasons: ['invalid-seed'],
    expectedFailurePhase: 'seed-validation',
    expectationNote: 'invalid-input/invalid-seed；种子必须落在关节限位内（含 1e-9 容差后钳回边界）。',
  },
  {
    id: 'invalid-seed-empty',
    category: 'invalid-input',
    title: '无效输入 · 空种子列表',
    description: '目标为可达高位位姿，显式 seeds=[]；应归为 invalid-input/invalid-seed。',
    target: V01_WORKBENCH_TASK_TARGETS.high,
    options: { seeds: [], minY: V01_MIN_Y, recordAttempts: true },
    allowedStatuses: ['invalid-input'],
    allowedReasons: ['invalid-seed'],
    expectedFailurePhase: 'seed-validation',
    expectationNote: 'invalid-input/invalid-seed；空种子不是“默认种子”，调用方须显式省略 seeds 才会使用默认生成器。',
  },
]

/** 全部 40 个固定样例（顺序固定：常规可达 → 限位附近 → 近奇异 → 超界 → 未收敛 → 无效输入）。 */
export const V01_IK_CASES: readonly V01CaseDefinition[] = [
  ...REGULAR_FK_SPECS.map(buildFkCase),
  ...WORKBENCH_FK_SPECS.map(buildFkCase),
  ...NEAR_LIMIT_FK_SPECS.map(buildFkCase),
  ...NEAR_SINGULAR_FK_SPECS.map(buildFkCase),
  ...UNREACHABLE_CASES,
  ...NOT_CONVERGED_CASES,
  ...INVALID_INPUT_CASES,
]

/** 重复性校验在测试中使用的代表样例（脚本另对全部样例重复两次）。 */
export const V01_REPEATABILITY_CASE_IDS: readonly string[] = [
  'reachable-fk-02',
  'reachable-workbench-pick',
  'near-limit-j5-lower',
  'near-singular-wrist-j5-0.01rad',
  'unreachable-beyond-reach',
  'unreachable-below-mount-plane',
  'not-converged-iteration-budget-zero',
  'invalid-target-non-finite-position',
  'invalid-seed-wrong-length',
]

export function getV01Case(id: string): V01CaseDefinition {
  const found = V01_IK_CASES.find((item) => item.id === id)
  if (!found) throw new Error(`未知 V0.1-3 IK 样例: ${id}`)
  return found
}

/** 用夹具中的目标与选项运行一次（recordAttempts 等选项完全按样例声明，不做额外改写）。 */
export function runV01Case(def: V01CaseDefinition): IKResult {
  return solveIK(V01_ROBOT, def.target, def.options)
}

/** 对照用：不传 recordAttempts（即默认关闭），用于验证诊断开关不改变求解结果。 */
export function runV01CaseWithoutAttempts(def: V01CaseDefinition): IKResult {
  const options: IKOptions = { ...def.options }
  delete options.recordAttempts
  return solveIK(V01_ROBOT, def.target, options)
}

// ---------------------------------------------------------------------------
// 通用序列化 / 规范化工具
// ---------------------------------------------------------------------------

/** 递归收集不可 JSON 序列化的内容（非有限数字、undefined、非普通对象等）。 */
export function collectJsonIssues(value: unknown, path = '$'): string[] {
  const issues: string[] = []
  const visit = (item: unknown, at: string): void => {
    if (item === null) return
    if (typeof item === 'number') {
      if (!Number.isFinite(item)) issues.push(`${at}: 非有限数字 ${String(item)}`)
      return
    }
    if (typeof item === 'string' || typeof item === 'boolean') return
    if (Array.isArray(item)) {
      item.forEach((entry, index) => visit(entry, `${at}[${index}]`))
      return
    }
    if (typeof item === 'object') {
      const proto = Object.getPrototypeOf(item)
      if (proto !== Object.prototype && proto !== null) {
        issues.push(`${at}: 非普通对象（原型 ${String(proto?.constructor?.name ?? 'null')}）`)
        return
      }
      for (const [key, entry] of Object.entries(item as Record<string, unknown>)) {
        if (entry === undefined) {
          issues.push(`${at}.${key}: undefined`)
          continue
        }
        visit(entry, `${at}.${key}`)
      }
      return
    }
    issues.push(`${at}: 不可序列化类型 ${typeof item}`)
  }
  visit(value, path)
  return issues
}

/**
 * 规范化 JSON：对象键排序、非有限数字用 `#nonfinite:NaN` / `#nonfinite:Infinity` 字符串标记。
 * 用于重复性逐字段比较（无效输入样例的输入含 NaN/Infinity，普通 JSON.stringify 会丢失信息）。
 */
export function canonicalJson(value: unknown): string {
  return JSON.stringify(toCanonical(value))
}

function toCanonical(value: unknown): unknown {
  if (typeof value === 'number') return Number.isFinite(value) ? value : `#nonfinite:${String(value)}`
  if (Array.isArray(value)) return value.map(toCanonical)
  if (value !== null && typeof value === 'object') {
    const out: Record<string, unknown> = {}
    for (const key of Object.keys(value as Record<string, unknown>).sort()) {
      const entry = (value as Record<string, unknown>)[key]
      if (entry === undefined) continue
      out[key] = toCanonical(entry)
    }
    return out
  }
  return value
}

/**
 * 把结果转为报告用的普通 JSON 可存结构（无效输入不虚报残差：记 null 并注明 raw sentinel）。
 * 注意：原始 IKResult 的 positionError/orientationError 在 invalid-input 下为有限占位值
 * IK_UNCOMPUTED_RESIDUAL（Number.MAX_VALUE），保证 JSON 往返安全；报告层将其显示为 null。
 */
export interface V01AttemptSummaryView extends IKAttemptSummary {
  positionErrorMm: number
  orientationErrorDeg: number
  limitMarginDeg: number
}

export interface V01ActualView {
  status: IKStatus
  reason: IKReason
  iterations: number
  seedsTried: number
  usedSeedIndex: number
  joints: number[] | null
  lastJoints: number[] | null
  failurePhase: IKFailurePhase | null
  limitMarginRad: number | null
  limitMarginDeg: number | null
  singularity: IKSingularityMetrics | null
  /** 报告层残差（m / mm / rad / deg）；invalid-input 或未计算时为 null。 */
  positionErrorM: number | null
  positionErrorMm: number | null
  orientationErrorRad: number | null
  orientationErrorDeg: number | null
  residualComputed: boolean
  residualNote: string
  /** 仅 solved：由 FK 独立回代得到的残差，用于与求解器报告值交叉核对。 */
  recomputed?: { positionErrorM: number; positionErrorMm: number; orientationErrorRad: number; orientationErrorDeg: number }
  attempts?: V01AttemptSummaryView[]
}

function toAttemptView(attempt: IKAttemptSummary): V01AttemptSummaryView {
  return {
    ...attempt,
    lastJoints: [...attempt.lastJoints],
    positionErrorMm: attempt.positionError * 1000,
    orientationErrorDeg: radToDeg(attempt.orientationError),
    limitMarginDeg: radToDeg(attempt.limitMarginRad),
  }
}

/** 把原始 IKResult 转为报告 / 测试使用的普通结构（仍为纯数据，可直接 JSON.stringify）。 */
export function summarizeV01Result(def: V01CaseDefinition, result: IKResult): V01ActualView {
  const invalidInput = result.status === 'invalid-input'
  const residualComputed = !invalidInput && result.positionError !== IK_UNCOMPUTED_RESIDUAL && result.orientationError !== IK_UNCOMPUTED_RESIDUAL
  const base: V01ActualView = {
    status: result.status,
    reason: result.reason,
    iterations: result.iterations,
    seedsTried: result.seedsTried,
    usedSeedIndex: result.usedSeedIndex,
    joints: result.joints ? [...result.joints] : null,
    lastJoints: result.lastJoints ? [...result.lastJoints] : null,
    failurePhase: result.failurePhase,
    limitMarginRad: result.limitMarginRad,
    limitMarginDeg: result.limitMarginRad === null ? null : radToDeg(result.limitMarginRad),
    singularity: result.singularity,
    positionErrorM: residualComputed ? result.positionError : null,
    positionErrorMm: residualComputed ? result.positionError * 1000 : null,
    orientationErrorRad: residualComputed ? result.orientationError : null,
    orientationErrorDeg: residualComputed ? radToDeg(result.orientationError) : null,
    residualComputed,
    residualNote: invalidInput
      ? 'invalid-input：无可评估末态；原始 IKResult 的 positionError/orientationError 为有限占位值 IK_UNCOMPUTED_RESIDUAL（Number.MAX_VALUE），报告层记 null。'
      : result.status === 'unreachable'
        ? 'unreachable 预检：残差来自零种子参考末态（非可用解），iterations 保持 0。'
        : result.status === 'not-converged'
          ? 'not-converged：残差来自 weightedError 最小的失败尝试末态（非可用解）。'
          : 'solved：求解器报告残差，另附 FK 独立回代 recomputed。',
  }
  if (result.status === 'solved' && result.joints) {
    const residual = evaluatePoseError(V01_ROBOT, result.joints, def.target)
    base.recomputed = {
      positionErrorM: residual.positionError,
      positionErrorMm: residual.positionError * 1000,
      orientationErrorRad: residual.orientationError,
      orientationErrorDeg: radToDeg(residual.orientationError),
    }
  }
  if (result.attempts) base.attempts = result.attempts.map(toAttemptView)
  return base
}

// ---------------------------------------------------------------------------
// 校验函数（脚本与测试共用）
// ---------------------------------------------------------------------------

function checkSingularityMetrics(
  metrics: IKSingularityMetrics,
  add: (ok: boolean, message: string) => void,
  label = 'singularity',
): void {
  const values = metrics.singularValues
  add(Array.isArray(values) && values.length > 0, `${label}.singularValues 为空`)
  add(values.every((value) => Number.isFinite(value) && value >= 0), `${label}.singularValues 含非有限值或负数`)
  add(values.every((value, index) => index === 0 || value <= values[index - 1] + 1e-12), `${label}.singularValues 未降序`)
  const max = values[0] ?? 0
  const min = values[values.length - 1] ?? 0
  add(approxEqual(metrics.maxSingularValue, max, 1e-12), `${label}.maxSingularValue 与 singularValues[0] 不一致`)
  add(approxEqual(metrics.minSingularValue, min, 1e-12), `${label}.minSingularValue 与末项不一致`)
  const rankDeficient = !(max > 0) || !(min > 0) || min / max < IK_RANK_DEFICIENT_RELATIVE
  if (metrics.conditionNumber === null) {
    add(rankDeficient, `${label}.conditionNumber=null 但未达秩亏阈值`)
  } else {
    add(!rankDeficient, `${label}.conditionNumber 应为 null（数值秩亏/无界）`)
    add(
      Number.isFinite(metrics.conditionNumber) && approxEqual(metrics.conditionNumber, max / min, Math.max(1e-9, (max / min) * 1e-9)),
      `${label}.conditionNumber 应等于 max/min`,
    )
  }
  const product = values.reduce((total, value) => total * value, 1)
  add(
    Number.isFinite(metrics.manipulability) && approxEqual(metrics.manipulability, product, Math.max(1e-12, metrics.manipulability * 1e-9)),
    `${label}.manipulability 应等于奇异值之积`,
  )
  add(
    metrics.nearSingular === (metrics.conditionNumber === null || metrics.conditionNumber >= IK_NEAR_SINGULAR_CONDITION),
    `${label}.nearSingular 与阈值判据不一致`,
  )
}

function checkAttempts(
  def: V01CaseDefinition,
  result: IKResult,
  add: (ok: boolean, message: string) => void,
): void {
  if (result.attempts === undefined) {
    add(def.options.recordAttempts !== true, 'recordAttempts=true 时缺少 attempts')
    return
  }
  add(def.options.recordAttempts === true, '未开启 recordAttempts 却出现 attempts')
  const attempts = result.attempts
  add(attempts.length === result.seedsTried, `attempts 数量 ${attempts.length} 应等于 seedsTried ${result.seedsTried}`)
  attempts.forEach((attempt, index) => {
    const at = `attempts[${index}]`
    add(attempt.seedIndex === index, `${at}.seedIndex 应为 ${index}`)
    add(typeof attempt.solved === 'boolean', `${at}.solved 应为布尔值`)
    add(attempt.reason === 'converged' ? attempt.solved : !attempt.solved, `${at}.reason 与 solved 不一致`)
    add(Number.isInteger(attempt.iterations) && attempt.iterations >= 0, `${at}.iterations 非法`)
    add(
      Number.isFinite(attempt.positionError) && Number.isFinite(attempt.orientationError) && Number.isFinite(attempt.weightedError),
      `${at} 残差非有限`,
    )
    add(Array.isArray(attempt.lastJoints) && attempt.lastJoints.length === SIX_R_JOINT_COUNT, `${at}.lastJoints 长度错误`)
    if (attempt.lastJoints.length === SIX_R_JOINT_COUNT) {
      add(isWithinLimits(V01_ROBOT, attempt.lastJoints), `${at}.lastJoints 超出关节限位`)
      const margin = jointLimitMargin(V01_ROBOT, attempt.lastJoints)
      add(approxEqual(attempt.limitMarginRad, margin, 1e-12), `${at}.limitMarginRad 与 lastJoints 不一致`)
      add(attempt.atJointLimit === (attempt.limitMarginRad <= IK_AT_LIMIT_EPS), `${at}.atJointLimit 与 limitMarginRad 不一致`)
    }
    const expectedWeighted = Math.hypot(
      attempt.positionError * IK_DEFAULT_SOLVER_OPTIONS.positionWeight,
      attempt.orientationError * IK_DEFAULT_SOLVER_OPTIONS.orientationWeight,
    )
    add(
      approxEqual(attempt.weightedError, expectedWeighted, Math.max(1e-9, expectedWeighted * 1e-9)),
      `${at}.weightedError 与默认权重不一致`,
    )
  })
  if (result.status === 'solved') {
    add(result.seedsTried === result.usedSeedIndex + 1, 'solved 时 seedsTried 应等于 usedSeedIndex + 1')
    const solvedAttempt = attempts.find((attempt) => attempt.solved)
    add(solvedAttempt !== undefined && solvedAttempt.seedIndex === result.usedSeedIndex, 'solved 的 usedSeedIndex 应指向成功 attempt')
    if (solvedAttempt && result.joints) {
      add(sameNumbers(solvedAttempt.lastJoints, result.joints), '成功 attempt 的 lastJoints 应等于解')
      add(solvedAttempt.reason === 'converged', '成功 attempt 的 reason 应为 converged')
    }
  }
  if (result.status === 'not-converged') {
    const best = attempts.find((attempt) => attempt.seedIndex === result.usedSeedIndex)
    add(best !== undefined && !best.solved, 'not-converged 的 usedSeedIndex 应指向失败 attempt')
    if (best) {
      add(result.lastJoints !== null && sameNumbers(best.lastJoints, result.lastJoints), 'not-converged 的 lastJoints 应等于最佳失败 attempt 末态')
      add(approxEqual(best.positionError, result.positionError, 1e-12), 'not-converged 的 positionError 应等于最佳失败 attempt')
      add(approxEqual(best.orientationError, result.orientationError, 1e-12), 'not-converged 的 orientationError 应等于最佳失败 attempt')
      add(best.iterations === result.iterations, 'not-converged 的 iterations 应等于最佳失败 attempt')
      add(best.reason === result.reason, 'not-converged 的 reason 应等于最佳失败 attempt')
      add(attempts.every((attempt) => attempt.weightedError >= best.weightedError - 1e-12), 'not-converged 末态应取 weightedError 最小的失败尝试')
    }
  }
  if (result.status === 'unreachable' || result.status === 'invalid-input') {
    add(attempts.length === 0, `${result.status} 的 attempts 应为空（预检/校验未尝试种子）`)
  }
}

/**
 * 校验单个样例结果是否满足 V0.1-3 矩阵约定。返回全部违反项，便于脚本/测试定位；
 * 不做“为了通过而放宽”的兜底：阈值、限位、测地角与诊断字段都按声明检查。
 */
export function checkV01CaseOutcome(def: V01CaseDefinition, result: IKResult): V01CaseCheck {
  const violations: string[] = []
  const add = (ok: boolean, message: string): void => {
    if (!ok) violations.push(message)
  }

  // 1. 通用字段与普通可序列化
  const requiredKeys: (keyof IKResult)[] = [
    'status',
    'reason',
    'joints',
    'iterations',
    'positionError',
    'orientationError',
    'usedSeedIndex',
    'seedsTried',
    'lastJoints',
    'limitMarginRad',
    'singularity',
    'failurePhase',
  ]
  for (const key of requiredKeys) add(result[key] !== undefined, `缺少字段 ${String(key)}`)
  add(result.joints === null || Array.isArray(result.joints), 'joints 应为数组或 null')
  add(
    result.lastJoints === null || (Array.isArray(result.lastJoints) && result.lastJoints.length === SIX_R_JOINT_COUNT),
    'lastJoints 应为 6 元数组或 null',
  )
  const jsonIssues = collectJsonIssues(result)
  add(jsonIssues.length === 0, `结果不是普通 JSON 可序列化对象：${jsonIssues.slice(0, 3).join('；')}`)

  // 2. 期望分类
  add(def.allowedStatuses.includes(result.status), `status=${result.status} 不在允许集合 [${def.allowedStatuses.join('/')}]`)
  add(def.allowedReasons.includes(result.reason), `reason=${result.reason} 不在允许集合 [${def.allowedReasons.join('/')}]`)

  // 3. lastJoints / limitMarginRad / singularity 三元组一致
  if (result.lastJoints !== null) {
    const lastJoints = result.lastJoints
    add(lastJoints.every((value) => Number.isFinite(value)), 'lastJoints 含非有限值')
    add(isWithinLimits(V01_ROBOT, lastJoints), 'lastJoints 超出关节限位')
    const margin = jointLimitMargin(V01_ROBOT, lastJoints)
    add(result.limitMarginRad !== null && approxEqual(result.limitMarginRad, margin, 1e-12), 'limitMarginRad 应等于 lastJoints 到最近限位的距离')
    add(result.limitMarginRad !== null && result.limitMarginRad >= 0, 'limitMarginRad 不应为负')
    if (result.singularity === null) {
      add(false, '有 lastJoints 时 singularity 不得为 null')
    } else {
      const expected = computeSingularityMetrics(V01_ROBOT, lastJoints)
      add(result.singularity.singularValues.length === expected.singularValues.length, 'singularity 奇异值个数应为 min(6, 6)=6')
      add(
        sameNumbers(result.singularity.singularValues, expected.singularValues, 1e-9),
        'singularity.singularValues 应与 lastJoints 的 geometricJacobian 计算结果一致',
      )
      add(approxEqual(result.singularity.maxSingularValue, expected.maxSingularValue, 1e-9), 'singularity.maxSingularValue 与 lastJoints 不一致')
      add(approxEqual(result.singularity.minSingularValue, expected.minSingularValue, 1e-9), 'singularity.minSingularValue 与 lastJoints 不一致')
      add(
        result.singularity.conditionNumber === null
          ? expected.conditionNumber === null
          : expected.conditionNumber !== null && approxEqual(result.singularity.conditionNumber, expected.conditionNumber, Math.max(1e-6, expected.conditionNumber * 1e-9)),
        'singularity.conditionNumber 与 lastJoints 不一致',
      )
      checkSingularityMetrics(result.singularity, add)
    }
  } else {
    add(result.limitMarginRad === null, '无 lastJoints 时 limitMarginRad 应为 null')
    add(result.singularity === null, '无 lastJoints 时 singularity 应为 null')
  }

  // 4. 成功率相关：joints / lastJoints / 残差 / 测地角 / 内部阈值
  if (result.status === 'solved') {
    add(result.failurePhase === null, 'success 的 failurePhase 应为 null')
    add(result.reason === 'converged', 'solved 的 reason 应为 converged')
    add(result.joints !== null, 'solved 必须给出 joints')
    if (result.joints !== null) {
      add(isWithinLimits(V01_ROBOT, result.joints), '解超出关节限位')
      add(result.lastJoints !== null && sameNumbers(result.lastJoints, result.joints, 0), 'solved 时 lastJoints 应等于解')
      const residual = evaluatePoseError(V01_ROBOT, result.joints, def.target)
      add(
        residual.positionError <= V01_FORMAL_THRESHOLDS.positionErrorM,
        `位置回代 ${(residual.positionError * 1000).toFixed(4)} mm 超过正式阈值 1.0 mm`,
      )
      add(
        residual.orientationError <= V01_FORMAL_THRESHOLDS.orientationErrorRad,
        `姿态回代 ${radToDeg(residual.orientationError).toFixed(4)}° 超过正式阈值 1.0°`,
      )
      add(approxEqual(residual.positionError, result.positionError, 1e-9), 'result.positionError 与 FK 独立回代不一致')
      add(approxEqual(residual.orientationError, result.orientationError, 1e-9), 'result.orientationError 与 FK 独立回代不一致')
      add(result.positionError <= IK_DEFAULT_SOLVER_OPTIONS.positionTolerance + 1e-12, 'solved 但位置残差超过内部 0.5 mm 停止条件')
      add(
        result.orientationError <= IK_DEFAULT_SOLVER_OPTIONS.orientationTolerance + 1e-12,
        'solved 但姿态残差超过内部 2 mrad 停止条件',
      )
      const fk = forwardKinematics(V01_ROBOT, result.joints)
      const dot = Math.min(
        1,
        Math.abs(fk.tcp.quaternion.reduce((sum, value, index) => sum + value * def.target.quaternion[index], 0)),
      )
      const geodesic = 2 * Math.acos(dot)
      add(approxEqual(geodesic, result.orientationError, 1e-9), 'orientationError 不是真实测地角 2·acos(|q_t·q_c|)')
    }
  } else {
    add(result.joints === null, `${result.status} 时 joints 必须为 null（不得返回可用解）`)
  }

  // 5. 失败阶段 / 残差有限性
  if (result.status === 'invalid-input') {
    add(result.failurePhase === def.expectedFailurePhase, `invalid-input 的 failurePhase 应为 ${String(def.expectedFailurePhase)}`)
    add(result.lastJoints === null, 'invalid-input 的 lastJoints 应为 null')
    add(result.limitMarginRad === null, 'invalid-input 的 limitMarginRad 应为 null')
    add(result.singularity === null, 'invalid-input 的 singularity 应为 null')
    add(result.iterations === 0 && result.seedsTried === 0 && result.usedSeedIndex === -1, 'invalid-input 不应进入迭代/种子尝试')
    add(
      result.positionError === IK_UNCOMPUTED_RESIDUAL && result.orientationError === IK_UNCOMPUTED_RESIDUAL,
      'invalid-input 的残差应为有限占位值 IK_UNCOMPUTED_RESIDUAL',
    )
    add(result.attempts === undefined || result.attempts.length === 0, 'invalid-input 的 attempts 应为空')
  } else if (result.status === 'unreachable') {
    add(result.failurePhase === 'precheck', 'unreachable 的 failurePhase 应为 precheck')
    add(result.iterations === 0, 'unreachable 预检的 iterations 必须为 0')
    add(result.seedsTried === 0 && result.usedSeedIndex === -1, 'unreachable 预检不应尝试种子')
    add(Number.isFinite(result.positionError) && Number.isFinite(result.orientationError), 'unreachable 残差必须有限（零种子参考）')
    add(result.positionError !== IK_UNCOMPUTED_RESIDUAL || result.lastJoints === null, 'unreachable 有零种子末态时应给出其参考残差')
    if (result.lastJoints !== null) {
      add(result.lastJoints.every((value) => value === 0), 'unreachable 的零种子参考末态应为全 0')
      const residual = evaluatePoseError(V01_ROBOT, result.lastJoints, def.target)
      add(approxEqual(residual.positionError, result.positionError, 1e-9), 'unreachable 参考 positionError 应等于零种子末态回代残差')
      add(approxEqual(residual.orientationError, result.orientationError, 1e-9), 'unreachable 参考 orientationError 应等于零种子末态回代残差')
    }
  } else if (result.status === 'not-converged') {
    add(result.failurePhase === 'iteration', '迭代阶段 not-converged 的 failurePhase 应为 iteration')
    add(Number.isFinite(result.positionError) && Number.isFinite(result.orientationError), 'not-converged 残差必须有限')
    add(
      result.positionError !== IK_UNCOMPUTED_RESIDUAL && result.orientationError !== IK_UNCOMPUTED_RESIDUAL,
      'not-converged 必须保留真实残差，不能是未计算占位值',
    )
    add(result.lastJoints !== null, 'not-converged 必须保留最佳失败尝试的 lastJoints')
    if (result.lastJoints !== null) {
      const residual = evaluatePoseError(V01_ROBOT, result.lastJoints, def.target)
      add(approxEqual(residual.positionError, result.positionError, 1e-9), 'not-converged 的 positionError 应等于 lastJoints 回代位置残差')
      add(
        approxEqual(residual.orientationError, result.orientationError, 1e-9),
        'not-converged 的 orientationError 应等于 lastJoints 回代姿态测地角',
      )
    }
    add(
      result.positionError > V01_FORMAL_THRESHOLDS.positionErrorM || result.orientationError > V01_FORMAL_THRESHOLDS.orientationErrorRad,
      'not-converged 的残差不应已满足正式验收阈值',
    )
  } else {
    add(result.failurePhase === null, 'solved 的 failurePhase 应为 null')
  }

  // 6. 分类专属约定
  switch (def.category) {
    case 'reachable': {
      add(result.status === 'solved', '常规可达样例必须 solved')
      add(result.reason === 'converged', '常规可达样例 reason 必须为 converged')
      add(result.usedSeedIndex >= 0 && result.seedsTried >= 1, '常规可达样例应记录有效种子索引')
      break
    }
    case 'near-limit': {
      const sourceMarginDeg = def.source?.limitMarginDeg
      add(
        sourceMarginDeg !== undefined && sourceMarginDeg >= 1 - 1e-9 && sourceMarginDeg <= 3 + 1e-9,
        `限位附近样例的源构型最小限位余量应落在 1–3°（实际 ${sourceMarginDeg === undefined ? '未给出' : sourceMarginDeg.toFixed(4)}°）`,
      )
      add(
        result.status === 'solved' || result.status === 'not-converged',
        '限位附近样例须给出 solved 或 not-converged 的明确结果',
      )
      if (result.status === 'not-converged') {
        add(result.reason === 'iteration-limit' || result.reason === 'joint-limit' || result.reason === 'stagnated', '限位附近 not-converged 的 reason 应为迭代/限位/停滞之一')
        add(result.lastJoints !== null, '限位附近 not-converged 必须保留末态 lastJoints')
        add(result.attempts !== undefined && result.attempts.length > 0, '限位附近 not-converged 必须保留 attempts')
      }
      break
    }
    case 'near-singular': {
      add(result.singularity !== null, '近奇异样例必须给出 lastJoints 处的 singularity')
      if (result.singularity) {
        add(result.singularity.nearSingular === true, '近奇异样例的 nearSingular 应为 true')
        add(
          result.singularity.conditionNumber === null || result.singularity.conditionNumber >= IK_NEAR_SINGULAR_CONDITION,
          '近奇异样例的 conditionNumber 应为 null（秩亏）或 ≥100',
        )
      }
      add(
        result.status === 'solved' || result.status === 'not-converged',
        '近奇异样例须给出 solved 或 not-converged 的明确结果',
      )
      if (result.status === 'not-converged') {
        add(result.reason === 'iteration-limit' || result.reason === 'joint-limit' || result.reason === 'stagnated', '近奇异 not-converged 的 reason 应为迭代/限位/停滞之一')
        add(result.lastJoints !== null, '近奇异 not-converged 必须保留末态 lastJoints')
        add(result.attempts !== undefined && result.attempts.length > 0, '近奇异 not-converged 必须保留 attempts')
      }
      break
    }
    case 'unreachable': {
      add(result.status === 'unreachable', '几何超界样例必须 unreachable')
      add(result.reason === def.allowedReasons[0], `几何超界样例 reason 应为 ${def.allowedReasons[0]}`)
      add(def.source?.kind === 'fixed', '几何超界样例应标记为固定目标')
      break
    }
    case 'not-converged': {
      add(result.status === 'not-converged', '数值未收敛样例必须 not-converged')
      add(result.reason === 'iteration-limit', 'maxIterations=0 的数值未收敛样例 reason 应为 iteration-limit')
      add(result.iterations === 0, 'maxIterations=0 的数值未收敛样例 iterations 应为 0')
      add(result.seedsTried === 1 && result.usedSeedIndex === 0, '固定单种子样例 seedsTried=1、usedSeedIndex=0')
      add(result.joints === null, '数值未收敛样例不得返回解')
      add(result.lastJoints !== null, '数值未收敛样例必须保留末态 lastJoints')
      add(result.attempts !== undefined && result.attempts.length === 1, '数值未收敛样例 attempts 应非空且含 1 项')
      const fixedSeed = def.options.seeds?.[0]
      if (fixedSeed && result.lastJoints) {
        const clamped = fixedSeed.map((value, index) => clampJoint(V01_ROBOT, value, index))
        add(sameNumbers(result.lastJoints, clamped, 1e-12), 'maxIterations=0 时 lastJoints 应等于固定种子末态')
      }
      add(result.positionError > V01_FORMAL_THRESHOLDS.positionErrorM, '未收敛样例位置残差应大于正式阈值')
      break
    }
    case 'invalid-input': {
      add(result.status === 'invalid-input', '无效输入样例必须 invalid-input')
      const reason = def.allowedReasons[0]
      add(result.reason === reason, `无效输入样例 reason 应为 ${reason}`)
      break
    }
  }

  // 7. 尝试摘要
  checkAttempts(def, result, add)

  // 8. 默认种子策略的 seedsTried / usedSeedIndex 约束（显式种子样例除外）
  if (def.options.seeds === undefined && (result.status === 'solved' || result.status === 'not-converged')) {
    const seeds = generateDefaultSeeds(V01_ROBOT, def.target)
    add(seeds.length > 0, '默认种子生成结果不应为空')
    add(result.seedsTried >= 1 && result.seedsTried <= seeds.length, `seedsTried=${result.seedsTried} 超出默认种子数 ${seeds.length}`)
    if (result.status === 'solved') {
      add(result.usedSeedIndex >= 0 && result.usedSeedIndex < seeds.length, 'usedSeedIndex 超出默认种子范围')
      add(result.seedsTried === result.usedSeedIndex + 1, 'solved 时 seedsTried 应等于 usedSeedIndex + 1')
    } else {
      add(result.seedsTried === seeds.length, 'not-converged 应尝试全部默认种子')
      add(result.usedSeedIndex >= 0 && result.usedSeedIndex < seeds.length, 'not-converged 的 usedSeedIndex 应在默认种子范围内')
    }
  }

  return { pass: violations.length === 0, violations }
}

/** 常用断言式入口：不通过时抛出包含全部违反项的错误（脚本/测试可选用）。 */
export function assertV01CaseOutcome(def: V01CaseDefinition, result: IKResult): V01CaseCheck {
  const check = checkV01CaseOutcome(def, result)
  if (!check.pass) {
    throw new Error(`V0.1-3 IK 样例 ${def.id} 未通过：\n- ${check.violations.join('\n- ')}`)
  }
  return check
}

/** 样例的普通 JSON 输入快照（含输入、期望、源构型；无效输入中的 NaN/Infinity 由 JSON replacer 转为字符串标记）。 */
export function describeV01CaseInput(def: V01CaseDefinition): {
  target: Pose
  options: IKOptions
  source: V01CaseSource | null
  nextDefaultSeedCount: number | null
} {
  let nextDefaultSeedCount: number | null = null
  const targetFinite = [...def.target.position, ...def.target.quaternion].every((value) => Number.isFinite(value))
  const quaternionNorm = Math.hypot(...def.target.quaternion)
  // 只有目标合法且不传 seeds 时，默认种子数才有意义（非法目标/显式种子样例记 null）。
  if (def.options.seeds === undefined && targetFinite && Number.isFinite(quaternionNorm) && quaternionNorm >= IK_MIN_QUATERNION_NORM) {
    nextDefaultSeedCount = generateDefaultSeeds(V01_ROBOT, def.target).length
  }
  return {
    target: { position: [...def.target.position] as Vec3, quaternion: [...def.target.quaternion] as Quat },
    options: { ...def.options, ...(def.options.seeds ? { seeds: def.options.seeds.map((seed) => [...seed]) } : {}) },
    source: def.source ?? null,
    nextDefaultSeedCount,
  }
}

/** 统计信息辅助：返回 [最小值, 最大值]；空数组返回 null。 */
export function minMax(values: readonly number[]): { min: number; max: number } | null {
  if (values.length === 0) return null
  let min = values[0]
  let max = values[0]
  for (const value of values) {
    if (value < min) min = value
    if (value > max) max = value
  }
  return { min, max }
}

/** 近奇异阈值标定依据（报告与测试共用）。 */
export const V01_NEAR_SINGULAR_THRESHOLD_NOTE =
  'nearSingular = conditionNumber === null（σmin/σmax < 1e-9，数值秩亏）或 conditionNumber ≥ 100。' +
  '依据：常规可达 15 个样例在 lastJoints 处实测条件数 7.42–23.89、均 nearSingular=false；' +
  '近奇异 5 个样例实测 184.91–52458.01、均 nearSingular=true（其中 J5=0 的源构型 σmin=0、condition=null，求解末态落在 J5≈0 附近）。' +
  '阈值 100 位于两组实测之间（约为常规最大值的 4.2 倍、近奇异最小值的 0.54 倍），并与 1e-9 相对秩亏阈值配合；' +
  '最终数值见 ik-matrix.json 的 summary.nearSingular。'
