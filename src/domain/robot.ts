import type { Vec3 } from './math'
import { degToRad, vec3Length } from './math'

export interface JointDefinition {
  /** 稳定关节 ID：J1…J7。 */
  id: string
  /** 界面显示名。 */
  label: string
  /** 工程短名。 */
  name: string
  /** 关节运动轴，定义在旋转前的关节局部坐标系中。 */
  axis: Vec3
  /** 相对上一个关节旋转后坐标系的固定平移（m）。 */
  offset: Vec3
  /** 下限（rad，包含）。 */
  min: number
  /** 上限（rad，包含）。 */
  max: number
}

export type RobotFamily = '3r-level' | '6r' | '6r-wide' | '7r'
export type OrientationMode = 'full' | 'yaw-coupled'

/**
 * 被动关节：由主动关节角唯一决定，不占自由度、不参与 IK 求解。
 * 3R 的调平腕保证工具始终竖直朝下，工具偏航严格等于 J1。
 */
export interface PassiveJointDefinition {
  id: string
  label: string
  name: string
  /** 关节轴，定义在上一个关节旋转后的局部坐标系中。 */
  axis: Vec3
  /** 相对上一个关节旋转后坐标系的固定平移（m）。 */
  offset: Vec3
  /** 给定主动关节角（rad）时被动关节的角度（rad）。 */
  angle: (joints: readonly number[]) => number
}

/** 连杆碰撞胶囊：from/to 为 fk.chain 下标（含被动关节）。 */
export interface LinkCollisionDefinition {
  id: string
  from: number
  to: number
  radius: number
}

export interface RobotDefinition {
  id: string
  name: string
  /** 顶栏 / HUD / 品牌区使用的短名。 */
  shortName: string
  model: string
  /** 主动自由度数。 */
  dof: 3 | 6 | 7
  family: RobotFamily
  /** full = 全姿态（带腕部回转）；yaw-coupled = 工具偏航由 J1 决定（3R）。 */
  orientationMode: OrientationMode
  joints: JointDefinition[]
  passiveJoints?: PassiveJointDefinition[]
  /** 法兰坐标系到工具中心点（夹爪夹持中心）的固定平移（m）。 */
  toolOffset: Vec3
  /** 第二关节中心到末端的最大伸直长度（m）；3R 为到被动腕心的平面臂展。 */
  reachRadius: number
  /** 平行夹爪的几何配置；渲染、抓取开度与碰撞包络共用同一组参数。 */
  gripper: GripperDefinition
  /** 默认安全待机角（度）；自动序列由此出发并回到此位。 */
  homeJointsDeg: readonly number[]
  /** 连杆碰撞胶囊（世界系由 fk.chain 驱动；夹爪 OBB 由 gripper 包络生成）。 */
  linkVolumes: readonly LinkCollisionDefinition[]
}

export interface GripperDefinition {
  /** 夹爪完全闭合时两指安装中心到工具轴线的半间距（m）。 */
  closedHalfSpan: number
  /** 从闭合到全开，单指沿工具局部 Z 轴的行程（m）。 */
  openTravel: number
  /** 指垫内表面相对指座中心的偏移量（m）。 */
  padInnerOffset: number
  /** 指块沿局部 Z 轴的半宽，用于外包络碰撞体积（m）。 */
  fingerOuterHalfWidth: number
  /** 闭合时的最小可夹持宽度（m）。 */
  minGraspWidth: number
  /** 全开时的最大可夹持宽度（m）。 */
  maxGraspWidth: number
  /** 夹爪包络相对 TCP 的中心沿工具轴偏移（m，负值指向法兰）。 */
  envelopeCenterX: number
  /** 夹爪包络沿工具轴的半长（m）。 */
  envelopeHalfLength: number
  /** 夹爪包络沿局部 Y 轴的半高（m）。 */
  envelopeHalfHeight: number
}

const AXIS_X: Vec3 = [1, 0, 0]
const AXIS_Y: Vec3 = [0, 1, 0]
const AXIS_Z: Vec3 = [0, 0, 1]

/** 四套机械臂共用的平行夹爪；与 6R 原参数一致，开度/抓取/碰撞包络同源。 */
const STANDARD_GRIPPER: GripperDefinition = {
  closedHalfSpan: 0.018,
  openTravel: 0.046,
  padInnerOffset: 0.0145,
  fingerOuterHalfWidth: 0.018,
  minGraspWidth: 0.007,
  maxGraspWidth: 0.099,
  envelopeCenterX: -0.045,
  envelopeHalfLength: 0.05,
  envelopeHalfHeight: 0.048,
}

function joint(
  id: string,
  label: string,
  name: string,
  axis: Vec3,
  offset: Vec3,
  minDeg: number,
  maxDeg: number,
): JointDefinition {
  return {
    id,
    label,
    name,
    axis,
    offset,
    min: degToRad(minDeg),
    max: degToRad(maxDeg),
  }
}

/**
 * AXIS-3R 原创紧凑串联构型：Y–Z–Z + 被动调平腕（Z）。
 * 变换约定：F_i = F_{i-1} · T(offset_i) · R(axis_i, q_i)；被动 J4 角度 = -(q2+q3)-π/2，
 * 因此工具始终竖直朝下且工具偏航 = J1 = 取/放方位角。TCP = F_4 · T(toolOffset)。
 * 主动关节位移累计在 J3 处 [0.50,0,0]；被动关节 J4 位于 [0.46,0,0]。
 * 参数为自设计教学尺度，不对应任何厂商的受保护模型。
 */
export const AXIS_3R: RobotDefinition = {
  id: 'axis-3r',
  name: 'AXIS-3R',
  shortName: 'AXIS-3R',
  model: 'AX-3R / LEVEL',
  dof: 3,
  family: '3r-level',
  orientationMode: 'yaw-coupled',
  joints: [
    joint('J1', '基座回转', 'BASE YAW', AXIS_Y, [0, 0, 0], -180, 180),
    joint('J2', '大臂俯仰', 'SHOULDER', AXIS_Z, [0, 0.38, 0], -115, 115),
    joint('J3', '小臂俯仰', 'ELBOW', AXIS_Z, [0.5, 0, 0], -155, 155),
  ],
  passiveJoints: [
    {
      id: 'J4',
      label: '被动调平腕',
      name: 'PASSIVE LEVELING WRIST',
      axis: AXIS_Z,
      offset: [0.46, 0, 0],
      angle: (joints) => -(joints[1] + joints[2]) - Math.PI / 2,
    },
  ],
  toolOffset: [0.14, 0, 0],
  reachRadius: 0,
  gripper: { ...STANDARD_GRIPPER },
  homeJointsDeg: [0, -15, 20],
  linkVolumes: [
    { id: 'turret', from: 0, to: 1, radius: 0.15 },
    { id: 'upperArm', from: 1, to: 2, radius: 0.075 },
    { id: 'forearm', from: 2, to: 3, radius: 0.062 },
    // 被动腕心处的球状胶囊，覆盖腕壳并搭接夹爪包络（工具下垂 0.14 m）。
    { id: 'wrist', from: 3, to: 3, radius: 0.057 },
  ],
}

/**
 * AXIS-6R 原创串联构型：Y–Z–Z–X–Z–X（世界坐标 Y 向上）。
 * 变换约定：F_i = F_{i-1} · T(offset_i) · R(axis_i, q_i)，TCP = F_6 · T(toolOffset)。
 * 参数为自设计教学尺度，不对应任何厂商的受保护模型。
 */
export const AXIS_6R: RobotDefinition = {
  id: 'axis-6r',
  name: 'AXIS-6R',
  shortName: 'AXIS-6R',
  model: 'AX-6R / 01',
  dof: 6,
  family: '6r',
  orientationMode: 'full',
  joints: [
    joint('J1', '基座回转', 'BASE YAW', AXIS_Y, [0, 0, 0], -180, 180),
    joint('J2', '大臂俯仰', 'SHOULDER', AXIS_Z, [0, 0.34, 0], -180, 180),
    joint('J3', '小臂俯仰', 'ELBOW', AXIS_Z, [0.41, 0, 0], -155, 155),
    joint('J4', '小臂滚转', 'FOREARM ROLL', AXIS_X, [0.355, 0, 0], -180, 180),
    joint('J5', '腕部俯仰', 'WRIST PITCH', AXIS_Z, [0.115, 0, 0], -160, 160),
    joint('J6', '末端回转', 'TOOL ROLL', AXIS_X, [0.085, 0, 0], -180, 180),
  ],
  toolOffset: [0.115, 0, 0],
  reachRadius: 0,
  gripper: { ...STANDARD_GRIPPER },
  // 旧安全位的 J5=-142° 会让腕节与夹爪折回嵌入小臂；改为小幅折腕、工具朝前下方的无碰撞待机位。
  homeJointsDeg: [6, -20, 40, 0, -45, 0],
  linkVolumes: [
    { id: 'turret', from: 0, to: 1, radius: 0.15 },
    { id: 'upperArm', from: 1, to: 2, radius: 0.094 },
    { id: 'forearm', from: 2, to: 3, radius: 0.077 },
    // J4→J5（滚转腕筒）与 J5→J6（腕部俯仰短节）分开建模：单根 J4→J6 弦胶囊在 J5 折弯时会漏掉腕节自交。
    { id: 'wristRoll', from: 3, to: 4, radius: 0.06 },
    { id: 'wristLink', from: 4, to: 5, radius: 0.054 },
  ],
}

/**
 * AXIS-6R WIDE：与 6R 同构型的加长版，臂展 1.46 m，用于更远工作位。
 * 关节轴顺序与限位风格与 6R 一致；连杆长度按宽域作业放大。
 */
export const AXIS_6RW: RobotDefinition = {
  id: 'axis-6rw',
  name: 'AXIS-6R WIDE',
  shortName: 'AXIS-6R WIDE',
  model: 'AX-6RW / 02',
  dof: 6,
  family: '6r-wide',
  orientationMode: 'full',
  joints: [
    joint('J1', '基座回转', 'BASE YAW', AXIS_Y, [0, 0, 0], -180, 180),
    joint('J2', '大臂俯仰', 'SHOULDER', AXIS_Z, [0, 0.4, 0], -180, 180),
    joint('J3', '小臂俯仰', 'ELBOW', AXIS_Z, [0.56, 0, 0], -155, 155),
    joint('J4', '小臂滚转', 'FOREARM ROLL', AXIS_X, [0.48, 0, 0], -180, 180),
    joint('J5', '腕部俯仰', 'WRIST PITCH', AXIS_Z, [0.16, 0, 0], -160, 160),
    joint('J6', '末端回转', 'TOOL ROLL', AXIS_X, [0.11, 0, 0], -180, 180),
  ],
  toolOffset: [0.15, 0, 0],
  reachRadius: 0,
  gripper: { ...STANDARD_GRIPPER },
  homeJointsDeg: [6, -20, 40, 0, -45, 0],
  linkVolumes: [
    { id: 'turret', from: 0, to: 1, radius: 0.16 },
    { id: 'upperArm', from: 1, to: 2, radius: 0.102 },
    { id: 'forearm', from: 2, to: 3, radius: 0.084 },
    { id: 'wristRoll', from: 3, to: 4, radius: 0.066 },
    { id: 'wristLink', from: 4, to: 5, radius: 0.059 },
  ],
}

/**
 * AXIS-7R 原创冗余构型：Y–Z–Z–Z–X–Z–X（三段俯仰 + 滚转-俯仰-滚转腕）。
 * 三个俯仰关节让平面臂在相同末端位姿下拥有多组解；腕部 J5/J7 提供工具自转。
 * 参数为自设计教学尺度，不对应任何厂商的受保护模型。
 */
export const AXIS_7R: RobotDefinition = {
  id: 'axis-7r',
  name: 'AXIS-7R',
  shortName: 'AXIS-7R',
  model: 'AX-7R / REDUNDANT',
  dof: 7,
  family: '7r',
  orientationMode: 'full',
  joints: [
    joint('J1', '基座回转', 'BASE YAW', AXIS_Y, [0, 0, 0], -180, 180),
    joint('J2', '肩部俯仰', 'SHOULDER', AXIS_Z, [0, 0.38, 0], -180, 180),
    joint('J3', '肘部俯仰', 'ELBOW', AXIS_Z, [0.42, 0, 0], -150, 150),
    joint('J4', '前臂俯仰', 'FOREARM PITCH', AXIS_Z, [0.36, 0, 0], -150, 150),
    joint('J5', '腕部滚转', 'WRIST ROLL', AXIS_X, [0.16, 0, 0], -180, 180),
    joint('J6', '腕部俯仰', 'WRIST PITCH', AXIS_Z, [0.09, 0, 0], -160, 160),
    joint('J7', '末端回转', 'TOOL ROLL', AXIS_X, [0.08, 0, 0], -180, 180),
  ],
  toolOffset: [0.12, 0, 0],
  reachRadius: 0,
  gripper: { ...STANDARD_GRIPPER },
  homeJointsDeg: [6, -20, 45, 10, 0, -45, 0],
  linkVolumes: [
    { id: 'turret', from: 0, to: 1, radius: 0.15 },
    { id: 'upperArm', from: 1, to: 2, radius: 0.088 },
    { id: 'forearm', from: 2, to: 3, radius: 0.068 },
    // J4→J5→J6（0.16 + 0.09）：前臂末端到腕部俯仰轴。
    { id: 'wrist', from: 3, to: 5, radius: 0.048 },
    // J6→J7（0.08）：腕部俯仰到末端回转；夹爪包络自 J7 起 0.025 m 内搭接。
    { id: 'toolLink', from: 5, to: 6, radius: 0.06 },
  ],
}

/** 从第二关节起累加各段连杆与工具，得到肩→TCP 的最大伸直长度。 */
function computeReachRadius(robot: Omit<RobotDefinition, 'reachRadius'>): number {
  const chainLength = robot.joints
    .slice(2)
    .reduce((sum, item) => sum + vec3Length(item.offset), 0)
  return chainLength + vec3Length(robot.toolOffset)
}

{
  // 3R：肩到被动腕心（0.50 + 0.46）的平面臂展，含 2 cm 预判余量。
  AXIS_3R.reachRadius = 0.98
  AXIS_6R.reachRadius = computeReachRadius(AXIS_6R)
  AXIS_6RW.reachRadius = computeReachRadius(AXIS_6RW)
  AXIS_7R.reachRadius = computeReachRadius(AXIS_7R)
}

export const ROBOT_CATALOG: readonly RobotDefinition[] = [AXIS_3R, AXIS_6R, AXIS_6RW, AXIS_7R]

export const DEFAULT_ROBOT_ID = 'axis-6r'

/** 按 id 取机械臂定义；未知 id 回退到默认 6R，避免旧本地状态导致界面崩溃。 */
export function getRobotDefinition(id: string): RobotDefinition {
  return ROBOT_CATALOG.find((robot) => robot.id === id) ?? AXIS_6R
}

/** 主动关节数（3R 为 4 节链是因为含被动调平腕）。 */
export function activeJointCount(robot: RobotDefinition): number {
  return robot.joints.length
}

/** 完整运动学链的关节数 = 主动关节 + 被动关节。 */
export function chainJointCount(robot: RobotDefinition): number {
  return robot.joints.length + (robot.passiveJoints?.length ?? 0)
}

/** 给定开度 a∈[0,1] 时两指内表面的开口宽度（m）。 */
export function gripperOpening(robot: RobotDefinition, aperture: number): number {
  const a = Math.min(1, Math.max(0, aperture))
  return 2 * (robot.gripper.closedHalfSpan + a * robot.gripper.openTravel - robot.gripper.padInnerOffset)
}

/** 夹持指定宽度工件需要的开度；超出夹爪活动范围时返回 null。 */
export function gripperApertureForWidth(robot: RobotDefinition, width: number): number | null {
  const g = robot.gripper
  if (width < g.minGraspWidth - 1e-9 || width > g.maxGraspWidth + 1e-9) return null
  return Math.min(1, Math.max(0, (width / 2 - g.closedHalfSpan + g.padInnerOffset) / g.openTravel))
}

/** 当前开度下夹爪最外侧在工具局部 Z 轴上的半跨度（m）。 */
export function gripperOuterHalfSpan(robot: RobotDefinition, aperture: number): number {
  const a = Math.min(1, Math.max(0, aperture))
  return robot.gripper.closedHalfSpan + a * robot.gripper.openTravel + robot.gripper.fingerOuterHalfWidth
}

export const JOINT_COUNT = 6 as const

/** 兼容旧代码：默认 6R 的安全待机角（度）。其他机械臂请用 robot.homeJointsDeg。 */
export const HOME_JOINTS_DEG: readonly number[] = AXIS_6R.homeJointsDeg

export function isWithinLimits(robot: RobotDefinition, joints: readonly number[]): boolean {
  if (joints.length !== robot.joints.length) return false
  return robot.joints.every((joint, index) => joints[index] >= joint.min - 1e-9 && joints[index] <= joint.max + 1e-9)
}

export function clampToLimits(robot: RobotDefinition, joints: readonly number[]): number[] {
  return robot.joints.map((joint, index) => Math.min(joint.max, Math.max(joint.min, joints[index] ?? 0)))
}

export function toolDownQuaternion(yawRad: number): [number, number, number, number] {
  // 先绕局部 Z 把工具 +X 轴旋转到世界 -Y，再绕世界 Y 赋予方位角 yaw。
  const half = yawRad / 2
  const qYaw = [0, Math.sin(half), 0, Math.cos(half)] as const
  const s = Math.SQRT1_2
  const qDown = [0, 0, -s, s] as const

  // q = qYaw * qDown（Hamilton 乘积，[x,y,z,w]）。
  const [ax, ay, az, aw] = qYaw
  const [bx, by, bz, bw] = qDown
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ]
}
