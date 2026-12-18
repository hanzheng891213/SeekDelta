import type { Vec3 } from './math'
import { degToRad, vec3Length } from './math'

export interface JointDefinition {
  /** 稳定关节 ID：J1…J6。 */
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

export interface RobotDefinition {
  id: string
  name: string
  model: string
  joints: JointDefinition[]
  /** 法兰坐标系到工具中心点（夹爪夹持中心）的固定平移（m）。 */
  toolOffset: Vec3
  /** 第二关节中心到 TCP 的最大伸直长度（m），用于明显超界预判。 */
  reachRadius: number
  /** 平行夹爪的几何配置；渲染、抓取开度与碰撞包络共用同一组参数。 */
  gripper: GripperDefinition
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

/**
 * AXIS-6R 原创串联构型：Y–Z–Z–X–Z–X（世界坐标 Y 向上）。
 * 变换约定：F_i = F_{i-1} · T(offset_i) · R(axis_i, q_i)，TCP = F_6 · T(toolOffset)。
 * 参数为自设计教学尺度，不对应任何厂商的受保护模型。
 */
export const AXIS_6R: RobotDefinition = {
  id: 'axis-6r',
  name: 'AXIS-6R',
  model: 'AX-6R / 01',
  joints: [
    {
      id: 'J1',
      label: '基座回转',
      name: 'BASE YAW',
      axis: AXIS_Y,
      offset: [0, 0, 0],
      min: degToRad(-175),
      max: degToRad(175),
    },
    {
      id: 'J2',
      label: '大臂俯仰',
      name: 'SHOULDER',
      axis: AXIS_Z,
      offset: [0, 0.34, 0],
      min: degToRad(-125),
      max: degToRad(125),
    },
    {
      id: 'J3',
      label: '小臂俯仰',
      name: 'ELBOW',
      axis: AXIS_Z,
      offset: [0.41, 0, 0],
      min: degToRad(-155),
      max: degToRad(155),
    },
    {
      id: 'J4',
      label: '小臂滚转',
      name: 'FOREARM ROLL',
      axis: AXIS_X,
      offset: [0.355, 0, 0],
      min: degToRad(-180),
      max: degToRad(180),
    },
    {
      id: 'J5',
      label: '腕部俯仰',
      name: 'WRIST PITCH',
      axis: AXIS_Z,
      offset: [0.115, 0, 0],
      min: degToRad(-160),
      max: degToRad(160),
    },
    {
      id: 'J6',
      label: '末端回转',
      name: 'TOOL ROLL',
      axis: AXIS_X,
      offset: [0.085, 0, 0],
      min: degToRad(-180),
      max: degToRad(180),
    },
  ],
  toolOffset: [0.115, 0, 0],
  reachRadius: 0,
  gripper: {
    closedHalfSpan: 0.018,
    openTravel: 0.046,
    padInnerOffset: 0.0145,
    fingerOuterHalfWidth: 0.018,
    minGraspWidth: 0.007,
    maxGraspWidth: 0.099,
    envelopeCenterX: -0.045,
    envelopeHalfLength: 0.05,
    envelopeHalfHeight: 0.048,
  },
}

// 从关节 2 起累加：肩 → 肘 → 腕 → 法兰 → TCP。
const chainLengthFromShoulder = AXIS_6R.joints
  .slice(2)
  .reduce((sum, joint) => sum + vec3Length(joint.offset), 0)
AXIS_6R.reachRadius = chainLengthFromShoulder + vec3Length(AXIS_6R.toolOffset)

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

/** 默认安全待机角（度）：高位置、工具近垂直向下，自动序列由此出发并回到此位。 */
export const HOME_JOINTS_DEG: readonly number[] = [6, -16, 78, 0, -142, 0]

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
