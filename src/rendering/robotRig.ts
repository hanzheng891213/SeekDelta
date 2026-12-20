import { Group, Vector3, type MeshStandardMaterial } from 'three'
import { AXIS_6R, type RobotDefinition } from '../domain/robot'
import type { Vec3 } from '../domain/math'
import type { SceneMaterials } from './sceneMaterials'
import {
  box,
  cableTube,
  cylinderAlong,
  cylinderY,
  extrudeProfile,
  roundedBox,
  torusAlong,
  type Point2,
} from './primitives'

export interface RobotRig {
  root: Group
  gripper: Group
  tcpAnchor: Group
  /** 主动关节对应的旋转组，长度 = robot.dof（3R 为 3，7R 为 7）。 */
  jointGroups: Group[]
  setJoints(joints: readonly number[]): void
  setAperture(aperture: number): void
  getTcpLocalPosition(target?: Vector3): Vector3
}

interface RobotMaterials {
  shell: MeshStandardMaterial
  secondary: MeshStandardMaterial
  joint: MeshStandardMaterial
  accent: MeshStandardMaterial
  metal: MeshStandardMaterial
  rubber: MeshStandardMaterial
}

const UPPER_ARM_PROFILE: readonly Point2[] = [
  [0.03, -0.068],
  [0.085, -0.092],
  [0.175, -0.082],
  [0.285, -0.059],
  [0.365, -0.045],
  [0.397, -0.02],
  [0.397, 0.02],
  [0.365, 0.045],
  [0.285, 0.059],
  [0.175, 0.082],
  [0.085, 0.092],
  [0.03, 0.068],
  [0.008, 0.03],
  [0.008, -0.03],
]

const FOREARM_PROFILE: readonly Point2[] = [
  [0.022, -0.052],
  [0.065, -0.07],
  [0.145, -0.065],
  [0.245, -0.054],
  [0.318, -0.04],
  [0.342, -0.022],
  [0.342, 0.022],
  [0.318, 0.04],
  [0.245, 0.054],
  [0.145, 0.065],
  [0.065, 0.07],
  [0.022, 0.052],
  [0.002, 0.026],
  [0.002, -0.026],
]

/** 6R 基准连杆长度（m）：用于把外观参数按 robot 偏移等比缩放，6R 时缩放系数恒为 1。 */
const BASE6R = {
  upper: 0.41,
  forearm: 0.355,
  wrist: 0.115,
  pitch: 0.085,
  tool: 0.115,
  shoulderY: 0.34,
  gripperTip: 0.117,
} as const

function createRobotMaterials(materials: SceneMaterials): RobotMaterials {
  return {
    shell: materials.standard('robot', { metalness: 0.62, roughness: 0.3 }),
    secondary: materials.standard('robotSecondary', { metalness: 0.58, roughness: 0.36 }),
    joint: materials.standard('robotJoint', { metalness: 0.72, roughness: 0.33 }),
    accent: materials.standard('robotAccent', { metalness: 0.35, roughness: 0.25 }, { role: 'robotAccent', intensity: 0.55 }),
    metal: materials.standard('metal', { metalness: 0.86, roughness: 0.24 }),
    rubber: materials.standard('rubber', { metalness: 0.05, roughness: 0.86 }),
  }
}

function vecLength(v: Vec3): number {
  return Math.hypot(v[0], v[1], v[2])
}

function scaleProfile(points: readonly Point2[], sx: number, sy: number): Point2[] {
  return points.map(([x, y]) => [x * sx, y * sy] as Point2)
}

/** 纯轴关节直接写欧拉角（与旧 6R 实现逐位一致）；一般轴用轴角四元数。 */
function setJointRotation(group: Group, axis: Vec3, angle: number): void {
  const [x, y, z] = axis
  if (Math.abs(x) > 0.999) group.rotation.set(angle * Math.sign(x), 0, 0)
  else if (Math.abs(y) > 0.999) group.rotation.set(0, angle * Math.sign(y), 0)
  else if (Math.abs(z) > 0.999) group.rotation.set(0, 0, angle * Math.sign(z))
  else group.quaternion.setFromAxisAngle(new Vector3(x, y, z).normalize(), angle)
}

/**
 * 原创程序化外观：所有尺寸由本文件自设计；运动学父子关系与 domain/robot.ts 一致，
 * 不依赖任何外部徽标、付费模型或下载网格。
 * - 6R：保持原有观感与尺寸；
 * - 6RW：同风格加长加粗，连杆按 robot 关节偏移等比放大；
 * - 3R：紧凑机身 + 被动调平连杆（工具始终竖直，J4 被动反转）；
 * - 7R：三段俯仰 + 滚转-俯仰-滚转腕的七轴外观。
 */
export function createRobotRig(
  materials: SceneMaterials,
  basePosition: readonly [number, number, number],
  robot: RobotDefinition = AXIS_6R,
): RobotRig {
  const m = createRobotMaterials(materials)
  switch (robot.family) {
    case '3r-level':
      return buildThreeAxisRig(m, basePosition, robot)
    case '7r':
      return buildSevenAxisRig(m, basePosition, robot)
    case '6r-wide':
      return buildSixAxisRig(m, basePosition, robot, true)
    default:
      return buildSixAxisRig(m, basePosition, robot, false)
  }
}

function makeRoot(robot: RobotDefinition, basePosition: readonly [number, number, number]): Group {
  const root = new Group()
  root.name = `${robot.name} robot`
  root.position.set(basePosition[0], basePosition[1], basePosition[2])
  return root
}

function finalizeRig(
  robot: RobotDefinition,
  root: Group,
  gripper: Group,
  fingers: Group[],
  tcpAnchor: Group,
  jointGroups: Group[],
  passiveGroups: Group[],
): RobotRig {
  const gripperClosedHalf = robot.gripper.closedHalfSpan
  const gripperOpenTravel = robot.gripper.openTravel
  const applyJoints = (joints: readonly number[]): void => {
    robot.joints.forEach((joint, index) => {
      const group = jointGroups[index]
      if (group) setJointRotation(group, joint.axis, joints[index] ?? 0)
    })
    ;(robot.passiveJoints ?? []).forEach((passive, index) => {
      const group = passiveGroups[index]
      if (group) setJointRotation(group, passive.axis, passive.angle(joints))
    })
  }
  // 初始姿态：主动关节零位、被动关节按零位主动角联动（3R 初始即工具朝下）。
  applyJoints(Array<number>(robot.joints.length).fill(0))
  return {
    root,
    gripper,
    tcpAnchor,
    jointGroups,
    setJoints(joints: readonly number[]): void {
      if (joints.length !== robot.joints.length) {
        throw new Error(`RobotRig.setJoints 需要 ${robot.joints.length} 个关节角`)
      }
      applyJoints(joints)
    },
    setAperture(aperture: number): void {
      const a = Math.min(1, Math.max(0, aperture))
      const half = gripperClosedHalf + a * gripperOpenTravel
      fingers[0].position.z = half
      fingers[1].position.z = -half
    },
    getTcpLocalPosition(target = new Vector3()): Vector3 {
      root.updateMatrixWorld(true)
      return tcpAnchor.getWorldPosition(target).sub(root.position)
    },
  }
}

/* -------------------------------------------------------------------------- */
/* 6R / 6RW（同风格，按关节偏移缩放）                                            */
/* -------------------------------------------------------------------------- */

function buildSixAxisRig(
  m: RobotMaterials,
  basePosition: readonly [number, number, number],
  robot: RobotDefinition,
  wide: boolean,
): RobotRig {
  const root = makeRoot(robot, basePosition)
  const [, j2Def, j3Def, j4Def, j5Def, j6Def] = robot.joints
  const upperLen = vecLength(j3Def.offset)
  const forearmLen = vecLength(j4Def.offset)
  const wristLen = vecLength(j5Def.offset)
  const pitchLen = vecLength(j6Def.offset)
  const toolLen = vecLength(robot.toolOffset)
  const shoulderY = j2Def.offset[1]
  const thickness = wide ? 1.08 : 1
  const mountX = toolLen - BASE6R.tool

  addRobotBase(root, m)
  const j1 = new Group()
  root.add(j1)
  addJ1Turret(j1, m, shoulderY, thickness)

  const j2Pivot = new Group()
  j2Pivot.position.set(...j2Def.offset)
  j1.add(j2Pivot)
  addShoulderHousing(j2Pivot, m, thickness)
  const j2 = new Group()
  j2Pivot.add(j2)
  addUpperArm(j2, m, upperLen / BASE6R.upper, thickness)

  const j3Pivot = new Group()
  j3Pivot.position.set(...j3Def.offset)
  j2.add(j3Pivot)
  addElbowHousing(j3Pivot, m, thickness)
  const j3 = new Group()
  j3Pivot.add(j3)
  addForearm(j3, m, forearmLen / BASE6R.forearm, thickness)

  const j4Pivot = new Group()
  j4Pivot.position.set(...j4Def.offset)
  j3.add(j4Pivot)
  const j4 = new Group()
  j4Pivot.add(j4)
  addWristRoll(j4, m, wristLen / BASE6R.wrist, thickness)

  const j5Pivot = new Group()
  j5Pivot.position.set(...j5Def.offset)
  j4.add(j5Pivot)
  addWristPitch(j5Pivot, m, thickness)
  const j5 = new Group()
  j5Pivot.add(j5)
  addWristLink(j5, m, pitchLen / BASE6R.pitch, thickness)

  const j6Pivot = new Group()
  j6Pivot.position.set(...j6Def.offset)
  j5.add(j6Pivot)
  const j6 = new Group()
  j6Pivot.add(j6)
  const { gripper, fingers } = addFlangeAndGripper(j6, m, robot.gripper.closedHalfSpan, mountX)

  const tcpAnchor = new Group()
  tcpAnchor.position.set(...robot.toolOffset)
  j6.add(tcpAnchor)

  return finalizeRig(robot, root, gripper, fingers, tcpAnchor, [j1, j2, j3, j4, j5, j6], [])
}

/* -------------------------------------------------------------------------- */
/* 3R：紧凑机身 + 被动调平连杆                                                   */
/* -------------------------------------------------------------------------- */

function buildThreeAxisRig(
  m: RobotMaterials,
  basePosition: readonly [number, number, number],
  robot: RobotDefinition,
): RobotRig {
  const root = makeRoot(robot, basePosition)
  const [, j2Def, j3Def] = robot.joints
  const passive = robot.passiveJoints?.[0]
  if (!passive) throw new Error('AXIS-3R 需要被动调平关节定义')
  const upperLen = vecLength(j3Def.offset)
  const forearmLen = vecLength(passive.offset)
  const toolLen = vecLength(robot.toolOffset)
  const shoulderY = j2Def.offset[1]
  const thickness = 0.8
  const mountX = toolLen - BASE6R.tool

  addRobotBase(root, m)
  const j1 = new Group()
  root.add(j1)
  addJ1Turret(j1, m, shoulderY, thickness)

  const j2Pivot = new Group()
  j2Pivot.position.set(...j2Def.offset)
  j1.add(j2Pivot)
  addShoulderHousing(j2Pivot, m, thickness)
  const j2 = new Group()
  j2Pivot.add(j2)
  addUpperArm(j2, m, upperLen / BASE6R.upper, thickness)

  const j3Pivot = new Group()
  j3Pivot.position.set(...j3Def.offset)
  j2.add(j3Pivot)
  addElbowHousing(j3Pivot, m, thickness)
  const j3 = new Group()
  j3Pivot.add(j3)
  addForearm(j3, m, forearmLen / BASE6R.forearm, thickness)

  // 被动调平腕：J4 铰点在 J3 前方 0.46 m，绕 Z 反向旋转 -(q2+q3)-π/2，使工具始终保持竖直朝下。
  const passivePivot = new Group()
  passivePivot.position.set(...passive.offset)
  j3.add(passivePivot)
  addPassiveHub(passivePivot, m, thickness)
  const passiveGroup = new Group()
  passiveGroup.name = 'AXIS-3R passive leveling wrist'
  passivePivot.add(passiveGroup)
  addLevelingLinkage(passiveGroup, m, thickness)
  addLevelingNeck(passiveGroup, m, thickness)
  const { gripper, fingers } = addFlangeAndGripper(passiveGroup, m, robot.gripper.closedHalfSpan, mountX)

  const tcpAnchor = new Group()
  tcpAnchor.position.set(...robot.toolOffset)
  passiveGroup.add(tcpAnchor)

  return finalizeRig(robot, root, gripper, fingers, tcpAnchor, [j1, j2, j3], [passiveGroup])
}

/** 被动腕壳：横向轴承座 + 强调环，固定在前臂末端（不随调平反转）。 */
function addPassiveHub(pivot: Group, m: RobotMaterials, t: number): void {
  pivot.add(cylinderAlong(0.052 * t, 0.052 * t, 0.116 * t, 'z', m.joint, [0, 0, 0]))
  pivot.add(torusAlong(0.048 * t, 0.005 * t, 'z', m.accent, [0, 0, 0.064 * t]))
  pivot.add(torusAlong(0.048 * t, 0.005 * t, 'z', m.accent, [0, 0, -0.064 * t]))
  for (const side of [-1, 1]) {
    pivot.add(cylinderAlong(0.028 * t, 0.028 * t, 0.014, 'z', m.metal, [0, 0, side * 0.076 * t]))
  }
  pivot.add(box(0.018, 0.03, 0.05, m.secondary, [0, 0.058 * t, 0]))
}

/**
 * 被动调平连杆（原创外观）：两根平行竖直拉杆自腕心向上延伸，与腕心支架、上端横梁组成
 * 平行四边形调平机构。它们固定在被动腕坐标系内，因此无论 J2/J3 如何俯仰都保持竖直。
 */
function addLevelingLinkage(group: Group, m: RobotMaterials, t: number): void {
  const rodZ = [0.074, 0.108]
  for (const z of rodZ) {
    group.add(cylinderAlong(0.0075 * t, 0.0075 * t, 0.3, 'x', m.metal, [-0.17, 0, z * t]))
  }
  // 腕心侧横梁（连接被动铰点与双拉杆）
  group.add(roundedBox(0.032, 0.03, 0.072, 0.007, m.joint, [-0.03, 0, 0.091 * t]))
  // 上端横梁与配重块
  group.add(roundedBox(0.034, 0.032, 0.076, 0.008, m.secondary, [-0.315, 0, 0.091 * t]))
  group.add(box(0.016, 0.014, 0.048, m.accent, [-0.315, 0.02 * t, 0.091 * t]))
  // 中段导向套
  group.add(roundedBox(0.02, 0.024, 0.062, 0.005, m.joint, [-0.18, 0, 0.091 * t]))
  group.add(torusAlong(0.017 * t, 0.004, 'x', m.accent, [-0.315, 0, 0.091 * t]))
}

/** 被动腕到夹爪法兰的过渡颈。 */
function addLevelingNeck(group: Group, m: RobotMaterials, t: number): void {
  group.add(cylinderAlong(0.04 * t, 0.044 * t, 0.045, 'x', m.secondary, [0.008, 0, 0]))
  group.add(torusAlong(0.042 * t, 0.0045 * t, 'x', m.accent, [0.03, 0, 0]))
}

/* -------------------------------------------------------------------------- */
/* 7R：三段俯仰 + 滚转-俯仰-滚转腕                                              */
/* -------------------------------------------------------------------------- */

function buildSevenAxisRig(
  m: RobotMaterials,
  basePosition: readonly [number, number, number],
  robot: RobotDefinition,
): RobotRig {
  const root = makeRoot(robot, basePosition)
  const [, j2Def, j3Def, j4Def, j5Def, j6Def, j7Def] = robot.joints
  const shoulderY = j2Def.offset[1]
  const toolLen = vecLength(robot.toolOffset)
  const mountX = toolLen - BASE6R.tool
  addRobotBase(root, m)
  const j1 = new Group()
  root.add(j1)
  addJ1Turret(j1, m, shoulderY, 0.94)

  const j2Pivot = new Group()
  j2Pivot.position.set(...j2Def.offset)
  j1.add(j2Pivot)
  addShoulderHousing(j2Pivot, m, 0.9)
  const j2 = new Group()
  j2Pivot.add(j2)
  addUpperArm(j2, m, vecLength(j3Def.offset) / BASE6R.upper, 0.94)

  const j3Pivot = new Group()
  j3Pivot.position.set(...j3Def.offset)
  j2.add(j3Pivot)
  addElbowHousing(j3Pivot, m, 0.88)
  const j3 = new Group()
  j3Pivot.add(j3)
  addForearm(j3, m, vecLength(j4Def.offset) / BASE6R.forearm, 0.86)

  const j4Pivot = new Group()
  j4Pivot.position.set(...j4Def.offset)
  j3.add(j4Pivot)
  addElbowHousing(j4Pivot, m, 0.72)
  const j4 = new Group()
  j4Pivot.add(j4)
  addThirdPitchLink(j4, m, vecLength(j5Def.offset))

  const j5Pivot = new Group()
  j5Pivot.position.set(...j5Def.offset)
  j4.add(j5Pivot)
  addRollHub(j5Pivot, m, 0.88)
  const j5 = new Group()
  j5Pivot.add(j5)
  addRollLink(j5, m, vecLength(j6Def.offset))

  const j6Pivot = new Group()
  j6Pivot.position.set(...j6Def.offset)
  j5.add(j6Pivot)
  addWristPitch(j6Pivot, m, 0.85)
  const j6 = new Group()
  j6Pivot.add(j6)
  addWristLink(j6, m, vecLength(j7Def.offset) / BASE6R.pitch, 0.82)

  const j7Pivot = new Group()
  j7Pivot.position.set(...j7Def.offset)
  j6.add(j7Pivot)
  addRollHub(j7Pivot, m, 0.78)
  const j7 = new Group()
  j7Pivot.add(j7)
  const { gripper, fingers } = addFlangeAndGripper(j7, m, robot.gripper.closedHalfSpan, mountX)

  const tcpAnchor = new Group()
  tcpAnchor.position.set(...robot.toolOffset)
  j7.add(tcpAnchor)

  return finalizeRig(
    robot,
    root,
    gripper,
    fingers,
    tcpAnchor,
    [j1, j2, j3, j4, j5, j6, j7],
    [],
  )
}

/** 7R 第三段俯仰短连杆（J4→J5，0.16 m）：紧凑的细长壳体。 */
function addThirdPitchLink(group: Group, m: RobotMaterials, length: number): void {
  const sx = length / 0.16
  group.add(roundedBox(0.128 * sx, 0.064, 0.074, 0.014, m.shell, [0.076 * sx, 0, 0]))
  group.add(roundedBox(0.06 * sx, 0.02, 0.006, 0.003, m.joint, [0.078 * sx, 0, 0.039]))
  group.add(roundedBox(0.06 * sx, 0.02, 0.006, 0.003, m.joint, [0.078 * sx, 0, -0.039]))
  group.add(box(0.05 * sx, 0.006, 0.03, m.accent, [0.078 * sx, 0.036, 0]))
  group.add(
    cableTube(
      [
        [0.018 * sx, 0.04, 0.02],
        [0.07 * sx, 0.046, 0.024],
        [0.12 * sx, 0.038, 0.02],
      ],
      0.006,
      m.rubber,
    ),
  )
}

/** 滚转关节座（J5 / J7）：沿 X 轴的轴承环。 */
function addRollHub(pivot: Group, m: RobotMaterials, t: number): void {
  pivot.add(cylinderAlong(0.05 * t, 0.05 * t, 0.096 * t, 'x', m.joint, [-0.004, 0, 0]))
  pivot.add(torusAlong(0.046 * t, 0.005 * t, 'x', m.accent, [0.03 * t, 0, 0]))
  pivot.add(cylinderAlong(0.036 * t, 0.036 * t, 0.02, 'x', m.metal, [-0.04 * t, 0, 0]))
}

/** 滚转关节到下一俯仰/末端法兰之间的短轴（J5→J6 为 0.09 m，J7→工具由夹爪法兰覆盖）。 */
function addRollLink(group: Group, m: RobotMaterials, length: number): void {
  const sx = length / 0.09
  group.add(cylinderAlong(0.042, 0.037, 0.084 * sx, 'x', m.secondary, [0.044 * sx, 0, 0]))
  group.add(torusAlong(0.04, 0.0045, 'x', m.accent, [0.076 * sx, 0, 0]))
  group.add(box(0.03 * sx, 0.008, 0.05, m.accent, [0.044 * sx, 0.042, 0]))
}

/* -------------------------------------------------------------------------- */
/* 共用：基座、J1 转台、肩/肘壳、上臂/小臂、腕部、夹爪                             */
/* -------------------------------------------------------------------------- */

function addRobotBase(root: Group, m: RobotMaterials): void {
  root.add(cylinderY(0.174, 0.178, 0.024, m.joint, [0, 0.012, 0]))
  root.add(cylinderY(0.158, 0.162, 0.007, m.accent, [0, 0.027, 0]))
  root.add(torusAlong(0.16, 0.0035, 'y', m.metal, [0, 0.031, 0]))
  for (let index = 0; index < 8; index += 1) {
    const angle = Math.PI / 8 + (index * Math.PI) / 4
    root.add(
      cylinderY(0.0085, 0.0085, 0.01, m.metal, [Math.cos(angle) * 0.143, 0.036, Math.sin(angle) * 0.143], 12),
    )
  }
  root.add(cylinderY(0.111, 0.139, 0.126, m.joint, [0, 0.094, 0]))
  root.add(cylinderY(0.132, 0.138, 0.012, m.secondary, [0, 0.04, 0]))
  root.add(cylinderY(0.108, 0.113, 0.014, m.shell, [0, 0.153, 0]))
  // 正面的小块检修盖与状态条（相机默认从 +Z 方向看）。
  root.add(roundedBox(0.108, 0.034, 0.008, 0.004, m.joint, [0, 0.104, 0.127]))
  root.add(box(0.05, 0.005, 0.004, m.accent, [0, 0.104, 0.133]))
  for (const side of [-1, 1]) {
    root.add(roundedBox(0.014, 0.06, 0.06, 0.004, m.secondary, [side * 0.128, 0.094, 0]))
  }
}

function addJ1Turret(j1: Group, m: RobotMaterials, shoulderY: number, t = 1): void {
  const lift = shoulderY - BASE6R.shoulderY
  j1.add(cylinderY(0.118, 0.123, 0.033, m.secondary, [0, 0.177, 0]))
  j1.add(torusAlong(0.11, 0.0045, 'y', m.accent, [0, 0.194, 0]))
  j1.add(cylinderY(0.094 * t, 0.108 * t, 0.052 + lift, m.joint, [0, 0.219 + lift / 2, 0]))
  const yokeY = shoulderY - 0.061
  j1.add(roundedBox(0.25 * t, 0.12, 0.205 * t, 0.042, m.shell, [0, yokeY, 0]))
  for (const side of [-1, 1]) {
    j1.add(roundedBox(0.012 * t, 0.066, 0.13 * t, 0.005, m.joint, [side * 0.131 * t, yokeY + 0.003, 0]))
    j1.add(box(0.006 * t, 0.008, 0.074 * t, m.accent, [side * 0.139 * t, yokeY + 0.033, 0]))
    j1.add(cylinderAlong(0.023 * t, 0.023 * t, 0.012, 'x', m.metal, [side * 0.142 * t, yokeY - 0.024, 0]))
  }
  j1.add(cylinderY(0.07 * t, 0.083 * t, 0.02, m.joint, [0, shoulderY - 0.01, 0]))
}

function addShoulderHousing(pivot: Group, m: RobotMaterials, t = 1): void {
  pivot.add(cylinderAlong(0.092 * t, 0.092 * t, 0.24 * t, 'z', m.joint, [0, 0, 0]))
  for (const side of [-1, 1]) {
    pivot.add(torusAlong(0.085 * t, 0.006 * t, 'z', m.accent, [0, 0, side * 0.129 * t]))
    pivot.add(cylinderAlong(0.063 * t, 0.063 * t, 0.026 * t, 'z', m.secondary, [0, 0, side * 0.146 * t]))
    pivot.add(cylinderAlong(0.027 * t, 0.027 * t, 0.012, 'z', m.metal, [0, 0, side * 0.163 * t]))
  }
}

function addUpperArm(j2: Group, m: RobotMaterials, sx: number, t: number): void {
  j2.add(extrudeProfile(scaleProfile(UPPER_ARM_PROFILE, sx, t), 0.108 * t, 0.014 * t, m.shell))
  for (const side of [-1, 1]) {
    j2.add(roundedBox(0.17 * sx, 0.028 * t, 0.006 * t, 0.003 * t, m.joint, [0.18 * sx, 0, side * 0.071 * t]))
    j2.add(box(0.11 * sx, 0.005 * t, 0.004 * t, m.accent, [0.18 * sx, 0.036 * t, side * 0.074 * t]))
    for (const x of [0.117, 0.243]) {
      j2.add(cylinderAlong(0.006 * t, 0.006 * t, 0.007 * t, 'z', m.metal, [x * sx, 0, side * 0.075 * t]))
    }
  }
  j2.add(roundedBox(0.11 * sx, 0.036 * t, 0.078 * t, 0.01 * t, m.joint, [0.045 * sx, -0.083 * t, 0]))
  j2.add(box(0.07 * sx, 0.006 * t, 0.058 * t, m.accent, [0.045 * sx, -0.103 * t, 0]))
  j2.add(
    cableTube(
      [
        [0.076 * sx, -0.061 * t, 0.061 * t],
        [0.135 * sx, -0.089 * t, 0.069 * t],
        [0.235 * sx, -0.076 * t, 0.069 * t],
        [0.335 * sx, -0.05 * t, 0.065 * t],
      ],
      0.011 * t,
      m.joint,
    ),
  )
  for (const x of [0.118, 0.205, 0.292]) {
    j2.add(
      torusAlong(
        0.0125 * t,
        0.0035 * t,
        'x',
        m.metal,
        [x * sx, (-0.081 + (x - 0.1) * 0.07) * t, 0.068 * t],
        8,
        18,
      ),
    )
  }
}

function addElbowHousing(pivot: Group, m: RobotMaterials, t = 1): void {
  pivot.add(cylinderAlong(0.077 * t, 0.077 * t, 0.224 * t, 'z', m.joint, [0, 0, 0]))
  for (const side of [-1, 1]) {
    pivot.add(torusAlong(0.072 * t, 0.0055 * t, 'z', m.accent, [0, 0, side * 0.106 * t]))
    pivot.add(cylinderAlong(0.057 * t, 0.057 * t, 0.028 * t, 'z', m.secondary, [0, 0, side * 0.126 * t]))
    pivot.add(cylinderAlong(0.024 * t, 0.024 * t, 0.013, 'z', m.metal, [0, 0, side * 0.145 * t]))
  }
}

function addForearm(j3: Group, m: RobotMaterials, sx: number, t: number): void {
  j3.add(extrudeProfile(scaleProfile(FOREARM_PROFILE, sx, t), 0.086 * t, 0.012 * t, m.shell))
  for (const side of [-1, 1]) {
    j3.add(roundedBox(0.122 * sx, 0.023 * t, 0.006 * t, 0.003 * t, m.joint, [0.17 * sx, 0, side * 0.057 * t]))
    j3.add(box(0.066 * sx, 0.005 * t, 0.004 * t, m.accent, [0.17 * sx, 0.03 * t, side * 0.06 * t]))
    for (const x of [0.12, 0.226]) {
      j3.add(cylinderAlong(0.0055 * t, 0.0055 * t, 0.007 * t, 'z', m.metal, [x * sx, 0, side * 0.061 * t]))
    }
  }
  j3.add(roundedBox(0.075 * sx, 0.026 * t, 0.062 * t, 0.008 * t, m.joint, [0.115 * sx, -0.061 * t, 0]))
  j3.add(
    cableTube(
      [
        [0.062 * sx, 0.058 * t, 0.05 * t],
        [0.14 * sx, 0.071 * t, 0.055 * t],
        [0.24 * sx, 0.058 * t, 0.053 * t],
        [0.31 * sx, 0.04 * t, 0.05 * t],
      ],
      0.0085 * t,
      m.joint,
    ),
  )
}

function addWristRoll(j4: Group, m: RobotMaterials, sx: number, t: number): void {
  j4.add(cylinderAlong(0.059 * t, 0.059 * t, 0.085 * sx, 'x', m.joint, [-0.01 * sx, 0, 0]))
  j4.add(torusAlong(0.058 * t, 0.0055 * t, 'x', m.accent, [0.022 * sx, 0, 0]))
  j4.add(cylinderAlong(0.05 * t, 0.047 * t, 0.075 * sx, 'x', m.secondary, [0.061 * sx, 0, 0]))
  j4.add(torusAlong(0.05 * t, 0.0045 * t, 'x', m.metal, [0.055 * sx, 0, 0]))
  for (const side of [-1, 1]) {
    j4.add(cylinderAlong(0.006 * t, 0.006 * t, 0.007 * t, 'y', m.joint, [0.061 * sx, side * 0.05 * t, 0], 12))
  }
}

function addWristPitch(pivot: Group, m: RobotMaterials, t = 1): void {
  pivot.add(cylinderAlong(0.052 * t, 0.052 * t, 0.14 * t, 'z', m.joint, [0, 0, 0]))
  for (const side of [-1, 1]) {
    pivot.add(torusAlong(0.047 * t, 0.0045 * t, 'z', m.accent, [0, 0, side * 0.074 * t]))
    pivot.add(cylinderAlong(0.037 * t, 0.037 * t, 0.022 * t, 'z', m.secondary, [0, 0, side * 0.083 * t]))
    pivot.add(cylinderAlong(0.017 * t, 0.017 * t, 0.012, 'z', m.metal, [0, 0, side * 0.099 * t]))
  }
}

function addWristLink(j5: Group, m: RobotMaterials, sx: number, t: number): void {
  j5.add(roundedBox(0.075 * sx, 0.076 * t, 0.072 * t, 0.017 * t, m.shell, [0.043 * sx, 0, 0]))
  for (const side of [-1, 1]) {
    j5.add(roundedBox(0.036 * sx, 0.052 * t, 0.006 * t, 0.003 * t, m.joint, [0.043 * sx, 0, side * 0.038 * t]))
    j5.add(cylinderAlong(0.0055 * t, 0.0055 * t, 0.006 * t, 'z', m.metal, [0.043 * sx, 0.022 * t, side * 0.042 * t]))
  }
  j5.add(box(0.037 * sx, 0.006 * t, 0.048 * t, m.accent, [0.043 * sx, 0.04 * t, 0]))
}

/**
 * 法兰 + 平行夹爪。mountX 为夹爪安装面相对末端关节的附加偏移：
 * 夹爪指尖固定伸出 0.117 m，mountX = toolOffset - 0.115 使指尖恰好越过 TCP 约 2 mm（与 6R 一致）。
 */
function addFlangeAndGripper(
  j6: Group,
  m: RobotMaterials,
  closedHalfSpan: number,
  mountX: number,
): { gripper: Group; fingers: Group[] } {
  const mount = new Group()
  mount.position.x = mountX
  j6.add(mount)
  if (mountX > 1e-4) {
    // 加长/紧凑工具偏移时，用适配轴连接末端关节与夹爪法兰（从关节前 12 mm 延伸到法兰内）。
    mount.add(cylinderAlong(0.034, 0.04, mountX + 0.032, 'x', m.joint, [(0.008 - mountX) / 2, 0, 0]))
  }
  mount.add(cylinderAlong(0.048, 0.048, 0.03, 'x', m.metal, [0.004, 0, 0]))
  mount.add(torusAlong(0.048, 0.0045, 'x', m.accent, [0.018, 0, 0]))

  const gripper = new Group()
  gripper.name = 'AXIS parallel gripper'
  mount.add(gripper)

  const palm = roundedBox(0.064, 0.094, 0.148, 0.014, m.joint, [0.05, 0, 0])
  gripper.add(palm)
  gripper.add(roundedBox(0.009, 0.054, 0.1, 0.004, m.secondary, [0.085, 0, 0]))
  gripper.add(box(0.005, 0.013, 0.068, m.accent, [0.09, 0, 0]))
  gripper.add(roundedBox(0.018, 0.028, 0.16, 0.004, m.metal, [0.094, 0.038, 0]))
  gripper.add(roundedBox(0.016, 0.018, 0.16, 0.004, m.joint, [0.095, -0.038, 0]))
  for (const side of [-1, 1]) {
    gripper.add(roundedBox(0.04, 0.024, 0.018, 0.004, m.secondary, [0.048, 0.051, side * 0.055]))
    gripper.add(cylinderY(0.0075, 0.0075, 0.007, m.accent, [0.048, 0.064, side * 0.055], 16))
    gripper.add(cylinderY(0.004, 0.004, 0.008, m.metal, [0.02, 0.049, side * 0.055], 12))
  }
  gripper.add(
    cableTube(
      [
        [0.02, 0.047, -0.045],
        [0.035, 0.051, -0.025],
        [0.055, 0.051, -0.016],
      ],
      0.006,
      m.rubber,
    ),
  )

  const fingers: Group[] = []
  for (const side of [-1, 1]) {
    const fingerGroup = new Group()
    fingerGroup.position.z = side * closedHalfSpan
    gripper.add(fingerGroup)
    // 指尖收短到 TCP 下方约 3 mm：放下薄片（半高 11 mm）时指垫仍高于承托面，避免手指穿入台面。
    fingerGroup.add(roundedBox(0.03, 0.056, 0.027, 0.006, m.secondary, [0.088, 0, side * 0.0045]))
    fingerGroup.add(roundedBox(0.044, 0.044, 0.018, 0.006, m.shell, [0.095, 0, 0]))
    fingerGroup.add(roundedBox(0.034, 0.03, 0.006, 0.0025, m.rubber, [0.101, 0, -side * 0.0115]))
    fingerGroup.add(cylinderAlong(0.005, 0.005, 0.008, 'z', m.metal, [0.083, 0.018, -side * 0.021]))
    fingerGroup.add(cylinderAlong(0.005, 0.005, 0.008, 'z', m.metal, [0.083, -0.018, -side * 0.021]))
    fingers.push(fingerGroup)
  }

  return { gripper, fingers }
}
