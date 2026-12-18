import { Group, Vector3, type MeshStandardMaterial } from 'three'
import { AXIS_6R, type RobotDefinition } from '../domain/robot'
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

/**
 * 原创程序化 6R 外观：所有尺寸由本文件自设计；运动学父子关系与 domain/robot.ts 一致，
 * 不依赖任何外部徽标、付费模型或下载网格。
 */
export function createRobotRig(
  materials: SceneMaterials,
  basePosition: readonly [number, number, number],
  robot: RobotDefinition = AXIS_6R,
): RobotRig {
  const m = createRobotMaterials(materials)
  const root = new Group()
  root.name = 'AXIS-6R robot'
  root.position.set(basePosition[0], basePosition[1], basePosition[2])

  addRobotBase(root, m)
  const j1 = new Group()
  root.add(j1)
  addJ1Turret(j1, m)

  const j2Pivot = new Group()
  j2Pivot.position.set(...robot.joints[1].offset)
  j1.add(j2Pivot)
  addShoulderHousing(j2Pivot, m)
  const j2 = new Group()
  j2Pivot.add(j2)
  addUpperArm(j2, m)

  const j3Pivot = new Group()
  j3Pivot.position.set(...robot.joints[2].offset)
  j2.add(j3Pivot)
  addElbowHousing(j3Pivot, m)
  const j3 = new Group()
  j3Pivot.add(j3)
  addForearm(j3, m)

  const j4Pivot = new Group()
  j4Pivot.position.set(...robot.joints[3].offset)
  j3.add(j4Pivot)
  const j4 = new Group()
  j4Pivot.add(j4)
  addWristRoll(j4, m)

  const j5Pivot = new Group()
  j5Pivot.position.set(...robot.joints[4].offset)
  j4.add(j5Pivot)
  addWristPitch(j5Pivot, m)
  const j5 = new Group()
  j5Pivot.add(j5)
  addWristLink(j5, m)

  const j6Pivot = new Group()
  j6Pivot.position.set(...robot.joints[5].offset)
  j5.add(j6Pivot)
  const j6 = new Group()
  j6Pivot.add(j6)
  const { gripper, fingers } = addFlangeAndGripper(j6, m, robot.gripper.closedHalfSpan)

  const tcpAnchor = new Group()
  tcpAnchor.position.set(...robot.toolOffset)
  j6.add(tcpAnchor)

  const jointGroups = [j1, j2, j3, j4, j5, j6]
  const gripperClosedHalf = robot.gripper.closedHalfSpan
  const gripperOpenTravel = robot.gripper.openTravel

  return {
    root,
    gripper,
    tcpAnchor,
    jointGroups,
    setJoints(joints: readonly number[]): void {
      if (joints.length !== 6) throw new Error('RobotRig.setJoints 需要 6 个关节角')
      j1.rotation.y = joints[0]
      j2.rotation.z = joints[1]
      j3.rotation.z = joints[2]
      j4.rotation.x = joints[3]
      j5.rotation.z = joints[4]
      j6.rotation.x = joints[5]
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

function addJ1Turret(j1: Group, m: RobotMaterials): void {
  j1.add(cylinderY(0.118, 0.123, 0.033, m.secondary, [0, 0.177, 0]))
  j1.add(torusAlong(0.11, 0.0045, 'y', m.accent, [0, 0.194, 0]))
  j1.add(cylinderY(0.094, 0.108, 0.052, m.joint, [0, 0.219, 0]))
  const yoke = roundedBox(0.25, 0.12, 0.205, 0.042, m.shell, [0, 0.279, 0])
  j1.add(yoke)
  for (const side of [-1, 1]) {
    j1.add(roundedBox(0.012, 0.066, 0.13, 0.005, m.joint, [side * 0.131, 0.282, 0]))
    j1.add(box(0.006, 0.008, 0.074, m.accent, [side * 0.139, 0.312, 0]))
    j1.add(cylinderAlong(0.023, 0.023, 0.012, 'x', m.metal, [side * 0.142, 0.255, 0]))
  }
  j1.add(cylinderY(0.07, 0.083, 0.02, m.joint, [0, 0.33, 0]))
}

function addShoulderHousing(pivot: Group, m: RobotMaterials): void {
  pivot.add(cylinderAlong(0.092, 0.092, 0.24, 'z', m.joint, [0, 0, 0]))
  for (const side of [-1, 1]) {
    pivot.add(torusAlong(0.085, 0.006, 'z', m.accent, [0, 0, side * 0.129]))
    pivot.add(cylinderAlong(0.063, 0.063, 0.026, 'z', m.secondary, [0, 0, side * 0.146]))
    pivot.add(cylinderAlong(0.027, 0.027, 0.012, 'z', m.metal, [0, 0, side * 0.163]))
  }
}

function addUpperArm(j2: Group, m: RobotMaterials): void {
  j2.add(extrudeProfile(UPPER_ARM_PROFILE, 0.108, 0.014, m.shell))
  for (const side of [-1, 1]) {
    j2.add(roundedBox(0.17, 0.028, 0.006, 0.003, m.joint, [0.18, 0, side * 0.071]))
    j2.add(box(0.11, 0.005, 0.004, m.accent, [0.18, 0.036, side * 0.074]))
    for (const x of [0.117, 0.243]) {
      j2.add(cylinderAlong(0.006, 0.006, 0.007, 'z', m.metal, [x, 0, side * 0.075]))
    }
  }
  j2.add(roundedBox(0.11, 0.036, 0.078, 0.01, m.joint, [0.045, -0.083, 0]))
  j2.add(box(0.07, 0.006, 0.058, m.accent, [0.045, -0.103, 0]))
  j2.add(
    cableTube(
      [
        [0.076, -0.061, 0.061],
        [0.135, -0.089, 0.069],
        [0.235, -0.076, 0.069],
        [0.335, -0.05, 0.065],
      ],
      0.011,
      m.joint,
    ),
  )
  for (const x of [0.118, 0.205, 0.292]) {
    j2.add(torusAlong(0.0125, 0.0035, 'x', m.metal, [x, -0.081 + (x - 0.1) * 0.07, 0.068], 8, 18))
  }
}

function addElbowHousing(pivot: Group, m: RobotMaterials): void {
  pivot.add(cylinderAlong(0.077, 0.077, 0.224, 'z', m.joint, [0, 0, 0]))
  for (const side of [-1, 1]) {
    pivot.add(torusAlong(0.072, 0.0055, 'z', m.accent, [0, 0, side * 0.106]))
    pivot.add(cylinderAlong(0.057, 0.057, 0.028, 'z', m.secondary, [0, 0, side * 0.126]))
    pivot.add(cylinderAlong(0.024, 0.024, 0.013, 'z', m.metal, [0, 0, side * 0.145]))
  }
}

function addForearm(j3: Group, m: RobotMaterials): void {
  j3.add(extrudeProfile(FOREARM_PROFILE, 0.086, 0.012, m.shell))
  for (const side of [-1, 1]) {
    j3.add(roundedBox(0.122, 0.023, 0.006, 0.003, m.joint, [0.17, 0, side * 0.057]))
    j3.add(box(0.066, 0.005, 0.004, m.accent, [0.17, 0.03, side * 0.06]))
    for (const x of [0.12, 0.226]) {
      j3.add(cylinderAlong(0.0055, 0.0055, 0.007, 'z', m.metal, [x, 0, side * 0.061]))
    }
  }
  j3.add(roundedBox(0.075, 0.026, 0.062, 0.008, m.joint, [0.115, -0.061, 0]))
  j3.add(
    cableTube(
      [
        [0.062, 0.058, 0.05],
        [0.14, 0.071, 0.055],
        [0.24, 0.058, 0.053],
        [0.31, 0.04, 0.05],
      ],
      0.0085,
      m.joint,
    ),
  )
}

function addWristRoll(j4: Group, m: RobotMaterials): void {
  j4.add(cylinderAlong(0.059, 0.059, 0.085, 'x', m.joint, [-0.01, 0, 0]))
  j4.add(torusAlong(0.058, 0.0055, 'x', m.accent, [0.022, 0, 0]))
  j4.add(cylinderAlong(0.05, 0.047, 0.075, 'x', m.secondary, [0.061, 0, 0]))
  j4.add(torusAlong(0.05, 0.0045, 'x', m.metal, [0.055, 0, 0]))
  for (const side of [-1, 1]) {
    j4.add(cylinderAlong(0.006, 0.006, 0.007, 'y', m.joint, [0.061, side * 0.05, 0], 12))
  }
}

function addWristPitch(pivot: Group, m: RobotMaterials): void {
  pivot.add(cylinderAlong(0.052, 0.052, 0.14, 'z', m.joint, [0, 0, 0]))
  for (const side of [-1, 1]) {
    pivot.add(torusAlong(0.047, 0.0045, 'z', m.accent, [0, 0, side * 0.074]))
    pivot.add(cylinderAlong(0.037, 0.037, 0.022, 'z', m.secondary, [0, 0, side * 0.083]))
    pivot.add(cylinderAlong(0.017, 0.017, 0.012, 'z', m.metal, [0, 0, side * 0.099]))
  }
}

function addWristLink(j5: Group, m: RobotMaterials): void {
  j5.add(roundedBox(0.075, 0.076, 0.072, 0.017, m.shell, [0.043, 0, 0]))
  for (const side of [-1, 1]) {
    j5.add(roundedBox(0.036, 0.052, 0.006, 0.003, m.joint, [0.043, 0, side * 0.038]))
    j5.add(cylinderAlong(0.0055, 0.0055, 0.006, 'z', m.metal, [0.043, 0.022, side * 0.042]))
  }
  j5.add(box(0.037, 0.006, 0.048, m.accent, [0.043, 0.04, 0]))
}

function addFlangeAndGripper(
  j6: Group,
  m: RobotMaterials,
  closedHalfSpan: number,
): { gripper: Group; fingers: Group[] } {
  j6.add(cylinderAlong(0.048, 0.048, 0.03, 'x', m.metal, [0.004, 0, 0]))
  j6.add(torusAlong(0.048, 0.0045, 'x', m.accent, [0.018, 0, 0]))

  const gripper = new Group()
  gripper.name = 'AXIS parallel gripper'
  j6.add(gripper)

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
