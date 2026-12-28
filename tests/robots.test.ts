import { MeshStandardMaterial, Quaternion, Vector3 } from 'three'
import { describe, expect, it } from 'vitest'
import {
  createAssetInstance,
  createInitialWorkcellState,
  getCellForWidth,
  yawQuaternion,
  type AssetInstance,
  type WorkcellState,
} from '../src/domain/assets'
import {
  WORKCELL,
  getConveyorContainerLayout,
  getWorkpieceRestPose,
  type CellDefinition,
} from '../src/domain/cell'
import { degToRad, radToDeg, wrapAngle, type Quat, type Vec3 } from '../src/domain/math'
import type { CompiledSequence } from '../src/domain/motion'
import {
  AXIS_3R,
  AXIS_6R,
  AXIS_6RW,
  AXIS_7R,
  DEFAULT_ROBOT_ID,
  HOME_JOINTS_DEG,
  ROBOT_CATALOG,
  clampToLimits,
  getRobotDefinition,
  isWithinLimits,
  toolDownQuaternion,
  type RobotDefinition,
} from '../src/domain/robot'
import { createRobotRig } from '../src/rendering/robotRig'
import type { SceneMaterials } from '../src/rendering/sceneMaterials'
import {
  armSelfHits,
  buildBinColliders,
  buildConveyorColliders,
  buildStaticColliders,
  carriedOBB,
  inspectArmCollisions,
  inspectObjectPlacement,
  makeOBB,
  robotArmVolumes,
} from '../src/simulation/collision'
import {
  evaluatePoseError,
  forwardKinematics,
  generateDefaultSeeds,
  geometricJacobian,
  orientationErrorVector,
  solveIK,
} from '../src/simulation/kinematics'
import {
  emptySequence,
  planManualJointPath,
  planWorkcellMotion,
  resolveTaskOrientations,
  validateCompiledSequence,
  yawOfQuaternion,
  type PlanResult,
} from '../src/simulation/planner'
import { validateSequenceCollisions } from './helpers/planCollision'

const POSITION_TOLERANCE = 5e-4
const ORIENTATION_TOLERANCE = 2e-3
const MIN_Y = WORKCELL.tableTopY - WORKCELL.robotBase[1] - 0.005
const ROTATED_ACTIVE_YAW_DEG = 25

function homeOf(robot: RobotDefinition): number[] {
  return robot.homeJointsDeg.map(degToRad)
}

function expectVecClose(actual: readonly number[], expected: readonly number[], tolerance = 1e-7): void {
  expect(actual).toHaveLength(expected.length)
  actual.forEach((value, index) => expect(Math.abs(value - expected[index])).toBeLessThanOrEqual(tolerance))
}

function expectQuatEquivalent(actual: readonly number[], expected: readonly number[], tolerance = 1e-6): void {
  const dot = Math.abs(actual.reduce((sum, value, index) => sum + value * expected[index], 0))
  expect(Math.abs(dot - 1)).toBeLessThanOrEqual(tolerance)
}

/** 角度差（rad，模 2π 取最短）。 */
function angleDelta(a: number, b: number): number {
  return Math.abs(wrapAngle(a - b))
}

function expectAngleClose(actual: number, expected: number, tolerance = 1e-6, label = ''): void {
  expect(angleDelta(actual, expected), label).toBeLessThanOrEqual(tolerance)
}

function quatAngle(a: readonly number[], b: readonly number[]): number {
  const dot = Math.min(1, Math.abs(a.reduce((sum, value, index) => sum + value * b[index], 0)))
  return 2 * Math.acos(dot)
}

function toolAxisOf(quaternion: readonly number[]): Vec3 {
  const axis = new Vector3(1, 0, 0).applyQuaternion(new Quaternion(quaternion[0], quaternion[1], quaternion[2], quaternion[3]))
  return [axis.x, axis.y, axis.z]
}

/** 独立参考 FK：四元数逐次累积，含被动关节，不调用生产 FK。 */
function independentFk(robot: RobotDefinition, joints: readonly number[]): { position: Vector3; quaternion: Quaternion } {
  const position = new Vector3()
  const quaternion = new Quaternion()
  const step = (axis: Vec3, offset: Vec3, angle: number): void => {
    position.add(new Vector3(offset[0], offset[1], offset[2]).applyQuaternion(quaternion))
    quaternion
      .multiply(new Quaternion().setFromAxisAngle(new Vector3(axis[0], axis[1], axis[2]).normalize(), angle))
      .normalize()
  }
  robot.joints.forEach((joint, index) => step(joint.axis, joint.offset, joints[index] ?? 0))
  for (const passive of robot.passiveJoints ?? []) step(passive.axis, passive.offset, passive.angle(joints))
  position.add(new Vector3(...robot.toolOffset).applyQuaternion(quaternion))
  return { position, quaternion }
}

function basePoint(worldPosition: Vec3, cell: CellDefinition): Vec3 {
  return [
    worldPosition[0] - cell.robotBase[0],
    worldPosition[1] - cell.robotBase[1],
    worldPosition[2] - cell.robotBase[2],
  ]
}

function planOn(
  robot: RobotDefinition,
  options: {
    cell?: CellDefinition
    state?: WorkcellState
    targetPosition?: Vec3
    requestedYaw?: number
    startJoints?: readonly number[]
  } = {},
): {
  result: PlanResult
  cell: CellDefinition
  state: WorkcellState
  targetPosition: Vec3
  requestedYaw: number
  active: AssetInstance
  effectiveTarget: { position: Vec3; quaternion: Quat }
  orientations: ReturnType<typeof resolveTaskOrientations>
} {
  const cell = options.cell ?? WORKCELL
  const state = options.state ?? createInitialWorkcellState(cell)
  const targetPosition = options.targetPosition ?? getWorkpieceRestPose(cell).placed
  const requestedYaw = options.requestedYaw ?? degToRad(cell.target.yawDeg)
  const active = state.workpieces.find((item) => item.id === state.activeWorkpieceId) as AssetInstance
  const orientations = resolveTaskOrientations(robot, cell, active, targetPosition, requestedYaw)
  const effectiveQuaternion: Quat =
    robot.orientationMode === 'yaw-coupled'
      ? yawQuaternion(orientations.targetObjectYaw)
      : yawQuaternion(requestedYaw)
  const result = planWorkcellMotion({
    robot,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: state.activeWorkpieceId ?? '',
    target: { position: [...targetPosition] as Vec3, quaternion: yawQuaternion(requestedYaw) },
    startJoints: options.startJoints ?? homeOf(robot),
    homeJoints: homeOf(robot),
  })
  return {
    result,
    cell,
    state,
    targetPosition,
    requestedYaw,
    active,
    effectiveTarget: { position: [...targetPosition] as Vec3, quaternion: effectiveQuaternion },
    orientations,
  }
}

function quatTuple(q: Quaternion): Quat {
  return [q.x, q.y, q.z, q.w]
}

function expectPlanOk(result: PlanResult): CompiledSequence {
  if (!result.ok) throw new Error(`规划失败：${result.error.code} ${result.error.detail}`)
  return result.sequence
}

function independentFailures(
  robot: RobotDefinition,
  sequence: CompiledSequence,
  context: {
    cell: CellDefinition
    state: WorkcellState
    target: { position: Vec3; quaternion: Quat }
  },
): string[] {
  return validateSequenceCollisions({
    robot,
    cell: context.cell,
    workpieces: context.state.workpieces,
    obstacles: context.state.obstacles,
    activeWorkpieceId: context.state.activeWorkpieceId ?? '',
    target: context.target,
    sequence,
  })
}

/** 夹持工件在放置位的最终偏航：qToolPlace · qToolPick⁻¹ · qObjectPick。 */
function finalCarriedObjectYaw(sequence: CompiledSequence, placeToolYaw: number): number {
  const qToolPick = new Quaternion(...(sequence.pickToolQuaternion as Quat))
  const qObjectPick = new Quaternion(...(sequence.pickObjectQuaternion as Quat))
  const qToolPlace = new Quaternion(...toolDownQuaternion(placeToolYaw))
  const finalQuaternion = qToolPlace.multiply(qToolPick.invert()).multiply(qObjectPick).normalize()
  return yawOfQuaternion(quatTuple(finalQuaternion))
}

function sortedIds(ids: readonly string[]): string[] {
  return [...ids].sort()
}

/* -------------------------------------------------------------------------- */
/* 目录与契约                                                                   */
/* -------------------------------------------------------------------------- */

describe('机器人目录与契约', () => {
  it('四套机械臂、默认 6R、兼容常量与字段完整', () => {
    expect(ROBOT_CATALOG.map((robot) => robot.id)).toEqual(['axis-3r', 'axis-6r', 'axis-6rw', 'axis-7r'])
    expect(DEFAULT_ROBOT_ID).toBe('axis-6r')
    expect(getRobotDefinition('axis-3r')).toBe(AXIS_3R)
    expect(getRobotDefinition('axis-6r')).toBe(AXIS_6R)
    expect(getRobotDefinition('axis-6rw')).toBe(AXIS_6RW)
    expect(getRobotDefinition('axis-7r')).toBe(AXIS_7R)
    expect(getRobotDefinition('unknown-robot')).toBe(AXIS_6R)
    expect(HOME_JOINTS_DEG).toBe(AXIS_6R.homeJointsDeg)
    expect(AXIS_6R.homeJointsDeg).toEqual([6, -20, 40, 0, -45, 0])
    expect(AXIS_6RW.homeJointsDeg).toEqual([6, -20, 40, 0, -45, 0])
    expect(AXIS_7R.homeJointsDeg).toEqual([6, -20, 45, 10, 0, -45, 0])

    expect([AXIS_3R.dof, AXIS_6R.dof, AXIS_6RW.dof, AXIS_7R.dof]).toEqual([3, 6, 6, 7])
    expect([AXIS_3R.family, AXIS_6R.family, AXIS_6RW.family, AXIS_7R.family]).toEqual([
      '3r-level',
      '6r',
      '6r-wide',
      '7r',
    ])
    expect([AXIS_3R.orientationMode, AXIS_6R.orientationMode, AXIS_6RW.orientationMode, AXIS_7R.orientationMode]).toEqual([
      'yaw-coupled',
      'full',
      'full',
      'full',
    ])
    for (const robot of ROBOT_CATALOG) {
      expect(robot.shortName.length, robot.id).toBeGreaterThan(3)
      expect(robot.model.length, robot.id).toBeGreaterThan(3)
      expect(robot.joints).toHaveLength(robot.dof)
      expect(robot.homeJointsDeg, robot.id).toHaveLength(robot.dof)
      expect(isWithinLimits(robot, homeOf(robot)), `${robot.id} home 在限位内`).toBe(true)
      expect(robot.linkVolumes.length, robot.id).toBeGreaterThanOrEqual(3)
      expect(robot.gripper.maxGraspWidth).toBeCloseTo(0.099, 12)
    }
    expect(AXIS_6R.reachRadius).toBeCloseTo(1.08, 12)
    expect(AXIS_6RW.reachRadius).toBeCloseTo(1.46, 12)
    expect(AXIS_7R.reachRadius).toBeCloseTo(1.23, 12)
    expect(AXIS_3R.reachRadius).toBeCloseTo(0.98, 12)
  })

  it('6R 关节参数保持原值，3R 被动调平腕与偏移符合契约', () => {
    expect(AXIS_6R.joints.map((joint) => joint.offset)).toEqual([
      [0, 0, 0],
      [0, 0.34, 0],
      [0.41, 0, 0],
      [0.355, 0, 0],
      [0.115, 0, 0],
      [0.085, 0, 0],
    ])
    expect(AXIS_6R.toolOffset).toEqual([0.115, 0, 0])
    expect(AXIS_6R.joints.map((joint) => Math.round(radToDeg(joint.min)))).toEqual([-180, -180, -155, -180, -160, -180])
    expect(AXIS_6R.joints.map((joint) => Math.round(radToDeg(joint.max)))).toEqual([180, 180, 155, 180, 160, 180])

    expect(AXIS_3R.joints.map((joint) => joint.offset)).toEqual([
      [0, 0, 0],
      [0, 0.38, 0],
      [0.5, 0, 0],
    ])
    expect(AXIS_3R.joints.map((joint) => joint.axis)).toEqual([
      [0, 1, 0],
      [0, 0, 1],
      [0, 0, 1],
    ])
    expect(AXIS_3R.joints.map((joint) => Math.round(radToDeg(joint.min)))).toEqual([-180, -115, -155])
    expect(AXIS_3R.joints.map((joint) => Math.round(radToDeg(joint.max)))).toEqual([180, 115, 155])
    expect(AXIS_3R.passiveJoints).toHaveLength(1)
    const passive = AXIS_3R.passiveJoints![0]
    expect(passive.offset).toEqual([0.46, 0, 0])
    expect(passive.axis).toEqual([0, 0, 1])
    expect(passive.angle([0, degToRad(-35), degToRad(100)])).toBeCloseTo(
      -(degToRad(-35) + degToRad(100)) - Math.PI / 2,
      12,
    )
    expect(passive.angle([0, 0.2, 0.3])).toBeCloseTo(-(0.2 + 0.3) - Math.PI / 2, 12)
    expect(AXIS_3R.toolOffset).toEqual([0.14, 0, 0])
    expect(AXIS_3R.homeJointsDeg).toEqual([0, -15, 20])
    expect(AXIS_3R.linkVolumes.map((link) => link.id)).toEqual(['turret', 'upperArm', 'forearm', 'wrist'])

    expect(AXIS_6RW.joints.map((joint) => joint.offset)).toEqual([
      [0, 0, 0],
      [0, 0.4, 0],
      [0.56, 0, 0],
      [0.48, 0, 0],
      [0.16, 0, 0],
      [0.11, 0, 0],
    ])
    expect(AXIS_6RW.toolOffset).toEqual([0.15, 0, 0])
    expect(AXIS_7R.joints.map((joint) => joint.offset)).toEqual([
      [0, 0, 0],
      [0, 0.38, 0],
      [0.42, 0, 0],
      [0.36, 0, 0],
      [0.16, 0, 0],
      [0.09, 0, 0],
      [0.08, 0, 0],
    ])
    expect(AXIS_7R.joints.map((joint) => joint.axis)).toEqual([
      [0, 1, 0],
      [0, 0, 1],
      [0, 0, 1],
      [0, 0, 1],
      [1, 0, 0],
      [0, 0, 1],
      [1, 0, 0],
    ])
    expect(AXIS_7R.joints.map((joint) => Math.round(radToDeg(joint.min)))).toEqual([-180, -180, -150, -150, -180, -160, -180])
    // 6R / 6RW / 7R 的 J2 上限原为 120–125°，但单轴扫描到 180° 仍无碰撞；放宽后仍由同一碰撞守卫兜底。
    expect(Math.round(radToDeg(AXIS_6RW.joints[1].min))).toBe(-180)
    expect(Math.round(radToDeg(AXIS_6RW.joints[1].max))).toBe(180)
    expect(Math.round(radToDeg(AXIS_7R.joints[1].max))).toBe(180)
    expect(AXIS_7R.toolOffset).toEqual([0.12, 0, 0])

    // linkVolumes 的 from/to 必须落在完整链（主动 + 被动）下标内。
    for (const robot of ROBOT_CATALOG) {
      const chainLength = robot.joints.length + (robot.passiveJoints?.length ?? 0)
      for (const link of robot.linkVolumes) {
        expect(link.from, `${robot.id}:${link.id}`).toBeGreaterThanOrEqual(0)
        expect(link.to, `${robot.id}:${link.id}`).toBeLessThan(chainLength)
        expect(link.from).toBeLessThanOrEqual(link.to)
        expect(link.radius).toBeGreaterThan(0.02)
      }
    }
  })
})

/* -------------------------------------------------------------------------- */
/* FK / IK 回代                                                                 */
/* -------------------------------------------------------------------------- */

describe('四套机械臂 FK 与 IK 回代', () => {
  it('零位 TCP 与解析值一致，主动关节/完整链长度正确', () => {
    const zero3 = forwardKinematics(AXIS_3R, [0, 0, 0])
    expectVecClose(zero3.tcp.position, [0.96, 0.24, 0], 1e-12)
    expectQuatEquivalent(zero3.tcp.quaternion, toolDownQuaternion(0), 1e-12)
    expect(zero3.joints).toHaveLength(3)
    expect(zero3.chain).toHaveLength(4)
    expect(zero3.chain[3].id).toBe('J4')
    expectVecClose(zero3.chain[3].position, [0.96, 0.38, 0], 1e-12)
    expectVecClose(zero3.chain[3].axis, [0, 0, 1], 1e-12)

    const zero6 = forwardKinematics(AXIS_6R, Array(6).fill(0))
    expectVecClose(zero6.tcp.position, [1.08, 0.34, 0], 1e-12)
    expectQuatEquivalent(zero6.tcp.quaternion, [0, 0, 0, 1], 1e-12)
    expect(zero6.joints).toHaveLength(6)
    expect(zero6.chain).toHaveLength(6)

    const zeroWide = forwardKinematics(AXIS_6RW, Array(6).fill(0))
    expectVecClose(zeroWide.tcp.position, [1.46, 0.4, 0], 1e-12)
    expectQuatEquivalent(zeroWide.tcp.quaternion, [0, 0, 0, 1], 1e-12)

    const zero7 = forwardKinematics(AXIS_7R, Array(7).fill(0))
    expectVecClose(zero7.tcp.position, [1.23, 0.38, 0], 1e-12)
    expectQuatEquivalent(zero7.tcp.quaternion, [0, 0, 0, 1], 1e-12)
    expect(zero7.joints).toHaveLength(7)
    expect(zero7.chain).toHaveLength(7)
  })

  it('一般位形与独立四元数参考实现一致（含 3R 被动调平腕）', () => {
    const poses: Array<[RobotDefinition, number[][]]> = [
      [
        AXIS_3R,
        [
          [0, -35, 100],
          [40, 6, -76],
          [-120, 30, 60],
          [150, -60, -140],
        ],
      ],
      [
        AXIS_6R,
        [
          [20, -35, 60, 15, -45, 30],
          [-28, -24, 72, 0, -68, 28],
          [140, -55, 80, -100, -120, 170],
        ],
      ],
      [
        AXIS_6RW,
        [
          [10, -25, 55, 20, -70, 15],
          [-90, 30, 70, -60, -140, 100],
        ],
      ],
      [
        AXIS_7R,
        [
          [6, -22, 68, 12, 0, -148, 0],
          [40, 6, -98, 92, 0, -90, 0],
          [-60, 20, 40, -30, 25, -110, 40],
        ],
      ],
    ]
    for (const [robot, list] of poses) {
      for (const degrees of list) {
        const joints = degrees.map(degToRad)
        expect(isWithinLimits(robot, joints), `${robot.id} ${degrees.join(',')}`).toBe(true)
        const actual = forwardKinematics(robot, joints)
        const reference = independentFk(robot, joints)
        expectVecClose(actual.tcp.position, reference.position.toArray(), 1e-10)
        expectQuatEquivalent(actual.tcp.quaternion, reference.quaternion.toArray(), 1e-10)
      }
    }
  })

  it('由 FK 位姿生成的 IK 目标可回代收敛（四臂）', () => {
    for (const robot of ROBOT_CATALOG) {
      const home = homeOf(robot)
      const target = forwardKinematics(robot, home).tcp
      const result = solveIK(robot, target, { seeds: [home.map((value, index) => value + (index === 0 ? 0.12 : -0.08))], minY: MIN_Y })
      expect(result.status, robot.id).toBe('solved')
      const solution = result.joints as number[]
      expect(isWithinLimits(robot, solution), robot.id).toBe(true)
      const residual = evaluatePoseError(robot, solution, target)
      expect(residual.positionError, robot.id).toBeLessThanOrEqual(POSITION_TOLERANCE)
      expect(residual.orientationError, robot.id).toBeLessThanOrEqual(ORIENTATION_TOLERANCE)
      expect(result.positionError, robot.id).toBeLessThanOrEqual(POSITION_TOLERANCE)
      expect(result.orientationError, robot.id).toBeLessThanOrEqual(ORIENTATION_TOLERANCE)
    }
  })

  it('3R 工具始终竖直朝下、工具偏航 = J1，且几何雅可比与中心差分一致', () => {
    for (const degrees of [[0, -35, 100], [40, 6, -76], [-130, 45, 20], [170, -70, -140]]) {
      const joints = degrees.map(degToRad)
      const fk = forwardKinematics(AXIS_3R, joints)
      expectVecClose(toolAxisOf(fk.tcp.quaternion), [0, -1, 0], 1e-12)
      expectQuatEquivalent(fk.tcp.quaternion, toolDownQuaternion(joints[0]), 1e-12)
      // 被动调平关节轴为世界竖直轴绕 J1 偏航；其腕心位于 J3 前方 0.46 m 处。
      expectVecClose(fk.chain[3].axis, [Math.sin(joints[0]), 0, Math.cos(joints[0])], 1e-12)
      expect(fk.chain[3].position[1]).toBeCloseTo(fk.chain[2].position[1] + 0.46 * Math.sin(joints[1] + joints[2]), 9)
    }

    const joints = [0.55, -0.6, 1.05]
    const jacobian = geometricJacobianForTest(AXIS_3R, joints)
    expect(jacobian[0]).toHaveLength(3)
    const epsilon = 1e-6
    for (let index = 0; index < 3; index += 1) {
      const plus = [...joints]
      const minus = [...joints]
      plus[index] += epsilon
      minus[index] -= epsilon
      const fkPlus = forwardKinematics(AXIS_3R, plus)
      const fkMinus = forwardKinematics(AXIS_3R, minus)
      const linear = new Vector3(...fkPlus.tcp.position).sub(new Vector3(...fkMinus.tcp.position)).divideScalar(2 * epsilon)
      const angular = orientationErrorVector(fkPlus.tcp.quaternion, fkMinus.tcp.quaternion).map((value) => value / (2 * epsilon))
      for (let row = 0; row < 3; row += 1) {
        expect(Math.abs(jacobian[row][index] - linear.getComponent(row))).toBeLessThan(2e-6)
        expect(Math.abs(jacobian[row + 3][index] - angular[row])).toBeLessThan(2e-5)
      }
    }
  })

  it('6RW 与 7R 的解析雅可比与中心差分一致', () => {
    const samples: Array<[RobotDefinition, number[]]> = [
      [AXIS_6RW, [0.35, -0.6, 1.05, 0.25, -0.9, 0.4]],
      [AXIS_7R, [0.3, -0.5, 0.9, 0.35, 0.2, -0.8, 0.45]],
    ]
    for (const [robot, joints] of samples) {
      const jacobian = geometricJacobianForTest(robot, joints)
      expect(jacobian[0]).toHaveLength(robot.joints.length)
      const epsilon = 1e-6
      for (let index = 0; index < robot.joints.length; index += 1) {
        const plus = [...joints]
        const minus = [...joints]
        plus[index] += epsilon
        minus[index] -= epsilon
        const fkPlus = forwardKinematics(robot, plus)
        const fkMinus = forwardKinematics(robot, minus)
        const linear = new Vector3(...fkPlus.tcp.position).sub(new Vector3(...fkMinus.tcp.position)).divideScalar(2 * epsilon)
        const angular = orientationErrorVector(fkPlus.tcp.quaternion, fkMinus.tcp.quaternion).map((value) => value / (2 * epsilon))
        for (let row = 0; row < 3; row += 1) {
          expect(Math.abs(jacobian[row][index] - linear.getComponent(row)), `${robot.id} linear ${row}/${index}`).toBeLessThan(2e-6)
          expect(Math.abs(jacobian[row + 3][index] - angular[row]), `${robot.id} angular ${row}/${index}`).toBeLessThan(2e-5)
        }
      }
    }
  })
})

/** 从 kinematics 模块导入的几何雅可比包装（避免测试顶部过多别名）。 */
function geometricJacobianForTest(robot: RobotDefinition, joints: readonly number[]): number[][] {
  return geometricJacobian(robot, joints)
}

/* -------------------------------------------------------------------------- */
/* 3R 解析种子、朝向与可达性                                                     */
/* -------------------------------------------------------------------------- */

describe('3R 解析种子与任务朝向', () => {
  const state = createInitialWorkcellState(WORKCELL)
  const active = state.workpieces[0]
  const rest = getWorkpieceRestPose(WORKCELL)
  const pickAzimuth = Math.atan2(
    -(active.position[2] - WORKCELL.robotBase[2]),
    active.position[0] - WORKCELL.robotBase[0],
  )
  const pickTarget = {
    position: basePoint(active.position, WORKCELL),
    quaternion: toolDownQuaternion(pickAzimuth),
  }

  it('两连杆解析种子（肘上/肘下）精确命中目标并满足限位', () => {
    const seeds = generateDefaultSeeds(AXIS_3R, pickTarget)
    expect(seeds).toHaveLength(2)
    for (const seed of seeds) {
      expect(seed).toHaveLength(3)
      expect(isWithinLimits(AXIS_3R, seed)).toBe(true)
      expectAngleClose(seed[0], pickAzimuth, 1e-9, 'q1 = 取件方位角')
      const fk = forwardKinematics(AXIS_3R, seed)
      expectVecClose(fk.tcp.position, pickTarget.position, 1e-9)
      expectQuatEquivalent(fk.tcp.quaternion, pickTarget.quaternion, 1e-9)
    }
    const elbowAngles = seeds.map((seed) => seed[2]).sort((a, b) => a - b)
    expect(elbowAngles[0]).toBeLessThan(-0.5)
    expect(elbowAngles[1]).toBeGreaterThan(0.5)
    // “肘上”（q3<0）的肘部世界高度更高，取件时能越过料箱前壁。
    const elbowHeights = seeds.map((seed) => {
      const fk = forwardKinematics(AXIS_3R, seed)
      return fk.chain[2].position[1]
    })
    const highElbow = seeds.find((seed) => seed[2] < 0)!
    const highIndex = seeds.indexOf(highElbow)
    expect(elbowHeights[highIndex]).toBeGreaterThan(Math.max(...elbowHeights) - 1e-9)
    expect(elbowHeights[highIndex]).toBeGreaterThan(0.4)
  })

  it('可达预判对 3R 低位目标成立：低位台面目标可解，超界/后向目标被拒绝', () => {
    // 低位目标：肩→TCP 距离 > 0.98（按 TCP 距离预判会误判超界），但肩→被动腕心距离仅 0.918。
    const lowTarget = {
      position: [0.78, -0.154, 0.28] as Vec3,
      quaternion: toolDownQuaternion(Math.atan2(-0.28, 0.78)),
    }
    expect(Math.hypot(lowTarget.position[0], lowTarget.position[1] - 0.38, lowTarget.position[2])).toBeGreaterThan(0.98)
    expect(
      Math.hypot(lowTarget.position[0], lowTarget.position[1] + 0.14 - 0.38, lowTarget.position[2]),
    ).toBeLessThanOrEqual(AXIS_3R.reachRadius)
    const solved = solveIK(AXIS_3R, lowTarget, { minY: MIN_Y })
    expect(solved.status).toBe('solved')
    expect(solved.joints).not.toBeNull()
    const residual = evaluatePoseError(AXIS_3R, solved.joints as number[], lowTarget)
    expect(residual.positionError).toBeLessThanOrEqual(POSITION_TOLERANCE)
    expect(residual.orientationError).toBeLessThanOrEqual(ORIENTATION_TOLERANCE)

    // 明显超出平面臂展：在进入迭代前判为几何不可达。
    const far = solveIK(AXIS_3R, { position: [2.2, 1, 0], quaternion: toolDownQuaternion(0) }, { minY: MIN_Y })
    expect(far.status).toBe('unreachable')
    expect(far.reason).toBe('beyond-reach')
    expect(far.joints).toBeNull()
    expect(far.iterations).toBe(0)

    // 预判通过（腕心距离 0.97 ≤ 0.98）但超出 0.96 平面臂展：IK 不收敛，绝不返回错误解。
    const beyondPlanar = solveIK(
      AXIS_3R,
      { position: [0.97, 0.24, 0], quaternion: toolDownQuaternion(0) },
      { minY: MIN_Y },
    )
    expect(beyondPlanar.status).toBe('not-converged')
    expect(beyondPlanar.joints).toBeNull()

    // 低于安装面。
    const below = solveIK(
      AXIS_3R,
      { position: [0.5, -0.3, -0.4], quaternion: toolDownQuaternion(0) },
      { minY: MIN_Y },
    )
    expect(below.status).toBe('unreachable')
    expect(below.reason).toBe('below-mount-plane')
    expect(below.joints).toBeNull()

    // 目标在基座后方、方位角正好 180°：J1 放宽到 ±180° 后这是边界内可达解。
    // （原 ±175° 会在 invalid-seed 阶段被拒绝；放宽后必须返回满足限位的真实解。）
    const behind = solveIK(
      AXIS_3R,
      { position: [-0.5, 0, 0], quaternion: toolDownQuaternion(Math.PI) },
      { minY: MIN_Y },
    )
    expect(behind.status).toBe('solved')
    expect(behind.joints).not.toBeNull()
    expect(isWithinLimits(AXIS_3R, behind.joints as number[])).toBe(true)
    expect(Math.abs(Math.abs(radToDeg((behind.joints as number[])[0])) - 180)).toBeLessThan(2e-3)
  })

  it('resolveTaskOrientations：3R 方位角规则，其余机械臂按请求偏航', () => {
    const target = rest.placed
    const requested = degToRad(123)
    const pickAzimuth = Math.atan2(
      -(active.position[2] - WORKCELL.robotBase[2]),
      active.position[0] - WORKCELL.robotBase[0],
    )
    const placeAzimuth = Math.atan2(
      -(target[2] - WORKCELL.robotBase[2]),
      target[0] - WORKCELL.robotBase[0],
    )
    const objectYaw = yawOfQuaternion(active.quaternion)
    const three = resolveTaskOrientations(AXIS_3R, WORKCELL, active, target, requested)
    expectAngleClose(three.pickToolYaw, pickAzimuth, 1e-9)
    expectAngleClose(three.placeToolYaw, placeAzimuth, 1e-9)
    expectAngleClose(three.objectYaw, objectYaw, 1e-9)
    expectAngleClose(three.targetObjectYaw, placeAzimuth + objectYaw - pickAzimuth, 1e-9)
    // 3R 忽略请求目标偏航：任意请求值结果一致。
    const threeOther = resolveTaskOrientations(AXIS_3R, WORKCELL, active, target, degToRad(-170))
    expectAngleClose(threeOther.targetObjectYaw, three.targetObjectYaw, 1e-12)
    expectAngleClose(threeOther.placeToolYaw, three.placeToolYaw, 1e-12)

    for (const robot of [AXIS_6R, AXIS_6RW, AXIS_7R]) {
      const result = resolveTaskOrientations(robot, WORKCELL, active, target, requested)
      expectAngleClose(result.pickToolYaw, objectYaw, 1e-9, robot.id)
      expectAngleClose(result.placeToolYaw, requested, 1e-9, robot.id)
      expectAngleClose(result.targetObjectYaw, requested, 1e-9, robot.id)
      expectAngleClose(result.objectYaw, objectYaw, 1e-9, robot.id)
    }
  })

  it('3R 台面目标且请求偏航不一致：忽略请求偏航，放置工具偏航=放置方位角、物体最终偏航=targetObjectYaw', () => {
    const tableTarget: Vec3 = [0.0, 0.806, 0.62]
    const expectedPlaceAzimuth = Math.atan2(
      -(tableTarget[2] - WORKCELL.robotBase[2]),
      tableTarget[0] - WORKCELL.robotBase[0],
    )
    const first = planOn(AXIS_3R, { targetPosition: tableTarget, requestedYaw: degToRad(35) })
    const second = planOn(AXIS_3R, { targetPosition: tableTarget, requestedYaw: degToRad(-100) })
    const sequence = expectPlanOk(first.result)
    expect(expectPlanOk(second.result).duration).toBeCloseTo(sequence.duration, 6)
    expect(first.orientations.targetObjectYaw).toBeCloseTo(second.orientations.targetObjectYaw, 9)
    expectAngleClose(first.orientations.placeToolYaw, expectedPlaceAzimuth, 1e-9)
    expectAngleClose(first.orientations.targetObjectYaw, first.orientations.placeToolYaw, 1e-9)

    expect(sequence.diagnostics.validated).toBe(true)
    expect(sequence.diagnostics.validationSamples).toBe(sequence.samples.length)
    expect(sequence.diagnostics.validationSubsteps).toBeGreaterThanOrEqual(sequence.samples.length - 1)
    expect(
      independentFailures(AXIS_3R, sequence, {
        cell: first.cell,
        state: first.state,
        target: first.effectiveTarget,
      }),
    ).toEqual([])

    // 放置段终点 TCP 命中目标中心，工具偏航 = 放置方位角（与请求的 35° 无关）。
    const placeTcp = forwardKinematics(AXIS_3R, sequence.steps[6].endJoint).tcp
    expectVecClose(placeTcp.position, basePoint(tableTarget, WORKCELL), 5e-4)
    expectAngleClose(yawOfQuaternion(placeTcp.quaternion), expectedPlaceAzimuth, 1e-2)
    expectQuatEquivalent(placeTcp.quaternion, toolDownQuaternion(expectedPlaceAzimuth), 1e-3)

    // 夹持工件最终偏航 = qToolPlace·qToolPick⁻¹·qObjectPick = targetObjectYaw。
    expectAngleClose(
      finalCarriedObjectYaw(sequence, first.orientations.placeToolYaw),
      first.orientations.targetObjectYaw,
      1e-6,
    )
    // 关键：请求的目标偏航（35°）并未被采纳为放置工具偏航或物体最终偏航。
    expect(angleDelta(first.orientations.placeToolYaw, degToRad(35))).toBeGreaterThan(0.5)
    expect(angleDelta(first.orientations.targetObjectYaw, degToRad(35))).toBeGreaterThan(0.5)
  }, 60000)

  it('3R 旋转工件后取放：目标物体最终偏航 = 放置方位角 + 工件偏航 - 取件方位角', () => {
    const rotatedState = createInitialWorkcellState(WORKCELL)
    rotatedState.workpieces[0].quaternion = yawQuaternion(degToRad(ROTATED_ACTIVE_YAW_DEG))
    const { result, cell, state: used, effectiveTarget, orientations } = planOn(AXIS_3R, {
      state: rotatedState,
      requestedYaw: degToRad(-100),
    })
    const sequence = expectPlanOk(result)
    const rotatedActive = used.workpieces[0]
    const pickAzimuth = Math.atan2(
      -(rotatedActive.position[2] - cell.robotBase[2]),
      rotatedActive.position[0] - cell.robotBase[0],
    )
    const placeAzimuth = Math.atan2(
      -(getWorkpieceRestPose(cell).placed[2] - cell.robotBase[2]),
      getWorkpieceRestPose(cell).placed[0] - cell.robotBase[0],
    )
    const objectYaw = yawOfQuaternion(rotatedActive.quaternion)
    expectAngleClose(objectYaw, degToRad(ROTATED_ACTIVE_YAW_DEG), 1e-9)
    const expectedFinalYaw = wrapAngle(placeAzimuth + objectYaw - pickAzimuth)
    expectAngleClose(orientations.pickToolYaw, pickAzimuth, 1e-9)
    expectAngleClose(orientations.placeToolYaw, placeAzimuth, 1e-9)
    expectAngleClose(orientations.targetObjectYaw, expectedFinalYaw, 1e-9)
    expectAngleClose(finalCarriedObjectYaw(sequence, orientations.placeToolYaw), expectedFinalYaw, 1e-6)
    expect(sequence.diagnostics.validated).toBe(true)
    expect(
      independentFailures(AXIS_3R, sequence, { cell, state: used, target: effectiveTarget }),
    ).toEqual([])

    // 手动 IK 边界（供上层集成参考）：3R 工具偏航只能等于目标方位角。
    // 活动工件被旋转后，物体最终偏航 targetObjectYaw 与放置工具偏航 placeToolYaw 相差 (objectYaw - pickAzimuth)；
    // 若手动 IK 以 toolDown(targetObjectYaw) 作为工具目标姿态将不可达，应以 toolDown(placeToolYaw) 作为工具目标。
    const manualPosition = basePoint(getWorkpieceRestPose(cell).placed, cell)
    const atObjectYaw = solveIK(
      AXIS_3R,
      { position: manualPosition, quaternion: toolDownQuaternion(orientations.targetObjectYaw) },
      { minY: MIN_Y },
    )
    expect(atObjectYaw.status).not.toBe('solved')
    expect(atObjectYaw.joints).toBeNull()
    const atToolYaw = solveIK(
      AXIS_3R,
      { position: manualPosition, quaternion: toolDownQuaternion(orientations.placeToolYaw) },
      { minY: MIN_Y },
    )
    expect(atToolYaw.status).toBe('solved')
    expect(atToolYaw.joints).not.toBeNull()
  }, 60000)
})

/* -------------------------------------------------------------------------- */
/* 四臂规划、解后校验与避障                                                     */
/* -------------------------------------------------------------------------- */

describe('四臂默认场景规划与解后校验', () => {
  it('四套机械臂默认场景均规划成功并通过生产校验与独立回放', () => {
    for (const robot of ROBOT_CATALOG) {
      const ctx = planOn(robot)
      const sequence = expectPlanOk(ctx.result)
      const home = homeOf(robot)
      const { state, cell, targetPosition, orientations, effectiveTarget } = ctx
      expect(sequence.steps.map((step) => step.spec.id), robot.id).toEqual([
        'step-01', 'step-02', 'step-03', 'step-04', 'step-05',
        'step-06', 'step-07', 'step-08', 'step-09', 'step-10',
      ])
      expect(sequence.steps[0].startJoint, robot.id).toEqual(home)
      expect(sequence.samples.length, robot.id).toBeGreaterThan(400)
      expect(sequence.duration, robot.id).toBeGreaterThan(8)
      expect(sequence.duration, robot.id).toBeLessThan(16)
      expect(sequence.diagnostics.warnings, robot.id).toEqual([])
      expect(sequence.diagnostics.validated, robot.id).toBe(true)
      expect(sequence.diagnostics.validationSamples, robot.id).toBe(sequence.samples.length)
      expect(sequence.diagnostics.validationSubsteps, robot.id).toBeGreaterThanOrEqual(sequence.samples.length - 1)
      expect(sequence.diagnostics.moveLMaxPositionError, robot.id).toBeLessThanOrEqual(5e-4)
      expect(sequence.diagnostics.moveLMaxOrientationError, robot.id).toBeLessThanOrEqual(2e-3)
      expect(sequence.workpieceId, robot.id).toBe('P-01')
      expect(sequence.pickToolQuaternion, robot.id).toBeDefined()
      expect(sequence.pickObjectQuaternion, robot.id).toBeDefined()
      for (const sample of sequence.samples) {
        expect(sample.joints, robot.id).toHaveLength(robot.dof)
        expect(isWithinLimits(robot, sample.joints), robot.id).toBe(true)
      }
      for (let axis = 0; axis < robot.dof; axis += 1) {
        expect(sequence.samples[0].joints[axis]).toBeCloseTo(home[axis], 9)
        expect(sequence.samples.at(-1)!.joints[axis]).toBeCloseTo(home[axis], 7)
      }
      // 独立回放（含相邻样本中点子步）无碰撞。
      expect(
        independentFailures(robot, sequence, { cell, state, target: effectiveTarget }),
        robot.id,
      ).toEqual([])
      // 放置段终点 TCP 命中目标中心，工具偏航与取向解析一致。
      const placeTcp = forwardKinematics(robot, sequence.steps[6].endJoint).tcp
      expectVecClose(placeTcp.position, basePoint(targetPosition, cell), 5e-4)
      expectAngleClose(yawOfQuaternion(placeTcp.quaternion), orientations.placeToolYaw, 5e-3, robot.id)
      expect(
        quatAngle(sequence.pickToolQuaternion as Quat, toolDownQuaternion(orientations.pickToolYaw)),
        robot.id,
      ).toBeLessThan(1e-6)
      // 夹持工件最终偏航与目标物体偏航一致（3R 由方位角规则决定，其余为请求偏航）。
      expectAngleClose(
        finalCarriedObjectYaw(sequence, orientations.placeToolYaw),
        orientations.targetObjectYaw,
        5e-3,
        robot.id,
      )
      // 取件到位：取件步终点 TCP 命中活动工件中心。
      const pickTcp = forwardKinematics(robot, sequence.steps[1].endJoint).tcp
      expectVecClose(pickTcp.position, basePoint(state.workpieces[0].position, cell), 5e-4)
    }
  }, 120000)

  it('新增高障碍（塔）时四臂仍找到无碰撞转运路径并保持确定性', () => {
    const towerState = structuredClone(createInitialWorkcellState(WORKCELL))
    towerState.obstacles.push(createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0]))
    for (const robot of ROBOT_CATALOG) {
      const ctx = planOn(robot, { state: towerState })
      const sequence = expectPlanOk(ctx.result)
      expect(sequence.steps.some((step) => (step.waypoints?.length ?? 0) > 2), robot.id).toBe(true)
      expect(sequence.diagnostics.validated, robot.id).toBe(true)
      const approach = sequence.steps[0]
      expect(approach.waypoints?.[0], `${robot.id} RRT 首点必须为 start`).toEqual(approach.startJoint)
      expect(approach.waypoints?.at(-1), `${robot.id} RRT 末点必须为 goal`).toEqual(approach.endJoint)
      expect(
        independentFailures(robot, sequence, {
          cell: ctx.cell,
          state: ctx.state,
          target: ctx.effectiveTarget,
        }),
        robot.id,
      ).toEqual([])
    }
    const first = expectPlanOk(planOn(AXIS_6R, { state: towerState }).result)
    const second = expectPlanOk(planOn(AXIS_6R, { state: towerState }).result)
    expect(second.samples.map((sample) => sample.joints)).toEqual(first.samples.map((sample) => sample.joints))
  }, 180000)

  it('7R 冗余：同一取件位姿存在多组收敛解，默认种子与目标偏航补偿均有效', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const active = state.workpieces[0]
    const pickAzimuth = Math.atan2(
      -(active.position[2] - WORKCELL.robotBase[2]),
      active.position[0] - WORKCELL.robotBase[0],
    )
    const target = {
      position: basePoint(active.position, WORKCELL),
      quaternion: toolDownQuaternion(pickAzimuth),
    }
    const seeds = generateDefaultSeeds(AXIS_7R, target)
    expect(seeds.length).toBeGreaterThanOrEqual(8)
    const solutions: number[][] = []
    for (const seed of seeds) {
      expect(isWithinLimits(AXIS_7R, seed)).toBe(true)
      // 每个解析种子本身即精确命中目标（q6 补偿 + q7 偏航补偿）。
      const seedFk = forwardKinematics(AXIS_7R, seed)
      expectVecClose(seedFk.tcp.position, target.position, 1e-7)
      expectQuatEquivalent(seedFk.tcp.quaternion, target.quaternion, 1e-7)
      expectAngleClose(
        wrapAngle(seed[5] + (Math.PI / 2 + seed[1] + seed[2] + seed[3])),
        0,
        1e-9,
        'q6 = -π/2 - (q2+q3+q4)',
      )
      const ik = solveIK(AXIS_7R, target, { seeds: [seed], minY: MIN_Y })
      expect(ik.status).toBe('solved')
      const solution = ik.joints as number[]
      expect(isWithinLimits(AXIS_7R, solution)).toBe(true)
      const residual = evaluatePoseError(AXIS_7R, solution, target)
      expect(residual.positionError).toBeLessThanOrEqual(POSITION_TOLERANCE)
      expect(residual.orientationError).toBeLessThanOrEqual(ORIENTATION_TOLERANCE)
      solutions.push(solution)
    }
    const distinct = solutions.filter(
      (solution, index) => solutions.findIndex((other) => other.every((value, axis) => Math.abs(value - solution[axis]) < 0.05)) === index,
    )
    expect(distinct.length).toBeGreaterThanOrEqual(3)
    // 默认求解（不传种子）同样可达。
    const defaultSolve = solveIK(AXIS_7R, target, { minY: MIN_Y })
    expect(defaultSolve.status).toBe('solved')

    // 工具偏航与方位角不同的目标：q7 补偿后仍精确命中。
    const yawOffsetTarget = { position: target.position, quaternion: toolDownQuaternion(0) }
    const offsetSeeds = generateDefaultSeeds(AXIS_7R, yawOffsetTarget)
    expect(offsetSeeds.length).toBeGreaterThanOrEqual(8)
    for (const seed of offsetSeeds) {
      const fk = forwardKinematics(AXIS_7R, seed)
      expectVecClose(fk.tcp.position, yawOffsetTarget.position, 1e-7)
      expectQuatEquivalent(fk.tcp.quaternion, yawOffsetTarget.quaternion, 1e-7)
    }
  })

  it('6RW 可达更远台面目标，6R 在相同目标被臂展边界拒绝', () => {
    const farTarget: Vec3 = [0.4, 0.806, 0.65]
    const yaw = degToRad(-30.2)
    const wideCtx = planOn(AXIS_6RW, { targetPosition: farTarget, requestedYaw: yaw })
    const sequence = expectPlanOk(wideCtx.result)
    expect(sequence.diagnostics.validated).toBe(true)
    expect(
      independentFailures(AXIS_6RW, sequence, {
        cell: wideCtx.cell,
        state: wideCtx.state,
        target: wideCtx.effectiveTarget,
      }),
    ).toEqual([])
    const placeTcp = forwardKinematics(AXIS_6RW, sequence.steps[6].endJoint).tcp
    expectVecClose(placeTcp.position, basePoint(farTarget, WORKCELL), 5e-4)
    expectAngleClose(yawOfQuaternion(placeTcp.quaternion), yaw, 5e-3)

    const narrow = planOn(AXIS_6R, { targetPosition: farTarget, requestedYaw: yaw })
    expect(narrow.result.ok).toBe(false)
    if (!narrow.result.ok) {
      expect(narrow.result.error.code).toBe('place-unreachable')
    }
    // 目标本身是合法台面落点与支撑：失败仅来自臂展，而不是目标非法。
    const state = createInitialWorkcellState(WORKCELL)
    const placementHits = inspectObjectPlacement({
      robot: AXIS_6RW,
      cell: WORKCELL,
      joints: homeOf(AXIS_6RW),
      aperture: 1,
      candidate: makeOBB(farTarget, [0.052, 0.052, 0.052], yawQuaternion(yaw)),
      assets: [...state.workpieces, ...state.obstacles],
      ignoreAssetId: 'P-01',
    })
    expect(placementHits.filter((id) => !id.startsWith('robot:'))).toEqual([])
  }, 60000)

  it('手动 IK 路径规划对四臂通用', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const assets = [...state.workpieces, ...state.obstacles]
    for (const robot of ROBOT_CATALOG) {
      const home = homeOf(robot)
      const goal = home.map((value, index) => value + (index === 0 ? 0.18 : index === 1 ? 0.06 : -0.05))
      expect(isWithinLimits(robot, goal), robot.id).toBe(true)
      const path = planManualJointPath({
        robot,
        cell: WORKCELL,
        assets,
        activeWorkpieceId: 'P-01',
        start: home,
        goal,
        homeJoints: home,
      })
      expect(path, robot.id).not.toBeNull()
      expect(path!, robot.id).toEqual([home, goal])
    }
  })
})

/* -------------------------------------------------------------------------- */
/* 限位、自碰撞与容器碰撞                                                       */
/* -------------------------------------------------------------------------- */

describe('限位、自碰撞与容器碰撞', () => {
  it('四臂默认安全位（含默认工件与障碍物）无碰撞，限位边界包含端点', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const staticColliders = buildStaticColliders(WORKCELL)
    for (const robot of ROBOT_CATALOG) {
      const home = homeOf(robot)
      const hits = inspectArmCollisions({
        robot,
        cell: WORKCELL,
        joints: home,
        aperture: 1,
        assets: [...state.workpieces, ...state.obstacles],
        staticColliders,
        ignoreStaticIds: ['robot-base'],
      })
      expect(hits, robot.id).toEqual([])

      const mins = robot.joints.map((joint) => joint.min)
      const maxs = robot.joints.map((joint) => joint.max)
      expect(isWithinLimits(robot, mins), `${robot.id} min 包含`).toBe(true)
      expect(isWithinLimits(robot, maxs), `${robot.id} max 包含`).toBe(true)
      const overMax = robot.joints.map((joint, index) => (index === 0 ? joint.max + 1e-3 : index === 1 ? joint.min : (joint.min + joint.max) / 2))
      expect(isWithinLimits(robot, overMax), `${robot.id} 越界`).toBe(false)
      expect(isWithinLimits(robot, mins.slice(0, -1)), `${robot.id} 长度不足`).toBe(false)
      const clamped = clampToLimits(robot, robot.joints.map((joint) => joint.max + 0.5))
      expect(clamped, robot.id).toEqual(maxs)
    }
  })

  it('限位放宽覆盖碰撞安全区间：全臂 J1 到 ±180°，6R/6RW/7R 的 J2 到 ±180° 且超出仍拒绝', () => {
    for (const robot of ROBOT_CATALOG) {
      expect(Math.round(radToDeg(robot.joints[0].min)), robot.id).toBe(-180)
      expect(Math.round(radToDeg(robot.joints[0].max)), robot.id).toBe(180)
    }
    for (const robot of [AXIS_6R, AXIS_6RW, AXIS_7R]) {
      expect(Math.round(radToDeg(robot.joints[1].min)), robot.id).toBe(-180)
      expect(Math.round(radToDeg(robot.joints[1].max)), robot.id).toBe(180)
      const nearLimit = [...homeOf(robot)]
      nearLimit[1] = degToRad(179)
      expect(isWithinLimits(robot, nearLimit), robot.id).toBe(true)
      nearLimit[1] = degToRad(181)
      expect(isWithinLimits(robot, nearLimit), robot.id).toBe(false)
      // 放开的只是数值限位；同一姿态仍要经过碰撞守卫，例如 3R 低位安全位附近的小臂立刻受环境阻挡。
      expect(robot.joints[1].min, robot.id).toBeLessThanOrEqual(degToRad(-150))
    }
    // J1 放宽到整圈后，3R 基座后方的 180° 边界方位可以解出真实且满足限位的关节角。
    const behind = solveIK(
      AXIS_3R,
      { position: [-0.5, 0, 0], quaternion: toolDownQuaternion(Math.PI) },
      { minY: MIN_Y },
    )
    expect(behind.status).toBe('solved')
    expect(behind.joints).not.toBeNull()
    expect(isWithinLimits(AXIS_3R, behind.joints as number[])).toBe(true)
  })

  it('起始角超限/长度错误与目标超限被明确拒绝', () => {
    for (const robot of ROBOT_CATALOG) {
      const home = homeOf(robot)
      const outOfLimits = [...home]
      outOfLimits[1] = robot.joints[1].max + 0.2
      const limitPlan = planOn(robot, { startJoints: outOfLimits })
      expect(limitPlan.result.ok, `${robot.id} 超限起始`).toBe(false)
      if (!limitPlan.result.ok) expect(limitPlan.result.error.code).toBe('joint-limit')

      const shortStart = planOn(robot, { startJoints: home.slice(0, -1) })
      expect(shortStart.result.ok, `${robot.id} 起始长度`).toBe(false)
      if (!shortStart.result.ok) expect(shortStart.result.error.code).toBe('invalid-start')
    }
    // 6R 与 7R 的明显超界目标在进入迭代前判为不可达。
    for (const robot of [AXIS_6R, AXIS_6RW, AXIS_7R]) {
      const far = solveIK(robot, { position: [2.4, 1, 0], quaternion: toolDownQuaternion(0) }, { minY: MIN_Y })
      expect(far.status, robot.id).toBe('unreachable')
      expect(far.reason, robot.id).toBe('beyond-reach')
      expect(far.joints, robot.id).toBeNull()
    }
  })

  it('四臂折叠位形触发非相邻连杆/夹爪自碰撞，并定位到具体连杆对', () => {
    const cases: Array<{ robot: RobotDefinition; degrees: number[]; pair: [string, string] }> = [
      { robot: AXIS_3R, degrees: [126, -41, 155], pair: ['upperArm', 'gripper'] },
      { robot: AXIS_6R, degrees: [111, 76, -151, -143, 119, 68], pair: ['upperArm', 'gripper'] },
      { robot: AXIS_6RW, degrees: [62, 100, -152, 14, -130, -32], pair: ['upperArm', 'gripper'] },
      { robot: AXIS_7R, degrees: [70, -10, -31, 138, -34, 145, 178], pair: ['forearm', 'gripper'] },
    ]
    for (const item of cases) {
      const joints = item.degrees.map(degToRad)
      expect(isWithinLimits(item.robot, joints), item.robot.id).toBe(true)
      const hits = inspectArmCollisions({
        robot: item.robot,
        cell: WORKCELL,
        joints,
        aperture: 0,
        assets: [],
        staticColliders: [],
      })
      expect(hits.length, item.robot.id).toBeGreaterThan(0)
      expect(hits.every((hit) => hit.targetKind === 'self'), item.robot.id).toBe(true)
      expect(
        hits.some((hit) => hit.source === item.pair[0] && hit.targetId === item.pair[1]),
        `${item.robot.id} 命中 ${item.pair.join('×')}`,
      ).toBe(true)
      // 直接调用 armSelfHits 也应报告同一对非相邻体积。
      const volumes = robotArmVolumes(item.robot, WORKCELL, joints, 0)
      const direct = armSelfHits(volumes, item.robot)
      expect(direct.some((hit) => hit.source === item.pair[0] && hit.targetId === item.pair[1])).toBe(true)
    }
  })

  it('连杆碰撞体按 linkVolumes 的连杆身份生成：精细凸包分组、完整外形与安全位无自碰撞', () => {
    const home = homeOf(AXIS_3R)
    const uniqueIds = (robot: RobotDefinition): string[] =>
      [...new Set(robotArmVolumes(robot, WORKCELL, homeOf(robot), 1).map((volume) => volume.id))].sort()
    expect(uniqueIds(AXIS_3R)).toEqual([
      'base',
      'turret',
      'upperArm',
      'forearm',
      'wrist',
      'gripper',
    ].sort())
    expect(uniqueIds(AXIS_6R)).toEqual([
      'base',
      'turret',
      'upperArm',
      'forearm',
      'wristRoll',
      'wristLink',
      'gripper',
    ].sort())
    expect(uniqueIds(AXIS_6RW)).toEqual([
      'base',
      'turret',
      'upperArm',
      'forearm',
      'wristRoll',
      'wristLink',
      'gripper',
    ].sort())
    expect(uniqueIds(AXIS_7R)).toEqual([
      'base',
      'turret',
      'upperArm',
      'forearm',
      'wrist',
      'toolLink',
      'gripper',
    ].sort())
    for (const robot of ROBOT_CATALOG) {
      const volumes = robotArmVolumes(robot, WORKCELL, homeOf(robot), 1)
      expect(armSelfHits(volumes, robot), robot.id).toEqual([])
      expect(volumes.every((volume) => volume.type === 'convex' && volume.vertices.length >= 8), robot.id).toBe(true)
      expect(volumes.every((volume) => volume.outline !== undefined || volume.id === 'gripper'), robot.id).toBe(true)
      const wristVolumes = volumes.filter((volume) => volume.id.startsWith('wrist'))
      expect(wristVolumes.length, robot.id).toBeGreaterThan(0)
      // 同一连杆由多个凸包组成（6R wristRoll 两段圆柱、3R wrist 轴心+拉杆+横梁）。
      if (robot === AXIS_6R || robot === AXIS_6RW) {
        expect(volumes.filter((volume) => volume.id === 'wristRoll').length, robot.id).toBe(9)
      }
    }
    // 3R 的被动腕轴心仍在 fk.chain[3]（J4 腕心）；调平拉杆也归入同一连杆 id，参与三维自碰撞。
    const threeVolumes = robotArmVolumes(AXIS_3R, WORKCELL, home, 1)
    const threeWrist = threeVolumes.find((volume) => volume.id === 'wrist')
    expect(threeWrist?.linkFrame).toBeDefined()
    expectVecClose(threeWrist!.linkFrame!.origin, [
      WORKCELL.robotBase[0] + forwardKinematics(AXIS_3R, home).chain[3].position[0],
      WORKCELL.robotBase[1] + forwardKinematics(AXIS_3R, home).chain[3].position[1],
      WORKCELL.robotBase[2] + forwardKinematics(AXIS_3R, home).chain[3].position[2],
    ], 1e-9)
    expect(threeVolumes.filter((volume) => volume.id === 'wrist').length).toBeGreaterThanOrEqual(5)
  })

  it('静态碰撞体含容器与移动后的传送带/料箱；物体与机械臂均可命中容器', () => {
    const staticIds = sortedIds(buildStaticColliders(WORKCELL).map((collider) => collider.id))
    expect(staticIds).toEqual(
      sortedIds([
        'table',
        'conveyor',
        'container',
        'bin-floor',
        'bin-wall-z--1',
        'bin-wall-x--1',
        'bin-wall-z-1',
        'bin-wall-x-1',
        'pedestal-foot',
        'pedestal-column',
        'robot-base',
        'ground',
      ]),
    )
    const conveyorGroup = buildConveyorColliders(WORKCELL)
    expect(conveyorGroup.map((collider) => collider.id)).toEqual(['conveyor', 'container'])
    expect(conveyorGroup.find((collider) => collider.id === 'container')?.kind).toBe('container')
    for (const collider of conveyorGroup) {
      expect(collider.kind).not.toBe('bin')
    }
    const binGroup = buildBinColliders(WORKCELL)
    expect(binGroup).toHaveLength(5)
    expect(binGroup.every((collider) => collider.kind === 'bin')).toBe(true)

    const layout = getConveyorContainerLayout(WORKCELL)
    const container = conveyorGroup.find((collider) => collider.id === 'container')!
    expectVecClose(container.center, layout.center, 1e-12)
    expectVecClose(container.halfExtents, [layout.size[0] / 2, layout.size[1] / 2, layout.size[2] / 2], 1e-12)
    expect(layout.center[1] - layout.size[1] / 2).toBeCloseTo(WORKCELL.tableTopY, 12)
    expect(layout.topY).toBeCloseTo(WORKCELL.tableTopY + 0.3, 12)

    // 移动后的传送带/容器与料箱：静态体中心跟随派生 cell。
    const movedCell = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [-0.2, 0.2], binOffset: [-0.2, 0.2] })
    const movedLayout = getConveyorContainerLayout(movedCell)
    const movedColliders = buildStaticColliders(movedCell)
    const movedContainer = movedColliders.find((collider) => collider.id === 'container')!
    const movedConveyor = movedColliders.find((collider) => collider.id === 'conveyor')!
    const movedBin = movedColliders.find((collider) => collider.id === 'bin-floor')!
    expectVecClose(movedContainer.center, movedLayout.center, 1e-12)
    expect(movedContainer.center[2]).toBeCloseTo(WORKCELL.conveyor.centerZ + 0.2, 12)
    expect(movedConveyor.center[2]).toBeCloseTo(WORKCELL.conveyor.centerZ + 0.2, 12)
    expect(movedBin.center[0]).toBeCloseTo(WORKCELL.bin.position[0] - 0.2, 12)
    expect(movedBin.center[2]).toBeCloseTo(WORKCELL.bin.position[2] + 0.2, 12)

    // 物体放到容器位置 → 命中 container；台面空位不命中容器。
    const insideContainer = makeOBB([layout.center[0], layout.center[1], layout.center[2]], [0.052, 0.052, 0.052])
    const containerHits = inspectObjectPlacement({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: homeOf(AXIS_6R),
      aperture: 1,
      candidate: insideContainer,
      assets: [],
    })
    expect(containerHits).toContain('container')
    const tableRest = makeOBB([-0.3, WORKCELL.tableTopY + 0.026, 0.5], [0.052, 0.052, 0.052])
    const tableHits = inspectObjectPlacement({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: homeOf(AXIS_6R),
      aperture: 1,
      candidate: tableRest,
      assets: [],
    })
    expect(tableHits).not.toContain('container')

    // 把传送带移到机械臂可达范围后，6RW 伸入容器会被容器碰撞体拦截。
    const reachableCell = getCellForWidth(WORKCELL, 1.5, { conveyorOffset: [-1.05, 0] })
    const targetBase: Vec3 = [
      0.45 - reachableCell.robotBase[0],
      0.95 - reachableCell.robotBase[1],
      0.36 - reachableCell.robotBase[2],
    ]
    const ik = solveIK(AXIS_6RW, { position: targetBase, quaternion: toolDownQuaternion(0) }, { minY: MIN_Y })
    expect(ik.status).toBe('solved')
    const reachableColliders = buildStaticColliders(reachableCell)
    const movedContainerHit = inspectArmCollisions({
      robot: AXIS_6RW,
      cell: reachableCell,
      joints: ik.joints as number[],
      aperture: 1,
      assets: [],
      staticColliders: reachableColliders,
      ignoreStaticIds: ['robot-base'],
    })
    expect(movedContainerHit.some((hit) => hit.targetId === 'container' && hit.targetKind === 'environment')).toBe(true)
  })
})

/* -------------------------------------------------------------------------- */
/* 编译后解后校验                                                               */
/* -------------------------------------------------------------------------- */

describe('编译后解后校验 validateCompiledSequence', () => {
  const state = createInitialWorkcellState(WORKCELL)
  const active = state.workpieces[0]
  const rest = getWorkpieceRestPose(WORKCELL)
  const target = {
    position: [...rest.placed] as Vec3,
    quaternion: yawQuaternion(degToRad(WORKCELL.target.yawDeg)),
  }
  let cachedSequence: CompiledSequence | null = null
  const goodSequence = (): CompiledSequence => {
    if (!cachedSequence) cachedSequence = expectPlanOk(planOn(AXIS_6R).result)
    return structuredClone(cachedSequence)
  }
  const validate = (sequence: CompiledSequence, obstacles = state.obstacles): ReturnType<typeof validateCompiledSequence> =>
    validateCompiledSequence({
      robot: AXIS_6R,
      cell: WORKCELL,
      workpieces: state.workpieces,
      obstacles,
      activeWorkpieceId: 'P-01',
      target,
      sequence,
    })

  it('通过校验的序列带 validated/样本/子步计数；空序列与空轨迹未校验', () => {
    const sequence = goodSequence()
    expect(sequence.diagnostics.validated).toBe(true)
    expect(sequence.diagnostics.validationSamples).toBe(sequence.samples.length)
    expect(sequence.diagnostics.validationSubsteps).toBeGreaterThanOrEqual(sequence.samples.length - 1)
    const empty = emptySequence(homeOf(AXIS_6R))
    expect(empty.diagnostics.validated).toBe(false)
    expect(empty.diagnostics.validationSamples).toBe(0)
    expect(empty.diagnostics.validationSubsteps).toBe(0)
    expect(empty.diagnostics.warnings.length).toBeGreaterThan(0)
    expect(validate(empty).ok).toBe(false)
    expect(validate(sequence).ok).toBe(true)
  }, 60000)

  it('超限样本被拒绝', () => {
    const bad = structuredClone(goodSequence())
    const sample = bad.samples.find((item) => item.stepIndex === 4)!
    sample.joints = sample.joints.map((value) => value)
    sample.joints[1] = degToRad(181) // J2 放宽到 ±180° 后的超限样本
    const result = validate(bad)
    expect(result.ok).toBe(false)
    expect(result.failures.some((failure) => failure.includes('joint-limits'))).toBe(true)
    expect(result.detail.length).toBeGreaterThan(0)
  })

  it('自碰撞 / 静态环境碰撞样本被拒绝', () => {
    const selfBad = structuredClone(goodSequence())
    selfBad.samples.at(-1)!.joints = [111, 76, -151, -143, 119, 68].map(degToRad)
    const selfResult = validate(selfBad)
    expect(selfResult.ok).toBe(false)
    expect(selfResult.failures.some((failure) => failure.includes('(self)'))).toBe(true)

    const tableBad = structuredClone(goodSequence())
    const low = homeOf(AXIS_6R)
    low[1] = degToRad(-125)
    tableBad.samples.at(-1)!.joints = low
    const tableResult = validate(tableBad)
    expect(tableResult.ok).toBe(false)
    expect(tableResult.failures.some((failure) => failure.includes('table (environment)'))).toBe(true)
  }, 30000)

  it('夹持物独立碰撞体命中时被拒绝（夹持段 carried 校验）', () => {
    const sequence = goodSequence()
    const transitFirst = sequence.samples.find((sample) => sample.stepIndex === 4)!
    const attachment = {
      instance: active,
      pickToolQuaternion: sequence.pickToolQuaternion as Quat,
      pickObjectQuaternion: sequence.pickObjectQuaternion as Quat,
    }
    const carried = carriedOBB(AXIS_6R, WORKCELL, transitFirst.joints, attachment)
    const blocker = createAssetInstance('bollard', 2, carried.center)
    // 只保留夹持段单个样本：未加障碍时安全；在其夹持物处放置障碍后必须被 carried 校验拒绝。
    const carryOnly: CompiledSequence = { ...sequence, samples: [{ ...transitFirst }] }
    expect(validate(carryOnly).ok).toBe(true)
    const result = validate(carryOnly, [...state.obstacles, blocker])
    expect(result.ok).toBe(false)
    expect(result.failures.some((failure) => failure.includes(`P-01×${blocker.id} (carried)`))).toBe(true)
  })

  it('仅在相邻样本中点碰撞的坏轨迹被拒绝（子步校验有效）', () => {
    const towerState = structuredClone(createInitialWorkcellState(WORKCELL))
    towerState.obstacles.push(createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0]))
    const ctx = planOn(AXIS_6R, { state: towerState })
    const sequence = expectPlanOk(ctx.result)
    const transit = sequence.samples.filter((sample) => sample.stepIndex === 4 || sample.stepIndex === 5)
    expect(transit.length).toBeGreaterThan(4)
    const first = transit[0]
    const last = transit[transit.length - 1]
    const context = { cell: WORKCELL, state: towerState, target }

    // 两端点各自单独校验均安全。
    const onlyFirst: CompiledSequence = { ...sequence, samples: [{ ...first, time: 0 }] }
    const onlyLast: CompiledSequence = { ...sequence, samples: [{ ...last, time: 0 }] }
    expect(independentFailures(AXIS_6R, onlyFirst, context)).toEqual([])
    expect(independentFailures(AXIS_6R, onlyLast, context)).toEqual([])

    // 只保留首尾两个样本：端点安全，但关节空间中点穿过塔障。
    const chord: CompiledSequence = {
      ...sequence,
      samples: [
        { ...first, time: 0, stepIndex: 4, progress: 0 },
        { ...last, time: 0.02, stepIndex: 5, progress: 1 },
      ],
    }
    const result = validateCompiledSequence({
      robot: AXIS_6R,
      cell: WORKCELL,
      workpieces: towerState.workpieces,
      obstacles: towerState.obstacles,
      activeWorkpieceId: 'P-01',
      target,
      sequence: chord,
    })
    expect(result.ok).toBe(false)
    expect(result.samples).toBe(2)
    expect(result.substeps).toBeGreaterThanOrEqual(1)
    expect(result.failures.some((failure) => failure.includes('substep'))).toBe(true)
    expect(result.failures.some((failure) => failure.includes('O-02'))).toBe(true)
  }, 60000)
})

/* -------------------------------------------------------------------------- */
/* 3D rig                                                                      */
/* -------------------------------------------------------------------------- */

describe('四套原创 3D rig 与运动学一致', () => {
  const materialStub = { standard: () => new MeshStandardMaterial() } as unknown as SceneMaterials
  const base: [number, number, number] = [-0.58, 0.96, 0.08]

  it('jointGroups 长度=主动关节数，setJoints 拒绝错误长度，TCP 与 FK 逐位一致', () => {
    for (const robot of ROBOT_CATALOG) {
      const rig = createRobotRig(materialStub, base, robot)
      expect(rig.jointGroups, robot.id).toHaveLength(robot.dof)
      expect(() => rig.setJoints(robot.joints.map(() => 0)), robot.id).not.toThrow()
      expect(() => rig.setJoints(Array(robot.dof - 1).fill(0)), robot.id).toThrow()
      const home = homeOf(robot)
      rig.setJoints(home)
      const homeFk = forwardKinematics(robot, home)
      expect(rig.getTcpLocalPosition().distanceTo(new Vector3(...homeFk.tcp.position)), robot.id).toBeLessThan(1e-9)
      // 一组一般位形。
      const joints = robot.joints.map((joint, index) => joint.min + (((index + 1) * 37) % 80) / 100 * (joint.max - joint.min))
      rig.setJoints(joints)
      const fk = forwardKinematics(robot, joints)
      expect(rig.getTcpLocalPosition().distanceTo(new Vector3(...fk.tcp.position)), robot.id).toBeLessThan(1e-9)
    }
  })

  it('3R rig 的被动调平使工具始终竖直朝下（含 J2/J3 大幅俯仰）', () => {
    const rig = createRobotRig(materialStub, base, AXIS_3R)
    for (const degrees of [[0, -35, 100], [40, 6, -76], [-120, 30, 60], [150, -60, -140]]) {
      const joints = degrees.map(degToRad)
      rig.setJoints(joints)
      rig.root.updateMatrixWorld(true)
      const anchorQuaternion = rig.tcpAnchor.getWorldQuaternion(new Quaternion())
      const toolX = new Vector3(1, 0, 0).applyQuaternion(anchorQuaternion)
      expectVecClose([toolX.x, toolX.y, toolX.z], [0, -1, 0], 1e-9)
      const fk = forwardKinematics(AXIS_3R, joints)
      expect(rig.getTcpLocalPosition().distanceTo(new Vector3(...fk.tcp.position))).toBeLessThan(1e-9)
      // TCP 始终位于被动腕心正下方 0.14 m。
      const wrist = fk.chain[3].position
      expect(fk.tcp.position[0]).toBeCloseTo(wrist[0], 9)
      expect(fk.tcp.position[1]).toBeCloseTo(wrist[1] - 0.14, 9)
      expect(fk.tcp.position[2]).toBeCloseTo(wrist[2], 9)
    }
  })

  it('6R rig 保持原观感：根节点名、夹爪组与 TCP 锚点一致，6RW/7R 根节点随机械臂命名', () => {
    const rig6 = createRobotRig(materialStub, base, AXIS_6R)
    expect(rig6.root.name).toBe('AXIS-6R robot')
    expect(rig6.gripper.name).toBe('AXIS parallel gripper')
    expect(rig6.tcpAnchor.parent).not.toBeNull()
    const rigWide = createRobotRig(materialStub, base, AXIS_6RW)
    expect(rigWide.root.name).toBe('AXIS-6R WIDE robot')
    const rig7 = createRobotRig(materialStub, base, AXIS_7R)
    expect(rig7.root.name).toBe('AXIS-7R robot')
    expect(rig7.jointGroups).toHaveLength(7)
    const rig3 = createRobotRig(materialStub, base, AXIS_3R)
    expect(rig3.root.name).toBe('AXIS-3R robot')
    expect(rig3.jointGroups).toHaveLength(3)
    // 夹爪开合只改变两指沿工具局部 Z 的位置。
    rig3.setAperture(0)
    const closed = rig3.gripper.children.filter((child) => child.type === 'Group' && Math.abs(child.position.z) > 0.001).map((child) => Math.abs(child.position.z))
    rig3.setAperture(1)
    const open = rig3.gripper.children.filter((child) => child.type === 'Group' && Math.abs(child.position.z) > 0.001).map((child) => Math.abs(child.position.z))
    expect(Math.max(...open)).toBeGreaterThan(Math.max(...closed))
    expect(Math.max(...closed)).toBeCloseTo(AXIS_3R.gripper.closedHalfSpan, 9)
    expect(Math.max(...open)).toBeCloseTo(AXIS_3R.gripper.closedHalfSpan + AXIS_3R.gripper.openTravel, 9)
  })
})
