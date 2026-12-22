import { describe, expect, it } from 'vitest'
import {
  assetDefinition,
  createAssetInstance,
  createInitialWorkcellState,
  getCellForWidth,
  WORKPIECE_CATALOG,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getConveyorContainerLayout, getConveyorFrame } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import {
  AXIS_3R,
  AXIS_6R,
  AXIS_6RW,
  AXIS_7R,
  HOME_JOINTS_DEG,
  ROBOT_CATALOG,
  gripperApertureForWidth,
  isWithinLimits,
  toolDownQuaternion,
} from '../src/domain/robot'
import {
  armSelfHits,
  armSweepStepCount,
  assetOBB,
  buildBinColliders,
  buildConveyorColliders,
  buildStaticColliders,
  carriedOBB,
  convexOverlapsOBB,
  inspectArmCollisions,
  inspectObjectPlacement,
  makeOBB,
  obbAxes,
  obbOverlaps,
  robotArmVolumes,
  type OBB,
} from '../src/simulation/collision'
import { forwardKinematics } from '../src/simulation/kinematics'

const home = HOME_JOINTS_DEG.map(degToRad)

describe('机械臂体积碰撞与环境/携带物体检查', () => {
  it('张开的平行夹爪指缝可容纳物体，手指实体仍参与碰撞', () => {
    const joints = home
    const fk = forwardKinematics(AXIS_6R, joints)
    const tcp = {
      position: fk.tcp.position.map((value, index) => value + WORKCELL.robotBase[index]) as Vec3,
      quaternion: fk.tcp.quaternion,
    }
    const localPoint = (point: Vec3): Vec3 => {
      const axes = obbAxes(makeOBB(tcp.position, [1, 1, 1], tcp.quaternion))
      return point.map((_, index) =>
        tcp.position[index] + axes[0][index] * point[0] + axes[1][index] * point[1] + axes[2][index] * point[2],
      ) as Vec3
    }
    // 指尖附近、两指中央：旧版单个 gripper 实心 OBB 会把这块真实空腔误判为碰撞。
    const gap = makeOBB(localPoint([-0.014, 0, 0]), [0.01, 0.01, 0.01], tcp.quaternion)
    // 张开时单指安装中心 z=±0.064；手指外壳中心在 TCP 前方约 20 mm。
    const finger = makeOBB(localPoint([-0.02, 0, 0.064]), [0.01, 0.01, 0.01], tcp.quaternion)
    const gripperVolumes = robotArmVolumes(AXIS_6R, WORKCELL, joints, 1).filter((volume) => volume.id === 'gripper')
    expect(gripperVolumes.some((volume) => convexOverlapsOBB(volume, gap))).toBe(false)
    expect(gripperVolumes.some((volume) => convexOverlapsOBB(volume, finger))).toBe(true)
  })

  it('6R 肘部与腕部关节鼓包的侧缘具有真实环境碰撞体积', () => {
    const joints = [0, 20, 35, 0, -30, 0].map(degToRad)
    const fk = forwardKinematics(AXIS_6R, joints)
    const world = (local: Vec3): Vec3 => local.map((value, index) => value + WORKCELL.robotBase[index]) as Vec3
    const elbowSide = makeOBB([...world(fk.chain[2].position).slice(0, 2), world(fk.chain[2].position)[2] + 0.126] as Vec3, [0.012, 0.012, 0.012])
    const wristSide = makeOBB([...world(fk.chain[4].position).slice(0, 2), world(fk.chain[4].position)[2] + 0.074] as Vec3, [0.012, 0.012, 0.012])
    for (const [targetId, collider, expectedSource] of [
      ['elbow-side', elbowSide, 'upperArm'],
      ['wrist-side', wristSide, 'wristRoll'],
    ] as const) {
      const hits = inspectArmCollisions({
        robot: AXIS_6R,
        cell: WORKCELL,
        joints,
        aperture: 1,
        assets: [],
        staticColliders: [{ id: targetId, kind: 'bin', ...collider }],
      })
      expect(
        hits.some((hit) => hit.source === expectedSource && hit.targetId === targetId),
        `${targetId} 应命中可见关节鼓包，实际 ${hits.map((hit) => `${hit.source}×${hit.targetId}`).join(', ')}`,
      ).toBe(true)
    }
  })

  it('被夹工件只豁免指垫：工件埋入掌块仍必须报告碰撞', () => {
    const fk = forwardKinematics(AXIS_6R, home)
    const tcp = makeOBB(
      fk.tcp.position.map((value, index) => value + WORKCELL.robotBase[index]) as Vec3,
      [1, 1, 1],
      fk.tcp.quaternion,
    )
    const axes = obbAxes(tcp)
    const center = tcp.center.map((value, index) => value - axes[0][index] * 0.085) as Vec3
    const probe = createAssetInstance('cube', 9, center, fk.tcp.quaternion)
    const hits = inspectArmCollisions({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: home,
      aperture: 1,
      assets: [probe],
      staticColliders: [],
      ignoreGripperAssetIds: [probe.id],
    })
    expect(hits.some((hit) => hit.source === 'gripper' && hit.targetId === probe.id)).toBe(true)
  })

  it('六种工件在各自夹持开度下不穿过掌块、导轨或手指实体', () => {
    const fk = forwardKinematics(AXIS_6R, home)
    const tcpPosition = fk.tcp.position.map((value, index) => value + WORKCELL.robotBase[index]) as Vec3
    for (const definition of WORKPIECE_CATALOG) {
      const aperture = gripperApertureForWidth(AXIS_6R, definition.gripWidth)
      expect(aperture, definition.kind).not.toBeNull()
      const asset = createAssetInstance(definition.kind, 9, tcpPosition, fk.tcp.quaternion)
      const volumes = robotArmVolumes(AXIS_6R, WORKCELL, home, aperture!).filter((volume) => volume.id === 'gripper')
      for (const volume of volumes) {
        if (volume.contactRole === 'fingerPad') continue
        expect(convexOverlapsOBB(volume, assetOBB(asset)), `${definition.kind} 与非指垫夹爪件重叠`).toBe(false)
      }
    }
  })

  it('大臂/小臂配重和线缆具有碰撞体，主壳外不再保留整层虚假实体', () => {
    const joints = AXIS_6R.joints.map(() => 0)
    const fk = forwardKinematics(AXIS_6R, joints)
    const framePoint = (chainIndex: number, local: Vec3): { center: Vec3; quaternion: Quat } => {
      const origin = fk.chain[chainIndex].position.map((value, index) => value + WORKCELL.robotBase[index]) as Vec3
      const quaternion = fk.chain[chainIndex + 1]?.quaternion ?? fk.tcp.quaternion
      const axes = obbAxes(makeOBB(origin, [1, 1, 1], quaternion))
      return {
        center: local.map((_, index) => origin[index] + axes[0][index] * local[0] + axes[1][index] * local[1] + axes[2][index] * local[2]) as Vec3,
        quaternion,
      }
    }
    const cases = [
      { id: 'forearm-counterweight', frame: 2, point: [0.115, -0.067, 0] as Vec3, source: 'forearm', hit: true },
      { id: 'upper-cable', frame: 1, point: [0.135, -0.089, 0.069] as Vec3, source: 'upperArm', hit: true },
      { id: 'forearm-empty-layer', frame: 2, point: [0.18, 0, 0.063] as Vec3, source: 'forearm', hit: false },
    ]
    for (const item of cases) {
      const pose = framePoint(item.frame, item.point)
      const hits = inspectArmCollisions({
        robot: AXIS_6R,
        cell: WORKCELL,
        joints,
        aperture: 0,
        assets: [],
        staticColliders: [{ id: item.id, kind: 'bin', ...makeOBB(pose.center, [0.002, 0.002, 0.002], pose.quaternion) }],
      })
      expect(hits.some((hit) => hit.source === item.source && hit.targetId === item.id), item.id).toBe(item.hit)
    }
  })

  it('肩部前向装配不误报，6R 后折穿叉架与向下穿基座必须命中', () => {
    for (const robot of ROBOT_CATALOG) {
      expect(armSelfHits(robotArmVolumes(robot, WORKCELL, robot.homeJointsDeg.map(degToRad), 1), robot), robot.id).toEqual([])
    }
    const backward = AXIS_6R.joints.map(() => 0)
    backward[1] = degToRad(-180)
    expect(armSelfHits(robotArmVolumes(AXIS_6R, WORKCELL, backward, 1), AXIS_6R).map((hit) => `${hit.source}×${hit.targetId}`)).toContain('turret×upperArm')
    const downward = AXIS_6R.joints.map(() => 0)
    downward[1] = degToRad(-90)
    expect(armSelfHits(robotArmVolumes(AXIS_6R, WORKCELL, downward, 1), AXIS_6R).map((hit) => `${hit.source}×${hit.targetId}`)).toContain('base×upperArm')
  })

  it('7R 腕部滚转 90° 后仍使用真实 J6 关节平面，不产生退化投影误报', () => {
    const joints = AXIS_7R.homeJointsDeg.map(degToRad)
    joints[4] = degToRad(90)
    expect(armSelfHits(robotArmVolumes(AXIS_7R, WORKCELL, joints, 1), AXIS_7R)).toEqual([])
  })

  it('默认安全位（含默认工件与障碍物）在碰撞体积模型下无碰撞', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const hits = inspectArmCollisions({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: home,
      aperture: 1,
      assets: [...state.workpieces, ...state.obstacles],
      staticColliders: buildStaticColliders(WORKCELL),
      ignoreStaticIds: ['robot-base'],
    })
    expect(hits).toEqual([])
  })

  it('限位内不等于安全：J2=-125° 虽在关节限位内，仍会与台面/安装座碰撞', () => {
    const low = [...home]
    low[1] = degToRad(-125)
    expect(isWithinLimits(AXIS_6R, low)).toBe(true)
    const hits = inspectArmCollisions({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: low,
      aperture: 1,
      assets: [],
      staticColliders: buildStaticColliders(WORKCELL),
      ignoreStaticIds: ['robot-base'],
    })
    expect(hits.map((hit) => hit.targetId)).toContain('table')
  })

  it('上臂凸包（与渲染轮廓同源）与放在其中心的工件 OBB 产生可定位命中', () => {
    const volumes = robotArmVolumes(AXIS_6R, WORKCELL, home, 1)
    const upper = volumes.find((volume) => volume.id === 'upperArm')
    expect(upper?.type).toBe('convex')
    if (!upper) return
    expect(upper.vertices.length).toBeGreaterThan(12)
    expect(upper.outline?.length).toBeGreaterThan(6)
    const intruder = createAssetInstance('mini', 9, upper.center)
    const hits = inspectArmCollisions({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: home,
      aperture: 1,
      assets: [intruder],
      staticColliders: buildStaticColliders(WORKCELL),
      ignoreStaticIds: ['robot-base'],
    })
    expect(hits.some((hit) => hit.source === 'upperArm' && hit.targetId === intruder.id)).toBe(true)
  })

  it('夹持工件作为独立碰撞体，会与转运路径上的障碍物碰撞', () => {
    const carried = carriedOBB(AXIS_6R, WORKCELL, home, {
      instance: createAssetInstance('cube', 9, [0, 0, 0]),
      pickToolQuaternion: toolDownQuaternion(0),
      pickObjectQuaternion: [0, 0, 0, 1],
    })
    const blocker = createAssetInstance('bollard', 9, carried.center, carried.quaternion)
    const hits = inspectArmCollisions({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: home,
      aperture: 0.5,
      assets: [blocker],
      staticColliders: buildStaticColliders(WORKCELL),
      carried: {
        instance: createAssetInstance('cube', 10, [0, 0, 0]),
        pickToolQuaternion: toolDownQuaternion(0),
        pickObjectQuaternion: [0, 0, 0, 1],
      },
    })
    expect(hits.some((hit) => hit.targetKind === 'carried' && hit.targetId === blocker.id)).toBe(true)
  })

  it('待放置物体与台面接触不误报，与机器人基座/其他物体重叠则判非法', () => {
    const cube = assetDefinition('cube')
    const tableRest = makeOBB([-0.3, WORKCELL.tableTopY + cube.dims[1] / 2, 0.5], cube.dims)
    const staticColliders = buildStaticColliders(WORKCELL)
    const valid = inspectObjectPlacement({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: home,
      aperture: 1,
      candidate: tableRest,
      assets: [],
      staticColliders,
    })
    expect(valid).toEqual([])
    const onRobot = makeOBB([WORKCELL.robotBase[0], 1.0, WORKCELL.robotBase[2]], [0.1, 0.1, 0.1])
    const invalid = inspectObjectPlacement({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: home,
      aperture: 1,
      candidate: onRobot,
      assets: [],
      staticColliders,
    })
    expect(invalid.length).toBeGreaterThan(0)
    expect(invalid.includes('robot-base') || invalid.some((id) => id.startsWith('robot:'))).toBe(true)
  })

  it('OBB SAT 检测区分接触与穿透，并覆盖旋转后的分离轴', () => {
    const a = makeOBB([0, 0, 0], [0.1, 0.1, 0.1])
    const touching = makeOBB([0.1, 0, 0], [0.1, 0.1, 0.1])
    const overlapping = makeOBB([0.085, 0, 0], [0.1, 0.1, 0.1])
    expect(obbOverlaps(a, touching)).toBe(false)
    expect(obbOverlaps(a, overlapping)).toBe(true)
    const rotatedQuat: Quat = [0, Math.sin(Math.PI / 8), 0, Math.cos(Math.PI / 8)]
    const rotated = makeOBB([0.115, 0, 0], [0.16, 0.04, 0.04], rotatedQuat)
    expect(obbOverlaps(a, rotated)).toBe(true)
    expect(obbOverlaps(a, makeOBB([0.4, 0, 0], [0.1, 0.1, 0.1], rotatedQuat))).toBe(false)
  })

  it('凸体 GJK 与 OBB SAT 使用一致的亚毫米接触约定，1 mm 真实穿透不得漏检', () => {
    const volume = {
      id: 'probe',
      type: 'convex' as const,
      center: [0, 0, 0] as Vec3,
      radius: Math.hypot(0.05, 0.05, 0.05),
      vertices: [-1, 1].flatMap((x) => [-1, 1].flatMap((y) => [-1, 1].map((z) => [x * 0.05, y * 0.05, z * 0.05] as Vec3))),
    }
    const touching = makeOBB([0.1, 0, 0], [0.1, 0.1, 0.1])
    const overlap1mm = makeOBB([0.099, 0, 0], [0.1, 0.1, 0.1])
    expect(obbOverlaps(makeOBB([0, 0, 0], [0.1, 0.1, 0.1]), touching)).toBe(false)
    expect(convexOverlapsOBB(volume, touching)).toBe(false)
    expect(obbOverlaps(makeOBB([0, 0, 0], [0.1, 0.1, 0.1]), overlap1mm)).toBe(true)
    expect(convexOverlapsOBB(volume, overlap1mm)).toBe(true)
  })

  it('碰撞入口拒绝 NaN/超限关节，扫掠步数同时受角度和线位移约束', () => {
    const zero = AXIS_6R.joints.map(() => 0)
    const nan = [...zero]
    nan[0] = Number.NaN
    expect(inspectArmCollisions({ robot: AXIS_6R, cell: WORKCELL, joints: nan, aperture: 1, staticColliders: [] })).toEqual([
      { source: 'joint-limits', targetId: 'joint-limits', targetKind: 'self' },
    ])
    const beyond = [...zero]
    beyond[0] = degToRad(181)
    expect(inspectArmCollisions({ robot: AXIS_6R, cell: WORKCELL, joints: beyond, aperture: 1, staticColliders: [] })[0].targetId).toBe('joint-limits')
    const yaw = [...zero]
    yaw[0] = 0.012
    expect(armSweepStepCount(AXIS_6R, zero, yaw, 0.012, 0.0015)).toBeGreaterThan(1)
    expect(armSweepStepCount(AXIS_6R, zero, zero, 0.012, 0.0015)).toBe(1)
  })

  it('夹持物与自身非指垫连杆相交时报告 carried，而不是只查环境', () => {
    const joints = [62, 100, -152, 14, -130, -32].map(degToRad)
    const instance = createAssetInstance('cube', 9, [0, 0, 0])
    const hits = inspectArmCollisions({
      robot: AXIS_6RW,
      cell: WORKCELL,
      joints,
      aperture: 0.5,
      assets: [],
      staticColliders: [],
      carried: {
        instance,
        pickToolQuaternion: toolDownQuaternion(0),
        pickObjectQuaternion: [0, 0, 0, 1],
      },
    })
    expect(hits.some((hit) => hit.source === instance.id && hit.targetKind === 'carried')).toBe(true)
  })

  it('静态碰撞体包含传送带末端容器与移动后的传送带/料箱', () => {
    const colliders = buildStaticColliders(WORKCELL)
    const staticIds = colliders.map((collider) => collider.id)
    expect(staticIds).toContain('container')
    expect(staticIds).toContain('conveyor')
    expect(staticIds).toContain('bin-floor')
    expect(staticIds.filter((id) => id.startsWith('bin-wall'))).toHaveLength(4)
    expect(staticIds.filter((id) => id.startsWith('pedestal'))).toHaveLength(2)
    expect(staticIds).toContain('robot-base')

    const layout = getConveyorContainerLayout(WORKCELL)
    const container = colliders.find((collider) => collider.id === 'container')!
    expect(container.kind).toBe('container')
    expect(container.center).toEqual(layout.center)
    expect(container.halfExtents).toEqual([layout.size[0] / 2, layout.size[1] / 2, layout.size[2] / 2])
    // 传送带 OBB 仍从台面到带面；容器从台面到容器顶。
    const conveyor = colliders.find((collider) => collider.id === 'conveyor')!
    expect(conveyor.center[1] - conveyor.halfExtents[1]).toBeCloseTo(WORKCELL.tableTopY, 12)
    expect(conveyor.center[1] + conveyor.halfExtents[1]).toBeCloseTo(WORKCELL.conveyor.beltTopY, 12)
    expect(container.center[1] - container.halfExtents[1]).toBeCloseTo(WORKCELL.tableTopY, 12)
    expect(container.center[1] + container.halfExtents[1]).toBeCloseTo(layout.topY, 12)

    expect(buildConveyorColliders(WORKCELL).map((collider) => collider.id)).toEqual(['conveyor', 'container'])
    expect(buildBinColliders(WORKCELL)).toHaveLength(5)

    const movedCell = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [-0.2, 0.2], binOffset: [-0.2, 0.2] })
    const moved = buildStaticColliders(movedCell)
    const movedLayout = getConveyorContainerLayout(movedCell)
    const movedContainer = moved.find((collider) => collider.id === 'container')!
    const movedConveyor = moved.find((collider) => collider.id === 'conveyor')!
    const movedBinFloor = moved.find((collider) => collider.id === 'bin-floor')!
    expect(movedContainer.center).toEqual(movedLayout.center)
    expect(movedContainer.center[2]).toBeCloseTo(WORKCELL.conveyor.centerZ + 0.2, 12)
    expect(movedConveyor.center[1]).toBeCloseTo((WORKCELL.tableTopY + WORKCELL.conveyor.beltTopY) / 2, 12)
    expect(movedBinFloor.center[0]).toBeCloseTo(WORKCELL.bin.position[0] - 0.2, 12)
    expect(movedBinFloor.center[2]).toBeCloseTo(WORKCELL.bin.position[2] + 0.2, 12)
  })

  it('容器是实心碰撞体：放到容器处的物体会命中 container', () => {
    const layout = getConveyorContainerLayout(WORKCELL)
    const candidate = makeOBB([layout.center[0], layout.center[1], layout.center[2]], [0.052, 0.052, 0.052])
    const hits = inspectObjectPlacement({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: home,
      aperture: 1,
      candidate,
      assets: [],
    })
    expect(hits).toContain('container')
    const onTable = makeOBB([-0.3, WORKCELL.tableTopY + 0.026, 0.5], [0.052, 0.052, 0.052])
    const tableHits = inspectObjectPlacement({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: home,
      aperture: 1,
      candidate: onTable,
      assets: [],
    })
    expect(tableHits).not.toContain('container')
  })

  it('四臂安全位无自碰撞；3R/7R 折叠位形可被非相邻自碰撞检出', () => {
    for (const robot of ROBOT_CATALOG) {
      const homeJoints = robot.homeJointsDeg.map(degToRad)
      const volumes = robotArmVolumes(robot, WORKCELL, homeJoints, 1)
      expect(armSelfHits(volumes, robot), robot.id).toEqual([])
      expect(volumes.every((volume) => volume.type === 'convex'), robot.id).toBe(true)
      expect(
        [...new Set(volumes.map((volume) => volume.id))].sort(),
        robot.id,
      ).toEqual([...robot.linkVolumes.map((link) => link.id), 'base', 'gripper'].sort())
    }
    const selfCases: Array<{ robot: typeof AXIS_3R; degrees: number[]; pair: [string, string] }> = [
      { robot: AXIS_3R, degrees: [126, -41, 155], pair: ['upperArm', 'gripper'] },
      { robot: AXIS_6RW, degrees: [62, 100, -152, 14, -130, -32], pair: ['upperArm', 'gripper'] },
      { robot: AXIS_7R, degrees: [70, -10, -31, 138, -34, 145, 178], pair: ['forearm', 'gripper'] },
    ]
    for (const item of selfCases) {
      const joints = item.degrees.map(degToRad)
      expect(isWithinLimits(item.robot, joints)).toBe(true)
      const hits = inspectArmCollisions({
        robot: item.robot,
        cell: WORKCELL,
        joints,
        aperture: 0,
        assets: [],
        staticColliders: [],
      })
      expect(hits.every((hit) => hit.targetKind === 'self')).toBe(true)
      expect(hits.some((hit) => hit.source === item.pair[0] && hit.targetId === item.pair[1])).toBe(true)
    }
  })

  it('6R/6RW 腕部按 J4→J5→J6 分段建模：旧折叠安全位与 7R 旧腕位均检出真实自穿模', () => {
    const folded = [
      { robot: AXIS_6R, degrees: [6, -16, 78, 0, -142, 0], pair: ['wristRoll', 'wristLink'] as [string, string] },
      { robot: AXIS_6RW, degrees: [6, -18, 78, 0, -150, 0], pair: ['wristRoll', 'wristLink'] as [string, string] },
      { robot: AXIS_7R, degrees: [6, -22, 68, 12, 0, -148, 0], pair: ['wrist', 'gripper'] as [string, string] },
    ]
    for (const item of folded) {
      const joints = item.degrees.map(degToRad)
      expect(isWithinLimits(item.robot, joints), item.robot.id).toBe(true)
      const volumes = robotArmVolumes(item.robot, WORKCELL, joints, 1)
      const hits = armSelfHits(volumes, item.robot)
      expect(
        hits.some((hit) => hit.source === item.pair[0] && hit.targetId === item.pair[1]),
        `${item.robot.id} 应命中 ${item.pair.join('×')}，实际 ${hits.map((hit) => `${hit.source}×${hit.targetId}`).join(', ')}`,
      ).toBe(true)
    }
    // 现安全位必须保持无自碰撞；不能通过放宽整组邻接豁免来“消掉”问题。
    for (const robot of ROBOT_CATALOG) {
      expect(armSelfHits(robotArmVolumes(robot, WORKCELL, robot.homeJointsDeg.map(degToRad), 1), robot), robot.id).toEqual([])
    }
  })
})

describe('连杆自碰撞（真实轮廓 + 关节鼓包遮挡；覆盖 3/6/7 自由度）', () => {
  const selfPairs = (robot: (typeof ROBOT_CATALOG)[number], joints: readonly number[]): string[] =>
    armSelfHits(robotArmVolumes(robot, WORKCELL, joints, 1), robot).map((hit) => `${hit.source}×${hit.targetId}`)

  it('6R / 6R WIDE / 7R：肘部真实轮廓折叠边界分别为 105/106、116/117、111/112 度', () => {
    for (const [robot, safeDeg, hitDeg] of [
      [AXIS_6R, 105, 106],
      [AXIS_6RW, 116, 117],
      [AXIS_7R, 111, 112],
    ] as const) {
      const zero = robot.joints.map(() => 0)
      const safe = [...zero]
      safe[2] = degToRad(safeDeg)
      const folded = [...zero]
      folded[2] = degToRad(hitDeg)
      expect(isWithinLimits(robot, safe), robot.id).toBe(true)
      expect(isWithinLimits(robot, folded), robot.id).toBe(true)
      expect(selfPairs(robot, safe), `${robot.id} ${safeDeg}° 不应误报`).toEqual([])
      expect(selfPairs(robot, folded), `${robot.id} ${hitDeg}° 应命中上臂×小臂`).toContain('upperArm×forearm')
    }
  })

  it('3R：负向 -119° 安全、-120° 起上臂×调平腕命中；正向 6° 安全、7° 起小臂×夹爪命中', () => {
    expect(selfPairs(AXIS_3R, [0, 0, -119].map(degToRad))).toEqual([])
    expect(selfPairs(AXIS_3R, [0, 0, -120].map(degToRad))).toContain('upperArm×wrist')
    expect(selfPairs(AXIS_3R, [0, 0, 5].map(degToRad))).toEqual([])
    expect(selfPairs(AXIS_3R, [0, 0, 6].map(degToRad))).toEqual([])
    expect(selfPairs(AXIS_3R, [0, 0, 7].map(degToRad))).toContain('forearm×gripper')
    expect(selfPairs(AXIS_3R, [0, 0, 121].map(degToRad))).toContain('forearm×gripper')
    expect(selfPairs(AXIS_3R, [0, 0, -150].map(degToRad))).toContain('upperArm×forearm')
    // 3R 工具恒朝下：正向折肘时小臂进入夹爪 OBB；旧安全位 [0,-35,100] 即此情形。
    expect(selfPairs(AXIS_3R, [0, -35, 100].map(degToRad))).toContain('forearm×gripper')
    // 当前安全位与各臂安全位均无自碰撞；零长度被动腕球/夹爪安装座不算穿模。
    for (const robot of ROBOT_CATALOG) {
      const hits = selfPairs(robot, robot.homeJointsDeg.map(degToRad))
      expect(hits, robot.id).toEqual([])
    }
  })

  it('腕部俯仰边界：6R +68/-74、6RW +73/-80、7R +57/-63，边界内不误报', () => {
    const check = (robot: (typeof ROBOT_CATALOG)[number], index: number, safeDeg: number, hitDeg: number): void => {
      const safe = robot.joints.map(() => 0)
      safe[index] = degToRad(safeDeg)
      const hit = robot.joints.map(() => 0)
      hit[index] = degToRad(hitDeg)
      const pair = index === 4 ? 'wristRoll×wristLink' : 'wrist×toolLink'
      expect(selfPairs(robot, safe), `${robot.id} ${safeDeg}°`).toEqual([])
      expect(selfPairs(robot, hit), `${robot.id} ${hitDeg}°`).toContain(pair)
    }
    check(AXIS_6R, 4, 67, 68)
    check(AXIS_6R, 4, -73, -74)
    check(AXIS_6RW, 4, 72, 73)
    check(AXIS_6RW, 4, -79, -80)
    check(AXIS_7R, 5, 56, 57)
    check(AXIS_7R, 5, -62, -63)
  })

  it('共享关节鼓包内的结构搭接不计入自碰撞：6R J5=30°/60° 通过，只有露出鼓包的真实重叠才命中', () => {
    for (const deg of [30, 60]) {
      const joints = [0, 0, 0, 0, deg, 0].map(degToRad)
      expect(selfPairs(AXIS_6R, joints), `J5=${deg}°`).toEqual([])
    }
    expect(selfPairs(AXIS_6R, [0, 0, 0, 0, 90, 0].map(degToRad))).toContain('wristRoll×wristLink')
    // 3R 的调平拉杆归入腕连杆组后，在肘部负向深折时会提前挡住上臂×腕的穿模。
    expect(selfPairs(AXIS_3R, [0, 0, -119].map(degToRad))).toEqual([])
    expect(selfPairs(AXIS_3R, [0, 0, -120].map(degToRad))).toContain('upperArm×wrist')
  })

  it('inspectArmCollisions 对同一连杆 id 的多个凸包命中做去重', () => {
    const hits = inspectArmCollisions({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: [0, 0, 150, 0, 0, 0].map(degToRad),
      aperture: 0,
      assets: [],
      staticColliders: [],
    })
    const elbowHits = hits.filter((hit) => hit.source === 'upperArm' && hit.targetId === 'forearm' && hit.targetKind === 'self')
    expect(elbowHits).toHaveLength(1)
    expect(new Set(hits.map((hit) => `${hit.source}|${hit.targetId}|${hit.targetKind}`)).size).toBe(hits.length)
  })

  it('连杆滚转不改变相邻折叠关系：6R 肘部 105° 在任意 J4/J6 滚转下仍安全，106° 仍命中', () => {
    for (const roll of [0, 90, 180, -90]) {
      const zero = [0, 0, 0, 0, 0, 0]
      const safe = [...zero]
      safe[2] = degToRad(105)
      safe[3] = degToRad(roll)
      safe[5] = degToRad(roll === 180 ? -180 : 180 - roll)
      expect(selfPairs(AXIS_6R, safe), `roll=${roll}`).toEqual([])
      const folded = [...zero]
      folded[2] = degToRad(106)
      folded[3] = degToRad(roll)
      expect(selfPairs(AXIS_6R, folded), `roll=${roll}`).toContain('upperArm×forearm')
    }
  })

  it('关节限位端点上的折叠也按同一规则判定（6R J3=-155° 与 7R J3=150°）', () => {
    expect(isWithinLimits(AXIS_6R, [0, 0, -155, 0, 0, 0].map(degToRad))).toBe(true)
    expect(selfPairs(AXIS_6R, [0, 0, -155, 0, 0, 0].map(degToRad))).toContain('upperArm×forearm')
    expect(isWithinLimits(AXIS_7R, [0, 0, 150, 0, 0, 0, 0].map(degToRad))).toBe(true)
    expect(selfPairs(AXIS_7R, [0, 0, 150, 0, 0, 0, 0].map(degToRad))).toContain('upperArm×forearm')
  })

  it('相邻折叠自碰撞进入 inspectArmCollisions 的统一命中列表（targetKind=self）', () => {
    const hits = inspectArmCollisions({
      robot: AXIS_6R,
      cell: WORKCELL,
      joints: [0, 0, 150, 0, 0, 0].map(degToRad),
      aperture: 0,
      assets: [],
      staticColliders: [],
    })
    expect(hits.some((hit) => hit.source === 'upperArm' && hit.targetId === 'forearm' && hit.targetKind === 'self')).toBe(true)
  })
})

/** OBB 的水平世界 AABB（用带朝向的 OBB 轴投影，避免只验证中心/半长）。 */
function obbHorizontalBounds(obb: OBB): { minX: number; maxX: number; minZ: number; maxZ: number } {
  const axes = obbAxes(obb)
  const hx =
    Math.abs(axes[0][0]) * obb.halfExtents[0] +
    Math.abs(axes[1][0]) * obb.halfExtents[1] +
    Math.abs(axes[2][0]) * obb.halfExtents[2]
  const hz =
    Math.abs(axes[0][2]) * obb.halfExtents[0] +
    Math.abs(axes[1][2]) * obb.halfExtents[1] +
    Math.abs(axes[2][2]) * obb.halfExtents[2]
  return {
    minX: obb.center[0] - hx,
    maxX: obb.center[0] + hx,
    minZ: obb.center[2] - hz,
    maxZ: obb.center[2] + hz,
  }
}

describe('传送带四向朝向的碰撞体（2.3）', () => {
  const cubeDims: Vec3 = [0.052, 0.052, 0.052]

  it('yaw=0 时皮带/容器碰撞体四元数为单位四元数，旧几何数值不变', () => {
    const [conveyor, container] = buildConveyorColliders(WORKCELL)
    expect(conveyor.quaternion).toEqual([0, 0, 0, 1])
    expect(container.quaternion).toEqual([0, 0, 0, 1])
    expect(conveyor.center[0]).toBeCloseTo(0.7, 12)
    expect(conveyor.center[1]).toBeCloseTo(0.82, 12)
    expect(conveyor.center[2]).toBeCloseTo(0.36, 12)
    expect(conveyor.halfExtents[0]).toBeCloseTo(0.66, 12)
    expect(conveyor.halfExtents[1]).toBeCloseTo(0.04, 12)
    expect(conveyor.halfExtents[2]).toBeCloseTo(0.17, 12)
    expect(container.center).toEqual(getConveyorContainerLayout(WORKCELL).center)
    expect(container.center[0]).toBeCloseTo(1.48, 12)
    expect(container.center[2]).toBeCloseTo(0.36, 12)
    expect(container.halfExtents).toEqual([0.12, 0.15, 0.19])
  })

  it('四向碰撞体：OBB 带 yaw 四元数，皮带/容器世界 AABB 与 frame.beltBounds / 容器一致', () => {
    for (const yaw of [0, 90, 180, 270]) {
      const cell = getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: yaw })
      const frame = getConveyorFrame(cell)
      const [conveyor, container] = buildConveyorColliders(cell)
      const expectedQuat = yaw === 180 ? [0, 1, 0, 0] : yawQuaternion((yaw * Math.PI) / 180)
      expect(conveyor.quaternion, `yaw=${yaw}`).toEqual(expectedQuat)
      expect(container.quaternion, `yaw=${yaw}`).toEqual(expectedQuat)
      // 皮带本体从台面到带面，中心在 pivot 正上方。
      expect(conveyor.center[0]).toBeCloseTo(frame.pivot[0], 12)
      expect(conveyor.center[2]).toBeCloseTo(frame.pivot[2], 12)
      expect(conveyor.center[1]).toBeCloseTo((WORKCELL.tableTopY + WORKCELL.conveyor.beltTopY) / 2, 12)
      expect(conveyor.halfExtents).toEqual([frame.length / 2, (frame.beltTopY - WORKCELL.tableTopY) / 2, frame.width / 2])
      // 用带朝向的 OBB 轴投影出世界 AABB，应精确等于 frame.beltBounds。
      const beltAABB = obbHorizontalBounds(conveyor)
      expect(beltAABB.minX, `yaw=${yaw} belt minX`).toBeCloseTo(frame.beltBounds.minX, 12)
      expect(beltAABB.maxX, `yaw=${yaw} belt maxX`).toBeCloseTo(frame.beltBounds.maxX, 12)
      expect(beltAABB.minZ, `yaw=${yaw} belt minZ`).toBeCloseTo(frame.beltBounds.minZ, 12)
      expect(beltAABB.maxZ, `yaw=${yaw} belt maxZ`).toBeCloseTo(frame.beltBounds.maxZ, 12)
      // 容器 OBB 中心/半长与世界坐标来自 frame；容器世界 AABB 落在 frame.footprintBounds 内。
      expect(container.center).toEqual(frame.container.center)
      expect(container.halfExtents).toEqual([0.12, 0.15, 0.19])
      expect(container.center[1] - container.halfExtents[1]).toBeCloseTo(WORKCELL.tableTopY, 12)
      expect(container.center[1] + container.halfExtents[1]).toBeCloseTo(frame.container.topY, 12)
      const containerAABB = obbHorizontalBounds(container)
      expect(containerAABB.minX).toBeGreaterThanOrEqual(frame.footprintBounds.minX - 1e-12)
      expect(containerAABB.maxX).toBeLessThanOrEqual(frame.footprintBounds.maxX + 1e-12)
      expect(containerAABB.minZ).toBeGreaterThanOrEqual(frame.footprintBounds.minZ - 1e-12)
      expect(containerAABB.maxZ).toBeLessThanOrEqual(frame.footprintBounds.maxZ + 1e-12)
    }
  })

  it('yaw=90/270 关键世界坐标：带体绕 pivot 转 90°，容器落在 -Z / +Z 端外侧', () => {
    const [conv90, cont90] = buildConveyorColliders(getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: 90 }))
    expect(conv90.center[0]).toBeCloseTo(0.7, 12)
    expect(conv90.center[2]).toBeCloseTo(0.36, 12)
    expect(cont90.center[0]).toBeCloseTo(0.7, 12)
    expect(cont90.center[1]).toBeCloseTo(0.93, 12)
    expect(cont90.center[2]).toBeCloseTo(-0.42, 12)
    const [conv270, cont270] = buildConveyorColliders(getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: 270 }))
    expect(conv270.center[0]).toBeCloseTo(0.7, 12)
    expect(conv270.center[2]).toBeCloseTo(0.36, 12)
    expect(cont270.center[0]).toBeCloseTo(0.7, 12)
    expect(cont270.center[2]).toBeCloseTo(1.14, 12)
    // OBB 覆盖的是旋转后的矩形：90° 时带面 x∈[0.53,0.87]、z∈[-0.30,1.02]。
    const cube = makeOBB([0.75, 0.856, 0.7], cubeDims)
    expect(obbOverlaps(cube, conv90)).toBe(true)
    // 旧带面远点（x=1.2,z=0.36）在未旋转时命中，90° 时不再命中。
    const oldBeltPoint = makeOBB([1.2, 0.856, 0.36], cubeDims)
    expect(obbOverlaps(oldBeltPoint, buildConveyorColliders(WORKCELL)[0])).toBe(true)
    expect(obbOverlaps(oldBeltPoint, conv90)).toBe(false)
    expect(obbOverlaps(oldBeltPoint, conv270)).toBe(false)
    // 容器：90° 时在 [0.70,-0.42]，旧位置 [1.48,0.36] 不再命中；270° 时在 [0.70,1.14]。
    const oldContainer = makeOBB([1.48, 0.98, 0.36], cubeDims)
    expect(obbOverlaps(oldContainer, buildConveyorColliders(WORKCELL)[1])).toBe(true)
    expect(obbOverlaps(oldContainer, cont90)).toBe(false)
    expect(obbOverlaps(oldContainer, cont270)).toBe(false)
    expect(obbOverlaps(makeOBB([0.7, 0.98, -0.42], cubeDims), cont90)).toBe(true)
    expect(obbOverlaps(makeOBB([0.7, 0.98, 1.14], cubeDims), cont270)).toBe(true)
    // 带体对容器位置不误报：容器旋转后 OBB 不与带体重叠（容器横向 0.38 > 带宽 0.34，但沿带在末端之外）。
    expect(obbOverlaps(cont90, conv90)).toBe(false)
    expect(obbOverlaps(cont270, conv270)).toBe(false)
  })

  it('yaw=180：容器移到 X=endX-0.24 一侧，旧末端位置不再阻挡放置；四向安全位机械臂均无碰撞', () => {
    const cell180 = getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: 180 })
    const [conv180, cont180] = buildConveyorColliders(cell180)
    expect(conv180.quaternion).toEqual([0, 1, 0, 0])
    expect(cont180.quaternion).toEqual([0, 1, 0, 0])
    expect(cont180.center[0]).toBeCloseTo(-0.08, 12)
    expect(cont180.center[2]).toBeCloseTo(0.36, 12)
    const cube = makeOBB([-0.08, 0.98, 0.36], cubeDims)
    expect(obbOverlaps(cube, cont180)).toBe(true)
    expect(obbOverlaps(makeOBB([1.48, 0.98, 0.36], cubeDims), cont180)).toBe(false)
    // 旧容器位置 [1.48,0.36] 在 yaw=180 下只有台面（不再命中 container）。
    expect(
      inspectObjectPlacement({
        robot: AXIS_6R,
        cell: cell180,
        joints: home,
        aperture: 1,
        candidate: makeOBB([1.48, 0.98, 0.36], cubeDims),
        assets: [],
      }),
    ).not.toContain('container')
    // 旋转后的皮带/容器按朝向参与“放置检查”。
    for (const yaw of [0, 90, 180, 270]) {
      const cell = getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: yaw })
      const frame = getConveyorFrame(cell)
      const onBelt = frame.point(0.5, frame.beltTopY + 0.02, 0)
      const beltHits = inspectObjectPlacement({
        robot: AXIS_6R,
        cell,
        joints: home,
        aperture: 1,
        candidate: makeOBB([onBelt[0], onBelt[1], onBelt[2]], cubeDims),
        assets: [],
      })
      expect(beltHits, `yaw=${yaw} belt`).toContain('conveyor')
      const containerHits = inspectObjectPlacement({
        robot: AXIS_6R,
        cell,
        joints: home,
        aperture: 1,
        candidate: makeOBB(
          [frame.container.center[0], frame.container.center[1] + 0.05, frame.container.center[2]],
          cubeDims,
        ),
        assets: [],
      })
      expect(containerHits, `yaw=${yaw} container`).toContain('container')
      // 默认安全位不与旋转后的传送带/容器相撞。
      const armHits = inspectArmCollisions({
        robot: AXIS_6R,
        cell,
        joints: home,
        aperture: 1,
        assets: [],
        ignoreStaticIds: ['robot-base'],
      })
      expect(armHits, `yaw=${yaw} arm`).toEqual([])
    }
  })
})
