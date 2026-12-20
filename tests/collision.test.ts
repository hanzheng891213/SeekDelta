import { describe, expect, it } from 'vitest'
import {
  assetDefinition,
  createAssetInstance,
  createInitialWorkcellState,
  getCellForWidth,
} from '../src/domain/assets'
import { WORKCELL, getConveyorContainerLayout } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import {
  AXIS_3R,
  AXIS_6R,
  AXIS_6RW,
  AXIS_7R,
  HOME_JOINTS_DEG,
  ROBOT_CATALOG,
  isWithinLimits,
  toolDownQuaternion,
} from '../src/domain/robot'
import {
  armSelfHits,
  buildBinColliders,
  buildConveyorColliders,
  buildStaticColliders,
  carriedOBB,
  inspectArmCollisions,
  inspectObjectPlacement,
  makeOBB,
  obbOverlaps,
  robotArmVolumes,
} from '../src/simulation/collision'

const home = HOME_JOINTS_DEG.map(degToRad)

describe('机械臂体积碰撞与环境/携带物体检查', () => {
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

  it('上臂胶囊体与放在其中心的工件 OBB 产生可定位命中', () => {
    const volumes = robotArmVolumes(AXIS_6R, WORKCELL, home, 1)
    const upper = volumes.find((volume) => volume.id === 'upperArm')
    expect(upper?.type).toBe('capsule')
    if (!upper || upper.type !== 'capsule') return
    const middle: Vec3 = [
      (upper.a[0] + upper.b[0]) / 2,
      (upper.a[1] + upper.b[1]) / 2,
      (upper.a[2] + upper.b[2]) / 2,
    ]
    const intruder = createAssetInstance('mini', 9, middle)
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
      expect(volumes.filter((volume) => volume.type === 'capsule').length, robot.id).toBe(
        robot.linkVolumes.length,
      )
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
})
