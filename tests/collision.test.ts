import { describe, expect, it } from 'vitest'
import { assetDefinition, createAssetInstance, createInitialWorkcellState } from '../src/domain/assets'
import { WORKCELL } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import { AXIS_6R, HOME_JOINTS_DEG, isWithinLimits, toolDownQuaternion } from '../src/domain/robot'
import {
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
})
