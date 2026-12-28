import { describe, expect, it } from 'vitest'
import { Quaternion, Vector3 } from 'three'
import {
  assetDefinition,
  azimuthFromBase,
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  yawQuaternion,
  type AssetInstance,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import { AXIS_6R, gripperApertureForWidth, toolDownQuaternion } from '../src/domain/robot'
import {
  validateManualGraspTeaching,
  type ManualGraspTeaching,
} from '../src/domain/manualGraspTeaching'
import {
  CONTACT_RULES,
  isAllowedFingerPadContact,
} from '../src/simulation/contactRules'
import {
  assetOBB,
  convexObbPenetrationDepth,
  inspectArmCollisions,
  obbAxes,
  robotArmVolumes,
  uprightCosine,
  type ArmCollisionHit,
} from '../src/simulation/collision'
import { solveIK } from '../src/simulation/kinematics'
import { quatFromTuple, quatToTuple } from '../src/simulation/math'
import {
  planWorkcellMotion,
  planWorkcellMotionPlan,
  type PlanRequest,
} from '../src/simulation/planner'
import {
  findSupportAt,
  getSupportSurfaces,
  isSupportedRestPose,
  type SupportSurface,
} from '../src/simulation/support'

/**
 * V2.0 G08 · 上件可达但夹爪指尖撞下件（Node 级，受控场景）。
 *
 * 叠放：P-02 bar 96×36×50 正放于台面，P-03 slab 78×22×50 居中正放在 bar 顶面
 * （bar 顶面 0.816 m，slab 底面 0.816 m，四角均由 P-02 承托）。
 * 标准 tool-down 自动规划整段通过（上件可达；指垫最低点仍在 bar 顶面之上约 8 mm）。
 * 受控人工倾斜 55° 夹持（TCP=上件中心、夹持 78 mm 长边）则让夹爪指垫/指体在
 * 闭合时压入下件 P-02：aperture=1 的接近状态对 P-02 零穿透，闭合到 0.7717 后两枚
 * fingerPad 均压入约 1.96 mm、指体约 3.54 mm。
 *
 * 规划器实际报出的阶段是 `pick-lift`（其“夹持态”检查在抬升前以闭合后的开度执行），
 * 未改写阶段名；detail / relatedPairs 仅含真实对象对 gripper×P-02。这是受控手动倾斜
 * 抓取复现；标准自动竖直策略因 8 mm 几何间隙不会撞下件（如实记录，不冒充自动策略命中）。
 */

const ROBOT = AXIS_6R
const STACK_X = -0.05
const STACK_Z = 0.0
const TILT_DEG = 55
const CLEARANCE_M = 0.14
const PICK_WIDTH_M = 0.078

function buildStack() {
  const state = createInitialWorkcellState(WORKCELL)
  const cell = getCellForState(WORKCELL, state)
  const barDef = assetDefinition('bar')
  const slabDef = assetDefinition('slab')
  const yaw = azimuthFromBase(WORKCELL, STACK_X, STACK_Z)
  const q = yawQuaternion(yaw)
  const barCenter: Vec3 = [STACK_X, WORKCELL.tableTopY + barDef.dims[1] / 2, STACK_Z]
  const bar = createAssetInstance('bar', 2, barCenter, q)
  const slabCenter: Vec3 = [
    STACK_X,
    WORKCELL.tableTopY + barDef.dims[1] + slabDef.dims[1] / 2,
    STACK_Z,
  ]
  const slab = createAssetInstance('slab', 3, slabCenter, q)
  state.workpieces.push(bar, slab)
  state.activeWorkpieceId = slab.id
  const placed = getWorkpieceRestPose(cell).placed
  const target = {
    position: [placed[0], cell.conveyor.beltTopY + slabDef.dims[1] / 2, placed[2]] as Vec3,
    quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as Quat,
  }
  const home = ROBOT.homeJointsDeg.map(degToRad)
  const request: PlanRequest = {
    robot: ROBOT,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: slab.id,
    target,
    startJoints: home,
    homeJoints: home,
  }
  return { state, cell, bar, slab, barDef, slabDef, yaw, barCenter, slabCenter, target, home, request }
}

function makeTiltManual(scn: ReturnType<typeof buildStack>): {
  manual: ManualGraspTeaching
  aperture: number
} {
  // 工具局部 +Z = 两指开合方向。toolDown(yaw + 90°) 令闭合轴 = 上件局部 X（78 mm 长边）；
  // 再绕工具局部 Z 倾斜 55°，使指垫/指体在闭合后伸到上件底面以下。
  const base = quatFromTuple(toolDownQuaternion(scn.yaw + Math.PI / 2))
  const tilted = base.multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), degToRad(TILT_DEG)))
  const toolQuaternion = quatToTuple(tilted)
  const toolXv = new Vector3(1, 0, 0).applyQuaternion(quatFromTuple(toolQuaternion))
  const approachDir: Vec3 = [-toolXv.x, -toolXv.y, -toolXv.z]
  const aperture = gripperApertureForWidth(ROBOT, PICK_WIDTH_M)
  if (aperture === null) throw new Error('slab 长边超出夹爪开度范围')
  return {
    aperture,
    manual: {
      id: 'g08-tilt55-shift0',
      label: 'G08 受控斜向夹持 tilt 55° / 夹持 78 mm 长边 / TCP=上件中心',
      width: PICK_WIDTH_M,
      aperture,
      toolQuaternion,
      graspPosition: [...scn.slabCenter] as Vec3,
      approachDir,
      clearance: CLEARANCE_M,
      placeToolQuaternion: toolDownQuaternion(degToRad(scn.cell.target.yawDeg)),
    },
  }
}

function supportSurfaces(scn: ReturnType<typeof buildStack>): SupportSurface[] {
  return getSupportSurfaces(scn.cell, [
    scn.state.workpieces[0],
    scn.bar,
    ...scn.state.obstacles,
  ])
}

function assertFourCornersSupported(asset: AssetInstance, surfaces: readonly SupportSurface[]): void {
  const obb = assetOBB(asset)
  const axes = obbAxes(obb)
  const corners: Vec3[] = []
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const local: Vec3 = [sx * obb.halfExtents[0] * 0.92, -obb.halfExtents[1], sz * obb.halfExtents[2] * 0.92]
      corners.push([
        obb.center[0] + axes[0][0] * local[0] + axes[1][0] * local[1] + axes[2][0] * local[2],
        obb.center[1] + axes[0][1] * local[0] + axes[1][1] * local[1] + axes[2][1] * local[2],
        obb.center[2] + axes[0][2] * local[0] + axes[1][2] * local[1] + axes[2][2] * local[2],
      ])
    }
  }
  expect(isSupportedRestPose(obb, surfaces)).toBe(true)
  for (const corner of corners) {
    const surface = findSupportAt(surfaces, corner[0], corner[2])
    expect(surface).not.toBeNull()
    expect(Math.abs((surface?.topY ?? NaN) - corner[1])).toBeLessThanOrEqual(0.005)
  }
}

interface PartDepthEvidence {
  padDepthsM: number[]
  otherGripperPartDepthsM: number[]
  maxPadDepthM: number
  maxOtherDepthM: number
  hitsLower: ArmCollisionHit[]
}

function gripperDepthsVsLower(
  scn: ReturnType<typeof buildStack>,
  joints: readonly number[],
  aperture: number,
): PartDepthEvidence {
  const lowerObb = assetOBB(scn.bar)
  const volumes = robotArmVolumes(ROBOT, scn.cell, joints, aperture).filter((volume) => volume.id === 'gripper')
  const padDepthsM: number[] = []
  const otherDepthsM: number[] = []
  for (const volume of volumes) {
    const depth = convexObbPenetrationDepth(volume, lowerObb)
    if (volume.contactRole === 'fingerPad') padDepthsM.push(depth)
    else otherDepthsM.push(depth)
  }
  const hitsLower = inspectArmCollisions({
    robot: ROBOT,
    cell: scn.cell,
    joints,
    aperture,
    assets: [scn.bar],
    ignoreStaticIds: ['robot-base'],
  }).filter((hit) => hit.targetId === scn.bar.id)
  return {
    padDepthsM,
    otherGripperPartDepthsM: otherDepthsM,
    maxPadDepthM: Math.max(0, ...padDepthsM),
    maxOtherDepthM: Math.max(0, ...otherDepthsM),
    hitsLower,
  }
}

describe('V2.0 G08 薄上件指尖撞下件（稳定叠放 + 受控倾斜抓取闭合）', () => {
  it('P-02 bar + P-03 slab 稳定叠放：标准自动规划整段通过（上件可达）；标准指垫与下件顶面仍有 8 mm 间隙', () => {
    const scn = buildStack()
    const surfaces = supportSurfaces(scn)
    assertFourCornersSupported(scn.slab, surfaces)
    assertFourCornersSupported(scn.bar, getSupportSurfaces(scn.cell, [scn.state.workpieces[0], ...scn.state.obstacles]))
    expect(scn.barCenter[1] + scn.barDef.dims[1] / 2).toBeCloseTo(0.816, 9)
    expect(scn.slabCenter[1] - scn.slabDef.dims[1] / 2).toBeCloseTo(0.816, 9)
    expect(uprightCosine(scn.slab.quaternion)).toBeCloseTo(1, 9)

    // 真实标准自动规划 + 编译 + 完整验证：上件可达、整段通过。
    const auto = planWorkcellMotion({ ...scn.request })
    expect(auto.ok).toBe(true)
    if (!auto.ok) return
    expect(auto.sequence.workpieceId).toBe(scn.slab.id)
    expect(auto.sequence.steps).toHaveLength(10)
    expect(auto.sequence.samples.length).toBeGreaterThan(0)
    expect(auto.sequence.diagnostics.validated).toBe(true)
    expect(auto.sequence.diagnostics.validationSamples ?? 0).toBeGreaterThan(0)

    // 标准 tool-down 抓取：夹爪最低点高于下件 P-02 顶面约 8 mm（不是验证器漏检）。
    const stdToolQ = toolDownQuaternion(scn.yaw)
    const targetPose = {
      position: [
        scn.slabCenter[0] - scn.cell.robotBase[0],
        scn.slabCenter[1] - scn.cell.robotBase[1],
        scn.slabCenter[2] - scn.cell.robotBase[2],
      ] as Vec3,
      quaternion: stdToolQ,
    }
    const stdIk = solveIK(ROBOT, targetPose, {
      seeds: [scn.home],
      minY: scn.cell.tableTopY - scn.cell.robotBase[1] - 0.005,
      maxIterations: 400,
      maxStepRad: 0.32,
      positionTolerance: 5e-4,
      orientationTolerance: 2e-3,
    })
    expect(stdIk.status).toBe('solved')
    if (!stdIk.joints) return
    const stdVolumes = robotArmVolumes(ROBOT, scn.cell, stdIk.joints, 1).filter((volume) => volume.id === 'gripper')
    expect(stdVolumes.length).toBeGreaterThan(0)
    const minGripperY = Math.min(...stdVolumes.flatMap((volume) => volume.vertices.map((vertex) => vertex[1])))
    expect(minGripperY).toBeGreaterThan(0.824)
    expect(minGripperY).toBeCloseTo(0.824036, 5)
    expect(scn.barCenter[1] + scn.barDef.dims[1] / 2).toBeCloseTo(0.816, 9)
  }, 300000)

  it('受控倾斜 55° manualGrasp：接近 aperture=1 不碰下件；闭合后 fingerPad/指体压入 P-02；planner 以 pick-lift + gripper×P-02 拒绝且无候选/许可', () => {
    const scn = buildStack()
    const { manual, aperture } = makeTiltManual(scn)
    expect(validateManualGraspTeaching(ROBOT, manual).ok).toBe(true)
    expect(aperture).toBeGreaterThan(0)
    expect(aperture).toBeLessThan(1)
    expect(manual.graspPosition).toEqual(scn.slabCenter)

    // 规划入口：manualGraspOnly 只用这个受控候选，真实碰撞筛选拒绝。
    const rejected = planWorkcellMotionPlan({
      ...scn.request,
      manualGrasp: manual,
      manualGraspOnly: true,
    })
    expect(rejected.ok).toBe(false)
    if (rejected.ok) return
    expect(rejected.error.code).toBe('no-safe-approach')
    expect(rejected.error.stage).toBe('pick-lift')
    expect(rejected.error.detail).toContain('gripper×P-02')
    expect(rejected.error.detail).not.toContain('P-03×P-02')
    const related = (rejected.error.diagnostics?.relatedObjects ?? [])
      .filter((item) => item.role === 'collision-source' || item.role === 'collision-target')
      .map((item) => `${item.id}:${item.role}`)
    expect(related).toEqual(['gripper:collision-source', 'P-02:collision-target'])
    expect(rejected.error.candidate).toBeUndefined()
    expect(rejected.error.validation).toBeUndefined()
    // 编译 + 验证入口同样拒绝且不产出序列（no candidate / no validation）。
    const compileRejected = planWorkcellMotion({
      ...scn.request,
      manualGrasp: manual,
      manualGraspOnly: true,
    })
    expect(compileRejected.ok).toBe(false)
    if (!compileRejected.ok) {
      expect(compileRejected.error.code).toBe('no-safe-approach')
      expect(compileRejected.error.stage).toBe('pick-lift')
    }

    // 同一 qPick 下的闭合几何：接近（aperture=1）零穿透；闭合到指令开度后压入下件。
    const graspIk = solveIK(
      ROBOT,
      {
        position: [
          manual.graspPosition![0] - scn.cell.robotBase[0],
          manual.graspPosition![1] - scn.cell.robotBase[1],
          manual.graspPosition![2] - scn.cell.robotBase[2],
        ] as Vec3,
        quaternion: manual.toolQuaternion,
      },
      {
        seeds: [scn.home],
        minY: scn.cell.tableTopY - scn.cell.robotBase[1] - 0.005,
        maxIterations: 400,
        maxStepRad: 0.32,
        positionTolerance: 5e-4,
        orientationTolerance: 2e-3,
      },
    )
    expect(graspIk.status).toBe('solved')
    if (!graspIk.joints) return
    const atOpen = gripperDepthsVsLower(scn, graspIk.joints, 1)
    const atClosed = gripperDepthsVsLower(scn, graspIk.joints, aperture)
    expect(atOpen.padDepthsM).toHaveLength(2)
    expect(atOpen.maxPadDepthM).toBe(0)
    expect(atOpen.maxOtherDepthM).toBe(0)
    expect(atOpen.hitsLower).toEqual([])

    expect(atClosed.padDepthsM).toHaveLength(2)
    expect(atClosed.padDepthsM.every((depth) => depth > 0.0008)).toBe(true)
    expect(atClosed.padDepthsM.every((depth) => depth > 0.001)).toBe(true)
    expect(atClosed.maxPadDepthM).toBeGreaterThan(0.0019)
    expect(atClosed.maxPadDepthM).toBeLessThan(0.0021)
    expect(atClosed.maxOtherDepthM).toBeGreaterThan(0.0008)
    expect(atClosed.hitsLower.length).toBeGreaterThan(0)
    expect(new Set(atClosed.hitsLower.map((hit) => `${hit.source}×${hit.targetId}`))).toEqual(new Set(['gripper×P-02']))

    // 碰撞由“闭合”产生：扫描 aperture，首次接触发生在 1 与指令开度之间。
    let firstAny: number | null = null
    let firstPad: number | null = null
    for (let step = 0; step <= 60; step += 1) {
      const probeAperture = 1 - ((1 - aperture) * step) / 60
      const evidence = gripperDepthsVsLower(scn, graspIk.joints, probeAperture)
      if (firstAny === null && (evidence.maxPadDepthM > 0 || evidence.maxOtherDepthM > 0)) {
        firstAny = probeAperture
      }
      if (firstPad === null && evidence.maxPadDepthM > 0) firstPad = probeAperture
    }
    expect(firstAny).not.toBeNull()
    expect(firstPad).not.toBeNull()
    expect(firstAny!).toBeLessThan(1)
    expect(firstAny!).toBeGreaterThan(aperture)
    expect(firstPad!).toBeLessThan(1)
    expect(firstPad!).toBeGreaterThan(aperture)

    // 4.5 mm 指垫容差只对活动工件 P-03 适用；对下件 P-02 不允许，且指体完全不属指垫豁免。
    const lowerAllowed = isAllowedFingerPadContact(
      { contactRole: 'fingerPad', targetId: scn.bar.id, targetKind: 'asset', penetrationM: atClosed.maxPadDepthM },
      'beforeGrip',
      scn.slab.id,
      CONTACT_RULES,
    )
    expect(lowerAllowed).toBe(false)
  }, 300000)
})
