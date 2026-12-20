import { describe, expect, it } from 'vitest'
import {
  assetDefinition,
  createAssetInstance,
  createInitialWorkcellState,
  getCellForWidth,
  yawQuaternion,
  type WorkcellState,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose, type CellDefinition } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import { AXIS_6R, AXIS_6RW, AXIS_7R, HOME_JOINTS_DEG, isWithinLimits, type RobotDefinition } from '../src/domain/robot'
import { forwardKinematics } from '../src/simulation/kinematics'
import { planWorkcellMotion, type PlanResult } from '../src/simulation/planner'
import { validateSequenceCollisions } from './helpers/planCollision'

const home = HOME_JOINTS_DEG.map(degToRad)
const initialState = createInitialWorkcellState(WORKCELL)
const restPlaced = getWorkpieceRestPose(WORKCELL).placed
const defaultTarget = (): { position: Vec3; quaternion: Quat } => ({
  position: [...restPlaced] as Vec3,
  quaternion: yawQuaternion(degToRad(WORKCELL.target.yawDeg)),
})

function plan(
  state: WorkcellState,
  target: { position: Vec3; quaternion: Quat } = defaultTarget(),
  startJoints: readonly number[] = home,
  robot: RobotDefinition = AXIS_6R,
  cell: CellDefinition = WORKCELL,
): PlanResult {
  return planWorkcellMotion({
    robot,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: state.activeWorkpieceId ?? '',
    target,
    startJoints,
    homeJoints: robot.homeJointsDeg.map(degToRad),
  })
}

function assertSafe(
  state: WorkcellState,
  target: { position: Vec3; quaternion: Quat },
  result: PlanResult,
  robot: RobotDefinition = AXIS_6R,
  cell: CellDefinition = WORKCELL,
): void {
  expect(result.ok, result.ok ? '' : JSON.stringify(result.error)).toBe(true)
  if (!result.ok) return
  const failures = validateSequenceCollisions({
    robot,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: state.activeWorkpieceId ?? '',
    target,
    sequence: result.sequence,
  })
  expect(failures).toEqual([])
  expect(result.sequence.diagnostics.validated).toBe(true)
  expect(result.sequence.diagnostics.validationSamples).toBe(result.sequence.samples.length)
  expect(result.sequence.diagnostics.validationSubsteps).toBe(result.sequence.samples.length - 1)
}

describe('按当前场景动态求解抓取—放置轨迹', () => {
  it('默认场景生成 10 步无碰撞序列，全部样本满足限位并通过独立回放检查', () => {
    const result = plan(initialState)
    expect(result.ok, result.ok ? '' : JSON.stringify(result.error)).toBe(true)
    if (!result.ok) return
    assertSafe(initialState, defaultTarget(), result)
    expect(result.sequence.steps.map((step) => step.spec.id)).toEqual([
      'step-01', 'step-02', 'step-03', 'step-04', 'step-05',
      'step-06', 'step-07', 'step-08', 'step-09', 'step-10',
    ])
    expect(result.sequence.samples.length).toBeGreaterThan(450)
    expect(result.sequence.duration).toBeGreaterThan(8)
    expect(result.sequence.duration).toBeLessThan(14)
    expect(result.sequence.samples.every((sample) => isWithinLimits(AXIS_6R, sample.joints))).toBe(true)
    expect(result.sequence.diagnostics.warnings).toEqual([])
    expect(result.sequence.diagnostics.moveLMaxPositionError).toBeLessThanOrEqual(5e-4)
    expect(result.sequence.diagnostics.moveLMaxOrientationError).toBeLessThanOrEqual(2e-3)
    expect(result.sequence.workpieceId).toBe('P-01')
    expect(result.sequence.pickToolQuaternion).toBeDefined()
    expect(result.sequence.pickObjectQuaternion).toBeDefined()
    expect(result.sequence.diagnostics.validated).toBe(true)
    expect(result.sequence.diagnostics.validationSamples).toBe(result.sequence.samples.length)
    expect(result.sequence.diagnostics.validationSubsteps).toBe(result.sequence.samples.length - 1)
  })

  it('从机械臂当前关节角出发，而不是硬编码回到安全位起步', () => {
    const validStart = [30, -25, 70, 0, -135, 0].map(degToRad)
    const result = plan(initialState, defaultTarget(), validStart)
    assertSafe(initialState, defaultTarget(), result)
    if (!result.ok) return
    expect(result.sequence.steps[0].startJoint).toEqual(validStart)
    expect(result.sequence.samples[0].joints[0]).toBeCloseTo(validStart[0], 3)
    expect(result.sequence.samples[0].joints[1]).toBeCloseTo(validStart[1], 3)
    // 结束时仍回到安全位，便于下一次规划。
    expect(result.sequence.samples.at(-1)?.joints[2]).toBeCloseTo(home[2], 6)
  })

  it('移动目标后重新求解：放置段终点跟随新目标，时长和样本随之改变', () => {
    const shifted = defaultTarget()
    shifted.position[0] -= 0.06
    const baseline = plan(initialState)
    const moved = plan(initialState, shifted)
    assertSafe(initialState, shifted, moved)
    if (!baseline.ok || !moved.ok) return
    expect(moved.sequence.duration).not.toBeCloseTo(baseline.sequence.duration, 3)
    expect(moved.sequence.samples.length).not.toBe(baseline.sequence.samples.length)
    const targetBase: Vec3 = [
      shifted.position[0] - WORKCELL.robotBase[0],
      shifted.position[1] - WORKCELL.robotBase[1],
      shifted.position[2] - WORKCELL.robotBase[2],
    ]
    const placeEnd = forwardKinematics(AXIS_6R, moved.sequence.steps[6].endJoint).tcp.position
    for (let axis = 0; axis < 3; axis += 1) expect(placeEnd[axis]).toBeCloseTo(targetBase[axis], 3)
  })

  it('移动工件初始位置后，取件段终点跟随新工件中心', () => {
    const state = structuredClone(initialState)
    state.workpieces[0].position = [-0.5, 0.806, -0.5]
    const moved = plan(state)
    assertSafe(state, defaultTarget(), moved)
    if (!moved.ok) return
    const baseline = plan(initialState)
    if (!baseline.ok) return
    expect(moved.sequence.duration).not.toBeCloseTo(baseline.sequence.duration, 2)
    const pickEnd = forwardKinematics(AXIS_6R, moved.sequence.steps[1].endJoint).tcp.position
    expect(pickEnd[0]).toBeCloseTo(-0.5 - WORKCELL.robotBase[0], 3)
    expect(pickEnd[1]).toBeCloseTo(0.806 - WORKCELL.robotBase[1], 3)
    expect(pickEnd[2]).toBeCloseTo(-0.5 - WORKCELL.robotBase[2], 3)
  })

  it('新增高障碍阻断原路线时，确定性 RRT-Connect 找到另一条无碰撞转运路径', () => {
    const state = structuredClone(initialState)
    state.obstacles.push(createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0]))
    const first = plan(state)
    assertSafe(state, defaultTarget(), first)
    if (!first.ok) return
    const baseline = plan(initialState)
    if (!baseline.ok) return
    expect(first.sequence.steps.some((step) => (step.waypoints?.length ?? 0) > 2)).toBe(true)
    expect(first.sequence.duration).not.toBeCloseTo(baseline.sequence.duration, 2)
    const second = plan(state)
    expect(second.ok).toBe(true)
    if (!second.ok) return
    expect(second.sequence.samples.map((sample) => sample.joints)).toEqual(
      first.sequence.samples.map((sample) => sample.joints),
    )
  })

  it('无法稳定放置、无工件、工件倾倒或起始角越界时返回明确诊断且不产生旧轨迹', () => {
    const unsupported = defaultTarget()
    unsupported.position = [unsupported.position[0], unsupported.position[1] + 0.35, unsupported.position[2]]
    const first = plan(initialState, unsupported)
    expect(first.ok).toBe(false)
    if (!first.ok) expect(first.error.code).toBe('target-unsupported')

    const empty = structuredClone(initialState)
    empty.workpieces = []
    empty.activeWorkpieceId = null
    const second = plan(empty)
    expect(second.ok).toBe(false)
    if (!second.ok) expect(second.error.code).toBe('no-workpiece')

    const toppled = structuredClone(initialState)
    toppled.workpieces[0].quaternion = [Math.SQRT1_2, 0, 0, Math.SQRT1_2]
    const third = plan(toppled)
    expect(third.ok).toBe(false)
    if (!third.ok) expect(third.error.code).toBe('workpiece-not-upright')

    const outOfLimits = [99, ...home.slice(1)]
    const fourth = plan(initialState, defaultTarget(), outOfLimits)
    expect(fourth.ok).toBe(false)
    if (!fourth.ok) expect(fourth.error.code).toBe('joint-limit')
  })

  it('所有工件都按各自夹持宽度求开度，薄片块也能安全放到带面', () => {
    const slab = assetDefinition('slab')
    const state = structuredClone(initialState)
    state.workpieces.push(createAssetInstance('slab', 2, [-0.44, WORKCELL.tableTopY + slab.dims[1] / 2, -0.49]))
    state.activeWorkpieceId = 'P-02'
    const target = defaultTarget()
    target.position = [target.position[0], WORKCELL.conveyor.beltTopY + slab.dims[1] / 2, target.position[2]]
    const result = plan(state, target)
    assertSafe(state, target, result)
    if (!result.ok) return
    const closeStep = result.sequence.steps[2]
    const targetAperture = closeStep.spec.targetAperture ?? -1
    expect(targetAperture).toBeGreaterThan(0)
    expect(targetAperture).toBeLessThan(1)
    // 不同宽度工件需要不同目标开度，而不是固定 0。
    expect(targetAperture).toBeCloseTo(
      (slab.gripWidth / 2 - AXIS_6R.gripper.closedHalfSpan + AXIS_6R.gripper.padInnerOffset) / AXIS_6R.gripper.openTravel,
      6,
    )
  })

  it('目标允许放在工作台面：台面落点生成有效序列且终点命中目标', () => {
    const tableCases: Array<{ position: Vec3; yawDeg: number }> = [
      { position: [-0.3, 0.806, 0.45], yawDeg: -19.8 },
      { position: [-0.35, 0.806, 0.6], yawDeg: 0 },
    ]
    for (const item of tableCases) {
      const target = { position: [...item.position] as Vec3, quaternion: yawQuaternion(degToRad(item.yawDeg)) }
      const result = plan(initialState, target)
      assertSafe(initialState, target, result)
      if (!result.ok) continue
      const placeEnd = forwardKinematics(AXIS_6R, result.sequence.steps[6].endJoint).tcp.position
      const expected: Vec3 = [
        item.position[0] - WORKCELL.robotBase[0],
        item.position[1] - WORKCELL.robotBase[1],
        item.position[2] - WORKCELL.robotBase[2],
      ]
      for (let axis = 0; axis < 3; axis += 1) expect(placeEnd[axis]).toBeCloseTo(expected[axis], 3)
    }
  })

  it('工作台 Z 向加宽到 4.0 m 后默认带面目标仍可规划', () => {
    const wideCell = getCellForWidth(WORKCELL, 4)
    expect(wideCell.workbench.topSize[0]).toBe(WORKCELL.workbench.topSize[0])
    expect(wideCell.workbench.topSize[2]).toBeCloseTo(4, 12)
    const wideState = createInitialWorkcellState(wideCell)
    const target = defaultTarget()
    const result = plan(wideState, target, home, AXIS_6R, wideCell)
    assertSafe(wideState, target, result, AXIS_6R, wideCell)
    if (!result.ok) return
    const placeEnd = forwardKinematics(AXIS_6R, result.sequence.steps[6].endJoint).tcp.position
    expect(placeEnd[0]).toBeCloseTo(target.position[0] - wideCell.robotBase[0], 3)
    expect(placeEnd[2]).toBeCloseTo(target.position[2] - wideCell.robotBase[2], 3)
  })

  it('料箱沿台面移动后，取件跟随新料箱位置且带面目标仍可规划', () => {
    const movedCell = getCellForWidth(WORKCELL, 2.4, { binOffset: [-0.2, 0.2] })
    const movedState = createInitialWorkcellState(movedCell)
    const rest = getWorkpieceRestPose(movedCell)
    expect(rest.bin[0]).toBeCloseTo(WORKCELL.bin.position[0] - 0.2, 12)
    expect(rest.bin[2]).toBeCloseTo(WORKCELL.bin.position[2] + 0.2, 12)
    const target = {
      position: [0.2, 0.886, 0.36] as Vec3,
      quaternion: yawQuaternion(degToRad(-19.8)),
    }
    const result = plan(movedState, target, home, AXIS_6R, movedCell)
    assertSafe(movedState, target, result, AXIS_6R, movedCell)
    if (!result.ok) return
    const pickEnd = forwardKinematics(AXIS_6R, result.sequence.steps[1].endJoint).tcp.position
    expect(pickEnd[0]).toBeCloseTo(rest.bin[0] - movedCell.robotBase[0], 3)
    expect(pickEnd[2]).toBeCloseTo(rest.bin[2] - movedCell.robotBase[2], 3)
  })

  it('传送带沿台面移动：6R 在臂展边界外返回 place-unreachable，6RW/7R 可达', () => {
    const movedCell = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [-0.08, 0.2] })
    const movedState = createInitialWorkcellState(movedCell)
    const movedTarget = {
      position: [0.2, 0.886, 0.56] as Vec3,
      quaternion: yawQuaternion(degToRad(-31.6)),
    }
    // 6R 工具朝下时水平可达约 0.88 m；该目标 r≈0.916 m 超出臂展，属物理边界而非种子/校验问题。
    const narrow = plan(movedState, movedTarget, home, AXIS_6R, movedCell)
    expect(narrow.ok).toBe(false)
    if (!narrow.ok) expect(narrow.error.code).toBe('place-unreachable')

    for (const robot of [AXIS_6RW, AXIS_7R]) {
      const result = plan(movedState, movedTarget, robot.homeJointsDeg.map(degToRad), robot, movedCell)
      assertSafe(movedState, movedTarget, result, robot, movedCell)
      if (!result.ok) continue
      const placeEnd = forwardKinematics(robot, result.sequence.steps[6].endJoint).tcp.position
      expect(placeEnd[0]).toBeCloseTo(movedTarget.position[0] - movedCell.robotBase[0], 3)
      expect(placeEnd[2]).toBeCloseTo(movedTarget.position[2] - movedCell.robotBase[2], 3)
    }

    // 若目标随传送带 X 偏移一起移动（x=0.12 → r≈0.849 m），6R 也能放到移动后的带面。
    const reachableTarget = {
      position: [0.12, 0.886, 0.56] as Vec3,
      quaternion: yawQuaternion(Math.atan2(-0.48, 0.7)),
    }
    const reachable = plan(movedState, reachableTarget, home, AXIS_6R, movedCell)
    assertSafe(movedState, reachableTarget, reachable, AXIS_6R, movedCell)
  })
})
