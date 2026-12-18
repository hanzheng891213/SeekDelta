import { describe, expect, it } from 'vitest'
import {
  assetDefinition,
  createAssetInstance,
  createInitialWorkcellState,
  yawQuaternion,
  type WorkcellState,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import { AXIS_6R, HOME_JOINTS_DEG, isWithinLimits } from '../src/domain/robot'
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
): PlanResult {
  return planWorkcellMotion({
    robot: AXIS_6R,
    cell: WORKCELL,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: state.activeWorkpieceId ?? '',
    target,
    startJoints,
  })
}

function assertSafe(state: WorkcellState, target: { position: Vec3; quaternion: Quat }, result: PlanResult): void {
  expect(result.ok, result.ok ? '' : JSON.stringify(result.error)).toBe(true)
  if (!result.ok) return
  const failures = validateSequenceCollisions({
    robot: AXIS_6R,
    cell: WORKCELL,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: state.activeWorkpieceId ?? '',
    target,
    sequence: result.sequence,
  })
  expect(failures).toEqual([])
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
})
