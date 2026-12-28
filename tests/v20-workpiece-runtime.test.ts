import { describe, expect, it } from 'vitest'
import {
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import { AXIS_6R } from '../src/domain/robot'
import {
  FALL_MOTION_CONFIG,
  createWorkpieceRuntimeState,
  postureOfQuaternion,
} from '../src/domain/workpieceRuntime'
import { planWorkcellMotionPlan, type PlanRequest } from '../src/simulation/planner'
import {
  assessRestingGrasp,
  classifyMotion,
  detectWorkpieceSupport,
  isOutsideWorld,
  runtimeGraspGuard,
} from '../src/simulation/workpieceRuntime'

const state = createInitialWorkcellState(WORKCELL)
const cell = getCellForState(WORKCELL, state)
const rest = getWorkpieceRestPose(cell).placed
const target = {
  position: [...rest] as [number, number, number],
  quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as [number, number, number, number],
}
const baseRequest: PlanRequest = {
  robot: AXIS_6R,
  cell,
  workpieces: state.workpieces,
  obstacles: state.obstacles,
  activeWorkpieceId: state.activeWorkpieceId!,
  target,
  startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
  homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
}

function cubeAt(position: [number, number, number]) {
  return createAssetInstance('cube', 9, position)
}

function runtime(overrides: Partial<ReturnType<typeof createWorkpieceRuntimeState>> = {}) {
  return { ...createWorkpieceRuntimeState(), stableSeconds: FALL_MOTION_CONFIG.restHoldSeconds, ...overrides }
}

describe('V2.0-2A 支撑 / 运动 / 姿态 纯判定', () => {
  it('支撑：台面、其他工件顶面、地面、无支撑，均带对象 ID 与接触面', () => {
    const half = 0.026
    const tableCube = cubeAt([0.5, cell.tableTopY + half, 0])
    const onTable = detectWorkpieceSupport(tableCube, cell, [tableCube])
    expect(onTable.kind).toBe('table')
    expect(onTable.objectId).toBe('table')
    expect(onTable.topY).toBeCloseTo(cell.tableTopY, 6)
    expect(onTable.contactAreaM2).toBeGreaterThan(0.001)
    expect(onTable.normal).toEqual([0, 1, 0])

    const lower = cubeAt([0.5, cell.tableTopY + half, 0])
    const upper = createAssetInstance('cube', 10, [0.5, cell.tableTopY + 0.052 + half, 0])
    const onCube = detectWorkpieceSupport(upper, cell, [lower, upper])
    expect(onCube.kind).toBe('workpiece')
    expect(onCube.objectId).toBe(lower.id)
    expect(onCube.topY).toBeCloseTo(cell.tableTopY + 0.052, 6)

    const groundCube = cubeAt([0.5, half, 0])
    const onGround = detectWorkpieceSupport(groundCube, cell, [groundCube])
    expect(onGround.kind).toBe('ground')
    expect(onGround.objectId).toBe('ground')
    expect(onGround.topY).toBe(0)

    const airborne = cubeAt([0.5, 0.5, 0])
    expect(detectWorkpieceSupport(airborne, cell, [airborne]).kind).toBe('none')
    expect(detectWorkpieceSupport(airborne, cell, [airborne]).objectId).toBeNull()
  })

  it('运动分类：静止 / 下落 / 滑动 / 翻滚 由速度阈值与单位决定；阈值是显式配置', () => {
    expect(classifyMotion([0, 0, 0], [0, 0, 0])).toBe('resting')
    expect(classifyMotion([0, -0.5, 0], [0, 0, 0])).toBe('falling')
    expect(classifyMotion([0.2, 0, 0], [0, 0, 0])).toBe('sliding')
    expect(classifyMotion([0, 0, 0], [0, 2, 0])).toBe('rolling')
    expect(classifyMotion([0.01, 0.01, 0], [0, 0.05, 0])).toBe('resting')
    expect(FALL_MOTION_CONFIG.restLinearSpeedMps).toBe(0.065)
    expect(FALL_MOTION_CONFIG.restAngularSpeedRadps).toBe(0.16)
    expect(FALL_MOTION_CONFIG.restHoldSeconds).toBeGreaterThan(0)
    expect(FALL_MOTION_CONFIG.version).toBe('seekdelta.fall-runtime/1')
  })

  it('姿态显示由实际四元数导出：正放 / 倾斜 / 侧放 / 倒置', () => {
    expect(postureOfQuaternion([0, 0, 0, 1])).toBe('upright')
    expect(postureOfQuaternion(yawQuaternion(Math.PI / 3))).toBe('upright')
    const side = [Math.SQRT1_2, 0, 0, Math.SQRT1_2] as [number, number, number, number]
    expect(postureOfQuaternion(side)).toBe('side')
    const tilted = [Math.sin(Math.PI / 8), 0, 0, Math.cos(Math.PI / 8)] as [number, number, number, number]
    expect(postureOfQuaternion(tilted)).toBe('tilted')
    const upsideDown = [1, 0, 0, 0] as [number, number, number, number]
    expect(postureOfQuaternion(upsideDown)).toBe('upside-down')
  })

  it('有限世界边界：|x|/|z| 超过 7.6 m 或 y 低于 -1.2 m 判越界并给原因', () => {
    expect(isOutsideWorld([0, 0.5, 0]).outside).toBe(false)
    expect(isOutsideWorld([7.7, 0.5, 0]).outside).toBe(true)
    expect(isOutsideWorld([0, 0.5, -7.7]).outside).toBe(true)
    expect(isOutsideWorld([0, -1.3, 0]).outside).toBe(true)
    expect(isOutsideWorld([0, 0.5, 0]).reason).toBe('')
    expect(isOutsideWorld([0, 7, 0]).outside).toBe(false)
  })

  it('抓取前置评估：等待稳定、姿态策略不支持、开度不足，其余保持未评估（不冒充可抓取）', () => {
    const asset = cubeAt([0.5, cell.tableTopY + 0.026, 0])
    const moving = assessRestingGrasp(asset, runtime({ motion: 'falling', stableSeconds: 0 }), AXIS_6R)
    expect(moving.status).toBe('waiting-stable')
    expect(moving.reason).toContain('等待稳定')

    const barelyStill = assessRestingGrasp(asset, runtime({ motion: 'resting', stableSeconds: 0.1 }), AXIS_6R)
    expect(barelyStill.status).toBe('waiting-stable')

    const side = assessRestingGrasp(
      { ...asset, quaternion: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] },
      runtime({ posture: 'side' }),
      AXIS_6R,
    )
    expect(side.status).toBe('strategy-unsupported')

    const narrowRobot = { ...AXIS_6R, gripper: { ...AXIS_6R.gripper, maxGraspWidth: 0.03 } }
    const tooWide = assessRestingGrasp(asset, runtime({ posture: 'upright' }), narrowRobot)
    expect(tooWide.status).toBe('insufficient-opening')

    const fine = assessRestingGrasp(asset, runtime({ posture: 'upright' }), AXIS_6R)
    expect(fine.status).toBe('not-evaluated')
    expect(fine.reason).toContain('仍需任务求解')

    // 地面高度不在当前标准竖直抓取策略内：明确说明策略限制，不冒充运动学不可达。
    const groundRuntime = runtime({ posture: 'upright' })
    groundRuntime.support = { ...groundRuntime.support, kind: 'ground', objectId: 'ground', topY: 0 }
    const ground = assessRestingGrasp(asset, groundRuntime, AXIS_6R)
    expect(ground.status).toBe('strategy-unsupported')
    expect(ground.reason).toContain('未覆盖地面高度')
    expect(ground.reason).toContain('不据此宣称运动学不可达')

    const out = assessRestingGrasp(
      asset,
      runtime({ outOfBounds: { reason: '水平越出世界边界', time: 1, position: [8, 0, 0] } }),
      AXIS_6R,
    )
    expect(out.status).toBe('not-evaluated')
    expect(out.reason).toContain('越界')

    expect(runtimeGraspGuard(runtime({ motion: 'rolling' }))).toContain('等待稳定')
    expect(
      runtimeGraspGuard(
        runtime({
          motion: 'out-of-bounds',
          outOfBounds: { reason: '水平越出世界边界', time: 1, position: [8, 0, 0] },
        }),
      ),
    ).toContain('越界')
    expect(runtimeGraspGuard(runtime())).toBeNull()
  })
})

describe('V2.0-2A 静态抓取前置门禁（planner 共用）', () => {
  it('运动中 / 越界的活动工件被明确拒绝，不启动静态抓取；原因为 awaiting-stable 与 out-of-bounds', () => {
    const falling = planWorkcellMotionPlan({
      ...baseRequest,
      assetStates: { [state.activeWorkpieceId!]: { motion: 'falling', outOfBounds: null } },
    })
    expect(falling.ok).toBe(false)
    if (!falling.ok) {
      expect(falling.error.code).toBe('workpiece-not-stable')
      expect(falling.error.diagnostics?.reason).toBe('workpiece-not-stable')
      expect(falling.error.diagnostics?.notes.join(' ')).toContain('不是永久拒绝')
    }
    const outside = planWorkcellMotionPlan({
      ...baseRequest,
      assetStates: {
        [state.activeWorkpieceId!]: {
          motion: 'out-of-bounds',
          outOfBounds: { reason: '水平越出世界边界 ±7.6 m', time: 1, position: [8, 0, 0] },
        },
      },
    })
    expect(outside.ok).toBe(false)
    if (!outside.ok) {
      expect(outside.error.code).toBe('workpiece-out-of-bounds')
      expect(outside.error.diagnostics?.reason).toBe('workpiece-out-of-bounds')
    }
  })

  it('稳态工件的 assetStates 不会误触发前置门禁（仍进入真实规划）', () => {
    const result = planWorkcellMotionPlan({
      ...baseRequest,
      assetStates: {
        [state.activeWorkpieceId!]: { motion: 'resting', outOfBounds: null },
      },
    })
    // 默认请求可能成功也可能因预算失败，但绝不能是“等待稳定/越界”的前置拒绝。
    if (!result.ok) {
      expect(result.error.code).not.toBe('workpiece-not-stable')
      expect(result.error.code).not.toBe('workpiece-out-of-bounds')
    } else {
      expect(result.plan.commands.length).toBeGreaterThan(0)
    }
  }, 120000)

  it('初始工作台状态带有 assetStates 字段（空对象，不伪造历史）', () => {
    expect(state.assetStates).toEqual({})
    expect(createWorkpieceRuntimeState().history).toEqual([])
    expect(createWorkpieceRuntimeState().assessment.status).toBe('not-evaluated')
  })
})
