import { describe, expect, it } from 'vitest'
import {
  assetDefinition,
  azimuthFromBase,
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import { AXIS_6R } from '../src/domain/robot'
import { planWorkcellMotion } from '../src/simulation/planner'

/**
 * V2.0-2B 叠放场景复现（首轮堆叠验证）：
 * - 两件稳定叠放（P-01 在料箱底部、P-02 cube 正放在其上）。
 * - 选上件（P-02）应可抓取并脱离（规划通过整段验证）。
 * - 选下件（P-01）直接上提应被上层阻挡（pick-unreachable，含真实对象对 P-02），
 *   而不是误抓下层或变成无工件。
 *
 * 注：早前把 slab 22mm 放在料箱内 cube 上的尝试并非稳定叠放：slab 底面 78×50 大于
 * cube 顶面 52×52，四角实际落到 bin-floor（见第三十六轮 scripts/probe-g08.ts）。
 * 该用例只保留为早期负结果，不能作为 G08 的稳定叠放证据；G08 的稳定样例见
 * tests/v20-g08.test.ts。
 */
function stackedCubeState() {
  const base = createInitialWorkcellState(WORKCELL)
  const rest = getWorkpieceRestPose(getCellForState(WORKCELL, base)).bin
  const state = createInitialWorkcellState(WORKCELL)
  const yaw = azimuthFromBase(WORKCELL, rest[0], rest[2])
  const q = yawQuaternion(yaw)
  state.workpieces[0].quaternion = q
  const upper = createAssetInstance('cube', 2, [rest[0], rest[1] + 0.052, rest[2]], q)
  state.workpieces.push(upper)
  state.activeWorkpieceId = 'P-02'
  return state
}

function requestFor(activeWorkpieceId: string) {
  const cell = getCellForState(WORKCELL, createInitialWorkcellState(WORKCELL))
  const placed = getWorkpieceRestPose(cell).placed
  return {
    robot: AXIS_6R,
    cell,
    workpieces: stackedCubeState().workpieces,
    obstacles: [],
    activeWorkpieceId,
    target: { position: placed, quaternion: yawQuaternion(degToRad(WORKCELL.target.yawDeg)) },
    startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
    homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
  }
}

describe('V2.0-2B 叠放复现（G02 / G03 首轮）', () => {
  it('G02 上件 P-02：规划通过整段验证（抓取、抬升、搬运、放置），下件保持不动', () => {
    const request = requestFor('P-02')
    const lowerBefore = [...request.workpieces[0].position]
    const result = planWorkcellMotion(request)
    expect(result.ok, `上件规划应通过；实际 ${result.ok ? '' : result.error.code + ' ' + result.error.detail}`).toBe(true)
    if (!result.ok) return
    // 主动件是 P-02，P-01 从未进入 sequence 的 workpieceId。
    expect(result.sequence.workpieceId).toBe('P-02')
    expect(result.sequence.steps.length).toBeGreaterThan(0)
    expect(request.workpieces[0].position).toEqual(lowerBefore)
    expect(request.workpieces[0].id).toBe('P-01')
  }, 120000)

  it('G03 下件 P-01：直接上提被上层 P-02 阻挡（真实对象对），不得误抓或换目标', () => {
    const request = requestFor('P-01')
    const result = planWorkcellMotion(request)
    expect(result.ok).toBe(false)
    if (result.ok) return
    expect(result.error.code).toBe('pick-unreachable')
    expect(result.error.detail).toContain('P-02')
    expect(result.error.code).not.toBe('no-workpiece')
    expect(result.error.detail).toContain('碰撞')
  }, 120000)

  it('历史 slab-on-cube 尝试（按支撑规则非稳定叠放）：仍能规划通过，不作为 G08 证据', () => {
    const base = createInitialWorkcellState(WORKCELL)
    const rest = getWorkpieceRestPose(getCellForState(WORKCELL, base)).bin
    const state = createInitialWorkcellState(WORKCELL)
    const yaw = azimuthFromBase(WORKCELL, rest[0], rest[2])
    const q = yawQuaternion(yaw)
    state.workpieces[0].quaternion = q
    const slab = assetDefinition('slab')
    state.workpieces.push(
      createAssetInstance('slab', 2, [rest[0], rest[1] + 0.026 + slab.dims[1] / 2, rest[2]], q),
    )
    state.activeWorkpieceId = 'P-02'
    const cell = getCellForState(WORKCELL, state)
    const placed = getWorkpieceRestPose(cell).placed
    const result = planWorkcellMotion({
      robot: AXIS_6R,
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: 'P-02',
      target: {
        position: [placed[0], cell.conveyor.beltTopY + slab.dims[1] / 2, placed[2]],
        quaternion: yawQuaternion(degToRad(cell.target.yawDeg)),
      },
      startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
    })
    // 仅记录该早期负例仍能整段规划通过；因四角并未由 cube 承托，不能据此声称稳定叠放下的 G08 结果。
    expect({ ok: result.ok }).toEqual({ ok: true })
  }, 120000)
})
