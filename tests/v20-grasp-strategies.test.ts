import { describe, expect, it } from 'vitest'
import { Vector3 } from 'three'
import {
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import { AXIS_6R } from '../src/domain/robot'
import { searchBoxGraspCandidates } from '../src/simulation/graspStrategies'
import { quatFromTuple } from '../src/simulation/math'
import { planWorkcellMotionPlan, type PlanRequest } from '../src/simulation/planner'

const state = createInitialWorkcellState(WORKCELL)
const cell = getCellForState(WORKCELL, state)
const rest = getWorkpieceRestPose(cell).placed
const target = {
  position: [...rest] as [number, number, number],
  quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as [number, number, number, number],
}

function sideQuaternion(): [number, number, number, number] {
  return [Math.SQRT1_2, 0, 0, Math.SQRT1_2]
}

describe('V2.0-2B 有限抓取候选（稳定长方体）', () => {
  it('侧放立方体枚举出上方 / 侧向候选；工具 +X 指向接近反方向，+Z 对准夹持对面轴', () => {
    const active = createAssetInstance('cube', 1, [0.45, cell.tableTopY + 0.026, 0], sideQuaternion())
    const search = searchBoxGraspCandidates({ robot: AXIS_6R, active })
    expect(search.version).toBe('seekdelta.grasp-search/1')
    expect(search.strategy).toBe('finite-box')
    expect(search.candidates.length).toBeGreaterThan(0)
    expect(search.candidates.length).toBeLessThanOrEqual(18)
    expect(new Set(search.candidates.map((item) => item.id)).size).toBe(search.candidates.length)
    expect(search.candidates.some((item) => item.strategy === 'top-approach')).toBe(true)
    expect(search.candidates.some((item) => item.strategy === 'side-approach')).toBe(true)
    // 顺序：上方接近先于侧向接近
    const firstSide = search.candidates.findIndex((item) => item.strategy === 'side-approach')
    expect(search.candidates.slice(0, firstSide).every((item) => item.strategy === 'top-approach')).toBe(true)

    const localX = (q: [number, number, number, number]) =>
      new Vector3(1, 0, 0).applyQuaternion(quatFromTuple(q)).toArray()
    const localZ = (q: [number, number, number, number]) =>
      new Vector3(0, 0, 1).applyQuaternion(quatFromTuple(q)).toArray()
    for (const candidate of search.candidates) {
      const forward = localX(candidate.toolQuaternion)
      expect(forward[0]).toBeCloseTo(-candidate.approachDir[0], 6)
      expect(forward[1]).toBeCloseTo(-candidate.approachDir[1], 6)
      expect(forward[2]).toBeCloseTo(-candidate.approachDir[2], 6)
      expect(candidate.aperture).toBeGreaterThanOrEqual(0)
      expect(candidate.aperture).toBeLessThanOrEqual(1)
      // approachDir 是单位向量，且上方候选是 +Y、侧向候选近水平。
      expect(Math.hypot(...candidate.approachDir)).toBeCloseTo(1, 6)
      if (candidate.strategy === 'top-approach') expect(candidate.approachDir[1]).toBeCloseTo(1, 6)
      else expect(Math.abs(candidate.approachDir[1])).toBeLessThan(0.3)
      // 夹持方向与接近方向正交；+Z 与某个物体局部轴同向或反向。
      const zAxis = localZ(candidate.toolQuaternion)
      expect(Math.abs(zAxis[0] * forward[0] + zAxis[1] * forward[1] + zAxis[2] * forward[2])).toBeLessThan(1e-6)
    }
  })

  it('非长方体（棱柱）无适配策略：返回 unsupported 并提示人工示教；不会伪造候选', () => {
    const prism = createAssetInstance('prism', 1, [0.45, cell.tableTopY + 0.03, 0], sideQuaternion())
    const search = searchBoxGraspCandidates({ robot: AXIS_6R, active: prism })
    expect(search.strategy).toBe('unsupported')
    expect(search.candidates).toEqual([])
    expect(search.notes.join(' ')).toContain('人工示教')
  })

  it('开度不足时没有可用候选并记录拒绝原因，不通过放宽阈值来实现', () => {
    const active = createAssetInstance('bar', 1, [0.45, cell.tableTopY + 0.026, 0], sideQuaternion())
    const narrowRobot = { ...AXIS_6R, gripper: { ...AXIS_6R.gripper, maxGraspWidth: 0.03 } }
    const search = searchBoxGraspCandidates({ robot: narrowRobot, active })
    expect(search.candidates.length).toBe(0)
    expect(search.rejections.length).toBeGreaterThan(0)
    expect(search.rejections.every((item) => item.reason.includes('超出'))).toBe(true)
    expect(search.notes.join(' ')).toContain('人工示教')
  })
})

describe('V2.0-2B 侧放长方体的有限候选进入 planner 真实检查', () => {
  it('标准竖直策略拒绝侧放立方体后，有限候选通过抓取阶段检查；放置失败独立报告', () => {
    const sideState = createInitialWorkcellState(WORKCELL)
    const cube = sideState.workpieces[0]
    cube.position = [...rest] as [number, number, number]
    cube.quaternion = sideQuaternion()
    const request: PlanRequest = {
      robot: AXIS_6R,
      cell,
      workpieces: sideState.workpieces,
      obstacles: sideState.obstacles,
      activeWorkpieceId: cube.id,
      target,
      startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      assetStates: { [cube.id]: { motion: 'resting', outOfBounds: null } },
    }
    const result = planWorkcellMotionPlan(request)
    expect(result.ok).toBe(false)
    if (result.ok) return
    // 不再是“姿态不支持 / 直接拒绝”。抓取阶段通过、放置阶段独立失败。
    expect(result.error.code).not.toBe('workpiece-not-upright')
    expect(result.error.code).toBe('place-unreachable')
    const notes = result.error.diagnostics?.notes.join(' ') ?? ''
    expect(notes).toContain('有限抓取候选')
    expect(notes).toContain('抓取阶段通过')
    expect(notes).toContain('放置失败与抓取候选独立')
  }, 120000)

  it('倾倒的非长方体仍明确拒绝并提示人工示教；正放标准路径不变（由既有 planner 测试覆盖）', () => {
    const toppled = createInitialWorkcellState(WORKCELL)
    toppled.workpieces[0].kind = 'prism'
    toppled.workpieces[0].quaternion = sideQuaternion()
    const result = planWorkcellMotionPlan({
      robot: AXIS_6R,
      cell,
      workpieces: toppled.workpieces,
      obstacles: toppled.obstacles,
      activeWorkpieceId: toppled.workpieces[0].id,
      target,
      startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
      assetStates: { [toppled.workpieces[0].id]: { motion: 'resting', outOfBounds: null } },
    })
    expect(result.ok).toBe(false)
    if (!result.ok) {
      expect(result.error.code).toBe('workpiece-not-upright')
      expect(result.error.detail).toContain('人工示教')
      expect(result.error.diagnostics?.notes.join(' ')).toContain('其他形状无适配策略时提示人工示教')
    }
  })
})
