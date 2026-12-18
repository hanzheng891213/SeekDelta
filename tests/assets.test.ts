import { describe, expect, it } from 'vitest'
import {
  ASSET_CATALOG,
  MAX_WORKBENCH_WIDTH,
  MIN_WORKBENCH_WIDTH,
  OBSTACLE_CATALOG,
  WORKPIECE_CATALOG,
  allAssets,
  assetDefinition,
  createInitialWorkcellState,
  getCellForWidth,
  getWorkbenchLeftEdge,
  getWorkbenchRightEdge,
  worldToTargetBase,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, radToDeg } from '../src/domain/math'
import { AXIS_6R, gripperApertureForWidth, gripperOpening } from '../src/domain/robot'

describe('资产库体积、夹持范围与工作台宽度', () => {
  it('工件库共 6 种、障碍物库共 4 种，种类与体积形状可区分', () => {
    expect(ASSET_CATALOG).toHaveLength(10)
    expect(WORKPIECE_CATALOG).toHaveLength(6)
    expect(OBSTACLE_CATALOG).toHaveLength(4)
    expect(new Set(ASSET_CATALOG.map((item) => item.kind)).size).toBe(10)
    expect(new Set(WORKPIECE_CATALOG.map((item) => item.shape)).size).toBeGreaterThanOrEqual(3)
    const workpieceVolumes = WORKPIECE_CATALOG.map((item) => {
      const [w, h, d] = item.dims
      return (item.shape === 'cylinder' ? Math.PI * (w / 2) ** 2 * h * (d / w) : w * h * d).toFixed(6)
    })
    expect(new Set(workpieceVolumes).size, workpieceVolumes.join(',')).toBe(6)
    expect(new Set(OBSTACLE_CATALOG.map((item) => item.dims[1])).size).toBe(4)
    expect(new Set(OBSTACLE_CATALOG.map((item) => item.dims.join('x'))).size).toBe(4)
  })

  it('每个工件的夹持宽度均在夹爪活动范围内，接触开度回代到目标宽度', () => {
    const max = AXIS_6R.gripper.maxGraspWidth
    expect(gripperOpening(AXIS_6R, 1)).toBeCloseTo(max, 12)
    for (const item of WORKPIECE_CATALOG) {
      expect(item.gripWidth, item.kind).toBeLessThanOrEqual(max + 1e-12)
      expect(item.gripWidth, item.kind).toBeGreaterThanOrEqual(AXIS_6R.gripper.minGraspWidth)
      expect(item.dims[2], item.kind).toBeLessThanOrEqual(max + 1e-12)
      const aperture = gripperApertureForWidth(AXIS_6R, item.gripWidth)
      expect(aperture, item.kind).not.toBeNull()
      expect(gripperOpening(AXIS_6R, aperture!), item.kind).toBeCloseTo(item.gripWidth, 10)
    }
    expect(gripperApertureForWidth(AXIS_6R, max + 0.01)).toBeNull()
    expect(gripperOpening(AXIS_6R, 0.5)).toBeLessThan(gripperOpening(AXIS_6R, 1))
  })

  it('初始工作台仍为 P-01 标准立方体与 O-01 基准墩，高度落在真实承托面上', () => {
    const state = createInitialWorkcellState(WORKCELL)
    expect(allAssets(state).map((asset) => asset.id)).toEqual(['P-01', 'O-01'])
    expect(state.activeWorkpieceId).toBe('P-01')
    expect(state.workbenchWidth).toBe(WORKCELL.workbench.topSize[0])
    const cube = state.workpieces[0]
    expect(cube.position[1] - assetDefinition(cube.kind).dims[1] / 2).toBeCloseTo(
      WORKCELL.tableTopY + WORKCELL.bin.floor,
      12,
    )
    const obstacle = state.obstacles[0]
    expect(obstacle.position[1] - assetDefinition(obstacle.kind).dims[1] / 2).toBeCloseTo(WORKCELL.tableTopY, 12)
    expect(assetDefinition(cube.kind).dims[0]).toBe(WORKCELL.workpiece.size)
    expect(getWorkpieceRestPose(WORKCELL).placed[0]).toBe(WORKCELL.target.position[0])
  })

  it('工作台加宽只向右延伸台面与作业区域，不移动机器人基座或原台面左边界', () => {
    const original = structuredClone(WORKCELL)
    const wide = getCellForWidth(WORKCELL, 4.2)
    expect(getWorkbenchLeftEdge(wide)).toBeCloseTo(getWorkbenchLeftEdge(WORKCELL), 12)
    expect(getWorkbenchRightEdge(wide) - getWorkbenchRightEdge(WORKCELL)).toBeCloseTo(1.4, 12)
    expect(wide.workbench.centerX).toBeCloseTo(WORKCELL.workbench.centerX + 0.7, 12)
    expect(wide.workbench.topSize[0]).toBeCloseTo(4.2, 12)
    expect(wide.workbench.topSize[2]).toBe(WORKCELL.workbench.topSize[2])
    expect(wide.robotBase).toEqual(WORKCELL.robotBase)
    expect(wide.conveyor).toEqual(WORKCELL.conveyor)
    expect(wide.workArea.minX).toBe(WORKCELL.workArea.minX)
    expect(wide.workArea.maxX).toBeGreaterThan(getWorkbenchRightEdge(wide))
    expect(wide.workArea.maxX).toBeGreaterThan(WORKCELL.workArea.maxX)
    expect(WORKCELL).toEqual(original)
    expect(getCellForWidth(WORKCELL, 99).workbench.topSize[0]).toBe(MAX_WORKBENCH_WIDTH)
    expect(getCellForWidth(WORKCELL, 0.1).workbench.topSize[0]).toBe(MIN_WORKBENCH_WIDTH)
  })

  it('世界目标与基座系输入互逆，YAW 四元数保持可逆角度', () => {
    const yaw = degToRad(-19.8)
    const quaternion = yawQuaternion(yaw)
    const world = [0.2, 0.886, 0.36] as [number, number, number]
    const base = worldToTargetBase(world, radToDeg(yaw), WORKCELL)
    for (let axis = 0; axis < 3; axis += 1) {
      expect(base.position[axis]).toBeCloseTo(world[axis] - WORKCELL.robotBase[axis], 12)
    }
    expect(Math.abs(quaternion[3] - Math.cos(yaw / 2))).toBeLessThan(1e-12)
  })
})
