import { describe, expect, it } from 'vitest'
import {
  ASSET_CATALOG,
  MAX_WORKBENCH_WIDTH,
  MIN_WORKBENCH_WIDTH,
  OBSTACLE_CATALOG,
  WORKPIECE_CATALOG,
  allAssets,
  assetDefinition,
  azimuthFromBase,
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  getCellForWidth,
  getPickAzimuthRad,
  getWorkbenchBackEdge,
  getWorkbenchFrontEdge,
  getWorkbenchLeftEdge,
  getWorkbenchRightEdge,
  worldToTargetBase,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, radToDeg } from '../src/domain/math'
import { AXIS_6R, gripperApertureForWidth, gripperOpening } from '../src/domain/robot'
import { uprightCosine } from '../src/simulation/collision'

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

  it('初始状态字段完整：宽度默认 1.5、偏移为 0、设备解锁、计数清零', () => {
    const state = createInitialWorkcellState(WORKCELL)
    expect(allAssets(state).map((asset) => asset.id)).toEqual(['P-01', 'O-01'])
    expect(state.activeWorkpieceId).toBe('P-01')
    expect(MIN_WORKBENCH_WIDTH).toBe(1.5)
    expect(MAX_WORKBENCH_WIDTH).toBe(4)
    expect(state.workbenchWidth).toBe(1.5)
    expect(state.workbenchWidth).toBe(MIN_WORKBENCH_WIDTH)
    expect(state.conveyorOffset).toEqual([0, 0])
    expect(state.binOffset).toEqual([0, 0])
    expect(state.conveyorLocked).toBe(false)
    expect(state.binLocked).toBe(false)
    expect(state.containerCount).toBe(0)
  })

  it('初始 P-01 标准立方体落在料箱内底且偏航=取件方位角；O-01 基准墩保持原位直立', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const cube = state.workpieces[0]
    expect(cube.kind).toBe('cube')
    expect(cube.position[1] - assetDefinition(cube.kind).dims[1] / 2).toBeCloseTo(
      WORKCELL.tableTopY + WORKCELL.bin.floor,
      12,
    )
    expect(cube.position[0]).toBeCloseTo(WORKCELL.bin.position[0], 12)
    expect(cube.position[2]).toBeCloseTo(WORKCELL.bin.position[2], 12)
    expect(assetDefinition(cube.kind).dims[0]).toBe(WORKCELL.workpiece.size)

    // 取件方位角 atan2(-(binZ - bz), binX - bx)：默认场景约 +40°。
    const expectedYaw = Math.atan2(
      -(WORKCELL.bin.position[2] - WORKCELL.robotBase[2]),
      WORKCELL.bin.position[0] - WORKCELL.robotBase[0],
    )
    expect(radToDeg(expectedYaw)).toBeCloseTo(40.03, 2)
    expect(getPickAzimuthRad(WORKCELL)).toBeCloseTo(expectedYaw, 12)
    expect(azimuthFromBase(WORKCELL, WORKCELL.bin.position[0], WORKCELL.bin.position[2])).toBeCloseTo(expectedYaw, 12)
    const yaw = 2 * Math.atan2(cube.quaternion[1], cube.quaternion[3])
    expect(yaw).toBeCloseTo(expectedYaw, 12)
    const expectedQuat = yawQuaternion(expectedYaw)
    for (let index = 0; index < 4; index += 1) {
      expect(cube.quaternion[index]).toBeCloseTo(expectedQuat[index], 12)
    }
    expect(uprightCosine(cube.quaternion)).toBeCloseTo(1, 12)

    const obstacle = state.obstacles[0]
    expect(obstacle.kind).toBe('bollard')
    expect(obstacle.quaternion).toEqual([0, 0, 0, 1])
    expect(obstacle.position[1] - assetDefinition(obstacle.kind).dims[1] / 2).toBeCloseTo(WORKCELL.tableTopY, 12)
  })

  it('createAssetInstance 应用传入的初始四元数并保持位置/四元数独立拷贝', () => {
    const quat = yawQuaternion(degToRad(37.5))
    const position: [number, number, number] = [0.12, 0.9, -0.24]
    const instance = createAssetInstance('bar', 3, position, quat)
    expect(instance.id).toBe('P-03')
    expect(instance.category).toBe('workpiece')
    expect(instance.position).toEqual([0.12, 0.9, -0.24])
    expect(instance.quaternion).toEqual(quat)
    expect(instance.position).not.toBe(position)
    expect(instance.quaternion).not.toBe(quat)
    expect(radToDeg(2 * Math.atan2(instance.quaternion[1], instance.quaternion[3]))).toBeCloseTo(37.5, 10)
    // 修改源数组不会影响实例。
    position[0] = 9
    quat[3] = 0
    expect(instance.position[0]).toBe(0.12)
    expect(instance.quaternion[3]).not.toBe(0)

    const defaulted = createAssetInstance('cube', 1, [0, 0, 0])
    expect(defaulted.quaternion).toEqual([0, 0, 0, 1])
    const obstacle = createAssetInstance('tower', 2, [0, 0, 0], quat)
    expect(obstacle.id).toBe('O-02')
    expect(obstacle.quaternion).toEqual(quat)
  })

  it('工作台变宽为 Z 向对称扩展：X 长度 2.80 m 不变，Z 向 1.5–4.0 m 对称扩展', () => {
    const original = structuredClone(WORKCELL)
    const wide = getCellForWidth(WORKCELL, 3.2)
    // X 向：长度、中心与左右边界完全不变。
    expect(wide.workbench.topSize[0]).toBe(2.8)
    expect(wide.workbench.topSize[0]).toBe(WORKCELL.workbench.topSize[0])
    expect(wide.workbench.centerX).toBeCloseTo(WORKCELL.workbench.centerX, 12)
    expect(getWorkbenchLeftEdge(wide)).toBeCloseTo(getWorkbenchLeftEdge(WORKCELL), 12)
    expect(getWorkbenchRightEdge(wide)).toBeCloseTo(getWorkbenchRightEdge(WORKCELL), 12)
    // Z 向：以 Z=0 为中心向正负两侧等量扩展。
    expect(wide.workbench.topSize[2]).toBeCloseTo(3.2, 12)
    expect(getWorkbenchBackEdge(wide)).toBeCloseTo(-1.6, 12)
    expect(getWorkbenchFrontEdge(wide)).toBeCloseTo(1.6, 12)
    expect(getWorkbenchBackEdge(WORKCELL) - getWorkbenchBackEdge(wide)).toBeCloseTo(0.85, 12)
    expect(getWorkbenchFrontEdge(wide) - getWorkbenchFrontEdge(WORKCELL)).toBeCloseTo(0.85, 12)
    // 基座、传送带、料箱、目标与固定障碍物相对位置不变。
    expect(wide.robotBase).toEqual(WORKCELL.robotBase)
    expect(wide.conveyor).toEqual(WORKCELL.conveyor)
    expect(wide.bin).toEqual(WORKCELL.bin)
    expect(wide.obstacle).toEqual(WORKCELL.obstacle)
    expect(wide.target).toEqual(WORKCELL.target)
    expect(wide.workArea.minX).toBe(WORKCELL.workArea.minX)
    expect(wide.workArea.maxX).toBe(WORKCELL.workArea.maxX)
    expect(wide.workArea.minZ).toBeCloseTo(-(3.2 / 2 + 0.27), 12)
    expect(wide.workArea.maxZ).toBeCloseTo(3.2 / 2 + 0.27, 12)
    expect(wide.workArea.minZ).toBeLessThan(WORKCELL.workArea.minZ)
    expect(wide.workArea.maxZ).toBeGreaterThan(WORKCELL.workArea.maxZ)
    // 默认宽度 1.5 时台面与作业区保持默认值；输入不被修改。
    const base = getCellForWidth(WORKCELL, 1.5)
    expect(getWorkbenchBackEdge(base)).toBeCloseTo(getWorkbenchBackEdge(WORKCELL), 12)
    expect(getWorkbenchFrontEdge(base)).toBeCloseTo(getWorkbenchFrontEdge(WORKCELL), 12)
    expect(base.workArea).toEqual(WORKCELL.workArea)
    expect(WORKCELL).toEqual(original)
    // 边界钳制与非法输入。
    expect(getCellForWidth(WORKCELL, 99).workbench.topSize[2]).toBe(MAX_WORKBENCH_WIDTH)
    expect(getCellForWidth(WORKCELL, 0.1).workbench.topSize[2]).toBe(MIN_WORKBENCH_WIDTH)
    const widest = getCellForWidth(WORKCELL, 99)
    expect(getWorkbenchBackEdge(widest)).toBeCloseTo(-2, 12)
    expect(getWorkbenchFrontEdge(widest)).toBeCloseTo(2, 12)
    expect(widest.workArea.minZ).toBeCloseTo(-2.27, 12)
    expect(widest.workArea.maxZ).toBeCloseTo(2.27, 12)
    expect(getCellForWidth(WORKCELL, Number.NaN).workbench.topSize[2]).toBe(MIN_WORKBENCH_WIDTH)
  })

  it('传送带/料箱偏移叠加在派生 cell 上，容器随传送带平移且宽度与基座不变', () => {
    const moved = getCellForWidth(WORKCELL, 2.4, {
      conveyorOffset: [0.08, -0.06],
      binOffset: [-0.04, 0.12],
    })
    expect(moved.conveyor.startX).toBeCloseTo(WORKCELL.conveyor.startX + 0.08, 12)
    expect(moved.conveyor.endX).toBeCloseTo(WORKCELL.conveyor.endX + 0.08, 12)
    expect(moved.conveyor.centerZ).toBeCloseTo(WORKCELL.conveyor.centerZ - 0.06, 12)
    expect(moved.conveyor.width).toBe(WORKCELL.conveyor.width)
    expect(moved.conveyor.beltTopY).toBe(WORKCELL.conveyor.beltTopY)
    expect(moved.conveyor.container).toEqual(WORKCELL.conveyor.container)
    expect(moved.bin.position[0]).toBeCloseTo(WORKCELL.bin.position[0] - 0.04, 12)
    expect(moved.bin.position[2]).toBeCloseTo(WORKCELL.bin.position[2] + 0.12, 12)
    expect(moved.bin.position[1]).toBe(WORKCELL.bin.position[1])
    expect(moved.bin.outer).toEqual(WORKCELL.bin.outer)
    expect(moved.robotBase).toEqual(WORKCELL.robotBase)
    expect(moved.workbench.topSize[0]).toBe(2.8)
    expect(moved.workbench.topSize[2]).toBeCloseTo(2.4, 12)
    // 偏移不改变工作区边界。
    expect(moved.workArea).toEqual(getCellForWidth(WORKCELL, 2.4).workArea)

    // getCellForState 与 getCellForWidth(offsets) 等价。
    const fromState = getCellForState(WORKCELL, {
      workbenchWidth: 2.4,
      conveyorOffset: [0.08, -0.06],
      binOffset: [-0.04, 0.12],
    })
    expect(fromState).toEqual(moved)
    expect(fromState.conveyor).toEqual(moved.conveyor)
    expect(fromState.bin).toEqual(moved.bin)
    expect(fromState.workArea).toEqual(moved.workArea)
    // 默认状态与原 WORKCELL 几何一致（宽度=1.5、零偏移）。
    expect(getCellForState(WORKCELL, { workbenchWidth: 1.5, conveyorOffset: [0, 0], binOffset: [0, 0] })).toEqual(WORKCELL)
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
    expect(getWorkpieceRestPose(WORKCELL).placed[0]).toBe(WORKCELL.target.position[0])
  })

  it('传送带朝向：初始 conveyorYawDeg=0；getCellForWidth/getCellForState 写入 yaw 并吸附到 0/90/180/270', () => {
    const state = createInitialWorkcellState(WORKCELL)
    expect(state.conveyorYawDeg).toBe(0)
    // 旧调用省略 conveyorYawDeg 时按 0 处理；默认派生 cell 的 yawDeg 为 0。
    expect(
      getCellForState(WORKCELL, { workbenchWidth: 1.5, conveyorOffset: [0, 0], binOffset: [0, 0] }).conveyor.yawDeg,
    ).toBe(0)
    expect(getCellForWidth(WORKCELL, 1.5).conveyor.yawDeg).toBe(0)
    for (const yaw of [0, 90, 180, 270]) {
      const derived = getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: yaw })
      expect(derived.conveyor.yawDeg).toBe(yaw)
      // 朝向只改变 frame 的世界换算；startX/endX/centerZ 仍是未旋转基准值。
      expect(derived.conveyor.startX).toBe(WORKCELL.conveyor.startX)
      expect(derived.conveyor.endX).toBe(WORKCELL.conveyor.endX)
      expect(derived.conveyor.centerZ).toBe(WORKCELL.conveyor.centerZ)
      const viaState = getCellForState(WORKCELL, {
        workbenchWidth: 1.5,
        conveyorOffset: [0, 0],
        binOffset: [0, 0],
        conveyorYawDeg: yaw,
      })
      expect(viaState).toEqual(derived)
    }
    // 非 90° 倍数吸附到最近四向；非法输入按 0；缺省沿用 base 的 yaw。
    expect(getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: 46 }).conveyor.yawDeg).toBe(90)
    expect(getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: 314 }).conveyor.yawDeg).toBe(270)
    expect(getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: 135 }).conveyor.yawDeg).toBe(180)
    expect(getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: Number.NaN }).conveyor.yawDeg).toBe(0)
    const base90 = getCellForWidth(WORKCELL, 1.5, { conveyorYawDeg: 90 })
    expect(getCellForWidth(base90, 2.4).conveyor.yawDeg).toBe(90)
    expect(getCellForWidth(base90, 2.4, { conveyorYawDeg: 180 }).conveyor.yawDeg).toBe(180)
    // 朝向 + 偏移 + 宽度可叠加，原 WORKCELL 不被修改。
    const shifted = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [0.1, -0.2], conveyorYawDeg: 270 })
    expect(shifted.conveyor.startX).toBeCloseTo(WORKCELL.conveyor.startX + 0.1, 12)
    expect(shifted.conveyor.endX).toBeCloseTo(WORKCELL.conveyor.endX + 0.1, 12)
    expect(shifted.conveyor.centerZ).toBeCloseTo(WORKCELL.conveyor.centerZ - 0.2, 12)
    expect(shifted.conveyor.yawDeg).toBe(270)
    expect(shifted.workbench.topSize[2]).toBeCloseTo(2.4, 12)
    expect(WORKCELL.conveyor.yawDeg).toBe(0)
    // 初始状态仍默认 yaw=0：派生 cell 与 WORKCELL 几何一致。
    expect(getCellForState(WORKCELL, state)).toEqual(WORKCELL)
  })
})
