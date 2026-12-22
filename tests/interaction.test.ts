import { describe, expect, it } from 'vitest'
import {
  OBSTACLE_CATALOG,
  WORKPIECE_CATALOG,
  allAssets,
  assetDefinition,
  azimuthFromBase,
  createAssetInstance,
  createInitialWorkcellState,
  getCellForWidth,
  getWorkbenchBackEdge,
  getWorkbenchFrontEdge,
  getWorkbenchLeftEdge,
  getWorkbenchRightEdge,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getConveyorFrame } from '../src/domain/cell'
import { degToRad, type Vec3 } from '../src/domain/math'
import { AXIS_6R, HOME_JOINTS_DEG } from '../src/domain/robot'
import { assetOBB, buildStaticColliders, obbOverlaps } from '../src/simulation/collision'
import {
  OFF_WORKBENCH_DROP_TOLERANCE,
  OFF_WORKBENCH_EDGE_MARGIN,
  SPAWN_DROP_LIFT,
  findSpawnPose,
  findSpawnPosition,
  isAssetOffWorkbench,
  isPointOutsideWorkbench,
  resolveAssetDragPosition,
  resolveTargetDragPosition,
} from '../src/simulation/interaction'
import { getSupportSurfaces } from '../src/simulation/support'

const home = HOME_JOINTS_DEG.map(degToRad)
const cube = assetDefinition('cube')
const tableY = WORKCELL.tableTopY
const beltY = WORKCELL.conveyor.beltTopY

function targetFromAbove(
  surfaces: ReturnType<typeof getSupportSurfaces>,
  x: number,
  z: number,
  yawDeg = -19.8,
  definition = cube,
) {
  return resolveTargetDragPosition(
    { origin: [x, 2, z], direction: [0, -1, 0] },
    definition,
    yawDeg,
    surfaces,
    tableY,
    [0.2, 0.886, 0.36],
  )
}

describe('工作台射线拖拽与新增物体落点', () => {
  it('竖直射线先命中最高支撑面，可把工件悬停预览到另一个工件顶部实现叠加', () => {
    const base = createAssetInstance('cube', 1, [-0.3, 0.806, 0.55])
    const top = createAssetInstance('cube', 2, [-0.3, 0.858, 0.55])
    const surfaces = getSupportSurfaces(WORKCELL, [base, top], 'P-02')
    const topHit = resolveAssetDragPosition(
      { origin: [-0.3, 2, 0.55], direction: [0, -1, 0] },
      top,
      surfaces,
      WORKCELL.tableTopY,
    )
    expect(topHit.onSupport).toBe(true)
    // 被拖拽的 P-02 本身不参与支撑面；它当前正位于 P-01 正上方，因此先命中的是 P-01 顶面。
    expect(topHit.surfaceY).toBeCloseTo(0.832, 6)
    expect(topHit.position[1]).toBeCloseTo(0.832 + 0.026 + 0.025, 6)
    const tableHit = resolveAssetDragPosition(
      { origin: [0.9, 2, 0.6], direction: [0, -1, 0] },
      top,
      surfaces,
      WORKCELL.tableTopY,
    )
    expect(tableHit.onSupport).toBe(true)
    expect(tableHit.surfaceY).toBeCloseTo(WORKCELL.tableTopY, 6)
    const outside = resolveAssetDragPosition(
      { origin: [4, 2, 4], direction: [0, -1, 0] },
      top,
      surfaces,
      WORKCELL.tableTopY,
    )
    expect(outside.onSupport).toBe(false)
  })

  it('拖拽与目标支撑面随派生 cell 更新：加宽台面扩展 Z 区、移动后的传送带/料箱提供各自顶面', () => {
    const wide = getCellForWidth(WORKCELL, 3.0)
    const wideSurfaces = getSupportSurfaces(wide, [])
    const cubeAsset = createAssetInstance('cube', 1, [0.9, 0.806, 1.2])
    const wideHit = resolveAssetDragPosition(
      { origin: [0.9, 2, 1.2], direction: [0, -1, 0] },
      cubeAsset,
      wideSurfaces,
      wide.tableTopY,
    )
    expect(wideHit.onSupport).toBe(true)
    expect(wideHit.surfaceY).toBeCloseTo(tableY, 6)
    expect(wideHit.position[1]).toBeCloseTo(tableY + 0.026 + 0.025, 6)
    const baseHit = resolveAssetDragPosition(
      { origin: [0.9, 2, 1.2], direction: [0, -1, 0] },
      cubeAsset,
      getSupportSurfaces(WORKCELL, []),
      WORKCELL.tableTopY,
    )
    expect(baseHit.onSupport).toBe(false)

    const moved = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [0.08, 0.2] })
    const movedSurfaces = getSupportSurfaces(moved, [])
    const onMovedBelt = resolveAssetDragPosition(
      { origin: [0.7, 2, moved.conveyor.centerZ], direction: [0, -1, 0] },
      cubeAsset,
      movedSurfaces,
      moved.tableTopY,
    )
    expect(onMovedBelt.onSupport).toBe(true)
    expect(onMovedBelt.surfaceY).toBeCloseTo(beltY, 6)
    expect(onMovedBelt.position[1]).toBeCloseTo(beltY + 0.026 + 0.025, 6)
    // 旧带面位置不再提供带面支撑，落到台面。
    const onOldBelt = resolveAssetDragPosition(
      { origin: [0.7, 2, WORKCELL.conveyor.centerZ], direction: [0, -1, 0] },
      cubeAsset,
      movedSurfaces,
      moved.tableTopY,
    )
    expect(onOldBelt.onSupport).toBe(true)
    expect(onOldBelt.surfaceY).toBeCloseTo(tableY, 6)
  })

  it('支撑面随传送带四向朝向更新：yaw=90 时带面只覆盖旋转后的矩形，旧带面点与目标落点回落到台面', () => {
    // 1.5 m 台面下 yaw=90 的合法落位：pivot z≈0.12（z 偏移 -0.24）；带面 x∈[0.53,0.87]、z∈[-0.54,0.78]。
    const rotated = getCellForWidth(WORKCELL, 1.5, { conveyorOffset: [0, -0.24], conveyorYawDeg: 90 })
    const frame = getConveyorFrame(rotated)
    const surfaces = getSupportSurfaces(rotated, [])
    const beltSurface = surfaces.find((surface) => surface.kind === 'conveyor')!
    expect(beltSurface.topY).toBeCloseTo(beltY, 12)
    expect(beltSurface.minX).toBeCloseTo(frame.beltBounds.minX, 12)
    expect(beltSurface.maxX).toBeCloseTo(frame.beltBounds.maxX, 12)
    expect(beltSurface.minZ).toBeCloseTo(frame.beltBounds.minZ, 12)
    expect(beltSurface.maxZ).toBeCloseTo(frame.beltBounds.maxZ, 12)
    expect(beltSurface.minX).toBeCloseTo(0.53, 12)
    expect(beltSurface.maxX).toBeCloseTo(0.87, 12)
    expect(beltSurface.minZ).toBeCloseTo(-0.54, 12)
    expect(beltSurface.maxZ).toBeCloseTo(0.78, 12)

    const cubeAsset = createAssetInstance('cube', 1, [0.7, beltY + 0.026, 0.65])
    // 旋转后带面上的点 (0.70, 0.65)：命中带面（默认场景同点 z=0.65 在带外，只命中台面）。
    const onRotatedBelt = resolveAssetDragPosition(
      { origin: [0.7, 2, 0.65], direction: [0, -1, 0] },
      cubeAsset,
      surfaces,
      rotated.tableTopY,
    )
    expect(onRotatedBelt.onSupport).toBe(true)
    expect(onRotatedBelt.surfaceY).toBeCloseTo(beltY, 6)
    expect(onRotatedBelt.position[1]).toBeCloseTo(beltY + 0.026 + 0.025, 6)
    const onBaseAtSamePoint = resolveAssetDragPosition(
      { origin: [0.7, 2, 0.65], direction: [0, -1, 0] },
      cubeAsset,
      getSupportSurfaces(WORKCELL, []),
      tableY,
    )
    expect(onBaseAtSamePoint.onSupport).toBe(true)
    expect(onBaseAtSamePoint.surfaceY).toBeCloseTo(tableY, 6)

    // 默认传送带上的点 (1.20, 0.36)：在 yaw=90 后落到台面（带面 X 只到 0.87）。
    const onOldBeltPoint = resolveAssetDragPosition(
      { origin: [1.2, 2, 0.36], direction: [0, -1, 0] },
      cubeAsset,
      surfaces,
      rotated.tableTopY,
    )
    expect(onOldBeltPoint.onSupport).toBe(true)
    expect(onOldBeltPoint.surfaceY).toBeCloseTo(tableY, 6)
    expect(onOldBeltPoint.position[1]).toBeCloseTo(tableY + 0.026 + 0.025, 6)
    // 同一旧带面点在默认场景命中带面。
    const onBaseBelt = resolveAssetDragPosition(
      { origin: [1.2, 2, 0.36], direction: [0, -1, 0] },
      cubeAsset,
      getSupportSurfaces(WORKCELL, []),
      tableY,
    )
    expect(onBaseBelt.surfaceY).toBeCloseTo(beltY, 6)

    // 目标拖拽沿用同一套支撑面：旋转后的带面点可稳定放置到带面高度。
    const targetOnRotatedBelt = resolveTargetDragPosition(
      { origin: [0.7, 2, 0.65], direction: [0, -1, 0] },
      cube,
      -19.8,
      surfaces,
      rotated.tableTopY,
      [0.2, 0.886, 0.36],
    )
    expect(targetOnRotatedBelt.onSupport).toBe(true)
    expect(targetOnRotatedBelt.supported).toBe(true)
    expect(targetOnRotatedBelt.surfaceY).toBeCloseTo(beltY, 6)
    expect(targetOnRotatedBelt.restPosition[1]).toBeCloseTo(beltY + 0.026, 6)
    // 旧带面点在旋转后落到台面（仍可稳定放在台面，但不再是带面高度）。
    const targetOnOldBelt = resolveTargetDragPosition(
      { origin: [1.2, 2, 0.36], direction: [0, -1, 0] },
      cube,
      -19.8,
      surfaces,
      rotated.tableTopY,
      [0.2, 0.886, 0.36],
    )
    expect(targetOnOldBelt.onSupport).toBe(true)
    expect(targetOnOldBelt.surfaceY).toBeCloseTo(tableY, 6)
    expect(targetOnOldBelt.restPosition[1]).toBeCloseTo(tableY + 0.026, 6)
  })

  it('目标可稳定放在台面（含加宽扩展区与四角）、带面、箱底与其他物体顶面；越界不支持', () => {
    const baseSurfaces = getSupportSurfaces(WORKCELL, [])
    // 台面中心。
    const onTable = targetFromAbove(baseSurfaces, -0.35, 0.45)
    expect(onTable.onSupport).toBe(true)
    expect(onTable.supported).toBe(true)
    expect(onTable.restPosition[1]).toBeCloseTo(tableY + 0.026, 6)

    // 带面。
    const onBelt = targetFromAbove(baseSurfaces, 0.7, 0.36)
    expect(onBelt.onSupport).toBe(true)
    expect(onBelt.supported).toBe(true)
    expect(onBelt.surfaceY).toBeCloseTo(beltY, 6)
    expect(onBelt.restPosition[1]).toBeCloseTo(beltY + 0.026, 6)

    // 料箱内底。
    const onBin = targetFromAbove(baseSurfaces, -0.08, -0.34)
    expect(onBin.onSupport).toBe(true)
    expect(onBin.supported).toBe(true)
    expect(onBin.surfaceY).toBeCloseTo(tableY + WORKCELL.bin.floor, 6)
    expect(onBin.restPosition[1]).toBeCloseTo(tableY + WORKCELL.bin.floor + 0.026, 6)

    // 其他物体顶面（目标与下方立方体同向，四角均落在顶面内）。
    const lower = createAssetInstance('cube', 1, [-0.3, 0.806, 0.55])
    const onAsset = targetFromAbove(getSupportSurfaces(WORKCELL, [lower]), -0.3, 0.55, 0)
    expect(onAsset.onSupport).toBe(true)
    expect(onAsset.supported).toBe(true)
    expect(onAsset.surfaceY).toBeCloseTo(0.832, 6)
    expect(onAsset.restPosition[1]).toBeCloseTo(0.832 + 0.026, 6)

    // 加宽台面的四个角点（各内缩 0.12 m）都能稳定承托目标。
    const wide = getCellForWidth(WORKCELL, 3.0)
    const wideSurfaces = getSupportSurfaces(wide, [])
    const left = getWorkbenchLeftEdge(wide) + 0.12
    const right = getWorkbenchRightEdge(wide) - 0.12
    const back = getWorkbenchBackEdge(wide) + 0.12
    const front = getWorkbenchFrontEdge(wide) - 0.12
    for (const [x, z] of [
      [left, back],
      [right, back],
      [left, front],
      [right, front],
    ] as const) {
      const corner = targetFromAbove(wideSurfaces, x, z)
      expect(corner.onSupport, `${x},${z}`).toBe(true)
      expect(corner.supported, `${x},${z}`).toBe(true)
      expect(corner.restPosition[1]).toBeCloseTo(tableY + 0.026, 6)
    }
    // 扩展区在默认 1.5 m 台面上越界，在 3.0 m 台面上稳定。
    const extended = targetFromAbove(wideSurfaces, -0.3, 1.35)
    expect(extended.onSupport).toBe(true)
    expect(extended.supported).toBe(true)
    const outsideBase = targetFromAbove(baseSurfaces, -0.3, 1.0)
    expect(outsideBase.onSupport).toBe(false)
    expect(outsideBase.supported).toBe(false)

    // 台面之外：不命中任何支撑面，不支持。
    const outsideWide = targetFromAbove(wideSurfaces, 0, front + 0.2)
    expect(outsideWide.onSupport).toBe(false)
    expect(outsideWide.supported).toBe(false)

    // 目标中心在台面内、但底角悬出边界：命中台面但 supported=false（用于红色非法反馈）。
    const overhang = targetFromAbove(wideSurfaces, getWorkbenchRightEdge(wide) - 0.005, 0, 0)
    expect(overhang.onSupport).toBe(true)
    expect(overhang.supported).toBe(false)
    expect(overhang.surfaceY).toBeCloseTo(tableY, 6)
  })

  it('传送带/料箱移动后目标吸附高度跟随派生布局', () => {
    const moved = getCellForWidth(WORKCELL, 3.0, {
      conveyorOffset: [0.08, 0.4],
      binOffset: [-0.16, 0.24],
    })
    const surfaces = getSupportSurfaces(moved, [])
    // 新带面中心：startX 0.12 / endX 1.44 / centerZ 0.76。
    expect(moved.conveyor.centerZ).toBeCloseTo(0.76, 12)
    const newBelt = targetFromAbove(surfaces, 0.7, 0.76)
    expect(newBelt.supported).toBe(true)
    expect(newBelt.surfaceY).toBeCloseTo(beltY, 6)
    expect(newBelt.restPosition[1]).toBeCloseTo(beltY + 0.026, 6)
    // 旧带面位置落到台面。
    const oldBelt = targetFromAbove(surfaces, 0.7, 0.36)
    expect(oldBelt.onSupport).toBe(true)
    expect(oldBelt.supported).toBe(true)
    expect(oldBelt.surfaceY).toBeCloseTo(tableY, 6)
    expect(oldBelt.restPosition[1]).toBeCloseTo(tableY + 0.026, 6)
    // 新料箱内底：bin 中心 [-0.24, -0.10]。
    const newBin = targetFromAbove(surfaces, -0.24, -0.1)
    expect(newBin.supported).toBe(true)
    expect(newBin.surfaceY).toBeCloseTo(tableY + moved.bin.floor, 6)
    expect(newBin.restPosition[1]).toBeCloseTo(tableY + moved.bin.floor + 0.026, 6)
    // 旧料箱位置只剩台面。
    const oldBin = targetFromAbove(surfaces, -0.08, -0.34)
    expect(oldBin.onSupport).toBe(true)
    expect(oldBin.supported).toBe(true)
    expect(oldBin.surfaceY).toBeCloseTo(tableY, 6)
    // 加宽扩展区：z=1.35 在 3.0 m 台面上稳定。
    const extended = targetFromAbove(surfaces, -0.3, 1.35)
    expect(extended.supported).toBe(true)
    expect(extended.restPosition[1]).toBeCloseTo(tableY + 0.026, 6)
  })

  it('跳过被占位置，为六种工件在机械臂可达一侧找到不同空闲落点，落点朝向=相对基座方位角', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const colliders = buildStaticColliders(WORKCELL)
    const spawns: Array<{ position: Vec3; yawRad: number }> = []
    for (const definition of WORKPIECE_CATALOG) {
      const spawn = findSpawnPose(
        definition,
        WORKCELL,
        allAssets(state),
        colliders,
        AXIS_6R,
        home,
        'workpiece',
      )
      expect(spawn, definition.kind).not.toBeNull()
      if (!spawn) continue
      spawns.push(spawn)
      expect(spawn.position[0], definition.kind).toBeLessThan(0.4)
      expect(spawn.position[1], definition.kind).toBeGreaterThan(tableY)
      // 投放高度比台面静止中心高 SPAWN_DROP_LIFT；偏航为落点相对基座的方位角。
      expect(spawn.position[1] - definition.dims[1] / 2, definition.kind).toBeCloseTo(
        tableY + SPAWN_DROP_LIFT,
        9,
      )
      const expectedAzimuth = Math.atan2(
        -(spawn.position[2] - WORKCELL.robotBase[2]),
        spawn.position[0] - WORKCELL.robotBase[0],
      )
      expect(spawn.yawRad, definition.kind).toBeCloseTo(expectedAzimuth, 12)
      expect(spawn.yawRad, definition.kind).toBeCloseTo(
        azimuthFromBase(WORKCELL, spawn.position[0], spawn.position[2]),
        12,
      )
      // 兼容入口返回同一位置。
      const legacy = findSpawnPosition(
        definition,
        WORKCELL,
        allAssets(state),
        colliders,
        AXIS_6R,
        home,
        'workpiece',
      )
      expect(legacy).toEqual(spawn.position)
      // 以落点偏航放置到台面静止高度后，不与既有物体或固定环境重叠。
      const restY = spawn.position[1] - SPAWN_DROP_LIFT
      const asset = createAssetInstance(
        definition.kind,
        state.workpieces.length + 1,
        [spawn.position[0], restY, spawn.position[2]],
        yawQuaternion(spawn.yawRad),
      )
      for (const other of allAssets(state)) {
        expect(obbOverlaps(assetOBB(asset), assetOBB(other)), `${definition.kind} vs ${other.id}`).toBe(false)
      }
      for (const collider of colliders) {
        expect(obbOverlaps(assetOBB(asset), collider), `${definition.kind} vs ${collider.id}`).toBe(false)
      }
      state.workpieces.push(asset)
    }
    expect(spawns).toHaveLength(WORKPIECE_CATALOG.length)
    expect(new Set(spawns.map((spawn) => `${spawn.position[0].toFixed(3)},${spawn.position[2].toFixed(3)}`)).size).toBe(
      WORKPIECE_CATALOG.length,
    )
    // 所有新增工件的朝向都是相对基座的方位角（即 3R 取件工具偏航）。
    for (const spawn of spawns) {
      expect(Math.abs(spawn.yawRad)).toBeLessThanOrEqual(Math.PI)
    }
  })

  it('障碍物落点同样带方位角朝向，避开固定环境、其他物体与加宽后的台面边界', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const cell = getCellForWidth(WORKCELL, 2.4)
    const colliders = buildStaticColliders(cell)
    for (const definition of OBSTACLE_CATALOG) {
      const spawn = findSpawnPose(
        definition,
        cell,
        allAssets(state),
        colliders,
        AXIS_6R,
        home,
        'obstacle',
      )
      expect(spawn, definition.kind).not.toBeNull()
      if (!spawn) continue
      expect(spawn.position[0], definition.kind).toBeGreaterThan(0.5)
      expect(spawn.position[1] - definition.dims[1] / 2, definition.kind).toBeCloseTo(
        tableY + SPAWN_DROP_LIFT,
        9,
      )
      expect(spawn.yawRad, definition.kind).toBeCloseTo(
        azimuthFromBase(cell, spawn.position[0], spawn.position[2]),
        12,
      )
      const asset = createAssetInstance(
        definition.kind,
        state.obstacles.length + 1,
        [spawn.position[0], spawn.position[1] - SPAWN_DROP_LIFT, spawn.position[2]],
        yawQuaternion(spawn.yawRad),
      )
      for (const other of allAssets(state)) {
        expect(obbOverlaps(assetOBB(asset), assetOBB(other)), `${definition.kind} vs ${other.id}`).toBe(false)
      }
      for (const collider of colliders) {
        expect(obbOverlaps(assetOBB(asset), collider), `${definition.kind} vs ${collider.id}`).toBe(false)
      }
      state.obstacles.push(asset)
    }
  })
})

describe('掉出工作台判定', () => {
  const cubeAt = (x: number, y: number, z: number) => createAssetInstance('cube', 1, [x, y, z])
  const restingY = tableY + 0.026

  it('台面内、带面与料箱内不判掉台；中心越出台面边界 +0.02 m 才判掉台', () => {
    expect(OFF_WORKBENCH_EDGE_MARGIN).toBe(0.02)
    expect(isAssetOffWorkbench(cubeAt(0.5, restingY, 0), WORKCELL)).toBe(false)
    const left = getWorkbenchLeftEdge(WORKCELL)
    const right = getWorkbenchRightEdge(WORKCELL)
    const back = getWorkbenchBackEdge(WORKCELL)
    const front = getWorkbenchFrontEdge(WORKCELL)
    // 边界外 0.01 m 仍容忍，外 0.03 m 判掉台。
    expect(isAssetOffWorkbench(cubeAt(right + 0.01, restingY, 0), WORKCELL)).toBe(false)
    expect(isAssetOffWorkbench(cubeAt(right + 0.03, restingY, 0), WORKCELL)).toBe(true)
    expect(isAssetOffWorkbench(cubeAt(left - 0.01, restingY, 0), WORKCELL)).toBe(false)
    expect(isAssetOffWorkbench(cubeAt(left - 0.03, restingY, 0), WORKCELL)).toBe(true)
    expect(isAssetOffWorkbench(cubeAt(0.5, restingY, front + 0.01), WORKCELL)).toBe(false)
    expect(isAssetOffWorkbench(cubeAt(0.5, restingY, front + 0.03), WORKCELL)).toBe(true)
    expect(isAssetOffWorkbench(cubeAt(0.5, restingY, back - 0.01), WORKCELL)).toBe(false)
    expect(isAssetOffWorkbench(cubeAt(0.5, restingY, back - 0.03), WORKCELL)).toBe(true)
    // 带面与料箱内是正常位置。
    expect(isAssetOffWorkbench(cubeAt(0.6, beltY + 0.026, WORKCELL.conveyor.centerZ), WORKCELL)).toBe(false)
    expect(
      isAssetOffWorkbench(cubeAt(WORKCELL.bin.position[0], tableY + WORKCELL.bin.floor + 0.026, WORKCELL.bin.position[2]), WORKCELL),
    ).toBe(false)
  })

  it('底面低于台面 -0.03 m 或落到地面即判掉台；略微悬空/穿入容差不误判', () => {
    expect(OFF_WORKBENCH_DROP_TOLERANCE).toBe(0.03)
    const toleranceBottom = tableY - OFF_WORKBENCH_DROP_TOLERANCE
    // 底面在台面-0.03 之上 5 mm：不判掉台（允许沉降微穿透/短暂悬空）。
    expect(isAssetOffWorkbench(cubeAt(0.5, toleranceBottom + 0.026 + 0.005, 0.1), WORKCELL)).toBe(false)
    // 底面低于台面-0.03 5 mm：判掉台。
    expect(isAssetOffWorkbench(cubeAt(0.5, toleranceBottom + 0.026 - 0.005, 0.1), WORKCELL)).toBe(true)
    // 落到地面。
    expect(isAssetOffWorkbench(cubeAt(0.5, 0.026, 0), WORKCELL)).toBe(true)
    // 姿态倾斜时按世界 AABB 底面计算：立方体绕 X 转 45°，半高 = 0.026*(cos45+sin45)。
    const tiltHalf = 0.026 * (Math.SQRT1_2 + Math.SQRT1_2)
    const tilted = createAssetInstance('cube', 1, [0.5, toleranceBottom + tiltHalf - 0.005, 0.1], [
      Math.sin(degToRad(45) / 2),
      0,
      0,
      Math.cos(degToRad(45) / 2),
    ])
    expect(isAssetOffWorkbench(tilted, WORKCELL)).toBe(true)
    const tiltedSafe = createAssetInstance('cube', 2, [0.5, toleranceBottom + tiltHalf + 0.015, 0.1], tilted.quaternion)
    expect(isAssetOffWorkbench(tiltedSafe, WORKCELL)).toBe(false)
  })

  it('加宽台面只扩展 Z 向掉台边界，X 边界不变；移动后的带面/料箱仍不判掉台', () => {
    const wide = getCellForWidth(WORKCELL, 3.0)
    expect(isAssetOffWorkbench(cubeAt(0.5, restingY, 1.35), wide)).toBe(false)
    expect(isAssetOffWorkbench(cubeAt(0.5, restingY, 1.35), WORKCELL)).toBe(true)
    expect(isAssetOffWorkbench(cubeAt(0.5, restingY, -1.35), wide)).toBe(false)
    expect(isAssetOffWorkbench(cubeAt(0.5, restingY, 1.55), wide)).toBe(true)
    // X 边界与默认一致。
    expect(isAssetOffWorkbench(cubeAt(getWorkbenchRightEdge(WORKCELL) + 0.03, restingY, 0), wide)).toBe(true)

    const moved = getCellForWidth(WORKCELL, 3.0, { conveyorOffset: [0, 0.6], binOffset: [-0.16, 0.24] })
    // 移动后的带面中心 z=0.96。
    expect(isAssetOffWorkbench(cubeAt(0.6, beltY + 0.026, moved.conveyor.centerZ), moved)).toBe(false)
    // 移动后的料箱内。
    expect(
      isAssetOffWorkbench(
        cubeAt(moved.bin.position[0], tableY + moved.bin.floor + 0.026, moved.bin.position[2]),
        moved,
      ),
    ).toBe(false)
  })

  it('拖拽指针离开台面 XZ 区域即进入垃圾桶判定；区域内、边界内缩/容差与加宽 Z 均正确', () => {
    const left = getWorkbenchLeftEdge(WORKCELL)
    const right = getWorkbenchRightEdge(WORKCELL)
    const back = getWorkbenchBackEdge(WORKCELL)
    const front = getWorkbenchFrontEdge(WORKCELL)
    expect(isPointOutsideWorkbench(0.2, 0, WORKCELL)).toBe(false)
    expect(isPointOutsideWorkbench(left, 0, WORKCELL)).toBe(false)
    expect(isPointOutsideWorkbench(left - 1e-3, 0, WORKCELL)).toBe(true)
    expect(isPointOutsideWorkbench(right + 1e-3, 0, WORKCELL)).toBe(true)
    expect(isPointOutsideWorkbench(0.2, back - 1e-3, WORKCELL)).toBe(true)
    expect(isPointOutsideWorkbench(0.2, front + 1e-3, WORKCELL)).toBe(true)
    // tolerance 只用于边界容差，不改变“台面外即删除”的默认严格边界。
    expect(isPointOutsideWorkbench(left - 0.01, 0, WORKCELL, 0.02)).toBe(false)
    expect(isPointOutsideWorkbench(left - 0.03, 0, WORKCELL, 0.02)).toBe(true)
    // 加宽后的 Z 扩展区域可放置，默认 1.5 m 台面同一点视为台面外。
    const wide = getCellForWidth(WORKCELL, 3.0)
    expect(isPointOutsideWorkbench(0.2, 1.35, WORKCELL)).toBe(true)
    expect(isPointOutsideWorkbench(0.2, 1.35, wide)).toBe(false)
  })
})
