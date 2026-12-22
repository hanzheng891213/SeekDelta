import {
  CanvasTexture,
  CylinderGeometry,
  DoubleSide,
  Group,
  MeshBasicMaterial,
  MeshStandardMaterial,
  OctahedronGeometry,
  PlaneGeometry,
  RingGeometry,
  type Material,
  type Object3D,
  type Sprite,
} from 'three'
import {
  assetDefinition,
  type AssetDefinition,
  type AssetInstance,
} from '../domain/assets'
import { getConveyorContainerLayout, getConveyorFrame, type CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import { quatFromTuple } from '../simulation/math'
import {
  box,
  cableTube,
  cylinderAlong,
  cylinderY,
  extrudeProfile,
  mesh,
  pruneSmallShadowCasters,
  roundedBox,
  torusAlong,
} from './primitives'
import {
  createBeltTexture,
  createContainerCountTexture,
  createHazardTexture,
  createLabelSprite,
  type ContainerCountTexture,
  type SceneMaterials,
} from './sceneMaterials'

export interface WorkcellObjectTree {
  workbench: Group
  bin: Group
  conveyor: Group
  target: Group
  workArea: Group
}

export interface WorkcellObjects {
  root: Group
  groups: WorkcellObjectTree
  update(elapsed: number): void
  setCell(cell: CellDefinition, assets: readonly AssetInstance[]): void
  setAssets(assets: readonly AssetInstance[]): void
  setTargetPose(worldPosition: Vec3, quaternion: Quat, supportHalfHeight: number): void
  /** 机械臂运动期间隐藏除目标标签 / 容器计数牌外的全部标签；目标标签不受影响。 */
  setLabelsVisible(visible: boolean): void
  /** 场景对象显隐（workbench/bin/conveyor/target/workArea/资产 id）→ 几何体与其标签同步。 */
  setObjectVisibility(visibility: Record<string, boolean>): void
  /** 更新传送带末端容器的 `OUT NN` 计数牌（初始 0；主题切换自动重绘）。 */
  setContainerCount(count: number): void
  getAssetGroup(id: string): Group | undefined
  dispose(): void
}

/* ------------------------------------------------------------------ 公开纯函数（供契约测试与场景复用） */

/** 世界标签相对资产 AABB 顶面的抬升量（m）。 */
export const LABEL_TOP_CLEARANCE = 0.075
/** 目标圆环相对承托面的抬升量（m）。 */
export const TARGET_RING_CLEARANCE = 0.004
/** 目标菱形信标基准点（菱形中心）相对被放置工件顶面的抬升量（m）；较上一版 0.2 m 缩小 10%。 */
export const TARGET_ARROW_CLEARANCE = 0.18
/** 目标标签中心相对被放置工件顶面的抬升量（m）。 */
export const TARGET_LABEL_CLEARANCE = 0.4
/** 菱形信标赤道半径（半宽，m）：金色信标本体约 5.6 cm 宽 × 7.2 cm 高（较上一版缩小约 10%）。 */
export const TARGET_BEACON_RADIUS = 0.028
/** 菱形信标半高（m）：信标基准点上下各 0.036 m（较上一版 0.04 m 缩小 10%）。 */
export const TARGET_BEACON_HALF_HEIGHT = 0.036
/** 菱形信标底端相对信标基准点向下的距离（m）；保留旧字段名，改指菱形信标底端。 */
export const TARGET_ARROW_TIP_OFFSET = TARGET_BEACON_HALF_HEIGHT
/** 菱形信标顶端相对信标基准点向上的距离（m）；保留旧字段名，改指菱形信标顶端。 */
export const TARGET_ARROW_TOP_OFFSET = TARGET_BEACON_HALF_HEIGHT
/**
 * 细竖杆底端相对圆环中心的抬升量（m）：杆悬在圆环上方、不落到底部，底部留出 5 cm 高度。
 * 上一版杆底只抬升 2 mm 并带落地小轴座，几乎贴住环心；现在整根细杆从环心上方 5 cm 处起。
 */
export const TARGET_STEM_BOTTOM_CLEARANCE = 0.05
/** 细竖杆半径（m）：较上一版 3.2 mm 缩小约 10%。 */
export const TARGET_STEM_RADIUS = 0.0029
/** `T-01 / TARGET` Sprite 半高（标签宽 0.4 m，宽高比 4:1）。 */
export const TARGET_LABEL_HALF_HEIGHT = 0.05
/** 目标信标闪烁周期（s）与透明度范围。 */
export const TARGET_ARROW_PERIOD = 1.05
export const TARGET_ARROW_MIN_OPACITY = 0.2
export const TARGET_ARROW_MAX_OPACITY = 1
/** 目标信标与标签的水平坐标固定在目标局部 X=Z=0（即圆环正中心正上方）。 */
export const TARGET_ARROW_X = 0
export const TARGET_ARROW_Z = 0
/** 容器四角护柱截面边长（m）。 */
export const CONTAINER_CORNER_POST_SIZE = 0.024
/**
 * 四角护柱相对容器外壁的外凸量（m）。
 * 护柱外侧面不能与 bin 外壁落在同一平面：两套不同明暗的材质共面时会发生 Z-fighting，
 * 在屏幕上就是沿四个竖角闪烁的黑白像素块。让护柱明确凸出 2 mm，由护柱稳定遮住外壁。
 */
export const CONTAINER_CORNER_POST_PROUD = 0.002

export interface TargetMarkerLayout {
  /** 圆环所在局部 Y（相对目标中心；目标中心即被放置工件中心）。 */
  ringY: number
  /** 细竖杆底端局部 Y：位于圆环中心上方 `TARGET_STEM_BOTTOM_CLEARANCE`（5 cm），与底部留出间隙。 */
  stemBottomY: number
  /** 菱形信标基准点（菱形中心）局部 Y；旧字段名 arrow 保留。 */
  arrowY: number
  /** 菱形信标底端局部 Y（旧字段名 arrowTip 保留）。 */
  arrowTipY: number
  /** 菱形信标顶端局部 Y（旧字段名 arrowTop 保留）。 */
  arrowTopY: number
  /** 标签中心 / 下缘局部 Y。 */
  labelY: number
  labelBottomY: number
  /** 菱形信标基准点（旧字段名 arrow，布局上等价于信标中心）。 */
  arrow: Vec3
  label: Vec3
}

/**
 * 目标图标布局（相对目标世界位置 = 被放置工件中心；X/Z 即圆环中心）。
 * 圆环中心严格在局部 (0, ringY, 0)；菱形信标与标签在圆环正上方 X=Z=0，随支持半高整体平移。
 * `arrow*` 字段保留旧名，现指向菱形信标（中心 / 底端 / 顶端）。
 */
export function targetMarkerLayout(supportHalfHeight: number): TargetMarkerLayout {
  const h = Math.max(0, supportHalfHeight)
  const arrowY = h + TARGET_ARROW_CLEARANCE
  const labelY = h + TARGET_LABEL_CLEARANCE
  const ringY = -h + TARGET_RING_CLEARANCE
  return {
    ringY,
    stemBottomY: ringY + TARGET_STEM_BOTTOM_CLEARANCE,
    arrowY,
    arrowTipY: arrowY - TARGET_ARROW_TIP_OFFSET,
    arrowTopY: arrowY + TARGET_ARROW_TOP_OFFSET,
    labelY,
    labelBottomY: labelY - TARGET_LABEL_HALF_HEIGHT,
    arrow: [TARGET_ARROW_X, arrowY, TARGET_ARROW_Z],
    label: [0, labelY, 0],
  }
}

/** 信标 / 竖杆闪烁透明度：0.2–1.0，正弦周期 TARGET_ARROW_PERIOD（1.05 s）。 */
export function targetArrowOpacity(elapsed: number): number {
  const phase = (elapsed / TARGET_ARROW_PERIOD) * Math.PI * 2 - Math.PI / 2
  const unit = 0.5 + 0.5 * Math.sin(phase)
  return TARGET_ARROW_MIN_OPACITY + (TARGET_ARROW_MAX_OPACITY - TARGET_ARROW_MIN_OPACITY) * unit
}

/**
 * 旋转后 OBB 在世界 Y 轴上的外包络半高。
 * 对四元数 [x,y,z,w] 取旋转矩阵第二行 (R10, R11, R12) 与尺寸半轴做绝对值加权。
 */
export function rotatedAabbHalfHeight(dims: Vec3, quaternion: Quat): number {
  const [x, y, z, w] = quaternion
  const r10 = 2 * (x * y + w * z)
  const r11 = 1 - 2 * (x * x + z * z)
  const r12 = 2 * (y * z - w * x)
  return Math.abs(r10) * (dims[0] / 2) + Math.abs(r11) * (dims[1] / 2) + Math.abs(r12) * (dims[2] / 2)
}

/**
 * 障碍物世界标签锚点：资产世界 AABB 顶面 maxY + 0.075，水平居中于资产中心。
 * 标签挂在 root 的世界标签层，不随资产翻转 / 倾斜，因此倒置时也不会穿入台面。
 */
export function obstacleLabelAnchor(position: Vec3, quaternion: Quat, dims: Vec3): Vec3 {
  return [position[0], position[1] + rotatedAabbHalfHeight(dims, quaternion) + LABEL_TOP_CLEARANCE, position[2]]
}

export interface TargetMarkerWorld {
  /** 圆环中心世界坐标（XZ = 目标 XZ；Y = 承托面 + 间隙）。 */
  ringCenter: Vec3
  /** 悬浮向下箭头基准点世界坐标（XZ = 目标 XZ；位于被放置工件上方）。 */
  arrow: Vec3
  /** `T-01 / TARGET` 世界标签中心（XZ = 目标 XZ，位于箭头上方）。 */
  label: Vec3
}

/** 目标图标的世界坐标锚点；与目标偏航 / 倾斜无关（水平方向永远是目标 XZ）。 */
export function targetMarkerWorld(targetPosition: Vec3, supportHalfHeight: number): TargetMarkerWorld {
  const layout = targetMarkerLayout(supportHalfHeight)
  return {
    ringCenter: [targetPosition[0], targetPosition[1] + layout.ringY, targetPosition[2]],
    arrow: [targetPosition[0] + layout.arrow[0], targetPosition[1] + layout.arrow[1], targetPosition[2] + layout.arrow[2]],
    label: [targetPosition[0] + layout.label[0], targetPosition[1] + layout.label[1], targetPosition[2] + layout.label[2]],
  }
}

/**
 * 料箱底板 / 内衬 / 侧壁的 Y 向分层（相对箱体原点）。
 * 底板顶面 = floor - 0.002，内衬顶面 = floor（箱底），侧壁从底板顶面起：
 * 三者不再有共面顶面，消除箱内底 z-fighting 横条纹；内衬向下包住底板 4 mm 遮住接缝。
 */
export interface BinFloorLayers {
  baseTop: number
  baseHeight: number
  linerTop: number
  linerBottom: number
  linerHeight: number
  wallBottom: number
  wallHeight: number
}

export function binFloorLayers(floor: number, height: number): BinFloorLayers {
  const safeFloor = Math.max(0.004, floor)
  const baseTop = safeFloor - 0.002
  const linerHeight = 0.006
  return {
    baseTop,
    baseHeight: baseTop,
    linerTop: safeFloor,
    linerBottom: safeFloor - linerHeight,
    linerHeight,
    wallBottom: baseTop,
    wallHeight: Math.max(0.002, height - baseTop),
  }
}

/** 容器计数牌（容器局部 +Z 外表面）的世界布局；尺寸来自 `getConveyorContainerLayout(cell)`。 */
export const CONTAINER_COUNT_PLATE = {
  width: 0.2,
  height: 0.125,
  /** 牌面相对容器 +Z 外壁的凸出量（含底板）。 */
  surfaceOffset: 0.0086,
  /** 牌面中心在容器高度上的比例。 */
  heightRatio: 0.52,
  face: '+z' as const,
} as const

export interface ContainerCountPlateLayout {
  /** 牌面中心世界坐标（随传送带 yaw 绕 pivot 旋转）。 */
  center: Vec3
  width: number
  height: number
  /** 牌面 / 容器绕世界 Y 的朝向四元数；yaw=0 时为 [0, 0, 0, 1]。 */
  quaternion: Quat
  face: '+z'
  /** 牌面位于容器局部 +Z 外壁之外（沿容器外法向凸出）。 */
  outsideFrontFace: boolean
  /** 牌面完全落在容器顶面以下、底面以上（不遮住 / 不被顶沿遮挡）。 */
  withinHeight: boolean
}

export function containerCountPlateLayout(cell: CellDefinition): ContainerCountPlateLayout {
  const layout = getConveyorContainerLayout(cell)
  const frame = getConveyorFrame(cell)
  // 牌面挂容器 +Z 外壁：沿带方向 = 容器中心，跨带方向 = 容器半宽 + 凸出量；由 frame.point 换算世界坐标（含 yaw）。
  const along = frame.length + cell.conveyor.container.offsetX
  const across = layout.size[2] / 2 + CONTAINER_COUNT_PLATE.surfaceOffset
  const center = frame.point(along, layout.baseY + layout.size[1] * CONTAINER_COUNT_PLATE.heightRatio, across)
  const localCenter = frame.toLocal(center[0], center[2])
  const top = center[1] + CONTAINER_COUNT_PLATE.height / 2
  const bottom = center[1] - CONTAINER_COUNT_PLATE.height / 2
  return {
    center,
    width: CONTAINER_COUNT_PLATE.width,
    height: CONTAINER_COUNT_PLATE.height,
    quaternion: [...frame.quaternion] as Quat,
    face: CONTAINER_COUNT_PLATE.face,
    outsideFrontFace: localCenter.across > layout.size[2] / 2,
    withinHeight: bottom >= layout.baseY && top <= layout.baseY + layout.size[1],
  }
}

/* ------------------------------------------------------------------ 材质与节点工具 */

interface CellMaterials {
  benchTop: MeshStandardMaterial
  benchEdge: MeshStandardMaterial
  benchFrame: MeshStandardMaterial
  steel: MeshStandardMaterial
  joint: MeshStandardMaterial
  accent: MeshStandardMaterial
  rubber: MeshStandardMaterial
  bin: MeshStandardMaterial
  binInside: MeshStandardMaterial
  obstacle: MeshStandardMaterial
  workpiece: MeshStandardMaterial
  workpieceAlt: MeshStandardMaterial
  workpieceWarm: MeshStandardMaterial
  targetBasic: MeshBasicMaterial
  targetSoft: MeshBasicMaterial
  areaLine: MeshBasicMaterial
  areaFill: MeshStandardMaterial
}

function createCellMaterials(materials: SceneMaterials): CellMaterials {
  return {
    benchTop: materials.standard('benchTop', { metalness: 0.38, roughness: 0.56 }),
    benchEdge: materials.standard('benchEdge', { metalness: 0.72, roughness: 0.3 }),
    benchFrame: materials.standard('benchFrame', { metalness: 0.68, roughness: 0.4 }),
    steel: materials.standard('metal', { metalness: 0.86, roughness: 0.26 }),
    joint: materials.standard('robotJoint', { metalness: 0.72, roughness: 0.34 }),
    accent: materials.standard('robotAccent', { metalness: 0.35, roughness: 0.25 }, { role: 'robotAccent', intensity: 0.5 }),
    rubber: materials.standard('rubber', { metalness: 0.05, roughness: 0.88 }),
    bin: materials.standard('bin', { metalness: 0.22, roughness: 0.55 }),
    binInside: materials.standard('binInside', { metalness: 0.18, roughness: 0.74 }),
    obstacle: materials.standard('obstacle', { metalness: 0.42, roughness: 0.5 }),
    workpiece: materials.standard('workpiece', { metalness: 0.62, roughness: 0.24 }, { role: 'workpieceEmissive', intensity: 0.16 }),
    workpieceAlt: materials.standard('assetAlt', { metalness: 0.56, roughness: 0.28 }, { role: 'assetAlt', intensity: 0.12 }),
    workpieceWarm: materials.standard('assetWarm', { metalness: 0.44, roughness: 0.34 }, { role: 'assetWarm', intensity: 0.1 }),
    targetBasic: materials.basic('target', { transparent: true, opacity: 0.95, side: DoubleSide, depthWrite: false }),
    targetSoft: materials.basic('targetDim', { transparent: true, opacity: 0.72, side: DoubleSide, depthWrite: false }),
    areaLine: materials.basic('area', { transparent: true, opacity: 0.76, side: DoubleSide, depthWrite: false }),
    areaFill: materials.standard('areaFill', { metalness: 0, roughness: 0.95, transparent: true, opacity: 0.42, depthWrite: false }),
  }
}

interface DisposableNode extends Object3D {
  geometry?: { dispose(): void }
  material?: Material | Material[]
  isSprite?: boolean
  userData: { disposeRefresh?: () => void; [key: string]: unknown }
}

function disposeNode(node: Object3D): void {
  node.traverse((object) => {
    const entry = object as DisposableNode
    entry.geometry?.dispose()
    if (entry.isSprite) {
      entry.userData.disposeRefresh?.()
      const materials = Array.isArray(entry.material) ? entry.material : entry.material ? [entry.material] : []
      for (const material of materials) {
        const mapped = material as Material & { map?: { dispose(): void } }
        mapped.map?.dispose()
        material.dispose()
      }
    }
  })
}

function clearGroup(group: Group): void {
  for (const child of [...group.children]) {
    group.remove(child)
    disposeNode(child)
  }
}

/* ------------------------------------------------------------------ 场景对象 */

export function createWorkcellObjects(materials: SceneMaterials, initialCell: CellDefinition): WorkcellObjects {
  const m = createCellMaterials(materials)
  const root = new Group()
  root.name = 'Workcell A-01'
  let cell = initialCell
  let labelsVisible = true
  let objectVisibility: Record<string, boolean> = {}
  let currentAssets: readonly AssetInstance[] = []
  let targetPoseReady = false
  let targetSupportHalfHeight = 0

  const workbench = new Group()
  workbench.name = 'Workbench'
  root.add(workbench)

  const bin = new Group()
  bin.name = 'Material bin'
  root.add(bin)

  const conveyor = new Group()
  conveyor.name = 'Conveyor'
  root.add(conveyor)

  const target = new Group()
  target.name = 'Place target'
  root.add(target)

  const workArea = new Group()
  workArea.name = 'Work area A-01'
  root.add(workArea)

  const assetRoot = new Group()
  assetRoot.name = 'Movable assets'
  root.add(assetRoot)

  // 世界标签层：位于 root 下（无旋转、无缩放），Sprite 始终世界轴朝上 / 朝向相机。
  // 障碍物、目标、传送带、作业区标签都在这一层，不再挂在会旋转的资产 / 目标组内。
  const labelRoot = new Group()
  labelRoot.name = 'World labels'
  root.add(labelRoot)

  const hazardTexture = createHazardTexture(materials)
  const hazardMaterial = materials.standard('white', {
    map: hazardTexture,
    roughness: 0.58,
    metalness: 0.18,
  })

  // 固定几何只按初始 cell 构建一次；后续 cell 变化只做平移 / 朝向 / 宽度重建。
  buildBin(bin, m, initialCell)
  bin.position.set(initialCell.bin.position[0], initialCell.bin.position[1], initialCell.bin.position[2])

  const conveyorRig = buildConveyor(conveyor, m, materials, initialCell)
  updateConveyorPose()

  const targetRig = buildTarget(target, m, materials)

  const conveyorLabel = createLabelSprite(materials, 'C-01 / OUTFEED', { width: 0.5, role: 'labelMuted' })
  const workAreaLabel = createLabelSprite(materials, 'SAFE WORK ENVELOPE / A-01', { width: 0.9, role: 'labelMuted', panel: false })
  const targetLabel = createLabelSprite(materials, 'T-01 / TARGET', {
    width: 0.4,
    role: 'label',
    depthTest: false,
    renderOrder: 6,
  })
  labelRoot.add(conveyorLabel, workAreaLabel, targetLabel)

  const assetGroups = new Map<string, Group>()
  const obstacleLabels = new Map<string, Sprite>()
  let assetSignature = ''
  let workbenchKey = ''
  let workAreaKey = ''

  const workbenchCellKey = (value: CellDefinition): string =>
    [value.workbench.centerX, ...value.workbench.topSize, value.workbench.thickness, value.workbench.topY, ...value.robotBase].join('|')
  const workAreaCellKey = (value: CellDefinition): string =>
    [value.workArea.minX, value.workArea.maxX, value.workArea.minZ, value.workArea.maxZ].join('|')

  function ensureWorkbench(): void {
    const key = workbenchCellKey(cell)
    if (key === workbenchKey) return
    workbenchKey = key
    clearGroup(workbench)
    buildWorkbench(workbench, m, cell)
  }

  function ensureWorkArea(): void {
    const key = workAreaCellKey(cell)
    if (key === workAreaKey) return
    workAreaKey = key
    clearGroup(workArea)
    buildWorkArea(workArea, m, cell)
    updateWorkAreaLabel()
  }

  function updateWorkAreaLabel(): void {
    // 与旧版一致：贴在作业区前缘外侧地面附近，不随目标偏航旋转。
    workAreaLabel.position.set(cell.workArea.minX + 0.86, 0.14, cell.workArea.maxZ - 0.13)
  }

  /**
   * 传送带整体绕 belt pivot 旋转：conveyor 组原点 = frame.pivot、rotation.y = yawRad；
   * 子组 beltFrame 已把旧局部 x∈[0,length] 平移 -length/2，因此世界坐标 = point(along, y, across)。
   */
  function updateConveyorPose(): void {
    const frame = getConveyorFrame(cell)
    conveyor.position.set(frame.pivot[0], frame.pivot[1], frame.pivot[2])
    conveyor.rotation.y = frame.yawRad
  }

  function updateStaticLabelAnchors(): void {
    // 传送带标签挂在世界标签层：用带局部 along/across + frame.point 换算世界坐标，随 yaw 绕 pivot 旋转。
    const frame = getConveyorFrame(cell)
    const conveyorAnchor = frame.point(conveyorRig.labelAlong, conveyorRig.labelY, conveyorRig.labelAcross)
    conveyorLabel.position.set(conveyorAnchor[0], conveyorAnchor[1], conveyorAnchor[2])
    const marker = targetMarkerWorld([target.position.x, target.position.y, target.position.z], targetSupportHalfHeight)
    targetLabel.position.set(marker.label[0], marker.label[1], marker.label[2])
  }

  function updateObstacleLabelAnchors(): void {
    for (const asset of currentAssets) {
      if (asset.category !== 'obstacle') continue
      const sprite = obstacleLabels.get(asset.id)
      if (!sprite) continue
      const anchor = obstacleLabelAnchor(asset.position, asset.quaternion, assetDefinition(asset.kind).dims)
      sprite.position.set(anchor[0], anchor[1], anchor[2])
    }
  }

  function applyLabelVisibility(): void {
    const vis = objectVisibility
    // 目标标签始终可见（除非目标本身被隐藏）；容器计数牌是网格，不在此处控制。
    targetLabel.visible = targetPoseReady && (vis.target ?? true)
    conveyorLabel.visible = labelsVisible && (vis.conveyor ?? true)
    workAreaLabel.visible = labelsVisible && (vis.workArea ?? true)
    for (const [id, sprite] of obstacleLabels) {
      sprite.visible = labelsVisible && (vis[id] ?? true)
    }
  }

  function applyObjectVisibility(): void {
    const vis = objectVisibility
    workbench.visible = vis.workbench ?? true
    bin.visible = vis.bin ?? true
    conveyor.visible = vis.conveyor ?? true
    target.visible = targetPoseReady && (vis.target ?? true)
    workArea.visible = vis.workArea ?? true
    for (const [id, group] of assetGroups) group.visible = vis[id] ?? true
    applyLabelVisibility()
  }

  function rebuildAssets(assets: readonly AssetInstance[]): void {
    for (const sprite of obstacleLabels.values()) {
      labelRoot.remove(sprite)
      disposeNode(sprite)
    }
    obstacleLabels.clear()
    clearGroup(assetRoot)
    assetGroups.clear()
    for (const asset of assets) {
      const group = new Group()
      group.name = `${asset.category === 'workpiece' ? 'Workpiece' : 'Obstacle'} ${asset.code}`
      group.userData.selectableId = asset.id
      const definition = assetDefinition(asset.kind)
      if (asset.category === 'workpiece') {
        buildWorkpiece(group, m, definition)
      } else {
        buildObstacle(group, m, hazardMaterial, definition)
        // 障碍物标签只挂在世界标签层，不放进会翻转 / 倾斜的资产组。
        const label = createLabelSprite(materials, `${asset.code} / OBSTACLE`, {
          width: Math.max(0.32, Math.min(0.48, definition.dims[0] * 1.5)),
          role: 'labelMuted',
        })
        labelRoot.add(label)
        obstacleLabels.set(asset.id, label)
      }
      group.position.set(asset.position[0], asset.position[1], asset.position[2])
      group.quaternion.copy(quatFromTuple(asset.quaternion))
      group.visible = objectVisibility[asset.id] ?? true
      assetRoot.add(group)
      assetGroups.set(asset.id, group)
    }
    assetSignature = assets.map((asset) => `${asset.id}:${asset.kind}`).join('|')
  }

  function applyAssetPoses(assets: readonly AssetInstance[]): void {
    currentAssets = assets
    const signature = assets.map((asset) => `${asset.id}:${asset.kind}`).join('|')
    if (signature !== assetSignature) rebuildAssets(assets)
    for (const asset of assets) {
      const group = assetGroups.get(asset.id)
      if (!group) continue
      group.position.set(asset.position[0], asset.position[1], asset.position[2])
      group.quaternion.copy(quatFromTuple(asset.quaternion))
      group.visible = objectVisibility[asset.id] ?? true
    }
    updateObstacleLabelAnchors()
    applyLabelVisibility()
  }

  ensureWorkbench()
  ensureWorkArea()
  updateConveyorPose()
  updateStaticLabelAnchors()
  applyObjectVisibility()

  return {
    root,
    groups: { workbench, bin, conveyor, target, workArea },
    update(elapsed: number): void {
      conveyorRig.beltTexture.offset.x = -((elapsed * 0.06) % 1)
      targetRig.update(elapsed)
      updateObstacleLabelAnchors()
    },
    setCell(nextCell: CellDefinition, assets: readonly AssetInstance[]): void {
      cell = nextCell
      // 料箱 / 传送带（含容器、计数牌）只更新 group 平移与绕 pivot 的 yaw，不重建几何。
      bin.position.set(cell.bin.position[0], cell.bin.position[1], cell.bin.position[2])
      updateConveyorPose()
      ensureWorkbench()
      ensureWorkArea()
      applyAssetPoses(assets)
      applyObjectVisibility()
      updateStaticLabelAnchors()
    },
    setAssets(assets: readonly AssetInstance[]): void {
      applyAssetPoses(assets)
    },
    setTargetPose(worldPosition: Vec3, _quaternion: Quat, supportHalfHeight: number): void {
      // 目标图标（圆环 / 箭头 / 标签）保持世界轴对齐：圆环中心 = 目标 XZ，不随目标偏航 / 倾斜旋转。
      target.position.set(worldPosition[0], worldPosition[1], worldPosition[2])
      targetSupportHalfHeight = Math.max(0, supportHalfHeight)
      targetPoseReady = true
      targetRig.setPose(targetSupportHalfHeight)
      target.visible = objectVisibility.target ?? true
      updateStaticLabelAnchors()
      applyLabelVisibility()
    },
    setLabelsVisible(visible: boolean): void {
      labelsVisible = visible
      applyLabelVisibility()
    },
    setObjectVisibility(visibility: Record<string, boolean>): void {
      objectVisibility = { ...visibility }
      applyObjectVisibility()
    },
    setContainerCount(count: number): void {
      conveyorRig.countRig.setCount(count)
    },
    getAssetGroup(id: string): Group | undefined {
      return assetGroups.get(id)
    },
    dispose(): void {
      disposeNode(root)
      conveyorRig.beltTexture.dispose()
      conveyorRig.countRig.dispose()
      hazardTexture.dispose()
    },
  }
}

/* ------------------------------------------------------------------ 固定结构与标签 */

function buildWorkbench(group: Group, m: CellMaterials, cell: CellDefinition): void {
  const { centerX, topSize, thickness, topY } = cell.workbench
  const [topWidth, , topDepth] = topSize
  const slabCenterY = topY - thickness / 2
  group.add(roundedBox(topWidth, thickness, topDepth, 0.018, m.benchTop, [centerX, slabCenterY, 0]))
  group.add(roundedBox(topWidth - 0.12, 0.036, topDepth - 0.14, 0.01, m.benchFrame, [centerX, slabCenterY - thickness / 2 - 0.018, 0]))

  group.add(roundedBox(topWidth - 0.01, 0.024, 0.022, 0.006, m.benchEdge, [centerX, topY - 0.033, topDepth / 2 + 0.002]))
  group.add(roundedBox(0.26, 0.014, 0.025, 0.004, m.accent, [centerX - 1.02, topY - 0.032, topDepth / 2 + 0.005]))
  for (const x of [centerX - topWidth / 2 + 0.1, centerX + topWidth / 2 - 0.1]) {
    for (const z of [-topDepth / 2 + 0.09, topDepth / 2 - 0.09]) {
      group.add(cylinderY(0.012, 0.012, 0.007, m.steel, [x, topY + 0.003, z], 16))
    }
  }

  const legXs = [centerX - topWidth / 2 + 0.14, centerX, centerX + topWidth / 2 - 0.14]
  const legZs = [-topDepth / 2 + 0.13, topDepth / 2 - 0.13]
  for (const x of legXs) {
    for (const z of legZs) {
      group.add(roundedBox(0.074, 0.694, 0.074, 0.014, m.benchFrame, [x, 0.375, z]))
      group.add(roundedBox(0.13, 0.026, 0.13, 0.007, m.joint, [x, 0.015, z]))
      group.add(cylinderY(0.026, 0.026, 0.03, m.steel, [x, 0.042, z], 20))
      group.add(box(0.006, 0.48, 0.006, m.benchEdge, [x + 0.039, 0.37, z + 0.039]))
    }
  }
  for (const z of legZs) {
    group.add(roundedBox(topWidth - 0.25, 0.045, 0.045, 0.008, m.benchFrame, [centerX, 0.19, z]))
    group.add(roundedBox(topWidth - 0.25, 0.04, 0.04, 0.008, m.benchFrame, [centerX, 0.63, z]))
  }
  for (const x of [legXs[0], legXs[2]]) {
    group.add(roundedBox(0.045, 0.04, topDepth - 0.25, 0.008, m.benchFrame, [x, 0.63, 0]))
    group.add(roundedBox(0.04, 0.045, topDepth - 0.25, 0.008, m.benchFrame, [x, 0.19, 0]))
  }

  const cabinetX = 0.73
  group.add(roundedBox(0.76, 0.48, 0.56, 0.022, m.benchFrame, [cabinetX, 0.495, 0.02]))
  group.add(roundedBox(0.77, 0.022, 0.57, 0.008, m.benchTop, [cabinetX, 0.745, 0.02]))
  for (let index = 0; index < 3; index += 1) {
    const y = 0.64 - index * 0.15
    group.add(roundedBox(0.7, 0.128, 0.022, 0.008, m.benchTop, [cabinetX, y, 0.303]))
    group.add(roundedBox(0.2, 0.018, 0.018, 0.005, m.steel, [cabinetX, y + 0.027, 0.326]))
    group.add(cylinderY(0.007, 0.007, 0.012, m.accent, [cabinetX - 0.28, y + 0.035, 0.32], 12))
  }

  const pedestalX = cell.robotBase[0]
  const pedestalZ = cell.robotBase[2]
  const baseY = topY
  const targetTop = cell.robotBase[1]
  group.add(roundedBox(0.43, 0.024, 0.43, 0.009, m.benchFrame, [pedestalX, baseY + 0.012, pedestalZ]))
  group.add(roundedBox(0.25, targetTop - baseY - 0.048, 0.25, 0.024, m.benchFrame, [pedestalX, (baseY + 0.024 + targetTop - 0.022) / 2, pedestalZ]))
  group.add(roundedBox(0.4, 0.024, 0.4, 0.008, m.benchEdge, [pedestalX, targetTop - 0.012, pedestalZ]))
  group.add(roundedBox(0.14, 0.012, 0.008, 0.003, m.accent, [pedestalX, baseY + 0.1, pedestalZ + 0.13]))
  for (const side of [-1, 1]) {
    group.add(roundedBox(0.012, 0.09, 0.1, 0.004, m.joint, [pedestalX + side * 0.126, baseY + 0.09, pedestalZ]))
  }
  // 阴影 pass 优化：螺栓 / 细饰条 / 薄包边等微小件不投影，主体结构（台面、支腿、柜体）保留。
  pruneSmallShadowCasters(group)
}

function buildBin(group: Group, m: CellMaterials, cell: CellDefinition): void {
  const [outerWidth, height, outerDepth] = cell.bin.outer
  const wall = cell.bin.wall
  const floor = cell.bin.floor
  group.position.set(cell.bin.position[0], cell.bin.position[1], cell.bin.position[2])

  // 阴影修复核心：底板顶面下移 2 mm，内衬顶面 = 箱底（floor），两者不再共面 → 内底不再出现 z-fighting 横条纹 / 闪烁。
  // 侧壁同样从底板顶面起，避免与底板外侧面共面。
  const layers = binFloorLayers(floor, height)
  const baseTop = layers.baseTop
  const baseHeight = Math.max(0.004, layers.baseHeight)
  group.add(roundedBox(outerWidth, baseHeight, outerDepth, 0.007, m.joint, [0, baseHeight / 2, 0]))

  // 内衬顶面 = 碰撞体 / 工件静止高度使用的 floor；向下伸入底板 4 mm 以遮住接缝。
  const linerHeight = layers.linerHeight
  group.add(
    roundedBox(
      outerWidth - wall * 2 + 0.004,
      linerHeight,
      outerDepth - wall * 2 + 0.004,
      0.0015,
      m.binInside,
      [0, floor - linerHeight / 2, 0],
      false,
      true,
    ),
  )

  const wallHeight = layers.wallHeight
  const wallCenterY = baseTop + wallHeight / 2
  for (const side of [-1, 1]) {
    group.add(roundedBox(outerWidth, wallHeight, wall, 0.0035, m.bin, [0, wallCenterY, side * (outerDepth / 2 - wall / 2)]))
    group.add(roundedBox(outerWidth + 0.008, 0.007, wall + 0.012, 0.003, m.benchEdge, [0, height - 0.002, side * (outerDepth / 2 - wall / 2)]))
    group.add(roundedBox(wall, wallHeight, outerDepth - wall * 2, 0.0035, m.bin, [side * (outerWidth / 2 - wall / 2), wallCenterY, 0]))
    group.add(roundedBox(wall + 0.012, 0.007, outerDepth - wall * 2 + 0.008, 0.003, m.benchEdge, [side * (outerWidth / 2 - wall / 2), height - 0.002, 0]))
    group.add(roundedBox(0.018, 0.025, 0.118, 0.007, m.joint, [side * (outerWidth / 2 + 0.006), height * 0.58, 0]))
    group.add(box(0.004, 0.008, 0.07, m.accent, [side * (outerWidth / 2 + 0.017), height * 0.58, 0]))
    for (const z of [-outerDepth / 2 + 0.045, outerDepth / 2 - 0.045]) {
      group.add(roundedBox(0.022, 0.03, 0.02, 0.005, m.benchEdge, [side * (outerWidth / 2 - wall / 2), height + 0.008, z]))
    }
  }
  // 箱底中心十字提示：悬浮在衬板上方约 1.4 mm，不参与深度写入，避免与内底共面。
  const crossA = box(0.12, 0.001, 0.003, m.targetSoft, [0, floor + 0.0014, 0], false, false)
  const crossB = box(0.003, 0.001, 0.12, m.targetSoft, [0, floor + 0.0014, 0], false, false)
  group.add(crossA, crossB)
  pruneSmallShadowCasters(group)
}

interface ConveyorRig {
  beltTexture: CanvasTexture
  countRig: ContainerCountTexture
  /** `C-01 / OUTFEED` 标签的带局部坐标：along 从带起点、across 相对带中心线（m）。 */
  labelAlong: number
  labelAcross: number
  labelY: number
}

function buildConveyor(
  group: Group,
  m: CellMaterials,
  materials: SceneMaterials,
  cell: CellDefinition,
): ConveyorRig {
  const frame = getConveyorFrame(cell)
  const { length, width, beltTopY } = frame
  const centerX = length / 2

  // beltFrame 保留旧局部坐标（x 从带起点 0 到带末端 length），只整体平移 -length/2：
  // conveyor 组原点位于 pivot，绕 Y 旋转 yaw 后，旧局部 x 恰好映射到 point(along, y, across)。
  const beltFrame = new Group()
  beltFrame.name = 'Conveyor belt frame'
  beltFrame.position.x = -length / 2
  group.add(beltFrame)

  const railZ = width / 2 - 0.02
  const beltWidth = width - 0.075
  const beltThickness = 0.026
  const beltCenterY = beltTopY - beltThickness / 2
  const railHeight = 0.094
  const railCenterY = beltTopY + 0.02 - railHeight / 2

  const beltTexture = createBeltTexture(materials)
  const beltMaterial = materials.standard('white', {
    map: beltTexture,
    metalness: 0.08,
    roughness: 0.84,
  })
  beltFrame.add(box(length - 0.04, beltThickness, beltWidth, beltMaterial, [centerX, beltCenterY, 0], false, true))

  for (const side of [-1, 1]) {
    beltFrame.add(roundedBox(length + 0.06, railHeight, 0.04, 0.012, m.benchEdge, [centerX, railCenterY, side * railZ]))
    beltFrame.add(box(length - 0.16, 0.007, 0.004, m.accent, [centerX, beltTopY - 0.013, side * (railZ + 0.022)]))
    beltFrame.add(roundedBox(length - 0.12, 0.008, 0.008, 0.003, m.joint, [centerX, beltTopY + 0.016, side * (railZ + 0.022)]))
    for (const x of [0.11, length - 0.11]) {
      beltFrame.add(cylinderY(0.008, 0.008, 0.007, m.steel, [x, beltTopY + 0.022, side * railZ], 12))
    }
    for (const x of [0.13, centerX, length - 0.13]) {
      beltFrame.add(roundedBox(0.085, 0.022, 0.07, 0.007, m.joint, [x, 0.791, side * railZ]))
    }
  }

  for (const x of [0.025, length - 0.025]) {
    beltFrame.add(cylinderAlong(0.046, 0.046, width - 0.09, 'z', m.steel, [x, beltTopY - 0.046, 0]))
  }
  for (const x of [centerX - 0.42, centerX, centerX + 0.42]) {
    beltFrame.add(box(0.04, 0.022, beltWidth, m.benchFrame, [x, beltTopY - 0.057, 0]))
  }

  // 驱动 / 张紧单元移到容器之前的带侧，避免与末端收集容器穿插。
  const driveX = length - 0.28
  const driveZ = -railZ - 0.075
  beltFrame.add(roundedBox(0.13, 0.14, 0.115, 0.016, m.joint, [driveX, 0.838, driveZ]))
  beltFrame.add(cylinderAlong(0.056, 0.056, 0.105, 'z', m.steel, [driveX, 0.838, driveZ - 0.07]))
  beltFrame.add(cylinderAlong(0.024, 0.024, 0.016, 'z', m.accent, [driveX, 0.838, driveZ - 0.13], 24))
  for (const x of [driveX - 0.035, driveX + 0.035]) {
    beltFrame.add(roundedBox(0.012, 0.11, 0.07, 0.006, m.benchFrame, [x, 0.836, driveZ - 0.005]))
  }
  beltFrame.add(
    cableTube(
      [
        [driveX, 0.897, driveZ - 0.03],
        [driveX + 0.08, 0.916, driveZ + 0.01],
        [driveX + 0.22, 0.92, -railZ - 0.027],
      ],
      0.008,
      m.rubber,
    ),
  )

  const container = buildConveyorContainer(beltFrame, m, materials, cell)
  pruneSmallShadowCasters(group)
  return {
    beltTexture,
    countRig: container.countRig,
    labelAlong: centerX + 0.34,
    labelAcross: -0.05,
    labelY: 1.0,
  }
}

/**
 * 传送带末端固定收集容器：尺寸 / 位置来自 `getConveyorContainerLayout(cell)`，
 * 属于 beltFrame（随传送带平移 / 绕 pivot 旋转）；容器局部 +Z 外表面嵌 `OUT NN` 计数牌。
 * 几何均用带局部坐标（带起点 x=0、带中心线 z=0）构建，yaw 由外层 conveyor 组旋转。
 */
function buildConveyorContainer(
  group: Group,
  m: CellMaterials,
  materials: SceneMaterials,
  cell: CellDefinition,
): { countRig: ContainerCountTexture } {
  const layout = getConveyorContainerLayout(cell)
  const plateLayout = containerCountPlateLayout(cell)
  const frame = getConveyorFrame(cell)
  // center / plate.center 是世界坐标；用 frame.toLocal 逆变换回带局部坐标，yaw≠0 时也不会错位。
  const centerLocal = frame.toLocal(layout.center[0], layout.center[2])
  const plateLocal = frame.toLocal(plateLayout.center[0], plateLayout.center[2])
  const centerX = centerLocal.along
  const baseY = layout.baseY
  const [length, height, width] = layout.size
  const wall = layout.wall
  const topY = baseY + height

  // 底座 + 内底衬板。
  group.add(roundedBox(length + 0.028, 0.024, width + 0.028, 0.008, m.benchFrame, [centerX, baseY + 0.012, 0]))
  group.add(
    roundedBox(length - wall * 2 + 0.004, 0.012, width - wall * 2 + 0.004, 0.003, m.binInside, [centerX, baseY + 0.03, 0], false, true),
  )

  // 前 / 后 / 右三面外壁 + 左侧入口低挡边（入口在带面高度之上敞开，承接皮带末端）。
  for (const side of [-1, 1]) {
    group.add(roundedBox(length, height, wall, 0.004, m.bin, [centerX, baseY + height / 2, side * (width / 2 - wall / 2)]))
  }
  group.add(roundedBox(wall, height, width - wall * 2, 0.004, m.bin, [centerX + length / 2 - wall / 2, baseY + height / 2, 0]))
  group.add(roundedBox(wall, 0.06, width - wall * 2, 0.004, m.bin, [centerX - length / 2 + wall / 2, baseY + 0.03, 0]))

  // 内衬面板：让料斗内部有层次，不会直接看到外壁背面。
  const innerHeight = height - 0.075
  const innerCenterY = baseY + 0.036 + innerHeight / 2
  for (const side of [-1, 1]) {
    group.add(
      box(
        length - wall * 2 - 0.01,
        innerHeight,
        0.004,
        m.binInside,
        [centerX, innerCenterY, side * (width / 2 - wall - 0.004)],
        false,
        true,
      ),
    )
  }
  group.add(
    box(
      0.004,
      innerHeight,
      width - wall * 2 - 0.01,
      m.binInside,
      [centerX + length / 2 - wall - 0.004, innerCenterY, 0],
      false,
      true,
    ),
  )

  // 四角立柱。
  const postHalf = CONTAINER_CORNER_POST_SIZE / 2
  // 外凸 2 mm：外侧面严格位于 wall 外侧，避免与 bin 外壁共面产生 Z-fighting 闪点。
  const postInset = postHalf - CONTAINER_CORNER_POST_PROUD
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      group.add(
        roundedBox(
          CONTAINER_CORNER_POST_SIZE,
          height + 0.016,
          CONTAINER_CORNER_POST_SIZE,
          0.005,
          m.joint,
          [centerX + sx * (length / 2 - postInset), baseY + (height + 0.016) / 2, sz * (width / 2 - postInset)],
        ),
      )
    }
  }

  // 顶部包边与入口挡板（挡板悬在入口上方，不遮挡计数牌）。
  for (const side of [-1, 1]) {
    group.add(roundedBox(length + 0.024, 0.014, 0.03, 0.005, m.benchEdge, [centerX, topY + 0.003, side * (width / 2 - 0.014)]))
  }
  group.add(roundedBox(0.03, 0.014, width + 0.024, 0.005, m.benchEdge, [centerX + length / 2 - 0.014, topY + 0.003, 0]))
  group.add(roundedBox(0.07, 0.014, width - 0.05, 0.005, m.benchEdge, [centerX - length / 2 - 0.015, topY + 0.003, 0]))

  // +Z 外表面计数牌：深色底板 + `OUT NN` 画布贴图平面（始终可见，不随标签显隐）。
  const countRig = createContainerCountTexture(materials, 0)
  const countMaterial = materials.basic('white', { map: countRig.texture, toneMapped: false })
  // 计数牌在带局部系中的位置（along, y, across）；随 beltFrame 绕 pivot 旋转，yaw≠0 仍贴在容器局部 +Z 外壁。
  const plateLocalX = plateLocal.along
  const plateY = baseY + height * CONTAINER_COUNT_PLATE.heightRatio
  const plateLocalZ = plateLocal.across
  group.add(roundedBox(plateLayout.width + 0.012, plateLayout.height + 0.017, 0.008, 0.004, m.joint, [plateLocalX, plateY, plateLocalZ - 0.0046]))
  const plate = mesh(
    new PlaneGeometry(plateLayout.width, plateLayout.height),
    countMaterial,
    [plateLocalX, plateY, plateLocalZ],
    [0, 0, 0],
    false,
    false,
  )
  plate.name = 'Container count plate'
  // 计数牌不叠加选中外壳，保证选中传送带时数字仍清晰可读。
  plate.userData.skipSelectionOverlay = true
  group.add(plate)

  return { countRig }
}

function buildWorkpiece(group: Group, m: CellMaterials, definition: AssetDefinition): void {
  const [w, h, d] = definition.dims
  const body =
    definition.tone === 'alt' ? m.workpieceAlt : definition.tone === 'warm' ? m.workpieceWarm : m.workpiece

  if (definition.shape === 'cylinder') {
    const radius = (w / 2) * 0.96
    group.add(cylinderY(radius, radius, h * 0.97, body, [0, 0, 0], 36))
    group.add(torusAlong(radius * 0.97, 0.0025, 'y', m.joint, [0, h * 0.475, 0], 8, 36))
    group.add(cylinderY(radius * 0.38, radius * 0.38, 0.003, m.joint, [0, h * 0.488, 0], 24))
    group.add(box(w * 0.46, 0.0016, d * 0.09, m.accent, [0, h * 0.492, 0], false, false))
    group.add(box(w * 0.09, 0.0016, d * 0.46, m.accent, [0, h * 0.492, 0], false, false))
  } else if (definition.shape === 'prism') {
    const points: Array<[number, number]> = [
      [-w * 0.46, -h * 0.46],
      [w * 0.46, -h * 0.46],
      [0, h * 0.46],
    ]
    group.add(extrudeProfile(points, d * 0.9, 0.0015, body))
    group.add(box(w * 0.11, h * 0.36, 0.003, m.accent, [0, -h * 0.15, d * 0.453], false, false))
    group.add(box(w * 0.24, 0.002, 0.003, m.joint, [0, -h * 0.28, d * 0.454], false, false))
  } else {
    const radius = Math.min(0.0065, Math.min(w, h, d) * 0.18)
    group.add(roundedBox(w * 0.96, h * 0.96, d * 0.96, radius, body, [0, 0, 0]))
    const topY = h * 0.48
    const plateW = Math.min(w * 0.38, 0.042)
    const plateD = Math.min(d * 0.38, 0.025)
    group.add(roundedBox(plateW, 0.0022, plateD, 0.001, m.joint, [0, topY + 0.001, 0], false, false))
    group.add(box(w * 0.28, 0.0018, Math.max(0.003, d * 0.055), m.accent, [0, topY + 0.0026, 0], false, false))
    group.add(box(Math.max(0.003, w * 0.055), 0.0018, d * 0.24, m.accent, [0, topY + 0.0026, 0], false, false))
    group.add(box(w * 0.2, Math.max(0.003, h * 0.1), 0.002, m.accent, [0, -h * 0.05, d * 0.481], false, false))
  }
  pruneSmallShadowCasters(group)
}

function buildObstacle(
  group: Group,
  m: CellMaterials,
  hazardMaterial: MeshStandardMaterial,
  definition: AssetDefinition,
): void {
  const [w, h, d] = definition.dims
  const baseH = Math.min(0.022, h * 0.16)
  const capH = Math.min(0.018, h * 0.09)
  const bandH = Math.min(0.042, h * 0.22)
  const bodyH = Math.max(0.01, h - baseH - capH)
  const bodyBottom = -h / 2 + baseH

  group.add(roundedBox(w, baseH, d, Math.min(0.006, baseH / 3), m.joint, [0, -h / 2 + baseH / 2, 0]))
  group.add(
    roundedBox(w - 0.012, bodyH, d - 0.012, Math.min(0.014, Math.min(w, d) * 0.08), m.obstacle, [0, bodyBottom + bodyH / 2, 0]),
  )
  const bandY = h / 2 - capH - bandH / 2
  group.add(roundedBox(w - 0.001, bandH, d - 0.001, 0.003, hazardMaterial, [0, bandY, 0]))
  group.add(roundedBox(w - 0.018, capH, d - 0.018, 0.004, m.benchEdge, [0, h / 2 - capH / 2, 0]))
  if (w > 0.16 && d > 0.07) {
    for (const sx of [-1, 1]) {
      for (const sz of [-1, 1]) {
        group.add(
          roundedBox(
            0.016,
            0.012,
            Math.min(0.01, d * 0.12),
            0.003,
            m.steel,
            [sx * (w / 2 - 0.028), h / 2 - capH - 0.004, sz * (d / 2 - 0.004)],
          ),
        )
      }
    }
  }
  pruneSmallShadowCasters(group)
}

interface TargetRig {
  setPose(supportHalfHeight: number): void
  update(elapsed: number): void
}

/**
 * 目标图标（参考反馈图二）：内环 + 分段外环 + 四向刻度落在目标 XZ（局部 0,0），
 * 圆环上方的细竖杆（底端悬空、与环心留 5 cm）顶端是一枚缓慢自转的金色菱形信标
 * （八面体，约 5.6 cm 宽 × 7.2 cm 高，较上一版缩小约 10%）。
 * 整个图标不继承目标偏航 / 倾斜；信标与竖杆使用独立材质，按 0.2–1.0 透明度持续闪烁。
 * 不再使用粗大锥形箭头。
 */
function buildTarget(group: Group, m: CellMaterials, materials: SceneMaterials): TargetRig {
  const pulse = new Group()
  pulse.name = 'Target ring'
  group.add(pulse)

  // 内环：细金色实环。
  pulse.add(mesh(new RingGeometry(0.0695, 0.074, 72), m.targetBasic, [0, 0.002, 0], [-Math.PI / 2, 0, 0], false, false))
  // 分段外环：四段圆弧，缺口正好留给四向刻度。
  for (let index = 0; index < 4; index += 1) {
    const arc = Math.PI / 2 - 0.44
    const start = index * (Math.PI / 2) + 0.22
    pulse.add(mesh(new RingGeometry(0.0835, 0.089, 20, 1, start, arc), m.targetSoft, [0, 0.002, 0], [-Math.PI / 2, 0, 0], false, false))
  }
  // 最外圈细轨道，收住分段环与四向刻度。
  pulse.add(mesh(new RingGeometry(0.094, 0.096, 72), m.targetSoft, [0, 0.001, 0], [-Math.PI / 2, 0, 0], false, false))
  // 四向刻度：沿 ±X / ±Z 的径向短划，中心落在 0.102 m 处。
  for (const [dx, dz, widthX, widthZ] of [
    [1, 0, 0.016, 0.0036],
    [-1, 0, 0.016, 0.0036],
    [0, 1, 0.0036, 0.016],
    [0, -1, 0.0036, 0.016],
  ] as const) {
    pulse.add(box(widthX, 0.002, widthZ, m.targetBasic, [dx * 0.102, 0.003, dz * 0.102], false, false))
  }

  // 独立闪烁材质：只读取 --scene-target；信标与竖杆共享透明度，圆环继续使用共享的 m.targetBasic / m.targetSoft。
  const beaconMaterial = materials.basic('target', {
    transparent: true,
    opacity: TARGET_ARROW_MAX_OPACITY,
    depthWrite: false,
    side: DoubleSide,
    toneMapped: false,
  })

  // 细竖杆：底端悬在圆环中心上方（留出 TARGET_STEM_BOTTOM_CLEARANCE），顶端连到菱形底端；
  // 单位高度圆柱在 setPose 里按支持半高 scale.y，随环心上下移动。不再带落地轴座。
  const stem = mesh(
    new CylinderGeometry(TARGET_STEM_RADIUS, TARGET_STEM_RADIUS * 1.25, 1, 14),
    beaconMaterial,
    [0, 0, 0],
    [0, 0, 0],
    false,
    false,
  )
  stem.name = 'Target stem'
  stem.userData.skipSelectionOverlay = true
  stem.renderOrder = 2
  // 竖杆不跟圆环一起缩放：缩放脉动不会在杆顶与菱形底端之间拉出缝隙。
  group.add(stem)

  // 菱形信标：八面体沿 Y 拉伸成菱形，中心 = layout.arrow；绕 Y 自转。
  const beacon = new Group()
  beacon.name = 'Target beacon'
  group.add(beacon)
  const diamondGeometry = new OctahedronGeometry(TARGET_BEACON_RADIUS, 0)
  diamondGeometry.scale(1, TARGET_BEACON_HALF_HEIGHT / TARGET_BEACON_RADIUS, 1)
  const diamond = mesh(diamondGeometry, beaconMaterial, [0, 0, 0], [0, Math.PI / 4, 0], false, false)
  diamond.name = 'Target beacon diamond'
  diamond.userData.skipSelectionOverlay = true
  diamond.renderOrder = 2
  beacon.add(diamond)
  pruneSmallShadowCasters(group)

  return {
    setPose(supportHalfHeight: number): void {
      const layout = targetMarkerLayout(supportHalfHeight)
      pulse.position.y = layout.ringY
      beacon.position.set(layout.arrow[0], layout.arrow[1], layout.arrow[2])
      // 竖杆：底端 = 环心上方 5 cm（与底部留空），顶端 = 菱形底端（arrowTipY）；随支持半高伸缩。
      const stemBottom = layout.stemBottomY
      const stemHeight = Math.max(0.02, layout.arrowTipY - stemBottom)
      stem.scale.y = stemHeight
      stem.position.y = stemBottom + stemHeight / 2
    },
    update(elapsed: number): void {
      const scale = 1 + 0.035 * Math.sin(elapsed * 2.4)
      pulse.scale.setScalar(scale)
      beacon.rotation.y = elapsed * 0.85
      beaconMaterial.opacity = targetArrowOpacity(elapsed)
    },
  }
}

function buildWorkArea(group: Group, m: CellMaterials, cell: CellDefinition): void {
  const { minX, maxX, minZ, maxZ } = cell.workArea
  const centerX = (minX + maxX) / 2
  const centerZ = (minZ + maxZ) / 2
  const width = maxX - minX
  const depth = maxZ - minZ

  const fill = mesh(new PlaneGeometry(width - 0.05, depth - 0.05), m.areaFill, [centerX, 0.001, centerZ], [-Math.PI / 2, 0, 0], false, false)
  fill.renderOrder = 0
  group.add(fill)

  group.add(box(width, 0.0015, 0.008, m.areaLine, [centerX, 0.006, minZ], false, false))
  group.add(box(width, 0.0015, 0.008, m.areaLine, [centerX, 0.006, maxZ], false, false))
  group.add(box(0.008, 0.0015, depth, m.areaLine, [minX, 0.006, centerZ], false, false))
  group.add(box(0.008, 0.0015, depth, m.areaLine, [maxX, 0.006, centerZ], false, false))

  const bracketLength = 0.3
  const bracketThickness = 0.03
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const cornerX = sx > 0 ? maxX : minX
      const cornerZ = sz > 0 ? maxZ : minZ
      group.add(box(bracketLength, 0.002, bracketThickness, m.areaLine, [cornerX - sx * bracketLength / 2, 0.008, cornerZ - sz * bracketThickness / 2], false, false))
      group.add(box(bracketThickness, 0.002, bracketLength, m.areaLine, [cornerX - sx * bracketThickness / 2, 0.008, cornerZ - sz * bracketLength / 2], false, false))
    }
  }
  for (let x = minX + 0.4; x < maxX - 0.2; x += 0.4) {
    group.add(box(0.007, 0.0015, 0.045, m.targetSoft, [x, 0.006, minZ + 0.035], false, false))
    group.add(box(0.007, 0.0015, 0.045, m.targetSoft, [x, 0.006, maxZ - 0.035], false, false))
  }
  for (let z = minZ + 0.35; z < maxZ - 0.2; z += 0.4) {
    group.add(box(0.045, 0.0015, 0.007, m.targetSoft, [minX + 0.035, 0.006, z], false, false))
    group.add(box(0.045, 0.0015, 0.007, m.targetSoft, [maxX - 0.035, 0.006, z], false, false))
  }
  pruneSmallShadowCasters(group)
}
