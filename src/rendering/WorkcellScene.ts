import {
  ACESFilmicToneMapping,
  BufferGeometry,
  Color,
  DirectionalLight,
  Float32BufferAttribute,
  Group,
  GridHelper,
  HemisphereLight,
  LineBasicMaterial,
  LineSegments,
  Mesh,
  MeshBasicMaterial,
  OctahedronGeometry,
  PCFShadowMap,
  PerspectiveCamera,
  PlaneGeometry,
  PMREMGenerator,
  Points,
  PointsMaterial,
  Quaternion,
  Raycaster,
  Scene,
  SphereGeometry,
  SRGBColorSpace,
  Vector2,
  Vector3,
  WebGLRenderer,
  type Object3D,
} from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import { Line2 } from 'three/addons/lines/Line2.js'
import { LineGeometry } from 'three/addons/lines/LineGeometry.js'
import { LineMaterial } from 'three/addons/lines/LineMaterial.js'
import { MAX_WORKBENCH_WIDTH, MIN_WORKBENCH_WIDTH, type AssetInstance } from '../domain/assets'
import { getConveyorFrame, type CellDefinition } from '../domain/cell'
import { degToRad, type Quat, type Vec3 } from '../domain/math'
import { AXIS_6R, type RobotDefinition } from '../domain/robot'
import { SceneMaterials } from './sceneMaterials'
import { resolveScenePalette, type ScenePalette, type ThemeName } from './palette'
import { mesh, pruneSmallShadowCasters } from './primitives'
import { createRobotRig, type RobotRig } from './robotRig'
import { createWorkcellObjects, type WorkcellObjects } from './workcellObjects'

export type CameraView = 'iso' | 'front' | 'top'
/** 与 `simulation/manipulation.ts` 的 RotateAxis 结构一致（此处独立声明以避免渲染层依赖仿真模块）。 */
export type RotateAxis = 'yaw' | 'pitch' | 'roll'

export interface SceneRay {
  origin: Vec3
  direction: Vec3
  /** 按住 Shift 时忽略表面吸附，在当前释放高度自由摆放，交给物理引擎决定落地 / 倾倒。 */
  freeLift?: boolean
}

export interface WorkcellSceneCallbacks {
  onSelect?(id: string | null): void
  onDragStart?(id: string, ray: SceneRay): void
  onDragMove?(ray: SceneRay): void
  onDragEnd?(): void
  /** 选中资产 / 目标后，滚轮（Shift=roll）按 ±15° 步进触发；传送带 ±90° 且只允许 yaw；目标只允许 yaw。 */
  onRotate?(axis: RotateAxis, deltaDeg: number): void
  /**
   * 舞台右键菜单：仅在“未发生右键拖拽”时触发。
   * 命中资产 / 传送带时优先回传命中 id（必要时先 onSelect）；否则回退到当前选中的可操作对象。
   * x / y 为视口坐标（event.clientX / clientY），供 fixed 定位的菜单使用。
   */
  onContextMenu?(payload: { id: string; x: number; y: number }): void
}

export interface WorkcellSceneOptions {
  theme: ThemeName
  robot?: RobotDefinition
  cell: CellDefinition
  assets: readonly AssetInstance[]
  visibility: Record<string, boolean>
  selectionId?: string | null
  selectionInvalid?: boolean
  movableIds?: readonly string[]
  labelsVisible?: boolean
  containerCount?: number
  trajectoryWorldPoints?: Vec3[]
  /** 固定种子工作空间点云（世界坐标）；空数组时不显示。 */
  workspaceWorldPoints?: Vec3[]
  workspaceVisible?: boolean
  /** 当前结构化事件的相关对象 ID（源对象 × 目标对象），用于在场景中叠加高亮。 */
  eventHighlightIds?: readonly string[]
  /** 部分候选的已生成未验证段使用中性色；正常轨迹使用主题轨迹色。 */
  trajectoryTone?: 'normal' | 'unvalidated'
  /** V2.0 中断标记：橙色最后有效姿态、红色失败目标（均为世界坐标）。 */
  diagnosticMarkers?: DiagnosticMarkers | null
  /** V2.0-4 示教点标记（世界坐标；选中高亮；可点击选回列表）。 */
  teachPointMarkers?: readonly TeachPointMarker[] | null
  /** V2.0-2C 位姿预览：黄色目标坐标系 + 可选半透明候选姿态（世界坐标）。 */
  posePreview?: PosePreviewState | null
  callbacks?: WorkcellSceneCallbacks
}

export interface DiagnosticMarkers {
  lastValid?: Vec3 | null
  failedTarget?: Vec3 | null
}

export interface TeachPointMarker {
  id: string
  position: Vec3
  selected: boolean
}

export interface PosePreviewState {
  target: { position: Vec3; quaternion: Quat } | null
  candidate: { position: Vec3; quaternion: Quat } | null
}

export interface CameraPreset {
  position: Vec3
  target: Vec3
}

interface CameraTween {
  fromPosition: Vector3
  toPosition: Vector3
  fromTarget: Vector3
  toTarget: Vector3
  startedAt: number
  duration: number
  view: CameraView
}

/* ------------------------------------------------------------------ 导出契约：阴影 / 遮罩 / 滚轮 / 相机 */

/**
 * 阴影配置（静态契约，供 render-contract 校验）。
 *
 * 注意：three r187 已移除旧的 soft 阴影常量（`WebGLShadowMap.render` 会 warn 并回退到 `PCFShadowMap`）。
 * r187 的 `PCFShadowMap` 本身就是新的 Vogel-disk 软 PCF 实现，软边由 `shadow.radius` 控制，
 * 因此这里使用 `PCFShadowMap` + radius 2.5，而不是会触发移除警告的旧常量。
 */
export const SHADOW_CONFIG = {
  type: PCFShadowMap,
  autoUpdate: false,
  // 2048 + 软半径：约 4.3 mm / texel（1024 为 8.6 mm），移动中的容器 / 工件投影边缘抖动明显减轻。
  // 阴影贴图仍只在脏帧重绘（autoUpdate=false），静态场景不增加持续成本；bias / normalBias 保持经验值，无明显条纹 / 漏光。
  mapSize: 2048,
  bias: -0.0004,
  normalBias: 0.02,
  radius: 2.5,
  cameraBounds: 4.4,
  cameraNear: 0.5,
  cameraFar: 14,
} as const

/**
 * 动态规划 TCP 轨迹的屏幕线宽（屏幕像素）。
 * 旧的 LineBasicMaterial 在所有主流 WebGL 实现上都只画 1 px，linewidth 属性被忽略；
 * 现在用 Line2 / LineMaterial 真正绘制屏幕空间宽线：主线由 1 px 加粗 1 px 至 2 px。
 */
export const TRAJECTORY_LINE_WIDTH_PX = 2
/**
 * 轨迹深/浅色描边宽度（屏幕像素）。主线只为当前主题挑一种高饱和色，
 * 描边取与主线相反的明暗，保证同一根轨迹跨过亮色机体与暗色台面时都有一层可辨。
 */
export const TRAJECTORY_HALO_WIDTH_PX = 4

/** 选中机器人 / 夹爪 / 工作台 / 作业区不生成任何着色外壳；只有资产、目标、bin、conveyor 生成。 */
export const SELECTION_OVERLAY_EXCLUDED_IDS = ['robot', 'gripper', 'workbench', 'workArea'] as const

export function shouldShowSelectionOverlay(id: string | null): boolean {
  if (!id) return false
  return !(SELECTION_OVERLAY_EXCLUDED_IDS as readonly string[]).includes(id)
}

/** 碰撞源中可能出现的机械臂连杆 / 部件 ID；事件高亮时没有对应渲染实体则回落到整条机械臂。 */
export const ROBOT_EVENT_SOURCE_IDS: ReadonlySet<string> = new Set([
  'robot',
  'base',
  'turret',
  'shoulder',
  'upperArm',
  'forearm',
  'wrist',
  'wristRoll',
  'wristLink',
  'toolLink',
  'gripper',
])

/** 滚轮旋转步进（度）、累计阈值（像素当量）与空闲重置时间（ms）。 */
export const WHEEL_ROTATE_STEP_DEG = 15
/** 选中传送带时的滚轮步进（度）：一次一格即旋转 90°（四向吸附由 useWorkcell 完成）。 */
export const CONVEYOR_WHEEL_ROTATE_STEP_DEG = 90
export const WHEEL_ROTATE_THRESHOLD = 80
export const WHEEL_ROTATE_IDLE_MS = 220
/** 左键从“按下选中”进入“真正拖拽”的位移阈值（px）：单击选中不触发 onDragStart，避免场景变更。 */
export const DRAG_START_THRESHOLD_PX = 4
/** 右键拖拽超过该位移（px）视为平移相机，不弹出舞台菜单。 */
export const CONTEXT_MENU_DRAG_THRESHOLD_PX = 6

/** 按选中对象给出滚轮步进：传送带 90°，资产 / 目标 15°。 */
export function wheelRotateStepDeg(selectedId: string | null): number {
  return selectedId === 'conveyor' ? CONVEYOR_WHEEL_ROTATE_STEP_DEG : WHEEL_ROTATE_STEP_DEG
}

/**
 * 把 WheelEvent 的 delta 规范化为“向上滚为正”的像素当量。
 * deltaMode：0=pixel，1=line，2=page。
 */
export function normalizeWheelDelta(deltaY: number, deltaMode: number): number {
  const scale = deltaMode === 1 ? 32 : deltaMode === 2 ? 320 : 1
  const delta = -deltaY * scale
  return Number.isFinite(delta) ? delta : 0
}

/**
 * 小 delta 累计到阈值才发出一整步（±15°）：
 * - 方向翻转时丢弃旧方向的余量；
 * - 达到阈值后返回 steps=±1 并把累计器清零（一次事件最多一步，避免鼠标一格跳多步）。
 */
export function accumulateWheelRotation(
  accumulator: number,
  delta: number,
  threshold = WHEEL_ROTATE_THRESHOLD,
): { accumulator: number; steps: number } {
  if (!Number.isFinite(delta) || delta === 0) return { accumulator, steps: 0 }
  const direction = Math.sign(delta)
  const base = accumulator !== 0 && Math.sign(accumulator) !== direction ? 0 : accumulator
  const next = base + delta
  if (Math.abs(next) < Math.max(1e-6, threshold)) return { accumulator: next, steps: 0 }
  return { accumulator: 0, steps: direction }
}

/** 默认 yaw；Shift 为 roll；目标 / 传送带只允许 yaw（Shift 不改轴）。 */
export function rotateAxisForWheel(shiftKey: boolean, targetOnly: boolean, conveyorOnly = false): RotateAxis {
  return shiftKey && !targetOnly && !conveyorOnly ? 'roll' : 'yaw'
}

export const CAMERA_FOV = 35

/**
 * 空闲时的动画（目标箭头闪烁、皮带纹理）按约 15 fps 渲染，避免 60 fps 空转；
 * 任何状态变化 / 相机移动 / 播放 / 拖拽 / 沉降都会立即标脏并逐帧渲染。
 */
export const IDLE_RENDER_FPS = 15
export const IDLE_RENDER_INTERVAL_MS = 1000 / IDLE_RENDER_FPS

const ISO_TARGET: Vec3 = [0.1, 1.0, 0.04]
const ISO_DIRECTION: Vec3 = normalizeDirection([1.85, 1.22, 4.21])
const FRONT_TARGET: Vec3 = [0.18, 0.98, 0.04]
const FRONT_DIRECTION: Vec3 = normalizeDirection([0, 0.32, 4.61])
const TOP_TARGET: Vec3 = [0.22, 0.82, 0]
const TOP_DIRECTION: Vec3 = normalizeDirection([0, 0.9917, 0.1289])

function normalizeDirection(vector: Vec3): Vec3 {
  const length = Math.hypot(vector[0], vector[1], vector[2]) || 1
  return [vector[0] / length, vector[1] / length, vector[2] / length]
}

function roundVec(vector: Vec3, digits = 4): Vec3 {
  const factor = 10 ** digits
  return [Math.round(vector[0] * factor) / factor, Math.round(vector[1] * factor) / factor, Math.round(vector[2] * factor) / factor]
}

function offsetFromTarget(target: Vec3, direction: Vec3, distance: number): Vec3 {
  return roundVec([
    target[0] + direction[0] * distance,
    target[1] + direction[1] * distance,
    target[2] + direction[2] * distance,
  ])
}

/**
 * 相机预设随工作台 Z 向宽度（1.5–4.0 m）与画面宽高比动态适配：
 * - iso：默认 1.5 m 与旧版完全一致（距离 4.76 m，不显小）；加宽后线性拉远并补偿窄画面；
 * - top：默认保持原构图；2 m 以上按 4.0 m 全深（含作业区边界）拉远；
 * - front：加宽后拉远，避免近端台角超出画面。
 */
export function computeCameraPresets(workbenchWidth: number, aspect: number): Record<CameraView, CameraPreset> {
  const width = Math.min(
    MAX_WORKBENCH_WIDTH,
    Math.max(MIN_WORKBENCH_WIDTH, Number.isFinite(workbenchWidth) ? workbenchWidth : MIN_WORKBENCH_WIDTH),
  )
  const safeAspect = Math.max(0.6, Number.isFinite(aspect) ? aspect : 1.25)
  const extraWidth = Math.max(0, width - 1.5)
  const narrow = Math.max(0, 1.2 - safeAspect)
  const isoDistance = 4.76 + extraWidth * 0.78 + narrow * extraWidth * 1.6
  const frontDistance = 4.7 + extraWidth * 0.62 + narrow * 2.4
  const topBase = width <= 2 ? 4.5 : 4.5 + (width - 2) * 1.55
  const topDistance = topBase + Math.max(0, 1.08 - safeAspect) * 3
  return {
    iso: { target: [...ISO_TARGET] as Vec3, position: offsetFromTarget(ISO_TARGET, ISO_DIRECTION, isoDistance) },
    front: { target: [...FRONT_TARGET] as Vec3, position: offsetFromTarget(FRONT_TARGET, FRONT_DIRECTION, frontDistance) },
    top: { target: [...TOP_TARGET] as Vec3, position: offsetFromTarget(TOP_TARGET, TOP_DIRECTION, topDistance) },
  }
}

const CAMERA_TWEEN_MS = 560
const POINTER_ORBIT_THRESHOLD_PX = 8

function collectMeshes(root: Object3D, exclude?: Object3D): Mesh[] {
  const result: Mesh[] = []
  const visit = (object: Object3D): void => {
    if (exclude && object === exclude) return
    if (object instanceof Mesh && !object.userData.selectionOverlay) result.push(object)
    for (const child of object.children) visit(child)
  }
  visit(root)
  return result
}

/** 单独切换机械臂与夹爪的可见网格，避免父节点隐藏时连带吞掉夹爪。 */
function setMeshesVisible(root: Object3D, visible: boolean, exclude?: Object3D): void {
  for (const item of collectMeshes(root, exclude)) item.visible = visible
}

function structureKey(assets: readonly AssetInstance[]): string {
  return assets.map((asset) => `${asset.id}:${asset.kind}`).join('|')
}

function shadowNumber(value: number): string {
  if (!Number.isFinite(value)) return String(value)
  const rounded = Math.round(value * 1e6) / 1e6
  return Object.is(rounded, -0) ? '0' : String(rounded)
}

/**
 * 阴影脏检测签名：只包含真正影响阴影贴图内容的字段（固定结构布局 + 资产几何 / 位姿）。
 * - 拖动工件 / 障碍物（position / quaternion）、拖动料箱 / 传送带（pivot）、旋转传送带（yaw）、
 *   加宽台面（workbench topSize / workArea）都会改变签名 → setWorkcell / setAssets 标脏阴影；
 * - 同值重复 set（Vue 重渲染 / 回放同一状态）签名不变 → 不重绘阴影，静态帧稳定；
 * - 目标点不投影，其位置 / 朝向不计入签名（setTargetPose 不标脏阴影）。
 */
export function shadowSignature(cell: CellDefinition, assets: readonly AssetInstance[]): string {
  const frame = getConveyorFrame(cell)
  const layout = [
    cell.tableTopY,
    ...cell.robotBase,
    cell.workbench.centerX,
    ...cell.workbench.topSize,
    cell.workbench.thickness,
    cell.workbench.topY,
    ...cell.bin.position,
    ...cell.bin.outer,
    cell.bin.wall,
    cell.bin.floor,
    ...frame.pivot,
    frame.length,
    frame.width,
    frame.beltTopY,
    frame.yawDeg,
    ...frame.container.center,
    ...frame.container.size,
    frame.container.topY,
    frame.container.baseY,
    frame.container.wall,
    cell.workArea.minX,
    cell.workArea.maxX,
    cell.workArea.minZ,
    cell.workArea.maxZ,
  ]
    .map(shadowNumber)
    .join('|')
  const assetPart = assets
    .map(
      (asset) =>
        `${asset.id}:${asset.kind}:${asset.category}:${[...asset.position, ...asset.quaternion].map(shadowNumber).join(',')}`,
    )
    .join(';')
  return `${layout}#${assetPart}`
}

/**
 * 右键菜单目标解析：优先命中资产 / 传送带；否则回退到当前选中的可操作对象。
 * 目标 / 料箱 / 机械臂 / 工作台 / 作业区等不可操作对象不会成为菜单目标。
 */
export function resolveContextMenuTarget(
  hitId: string | null,
  selectedId: string | null,
  assets: readonly AssetInstance[],
): string | null {
  const actionable = (id: string | null): id is string =>
    id !== null && (id === 'conveyor' || assets.some((asset) => asset.id === id))
  if (actionable(hitId)) return hitId
  if (actionable(selectedId)) return selectedId
  return null
}

function visibilitySignature(visibility: Record<string, boolean>): string {
  return Object.keys(visibility)
    .sort()
    .map((key) => `${key}:${visibility[key] ? 1 : 0}`)
    .join('|')
}

function disposeRigGeometries(root: Object3D): void {
  root.traverse((object) => {
    const node = object as Object3D & { geometry?: { dispose(): void } }
    node.geometry?.dispose()
  })
}

/** 一根轨迹由主线 + 描边两条屏幕空间宽线组成，同属一个组用于显隐 / 释放。 */
interface TrajectoryRig {
  group: Group
  halo: Line2
  core: Line2
}

/**
 * 3D 渲染编排：只负责把仿真状态映射到 Three.js 对象，不修改运动学或轨迹结果。
 * 选择遮罩通过在每个网格下添加共享几何的子网格实现，随关节、物理与拖拽实时更新；
 * 阴影贴图按需更新（autoUpdate=false），只在关节 / 资产 / 布局 / 显隐 / 主题 / 机械臂变化时标脏。
 */
export class WorkcellScene {
  private readonly canvas: HTMLCanvasElement
  private readonly container: HTMLElement
  private robot: RobotDefinition
  private robotRig: RobotRig
  private cell: CellDefinition
  private assets: readonly AssetInstance[]
  private assetKey = ''
  private visibility: Record<string, boolean> = {}
  private readonly renderer: WebGLRenderer
  private readonly camera: PerspectiveCamera
  private readonly scene: Scene
  private readonly controls: OrbitControls
  private readonly materials: SceneMaterials
  private readonly workcellObjects: WorkcellObjects
  private readonly environmentTexture: { dispose(): void } | null
  private readonly hemiLight: HemisphereLight
  private readonly keyLight: DirectionalLight
  private readonly rimLight: DirectionalLight
  private readonly resizeObserver: ResizeObserver
  private readonly selectionMaterial: MeshBasicMaterial
  private readonly invalidMaterial: MeshBasicMaterial
  private readonly eventMaterial: MeshBasicMaterial
  private readonly callbacks: WorkcellSceneCallbacks
  private readonly raycaster = new Raycaster()
  private readonly movableIds: Set<string>
  private readonly overlayMeshes: Mesh[] = []
  private readonly eventOverlayMeshes: Mesh[] = []
  private eventHighlightIds: string[] = []
  private workspaceCloud: Points | null = null
  private workspaceVisible = false
  private workspacePointCount = 0

  private grid: GridHelper | null = null
  private trajectory: TrajectoryRig | null = null
  private trajectoryVisible = false
  private trajectoryTone: 'normal' | 'unvalidated' = 'normal'
  private diagnosticMarkerGroup: Group | null = null
  private lastDiagnosticMarkers: DiagnosticMarkers | null = null
  private teachPointMarkerGroup: Group | null = null
  private lastTeachPointMarkers: readonly TeachPointMarker[] | null = null
  private posePreviewGroup: Group | null = null
  private lastPosePreview: PosePreviewState | null = null
  private palette: ScenePalette
  private shadowKey = ''
  private visibilityKey = ''
  private cameraTween: CameraTween | null = null
  private currentView: CameraView | null = null
  private animationHandle = 0
  private readonly startedAt = performance.now()
  private disposed = false
  private resizeWidth = 0
  private resizeHeight = 0
  private selectedId: string | null = null
  private selectionInvalid = false
  private activePointerId: number | null = null
  private pointerOrigin: { x: number; y: number; id: number } | null = null
  /** 左键“按下待定拖拽”：超过 DRAG_START_THRESHOLD_PX 才正式 onDragStart。 */
  private pendingDrag: { id: string; pointerId: number; startX: number; startY: number } | null = null
  /** 右键起点与拖拽标志：右键平移超过阈值时只平移相机，不弹菜单。 */
  private rightPointerOrigin: { x: number; y: number; id: number } | null = null
  private rightDragExceeded = false
  private wheelAccumulator = 0
  private wheelAxis: RotateAxis = 'yaw'
  private wheelResetTimer: ReturnType<typeof setTimeout> | null = null
  private lastJoints: readonly number[] = []
  private lastAperture = 1
  private shadowDirty = true
  private renderDirty = true
  private lastRenderAt = 0

  constructor(canvas: HTMLCanvasElement, container: HTMLElement, options: WorkcellSceneOptions) {
    this.canvas = canvas
    this.container = container
    this.robot = options.robot ?? AXIS_6R
    this.cell = options.cell
    this.assets = options.assets
    this.assetKey = structureKey(options.assets)
    this.shadowKey = shadowSignature(options.cell, options.assets)
    this.visibility = { ...options.visibility }
    this.selectedId = options.selectionId ?? null
    this.selectionInvalid = options.selectionInvalid ?? false
    this.movableIds = new Set(options.movableIds ?? [...options.assets.map((asset) => asset.id), 'target'])
    this.callbacks = options.callbacks ?? {}
    this.palette = resolveScenePalette()

    this.renderer = new WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' })
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
    this.renderer.outputColorSpace = SRGBColorSpace
    this.renderer.toneMapping = ACESFilmicToneMapping
    this.renderer.toneMappingExposure = 0.94
    this.renderer.shadowMap.enabled = true
    this.renderer.shadowMap.type = SHADOW_CONFIG.type
    this.renderer.shadowMap.autoUpdate = SHADOW_CONFIG.autoUpdate
    this.shadowDirty = true

    this.scene = new Scene()
    this.scene.background = new Color(this.palette.stageBg)

    this.camera = new PerspectiveCamera(CAMERA_FOV, 1.25, 0.05, 60)
    this.camera.position.set(...computeCameraPresets(this.cell.workbench.topSize[2], 1.25).iso.position)

    // 滚轮必须在 OrbitControls 之前以 capture + passive:false 接管：
    // 选中可旋转对象时阻止相机缩放并发 onRotate；未选中时原样交还 OrbitControls。
    canvas.addEventListener('wheel', this.handleWheel, { capture: true, passive: false })

    this.controls = new OrbitControls(this.camera, canvas)
    this.controls.target.set(...computeCameraPresets(this.cell.workbench.topSize[2], 1.25).iso.target)
    this.controls.enableDamping = true
    this.controls.dampingFactor = 0.085
    this.controls.enablePan = true
    this.controls.screenSpacePanning = true
    this.controls.minDistance = 1.6
    this.controls.maxDistance = 13
    this.controls.minPolarAngle = 0.05
    this.controls.maxPolarAngle = Math.PI / 2 - 0.04
    this.controls.rotateSpeed = 0.72
    this.controls.zoomSpeed = 0.85
    this.controls.panSpeed = 0.7
    this.controls.addEventListener('start', this.handleControlStart)
    this.controls.addEventListener('change', this.handleControlChange)
    this.controls.update()

    const pmrem = new PMREMGenerator(this.renderer)
    const room = new RoomEnvironment()
    const environmentTarget = pmrem.fromScene(room, 0.04)
    this.environmentTexture = environmentTarget.texture
    this.scene.environment = environmentTarget.texture
    this.scene.environmentIntensity = 0.46
    room.dispose()
    pmrem.dispose()

    this.hemiLight = new HemisphereLight(this.palette.label, this.palette.stageBg, 0.92)
    this.scene.add(this.hemiLight)

    this.keyLight = new DirectionalLight(this.palette.keyLight, 2.2)
    this.keyLight.position.set(3.2, 4.6, 3.1)
    this.keyLight.target.position.set(0.2, 0.85, 0.02)
    this.keyLight.castShadow = true
    this.keyLight.shadow.mapSize.set(SHADOW_CONFIG.mapSize, SHADOW_CONFIG.mapSize)
    const shadowBounds = SHADOW_CONFIG.cameraBounds
    this.keyLight.shadow.camera.left = -shadowBounds
    this.keyLight.shadow.camera.right = shadowBounds
    this.keyLight.shadow.camera.top = shadowBounds
    this.keyLight.shadow.camera.bottom = -shadowBounds
    this.keyLight.shadow.camera.near = SHADOW_CONFIG.cameraNear
    this.keyLight.shadow.camera.far = SHADOW_CONFIG.cameraFar
    this.keyLight.shadow.bias = SHADOW_CONFIG.bias
    this.keyLight.shadow.normalBias = SHADOW_CONFIG.normalBias
    this.keyLight.shadow.radius = SHADOW_CONFIG.radius
    this.scene.add(this.keyLight, this.keyLight.target)

    this.rimLight = new DirectionalLight(this.palette.stageAccent, 1.35)
    this.rimLight.position.set(-2.4, 2.8, -3.0)
    this.scene.add(this.rimLight)

    const fillLight = new DirectionalLight(this.palette.label, 0.5)
    fillLight.position.set(-2.8, 1.8, 2.6)
    this.scene.add(fillLight)

    this.materials = new SceneMaterials(this.palette)
    this.selectionMaterial = this.materials.basic('selection', {
      transparent: true,
      opacity: 0.3,
      depthWrite: false,
      polygonOffset: true,
      polygonOffsetFactor: -1.5,
      polygonOffsetUnits: -1.5,
      toneMapped: false,
    })
    this.invalidMaterial = this.materials.basic('invalid', {
      transparent: true,
      opacity: 0.5,
      depthWrite: false,
      polygonOffset: true,
      polygonOffsetFactor: -1.5,
      polygonOffsetUnits: -1.5,
      toneMapped: false,
    })
    this.eventMaterial = this.materials.basic('invalid', {
      transparent: true,
      opacity: 0.46,
      depthWrite: false,
      polygonOffset: true,
      polygonOffsetFactor: -1.5,
      polygonOffsetUnits: -1.5,
      toneMapped: false,
    })

    const floorMaterial = this.materials.standard('floor', { metalness: 0, roughness: 0.97 })
    const floor = mesh(new PlaneGeometry(13, 13), floorMaterial, [0.1, -0.012, 0], [-Math.PI / 2, 0, 0], false, true)
    floor.receiveShadow = true
    this.scene.add(floor)
    this.rebuildGrid(this.palette)

    this.workcellObjects = createWorkcellObjects(this.materials, this.cell)
    this.workcellObjects.root.userData.selectableId = undefined
    this.workcellObjects.groups.workbench.userData.selectableId = 'workbench'
    this.workcellObjects.groups.bin.userData.selectableId = 'bin'
    this.workcellObjects.groups.conveyor.userData.selectableId = 'conveyor'
    this.workcellObjects.groups.target.userData.selectableId = 'target'
    this.workcellObjects.groups.workArea.userData.selectableId = 'workArea'
    this.scene.add(this.workcellObjects.root)
    this.workcellObjects.setCell(this.cell, this.assets)
    this.workcellObjects.setContainerCount(options.containerCount ?? 0)
    this.workcellObjects.setLabelsVisible(options.labelsVisible ?? true)

    this.robotRig = createRobotRig(this.materials, this.cell.robotBase, this.robot)
    // 阴影 pass 优化：机械臂上的螺栓 / 线缆 / 小饰环等微小件不投影，外壳与连杆仍正常投影。
    pruneSmallShadowCasters(this.robotRig.root)
    this.robotRig.root.userData.selectableId = 'robot'
    this.robotRig.gripper.userData.selectableId = 'gripper'
    this.scene.add(this.robotRig.root)

    this.applyVisibility(this.visibility)
    this.refreshSelectionOverlay()
    this.trajectoryTone = options.trajectoryTone ?? 'normal'
    if (options.trajectoryWorldPoints) this.setTrajectory(options.trajectoryWorldPoints)
    this.workspaceVisible = options.workspaceVisible === true
    if (options.workspaceWorldPoints && options.workspaceWorldPoints.length > 0) {
      this.setWorkspacePoints(options.workspaceWorldPoints)
    }
    this.setWorkspaceVisible(this.workspaceVisible)
    if (options.eventHighlightIds && options.eventHighlightIds.length > 0) {
      this.setEventHighlight(options.eventHighlightIds)
    }
    if (options.diagnosticMarkers) this.setDiagnosticMarkers(options.diagnosticMarkers)
    if (options.teachPointMarkers) this.setTeachPointMarkers(options.teachPointMarkers)
    if (options.posePreview) this.setPosePreview(options.posePreview)

    canvas.addEventListener('pointerdown', this.handlePointerDown, { capture: true, passive: false })
    canvas.addEventListener('pointermove', this.handlePointerMove)
    canvas.addEventListener('pointerup', this.handlePointerEnd)
    canvas.addEventListener('pointercancel', this.handlePointerEnd)
    canvas.addEventListener('contextmenu', this.handleContextMenu)

    this.resizeObserver = new ResizeObserver(() => this.resize())
    this.resizeObserver.observe(container)
    this.resize()
    this.setView('iso', true)

    this.animationHandle = requestAnimationFrame(this.loop)
  }

  /* ---------------------------------------------------------------- 相机 / 尺寸 */

  private handleControlStart = (): void => {
    this.cameraTween = null
    this.markRenderDirty()
  }

  private handleControlChange = (): void => {
    // OrbitControls 阻尼 / 拖动 / 缩放尚未停止时持续标脏，保证相机动画逐帧更新。
    this.markRenderDirty()
  }

  resize(): void {
    const width = Math.max(1, this.container.clientWidth)
    const height = Math.max(1, this.container.clientHeight)
    if (width === this.resizeWidth && height === this.resizeHeight) return
    this.resizeWidth = width
    this.resizeHeight = height
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
    this.renderer.setSize(width, height, false)
    this.camera.aspect = width / height
    this.camera.updateProjectionMatrix()
    this.markRenderDirty()
    // 视角仍停在预设上时按新宽高比重新适配；用户手动旋转 / 缩放后（currentView=null）不打扰。
    if (this.currentView) this.snapToView(this.currentView)
  }

  private snapToView(view: CameraView): void {
    const preset = computeCameraPresets(this.cell.workbench.topSize[2], this.camera.aspect)[view]
    this.cameraTween = null
    this.camera.position.set(...preset.position)
    this.controls.target.set(...preset.target)
    this.controls.update()
    this.markRenderDirty()
  }

  setView(view: CameraView, immediate = false): void {
    this.currentView = view
    this.markRenderDirty()
    const preset = computeCameraPresets(this.cell.workbench.topSize[2], this.camera.aspect)[view]
    const toPosition = new Vector3(...preset.position)
    const toTarget = new Vector3(...preset.target)
    if (immediate) {
      this.snapToView(view)
      return
    }
    this.cameraTween = {
      fromPosition: this.camera.position.clone(),
      toPosition,
      fromTarget: this.controls.target.clone(),
      toTarget,
      startedAt: performance.now(),
      duration: CAMERA_TWEEN_MS,
      view,
    }
  }

  /* ---------------------------------------------------------------- 更新入口 */

  setRobotState(joints: readonly number[], aperture: number): void {
    const nextJoints = [...joints]
    const jointsChanged =
      nextJoints.length !== this.lastJoints.length ||
      nextJoints.some((value, index) => Math.abs(value - (this.lastJoints[index] ?? 0)) > 1e-9)
    const apertureChanged = Math.abs(aperture - this.lastAperture) > 1e-9
    this.lastJoints = nextJoints
    this.lastAperture = aperture
    if (nextJoints.length === this.robot.joints.length) this.robotRig.setJoints(nextJoints)
    this.robotRig.setAperture(aperture)
    if (jointsChanged || apertureChanged) this.markShadowDirty()
  }

  /**
   * 切换唯一机械臂 rig：移除旧 rig、创建并挂载新 rig，恢复当前显隐 / 选中遮罩 / 阴影。
   * 支持任意 `RobotDefinition`（3R / 6R / 6RW / 7R）；关节数不匹配时保留新 rig 默认姿态，
   * 随后 `setRobotState` 会立即纠正。
   */
  setRobot(robot: RobotDefinition): void {
    if (this.disposed || !robot || robot === this.robot) return
    const previous = this.robotRig
    this.scene.remove(previous.root)
    disposeRigGeometries(previous.root)
    this.robot = robot
    const rig = createRobotRig(this.materials, this.cell.robotBase, robot)
    pruneSmallShadowCasters(rig.root)
    rig.root.userData.selectableId = 'robot'
    rig.gripper.userData.selectableId = 'gripper'
    this.scene.add(rig.root)
    this.robotRig = rig
    const home = (robot as RobotDefinition & { homeJointsDeg?: readonly number[] }).homeJointsDeg
    if (this.lastJoints.length === robot.joints.length) rig.setJoints(this.lastJoints)
    else if (home && home.length === robot.joints.length) rig.setJoints(home.map(degToRad))
    rig.setAperture(this.lastAperture)
    this.applyRobotVisibility(this.visibility)
    this.workcellObjects.setObjectVisibility(this.visibility)
    if (this.selectedId && !shouldShowSelectionOverlay(this.selectedId)) this.refreshSelectionOverlay()
    this.refreshEventHighlight()
    this.markShadowDirty()
  }

  setWorkcell(cell: CellDefinition, assets: readonly AssetInstance[]): void {
    const previousWidth = this.cell.workbench.topSize[2]
    const nextWidth = cell.workbench.topSize[2]
    const previousShadowKey = this.shadowKey
    const nextKey = structureKey(assets)
    const structuralChange = nextKey !== this.assetKey
    this.cell = cell
    this.assets = assets
    this.assetKey = nextKey
    this.workcellObjects.setCell(cell, assets)
    this.applyVisibility(this.visibility)
    // 位置 / 朝向 / 布局 / 资产位姿真实变化才重绘阴影：拖动、沉降、传送带 / 容器移动与旋转都覆盖，
    // 同值重复 set 不刷（白名单 id / 目标位姿不参与签名），保持静态帧阴影稳定。
    this.shadowKey = shadowSignature(cell, assets)
    if (structuralChange || this.shadowKey !== previousShadowKey) this.markShadowDirty()
    // 仅偏移 / 宽度变化时保留已有选中遮罩（拖动传送带 / 料箱时保留选中与红色非法遮罩）：
    // 遮罩网格是 bin / conveyor / asset 网格的子节点，随 group 平移 / 旋转自动跟随。
    if (structuralChange) this.refreshSelectionOverlay()
    if (structuralChange) this.refreshEventHighlight()
    if (nextWidth !== previousWidth && this.currentView !== null) this.setView(this.currentView)
  }

  setAssets(assets: readonly AssetInstance[]): void {
    const previousShadowKey = this.shadowKey
    const nextKey = structureKey(assets)
    const structuralChange = nextKey !== this.assetKey
    this.assetKey = nextKey
    this.assets = assets
    this.workcellObjects.setAssets(assets)
    this.applyVisibility(this.visibility)
    // 工件 / 障碍物的位置 / 朝向 / 形状 / 数量变化才会改变签名 → 标脏阴影；同值重复 set 不刷。
    this.shadowKey = shadowSignature(this.cell, assets)
    if (structuralChange || this.shadowKey !== previousShadowKey) this.markShadowDirty()
    if (structuralChange) this.refreshSelectionOverlay()
    if (structuralChange) this.refreshEventHighlight()
  }

  setTargetPose(worldPosition: Vec3, quaternion: Quat, supportHalfHeight: number): void {
    // 目标图标 / 标签不参与阴影贴图（全部 castShadow=false），因此目标移动与信标闪烁都不标脏阴影。
    this.workcellObjects.setTargetPose(worldPosition, quaternion, supportHalfHeight)
    this.markRenderDirty()
  }

  setLabelsVisible(visible: boolean): void {
    this.workcellObjects.setLabelsVisible(visible)
    this.markRenderDirty()
  }

  setContainerCount(count: number): void {
    this.workcellObjects.setContainerCount(count)
    this.markRenderDirty()
  }

  /* ---------------------------------------------------------------- 显隐 */

  private applyRobotVisibility(visibility: Record<string, boolean>): void {
    this.robotRig.root.visible = true
    setMeshesVisible(this.robotRig.root, visibility.robot ?? true, this.robotRig.gripper)
    this.robotRig.gripper.visible = visibility.gripper ?? true
  }

  private applyVisibility(visibility: Record<string, boolean>): void {
    const nextKey = visibilitySignature(visibility)
    const changed = nextKey !== this.visibilityKey
    this.visibilityKey = nextKey
    this.visibility = { ...visibility }
    this.applyRobotVisibility(this.visibility)
    this.workcellObjects.setObjectVisibility(this.visibility)
    // 仅显隐真实变化时标脏阴影（标签 / 目标显隐不影响阴影，但额外一次阴影片段开销可忽略）。
    if (changed) this.markShadowDirty()
  }

  setVisibility(visibility: Record<string, boolean>): void {
    this.applyVisibility(visibility)
  }

  /* ---------------------------------------------------------------- 选择 / 遮罩 / 交互 */

  setInteractivity(selectedId: string | null, invalid: boolean, movableIds: readonly string[]): void {
    this.movableIds.clear()
    for (const id of movableIds) this.movableIds.add(id)
    const selectionChanged = this.selectedId !== selectedId
    const invalidChanged = this.selectionInvalid !== invalid
    this.selectedId = selectedId
    this.selectionInvalid = invalid
    if (selectionChanged) {
      this.wheelAccumulator = 0
      this.refreshSelectionOverlay()
      this.markRenderDirty()
    } else if (invalidChanged) {
      // 仅非法状态变化：复用已有遮罩网格，只切换 selection / invalid 材质，不重建。
      this.applyOverlayMaterial()
      this.markRenderDirty()
    }
  }

  private resolveSelectionRoot(id: string): Object3D | null {
    if (id === 'robot') return this.robotRig.root
    if (id === 'gripper') return this.robotRig.gripper
    if (id === 'workbench') return this.workcellObjects.groups.workbench
    if (id === 'bin') return this.workcellObjects.groups.bin
    if (id === 'conveyor') return this.workcellObjects.groups.conveyor
    if (id === 'target') return this.workcellObjects.groups.target
    if (id === 'workArea') return this.workcellObjects.groups.workArea
    return this.workcellObjects.getAssetGroup(id) ?? null
  }

  private clearSelectionOverlay(): void {
    for (const shell of this.overlayMeshes) shell.removeFromParent()
    this.overlayMeshes.length = 0
  }

  private applyOverlayMaterial(): void {
    const material = this.selectionInvalid ? this.invalidMaterial : this.selectionMaterial
    for (const shell of this.overlayMeshes) shell.material = material
  }

  private refreshSelectionOverlay(): void {
    this.clearSelectionOverlay()
    if (!this.selectedId || !shouldShowSelectionOverlay(this.selectedId)) return
    const root = this.resolveSelectionRoot(this.selectedId)
    if (!root) return
    const material = this.selectionInvalid ? this.invalidMaterial : this.selectionMaterial
    for (const surface of collectMeshes(root)) {
      if (surface.userData.skipSelectionOverlay) continue
      const shell = new Mesh(surface.geometry, material)
      shell.name = 'selection-overlay'
      shell.userData.selectionOverlay = true
      shell.raycast = () => undefined
      shell.renderOrder = (surface.renderOrder ?? 0) + 5
      surface.add(shell)
      this.overlayMeshes.push(shell)
    }
  }

  /* ---------------------------------------------------------------- 滚轮旋转 */

  private isRotatableSelection(): boolean {
    const id = this.selectedId
    if (!id) return false
    // 传送带与目标只允许 yaw；资产支持 yaw / roll。
    if (id === 'target' || id === 'conveyor') return true
    return this.assets.some((asset) => asset.id === id)
  }

  private handleWheel = (event: WheelEvent): void => {
    if (this.disposed) return
    // 左键 pending / 正式拖拽期间不旋转对象。
    if (this.activePointerId !== null || this.pendingDrag !== null) return
    const targetOnly = this.selectedId === 'target'
    const conveyorOnly = this.selectedId === 'conveyor'
    const rotating = this.isRotatableSelection() && Boolean(this.callbacks.onRotate)
    // 未选中可旋转对象，或触控板捏合（ctrlKey）时交还 OrbitControls 缩放。
    if (!rotating || event.ctrlKey) {
      this.currentView = null
      return
    }
    const rawDeltaY = event.deltaY !== 0 ? event.deltaY : event.deltaX
    const delta = normalizeWheelDelta(rawDeltaY, event.deltaMode)
    if (delta === 0) return
    event.preventDefault()
    event.stopImmediatePropagation()
    const axis = rotateAxisForWheel(event.shiftKey, targetOnly, conveyorOnly)
    if (axis !== this.wheelAxis) {
      this.wheelAccumulator = 0
      this.wheelAxis = axis
    }
    const result = accumulateWheelRotation(this.wheelAccumulator, delta)
    this.wheelAccumulator = result.accumulator
    if (this.wheelResetTimer !== null) clearTimeout(this.wheelResetTimer)
    this.wheelResetTimer = setTimeout(() => {
      this.wheelAccumulator = 0
      this.wheelResetTimer = null
    }, WHEEL_ROTATE_IDLE_MS)
    if (result.steps !== 0) {
      // 传送带 90°/步（四向吸附由 useWorkcell 完成）；资产 / 目标 15°/步。
      this.callbacks.onRotate?.(axis, result.steps * wheelRotateStepDeg(this.selectedId))
    }
  }

  /* ---------------------------------------------------------------- 指针拾取 / 拖拽 */

  private rayFromEvent(event: { clientX: number; clientY: number; shiftKey?: boolean }): SceneRay {
    const rect = this.canvas.getBoundingClientRect()
    const ndc = new Vector2(
      ((event.clientX - rect.left) / Math.max(1, rect.width)) * 2 - 1,
      -((event.clientY - rect.top) / Math.max(1, rect.height)) * 2 + 1,
    )
    this.raycaster.setFromCamera(ndc, this.camera)
    const { origin, direction } = this.raycaster.ray
    return {
      origin: [origin.x, origin.y, origin.z],
      direction: [direction.x, direction.y, direction.z],
      freeLift: event.shiftKey ?? false,
    }
  }

  private isChainVisible(object: Object3D): boolean {
    let current: Object3D | null = object
    while (current) {
      if (!current.visible) return false
      current = current.parent
    }
    return true
  }

  private pickSelectableId(event: { clientX: number; clientY: number }): string | null {
    const ray = this.rayFromEvent(event)
    this.raycaster.set(new Vector3(...ray.origin), new Vector3(...ray.direction).normalize())
    const hits = this.raycaster.intersectObjects(this.scene.children, true)
    for (const hit of hits) {
      // 标签是透明 Sprite，其矩形包围面不应拦截对实际实体的选择。
      if (!(hit.object instanceof Mesh)) continue
      if (hit.object.userData.selectionOverlay || !this.isChainVisible(hit.object)) continue
      let current: Object3D | null = hit.object
      while (current) {
        const id = current.userData.selectableId as string | undefined
        if (id) return id
        current = current.parent
      }
    }
    return null
  }

  private handlePointerDown = (event: PointerEvent): void => {
    this.pointerOrigin = { x: event.clientX, y: event.clientY, id: event.pointerId }
    // 右键：记录起点用于“拖拽平移不弹菜单”的判定；OrbitControls 继续处理右键平移。
    if (event.pointerType === 'mouse' && event.button !== 0) {
      if (event.button === 2) {
        this.rightPointerOrigin = { x: event.clientX, y: event.clientY, id: event.pointerId }
        this.rightDragExceeded = false
      } else {
        this.rightPointerOrigin = null
        this.rightDragExceeded = false
      }
      return
    }
    // 新的左键 / 触摸手势开始：丢弃可能残留的右键状态，避免影响之后键盘触发的 contextmenu。
    this.rightPointerOrigin = null
    this.rightDragExceeded = false
    const id = this.pickSelectableId(event)
    if (!id) {
      this.callbacks.onSelect?.(null)
      return
    }
    this.callbacks.onSelect?.(id)
    if (!this.movableIds.has(id) || !this.callbacks.onDragStart) return
    // 左键按下只进入 pending：先选中并阻止 OrbitControls 抢占；位移超过阈值才 onDragStart。
    // 单击（未拖动）不产生场景变更 / stale，也不调用 onDragEnd。
    event.preventDefault()
    event.stopImmediatePropagation()
    this.wheelAccumulator = 0
    this.controls.enabled = false
    this.pendingDrag = { id, pointerId: event.pointerId, startX: event.clientX, startY: event.clientY }
    try {
      this.canvas.setPointerCapture(event.pointerId)
    } catch {
      // 指针捕获失败时仍按 canvas 内移动继续判定 / 拖拽。
    }
  }

  private handlePointerMove = (event: PointerEvent): void => {
    const origin = this.pointerOrigin
    if (origin && origin.id === event.pointerId && this.controls.enabled) {
      // 用户手动旋转 / 平移相机后不再在宽度变化时强制重置视角。
      if (Math.hypot(event.clientX - origin.x, event.clientY - origin.y) > POINTER_ORBIT_THRESHOLD_PX) {
        this.currentView = null
      }
    }
    const rightOrigin = this.rightPointerOrigin
    if (rightOrigin && rightOrigin.id === event.pointerId) {
      if (Math.hypot(event.clientX - rightOrigin.x, event.clientY - rightOrigin.y) > CONTEXT_MENU_DRAG_THRESHOLD_PX) {
        // 右键平移相机：只移动相机，不弹舞台菜单。
        this.rightDragExceeded = true
      }
    }
    const pending = this.pendingDrag
    if (pending && pending.pointerId === event.pointerId) {
      if (Math.hypot(event.clientX - pending.startX, event.clientY - pending.startY) < DRAG_START_THRESHOLD_PX) return
      // 超过阈值：此刻才正式进入拖拽，并立即同步一次 onDragMove，避免首次跟手延迟。
      this.pendingDrag = null
      this.activePointerId = event.pointerId
      this.wheelAccumulator = 0
      this.canvas.style.cursor = 'grabbing'
      const ray = this.rayFromEvent(event)
      this.callbacks.onDragStart?.(pending.id, ray)
      this.callbacks.onDragMove?.(ray)
      return
    }
    if (this.activePointerId !== event.pointerId) return
    this.callbacks.onDragMove?.(this.rayFromEvent(event))
  }

  private handlePointerEnd = (event: PointerEvent): void => {
    if (this.pointerOrigin && this.pointerOrigin.id === event.pointerId) this.pointerOrigin = null
    const rightOrigin = this.rightPointerOrigin
    if (rightOrigin && rightOrigin.id === event.pointerId) {
      // 保留右键起点 / 拖拽标志到 contextmenu 消费：Windows 上 contextmenu 可能晚于 pointerup。
      if (
        event.type === 'pointercancel' ||
        Math.hypot(event.clientX - rightOrigin.x, event.clientY - rightOrigin.y) > CONTEXT_MENU_DRAG_THRESHOLD_PX
      ) {
        this.rightDragExceeded = true
      }
    }
    const pending = this.pendingDrag
    if (pending && pending.pointerId === event.pointerId) {
      // 未超过阈值：仅完成选中，不触发任何拖拽回调，并恢复控件状态。
      this.pendingDrag = null
      try {
        if (this.canvas.hasPointerCapture(event.pointerId)) this.canvas.releasePointerCapture(event.pointerId)
      } catch {
        // 指针捕获已经释放时忽略。
      }
      this.controls.enabled = true
      this.canvas.style.cursor = ''
      return
    }
    if (this.activePointerId !== event.pointerId) return
    this.activePointerId = null
    try {
      if (this.canvas.hasPointerCapture(event.pointerId)) this.canvas.releasePointerCapture(event.pointerId)
    } catch {
      // 指针捕获已经释放时忽略。
    }
    this.controls.enabled = true
    this.canvas.style.cursor = ''
    this.callbacks.onDragEnd?.()
  }

  private handleContextMenu = (event: MouseEvent): void => {
    // 右键始终阻止浏览器默认菜单（包括右键拖动平移后的 contextmenu）。
    event.preventDefault()
    if (this.disposed) return
    const origin = this.rightPointerOrigin
    const dragged =
      this.rightDragExceeded ||
      (origin !== null &&
        event.button === 2 &&
        Math.hypot(event.clientX - origin.x, event.clientY - origin.y) > CONTEXT_MENU_DRAG_THRESHOLD_PX)
    this.rightPointerOrigin = null
    this.rightDragExceeded = false
    if (dragged) return
    if (!this.callbacks.onContextMenu) return
    const hitId = this.pickSelectableId(event)
    const targetId = resolveContextMenuTarget(hitId, this.selectedId, this.assets)
    if (!targetId) return
    // 命中可操作对象且尚未选中时先 onSelect；右键空白 / 不可操作对象回退当前选中，不改变选中。
    if (hitId === targetId && this.selectedId !== targetId) this.callbacks.onSelect?.(targetId)
    this.callbacks.onContextMenu({ id: targetId, x: event.clientX, y: event.clientY })
  }

  /* ---------------------------------------------------------------- 阴影 / 主题 / 轨迹 */

  /** 标脏阴影贴图；下一次 loop 仅渲染一次阴影，之后空闲帧不再重绘。 */
  markShadowDirty(): void {
    this.shadowDirty = true
    this.renderDirty = true
  }

  /** 标脏画面（不重绘阴影）：目标移动、标签 / 计数牌、遮罩、轨迹、相机等画面变化。 */
  private markRenderDirty(): void {
    this.renderDirty = true
  }

  /** 仅用于性能自检 / 契约测试：读取当前是否仍有待处理的阴影更新。 */
  isShadowDirty(): boolean {
    return this.shadowDirty
  }

  private rebuildGrid(palette: ScenePalette): void {
    if (this.grid) {
      this.scene.remove(this.grid)
      this.grid.geometry.dispose()
      const material = this.grid.material as LineBasicMaterial | LineBasicMaterial[]
      if (Array.isArray(material)) material.forEach((item) => item.dispose())
      else material.dispose()
      this.grid = null
    }
    const grid = new GridHelper(11, 55, new Color(palette.gridMajor), new Color(palette.grid))
    grid.position.set(0.1, -0.004, 0.02)
    const material = grid.material as LineBasicMaterial
    material.transparent = true
    material.opacity = 0.44
    material.depthWrite = false
    this.scene.add(grid)
    this.grid = grid
  }

  setTrajectory(worldPoints: Vec3[]): void {
    this.markRenderDirty()
    this.disposeTrajectory()
    if (worldPoints.length < 2) return
    const values: number[] = []
    for (const point of worldPoints) values.push(point[0], point[1], point[2])
    // 同一路径画两层：较宽的明暗描边在下、2 px 主色线在上。两者都关闭深度测试，
    // 始终像 HUD 叠层一样压在机体 / 台面上；透明层不写深度，描边不会污染后续绘制。
    const buildStroke = (color: string, linewidth: number, renderOrder: number): Line2 => {
      const geometry = new LineGeometry()
      geometry.setPositions(values)
      const material = new LineMaterial({
        color,
        linewidth,
        transparent: true,
        opacity: 1,
        depthWrite: false,
        depthTest: false,
      })
      const line = new Line2(geometry, material)
      line.renderOrder = renderOrder
      return line
    }
    const halo = buildStroke(this.palette.trajectoryHalo, TRAJECTORY_HALO_WIDTH_PX, 2)
    const coreColor =
      this.trajectoryTone === 'unvalidated' ? this.palette.trajectoryUnvalidated : this.palette.trajectory
    const core = buildStroke(coreColor, TRAJECTORY_LINE_WIDTH_PX, 3)
    const group = new Group()
    group.name = 'Planned TCP trajectory'
    group.visible = this.trajectoryVisible
    group.add(halo, core)
    this.scene.add(group)
    this.trajectory = { group, halo, core }
  }

  setTrajectoryVisible(visible: boolean): void {
    this.trajectoryVisible = visible
    if (this.trajectory) this.trajectory.group.visible = visible
    this.markRenderDirty()
  }

  /** 部分候选（未验证）改用中性色；正常候选使用主题轨迹色。 */
  setTrajectoryTone(tone: 'normal' | 'unvalidated'): void {
    if (this.trajectoryTone === tone) return
    this.trajectoryTone = tone
    if (this.trajectory) {
      this.trajectory.core.material.color.set(
        tone === 'unvalidated' ? this.palette.trajectoryUnvalidated : this.palette.trajectory,
      )
      this.markRenderDirty()
    }
  }

  /** V2.0 中断标记：橙色 = 最后有效姿态；红色 = 方案中明确写出的失败目标。 */
  setDiagnosticMarkers(markers: DiagnosticMarkers | null): void {
    this.lastDiagnosticMarkers = markers
    if (this.diagnosticMarkerGroup) {
      this.scene.remove(this.diagnosticMarkerGroup)
      for (const child of this.diagnosticMarkerGroup.children) {
        const mesh = child as Mesh
        mesh.geometry.dispose()
        ;(mesh.material as MeshBasicMaterial).dispose()
      }
      this.diagnosticMarkerGroup = null
      this.markRenderDirty()
    }
    if (!markers) return
    const group = new Group()
    group.name = 'V2 interruption markers'
    const addMarker = (position: Vec3, color: string, name: string, size: number): void => {
      const geometry = new OctahedronGeometry(size)
      const material = new MeshBasicMaterial({
        color,
        transparent: true,
        opacity: 0.96,
        depthTest: false,
        depthWrite: false,
        toneMapped: false,
      })
      const marker = new Mesh(geometry, material)
      marker.name = name
      marker.position.set(position[0], position[1], position[2])
      marker.renderOrder = 9
      marker.raycast = () => undefined
      group.add(marker)
    }
    if (markers.lastValid) addMarker(markers.lastValid, this.palette.lastValid, 'diagnostic-last-valid-marker', 0.028)
    if (markers.failedTarget) {
      addMarker(markers.failedTarget, this.palette.failedTarget, 'diagnostic-failed-target-marker', 0.022)
    }
    if (group.children.length === 0) return
    this.scene.add(group)
    this.diagnosticMarkerGroup = group
    this.markRenderDirty()
  }

  /** V2.0-4 示教点标记：未选中用目标黄、选中用选择色并放大；可拾取并回报 `teach:<id>`。 */
  setTeachPointMarkers(markers: readonly TeachPointMarker[] | null): void {
    this.lastTeachPointMarkers = markers
    if (this.teachPointMarkerGroup) {
      this.scene.remove(this.teachPointMarkerGroup)
      for (const child of this.teachPointMarkerGroup.children) {
        const mesh = child as Mesh
        mesh.geometry.dispose()
        ;(mesh.material as MeshBasicMaterial).dispose()
      }
      this.teachPointMarkerGroup = null
      this.markRenderDirty()
    }
    if (!markers || markers.length === 0) return
    const group = new Group()
    group.name = 'V2 teach point markers'
    for (const marker of markers) {
      const geometry = new SphereGeometry(marker.selected ? 0.026 : 0.017, 12, 8)
      const material = new MeshBasicMaterial({
        color: marker.selected ? this.palette.selection : this.palette.target,
        transparent: true,
        opacity: 0.96,
        depthTest: false,
        depthWrite: false,
        toneMapped: false,
      })
      const mesh = new Mesh(geometry, material)
      mesh.name = `teach-point-${marker.id}`
      mesh.position.set(marker.position[0], marker.position[1], marker.position[2])
      mesh.renderOrder = 10
      mesh.userData.selectableId = `teach:${marker.id}`
      group.add(mesh)
    }
    this.scene.add(group)
    this.teachPointMarkerGroup = group
    this.markRenderDirty()
  }

  /**
   * V2.0-2C 位姿预览：黄色三轴 = 实时目标位置 / 姿态；半透明青色三轴 = 求解后的候选姿态。
   * 只作视觉预览，不移动机器人本体、不改变评估或执行许可。
   */
  setPosePreview(preview: PosePreviewState | null): void {
    this.lastPosePreview = preview
    if (this.posePreviewGroup) {
      this.scene.remove(this.posePreviewGroup)
      for (const child of this.posePreviewGroup.children) {
        if (child instanceof LineSegments || child instanceof Mesh) {
          child.geometry.dispose()
          ;(child.material as LineBasicMaterial | MeshBasicMaterial).dispose()
        }
      }
      this.posePreviewGroup = null
      this.markRenderDirty()
    }
    if (!preview || (!preview.target && !preview.candidate)) return
    const group = new Group()
    group.name = 'V2 pose preview'
    const addPoseAxes = (
      pose: { position: Vec3; quaternion: Quat },
      color: string,
      opacity: number,
      size: number,
    ): void => {
      const origin = new Vector3(pose.position[0], pose.position[1], pose.position[2])
      const rotation = new Quaternion(pose.quaternion[0], pose.quaternion[1], pose.quaternion[2], pose.quaternion[3])
      const positions: number[] = []
      for (const direction of [[1, 0, 0], [0, 1, 0], [0, 0, 1]] as const) {
        const end = new Vector3(direction[0], direction[1], direction[2]).applyQuaternion(rotation).multiplyScalar(size).add(origin)
        positions.push(origin.x, origin.y, origin.z, end.x, end.y, end.z)
      }
      const geometry = new BufferGeometry()
      geometry.setAttribute('position', new Float32BufferAttribute(positions, 3))
      const material = new LineBasicMaterial({
        color,
        transparent: true,
        opacity,
        depthTest: false,
        depthWrite: false,
        toneMapped: false,
      })
      const lines = new LineSegments(geometry, material)
      lines.renderOrder = 11
      lines.raycast = () => undefined
      group.add(lines)
      const orbit = new Mesh(
        new SphereGeometry(size * 0.22, 10, 8),
        new MeshBasicMaterial({ color, transparent: true, opacity, depthTest: false, depthWrite: false, toneMapped: false }),
      )
      orbit.position.copy(origin)
      orbit.renderOrder = 11
      orbit.raycast = () => undefined
      group.add(orbit)
    }
    if (preview.target) addPoseAxes(preview.target, this.palette.target, 1, 0.07)
    if (preview.candidate) addPoseAxes(preview.candidate, this.palette.selection, 0.45, 0.1)
    this.scene.add(group)
    this.posePreviewGroup = group
    this.markRenderDirty()
  }

  /* ---------------------------------------------------------------- 工作空间点云 */

  /** 重建固定种子工作空间点云（世界坐标）。传 null / 空数组会清空点云。 */
  setWorkspacePoints(worldPoints: readonly Vec3[] | null): void {
    this.disposeWorkspaceCloud()
    if (!worldPoints || worldPoints.length === 0) {
      this.workspacePointCount = 0
      this.markRenderDirty()
      return
    }
    const positions = new Float32Array(worldPoints.length * 3)
    for (let index = 0; index < worldPoints.length; index += 1) {
      positions[index * 3] = worldPoints[index][0]
      positions[index * 3 + 1] = worldPoints[index][1]
      positions[index * 3 + 2] = worldPoints[index][2]
    }
    const geometry = new BufferGeometry()
    geometry.setAttribute('position', new Float32BufferAttribute(positions, 3))
    const material = new PointsMaterial({
      color: this.palette.workspace,
      size: 0.014,
      sizeAttenuation: true,
      transparent: true,
      opacity: 0.6,
      depthWrite: false,
      toneMapped: false,
    })
    const cloud = new Points(geometry, material)
    cloud.name = 'Fixed-seed workspace point cloud'
    cloud.visible = this.workspaceVisible
    cloud.renderOrder = 1
    cloud.raycast = () => undefined
    this.scene.add(cloud)
    this.workspaceCloud = cloud
    this.workspacePointCount = worldPoints.length
    this.markRenderDirty()
  }

  setWorkspaceVisible(visible: boolean): void {
    this.workspaceVisible = visible
    if (this.workspaceCloud) this.workspaceCloud.visible = visible
    this.markRenderDirty()
  }

  /** 诊断显示用：当前挂载的 workspace 点数（0 = 未加载 / 已清空）。 */
  getWorkspacePointCount(): number {
    return this.workspacePointCount
  }

  private disposeWorkspaceCloud(): void {
    if (!this.workspaceCloud) return
    this.scene.remove(this.workspaceCloud)
    this.workspaceCloud.geometry.dispose()
    ;(this.workspaceCloud.material as PointsMaterial).dispose()
    this.workspaceCloud = null
  }

  /* ---------------------------------------------------------------- 结构化事件高亮 */

  /** 高亮当前结构化事件的相关对象（source × targetId）。空数组清除。 */
  setEventHighlight(ids: readonly string[] | null): void {
    const next = [...new Set((ids ?? []).filter((id) => typeof id === 'string' && id.length > 0))]
    if (
      next.length === this.eventHighlightIds.length &&
      next.every((id, index) => id === this.eventHighlightIds[index])
    ) {
      return
    }
    this.eventHighlightIds = next
    this.refreshEventHighlight()
  }

  private clearEventOverlay(): void {
    for (const shell of this.eventOverlayMeshes) shell.removeFromParent()
    this.eventOverlayMeshes.length = 0
  }

  private resolveEventRoots(id: string): Object3D[] {
    if (!id || id === 'joint-limits') return []
    const direct = this.resolveSelectionRoot(id)
    if (direct) return [direct]
    // 碰撞源可能来自机械臂连杆名（upperArm / forearm / wrist…）：渲染侧没有与碰撞凸包一一对应的
    // 独立连杆对象，回落到整条机械臂高亮；目标物体仍精确高亮。不改变任何碰撞判定。
    if (ROBOT_EVENT_SOURCE_IDS.has(id)) return [this.robotRig.root]
    return []
  }

  private refreshEventHighlight(): void {
    this.clearEventOverlay()
    if (this.eventHighlightIds.length === 0) {
      this.markRenderDirty()
      return
    }
    for (const id of this.eventHighlightIds) {
      for (const root of this.resolveEventRoots(id)) {
        for (const surface of collectMeshes(root)) {
          if (surface.userData.eventOverlay) continue
          const shell = new Mesh(surface.geometry, this.eventMaterial)
          shell.name = 'event-highlight-overlay'
          shell.userData.eventOverlay = true
          shell.raycast = () => undefined
          shell.renderOrder = (surface.renderOrder ?? 0) + 6
          surface.add(shell)
          this.eventOverlayMeshes.push(shell)
        }
      }
    }
    this.markRenderDirty()
  }

  setTheme(_theme: ThemeName): void {
    this.palette = resolveScenePalette()
    ;(this.scene.background as Color).set(this.palette.stageBg)
    this.materials.setPalette(this.palette)
    this.hemiLight.color.set(this.palette.label)
    this.hemiLight.groundColor.set(this.palette.stageBg)
    this.keyLight.color.set(this.palette.keyLight)
    this.rimLight.color.set(this.palette.stageAccent)
    if (this.trajectory) {
      this.trajectory.halo.material.color.set(this.palette.trajectoryHalo)
      this.trajectory.core.material.color.set(
        this.trajectoryTone === 'unvalidated' ? this.palette.trajectoryUnvalidated : this.palette.trajectory,
      )
    }
    if (this.workspaceCloud) (this.workspaceCloud.material as PointsMaterial).color.set(this.palette.workspace)
    if (this.lastDiagnosticMarkers) this.setDiagnosticMarkers(this.lastDiagnosticMarkers)
    if (this.lastTeachPointMarkers) this.setTeachPointMarkers(this.lastTeachPointMarkers)
    if (this.lastPosePreview) this.setPosePreview(this.lastPosePreview)
    this.rebuildGrid(this.palette)
    // 标签 / 计数牌贴图通过 SceneMaterials.onRefresh 重绘；阴影贴图随之更新一次。
    this.markShadowDirty()
  }

  /** 移除并释放主线 / 描边；几何与材质都是轨迹独占，主题切换只改颜色不重建。 */
  private disposeTrajectory(): void {
    const trajectory = this.trajectory
    if (!trajectory) return
    this.scene.remove(trajectory.group)
    for (const line of [trajectory.halo, trajectory.core]) {
      line.geometry.dispose()
      line.material.dispose()
    }
    this.trajectory = null
  }

  /* ---------------------------------------------------------------- 主循环 / 释放 */

  private loop = (now: number): void => {
    if (this.disposed) return
    if (this.cameraTween) {
      const tween = this.cameraTween
      const u = Math.min(1, (now - tween.startedAt) / tween.duration)
      const eased = u * u * (3 - 2 * u)
      this.camera.position.lerpVectors(tween.fromPosition, tween.toPosition, eased)
      this.controls.target.lerpVectors(tween.fromTarget, tween.toTarget, eased)
      this.markRenderDirty()
      if (u >= 1) this.cameraTween = null
    }
    this.controls.update()
    // 动画（皮带纹理偏移、目标信标闪烁 / 自转）始终按真实时间推进；是否真正渲染由 dirty / 空闲节流决定。
    this.workcellObjects.update((now - this.startedAt) / 1000)
    const idleAnimationDue = now - this.lastRenderAt >= IDLE_RENDER_INTERVAL_MS
    // 按需渲染：状态 / 相机变化立即渲染；空闲时只以约 15 fps 渲染闪烁箭头与皮带纹理。
    if (this.renderDirty || idleAnimationDue) {
      // 按需阴影：只有标脏的帧才让 WebGLShadowMap 重绘；相机环绕 / 信标闪烁 / 皮带纹理都不标脏。
      if (this.shadowDirty) {
        this.renderer.shadowMap.needsUpdate = true
        this.shadowDirty = false
      }
      this.renderer.render(this.scene, this.camera)
      this.renderDirty = false
      this.lastRenderAt = now
    }
    this.animationHandle = requestAnimationFrame(this.loop)
  }

  dispose(): void {
    if (this.disposed) return
    this.disposed = true
    cancelAnimationFrame(this.animationHandle)
    if (this.wheelResetTimer !== null) {
      clearTimeout(this.wheelResetTimer)
      this.wheelResetTimer = null
    }
    this.resizeObserver.disconnect()
    this.controls.removeEventListener('start', this.handleControlStart)
    this.controls.removeEventListener('change', this.handleControlChange)
    this.controls.dispose()
    this.canvas.removeEventListener('wheel', this.handleWheel, { capture: true })
    this.canvas.removeEventListener('pointerdown', this.handlePointerDown, { capture: true })
    this.canvas.removeEventListener('pointermove', this.handlePointerMove)
    this.canvas.removeEventListener('pointerup', this.handlePointerEnd)
    this.canvas.removeEventListener('pointercancel', this.handlePointerEnd)
    this.canvas.removeEventListener('contextmenu', this.handleContextMenu)

    this.clearSelectionOverlay()
    this.clearEventOverlay()
    this.workcellObjects.dispose()
    disposeRigGeometries(this.robotRig.root)
    this.pendingDrag = null
    this.activePointerId = null
    this.rightPointerOrigin = null
    if (this.grid) {
      this.scene.remove(this.grid)
      this.grid.geometry.dispose()
      ;(this.grid.material as LineBasicMaterial).dispose()
      this.grid = null
    }
    this.disposeTrajectory()
    this.setDiagnosticMarkers(null)
    this.setTeachPointMarkers(null)
    this.setPosePreview(null)
    this.disposeWorkspaceCloud()
    this.materials.dispose()
    this.environmentTexture?.dispose()
    this.scene.environment = null
    this.renderer.dispose()
    this.canvas.width = 1
    this.canvas.height = 1
  }
}
