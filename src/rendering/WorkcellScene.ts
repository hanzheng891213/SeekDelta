import {
  ACESFilmicToneMapping,
  BufferGeometry,
  Color,
  DirectionalLight,
  Float32BufferAttribute,
  GridHelper,
  Group,
  HemisphereLight,
  Line,
  LineBasicMaterial,
  Mesh,
  MeshBasicMaterial,
  PCFShadowMap,
  PerspectiveCamera,
  PlaneGeometry,
  PMREMGenerator,
  Raycaster,
  Scene,
  SRGBColorSpace,
  Vector2,
  Vector3,
  WebGLRenderer,
  type Object3D,
  type Sprite,
} from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import { MAX_WORKBENCH_WIDTH, MIN_WORKBENCH_WIDTH, type AssetInstance } from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import { degToRad, type Quat, type Vec3 } from '../domain/math'
import { AXIS_6R, type RobotDefinition } from '../domain/robot'
import { createLabelSprite, SceneMaterials } from './sceneMaterials'
import { resolveScenePalette, type ScenePalette, type ThemeName } from './palette'
import { coneAlong, cylinderY, mesh, pruneSmallShadowCasters } from './primitives'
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
  /** 选中资产 / 目标后，滚轮（Shift=roll）按 ±15° 步进触发；目标只允许 yaw。 */
  onRotate?(axis: RotateAxis, deltaDeg: number): void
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
  callbacks?: WorkcellSceneCallbacks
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
  // 1024 + 软半径：阴影 pass 成本约为 2048 的 1/4；实测 bin 内底 / 台面阴影无条纹、无明显锯齿。
  mapSize: 1024,
  bias: -0.0004,
  normalBias: 0.02,
  radius: 2.5,
  cameraBounds: 4.4,
  cameraNear: 0.5,
  cameraFar: 14,
} as const

/** 选中机器人 / 夹爪 / 工作台 / 作业区不生成任何着色外壳；只有资产、目标、bin、conveyor 生成。 */
export const SELECTION_OVERLAY_EXCLUDED_IDS = ['robot', 'gripper', 'workbench', 'workArea'] as const

export function shouldShowSelectionOverlay(id: string | null): boolean {
  if (!id) return false
  return !(SELECTION_OVERLAY_EXCLUDED_IDS as readonly string[]).includes(id)
}

/** 滚轮旋转步进（度）、累计阈值（像素当量）与空闲重置时间（ms）。 */
export const WHEEL_ROTATE_STEP_DEG = 15
export const WHEEL_ROTATE_THRESHOLD = 80
export const WHEEL_ROTATE_IDLE_MS = 220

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

/** 默认 yaw；Shift 为 roll；目标只允许 yaw。 */
export function rotateAxisForWheel(shiftKey: boolean, targetOnly: boolean): RotateAxis {
  return shiftKey && !targetOnly ? 'roll' : 'yaw'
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

function disposeRigGeometries(root: Object3D): void {
  root.traverse((object) => {
    const node = object as Object3D & { geometry?: { dispose(): void } }
    node.geometry?.dispose()
  })
}

function disposeSprite(sprite: Sprite): void {
  const entry = sprite as Sprite & { userData: { disposeRefresh?: () => void } }
  entry.userData.disposeRefresh?.()
  const material = sprite.material as { map?: { dispose(): void }; dispose(): void }
  material.map?.dispose()
  material.dispose()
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
  private readonly axesGroup: Group
  private readonly axisLabels: Sprite[] = []
  private readonly environmentTexture: { dispose(): void } | null
  private readonly hemiLight: HemisphereLight
  private readonly keyLight: DirectionalLight
  private readonly rimLight: DirectionalLight
  private readonly resizeObserver: ResizeObserver
  private readonly selectionMaterial: MeshBasicMaterial
  private readonly invalidMaterial: MeshBasicMaterial
  private readonly callbacks: WorkcellSceneCallbacks
  private readonly raycaster = new Raycaster()
  private readonly movableIds: Set<string>
  private readonly overlayMeshes: Mesh[] = []

  private grid: GridHelper | null = null
  private trajectory: Line | null = null
  private trajectoryVisible = false
  private axisVisible = true
  private labelsVisible = true
  private palette: ScenePalette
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
    this.visibility = { ...options.visibility }
    this.selectedId = options.selectionId ?? null
    this.selectionInvalid = options.selectionInvalid ?? false
    this.labelsVisible = options.labelsVisible ?? true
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

    this.robotRig = createRobotRig(this.materials, this.cell.robotBase, this.robot)
    // 阴影 pass 优化：机械臂上的螺栓 / 线缆 / 小饰环等微小件不投影，外壳与连杆仍正常投影。
    pruneSmallShadowCasters(this.robotRig.root)
    this.robotRig.root.userData.selectableId = 'robot'
    this.robotRig.gripper.userData.selectableId = 'gripper'
    this.scene.add(this.robotRig.root)

    this.axesGroup = this.buildAxes()
    this.scene.add(this.axesGroup)

    this.applyVisibility(this.visibility)
    this.refreshSelectionOverlay()
    if (options.trajectoryWorldPoints) this.setTrajectory(options.trajectoryWorldPoints)

    canvas.addEventListener('pointerdown', this.handlePointerDown, { capture: true, passive: false })
    canvas.addEventListener('pointermove', this.handlePointerMove)
    canvas.addEventListener('pointerup', this.handlePointerEnd)
    canvas.addEventListener('pointercancel', this.handlePointerEnd)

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
    this.applyAxesLabelVisibility()
    if (this.selectedId && !shouldShowSelectionOverlay(this.selectedId)) this.refreshSelectionOverlay()
    this.markShadowDirty()
  }

  setWorkcell(cell: CellDefinition, assets: readonly AssetInstance[]): void {
    const previousWidth = this.cell.workbench.topSize[2]
    const nextWidth = cell.workbench.topSize[2]
    const nextKey = structureKey(assets)
    const structuralChange = nextKey !== this.assetKey
    this.cell = cell
    this.assets = assets
    this.assetKey = nextKey
    this.workcellObjects.setCell(cell, assets)
    this.applyVisibility(this.visibility)
    // 仅偏移 / 宽度变化时保留已有选中遮罩（拖动传送带 / 料箱时保留选中与红色非法遮罩）：
    // 遮罩网格是 bin / conveyor / asset 网格的子节点，随 group 平移自动跟随。
    if (structuralChange) this.refreshSelectionOverlay()
    if (nextWidth !== previousWidth && this.currentView !== null) this.setView(this.currentView)
  }

  setAssets(assets: readonly AssetInstance[]): void {
    const nextKey = structureKey(assets)
    const structuralChange = nextKey !== this.assetKey
    this.assetKey = nextKey
    this.assets = assets
    this.workcellObjects.setAssets(assets)
    this.applyVisibility(this.visibility)
    if (structuralChange) this.refreshSelectionOverlay()
  }

  setTargetPose(worldPosition: Vec3, quaternion: Quat, supportHalfHeight: number): void {
    // 目标图标 / 标签不参与阴影贴图（全部 castShadow=false），因此目标移动与箭头闪烁都不标脏阴影。
    this.workcellObjects.setTargetPose(worldPosition, quaternion, supportHalfHeight)
    this.markRenderDirty()
  }

  setLabelsVisible(visible: boolean): void {
    this.labelsVisible = visible
    this.workcellObjects.setLabelsVisible(visible)
    this.applyAxesLabelVisibility()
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

  private applyAxesLabelVisibility(): void {
    for (const label of this.axisLabels) label.visible = this.labelsVisible && this.axisVisible
  }

  private applyVisibility(visibility: Record<string, boolean>): void {
    this.visibility = { ...visibility }
    this.applyRobotVisibility(this.visibility)
    this.workcellObjects.setObjectVisibility(this.visibility)
    this.applyAxesLabelVisibility()
    this.markShadowDirty()
  }

  setVisibility(visibility: Record<string, boolean>): void {
    this.applyVisibility(visibility)
  }

  setAxesVisible(visible: boolean): void {
    if (this.axisVisible === visible) return
    this.axisVisible = visible
    this.axesGroup.visible = visible
    this.applyAxesLabelVisibility()
    // 坐标轴几何体会投射阴影，显隐变化需要重绘阴影贴图。
    this.markShadowDirty()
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
    if (id === 'target') return true
    return this.assets.some((asset) => asset.id === id)
  }

  private handleWheel = (event: WheelEvent): void => {
    if (this.disposed) return
    if (this.activePointerId !== null) return
    const targetOnly = this.selectedId === 'target'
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
    const axis = rotateAxisForWheel(event.shiftKey, targetOnly)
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
      this.callbacks.onRotate?.(axis, result.steps * WHEEL_ROTATE_STEP_DEG)
    }
  }

  /* ---------------------------------------------------------------- 指针拾取 / 拖拽 */

  private rayFromEvent(event: PointerEvent): SceneRay {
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
      freeLift: event.shiftKey,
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

  private pickSelectableId(event: PointerEvent): string | null {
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
    if (event.pointerType === 'mouse' && event.button !== 0) return
    const id = this.pickSelectableId(event)
    if (!id) {
      this.callbacks.onSelect?.(null)
      return
    }
    this.callbacks.onSelect?.(id)
    if (!this.movableIds.has(id) || !this.callbacks.onDragStart) return
    event.preventDefault()
    event.stopImmediatePropagation()
    this.activePointerId = event.pointerId
    this.wheelAccumulator = 0
    this.controls.enabled = false
    try {
      this.canvas.setPointerCapture(event.pointerId)
    } catch {
      // 指针捕获失败时仍按 canvas 内移动继续拖拽。
    }
    this.canvas.style.cursor = 'grabbing'
    this.callbacks.onDragStart(id, this.rayFromEvent(event))
  }

  private handlePointerMove = (event: PointerEvent): void => {
    const origin = this.pointerOrigin
    if (origin && origin.id === event.pointerId && this.controls.enabled) {
      // 用户手动旋转 / 平移相机后不再在宽度变化时强制重置视角。
      if (Math.hypot(event.clientX - origin.x, event.clientY - origin.y) > POINTER_ORBIT_THRESHOLD_PX) {
        this.currentView = null
      }
    }
    if (this.activePointerId !== event.pointerId) return
    this.callbacks.onDragMove?.(this.rayFromEvent(event))
  }

  private handlePointerEnd = (event: PointerEvent): void => {
    if (this.pointerOrigin && this.pointerOrigin.id === event.pointerId) this.pointerOrigin = null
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

  private buildAxes(): Group {
    const group = new Group()
    group.name = 'Base coordinate axes'
    const originX = this.cell.robotBase[0] - 0.42
    const originY = this.cell.tableTopY + 0.014
    const originZ = this.cell.robotBase[2] + 0.28
    group.position.set(originX, originY, originZ)

    const axisLength = 0.2
    const axisData: Array<{ role: 'axisX' | 'axisY' | 'axisZ'; rotation: [number, number, number]; labelOffset: [number, number, number]; label: string }> = [
      { role: 'axisX', rotation: [0, 0, -Math.PI / 2], labelOffset: [0.26, 0, 0], label: 'X' },
      { role: 'axisY', rotation: [0, 0, 0], labelOffset: [0, 0.27, 0], label: 'Y' },
      { role: 'axisZ', rotation: [Math.PI / 2, 0, 0], labelOffset: [0, 0, 0.26], label: 'Z' },
    ]

    for (const item of axisData) {
      const material = this.materials.standard(item.role, { metalness: 0.2, roughness: 0.4 }, { role: item.role, intensity: 0.55 })
      const axis = new Group()
      axis.rotation.set(...item.rotation)
      axis.add(cylinderY(0.0055, 0.0055, axisLength, material, [0, axisLength / 2, 0], 12))
      axis.add(coneAlong(0.017, 0.052, 'y', material, [0, axisLength + 0.026, 0]))
      group.add(axis)
      const label = createLabelSprite(this.materials, item.label, { width: 0.115, panel: false, role: item.role })
      label.position.set(...item.labelOffset)
      group.add(label)
      this.axisLabels.push(label)
    }
    const caption = createLabelSprite(this.materials, 'BASE FRAME', { width: 0.38, role: 'labelMuted' })
    caption.position.set(0.04, -0.045, 0.08)
    group.add(caption)
    this.axisLabels.push(caption)
    return group
  }

  setTrajectory(worldPoints: Vec3[]): void {
    this.markRenderDirty()
    if (this.trajectory) {
      this.scene.remove(this.trajectory)
      this.trajectory.geometry.dispose()
      const material = this.trajectory.material as LineBasicMaterial
      material.dispose()
      this.trajectory = null
    }
    if (worldPoints.length < 2) return
    const geometry = new BufferGeometry()
    const values: number[] = []
    for (const point of worldPoints) values.push(point[0], point[1], point[2])
    geometry.setAttribute('position', new Float32BufferAttribute(values, 3))
    const material = new LineBasicMaterial({
      color: this.palette.target,
      transparent: true,
      opacity: 0.76,
      depthWrite: false,
      depthTest: false,
    })
    const line = new Line(geometry, material)
    line.renderOrder = 3
    line.visible = this.trajectoryVisible
    this.scene.add(line)
    this.trajectory = line
  }

  setTrajectoryVisible(visible: boolean): void {
    this.trajectoryVisible = visible
    if (this.trajectory) this.trajectory.visible = visible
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
    if (this.trajectory) (this.trajectory.material as LineBasicMaterial).color.set(this.palette.target)
    this.rebuildGrid(this.palette)
    // 标签 / 计数牌贴图通过 SceneMaterials.onRefresh 重绘；阴影贴图随之更新一次。
    this.markShadowDirty()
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
    // 动画（皮带纹理偏移、目标箭头闪烁）始终按真实时间推进；是否真正渲染由 dirty / 空闲节流决定。
    this.workcellObjects.update((now - this.startedAt) / 1000)
    this.axesGroup.visible = this.axisVisible
    const idleAnimationDue = now - this.lastRenderAt >= IDLE_RENDER_INTERVAL_MS
    // 按需渲染：状态 / 相机变化立即渲染；空闲时只以约 15 fps 渲染闪烁箭头与皮带纹理。
    if (this.renderDirty || idleAnimationDue) {
      // 按需阴影：只有标脏的帧才让 WebGLShadowMap 重绘；相机环绕 / 箭头闪烁 / 皮带纹理都不标脏。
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

    this.clearSelectionOverlay()
    this.workcellObjects.dispose()
    disposeRigGeometries(this.robotRig.root)
    for (const label of this.axisLabels) disposeSprite(label)
    this.axisLabels.length = 0
    this.scene.remove(this.axesGroup)
    if (this.grid) {
      this.scene.remove(this.grid)
      this.grid.geometry.dispose()
      ;(this.grid.material as LineBasicMaterial).dispose()
      this.grid = null
    }
    if (this.trajectory) {
      this.scene.remove(this.trajectory)
      this.trajectory.geometry.dispose()
      ;(this.trajectory.material as LineBasicMaterial).dispose()
      this.trajectory = null
    }
    this.materials.dispose()
    this.environmentTexture?.dispose()
    this.scene.environment = null
    this.renderer.dispose()
    this.canvas.width = 1
    this.canvas.height = 1
  }
}
