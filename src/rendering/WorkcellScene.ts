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
} from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import type { AssetInstance } from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import { AXIS_6R, type RobotDefinition } from '../domain/robot'
import { createLabelSprite, SceneMaterials } from './sceneMaterials'
import { resolveScenePalette, type ScenePalette, type ThemeName } from './palette'
import { coneAlong, cylinderY, mesh } from './primitives'
import { createRobotRig, type RobotRig } from './robotRig'
import { createWorkcellObjects, type WorkcellObjects } from './workcellObjects'

export type CameraView = 'iso' | 'front' | 'top'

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
}

export interface WorkcellSceneOptions {
  theme: ThemeName
  robot: RobotDefinition
  cell: CellDefinition
  assets: readonly AssetInstance[]
  visibility: Record<string, boolean>
  selectionId?: string | null
  selectionInvalid?: boolean
  movableIds?: readonly string[]
  trajectoryWorldPoints?: Vec3[]
  callbacks?: WorkcellSceneCallbacks
}

interface CameraPreset {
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

const CAMERA_PRESETS: Record<CameraView, CameraPreset> = {
  iso: { position: [1.95, 2.22, 4.25], target: [0.1, 1.0, 0.04] },
  front: { position: [0.18, 1.3, 4.65], target: [0.18, 0.98, 0.04] },
  top: { position: [0.18, 5.3, 0.62], target: [0.18, 0.82, 0.04] },
}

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

/**
 * 3D 渲染编排：只负责把仿真状态映射到 Three.js 对象，不修改运动学或轨迹结果。
 * 选择遮罩通过在每个网格下添加共享几何的子网格实现，随关节、物理与拖拽实时更新。
 */
export class WorkcellScene {
  private readonly canvas: HTMLCanvasElement
  private readonly container: HTMLElement
  private readonly robot: RobotDefinition
  private cell: CellDefinition
  private assets: readonly AssetInstance[]
  private assetKey = ''
  private visibility: Record<string, boolean> = {}
  private readonly renderer: WebGLRenderer
  private readonly camera: PerspectiveCamera
  private readonly scene: Scene
  private readonly controls: OrbitControls
  private readonly materials: SceneMaterials
  private readonly robotRig: RobotRig
  private readonly workcellObjects: WorkcellObjects
  private readonly axesGroup: Group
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
  private palette: ScenePalette
  private cameraTween: CameraTween | null = null
  private animationHandle = 0
  private readonly startedAt = performance.now()
  private disposed = false
  private resizeWidth = 0
  private resizeHeight = 0
  private selectedId: string | null = null
  private selectionInvalid = false
  private activePointerId: number | null = null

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
    this.movableIds = new Set(options.movableIds ?? [...options.assets.map((asset) => asset.id), 'target'])
    this.callbacks = options.callbacks ?? {}
    this.palette = resolveScenePalette()

    this.renderer = new WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' })
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
    this.renderer.outputColorSpace = SRGBColorSpace
    this.renderer.toneMapping = ACESFilmicToneMapping
    this.renderer.toneMappingExposure = 0.94
    this.renderer.shadowMap.enabled = true
    this.renderer.shadowMap.type = PCFShadowMap

    this.scene = new Scene()
    this.scene.background = new Color(this.palette.stageBg)

    this.camera = new PerspectiveCamera(35, 1.25, 0.05, 60)
    this.camera.position.set(...CAMERA_PRESETS.iso.position)

    this.controls = new OrbitControls(this.camera, canvas)
    this.controls.target.set(...CAMERA_PRESETS.iso.target)
    this.controls.enableDamping = true
    this.controls.dampingFactor = 0.085
    this.controls.enablePan = true
    this.controls.screenSpacePanning = true
    this.controls.minDistance = 1.6
    this.controls.maxDistance = 10
    this.controls.minPolarAngle = 0.05
    this.controls.maxPolarAngle = Math.PI / 2 - 0.04
    this.controls.rotateSpeed = 0.72
    this.controls.zoomSpeed = 0.85
    this.controls.panSpeed = 0.7
    this.controls.addEventListener('start', this.handleControlStart)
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
    this.keyLight.shadow.mapSize.set(2048, 2048)
    this.keyLight.shadow.camera.left = -3.8
    this.keyLight.shadow.camera.right = 3.8
    this.keyLight.shadow.camera.top = 3.8
    this.keyLight.shadow.camera.bottom = -3.8
    this.keyLight.shadow.camera.near = 0.5
    this.keyLight.shadow.camera.far = 12
    this.keyLight.shadow.bias = -0.00035
    this.keyLight.shadow.normalBias = 0.018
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

    this.robotRig = createRobotRig(this.materials, this.cell.robotBase, this.robot)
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

  private handleControlStart = (): void => {
    this.cameraTween = null
  }

  private rebuildGrid(palette: ScenePalette): void {
    if (this.grid) {
      this.scene.remove(this.grid)
      this.grid.geometry.dispose()
      const material = this.grid.material as LineBasicMaterial | LineBasicMaterial[]
      if (Array.isArray(material)) material.forEach((item) => item.dispose())
      else material.dispose()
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
    const axisData: Array<{ role: 'axisX' | 'axisY' | 'axisZ'; axis: 'x' | 'y' | 'z'; rotation: [number, number, number]; labelOffset: [number, number, number]; label: string }> = [
      { role: 'axisX', axis: 'x', rotation: [0, 0, -Math.PI / 2], labelOffset: [0.26, 0, 0], label: 'X' },
      { role: 'axisY', axis: 'y', rotation: [0, 0, 0], labelOffset: [0, 0.27, 0], label: 'Y' },
      { role: 'axisZ', axis: 'z', rotation: [Math.PI / 2, 0, 0], labelOffset: [0, 0, 0.26], label: 'Z' },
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
    }
    const caption = createLabelSprite(this.materials, 'BASE FRAME', { width: 0.38, role: 'labelMuted' })
    caption.position.set(0.04, -0.045, 0.08)
    group.add(caption)
    return group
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
  }

  setView(view: CameraView, immediate = false): void {
    const preset = CAMERA_PRESETS[view]
    const toPosition = new Vector3(...preset.position)
    const toTarget = new Vector3(...preset.target)
    if (immediate) {
      this.cameraTween = null
      this.camera.position.copy(toPosition)
      this.controls.target.copy(toTarget)
      this.controls.update()
      return
    }
    this.cameraTween = {
      fromPosition: this.camera.position.clone(),
      toPosition,
      fromTarget: this.controls.target.clone(),
      toTarget,
      startedAt: performance.now(),
      duration: 560,
      view,
    }
  }

  setRobotState(joints: readonly number[], aperture: number): void {
    this.robotRig.setJoints(joints)
    this.robotRig.setAperture(aperture)
  }

  setWorkcell(cell: CellDefinition, assets: readonly AssetInstance[]): void {
    this.clearSelectionOverlay()
    this.cell = cell
    this.assets = assets
    this.assetKey = structureKey(assets)
    this.workcellObjects.setCell(cell, assets)
    this.applyVisibility(this.visibility)
    this.refreshSelectionOverlay()
  }

  setAssets(assets: readonly AssetInstance[]): void {
    const nextKey = structureKey(assets)
    const structuralChange = nextKey !== this.assetKey
    if (structuralChange) this.clearSelectionOverlay()
    this.assetKey = nextKey
    this.assets = assets
    this.workcellObjects.setAssets(assets)
    this.applyVisibility(this.visibility)
    if (structuralChange) this.refreshSelectionOverlay()
  }

  setTargetPose(worldPosition: Vec3, quaternion: Quat, supportHalfHeight: number): void {
    this.workcellObjects.setTargetPose(worldPosition, quaternion, supportHalfHeight)
  }

  private applyRobotVisibility(visibility: Record<string, boolean>): void {
    this.robotRig.root.visible = true
    setMeshesVisible(this.robotRig.root, visibility.robot ?? true, this.robotRig.gripper)
    this.robotRig.gripper.visible = visibility.gripper ?? true
  }

  private applyVisibility(visibility: Record<string, boolean>): void {
    this.visibility = { ...visibility }
    this.applyRobotVisibility(visibility)
    this.workcellObjects.groups.workbench.visible = visibility.workbench ?? true
    this.workcellObjects.groups.bin.visible = visibility.bin ?? true
    this.workcellObjects.groups.conveyor.visible = visibility.conveyor ?? true
    this.workcellObjects.groups.target.visible = visibility.target ?? true
    this.workcellObjects.groups.workArea.visible = visibility.workArea ?? true
    for (const asset of this.assets) {
      const group = this.workcellObjects.getAssetGroup(asset.id)
      if (group) group.visible = visibility[asset.id] ?? true
    }
  }

  setVisibility(visibility: Record<string, boolean>): void {
    this.applyVisibility(visibility)
  }

  setInteractivity(selectedId: string | null, invalid: boolean, movableIds: readonly string[]): void {
    this.movableIds.clear()
    for (const id of movableIds) this.movableIds.add(id)
    if (this.selectedId === selectedId && this.selectionInvalid === invalid) return
    this.selectedId = selectedId
    this.selectionInvalid = invalid
    this.refreshSelectionOverlay()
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

  private refreshSelectionOverlay(): void {
    this.clearSelectionOverlay()
    if (!this.selectedId) return
    const root = this.resolveSelectionRoot(this.selectedId)
    if (!root) return
    const exclude = this.selectedId === 'robot' ? this.robotRig.gripper : undefined
    const material = this.selectionInvalid ? this.invalidMaterial : this.selectionMaterial
    for (const surface of collectMeshes(root, exclude)) {
      const shell = new Mesh(surface.geometry, material)
      shell.name = 'selection-overlay'
      shell.userData.selectionOverlay = true
      shell.raycast = () => undefined
      shell.renderOrder = (surface.renderOrder ?? 0) + 5
      surface.add(shell)
      this.overlayMeshes.push(shell)
    }
  }

  setAxesVisible(visible: boolean): void {
    this.axisVisible = visible
    this.axesGroup.visible = visible
  }

  setTrajectory(worldPoints: Vec3[]): void {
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
  }

  setTheme(_theme: ThemeName): void {
    this.palette = resolveScenePalette()
    ;(this.scene.background as Color).set(this.palette.stageBg)
    this.materials.setPalette(this.palette)
    this.hemiLight.color.set(this.palette.label)
    this.hemiLight.groundColor.set(this.palette.stageBg)
    this.rimLight.color.set(this.palette.stageAccent)
    if (this.trajectory) (this.trajectory.material as LineBasicMaterial).color.set(this.palette.target)
    this.rebuildGrid(this.palette)
  }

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
    if (this.activePointerId !== event.pointerId) return
    this.callbacks.onDragMove?.(this.rayFromEvent(event))
  }

  private handlePointerEnd = (event: PointerEvent): void => {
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

  private loop = (now: number): void => {
    if (this.disposed) return
    if (this.cameraTween) {
      const tween = this.cameraTween
      const u = Math.min(1, (now - tween.startedAt) / tween.duration)
      const eased = u * u * (3 - 2 * u)
      this.camera.position.lerpVectors(tween.fromPosition, tween.toPosition, eased)
      this.controls.target.lerpVectors(tween.fromTarget, tween.toTarget, eased)
      if (u >= 1) this.cameraTween = null
    }
    this.controls.update()
    this.workcellObjects.update((now - this.startedAt) / 1000)
    this.axesGroup.visible = this.axisVisible
    this.renderer.render(this.scene, this.camera)
    this.animationHandle = requestAnimationFrame(this.loop)
  }

  dispose(): void {
    if (this.disposed) return
    this.disposed = true
    cancelAnimationFrame(this.animationHandle)
    this.resizeObserver.disconnect()
    this.controls.removeEventListener('start', this.handleControlStart)
    this.controls.dispose()
    this.canvas.removeEventListener('pointerdown', this.handlePointerDown, { capture: true })
    this.canvas.removeEventListener('pointermove', this.handlePointerMove)
    this.canvas.removeEventListener('pointerup', this.handlePointerEnd)
    this.canvas.removeEventListener('pointercancel', this.handlePointerEnd)

    this.clearSelectionOverlay()
    this.workcellObjects.dispose()
    this.robotRig.root.traverse((object: Object3D) => {
      const node = object as Object3D & { geometry?: { dispose(): void } }
      node.geometry?.dispose()
    })
    if (this.trajectory) {
      this.scene.remove(this.trajectory)
      this.trajectory.geometry.dispose()
      ;(this.trajectory.material as LineBasicMaterial).dispose()
    }
    this.materials.dispose()
    this.environmentTexture?.dispose()
    this.scene.environment = null
    this.renderer.dispose()
    this.canvas.width = 1
    this.canvas.height = 1
  }
}
