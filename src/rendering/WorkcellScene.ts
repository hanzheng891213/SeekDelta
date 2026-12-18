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
  PCFShadowMap,
  PerspectiveCamera,
  PlaneGeometry,
  PMREMGenerator,
  Scene,
  SRGBColorSpace,
  Vector3,
  WebGLRenderer,
  type Object3D,
} from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import type { CellDefinition, SceneObjectId } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import { AXIS_6R, type RobotDefinition } from '../domain/robot'
import { createLabelSprite, SceneMaterials } from './sceneMaterials'
import { resolveScenePalette, type ScenePalette, type ThemeName } from './palette'
import { coneAlong, cylinderY, mesh } from './primitives'
import { createRobotRig, type RobotRig } from './robotRig'
import { createWorkcellObjects, type WorkcellObjects } from './workcellObjects'

export type CameraView = 'iso' | 'front' | 'top'

export interface WorkcellSceneOptions {
  theme: ThemeName
  robot: RobotDefinition
  cell: CellDefinition
  visibility: Record<SceneObjectId, boolean>
  trajectoryWorldPoints?: Vec3[]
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

/**
 * 3D 渲染编排：只负责把仿真状态映射到 Three.js 对象，不修改运动学或轨迹结果。
 */
export class WorkcellScene {
  private readonly canvas: HTMLCanvasElement
  private readonly container: HTMLElement
  private readonly robot: RobotDefinition
  private readonly cell: CellDefinition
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

  constructor(canvas: HTMLCanvasElement, container: HTMLElement, options: WorkcellSceneOptions) {
    this.canvas = canvas
    this.container = container
    this.robot = options.robot ?? AXIS_6R
    this.cell = options.cell
    this.palette = resolveScenePalette(options.theme)

    this.renderer = new WebGLRenderer({
      canvas,
      antialias: true,
      powerPreference: 'high-performance',
    })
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
    this.controls.maxDistance = 8.5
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

    this.keyLight = new DirectionalLight(0xffffff, 2.2)
    this.keyLight.position.set(3.2, 4.6, 3.1)
    this.keyLight.target.position.set(0.2, 0.85, 0.02)
    this.keyLight.castShadow = true
    this.keyLight.shadow.mapSize.set(2048, 2048)
    this.keyLight.shadow.camera.left = -3.5
    this.keyLight.shadow.camera.right = 3.5
    this.keyLight.shadow.camera.top = 3.5
    this.keyLight.shadow.camera.bottom = -3.5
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

    const floorMaterial = this.materials.standard('floor', { metalness: 0, roughness: 0.97 })
    const floor = mesh(new PlaneGeometry(13, 13), floorMaterial, [0.1, -0.012, 0], [-Math.PI / 2, 0, 0], false, true)
    floor.receiveShadow = true
    this.scene.add(floor)
    this.rebuildGrid(this.palette)

    this.workcellObjects = createWorkcellObjects(this.materials, this.cell)
    this.scene.add(this.workcellObjects.root)

    this.robotRig = createRobotRig(this.materials, this.cell.robotBase, this.robot)
    this.scene.add(this.robotRig.root)

    this.axesGroup = this.buildAxes()
    this.scene.add(this.axesGroup)

    this.applyVisibility(options.visibility)
    if (options.trajectoryWorldPoints) this.setTrajectory(options.trajectoryWorldPoints)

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

  setWorkpiecePose(worldPosition: Vec3, quaternion: Quat): void {
    this.workcellObjects.setWorkpiecePose(worldPosition, quaternion)
  }

  setTargetPose(worldPosition: Vec3, quaternion: Quat): void {
    this.workcellObjects.setTargetPose(worldPosition, quaternion)
  }

  private applyVisibility(visibility: Record<SceneObjectId, boolean>): void {
    this.robotRig.root.visible = visibility.robot
    this.robotRig.gripper.visible = visibility.gripper
    this.workcellObjects.groups.workbench.visible = visibility.workbench
    this.workcellObjects.groups.bin.visible = visibility.bin
    this.workcellObjects.groups.conveyor.visible = visibility.conveyor
    this.workcellObjects.groups.workpiece.visible = visibility.workpiece
    this.workcellObjects.groups.obstacle.visible = visibility.obstacle
    this.workcellObjects.groups.target.visible = visibility.target
    this.workcellObjects.groups.workArea.visible = visibility.workArea
  }

  setVisibility(visibility: Record<SceneObjectId, boolean>): void {
    this.applyVisibility(visibility)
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

  setTheme(theme: ThemeName): void {
    this.palette = resolveScenePalette(theme)
    ;(this.scene.background as Color).set(this.palette.stageBg)
    this.materials.setPalette(this.palette)
    this.hemiLight.color.set(this.palette.label)
    this.hemiLight.groundColor.set(this.palette.stageBg)
    this.rimLight.color.set(this.palette.stageAccent)
    if (this.trajectory) (this.trajectory.material as LineBasicMaterial).color.set(this.palette.target)
    this.rebuildGrid(this.palette)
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
    // 场景内仍引用材质库之外的贴图材质（传送带、警示斜纹）由 workcellObjects.dispose 释放。
    this.environmentTexture?.dispose()
    this.scene.environment = null
    this.renderer.dispose()
    this.canvas.width = 1
    this.canvas.height = 1
  }
}
