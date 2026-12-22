/**
 * V0.1-1 / V0.1-2 独立预研核验页的核心：显式 AXIS-6R 模型 → FK 计算 → Three.js 场景读回。
 *
 * 约束：
 * - 机器人、关节、TCP 全部来自 src/domain/robot.ts 的 AXIS_6R 与 createRobotRig，不另写一套模型。
 * - 计算侧只调用 forwardKinematics；渲染侧只从 rig.root / jointGroups / tcpAnchor 的真实
 *   Three.js 对象 getWorldPosition / getWorldQuaternion 读回，再按基座世界原点换算到基座系。
 * - 单位：内核 m / rad；界面输入与显示用 deg，换算只发生在边界。
 * - 覆盖层（基座三轴、关节中心/轴、TCP 标记/坐标系、文字标签）都是真实挂在场景图里的
 *   ArrowHelper / Mesh / Sprite；本模块不修改主应用或 robotRig。
 */
import {
  ACESFilmicToneMapping,
  ArrowHelper,
  CanvasTexture,
  Color,
  CylinderGeometry,
  DirectionalLight,
  GridHelper,
  HemisphereLight,
  LineBasicMaterial,
  LinearFilter,
  Mesh,
  MeshBasicMaterial,
  MeshStandardMaterial,
  Object3D,
  PerspectiveCamera,
  PlaneGeometry,
  PMREMGenerator,
  Quaternion,
  REVISION,
  Scene,
  SphereGeometry,
  Sprite,
  SpriteMaterial,
  SRGBColorSpace,
  Vector3,
  WebGLRenderer,
} from 'three'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import { degToRad, radToDeg, type Quat, type Vec3 } from '../domain/math'
import { AXIS_6R, type RobotDefinition } from '../domain/robot'
import { forwardKinematics, type ForwardKinematics } from '../simulation/kinematics'
import { createRobotRig, type RobotRig } from '../rendering/robotRig'
import { SceneMaterials } from '../rendering/sceneMaterials'
import { resolveScenePalette, type ScenePalette } from '../rendering/palette'

/** Three.js 场景里机器人根节点的平移（即“场景坐标 = 基座世界原点 + 基座系坐标”的映射原点）。 */
export const V01_BASE_POSITION: readonly [number, number, number] = [0.42, 0, -0.28]
export const V01_TOLERANCE = { position: 1e-9, orientation: 1e-9, axis: 1e-9 } as const
export const V01_INDEPENDENCE_DELTA_RAD = 0.2
const NEAR_LIMIT_DEG = 5

export type V01PresetName = 'zero' | 'safe' | 'general' | 'near-singular' | 'limit'
export type V01PoseName = V01PresetName | 'custom'
export type V01StatusState = 'ok' | 'clamped' | 'rejected'
export type V01OperationStatus = 'applied' | 'clamped' | 'rejected'

export interface V01Preset {
  name: V01PresetName
  label: string
  note: string
  jointsDeg: readonly number[]
}

/** 核验预设：零位、配置内安全位、一般位形、近奇异与限位附近（全部在模型限位内）。 */
export const V01_PRESETS: readonly V01Preset[] = [
  { name: 'zero', label: '零位', note: '全零位，TCP=(1.08, 0.34, 0) m，单位姿态', jointsDeg: [0, 0, 0, 0, 0, 0] },
  { name: 'safe', label: '安全位', note: '来自 AXIS_6R.homeJointsDeg', jointsDeg: AXIS_6R.homeJointsDeg },
  { name: 'general', label: '一般位形', note: '六轴均非零，J4/J6 同时影响位置与姿态', jointsDeg: [32, -28, 48, 35, -52, 25] },
  { name: 'near-singular', label: '近奇异', note: 'J5=3°，J4 与 J6 世界轴接近共线', jointsDeg: [24, -22, 38, 18, 3, -28] },
  { name: 'limit', label: '限位附近', note: 'J5=156°、J6=176° 接近模型上限', jointsDeg: [35, -38, 58, 172, 156, 176] },
]

const BASE_AXIS_NAMES = ['v01:base-axis-X', 'v01:base-axis-Y', 'v01:base-axis-Z'] as const
const JOINT_CENTER_PREFIX = 'v01:joint-center-'
const JOINT_AXIS_PREFIX = 'v01:joint-axis-'
const TCP_MARKER_NAME = 'v01:tcp-marker'
const TCP_AXIS_NAMES = ['v01:tcp-axis-X', 'v01:tcp-axis-Y', 'v01:tcp-axis-Z'] as const
const TCP_AXIS_LABELS = ['X', 'Y', 'Z'] as const
const LABEL_TEXTS = ['BASE', 'X', 'Y', 'Z', 'J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'TCP'] as const
const LABEL_PREFIX = 'v01:label-'
/**
 * J1..J6 文字标签相对关节中心的世界偏移（基座系，m）。标签挂在 rig.root 上、每次更新由
 * jointGroups 的场景读回位置摆放，使手腕三个近邻关节在零位与一般位形下都不互相遮挡；
 * 中心小球与轴箭头仍直接挂在关节旋转前父级上。
 */
const JOINT_LABEL_OFFSETS: readonly (readonly [number, number, number])[] = [
  [0.07, 0.07, 0.05],
  [0.075, 0.065, 0.05],
  [0.08, 0.065, 0.05],
  [-0.05, 0.15, 0.04],
  [-0.07, -0.22, 0.07],
  [0.075, 0.12, 0.07],
]
const TCP_LABEL_OFFSET: readonly [number, number, number] = [0.11, 0.05, 0.01]

// ---------------------------------------------------------------------------
// 公开数据结构（全部为可序列化的普通对象）
// ---------------------------------------------------------------------------

export interface V01JointValue {
  id: string
  label: string
  name: string
  position: Vec3
  axis: Vec3
  quaternion: Quat
}

export interface V01FkSnapshot {
  joints: V01JointValue[]
  /** 关节自身旋转后的坐标系姿态（= 下一关节旋转前姿态；末关节取 TCP 姿态）。 */
  postJointQuaternions: Quat[]
  tcp: { position: Vec3; quaternion: Quat }
}

export interface V01SceneJointSnapshot extends V01JointValue {
  worldPosition: Vec3
  /** 旋转前父级世界姿态换算到基座系，对应 FK joints[i].quaternion。 */
  parentWorldQuaternion: Quat
  /** 关节自身旋转组 jointGroups[i] 的世界姿态换算到基座系，对应 FK postJointQuaternions[i]。 */
  postRotationQuaternion: Quat
  postRotationWorldQuaternion: Quat
  localAxis: Vec3
}

export interface V01SceneSnapshot {
  base: { position: Vec3; quaternion: Quat; worldPosition: Vec3; worldQuaternion: Quat }
  joints: V01SceneJointSnapshot[]
  tcp: { position: Vec3; quaternion: Quat; worldPosition: Vec3; worldQuaternion: Quat }
  root: { name: string; localPosition: Vec3; worldPosition: Vec3; worldQuaternion: Quat }
}

export interface V01Residuals {
  basePosition: number
  baseOrientation: number
  jointPositions: number[]
  jointOrientations: number[]
  jointPostOrientations: number[]
  jointAxes: number[]
  tcpPosition: number
  tcpOrientation: number
  maxPosition: number
  maxOrientation: number
  maxAxis: number
  max: number
}

export interface V01ArrowSnapshot {
  name: string
  label: string
  visible: boolean
  originWorld: Vec3
  directionWorld: Vec3
  baseDirection: Vec3
}

export interface V01LabelSnapshot {
  name: string
  text: string
  visible: boolean
  inView: boolean
  ndc: Vec3
  worldPosition: Vec3
}

export interface V01OverlaysSnapshot {
  counts: { baseAxes: number; jointCenters: number; jointAxes: number; tcpAxes: number; tcpMarker: number; labels: number }
  expected: { baseAxes: number; jointCenters: number; jointAxes: number; tcpAxes: number; tcpMarker: number; labels: number }
  baseAxes: V01ArrowSnapshot[]
  jointCenters: { name: string; index: number; visible: boolean; worldPosition: Vec3; basePosition: Vec3 }[]
  jointAxes: (V01ArrowSnapshot & { index: number; baseAxis: Vec3 })[]
  tcpMarker: { name: string; visible: boolean; worldPosition: Vec3; basePosition: Vec3 } | null
  tcpAxes: V01ArrowSnapshot[]
  labels: V01LabelSnapshot[]
  missing: string[]
  labelsOutOfView: string[]
  allPresent: boolean
  allVisible: boolean
}

export interface V01NearLimitJoint {
  index: number
  id: string
  side: 'min' | 'max'
  marginDeg: number
}

export interface V01Snapshot {
  ready: boolean
  page: {
    name: string
    scope: string
    model: string
    units: { length: string; angle: string; inputAngle: string }
    mapping: string
  }
  poseName: V01PoseName
  poseLabel: string
  poseNote: string
  jointsDeg: number[]
  jointsRad: number[]
  limitsDeg: [number, number][]
  status: { state: V01StatusState; message: string; sequence: number }
  fk: V01FkSnapshot
  scene: V01SceneSnapshot
  residuals: V01Residuals
  checks: {
    jointCount: number
    activeDof: number
    poseWithinLimits: boolean
    jointsWithinLimits: boolean[]
    nearLimitJoints: V01NearLimitJoint[]
    finite: boolean
    fkSceneConsistent: boolean
    overlaysComplete: boolean
    overlaysVisible: boolean
    tolerance: { position: number; orientation: number; axis: number }
  }
  overlays: V01OverlaysSnapshot
  base: { position: Vec3; worldPosition: Vec3 }
}

export interface V01SetResult {
  ok: boolean
  status: V01OperationStatus
  message: string
  poseName: V01PoseName
  requestedDeg?: number[]
  appliedDeg: number[]
  appliedRad: number[]
  clampedIndices: number[]
  error?: string
}

interface DeltaJoint {
  index: number
  id: string
  positionDelta: number
  preOrientationDelta: number
  postOrientationDelta: number
  changed: boolean
}

export interface V01JointIndependence {
  index: number
  id: string
  label: string
  directionRad: number
  directionDeg: number
  selfRotationChanged: boolean
  selfRotationDelta: number
  selfRotationMatchesCommand: boolean
  selfPositionDelta: number
  selfPositionStable: boolean
  upstreamUnchanged: boolean
  upstreamCount: number
  upstreamMaxPositionDelta: number
  upstreamMaxOrientationDelta: number
  downstreamChanged: boolean
  downstreamJointsChanged: boolean
  downstreamPositionChanged: boolean
  downstreamOrientationChanged: boolean
  downstreamMaxPositionDelta: number
  downstreamMaxOrientationDelta: number
  downstreamJoints: DeltaJoint[]
  tcpPositionChanged: boolean
  tcpOrientationChanged: boolean
  tcpPositionDelta: number
  tcpOrientationDelta: number
  sceneUpstreamUnchanged: boolean
  sceneDownstreamChanged: boolean
  sceneSelfRotationDelta: number
  sceneTcpPositionDelta: number
  sceneTcpOrientationDelta: number
  residualMax: number
  sceneMatchesFk: boolean
  ok: boolean
}

export interface V01IndependenceReport {
  ok: boolean
  passed: number
  total: number
  deltaRad: number
  basePoseName: V01PoseName
  baseJointsDeg: number[]
  joints: V01JointIndependence[]
  restored: { jointsMatchBaseline: boolean; residualMax: number; ok: boolean }
  summary: string
}

export interface V01RendererInfo {
  webgl2: boolean
  version: string
  shadingLanguageVersion: string
  renderer: string
  vendor: string
  canvas: { width: number; height: number; clientWidth: number; clientHeight: number }
  pixelRatio: number
  frames: number
  threeRevision: string
}

export interface V01LabOptions {
  canvas: HTMLCanvasElement
  container: HTMLElement
  onChange?: (snapshot: V01Snapshot) => void
}

// ---------------------------------------------------------------------------
// 与坐标/数值有关的小工具（不依赖任何场景状态）
// ---------------------------------------------------------------------------

function roundDeg(value: number): number {
  return Math.round(value * 1e9) / 1e9
}

function cloneVec(v: Vec3): Vec3 {
  return [v[0], v[1], v[2]]
}

function cloneQuat(q: Quat): Quat {
  return [q[0], q[1], q[2], q[3]]
}

function vecDistance(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])
}

/** 两向量夹角（rad）；使用 atan2(|a×b|, a·b)，在近平行时仍保持数值稳定。 */
function vecAngle(a: Vec3, b: Vec3): number {
  const la = Math.hypot(a[0], a[1], a[2])
  const lb = Math.hypot(b[0], b[1], b[2])
  if (la === 0 || lb === 0) return 0
  const ax = a[0] / la
  const ay = a[1] / la
  const az = a[2] / la
  const bx = b[0] / lb
  const by = b[1] / lb
  const bz = b[2] / lb
  const cx = ay * bz - az * by
  const cy = az * bx - ax * bz
  const cz = ax * by - ay * bx
  return Math.atan2(Math.hypot(cx, cy, cz), ax * bx + ay * by + az * bz)
}

/**
 * 四元数姿态差（rad）。先做相对四元数 a·conj(b)，再用 2·atan2(|vec|, |w|)；
 * 不用 acos(dot)——dot 在 1 附近会放大到 1e-8 量级，掩盖真实的 1e-16 残差。
 */
function quatAngle(a: Quat, b: Quat): number {
  const la = Math.hypot(a[0], a[1], a[2], a[3]) || 1
  const lb = Math.hypot(b[0], b[1], b[2], b[3]) || 1
  const ax = a[0] / la
  const ay = a[1] / la
  const az = a[2] / la
  const aw = a[3] / la
  const bx = b[0] / lb
  const by = b[1] / lb
  const bz = b[2] / lb
  const bw = b[3] / lb
  // d = a · conj(b)
  const dx = -aw * bx + ax * bw - ay * bz + az * by
  const dy = -aw * by + ax * bz + ay * bw - az * bx
  const dz = -aw * bz - ax * by + ay * bx + az * bw
  const dw = aw * bw + ax * bx + ay * by + az * bz
  return 2 * Math.atan2(Math.hypot(dx, dy, dz), Math.abs(dw))
}

function deepFinite(value: unknown, seen = new Set<object>()): boolean {
  if (typeof value === 'number') return Number.isFinite(value)
  if (value === null || typeof value !== 'object') return true
  if (seen.has(value)) return true
  seen.add(value)
  if (Array.isArray(value)) return value.every((item) => deepFinite(item, seen))
  return Object.values(value as Record<string, unknown>).every((item) => deepFinite(item, seen))
}

/** FK 各关节“旋转后”的姿态：i<n-1 取下一关节旋转前姿态，末关节取 TCP 姿态。 */
function postJointQuaternions(fk: ForwardKinematics): Quat[] {
  const count = fk.joints.length
  return Array.from({ length: count }, (_, index) =>
    cloneQuat(index < count - 1 ? fk.joints[index + 1].quaternion : fk.tcp.quaternion),
  )
}

function toFkSnapshot(fk: ForwardKinematics): V01FkSnapshot {
  return {
    joints: fk.joints.map((joint) => ({
      id: joint.id,
      label: '',
      name: '',
      position: cloneVec(joint.position),
      axis: cloneVec(joint.axis),
      quaternion: cloneQuat(joint.quaternion),
    })),
    postJointQuaternions: postJointQuaternions(fk),
    tcp: { position: cloneVec(fk.tcp.position), quaternion: cloneQuat(fk.tcp.quaternion) },
  }
}

function compareFkScene(fk: ForwardKinematics, scene: V01SceneSnapshot): V01Residuals {
  const postQuats = postJointQuaternions(fk)
  const jointPositions = fk.joints.map((joint, index) => vecDistance(joint.position, scene.joints[index].position))
  const jointOrientations = fk.joints.map((joint, index) => quatAngle(joint.quaternion, scene.joints[index].quaternion))
  const jointPostOrientations = postQuats.map((quat, index) =>
    quatAngle(quat, scene.joints[index].postRotationQuaternion),
  )
  const jointAxes = fk.joints.map((joint, index) => vecAngle(joint.axis, scene.joints[index].axis))
  const basePosition = vecDistance([0, 0, 0], scene.base.position)
  const baseOrientation = quatAngle([0, 0, 0, 1], scene.base.quaternion)
  const tcpPosition = vecDistance(fk.tcp.position, scene.tcp.position)
  const tcpOrientation = quatAngle(fk.tcp.quaternion, scene.tcp.quaternion)
  const maxPosition = Math.max(basePosition, tcpPosition, ...jointPositions)
  const maxOrientation = Math.max(baseOrientation, tcpOrientation, ...jointOrientations, ...jointPostOrientations)
  const maxAxis = Math.max(...jointAxes)
  return {
    basePosition,
    baseOrientation,
    jointPositions,
    jointOrientations,
    jointPostOrientations,
    jointAxes,
    tcpPosition,
    tcpOrientation,
    maxPosition,
    maxOrientation,
    maxAxis,
    max: Math.max(maxPosition, maxOrientation, maxAxis),
  }
}

interface DeltaFrameJoint {
  position: Vec3
  quaternion: Quat
  postRotationQuaternion: Quat
}

interface DeltaFrame {
  joints: DeltaFrameJoint[]
  tcp: { position: Vec3; quaternion: Quat }
}

function fkDeltaFrame(fk: V01FkSnapshot): DeltaFrame {
  return {
    joints: fk.joints.map((joint, index) => ({
      position: joint.position,
      quaternion: joint.quaternion,
      postRotationQuaternion: fk.postJointQuaternions[index],
    })),
    tcp: fk.tcp,
  }
}

function sceneDeltaFrame(scene: V01SceneSnapshot): DeltaFrame {
  return {
    joints: scene.joints.map((joint) => ({
      position: joint.position,
      quaternion: joint.quaternion,
      postRotationQuaternion: joint.postRotationQuaternion,
    })),
    tcp: scene.tcp,
  }
}

interface DeltaMeasurement {
  selfPositionDelta: number
  selfPreOrientationDelta: number
  selfPostOrientationDelta: number
  upstreamMaxPositionDelta: number
  upstreamMaxOrientationDelta: number
  downstream: DeltaJoint[]
  downstreamMaxPositionDelta: number
  downstreamMaxOrientationDelta: number
  tcpPositionDelta: number
  tcpOrientationDelta: number
}

const CHANGE_TOL = 1e-9

function measureDelta(before: DeltaFrame, after: DeltaFrame, index: number, ids: readonly string[]): DeltaMeasurement {
  let upstreamMaxPositionDelta = 0
  let upstreamMaxOrientationDelta = 0
  let downstreamMaxPositionDelta = 0
  let downstreamMaxOrientationDelta = 0
  const downstream: DeltaJoint[] = []
  for (let j = 0; j < before.joints.length; j += 1) {
    if (j === index) continue
    const a = before.joints[j]
    const b = after.joints[j]
    const positionDelta = vecDistance(a.position, b.position)
    const preOrientationDelta = quatAngle(a.quaternion, b.quaternion)
    const postOrientationDelta = quatAngle(a.postRotationQuaternion, b.postRotationQuaternion)
    if (j < index) {
      upstreamMaxPositionDelta = Math.max(upstreamMaxPositionDelta, positionDelta)
      upstreamMaxOrientationDelta = Math.max(upstreamMaxOrientationDelta, preOrientationDelta, postOrientationDelta)
    } else {
      downstreamMaxPositionDelta = Math.max(downstreamMaxPositionDelta, positionDelta)
      downstreamMaxOrientationDelta = Math.max(
        downstreamMaxOrientationDelta,
        preOrientationDelta,
        postOrientationDelta,
      )
      downstream.push({
        index: j,
        id: ids[j] ?? `J${j + 1}`,
        positionDelta,
        preOrientationDelta,
        postOrientationDelta,
        changed: positionDelta > CHANGE_TOL || preOrientationDelta > CHANGE_TOL || postOrientationDelta > CHANGE_TOL,
      })
    }
  }
  return {
    selfPositionDelta: vecDistance(before.joints[index].position, after.joints[index].position),
    selfPreOrientationDelta: quatAngle(before.joints[index].quaternion, after.joints[index].quaternion),
    selfPostOrientationDelta: quatAngle(
      before.joints[index].postRotationQuaternion,
      after.joints[index].postRotationQuaternion,
    ),
    upstreamMaxPositionDelta,
    upstreamMaxOrientationDelta,
    downstream,
    downstreamMaxPositionDelta,
    downstreamMaxOrientationDelta,
    tcpPositionDelta: vecDistance(before.tcp.position, after.tcp.position),
    tcpOrientationDelta: quatAngle(before.tcp.quaternion, after.tcp.quaternion),
  }
}

function cssVar(name: string): string {
  const value = getComputedStyle(document.documentElement).getPropertyValue(name).trim()
  if (!value) throw new Error(`V01 预研核验页缺少样式变量 ${name}`)
  return value
}

/** 由 Canvas 2D 纹理生成的紧凑 3D 标签（Sprite），默认不参与深度测试以便叠加层清晰可见。 */
function createTagSprite(text: string, foreground: string, background: string, border: string): Sprite {
  const font = '700 60px "Cascadia Code", "JetBrains Mono", "Consolas", "Microsoft YaHei", monospace'
  const canvas = document.createElement('canvas')
  const probe = canvas.getContext('2d')
  if (!probe) throw new Error('V01 标签无法创建 2D 画布')
  probe.font = font
  const width = Math.max(124, Math.ceil(probe.measureText(text).width + 58))
  canvas.width = width
  canvas.height = 112
  const context = canvas.getContext('2d')
  if (!context) throw new Error('V01 标签无法创建 2D 画布')
  context.clearRect(0, 0, width, canvas.height)
  context.font = font
  context.textAlign = 'center'
  context.textBaseline = 'middle'
  context.beginPath()
  context.roundRect(4, 8, width - 8, canvas.height - 16, 18)
  context.fillStyle = background
  context.fill()
  context.lineWidth = 4
  context.strokeStyle = border
  context.stroke()
  context.fillStyle = foreground
  context.fillText(text, width / 2, canvas.height / 2 + 3)

  const texture = new CanvasTexture(canvas)
  texture.colorSpace = SRGBColorSpace
  texture.minFilter = LinearFilter
  texture.magFilter = LinearFilter
  texture.generateMipmaps = false
  const material = new SpriteMaterial({ map: texture, transparent: true, depthTest: false, depthWrite: false })
  const sprite = new Sprite(material)
  const height = 0.112
  sprite.scale.set((height * width) / canvas.height, height, 1)
  sprite.center.set(0.5, 0.5)
  sprite.renderOrder = 40
  sprite.userData.tagText = text
  return sprite
}

function limitDegrees(robot: RobotDefinition): [number, number][] {
  const table = robot.joints.map((joint) => [roundDeg(radToDeg(joint.min)), roundDeg(radToDeg(joint.max))] as [number, number])
  for (const [min, max] of table) {
    if (!Number.isFinite(min) || !Number.isFinite(max) || min >= max) {
      throw new Error('AXIS-6R 关节限位配置非法')
    }
  }
  return table
}

function expectedOverlayCounts(robot: RobotDefinition): V01OverlaysSnapshot['expected'] {
  return {
    baseAxes: 3,
    jointCenters: robot.joints.length,
    jointAxes: robot.joints.length,
    tcpAxes: 3,
    tcpMarker: 1,
    labels: LABEL_TEXTS.length,
  }
}

// ---------------------------------------------------------------------------
// V01Lab
// ---------------------------------------------------------------------------

export class V01Lab {
  readonly robot: RobotDefinition = AXIS_6R
  readonly basePosition: readonly [number, number, number] = V01_BASE_POSITION
  readonly limitsDeg: [number, number][]
  readonly presets = V01_PRESETS
  ready = false
  onChange?: (snapshot: V01Snapshot) => void

  private readonly canvas: HTMLCanvasElement
  private readonly container: HTMLElement
  private readonly renderer: WebGLRenderer
  private readonly scene: Scene
  private readonly camera: PerspectiveCamera
  private readonly palette: ScenePalette
  private readonly materials: SceneMaterials
  private readonly rig: RobotRig
  private readonly tcpLabel: Sprite
  private readonly jointLabels: Sprite[] = []
  private readonly resizeObserver: ResizeObserver

  private jointsRad: number[] = AXIS_6R.joints.map(() => 0)
  private poseName: V01PoseName = 'zero'
  private status: { state: V01StatusState; message: string; sequence: number } = {
    state: 'ok',
    message: '就绪',
    sequence: 0,
  }
  private frames = 0
  private rafId: number | null = null

  constructor(options: V01LabOptions) {
    this.canvas = options.canvas
    this.container = options.container
    this.onChange = options.onChange
    this.limitsDeg = limitDegrees(this.robot)

    this.palette = resolveScenePalette()
    this.materials = new SceneMaterials(this.palette)
    this.scene = new Scene()
    this.scene.background = new Color(cssVar('--v01-stage'))

    this.camera = new PerspectiveCamera(35, 1, 0.05, 60)
    this.camera.position.set(2.85, 1.45, 1.8)
    this.camera.lookAt(new Vector3(0.78, 0.3, -0.42))

    this.renderer = new WebGLRenderer({ canvas: this.canvas, antialias: true, powerPreference: 'high-performance' })
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
    this.renderer.outputColorSpace = SRGBColorSpace
    this.renderer.toneMapping = ACESFilmicToneMapping
    this.renderer.toneMappingExposure = 0.96

    this.setupEnvironment()
    this.setupStage()
    this.rig = createRobotRig(this.materials, [...V01_BASE_POSITION] as [number, number, number], this.robot)
    this.rig.setAperture(0.35)
    this.scene.add(this.rig.root)
    this.tcpLabel = this.setupOverlays()
    this.applyRig(this.jointsRad)

    this.resizeObserver = new ResizeObserver(() => this.resize())
    this.resizeObserver.observe(this.container)
    this.resize()
  }

  // ---- 场景搭建 -----------------------------------------------------------

  private setupEnvironment(): void {
    const pmrem = new PMREMGenerator(this.renderer)
    const room = new RoomEnvironment()
    const envTarget = pmrem.fromScene(room, 0.04)
    this.scene.environment = envTarget.texture
    this.scene.environmentIntensity = 0.5
    pmrem.dispose()

    const hemi = new HemisphereLight(this.palette.label, this.palette.stageBg, 1.0)
    hemi.name = 'v01:light-hemisphere'
    this.scene.add(hemi)

    const key = new DirectionalLight(this.palette.keyLight, 2.15)
    key.name = 'v01:light-key'
    key.position.set(3.2, 4.6, 3.1)
    key.target.position.set(0.8, 0.45, -0.3)
    this.scene.add(key, key.target)

    const rim = new DirectionalLight(this.palette.stageAccent, 1.05)
    rim.name = 'v01:light-rim'
    rim.position.set(-2.4, 2.8, -3.0)
    this.scene.add(rim)

    const fill = new DirectionalLight(this.palette.label, 0.55)
    fill.name = 'v01:light-fill'
    fill.position.set(-2.8, 1.8, 2.6)
    this.scene.add(fill)
  }

  private setupStage(): void {
    const floor = new Mesh(
      new PlaneGeometry(9, 9),
      new MeshStandardMaterial({ color: cssVar('--v01-floor'), roughness: 0.96, metalness: 0.02 }),
    )
    floor.name = 'v01:stage-floor'
    floor.rotation.x = -Math.PI / 2
    floor.position.set(0.8, -0.02, -0.35)
    this.scene.add(floor)

    const grid = new GridHelper(9, 36, cssVar('--v01-grid'), cssVar('--v01-grid'))
    grid.name = 'v01:stage-grid'
    grid.position.set(0.8, -0.017, -0.35)
    const gridMaterial = grid.material as LineBasicMaterial
    gridMaterial.transparent = true
    gridMaterial.opacity = 0.55
    gridMaterial.depthWrite = false
    this.scene.add(grid)

    const pedestal = new Mesh(
      new CylinderGeometry(0.24, 0.27, 0.018, 48),
      new MeshStandardMaterial({ color: cssVar('--v01-pedestal'), roughness: 0.55, metalness: 0.45 }),
    )
    pedestal.name = 'v01:stage-pedestal'
    pedestal.position.set(V01_BASE_POSITION[0], -0.009, V01_BASE_POSITION[2])
    this.scene.add(pedestal)
  }

  private addArrow(
    name: string,
    parent: Object3D,
    direction: readonly [number, number, number],
    color: string,
    length: number,
    headLength: number,
    headWidth: number,
  ): ArrowHelper {
    const arrow = new ArrowHelper(
      new Vector3(direction[0], direction[1], direction[2]).normalize(),
      new Vector3(0, 0, 0),
      length,
      color,
      headLength,
      headWidth,
    )
    arrow.name = name
    arrow.renderOrder = 20
    const lineMaterial = arrow.line.material as LineBasicMaterial
    lineMaterial.depthTest = false
    lineMaterial.transparent = true
    lineMaterial.depthWrite = false
    arrow.line.renderOrder = 20
    const coneMaterial = arrow.cone.material as MeshBasicMaterial
    coneMaterial.depthTest = false
    coneMaterial.transparent = true
    coneMaterial.depthWrite = false
    arrow.cone.renderOrder = 21
    parent.add(arrow)
    return arrow
  }

  private addMarker(name: string, parent: Object3D, color: string, radius: number): Mesh {
    const marker = new Mesh(
      new SphereGeometry(radius, 20, 14),
      new MeshBasicMaterial({ color, depthTest: false, depthWrite: false, transparent: true }),
    )
    marker.name = name
    marker.renderOrder = 24
    parent.add(marker)
    return marker
  }

  private addLabel(text: string, parent: Object3D, position: readonly [number, number, number], foreground: string, border: string): Sprite {
    const sprite = createTagSprite(text, foreground, cssVar('--v01-label-bg'), border)
    sprite.name = `${LABEL_PREFIX}${text}`
    sprite.position.set(position[0], position[1], position[2])
    parent.add(sprite)
    return sprite
  }

  /**
   * 覆盖层全部作为 rig 场景图里的真实 Object3D 挂载：
   * - 基座三轴 / BASE、X、Y、Z 标签挂在 rig.root；
   * - 关节中心小球、局部轴箭头、J1..J6 标签挂在对应关节的“旋转前父级”上（position 即关节原点，
   *   局部轴直接由 pivot 世界姿态变换到世界系，与 FK 的 joints[i].axis 定义一致）；
   * - TCP 标记与 TCP 坐标系挂在 tcpAnchor 上；TCP 文字标签挂在 rig.root 并随读回位置更新。
   * 因此旋转任一关节时覆盖层自动跟随真实场景图，而不是事后用 HTML 数字代替。
   */
  private setupOverlays(): Sprite {
    const root = this.rig.root
    const axisColors = [cssVar('--v01-axis-x'), cssVar('--v01-axis-y'), cssVar('--v01-axis-z')]
    const axisDirections: [number, number, number][] = [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ]
    const jointColor = cssVar('--v01-joint')
    const tcpColor = cssVar('--v01-tcp')
    const labelText = cssVar('--v01-label-text')
    const labelBorder = cssVar('--v01-label-border')

    // 1) 基座坐标系（从基座原点出发）。
    axisDirections.forEach((direction, index) => {
      this.addArrow(BASE_AXIS_NAMES[index], root, direction, axisColors[index], 0.34, 0.075, 0.045)
    })
    this.addLabel('BASE', root, [-0.19, 0.045, 0.03], labelText, labelBorder)
    this.addLabel('X', root, [0.4, 0.02, 0], axisColors[0], axisColors[0])
    // Y 轴标签放在基座左上方（仍在 Y 箭头尖端附近），避免与 J2 标签在零位重叠。
    this.addLabel('Y', root, [-0.13, 0.36, 0.02], axisColors[1], axisColors[1])
    this.addLabel('Z', root, [0, 0.02, 0.4], axisColors[2], axisColors[2])

    // 2) 六个关节中心 + 各自世界关节轴 + J1..J6 标签。
    this.robot.joints.forEach((joint, index) => {
      const group = this.rig.jointGroups[index]
      const pivot = group.parent
      if (!pivot) throw new Error(`AXIS-6R 关节 ${joint.id} 缺少旋转前父级`)
      this.addMarker(`${JOINT_CENTER_PREFIX}${index}`, pivot, jointColor, 0.026)
      this.addArrow(
        `${JOINT_AXIS_PREFIX}${index}`,
        pivot,
        [joint.axis[0], joint.axis[1], joint.axis[2]],
        jointColor,
        0.2,
        0.052,
        0.032,
      )
      // 文字标签挂在 root 上，由 applyRig 按 jointGroups 的场景读回位置 + 固定世界偏移摆放。
      this.jointLabels.push(
        this.addLabel(`J${index + 1}`, root, JOINT_LABEL_OFFSETS[index], jointColor, jointColor),
      )
    })

    // 3) TCP 标记 + TCP 坐标系（由 tcpAnchor 世界姿态得到）+ TCP 标签。
    this.addMarker(TCP_MARKER_NAME, this.rig.tcpAnchor, tcpColor, 0.03)
    axisDirections.forEach((direction, index) => {
      this.addArrow(TCP_AXIS_NAMES[index], this.rig.tcpAnchor, direction, tcpColor, 0.16, 0.048, 0.028)
    })
    return this.addLabel('TCP', root, [0, 0.11, 0], tcpColor, tcpColor)
  }

  // ---- 渲染 ---------------------------------------------------------------

  private resize(): void {
    const width = Math.max(1, Math.floor(this.container.clientWidth))
    const height = Math.max(1, Math.floor(this.container.clientHeight))
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
    this.renderer.setSize(width, height, false)
    this.camera.aspect = width / height
    this.camera.updateProjectionMatrix()
    this.requestRender()
  }

  private requestRender(): void {
    if (this.rafId !== null) return
    this.rafId = requestAnimationFrame(() => {
      this.rafId = null
      this.renderer.render(this.scene, this.camera)
      this.frames += 1
    })
  }

  /** 把关节角写入真实 rig，按场景读回更新 TCP / 关节文字标签位置并请求渲染。 */
  private applyRig(jointsRad: readonly number[]): void {
    this.rig.setJoints(jointsRad)
    this.rig.root.updateMatrixWorld(true)
    const tcpWorld = this.rig.tcpAnchor.getWorldPosition(new Vector3())
    const tcpInBase = this.rig.root.worldToLocal(tcpWorld.clone())
    this.tcpLabel.position.set(
      tcpInBase.x + TCP_LABEL_OFFSET[0],
      tcpInBase.y + TCP_LABEL_OFFSET[1],
      tcpInBase.z + TCP_LABEL_OFFSET[2],
    )
    this.rig.jointGroups.forEach((group, index) => {
      const label = this.jointLabels[index]
      if (!label) return
      const jointInBase = this.rig.root.worldToLocal(group.getWorldPosition(new Vector3()))
      const offset = JOINT_LABEL_OFFSETS[index]
      label.position.set(jointInBase.x + offset[0], jointInBase.y + offset[1], jointInBase.z + offset[2])
    })
    this.requestRender()
  }

  private applyJoints(jointsRad: readonly number[], poseName: V01PoseName): void {
    this.jointsRad = [...jointsRad]
    this.poseName = poseName
    this.applyRig(this.jointsRad)
  }

  // ---- 状态辅助 -----------------------------------------------------------

  private setStatus(state: V01StatusState, message: string): void {
    this.status = { state, message, sequence: this.status.sequence + 1 }
  }

  private notify(): void {
    this.onChange?.(this.getSnapshot())
  }

  private reject(message: string): V01SetResult {
    this.setStatus('rejected', message)
    this.notify()
    return {
      ok: false,
      status: 'rejected',
      message,
      error: message,
      poseName: this.poseName,
      appliedDeg: this.jointsRad.map(radToDeg),
      appliedRad: [...this.jointsRad],
      clampedIndices: [],
    }
  }

  private poseLabel(poseName: V01PoseName): string {
    if (poseName === 'custom') return '手动位形'
    return V01_PRESETS.find((preset) => preset.name === poseName)?.label ?? poseName
  }

  private poseNote(poseName: V01PoseName): string {
    if (poseName === 'custom') return '由关节输入或 API 设置的位形'
    return V01_PRESETS.find((preset) => preset.name === poseName)?.note ?? ''
  }

  private detectPoseName(jointsRad: readonly number[]): V01PoseName {
    const deg = jointsRad.map(radToDeg)
    const match = V01_PRESETS.find((preset) =>
      preset.jointsDeg.every((value, index) => Math.abs(value - (deg[index] ?? Number.NaN)) < 1e-6),
    )
    return match?.name ?? 'custom'
  }

  private resolvePreset(name: string): V01Preset | null {
    if (typeof name !== 'string') return null
    const normalize = (value: string) => value.trim().toLowerCase().replace(/[\s_-]+/g, '')
    const wanted = normalize(name)
    const aliases: Record<string, V01PresetName> = {
      reset: 'zero',
      home: 'zero',
      零位: 'zero',
      安全位: 'safe',
      一般位形: 'general',
      近奇异: 'near-singular',
      限位附近: 'limit',
    }
    const alias = aliases[name.trim()] ?? aliases[wanted]
    const canonical = alias ?? wanted
    return V01_PRESETS.find((preset) => normalize(preset.name) === canonical) ?? null
  }

  private clampDegrees(requestedDeg: readonly number[]): {
    appliedDeg: number[]
    appliedRad: number[]
    clampedIndices: number[]
    clampNotes: string[]
    sides: ('min' | 'max')[]
  } {
    const appliedDeg: number[] = []
    const clampedIndices: number[] = []
    const clampNotes: string[] = []
    const sides: ('min' | 'max')[] = []
    requestedDeg.forEach((value, index) => {
      const [min, max] = this.limitsDeg[index]
      let applied = value
      let side: 'min' | 'max' | null = null
      if (value < min) {
        applied = min
        side = 'min'
      } else if (value > max) {
        applied = max
        side = 'max'
      }
      appliedDeg.push(applied)
      if (side) {
        clampedIndices.push(index)
        sides.push(side)
        clampNotes.push(
          `J${index + 1} ${value.toFixed(2)}°→${applied.toFixed(2)}°（${side === 'max' ? '上限' : '下限'}）`,
        )
      }
    })
    return { appliedDeg, appliedRad: appliedDeg.map(degToRad), clampedIndices, clampNotes, sides }
  }

  private commitDegrees(requestedDeg: readonly number[], singleIndex?: number): V01SetResult {
    const { appliedDeg, appliedRad, clampedIndices, clampNotes } = this.clampDegrees(requestedDeg)
    const poseName = this.detectPoseName(appliedRad)
    this.applyJoints(appliedRad, poseName)
    const clamped = clampedIndices.length > 0
    let message: string
    if (clamped) {
      message = `已钳位：${clampNotes.join('，')}；场景与 FK 已按钳位后的合法角度更新`
      this.setStatus('clamped', message)
    } else if (singleIndex !== undefined) {
      message = `J${singleIndex + 1} 已设为 ${appliedDeg[singleIndex].toFixed(2)}°（deg 输入，rad 计算）`
      this.setStatus('ok', message)
    } else {
      message = `已应用 ${appliedDeg.length} 个关节角（deg）：[${appliedDeg.map((value) => Number(value.toFixed(3))).join(', ')}]`
      this.setStatus('ok', message)
    }
    this.notify()
    return {
      ok: true,
      status: clamped ? 'clamped' : 'applied',
      message,
      poseName,
      requestedDeg: [...requestedDeg],
      appliedDeg: [...appliedDeg],
      appliedRad: [...appliedRad],
      clampedIndices: [...clampedIndices],
    }
  }

  // ---- 公开操作 -----------------------------------------------------------

  getPoseNames(): V01PresetName[] {
    return V01_PRESETS.map((preset) => preset.name)
  }

  getJointsDeg(): number[] {
    return this.jointsRad.map(radToDeg)
  }

  getPoseName(): V01PoseName {
    return this.poseName
  }

  /** 以度设置全部 6 轴。长度错误或非有限值 → 拒绝且不改变状态；超限 → 钳位并在状态中说明。 */
  setJoints(degrees: readonly number[]): V01SetResult {
    if (!Array.isArray(degrees)) {
      return this.reject(`拒绝：setJoints 需要 ${this.robot.joints.length} 个关节角（度）数组`)
    }
    if (degrees.length !== this.robot.joints.length) {
      return this.reject(
        `拒绝：需要 ${this.robot.joints.length} 个关节角（度），收到 ${degrees.length} 个；位形保持不变`,
      )
    }
    if (!degrees.every((value) => typeof value === 'number' && Number.isFinite(value))) {
      return this.reject('拒绝：关节角必须全部为有限数值（度，NaN/Infinity 不接受）；位形保持不变')
    }
    return this.commitDegrees(degrees)
  }

  /** 以弧度设置全部 6 轴（换算只发生在边界；内核与 FK 使用 rad）。 */
  setJointsRad(radians: readonly number[]): V01SetResult {
    if (!Array.isArray(radians)) {
      return this.reject(`拒绝：setJointsRad 需要 ${this.robot.joints.length} 个关节角（弧度）数组`)
    }
    if (radians.length !== this.robot.joints.length) {
      return this.reject(
        `拒绝：需要 ${this.robot.joints.length} 个关节角（弧度），收到 ${radians.length} 个；位形保持不变`,
      )
    }
    if (!radians.every((value) => typeof value === 'number' && Number.isFinite(value))) {
      return this.reject('拒绝：关节角必须全部为有限数值（弧度，NaN/Infinity 不接受）；位形保持不变')
    }
    return this.commitDegrees(radians.map(radToDeg))
  }

  /** 单个关节以度设置；索引/数值非法 → 拒绝；超限 → 钳位并说明。 */
  setSingleJoint(index: number, degrees: number): V01SetResult {
    if (typeof index !== 'number' || !Number.isInteger(index) || index < 0 || index >= this.robot.joints.length) {
      return this.reject(`拒绝：关节索引无效（${String(index)}）；应为 0..${this.robot.joints.length - 1}`)
    }
    if (typeof degrees !== 'number' || !Number.isFinite(degrees)) {
      return this.reject(`拒绝：J${index + 1} 角度无效（${String(degrees)}）；需要有限数值，单位 deg`)
    }
    const requested = this.jointsRad.map(radToDeg)
    requested[index] = degrees
    return this.commitDegrees(requested, index)
  }

  /** 切换预设：zero / safe / general / near-singular / limit（也接受 reset/home 与中文标签别名）。 */
  setPose(name: string): V01SetResult {
    const preset = this.resolvePreset(name)
    if (!preset) {
      return this.reject(
        `拒绝：未知位形预设「${String(name)}」；可用：${V01_PRESETS.map((item) => item.name).join(' / ')}`,
      )
    }
    const requestedDeg = [...preset.jointsDeg]
    const appliedRad = requestedDeg.map(degToRad)
    this.applyJoints(appliedRad, preset.name)
    const message = `已切换到预设「${preset.label}」（${preset.name}）· ${preset.note}`
    this.setStatus('ok', message)
    this.notify()
    return {
      ok: true,
      status: 'applied',
      message,
      poseName: preset.name,
      requestedDeg,
      appliedDeg: [...requestedDeg],
      appliedRad,
      clampedIndices: [],
    }
  }

  /** 重置到零位（等价于 setPose('zero')）。 */
  reset(): V01SetResult {
    return this.setPose('zero')
  }

  // ---- 场景读回 -----------------------------------------------------------

  private readScene(): V01SceneSnapshot {
    const root = this.rig.root
    root.updateMatrixWorld(true)
    const baseWorldPos = root.getWorldPosition(new Vector3())
    const baseWorldQ = root.getWorldQuaternion(new Quaternion())
    const baseInvQ = baseWorldQ.clone().invert()
    const reverseBase = (worldPosition: Vector3): Vec3 => {
      const p = worldPosition.clone().sub(baseWorldPos).applyQuaternion(baseInvQ)
      return [p.x, p.y, p.z]
    }
    const reverseBaseDirection = (worldDirection: Vector3): Vec3 => {
      const p = worldDirection.clone().applyQuaternion(baseInvQ).normalize()
      return [p.x, p.y, p.z]
    }
    const reverseBaseQuaternion = (worldQuat: Quaternion): Quat => {
      const q = baseInvQ.clone().multiply(worldQuat).normalize()
      return [q.x, q.y, q.z, q.w]
    }
    const baseWorldPosition: Vec3 = [baseWorldPos.x, baseWorldPos.y, baseWorldPos.z]
    const baseWorldQuaternion: Quat = [baseWorldQ.x, baseWorldQ.y, baseWorldQ.z, baseWorldQ.w]

    const joints: V01SceneJointSnapshot[] = this.rig.jointGroups.map((group, index) => {
      const joint = this.robot.joints[index]
      if (!joint) throw new Error(`AXIS-6R 缺少关节定义 ${index}`)
      const pivot = group.parent
      if (!pivot) throw new Error(`AXIS-6R 关节 ${joint.id} 的旋转组缺少父级`)
      const worldPosition = group.getWorldPosition(new Vector3())
      const parentWorldQ = pivot.getWorldQuaternion(new Quaternion())
      const groupWorldQ = group.getWorldQuaternion(new Quaternion())
      const localAxis = joint.axis
      const axisWorld = new Vector3(localAxis[0], localAxis[1], localAxis[2])
        .normalize()
        .applyQuaternion(parentWorldQ)
        .normalize()
      const axisBase = baseInvQ.clone().multiply(parentWorldQ).normalize()
      const axisLocalVec = new Vector3(localAxis[0], localAxis[1], localAxis[2]).normalize().applyQuaternion(axisBase)
      return {
        id: joint.id,
        label: joint.label,
        name: joint.name,
        position: reverseBase(worldPosition),
        axis: reverseBaseDirection(axisWorld),
        quaternion: reverseBaseQuaternion(parentWorldQ),
        worldPosition: [worldPosition.x, worldPosition.y, worldPosition.z],
        parentWorldQuaternion: reverseBaseQuaternion(parentWorldQ),
        postRotationQuaternion: reverseBaseQuaternion(groupWorldQ),
        postRotationWorldQuaternion: [groupWorldQ.x, groupWorldQ.y, groupWorldQ.z, groupWorldQ.w],
        localAxis: [axisLocalVec.x, axisLocalVec.y, axisLocalVec.z],
      }
    })

    const tcpWorldPos = this.rig.tcpAnchor.getWorldPosition(new Vector3())
    const tcpWorldQ = this.rig.tcpAnchor.getWorldQuaternion(new Quaternion())
    return {
      base: {
        position: reverseBase(baseWorldPos),
        quaternion: reverseBaseQuaternion(baseWorldQ),
        worldPosition: baseWorldPosition,
        worldQuaternion: baseWorldQuaternion,
      },
      joints,
      tcp: {
        position: reverseBase(tcpWorldPos),
        quaternion: reverseBaseQuaternion(tcpWorldQ),
        worldPosition: [tcpWorldPos.x, tcpWorldPos.y, tcpWorldPos.z],
        worldQuaternion: [tcpWorldQ.x, tcpWorldQ.y, tcpWorldQ.z, tcpWorldQ.w],
      },
      root: {
        name: root.name,
        localPosition: [root.position.x, root.position.y, root.position.z],
        worldPosition: baseWorldPosition,
        worldQuaternion: baseWorldQuaternion,
      },
    }
  }

  private readOverlays(): V01OverlaysSnapshot {
    this.scene.updateMatrixWorld(true)
    this.camera.updateMatrixWorld()
    this.camera.updateProjectionMatrix()
    const root = this.rig.root
    const baseWorldPos = root.getWorldPosition(new Vector3())
    const baseInvQ = root.getWorldQuaternion(new Quaternion()).invert()
    const toBase = (world: Vector3): Vec3 => {
      const p = world.clone().sub(baseWorldPos).applyQuaternion(baseInvQ)
      return [p.x, p.y, p.z]
    }
    const toBaseDir = (world: Vector3): Vec3 => {
      const p = world.clone().applyQuaternion(baseInvQ).normalize()
      return [p.x, p.y, p.z]
    }
    const effectivelyVisible = (object: Object3D): boolean => {
      let current: Object3D | null = object
      while (current) {
        if (!current.visible) return false
        current = current.parent
      }
      return true
    }
    const missing: string[] = []
    const getByName = (name: string, owner: string): Object3D | null => {
      const object = this.scene.getObjectByName(name)
      if (!object) missing.push(`${owner}:${name}`)
      return object ?? null
    }

    const baseLabels: V01ArrowSnapshot[] = ['X', 'Y', 'Z'].map((label, index) => {
      const name = BASE_AXIS_NAMES[index]
      const arrow = getByName(name, 'baseAxis') as ArrowHelper | null
      if (!arrow) {
        return { name, label, visible: false, originWorld: [0, 0, 0], directionWorld: [0, 0, 0], baseDirection: [0, 0, 0] }
      }
      const origin = arrow.getWorldPosition(new Vector3())
      const arrowQ = arrow.getWorldQuaternion(new Quaternion())
      const direction = new Vector3(0, 1, 0).applyQuaternion(arrowQ).normalize()
      return {
        name,
        label,
        visible: effectivelyVisible(arrow),
        originWorld: [origin.x, origin.y, origin.z],
        directionWorld: [direction.x, direction.y, direction.z],
        baseDirection: toBaseDir(direction),
      }
    })

    const jointCenters = this.robot.joints.map((_joint, index) => {
      const name = `${JOINT_CENTER_PREFIX}${index}`
      const marker = getByName(name, 'jointCenter')
      if (!marker) {
        return { name, index, visible: false, worldPosition: [0, 0, 0] as Vec3, basePosition: [0, 0, 0] as Vec3 }
      }
      const world = marker.getWorldPosition(new Vector3())
      return {
        name,
        index,
        visible: effectivelyVisible(marker),
        worldPosition: [world.x, world.y, world.z] as Vec3,
        basePosition: toBase(world),
      }
    })

    const jointAxes: (V01ArrowSnapshot & { index: number; baseAxis: Vec3 })[] = this.robot.joints.map((joint, index) => {
      const name = `${JOINT_AXIS_PREFIX}${index}`
      const label = joint.id
      const arrow = getByName(name, 'jointAxis') as ArrowHelper | null
      if (!arrow) {
        return {
          name,
          label,
          index,
          visible: false,
          originWorld: [0, 0, 0],
          directionWorld: [0, 0, 0],
          baseDirection: [0, 0, 0],
          baseAxis: [0, 0, 0],
        }
      }
      const origin = arrow.getWorldPosition(new Vector3())
      const arrowQ = arrow.getWorldQuaternion(new Quaternion())
      const direction = new Vector3(0, 1, 0).applyQuaternion(arrowQ).normalize()
      const baseDirection = toBaseDir(direction)
      return {
        name,
        label,
        index,
        visible: effectivelyVisible(arrow),
        originWorld: [origin.x, origin.y, origin.z],
        directionWorld: [direction.x, direction.y, direction.z],
        baseDirection,
        baseAxis: baseDirection,
      }
    })

    const tcpMarkerObject = getByName(TCP_MARKER_NAME, 'tcpMarker')
    const tcpMarker = tcpMarkerObject
      ? (() => {
          const world = tcpMarkerObject.getWorldPosition(new Vector3())
          return {
            name: TCP_MARKER_NAME,
            visible: effectivelyVisible(tcpMarkerObject),
            worldPosition: [world.x, world.y, world.z] as Vec3,
            basePosition: toBase(world),
          }
        })()
      : null

    const tcpAxes: V01ArrowSnapshot[] = TCP_AXIS_LABELS.map((label, index) => {
      const name = TCP_AXIS_NAMES[index]
      const arrow = getByName(name, 'tcpAxis') as ArrowHelper | null
      if (!arrow) {
        return { name, label, visible: false, originWorld: [0, 0, 0], directionWorld: [0, 0, 0], baseDirection: [0, 0, 0] }
      }
      const origin = arrow.getWorldPosition(new Vector3())
      const arrowQ = arrow.getWorldQuaternion(new Quaternion())
      const direction = new Vector3(0, 1, 0).applyQuaternion(arrowQ).normalize()
      return {
        name,
        label,
        visible: effectivelyVisible(arrow),
        originWorld: [origin.x, origin.y, origin.z],
        directionWorld: [direction.x, direction.y, direction.z],
        baseDirection: toBaseDir(direction),
      }
    })

    const labels: V01LabelSnapshot[] = LABEL_TEXTS.map((text) => {
      const name = `${LABEL_PREFIX}${text}`
      const sprite = getByName(name, 'label') as Sprite | null
      if (!sprite) {
        return {
          name,
          text,
          visible: false,
          inView: false,
          ndc: [-2, -2, 0] as Vec3,
          worldPosition: [0, 0, 0] as Vec3,
        }
      }
      const world = sprite.getWorldPosition(new Vector3())
      const ndc = world.clone().project(this.camera)
      const inView = Math.abs(ndc.x) <= 0.97 && Math.abs(ndc.y) <= 0.97 && ndc.z > -1 && ndc.z < 1
      return {
        name,
        text: String(sprite.userData.tagText ?? text),
        visible: effectivelyVisible(sprite),
        inView,
        ndc: [ndc.x, ndc.y, ndc.z],
        worldPosition: [world.x, world.y, world.z],
      }
    })

    const counts = {
      baseAxes: baseLabels.length,
      jointCenters: jointCenters.length,
      jointAxes: jointAxes.length,
      tcpAxes: tcpAxes.length,
      tcpMarker: tcpMarker ? 1 : 0,
      labels: labels.length,
    }
    const expected = expectedOverlayCounts(this.robot)
    const allPresent = missing.length === 0 && (Object.keys(expected) as (keyof typeof expected)[]).every((key) => counts[key] === expected[key])
    const labelsOutOfView = labels.filter((label) => !label.inView).map((label) => label.name)
    const allVisible =
      allPresent &&
      baseLabels.every((item) => item.visible) &&
      jointCenters.every((item) => item.visible) &&
      jointAxes.every((item) => item.visible) &&
      tcpAxes.every((item) => item.visible) &&
      Boolean(tcpMarker?.visible) &&
      labels.every((label) => label.visible) &&
      labelsOutOfView.length === 0

    return {
      counts,
      expected,
      baseAxes: baseLabels,
      jointCenters,
      jointAxes,
      tcpMarker,
      tcpAxes,
      labels,
      missing,
      labelsOutOfView,
      allPresent,
      allVisible,
    }
  }

  // ---- 快照 ---------------------------------------------------------------

  getSnapshot(): V01Snapshot {
    const fkRaw = forwardKinematics(this.robot, this.jointsRad)
    const scene = this.readScene()
    const residuals = compareFkScene(fkRaw, scene)
    const fk = toFkSnapshot(fkRaw)
    // 用模型里的关节名称/标签补全 FK 视图（FK 只给出几何量）。
    fk.joints.forEach((joint, index) => {
      const definition = this.robot.joints[index]
      joint.id = definition.id
      joint.label = definition.label
      joint.name = definition.name
    })
    const overlays = this.readOverlays()
    const jointsDeg = this.jointsRad.map(radToDeg)
    const jointsWithinLimits = this.jointsRad.map((_value, index) => {
      const [min, max] = this.limitsDeg[index]
      const deg = jointsDeg[index]
      return deg >= min - 1e-9 && deg <= max + 1e-9
    })
    const nearLimitJoints: V01NearLimitJoint[] = []
    jointsDeg.forEach((deg, index) => {
      const [min, max] = this.limitsDeg[index]
      const marginMin = deg - min
      const marginMax = max - deg
      if (marginMin <= NEAR_LIMIT_DEG || marginMax <= NEAR_LIMIT_DEG) {
        const side: 'min' | 'max' = marginMax <= marginMin ? 'max' : 'min'
        nearLimitJoints.push({
          index,
          id: this.robot.joints[index].id,
          side,
          marginDeg: roundDeg(Math.min(marginMin, marginMax)),
        })
      }
    })
    const tolerance = { ...V01_TOLERANCE }
    const fkSceneConsistent =
      residuals.maxPosition < tolerance.position &&
      residuals.maxOrientation < tolerance.orientation &&
      residuals.maxAxis < tolerance.axis
    const finite = deepFinite({ jointsDeg, fk, scene, residuals })
    const poseWithinLimits = jointsWithinLimits.every(Boolean)
    return {
      ready: this.ready,
      page: {
        name: 'SeekDelta · V0.1-1 / V0.1-2 独立预研核验',
        scope: 'V0.1 技术预研核验页，不是主工作台',
        model: `${this.robot.name} / ${this.robot.model}`,
        units: { length: 'm', angle: 'rad', inputAngle: 'deg' },
        mapping: '世界（Three.js）= 基座世界原点 + 基座系坐标；读回时先减基座世界原点再换算到基座系',
      },
      poseName: this.poseName,
      poseLabel: this.poseLabel(this.poseName),
      poseNote: this.poseNote(this.poseName),
      jointsDeg,
      jointsRad: [...this.jointsRad],
      limitsDeg: this.limitsDeg.map(([min, max]) => [min, max] as [number, number]),
      status: { ...this.status },
      fk,
      scene,
      residuals,
      checks: {
        jointCount: this.rig.jointGroups.length,
        activeDof: this.robot.dof,
        poseWithinLimits,
        jointsWithinLimits,
        nearLimitJoints,
        finite,
        fkSceneConsistent,
        overlaysComplete: overlays.allPresent,
        overlaysVisible: overlays.allVisible,
        tolerance,
      },
      overlays,
      base: {
        position: [0, 0, 0],
        worldPosition: [...scene.root.worldPosition],
      },
    }
  }

  // ---- 六轴独立性 ---------------------------------------------------------

  measureJointIndependence(): V01IndependenceReport {
    const delta = V01_INDEPENDENCE_DELTA_RAD
    const ids = this.robot.joints.map((joint) => joint.id)
    const baseRad = [...this.jointsRad]
    const baseDeg = baseRad.map(radToDeg)
    const basePoseName = this.poseName
    const baseFk = toFkSnapshot(forwardKinematics(this.robot, baseRad))
    const baseScene = this.readScene()

    const joints: V01JointIndependence[] = this.robot.joints.map((joint, index) => {
      const plusRoom = joint.max - baseRad[index]
      const minusRoom = baseRad[index] - joint.min
      const directionRad = (plusRoom >= minusRoom ? 1 : -1) * Math.min(delta, Math.max(plusRoom, minusRoom))
      const nextRad = [...baseRad]
      nextRad[index] += directionRad

      // 只临时驱动真实 rig；不动 this.jointsRad / poseName，结束后恢复基线。
      this.applyRig(nextRad)
      const nextFkRaw = forwardKinematics(this.robot, nextRad)
      const nextFk = toFkSnapshot(nextFkRaw)
      nextFk.joints.forEach((item, jointIndex) => {
        item.id = ids[jointIndex]
        item.label = this.robot.joints[jointIndex].label
        item.name = this.robot.joints[jointIndex].name
      })
      const nextScene = this.readScene()
      const residual = compareFkScene(nextFkRaw, nextScene)

      const fkM = measureDelta(fkDeltaFrame(baseFk), fkDeltaFrame(nextFk), index, ids)
      const sceneM = measureDelta(sceneDeltaFrame(baseScene), sceneDeltaFrame(nextScene), index, ids)

      const selfRotationDelta = fkM.selfPostOrientationDelta
      const sceneSelfRotationDelta = sceneM.selfPostOrientationDelta
      const selfRotationMatchesCommand =
        Math.abs(selfRotationDelta - Math.abs(directionRad)) < 1e-9 &&
        Math.abs(sceneSelfRotationDelta - Math.abs(directionRad)) < 1e-9
      const selfRotationChanged = selfRotationDelta > 1e-9 && sceneSelfRotationDelta > 1e-9
      const selfPositionStable = fkM.selfPositionDelta < 1e-10 && sceneM.selfPositionDelta < 1e-10
      const upstreamUnchanged = fkM.upstreamMaxPositionDelta < 1e-10 && fkM.upstreamMaxOrientationDelta < 1e-10
      const sceneUpstreamUnchanged =
        sceneM.upstreamMaxPositionDelta < 1e-10 && sceneM.upstreamMaxOrientationDelta < 1e-10

      const downstreamPositionChanged = fkM.downstreamMaxPositionDelta > CHANGE_TOL
      const downstreamOrientationChanged = fkM.downstreamMaxOrientationDelta > CHANGE_TOL
      const downstreamJointsChanged = fkM.downstream.some((item) => item.changed)
      const tcpPositionChanged = fkM.tcpPositionDelta > CHANGE_TOL
      const tcpOrientationChanged = fkM.tcpOrientationDelta > CHANGE_TOL
      const downstreamChanged = downstreamJointsChanged || tcpPositionChanged || tcpOrientationChanged

      const sceneDownstreamChanged =
        sceneM.downstream.some((item) => item.changed) ||
        sceneM.tcpPositionDelta > CHANGE_TOL ||
        sceneM.tcpOrientationDelta > CHANGE_TOL
      const sceneMatchesFk =
        residual.maxPosition < 1e-9 && residual.maxOrientation < 1e-9 && residual.maxAxis < 1e-9

      const ok =
        selfRotationChanged &&
        selfRotationMatchesCommand &&
        selfPositionStable &&
        upstreamUnchanged &&
        downstreamChanged &&
        sceneUpstreamUnchanged &&
        sceneDownstreamChanged &&
        sceneMatchesFk

      return {
        index,
        id: joint.id,
        label: joint.label,
        directionRad,
        directionDeg: radToDeg(directionRad),
        selfRotationChanged,
        selfRotationDelta,
        selfRotationMatchesCommand,
        selfPositionDelta: fkM.selfPositionDelta,
        selfPositionStable,
        upstreamUnchanged,
        upstreamCount: index,
        upstreamMaxPositionDelta: fkM.upstreamMaxPositionDelta,
        upstreamMaxOrientationDelta: fkM.upstreamMaxOrientationDelta,
        downstreamChanged,
        downstreamJointsChanged,
        downstreamPositionChanged,
        downstreamOrientationChanged,
        downstreamMaxPositionDelta: fkM.downstreamMaxPositionDelta,
        downstreamMaxOrientationDelta: fkM.downstreamMaxOrientationDelta,
        downstreamJoints: fkM.downstream,
        tcpPositionChanged,
        tcpOrientationChanged,
        tcpPositionDelta: fkM.tcpPositionDelta,
        tcpOrientationDelta: fkM.tcpOrientationDelta,
        sceneUpstreamUnchanged,
        sceneDownstreamChanged,
        sceneSelfRotationDelta,
        sceneTcpPositionDelta: sceneM.tcpPositionDelta,
        sceneTcpOrientationDelta: sceneM.tcpOrientationDelta,
        residualMax: residual.max,
        sceneMatchesFk,
        ok,
      }
    })

    // 恢复基线并确认场景、FK 与测量前一致。
    this.applyRig(baseRad)
    const restoredFkRaw = forwardKinematics(this.robot, baseRad)
    const restoredScene = this.readScene()
    const restoredResidual = compareFkScene(restoredFkRaw, restoredScene)
    const restoredDeg = this.jointsRad.map(radToDeg)
    const jointsMatchBaseline = restoredDeg.every((value, index) => Math.abs(value - baseDeg[index]) < 1e-12)
    const restoredOk = jointsMatchBaseline && restoredResidual.max < 1e-9
    const passed = joints.filter((item) => item.ok).length
    const ok = passed === joints.length && restoredOk
    this.notify()
    return {
      ok,
      passed,
      total: joints.length,
      deltaRad: delta,
      basePoseName,
      baseJointsDeg: baseDeg,
      joints,
      restored: { jointsMatchBaseline, residualMax: restoredResidual.max, ok: restoredOk },
      summary: `${passed}/${joints.length} 关节通过独立性核验（Δ=±${delta} rad，按剩余行程选方向）；基线位形 ${basePoseName}；恢复残差 ${restoredResidual.max.toExponential(2)}`,
    }
  }

  // ---- 浏览器信息 / 清理 --------------------------------------------------

  getRendererInfo(): V01RendererInfo {
    const gl = this.renderer.getContext()
    return {
      webgl2: typeof WebGL2RenderingContext !== 'undefined' && gl instanceof WebGL2RenderingContext,
      version: String(gl.getParameter(gl.VERSION)),
      shadingLanguageVersion: String(gl.getParameter(gl.SHADING_LANGUAGE_VERSION)),
      renderer: String(gl.getParameter(gl.RENDERER)),
      vendor: String(gl.getParameter(gl.VENDOR)),
      canvas: {
        width: this.canvas.width,
        height: this.canvas.height,
        clientWidth: this.canvas.clientWidth,
        clientHeight: this.canvas.clientHeight,
      },
      pixelRatio: this.renderer.getPixelRatio(),
      frames: this.frames,
      threeRevision: REVISION,
    }
  }

  dispose(): void {
    this.resizeObserver.disconnect()
    if (this.rafId !== null) cancelAnimationFrame(this.rafId)
    this.rafId = null
    this.materials.dispose()
    this.renderer.dispose()
  }
}

export function createV01Lab(options: V01LabOptions): V01Lab {
  return new V01Lab(options)
}
