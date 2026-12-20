import { Euler } from 'three'
import { computed, onScopeDispose, reactive, ref, watch } from 'vue'
import { syncBrowserChrome } from '../browserChrome'
import {
  ASSET_CATALOG,
  MAX_WORKBENCH_WIDTH,
  MIN_WORKBENCH_WIDTH,
  allAssets,
  assetDefinition,
  createAssetInstance,
  createInitialWorkcellState,
  findAsset,
  getCellForState,
  getCellForWidth,
  getTargetWorldPose,
  getWorkbenchLeftEdge,
  getWorkbenchRightEdge,
  worldToTargetBase,
  yawQuaternion,
  type AssetCategory,
  type AssetInstance,
  type AssetKind,
  type WorkcellState,
} from '../domain/assets'
import { WORKCELL, type CellDefinition } from '../domain/cell'
import {
  clamp,
  degToRad,
  radToDeg,
  type Pose,
  type Quat,
  type Vec3,
} from '../domain/math'
import type {
  CompiledSequence,
  MotionPhase,
  MotionStepKind,
  WorkpieceState,
} from '../domain/motion'
import {
  DEFAULT_ROBOT_ID,
  ROBOT_CATALOG,
  clampToLimits,
  getRobotDefinition,
  isWithinLimits,
  toolDownQuaternion,
  type RobotDefinition,
} from '../domain/robot'
import { useI18n, type MessageKey } from '../i18n/messages'
import type { ThemeName } from '../rendering/palette'
import {
  buildBinColliders,
  buildConveyorColliders,
  buildStaticColliders,
  inspectArmCollisions,
  inspectObjectPlacement,
  makeOBB,
  obbOverlaps,
  assetOBB,
  worldHalfHeight,
} from '../simulation/collision'
import { isAssetOnBelt, stepAssetOnBelt } from '../simulation/conveyor'
import { AssetPhysicsWorld, PHYSICS_STEP, type PhysicsPose } from '../simulation/physics'
import {
  emptySequence,
  planManualJointPath,
  planWorkcellMotion,
  resolveTaskOrientations,
  type PlanFailure,
} from '../simulation/planner'
import {
  forwardKinematics,
  generateDefaultSeeds,
  solveIK,
  type IKResult,
} from '../simulation/kinematics'
import {
  findSpawnPose,
  isAssetOffWorkbench,
  resolveAssetDragPosition,
  resolveTargetDragPosition,
} from '../simulation/interaction'
import { rotateAssetPose, type RotateAxis } from '../simulation/manipulation'
import { quatFromTuple, quatToTuple } from '../simulation/math'
import {
  defaultTargetFields,
  getTargetFields,
  getTargetPresets,
  type TargetField,
  type TargetFields,
  type TargetPresetKey,
} from '../simulation/preset'
import { sampleSequence } from '../simulation/sequence'
import {
  findStableRestCenter,
  getSupportSurfaces,
} from '../simulation/support'
import type { SceneRay } from '../rendering/WorkcellScene'

export type PlaybackSpeed = 0.5 | 1 | 2
export type InteractionSource = 'sequence' | 'manual'
export type RunStateKey = 'ready' | 'running' | 'paused' | 'complete' | 'manual'
export type FeedbackTone = 'idle' | 'success' | 'warning' | 'danger'
export type PlanStateKey = 'ready' | 'planning' | 'settling' | 'error'

export interface IKFeedback {
  tone: FeedbackTone
  title: string
  detail: string
}

export interface SafetyNotice {
  tone: FeedbackTone
  kind: 'normal' | 'blocked' | 'limit'
  targets: string
  joint: string
  min: number
  max: number
}

const FIXED_OBJECT_IDS = ['robot', 'gripper', 'workbench', 'bin', 'conveyor', 'target', 'workArea'] as const
const MIN_TARGET_Y = WORKCELL.tableTopY - WORKCELL.robotBase[1] - 0.005
const WORKBENCH_KEY = 'axis6.theme'
const WORKPIECE_MESSAGE_KEYS: Record<WorkpieceState, MessageKey> = {
  bin: 'motion.workpiece.bin',
  gripped: 'motion.workpiece.gripped',
  placed: 'motion.workpiece.placed',
}
const KIND_MESSAGE_KEYS: Record<MotionStepKind, MessageKey> = {
  MoveJ: 'motion.kind.MoveJ',
  MoveL: 'motion.kind.MoveL',
  Gripper: 'motion.kind.Gripper',
}
const PHYSICS_ANIMATION_MAX_SECONDS = 3.2
const ROTATE_SETTLE_DELAY_MS = 120

interface DragSession {
  id: string
  kind: 'asset' | 'target' | 'conveyor' | 'bin'
  startJoints: number[]
  originAsset?: { position: Vec3; quaternion: Quat }
  originTarget?: TargetFields
  lastValidAsset?: { position: Vec3; quaternion: Quat }
  lastValidTarget?: { position: Vec3; yawDeg: number }
  /** 固定设备拖拽：起始偏移、抓取平面与抓取点、随动资产。 */
  originOffsets?: [number, number]
  startPointer?: [number, number]
  planeY?: number
  ridingOrigins?: Record<string, Vec3>
  ridingIds?: string[]
  moved?: boolean
  lastValidOffsets?: [number, number]
  valid: boolean
  freeLift?: boolean
}

export type { RotateAxis }

function readStoredTheme(): ThemeName {
  if (typeof window === 'undefined') return 'blueprint'
  try {
    const stored = window.localStorage.getItem(WORKBENCH_KEY)
    return stored === 'paper' ? 'paper' : 'blueprint'
  } catch {
    return 'blueprint'
  }
}

function cloneJoints(joints: readonly number[]): number[] {
  return [...joints]
}

function snapshotAssets(assets: readonly AssetInstance[]): AssetInstance[] {
  return assets.map((asset) => ({
    ...asset,
    position: [...asset.position] as Vec3,
    quaternion: [...asset.quaternion] as Quat,
  }))
}

function activeAsset(state: WorkcellState): AssetInstance | null {
  return state.workpieces.find((item) => item.id === state.activeWorkpieceId) ?? null
}

function wrapDegrees(value: number): number {
  return ((((value + 180) % 360) + 360) % 360) - 180
}

function uniqueSeedList(seeds: readonly (readonly number[])[], limit = 90): number[][] {
  const result: number[][] = []
  const seen = new Set<string>()
  for (const seed of seeds) {
    if (result.length >= limit) break
    const key = seed.map((value) => value.toFixed(4)).join(',')
    if (seen.has(key)) continue
    seen.add(key)
    result.push([...seed])
  }
  return result
}

export function useWorkcell() {
  const { t } = useI18n()

  const robotId = ref<string>(DEFAULT_ROBOT_ID)
  const robot = computed<RobotDefinition>(() => getRobotDefinition(robotId.value))
  const robots = ROBOT_CATALOG
  const state = reactive<WorkcellState>(createInitialWorkcellState(WORKCELL))
  const cell = computed(() => getCellForState(WORKCELL, state))
  const activeWorkpiece = computed(() => activeAsset(state))

  const theme = ref<ThemeName>(readStoredTheme())
  const source = ref<InteractionSource>('sequence')
  const isPlaying = ref(false)
  const isSettling = ref(false)
  const isDragging = ref(false)
  const tweenActive = ref(false)
  const jointMotionActive = ref(false)
  const time = ref(0)
  const speed = ref<PlaybackSpeed>(1)
  const target = reactive<TargetFields>(defaultTargetFields(WORKCELL))
  const targetFields = computed(() => getTargetFields(cell.value, robot.value))
  const ikResult = ref<IKResult | null>(null)
  const ikCollisionBlocked = ref<string | null>(null)
  const selectedId = ref<string | null>(null)
  const selectionInvalid = ref(false)
  const rotationMode = ref<string | null>(null)
  const planDirty = ref(false)
  /** 播放完成后若传送带开始搬运活动工件，才把状态位姿提交到目标；此前保持状态在取件处，便于复位/回放。 */
  const activePlacementCommitted = ref(false)
  const safetyNotice = reactive<SafetyNotice>({
    tone: 'success',
    kind: 'normal',
    targets: '',
    joint: '',
    min: 0,
    max: 0,
  })

  const visibility = reactive<Record<string, boolean>>({
    ...Object.fromEntries(FIXED_OBJECT_IDS.map((id) => [id, true])),
    ...Object.fromEntries(allAssets(state).map((asset) => [asset.id, true])),
  })

  const initialJoints = robotHomeJoints()
  const initialTargetPose = getTargetWorldPose([target.x, target.y, target.z], target.yawDeg, cell.value)
  const initialPlan = planWorkcellMotion({
    robot: robot.value,
    cell: cell.value,
    workpieces: snapshotAssets(state.workpieces),
    obstacles: snapshotAssets(state.obstacles),
    activeWorkpieceId: state.activeWorkpieceId ?? '',
    target: initialTargetPose,
    startJoints: initialJoints,
    homeJoints: initialJoints,
  })
  const sequence = ref<CompiledSequence>(initialPlan.ok ? initialPlan.sequence : emptySequence(initialJoints))
  const planState = ref<PlanStateKey>(initialPlan.ok ? 'ready' : 'error')
  const planError = ref<PlanFailure | null>(initialPlan.ok ? null : initialPlan.error)
  const planRevision = ref(initialPlan.ok ? 1 : 0)
  const manualJoints = ref<number[]>([...initialJoints])

  let dragSession: DragSession | null = null

  let playbackRaf = 0
  let tweenRaf = 0
  let planTimer: ReturnType<typeof setTimeout> | null = null
  let planToken = 0
  let physicsRaf = 0
  let physicsToken = 0
  let physicsWorld: AssetPhysicsWorld | null = null
  let rotationTimer: ReturnType<typeof setTimeout> | null = null
  let jointMotionTimer: ReturnType<typeof setTimeout> | null = null
  let beltRaf = 0
  let beltLast = 0
  let disposed = false

  function robotHomeJoints(def: RobotDefinition = robot.value): number[] {
    return clampToLimits(def, def.homeJointsDeg.map(degToRad))
  }

  watch(
    theme,
    (next) => {
      if (typeof document !== 'undefined') document.documentElement.dataset.theme = next
      if (typeof window !== 'undefined') {
        try {
          window.localStorage.setItem(WORKBENCH_KEY, next)
        } catch {
          // 本地存储禁用时仍可切换主题。
        }
      }
      if (typeof document !== 'undefined') syncBrowserChrome()
    },
    { immediate: true },
  )

  const sequenceFrame = computed(() => {
    if (source.value !== 'sequence' || sequence.value.samples.length === 0) return null
    return sampleSequence(sequence.value, time.value, robot.value)
  })

  const currentJoints = computed<number[]>(() => {
    if (source.value === 'manual' || !sequenceFrame.value) return [...manualJoints.value]
    return [...sequenceFrame.value.joints]
  })

  const currentTcp = computed<Pose>(() => forwardKinematics(robot.value, currentJoints.value).tcp)
  const currentAperture = computed(() => {
    if (source.value === 'manual' || !sequenceFrame.value) return 1
    return sequenceFrame.value.aperture
  })
  const workpieceState = computed<WorkpieceState>(() => sequenceFrame.value?.workpiece ?? 'bin')
  const currentStepIndex = computed(() => sequenceFrame.value?.stepIndex ?? -1)
  const currentStep = computed(() => sequence.value.steps[currentStepIndex.value] ?? null)
  const currentStepProgress = computed(() => sequenceFrame.value?.progress ?? 0)
  const currentPhase = computed<MotionPhase>(() => sequenceFrame.value?.phase ?? 'approach')
  const isComplete = computed(
    () =>
      source.value === 'sequence' &&
      sequence.value.samples.length > 0 &&
      time.value >= sequence.value.duration - 1e-6,
  )

  const runState = computed<{ key: RunStateKey; label: string; code: string }>(() => {
    if (source.value === 'manual') return { key: 'manual', label: t('motion.run.manual'), code: 'MANUAL' }
    if (isPlaying.value) return { key: 'running', label: t('motion.run.running'), code: 'RUNNING' }
    if (isComplete.value) return { key: 'complete', label: t('motion.run.complete'), code: 'COMPLETE' }
    if (time.value > 1e-6) return { key: 'paused', label: t('motion.run.paused'), code: 'HOLD' }
    return { key: 'ready', label: t('motion.run.ready'), code: 'READY' }
  })

  const stepKindLabel = computed(() =>
    currentStep.value ? t(KIND_MESSAGE_KEYS[currentStep.value.spec.kind]) : t('motion.kind.manual'),
  )
  const workpieceLabel = computed(() => t(WORKPIECE_MESSAGE_KEYS[workpieceState.value]))
  const apertureLabel = computed(() => `${Math.round(currentAperture.value * 100)}%`)
  const tcpEulerDeg = computed<[number, number, number]>(() => {
    const euler = new Euler().setFromQuaternion(quatFromTuple(currentTcp.value.quaternion), 'XYZ')
    return [radToDeg(euler.x), radToDeg(euler.y), radToDeg(euler.z)]
  })
  const activeTime = computed(() => (sequenceFrame.value ? time.value : 0))
  const duration = computed(() => sequence.value.duration)
  const progressPercent = computed(() =>
    sequenceFrame.value && duration.value > 0 ? clamp(time.value / duration.value, 0, 1) : 0,
  )

  const targetWorldPose = computed(() => getTargetWorldPose([target.x, target.y, target.z], target.yawDeg, cell.value))
  const targetWorldPosition = computed<Vec3>(() => targetWorldPose.value.position)
  const targetQuaternion = computed<Quat>(() => targetWorldPose.value.quaternion)
  const targetPoseBase = computed<Pose>(() => {
    // 3R 工具偏航只等于放置方位角；手动 IK 目标必须用 placeToolYaw，而不是物体的最终偏航。
    let toolYaw = target.yawDeg
    if (robot.value.orientationMode === 'yaw-coupled' && activeWorkpiece.value) {
      const world = getTargetWorldPose([target.x, target.y, target.z], target.yawDeg, cell.value).position
      toolYaw = radToDeg(
        resolveTaskOrientations(
          robot.value,
          cell.value,
          activeWorkpiece.value,
          world,
          degToRad(target.yawDeg),
        ).placeToolYaw,
      )
    }
    return {
      position: [target.x, target.y, target.z],
      quaternion: toolDownQuaternion(degToRad(toolYaw)),
    }
  })
  const targetSupportHalfHeight = computed(() => {
    const active = activeWorkpiece.value
    return assetDefinition(active?.kind ?? 'cube').dims[1] / 2
  })
  const targetPresets = computed(() => getTargetPresets(cell.value, activeWorkpiece.value))

  /** 活动工件在序列夹持 / 放置阶段的显示位姿覆盖；其余工件全部读取物理状态。 */
  const effectiveAssets = computed<AssetInstance[]>(() => {
    const assets = allAssets(state)
    const frame = sequenceFrame.value
    const currentSequence = sequence.value
    if (!frame || source.value !== 'sequence' || !currentSequence.workpieceId) return assets
    if (!currentSequence.pickToolQuaternion || !currentSequence.pickObjectQuaternion) return assets
    const activeId = currentSequence.workpieceId
    const picked = assets.find((asset) => asset.id === activeId)
    if (!picked) return assets
    if (frame.workpiece === 'gripped') {
      const relative = quatFromTuple(currentSequence.pickToolQuaternion)
        .invert()
        .multiply(quatFromTuple(currentSequence.pickObjectQuaternion))
      const held = quatFromTuple(frame.tcp.quaternion).multiply(relative)
      const position: Vec3 = [
        cell.value.robotBase[0] + frame.tcp.position[0],
        cell.value.robotBase[1] + frame.tcp.position[1],
        cell.value.robotBase[2] + frame.tcp.position[2],
      ]
      return assets.map((asset) =>
        asset.id === activeId
          ? { ...asset, position, quaternion: quatToTuple(held) }
          : asset,
      )
    }
    if (frame.workpiece === 'placed') {
      // 播放完成后活动工件已提交到状态位姿；传送带可继续把它送向容器。
      if (isComplete.value && activePlacementCommitted.value) return assets
      return assets.map((asset) =>
        asset.id === activeId
          ? {
              ...asset,
              position: [...targetWorldPosition.value] as Vec3,
              quaternion: [...targetQuaternion.value] as Quat,
            }
          : asset,
      )
    }
    return assets
  })

  const workpiecePose = computed<{ position: Vec3; quaternion: Quat }>(() => {
    const active = activeWorkpiece.value
    const effective = active ? effectiveAssets.value.find((asset) => asset.id === active.id) : null
    if (effective) return { position: [...effective.position] as Vec3, quaternion: [...effective.quaternion] as Quat }
    return { position: [...targetWorldPosition.value] as Vec3, quaternion: [...targetQuaternion.value] as Quat }
  })

  const trajectoryWorldPoints = computed<Vec3[]>(() => {
    const base = cell.value.robotBase
    return sequence.value.samples.map((sample) => [
      base[0] + sample.tcp.position[0],
      base[1] + sample.tcp.position[1],
      base[2] + sample.tcp.position[2],
    ])
  })

  const visibleCount = computed(() => {
    let count = 0
    for (const id of FIXED_OBJECT_IDS) if (visibility[id]) count += 1
    for (const asset of allAssets(state)) if (visibility[asset.id]) count += 1
    return count
  })

  const selectedAsset = computed(() => (selectedId.value ? findAsset(state, selectedId.value) : null))
  const selectionMovable = computed(() => selectedId.value === 'target' || selectedAsset.value !== null)
  const selectionPosition = computed<Vec3 | null>(() => {
    if (selectedId.value === 'target') return [...targetWorldPosition.value] as Vec3
    if (!selectedAsset.value) return null
    const effective = effectiveAssets.value.find((asset) => asset.id === selectedId.value)
    return effective ? ([...effective.position] as Vec3) : null
  })
  /** 选中对象的朝向（XYZ 欧拉角，度）；供右栏朝向读数与旋转验收。 */
  const selectionOrientation = computed<[number, number, number] | null>(() => {
    if (selectedId.value === 'target') {
      const euler = new Euler().setFromQuaternion(quatFromTuple(targetQuaternion.value), 'XYZ')
      return [radToDeg(euler.x), radToDeg(euler.y), radToDeg(euler.z)]
    }
    if (!selectedAsset.value) return null
    const effective =
      selectedId.value === state.activeWorkpieceId
        ? effectiveAssets.value.find((asset) => asset.id === selectedId.value)
        : null
    const quaternion = effective?.quaternion ?? selectedAsset.value.quaternion
    const euler = new Euler().setFromQuaternion(quatFromTuple(quaternion), 'XYZ')
    return [radToDeg(euler.x), radToDeg(euler.y), radToDeg(euler.z)]
  })

  const planValidated = computed(
    () => planState.value === 'ready' && sequence.value.diagnostics.validated === true,
  )
  const labelsVisible = computed(
    () => !isPlaying.value && !isSettling.value && !tweenActive.value && !jointMotionActive.value,
  )

  const ikFeedback = computed<IKFeedback>(() => {
    if (ikCollisionBlocked.value) {
      return {
        tone: 'danger',
        title: t('feedback.collisionTitle'),
        detail: t('feedback.collisionDetail', { targets: ikCollisionBlocked.value }),
      }
    }
    const result = ikResult.value
    if (!result) {
      return { tone: 'idle', title: t('feedback.idleTitle'), detail: t('feedback.idleDetail') }
    }
    if (result.status === 'solved') {
      return {
        tone: 'success',
        title: t('feedback.successTitle'),
        detail: t('feedback.successDetail', {
          iterations: result.iterations,
          seed: result.usedSeedIndex + 1,
          position: (result.positionError * 1000).toFixed(3),
          orientation: radToDeg(result.orientationError).toFixed(3),
        }),
      }
    }
    if (result.status === 'unreachable') {
      if (result.reason === 'beyond-reach') {
        return {
          tone: 'danger',
          title: t('feedback.reachTitle'),
          detail: t('feedback.reachDetail', { reach: robot.value.reachRadius.toFixed(3) }),
        }
      }
      if (result.reason === 'below-mount-plane') {
        return { tone: 'danger', title: t('feedback.heightTitle'), detail: t('feedback.heightDetail') }
      }
      return { tone: 'danger', title: t('feedback.invalidTitle'), detail: t('feedback.invalidDetail') }
    }
    const residual = {
      seeds: result.seedsTried,
      position: (result.positionError * 1000).toFixed(1),
      orientation: radToDeg(result.orientationError).toFixed(2),
    }
    if (result.reason === 'joint-limit') {
      return {
        tone: 'warning',
        title: t('feedback.jointLimitTitle'),
        detail: t('feedback.jointLimitDetail', residual),
      }
    }
    if (result.reason === 'iteration-limit') {
      return {
        tone: 'warning',
        title: t('feedback.iterationLimitTitle'),
        detail: t('feedback.iterationLimitDetail', residual),
      }
    }
    return {
      tone: 'warning',
      title: t('feedback.stagnatedTitle'),
      detail: t('feedback.stagnatedDetail', residual),
    }
  })

  function setSafetyNormal(): void {
    safetyNotice.tone = 'success'
    safetyNotice.kind = 'normal'
    safetyNotice.targets = ''
    safetyNotice.joint = ''
  }

  function setSafetyBlocked(targets: string): void {
    safetyNotice.tone = 'danger'
    safetyNotice.kind = 'blocked'
    safetyNotice.targets = targets
    safetyNotice.joint = ''
  }

  function setSafetyLimit(joint: string, min: number, max: number): void {
    safetyNotice.tone = 'warning'
    safetyNotice.kind = 'limit'
    safetyNotice.joint = joint
    safetyNotice.min = min
    safetyNotice.max = max
    safetyNotice.targets = ''
  }

  function stopPlaybackLoop(): void {
    if (playbackRaf) cancelAnimationFrame(playbackRaf)
    playbackRaf = 0
  }

  function cancelTween(): void {
    if (tweenRaf) cancelAnimationFrame(tweenRaf)
    tweenRaf = 0
    tweenActive.value = false
  }

  function cancelPlanTimer(): void {
    if (planTimer !== null) clearTimeout(planTimer)
    planTimer = null
    planToken += 1
  }

  function cancelRotationTimer(): void {
    if (rotationTimer !== null) clearTimeout(rotationTimer)
    rotationTimer = null
  }

  /** 手动点动也会驱动机械臂：短暂隐藏非目标标签，停手后恢复。 */
  function pulseJointMotion(): void {
    jointMotionActive.value = true
    if (jointMotionTimer !== null) clearTimeout(jointMotionTimer)
    jointMotionTimer = setTimeout(() => {
      jointMotionTimer = null
      jointMotionActive.value = false
    }, 260)
  }

  function stopPhysicsAnimation(): void {
    if (physicsRaf) cancelAnimationFrame(physicsRaf)
    physicsRaf = 0
    physicsToken += 1
    physicsWorld = null
    isSettling.value = false
  }

  function pause(): void {
    isPlaying.value = false
    stopPlaybackLoop()
  }

  function runPlaybackLoop(): void {
    stopPlaybackLoop()
    let last = performance.now()
    const tick = (now: number): void => {
      if (!isPlaying.value) return
      // 按真实时间推进（上限 0.35 s），低帧率/软件渲染时也不至于把 9.82 s 的轨迹拖成半分钟。
      const dt = Math.min(0.35, Math.max(0, (now - last) / 1000))
      last = now
      const length = sequence.value.duration
      const next = time.value + dt * speed.value
      if (next >= length) {
        time.value = length
        isPlaying.value = false
        playbackRaf = 0
        return
      }
      time.value = next
      playbackRaf = requestAnimationFrame(tick)
    }
    playbackRaf = requestAnimationFrame(tick)
  }

  /**
   * 3R 无腕部回转：取件工具偏航=取件方位角、放置工具偏航=目标方位角，
   * 目标物体的有效偏航 = 放置方位角 + 工件偏航 - 取件方位角。规划前把目标字段同步为该偏航，
   * 使目标标记、规划器与最终放置姿态一致。
   */
  function syncThreeRTargetYaw(): void {
    if (robot.value.orientationMode !== 'yaw-coupled') return
    const active = activeWorkpiece.value
    if (!active) return
    const pose = getTargetWorldPose([target.x, target.y, target.z], target.yawDeg, cell.value)
    const orientations = resolveTaskOrientations(
      robot.value,
      cell.value,
      active,
      pose.position,
      degToRad(target.yawDeg),
    )
    const nextYaw = wrapDegrees(radToDeg(orientations.targetObjectYaw))
    if (Math.abs(nextYaw - target.yawDeg) > 1e-6) {
      target.yawDeg = nextYaw
      // 偏航变化会影响四角支撑；重新吸附目标高度，避免 3R 自动对齐后目标失支撑。
      snapTargetYToActive()
    }
  }

  function buildPlanRequest(startJoints: readonly number[]): Parameters<typeof planWorkcellMotion>[0] {
    syncThreeRTargetYaw()
    const pose = getTargetWorldPose([target.x, target.y, target.z], target.yawDeg, cell.value)
    return {
      robot: robot.value,
      cell: cell.value,
      workpieces: snapshotAssets(state.workpieces),
      obstacles: snapshotAssets(state.obstacles),
      activeWorkpieceId: state.activeWorkpieceId ?? '',
      target: { position: [...pose.position] as Vec3, quaternion: [...pose.quaternion] as Quat },
      startJoints: cloneJoints(startJoints),
      homeJoints: robotHomeJoints(),
    }
  }

  function scheduleReplan(startJoints: readonly number[] = manualJoints.value, delay = 24): void {
    cancelPlanTimer()
    cancelRotationTimer()
    // 下一次轨迹求解：容器计数清零。
    state.containerCount = 0
    planDirty.value = false
    activePlacementCommitted.value = false
    const token = planToken
    const request = buildPlanRequest(startJoints)
    planState.value = 'planning'
    planError.value = null
    time.value = 0
    planTimer = setTimeout(() => {
      planTimer = null
      if (token !== planToken) return
      const result = planWorkcellMotion(request)
      if (token !== planToken) return
      planRevision.value += 1
      if (result.ok) {
        sequence.value = result.sequence
        planError.value = null
        planState.value = 'ready'
        planDirty.value = false
        setSafetyNormal()
        if (source.value !== 'manual') {
          source.value = 'sequence'
          time.value = 0
          manualJoints.value = cloneJoints(result.sequence.steps[0]?.startJoint ?? startJoints)
        }
      } else {
        sequence.value = emptySequence(startJoints)
        planError.value = result.error
        planState.value = 'error'
        planDirty.value = false
        if (source.value !== 'manual') {
          source.value = 'sequence'
          time.value = 0
          manualJoints.value = cloneJoints(startJoints)
        }
      }
    }, delay)
  }

  /** 场景修改的统一入口：冻结当前机械臂位姿、停止回放与沉降，并清空旧的动态轨迹。 */
  function beginSceneMutation(): number[] {
    const start = cloneJoints(currentJoints.value)
    pause()
    cancelTween()
    cancelPlanTimer()
    cancelRotationTimer()
    stopPhysicsAnimation()
    manualJoints.value = cloneJoints(start)
    source.value = 'sequence'
    time.value = 0
    sequence.value = emptySequence(start)
    planError.value = null
    planState.value = 'planning'
    planDirty.value = false
    activePlacementCommitted.value = false
    ikResult.value = null
    ikCollisionBlocked.value = null
    return start
  }

  /** 从状态与显隐中删除实体（不触发沉降/求解）；用于掉台与容器收集。 */
  function deleteAssetsFromState(ids: ReadonlySet<string>, nextActive?: 'auto' | 'none'): boolean {
    let activeRemoved = false
    for (const id of ids) {
      const asset = findAsset(state, id)
      if (!asset) continue
      const list = asset.category === 'workpiece' ? state.workpieces : state.obstacles
      const index = list.findIndex((item) => item.id === id)
      if (index >= 0) list.splice(index, 1)
      delete visibility[id]
      if (selectedId.value === id) {
        selectedId.value = null
        selectionInvalid.value = false
        rotationMode.value = null
      }
      if (state.activeWorkpieceId === id) activeRemoved = true
    }
    if (activeRemoved && nextActive !== 'none') {
      const next = state.workpieces[0] ?? null
      state.activeWorkpieceId = next?.id ?? null
      if (next) snapTargetYToActive()
    } else if (activeRemoved) {
      state.activeWorkpieceId = null
    }
    return activeRemoved
  }

  function applyPhysicsPoses(poses: Record<string, PhysicsPose>): void {
    for (const asset of allAssets(state)) {
      const pose = poses[asset.id]
      if (!pose) continue
      asset.position = [...pose.position] as Vec3
      asset.quaternion = [...pose.quaternion] as Quat
    }
    // 掉出工作台即删除实体（工件与障碍物都适用）。
    const fallen = allAssets(state).filter((asset) => isAssetOffWorkbench(asset, cell.value))
    if (fallen.length > 0) deleteAssetsFromState(new Set(fallen.map((asset) => asset.id)))
  }

  function startSettle(startJoints: readonly number[]): void {
    cancelPlanTimer()
    cancelRotationTimer()
    pause()
    cancelTween()
    stopPhysicsAnimation()
    const start = cloneJoints(startJoints)
    manualJoints.value = cloneJoints(start)
    source.value = 'sequence'
    time.value = 0
    sequence.value = emptySequence(start)
    planError.value = null
    planState.value = 'settling'
    setSafetyNormal()
    const world = new AssetPhysicsWorld(cell.value, snapshotAssets(allAssets(state)))
    physicsWorld = world
    isSettling.value = true
    const token = ++physicsToken
    let last = performance.now()
    let first = true
    const tick = (now: number): void => {
      if (token !== physicsToken || physicsWorld !== world) return
      // 低帧率（软件渲染）下也按真实时间推进物理，最多 24 步/帧，避免沉降动画拖长到数秒。
      const dt = first ? 1 / 60 : Math.min(0.25, Math.max(0, (now - last) / 1000))
      last = now
      first = false
      const steps = Math.max(1, Math.min(24, Math.ceil(dt / PHYSICS_STEP)))
      for (let step = 0; step < steps; step += 1) world.step()
      applyPhysicsPoses(world.getPoses())
      if (world.elapsed >= PHYSICS_ANIMATION_MAX_SECONDS || (world.elapsed >= 0.55 && world.isSettled())) {
        applyPhysicsPoses(world.getPoses())
        physicsWorld = null
        physicsRaf = 0
        isSettling.value = false
        scheduleReplan(start, 20)
        return
      }
      physicsRaf = requestAnimationFrame(tick)
    }
    physicsRaf = requestAnimationFrame(tick)
  }

  function play(): void {
    if (isSettling.value) return
    cancelTween()
    pause()
    cancelPlanTimer()
    cancelRotationTimer()
    const atEnd = sequence.value.samples.length > 0 && time.value >= sequence.value.duration - 1e-6
    const needsReplan =
      source.value === 'manual' ||
      sequence.value.samples.length === 0 ||
      planState.value === 'error' ||
      planState.value === 'planning' ||
      planDirty.value ||
      atEnd
    if (needsReplan) {
      const start = cloneJoints(source.value === 'manual' ? manualJoints.value : currentJoints.value)
      // 下一次轨迹求解：容器计数清零。
      state.containerCount = 0
      const result = planWorkcellMotion(buildPlanRequest(start))
      planRevision.value += 1
      if (!result.ok) {
        sequence.value = emptySequence(start)
        planError.value = result.error
        planState.value = 'error'
        planDirty.value = false
        source.value = 'sequence'
        manualJoints.value = cloneJoints(start)
        time.value = 0
        return
      }
      sequence.value = result.sequence
      planError.value = null
      planState.value = 'ready'
      planDirty.value = false
      activePlacementCommitted.value = false
      manualJoints.value = cloneJoints(start)
      source.value = 'sequence'
      time.value = 0
    }
    if (time.value >= sequence.value.duration - 1e-6) time.value = 0
    if (isPlaying.value) return
    isPlaying.value = true
    runPlaybackLoop()
  }

  function togglePlay(): void {
    if (isPlaying.value) pause()
    else play()
  }

  function resetSequence(): void {
    if (isSettling.value) return
    pause()
    cancelTween()
    cancelRotationTimer()
    if (
      planDirty.value ||
      sequence.value.samples.length === 0 ||
      planState.value === 'error' ||
      planState.value === 'planning'
    ) {
      const start = cloneJoints(manualJoints.value)
      scheduleReplan(start, 20)
      return
    }
    cancelPlanTimer()
    source.value = 'sequence'
    time.value = 0
    ikResult.value = null
    ikCollisionBlocked.value = null
    planState.value = 'ready'
  }

  function seek(nextTime: number): void {
    if (!Number.isFinite(nextTime) || isSettling.value || sequence.value.samples.length === 0) return
    if (planDirty.value) {
      scheduleReplan(cloneJoints(manualJoints.value), 20)
      return
    }
    pause()
    cancelTween()
    cancelRotationTimer()
    source.value = 'sequence'
    time.value = clamp(nextTime, 0, sequence.value.duration)
    ikResult.value = null
    ikCollisionBlocked.value = null
  }

  function setSpeed(nextSpeed: PlaybackSpeed): void {
    speed.value = nextSpeed
  }

  function enterManual(): void {
    if (isPlaying.value) pause()
    cancelTween()
    cancelRotationTimer()
    rotationMode.value = null
    if (source.value !== 'manual') {
      manualJoints.value = cloneJoints(currentJoints.value)
      source.value = 'manual'
    }
    time.value = 0
    ikResult.value = null
    ikCollisionBlocked.value = null
    selectionInvalid.value = false
  }

  function armHitsForManual(joints: readonly number[]): string[] {
    if (!isWithinLimits(robot.value, joints)) return ['joint-limits']
    const activeId = state.activeWorkpieceId
    const hits = inspectArmCollisions({
      robot: robot.value,
      cell: cell.value,
      joints,
      aperture: 1,
      assets: allAssets(state),
      staticColliders: buildStaticColliders(cell.value),
      ignoreStaticIds: ['robot-base'],
      ignoreGripperAssetIds: activeId ? [activeId] : [],
    })
    return [...new Set(hits.map((hit) => hit.targetId))]
  }

  function armConfigurationFree(joints: readonly number[]): boolean {
    return armHitsForManual(joints).length === 0
  }

  function armSweptFree(from: readonly number[], to: readonly number[]): boolean {
    if (!armConfigurationFree(from) || !armConfigurationFree(to)) return false
    const steps = Math.max(1, Math.ceil(maxJointDelta(from, to) / 0.035))
    for (let index = 1; index <= steps; index += 1) {
      const u = index / steps
      if (!armConfigurationFree(from.map((value, jointIndex) => value + ((to[jointIndex] ?? value) - value) * u))) {
        return false
      }
    }
    return true
  }

  function maxJointDelta(a: readonly number[], b: readonly number[]): number {
    let largest = 0
    for (let index = 0; index < a.length; index += 1) {
      largest = Math.max(largest, Math.abs((a[index] ?? 0) - (b[index] ?? 0)))
    }
    return largest
  }

  function tweenManualTo(nextJoints: readonly number[]): void {
    cancelTween()
    tweenActive.value = true
    const from = [...manualJoints.value]
    const targetValues = [...nextJoints]
    const started = performance.now()
    const duration = 420
    const step = (now: number): void => {
      const u = clamp((now - started) / duration, 0, 1)
      const eased = u * u * (3 - 2 * u)
      manualJoints.value = from.map((value, index) => value + (targetValues[index] - value) * eased)
      if (u < 1) {
        tweenRaf = requestAnimationFrame(step)
      } else {
        tweenRaf = 0
        tweenActive.value = false
        manualJoints.value = [...targetValues]
      }
    }
    tweenRaf = requestAnimationFrame(step)
  }

  function tweenManualAlong(points: readonly number[][]): void {
    if (points.length < 2) return
    cancelTween()
    tweenActive.value = true
    const path = points.map(cloneJoints)
    const lengths: number[] = [0]
    for (let index = 1; index < path.length; index += 1) {
      lengths.push(lengths[index - 1] + Math.hypot(...path[index].map((value, j) => value - path[index - 1][j])))
    }
    const total = lengths[lengths.length - 1]
    if (total < 1e-9) {
      tweenActive.value = false
      manualJoints.value = cloneJoints(path[path.length - 1])
      return
    }
    const started = performance.now()
    const duration = Math.max(420, Math.min(1100, total * 260))
    const step = (now: number): void => {
      const u = clamp((now - started) / duration, 0, 1)
      const distance = (u * u * (3 - 2 * u)) * total
      let segment = 1
      while (segment < path.length - 1 && lengths[segment] < distance) segment += 1
      const span = lengths[segment] - lengths[segment - 1]
      const t = span <= 1e-12 ? 1 : clamp((distance - lengths[segment - 1]) / span, 0, 1)
      manualJoints.value = path[segment - 1].map(
        (value, index) => value + (path[segment][index] - value) * t,
      )
      if (u < 1) {
        tweenRaf = requestAnimationFrame(step)
      } else {
        tweenRaf = 0
        tweenActive.value = false
        manualJoints.value = cloneJoints(path[path.length - 1])
      }
    }
    tweenRaf = requestAnimationFrame(step)
  }

  function onJointInput(index: number, degrees: number): void {
    if (isPlaying.value || isSettling.value || !Number.isFinite(degrees)) return
    const joint = robot.value.joints[index]
    if (!joint) return
    const before = cloneJoints(source.value === 'manual' ? manualJoints.value : currentJoints.value)
    const clamped = clamp(degrees, radToDeg(joint.min), radToDeg(joint.max))
    const candidate = [...before]
    candidate[index] = degToRad(clamped)
    const wasLimited = Math.abs(clamped - degrees) > 1e-6
    if (!isWithinLimits(robot.value, candidate) || !armSweptFree(before, candidate)) {
      const targets = armHitsForManual(candidate)
      setSafetyBlocked(targets.join(', ') || 'path')
      return
    }
    cancelTween()
    if (source.value !== 'manual') {
      manualJoints.value = [...before]
      source.value = 'manual'
      time.value = 0
    }
    manualJoints.value = candidate
    pulseJointMotion()
    ikResult.value = null
    ikCollisionBlocked.value = null
    if (wasLimited) setSafetyLimit(joint.id, Math.round(radToDeg(joint.min) * 10) / 10, Math.round(radToDeg(joint.max) * 10) / 10)
    else setSafetyNormal()
  }

  function resetManualHome(): void {
    if (isPlaying.value || isSettling.value) return
    cancelRotationTimer()
    const before = cloneJoints(source.value === 'manual' ? manualJoints.value : currentJoints.value)
    const home = robotHomeJoints()
    cancelTween()
    ikResult.value = null
    ikCollisionBlocked.value = null
    if (armSweptFree(before, home)) {
      source.value = 'manual'
      time.value = 0
      manualJoints.value = home
      setSafetyNormal()
      return
    }
    const path = planManualJointPath({
      robot: robot.value,
      cell: cell.value,
      assets: snapshotAssets(allAssets(state)),
      activeWorkpieceId: state.activeWorkpieceId,
      start: before,
      goal: home,
      homeJoints: home,
    })
    if (!path) {
      setSafetyBlocked(armHitsForManual(home).join(', ') || 'path')
      return
    }
    cancelTween()
    if (source.value !== 'manual') manualJoints.value = [...before]
    source.value = 'manual'
    time.value = 0
    setSafetyNormal()
    tweenManualAlong(path)
  }

  function onTargetInput(field: TargetField, value: number): void {
    if (!Number.isFinite(value)) return
    const start = beginSceneMutation()
    const definition = targetFields.value.find((item) => item.key === field)
    if (!definition) return
    target[field] = clamp(value, definition.min, definition.max)
    // 目标只能稳定落在支撑面上：X/Z 变化时自动吸附到当前最高支撑面（台面/带面/箱底/物体顶面）。
    if (field === 'x' || field === 'z') snapTargetYToActive()
    scheduleReplan(start, 45)
  }

  function solveTarget(): void {
    if (isSettling.value) return
    if (isPlaying.value) pause()
    cancelTween()
    cancelRotationTimer()
    syncThreeRTargetYaw()
    const start = cloneJoints(source.value === 'manual' ? manualJoints.value : currentJoints.value)
    if (source.value !== 'manual') {
      manualJoints.value = [...start]
      source.value = 'manual'
      time.value = 0
    }
    ikResult.value = null
    ikCollisionBlocked.value = null
    const pose = targetPoseBase.value
    if (![...pose.position, ...pose.quaternion].every((value) => Number.isFinite(value))) {
      ikResult.value = {
        status: 'unreachable',
        reason: 'invalid-target',
        joints: null,
        iterations: 0,
        positionError: Number.POSITIVE_INFINITY,
        orientationError: Number.POSITIVE_INFINITY,
        usedSeedIndex: -1,
        seedsTried: 0,
      }
      return
    }
    const seeds = uniqueSeedList([start, ...generateDefaultSeeds(robot.value, pose)])
    let offset = 0
    let lastResult: IKResult | null = null
    let blockedTargets: string[] = []
    while (offset < seeds.length) {
      const result = solveIK(robot.value, pose, {
        seeds: seeds.slice(offset),
        minY: MIN_TARGET_Y,
        maxIterations: 220,
        maxStepRad: 0.3,
        positionTolerance: 5e-4,
        orientationTolerance: 2e-3,
      })
      lastResult = result
      if (result.status !== 'solved' || !result.joints) break
      const usedSeed = offset + Math.max(0, result.usedSeedIndex)
      if (armConfigurationFree(result.joints)) {
        let path: number[][] | null = armSweptFree(start, result.joints)
          ? [cloneJoints(start), cloneJoints(result.joints)]
          : planManualJointPath({
              robot: robot.value,
              cell: cell.value,
              assets: snapshotAssets(allAssets(state)),
              activeWorkpieceId: state.activeWorkpieceId,
              start,
              goal: result.joints,
              homeJoints: robotHomeJoints(),
            })
        if (!path) {
          blockedTargets = ['path']
          offset = usedSeed + 1
          continue
        }
        ikResult.value = result
        setSafetyNormal()
        if (path.length > 2) tweenManualAlong(path)
        else tweenManualTo(result.joints)
        return
      }
      blockedTargets = armHitsForManual(result.joints)
      offset = usedSeed + 1
    }
    if (blockedTargets.length > 0) {
      ikCollisionBlocked.value = blockedTargets.join(', ')
      setSafetyBlocked(ikCollisionBlocked.value)
    } else if (lastResult) {
      ikResult.value = lastResult
    }
  }

  function applyTargetPreset(key: TargetPresetKey): void {
    if (isSettling.value) return
    const preset = targetPresets.value.find((item) => item.key === key)
    if (!preset) return
    const start = beginSceneMutation()
    Object.assign(target, preset.values)
    scheduleReplan(start, 20)
  }

  function toggleVisibility(id: string): void {
    if (!(id in visibility)) return
    visibility[id] = !visibility[id]
  }

  function setTheme(next: ThemeName): void {
    theme.value = next
  }

  function snapTargetYToActive(): boolean {
    const active = activeWorkpiece.value
    if (!active) return false
    const definition = assetDefinition(active.kind)
    const base = cell.value.robotBase
    const x = base[0] + target.x
    const z = base[2] + target.z
    const surfaces = getSupportSurfaces(cell.value, allAssets(state), active.id)
    const rest = findStableRestCenter(x, z, definition.dims, yawQuaternion(degToRad(target.yawDeg)), surfaces)
    if (!rest) return false
    target.x = rest[0] - base[0]
    target.y = rest[1] - base[1]
    target.z = rest[2] - base[2]
    return true
  }

  /**
   * 布局变化（传送带/料箱移动、台面变宽、换臂）后保证目标仍有稳定支撑：
   * 先原位吸附；若目标跨在带面/台面交界等失支撑位置，按确定性小偏移寻找最近可支撑落点；
   * 最后退回到当前传送带可达端或默认目标，避免出现无法解释的 target-unsupported。
   */
  function ensureTargetSupported(): boolean {
    if (snapTargetYToActive()) return true
    const fields = targetFields.value
    const limits = Object.fromEntries(fields.map((field) => [field.key, field])) as Record<
      TargetField,
      (typeof fields)[number]
    >
    const base = { x: target.x, z: target.z }
    const nudges: Array<[number, number]> = [
      [0, -0.12],
      [0, 0.12],
      [0, -0.2],
      [0, 0.2],
      [-0.12, 0],
      [0.12, 0],
      [-0.12, -0.12],
      [0.12, -0.12],
      [-0.12, 0.12],
      [0.12, 0.12],
    ]
    for (const [dx, dz] of nudges) {
      target.x = clamp(base.x + dx, limits.x.min, limits.x.max)
      target.z = clamp(base.z + dz, limits.z.min, limits.z.max)
      if (snapTargetYToActive()) return true
    }
    // 退回传送带起点附近（带体移动后仍可达、有带面支撑）。
    target.x = clamp(
      Math.min(cell.value.conveyor.endX - 0.15, Math.max(cell.value.conveyor.startX + 0.16, 0.2)) -
        cell.value.robotBase[0],
      limits.x.min,
      limits.x.max,
    )
    target.z = clamp(cell.value.conveyor.centerZ - cell.value.robotBase[2], limits.z.min, limits.z.max)
    if (snapTargetYToActive()) return true
    Object.assign(target, defaultTargetFields(WORKCELL))
    return snapTargetYToActive()
  }

  function selectObject(id: string | null): void {
    if (id !== null && !(id in visibility) && !findAsset(state, id)) return
    if (id !== selectedId.value) selectionInvalid.value = false
    if (id !== rotationMode.value) rotationMode.value = null
    selectedId.value = id
    if (!id) return
    const asset = findAsset(state, id)
    if (asset?.category === 'workpiece' && state.activeWorkpieceId !== id) {
      if (isSettling.value) stopPhysicsAnimation()
      const start = beginSceneMutation()
      state.activeWorkpieceId = id
      snapTargetYToActive()
      scheduleReplan(start, 20)
    }
  }

  function clearSelection(): void {
    selectedId.value = null
    selectionInvalid.value = false
    rotationMode.value = null
  }

  function nextAssetIndex(category: AssetCategory): number {
    const used = new Set<number>()
    for (const asset of category === 'workpiece' ? state.workpieces : state.obstacles) {
      const match = /-(\d+)$/.exec(asset.id)
      if (match) used.add(Number(match[1]))
    }
    let index = 1
    while (used.has(index)) index += 1
    return index
  }

  function addAsset(kind: AssetKind): boolean {
    const definition = assetDefinition(kind)
    if (isSettling.value) stopPhysicsAnimation()
    const start = beginSceneMutation()
    const spawn = findSpawnPose(
      definition,
      cell.value,
      allAssets(state),
      buildStaticColliders(cell.value),
      robot.value,
      start,
      definition.category,
    )
    if (!spawn) {
      scheduleReplan(start, 20)
      return false
    }
    const instance = createAssetInstance(
      kind,
      nextAssetIndex(definition.category),
      spawn.position,
      yawQuaternion(spawn.yawRad),
    )
    if (definition.category === 'workpiece') state.workpieces.push(instance)
    else state.obstacles.push(instance)
    visibility[instance.id] = true
    selectedId.value = instance.id
    rotationMode.value = null
    selectionInvalid.value = false
    if (definition.category === 'workpiece') {
      state.activeWorkpieceId = instance.id
      snapTargetYToActive()
    }
    startSettle(start)
    return true
  }

  function removeAsset(id: string): boolean {
    const asset = findAsset(state, id)
    if (!asset) return false
    if (isSettling.value) stopPhysicsAnimation()
    cancelRotationTimer()
    const start = beginSceneMutation()
    deleteAssetsFromState(new Set([id]))
    startSettle(start)
    return true
  }

  function setWorkbenchWidth(width: number): void {
    if (!Number.isFinite(width)) return
    const next = clamp(Math.round(width * 20) / 20, MIN_WORKBENCH_WIDTH, MAX_WORKBENCH_WIDTH)
    if (Math.abs(next - state.workbenchWidth) < 1e-9) return
    if (isSettling.value) stopPhysicsAnimation()
    const start = beginSceneMutation()
    state.workbenchWidth = next
    const fields = targetFields.value
    for (const field of fields) target[field.key] = clamp(target[field.key], field.min, field.max)
    ensureTargetSupported()
    selectionInvalid.value = false
    startSettle(start)
  }

  function startRotation(id: string): void {
    if (id !== 'target' && !findAsset(state, id)) return
    if (isPlaying.value) pause()
    selectObject(id)
    if (selectedId.value === id) rotationMode.value = id
  }

  function rotateSelected(deltaDeg: number, axis: RotateAxis = 'yaw'): void {
    if (!selectedId.value || isDragging.value || !Number.isFinite(deltaDeg) || deltaDeg === 0) return
    const id = selectedId.value
    if (id === 'target') {
      if (axis !== 'yaw') return
      // 3R 没有腕部回转，目标偏航由取放方位自动决定。
      if (robot.value.orientationMode === 'yaw-coupled') return
      if (isSettling.value) stopPhysicsAnimation()
      cancelRotationTimer()
      const start = beginSceneMutation()
      target.yawDeg = wrapDegrees(target.yawDeg + deltaDeg)
      rotationMode.value = id
      selectionInvalid.value = false
      scheduleReplan(start, 20)
      return
    }
    const asset = findAsset(state, id)
    if (!asset) return
    const displayed =
      asset.id === state.activeWorkpieceId
        ? effectiveAssets.value.find((item) => item.id === asset.id)
        : null
    if (isPlaying.value) pause()
    if (isSettling.value) stopPhysicsAnimation()
    cancelRotationTimer()
    const start = beginSceneMutation()
    if (displayed && asset.id === state.activeWorkpieceId) {
      asset.position = [...displayed.position] as Vec3
      asset.quaternion = [...displayed.quaternion] as Quat
    }
    const rotated = rotateAssetPose(asset, cell.value, allAssets(state), axis, deltaDeg)
    asset.position = [...rotated.position] as Vec3
    asset.quaternion = [...rotated.quaternion] as Quat
    rotationMode.value = id
    selectionInvalid.value = false
    // 连续滚轮/方向键时只做一次防抖沉降，避免丢事件或频繁启动物理。
    rotationTimer = setTimeout(() => {
      rotationTimer = null
      if (!disposed) startSettle(start)
    }, ROTATE_SETTLE_DELAY_MS)
  }

  function rayPlaneXZ(ray: SceneRay, planeY: number): [number, number] | null {
    if (Math.abs(ray.direction[1]) < 1e-8) return null
    const t = (planeY - ray.origin[1]) / ray.direction[1]
    if (t <= 0) return null
    return [ray.origin[0] + ray.direction[0] * t, ray.origin[2] + ray.direction[2] * t]
  }

  function assetsOnBeltIds(cellNow = cell.value): string[] {
    return state.workpieces.filter((asset) => isAssetOnBelt(asset, cellNow)).map((asset) => asset.id)
  }

  function isInsideBin(asset: AssetInstance, cellNow: CellDefinition): boolean {
    if (asset.category !== 'workpiece') return false
    const [outerW, outerH, outerD] = cellNow.bin.outer
    const wall = cellNow.bin.wall
    const dx = Math.abs(asset.position[0] - cellNow.bin.position[0])
    const dz = Math.abs(asset.position[2] - cellNow.bin.position[2])
    const bottom = asset.position[1] - worldHalfHeight(assetDefinition(asset.kind).dims, asset.quaternion)
    return (
      dx <= outerW / 2 - wall * 0.5 &&
      dz <= outerD / 2 - wall * 0.5 &&
      bottom <= cellNow.tableTopY + cellNow.bin.floor + 0.05 &&
      asset.position[1] <= cellNow.tableTopY + outerH + 0.2
    )
  }

  function assetsInBinIds(cellNow = cell.value): string[] {
    return state.workpieces.filter((asset) => isInsideBin(asset, cellNow)).map((asset) => asset.id)
  }

  function clampFixedOffsets(kind: 'conveyor' | 'bin', offsets: readonly [number, number]): [number, number] {
    const baseCell = getCellForWidth(WORKCELL, state.workbenchWidth)
    const left = getWorkbenchLeftEdge(baseCell)
    const right = getWorkbenchRightEdge(baseCell)
    const halfDepth = baseCell.workbench.topSize[2] / 2
    if (kind === 'conveyor') {
      const container = baseCell.conveyor.container
      const reachHalf = Math.max(baseCell.conveyor.width, container.width) / 2
      const minDx = left + 0.08 - baseCell.conveyor.startX
      const maxDx = right - 0.02 - (baseCell.conveyor.endX + container.offsetX + container.length / 2)
      const minDz = -halfDepth + 0.02 + reachHalf - baseCell.conveyor.centerZ
      const maxDz = halfDepth - 0.02 - reachHalf - baseCell.conveyor.centerZ
      return [
        clamp(offsets[0], Math.min(minDx, maxDx), Math.max(minDx, maxDx)),
        clamp(offsets[1], Math.min(minDz, maxDz), Math.max(minDz, maxDz)),
      ]
    }
    const [outerW, , outerD] = baseCell.bin.outer
    const minDx = left + 0.02 + outerW / 2 - baseCell.bin.position[0]
    const maxDx = right - 0.02 - outerW / 2 - baseCell.bin.position[0]
    const minDz = -halfDepth + 0.02 + outerD / 2 - baseCell.bin.position[2]
    const maxDz = halfDepth - 0.02 - outerD / 2 - baseCell.bin.position[2]
    return [
      clamp(offsets[0], Math.min(minDx, maxDx), Math.max(minDx, maxDx)),
      clamp(offsets[1], Math.min(minDz, maxDz), Math.max(minDz, maxDz)),
    ]
  }

  function validateFixedLayout(
    kind: 'conveyor' | 'bin',
    offsets: readonly [number, number],
    ridingIds: readonly string[],
  ): string[] {
    const candidateCell = getCellForWidth(WORKCELL, state.workbenchWidth, {
      conveyorOffset: kind === 'conveyor' ? offsets : state.conveyorOffset,
      binOffset: kind === 'bin' ? offsets : state.binOffset,
    })
    const colliders = buildStaticColliders(candidateCell)
    const moving = kind === 'conveyor' ? buildConveyorColliders(candidateCell) : buildBinColliders(candidateCell)
    const movingIds = new Set(moving.map((collider) => collider.id))
    const others = colliders.filter((collider) => !movingIds.has(collider.id) && collider.id !== 'table')
    const blockers: string[] = []
    for (const movingCollider of moving) {
      for (const other of others) {
        if (obbOverlaps(movingCollider, other, 0.0015)) blockers.push(other.id)
      }
    }
    const riding = new Set(ridingIds)
    for (const asset of allAssets(state)) {
      if (riding.has(asset.id)) continue
      const obb = assetOBB(asset)
      for (const movingCollider of moving) {
        if (obbOverlaps(movingCollider, obb, 0.0015)) {
          blockers.push(asset.id)
          break
        }
      }
    }
    const armHits = inspectArmCollisions({
      robot: robot.value,
      cell: candidateCell,
      joints: currentJoints.value,
      aperture: 1,
      assets: [],
      staticColliders: colliders,
      ignoreStaticIds: ['robot-base'],
    })
    for (const hit of armHits) blockers.push(`robot:${hit.source}×${hit.targetId}`)
    return [...new Set(blockers)]
  }

  function applyFixedOffsets(kind: 'conveyor' | 'bin', offsets: [number, number], ridingIds: readonly string[]): void {
    const current = kind === 'conveyor' ? state.conveyorOffset : state.binOffset
    const dx = offsets[0] - current[0]
    const dz = offsets[1] - current[1]
    if (Math.abs(dx) < 1e-9 && Math.abs(dz) < 1e-9) return
    if (kind === 'conveyor') state.conveyorOffset = [offsets[0], offsets[1]]
    else state.binOffset = [offsets[0], offsets[1]]
    const riding = new Set(ridingIds)
    for (const asset of allAssets(state)) {
      if (!riding.has(asset.id)) continue
      asset.position = [asset.position[0] + dx, asset.position[1], asset.position[2] + dz]
    }
  }

  function beginFixedDrag(kind: 'conveyor' | 'bin', ray: SceneRay): void {
    if ((kind === 'conveyor' && state.conveyorLocked) || (kind === 'bin' && state.binLocked)) return
    const start = beginSceneMutation()
    const planeY =
      kind === 'conveyor'
        ? cell.value.conveyor.beltTopY
        : cell.value.tableTopY + cell.value.bin.outer[1]
    const hit = rayPlaneXZ(ray, planeY)
    if (!hit) {
      scheduleReplan(start, 20)
      return
    }
    const origins: [number, number] =
      kind === 'conveyor' ? [state.conveyorOffset[0], state.conveyorOffset[1]] : [state.binOffset[0], state.binOffset[1]]
    selectedId.value = kind
    rotationMode.value = null
    selectionInvalid.value = false
    isDragging.value = true
    dragSession = {
      id: kind,
      kind,
      startJoints: start,
      valid: true,
      originOffsets: origins,
      lastValidOffsets: origins,
      startPointer: hit,
      planeY,
      ridingIds: kind === 'conveyor' ? assetsOnBeltIds() : assetsInBinIds(),
      moved: false,
    }
  }

  function applyFixedDrag(ray: SceneRay): void {
    const session = dragSession
    if (!session || (session.kind !== 'conveyor' && session.kind !== 'bin')) return
    if (!session.originOffsets || !session.startPointer || session.planeY === undefined) return
    const hit = rayPlaneXZ(ray, session.planeY)
    if (!hit) return
    const candidate = clampFixedOffsets(session.kind, [
      session.originOffsets[0] + hit[0] - session.startPointer[0],
      session.originOffsets[1] + hit[1] - session.startPointer[1],
    ])
    const blockers = validateFixedLayout(session.kind, candidate, session.ridingIds ?? [])
    if (blockers.length > 0) {
      session.valid = false
      selectionInvalid.value = true
      return
    }
    applyFixedOffsets(session.kind, candidate, session.ridingIds ?? [])
    session.valid = true
    session.lastValidOffsets = candidate
    session.moved = true
    selectionInvalid.value = false
  }

  function beginDrag(id: string, ray: SceneRay): void {
    if (isSettling.value) return
    cancelRotationTimer()
    if (id === 'conveyor' || id === 'bin') {
      beginFixedDrag(id, ray)
      return
    }
    const isTarget = id === 'target'
    const asset = isTarget ? null : findAsset(state, id)
    if (!asset && !isTarget) return
    const displayedActive =
      asset && asset.id === state.activeWorkpieceId
        ? effectiveAssets.value.find((item) => item.id === asset.id)
        : null
    const start = beginSceneMutation()
    if (asset && displayedActive && asset.id === state.activeWorkpieceId) {
      asset.position = [...displayedActive.position] as Vec3
      asset.quaternion = [...displayedActive.quaternion] as Quat
    }
    selectedId.value = id
    rotationMode.value = null
    selectionInvalid.value = false
    isDragging.value = true
    dragSession = isTarget
      ? {
          id,
          kind: 'target',
          startJoints: start,
          originTarget: { ...target },
          valid: false,
        }
      : {
          id,
          kind: 'asset',
          startJoints: start,
          originAsset: asset ? { position: [...asset.position] as Vec3, quaternion: [...asset.quaternion] as Quat } : undefined,
          valid: false,
        }
    if (dragSession) applyDragRay(ray)
  }

  function applyDragRay(ray: SceneRay): void {
    const session = dragSession
    if (!session) return
    if (session.kind === 'target') {
      const active = activeWorkpiece.value
      if (!active) {
        session.valid = false
        selectionInvalid.value = true
        return
      }
      const definition = assetDefinition(active.kind)
      const surfaces = getSupportSurfaces(cell.value, allAssets(state), active.id)
      const candidate = resolveTargetDragPosition(
        ray,
        definition,
        target.yawDeg,
        surfaces,
        cell.value.tableTopY,
        targetWorldPosition.value,
      )
      const restObb = makeOBB(candidate.restPosition, definition.dims, candidate.yawQuaternion)
      const blockers = inspectObjectPlacement({
        robot: robot.value,
        cell: cell.value,
        joints: session.startJoints,
        aperture: 1,
        candidate: restObb,
        assets: allAssets(state),
        ignoreAssetId: active.id,
        staticColliders: buildStaticColliders(cell.value),
      }).filter((targetId) => !targetId.startsWith('robot:'))
      const valid = candidate.supported && blockers.length === 0
      session.valid = valid
      if (valid) {
        session.lastValidTarget = { position: [...candidate.restPosition] as Vec3, yawDeg: target.yawDeg }
      }
      const baseFields = worldToTargetBase(candidate.hoverPosition, target.yawDeg, cell.value)
      target.x = baseFields.position[0]
      target.y = baseFields.position[1]
      target.z = baseFields.position[2]
      selectionInvalid.value = !valid
      return
    }

    const asset = findAsset(state, session.id)
    if (!asset) return
    const definition = assetDefinition(asset.kind)
    if (ray.freeLift) {
      const freeHeight = 1.45
      if (Math.abs(ray.direction[1]) < 1e-8) return
      const t = (freeHeight - ray.origin[1]) / ray.direction[1]
      if (t <= 0) return
      const position: Vec3 = [
        ray.origin[0] + ray.direction[0] * t,
        freeHeight,
        ray.origin[2] + ray.direction[2] * t,
      ]
      const hoverObb = makeOBB(position, definition.dims, asset.quaternion)
      const blockers = inspectObjectPlacement({
        robot: robot.value,
        cell: cell.value,
        joints: session.startJoints,
        aperture: 1,
        candidate: hoverObb,
        assets: allAssets(state),
        ignoreAssetId: asset.id,
        staticColliders: buildStaticColliders(cell.value),
      })
      const valid = blockers.length === 0
      session.valid = valid
      session.freeLift = true
      if (valid) {
        session.lastValidAsset = { position: [...position] as Vec3, quaternion: [...asset.quaternion] as Quat }
      }
      asset.position = position
      selectionInvalid.value = !valid
      return
    }
    session.freeLift = false
    const surfaces = getSupportSurfaces(cell.value, allAssets(state), asset.id)
    const candidate = resolveAssetDragPosition(ray, asset, surfaces, cell.value.tableTopY)
    const hoverObb = makeOBB(candidate.position, definition.dims, asset.quaternion)
    const blockers = inspectObjectPlacement({
      robot: robot.value,
      cell: cell.value,
      joints: session.startJoints,
      aperture: 1,
      candidate: hoverObb,
      assets: allAssets(state),
      ignoreAssetId: asset.id,
      staticColliders: buildStaticColliders(cell.value),
    })
    const valid = candidate.onSupport && blockers.length === 0
    session.valid = valid
    if (valid) {
      session.lastValidAsset = { position: [...candidate.position] as Vec3, quaternion: [...asset.quaternion] as Quat }
    }
    asset.position = [...candidate.position] as Vec3
    selectionInvalid.value = !valid
  }

  function endDrag(): void {
    const session = dragSession
    if (!session) return
    dragSession = null
    isDragging.value = false
    selectionInvalid.value = false
    if (session.kind === 'conveyor' || session.kind === 'bin') {
      // 传送带 / 料箱移动后端面与料箱底位置改变：目标落点若失去原支撑，自动吸附到当前最高支撑面。
      ensureTargetSupported()
      if (session.moved) startSettle(session.startJoints)
      else scheduleReplan(session.startJoints, 20)
      return
    }
    if (session.valid) {
      if (session.kind === 'target' && session.lastValidTarget) {
        const baseFields = worldToTargetBase(session.lastValidTarget.position, session.lastValidTarget.yawDeg, cell.value)
        target.x = baseFields.position[0]
        target.y = baseFields.position[1]
        target.z = baseFields.position[2]
        scheduleReplan(session.startJoints, 20)
        return
      }
      if (session.kind === 'asset') {
        // 若拖拽的是活动工件，开始拖拽时已提交显示位姿；这里只做沉降与重规划。
        startSettle(session.startJoints)
        return
      }
    }
    if (session.kind === 'target') {
      if (session.originTarget) Object.assign(target, session.originTarget)
    } else {
      const asset = findAsset(state, session.id)
      if (asset && session.originAsset) {
        asset.position = [...session.originAsset.position] as Vec3
        asset.quaternion = [...session.originAsset.quaternion] as Quat
      }
    }
    scheduleReplan(session.startJoints, 20)
  }

  function moveDrag(ray: SceneRay): void {
    const session = dragSession
    if (session && (session.kind === 'conveyor' || session.kind === 'bin')) applyFixedDrag(ray)
    else applyDragRay(ray)
  }

  function selectRobot(id: string): void {
    if (id === robotId.value) return
    let next: RobotDefinition
    try {
      next = getRobotDefinition(id)
    } catch {
      return
    }
    cancelRotationTimer()
    cancelPlanTimer()
    cancelTween()
    pause()
    stopPhysicsAnimation()
    const start = robotHomeJoints(next)
    robotId.value = id
    manualJoints.value = cloneJoints(start)
    source.value = 'sequence'
    time.value = 0
    sequence.value = emptySequence(start)
    planState.value = 'planning'
    planError.value = null
    planDirty.value = false
    activePlacementCommitted.value = false
    ikResult.value = null
    ikCollisionBlocked.value = null
    selectionInvalid.value = false
    rotationMode.value = null
    dragSession = null
    isDragging.value = false
    // 换臂后把目标夹回新臂可达/台面范围内；失支撑时回到默认目标。
    const fields = getTargetFields(cell.value, next)
    for (const field of fields) target[field.key] = clamp(target[field.key], field.min, field.max)
    ensureTargetSupported()
    scheduleReplan(start, 20)
  }

  function toggleLock(id: 'conveyor' | 'bin'): void {
    if (id !== 'conveyor' && id !== 'bin') return
    if (dragSession && dragSession.id === id) return
    if (id === 'conveyor') state.conveyorLocked = !state.conveyorLocked
    else state.binLocked = !state.binLocked
    selectionInvalid.value = false
  }

  function collectDeliveredWorkpiece(id: string): void {
    const index = state.workpieces.findIndex((asset) => asset.id === id)
    if (index < 0) return
    const wasActive = state.activeWorkpieceId === id
    const current = cloneJoints(currentJoints.value)
    state.workpieces.splice(index, 1)
    delete visibility[id]
    state.containerCount += 1
    if (wasActive) activePlacementCommitted.value = false
    if (selectedId.value === id) {
      selectedId.value = null
      selectionInvalid.value = false
      rotationMode.value = null
    }
    if (!wasActive) return
    // 活动工件已入容器：旧轨迹失效，但保留计数，直到下一次求解。
    pause()
    cancelTween()
    cancelPlanTimer()
    cancelRotationTimer()
    stopPlaybackLoop()
    const next = state.workpieces[0] ?? null
    state.activeWorkpieceId = next?.id ?? null
    if (next) snapTargetYToActive()
    manualJoints.value = cloneJoints(current)
    source.value = 'sequence'
    time.value = 0
    sequence.value = emptySequence(current)
    planError.value = {
      code: 'workpiece-collected',
      stage: 'conveyor',
      detail: t('plan.collectedDetail' as MessageKey, { count: state.containerCount }),
    }
    planState.value = 'error'
    planDirty.value = false
    ikResult.value = null
    ikCollisionBlocked.value = null
  }

  function stopBeltLoop(): void {
    if (beltRaf) cancelAnimationFrame(beltRaf)
    beltRaf = 0
  }

  function startBeltLoop(): void {
    if (disposed || beltRaf || typeof requestAnimationFrame !== 'function') return
    beltLast = performance.now()
    beltRaf = requestAnimationFrame(beltTick)
  }

  function beltTick(now: number): void {
    beltRaf = 0
    if (disposed) return
    // 与播放/现实时间一致；上限防止切后台回来后工件瞬移。
    const dt = Math.min(0.35, Math.max(0, (now - beltLast) / 1000))
    beltLast = now
    if (!isDragging.value && !isSettling.value && state.workpieces.length > 0) {
      const cellNow = cell.value
      const sequenceWorkpieceId = sequence.value.workpieceId
      const updates: Array<{ asset: AssetInstance; position: Vec3; commitTarget: boolean }> = []
      const collected: string[] = []
      for (const asset of [...state.workpieces]) {
        // 播放期间由轨迹控制活动工件；其他带面工件仍可被输送。
        if (isPlaying.value && asset.id === sequenceWorkpieceId) continue
        if (dragSession && dragSession.id === asset.id) continue
        // 播放完成但尚未开始搬运活动工件时，它显示在目标处（状态仍在取件处）；
        // 首次被皮带带动时才把目标位姿提交进状态，保证复位/回放仍能回到取件起点。
        const completedActive =
          isComplete.value &&
          asset.id === sequenceWorkpieceId &&
          asset.id === state.activeWorkpieceId &&
          !activePlacementCommitted.value
        const probe: AssetInstance = completedActive
          ? {
              ...asset,
              position: [...targetWorldPosition.value] as Vec3,
              quaternion: [...targetQuaternion.value] as Quat,
            }
          : asset
        if (!isAssetOnBelt(probe, cellNow)) continue
        const step = stepAssetOnBelt(probe, cellNow, dt)
        if (!step) continue
        if (step.collected) collected.push(asset.id)
        else updates.push({ asset, position: step.position, commitTarget: completedActive })
      }
      for (const update of updates) {
        if (update.commitTarget) {
          activePlacementCommitted.value = true
          update.asset.quaternion = [...targetQuaternion.value] as Quat
        }
        update.asset.position = [...update.position] as Vec3
        if (update.asset.id === state.activeWorkpieceId) planDirty.value = true
      }
      for (const id of collected) collectDeliveredWorkpiece(id)
    }
    if (!disposed && state.workpieces.length > 0) {
      beltLast = performance.now()
      beltRaf = requestAnimationFrame(beltTick)
    }
  }

  watch(
    () => state.workpieces.length,
    (length) => {
      if (length > 0) startBeltLoop()
    },
  )

  onScopeDispose(() => {
    disposed = true
    stopPlaybackLoop()
    stopBeltLoop()
    cancelTween()
    cancelPlanTimer()
    cancelRotationTimer()
    stopPhysicsAnimation()
    if (jointMotionTimer !== null) clearTimeout(jointMotionTimer)
    jointMotionTimer = null
  })

  if (state.workpieces.length > 0) startBeltLoop()

  return {
    robotId,
    robot,
    robots,
    targetFields,
    cell,
    state,
    sequence,
    theme,
    source,
    isPlaying,
    isSettling,
    isDragging,
    time,
    duration,
    speed,
    visibility,
    visibleCount,
    target,
    targetPresets,
    ikResult,
    ikFeedback,
    planState,
    planError,
    planRevision,
    safetyNotice,
    selectedId,
    selectionInvalid,
    selectionMovable,
    selectedAsset,
    selectionPosition,
    selectionOrientation,
    rotationMode,
    planValidated,
    labelsVisible,
    planDirty,
    currentJoints,
    currentTcp,
    currentAperture,
    apertureLabel,
    workpieceState,
    workpieceLabel,
    workpiecePose,
    effectiveAssets,
    currentStepIndex,
    currentStep,
    currentStepProgress,
    currentPhase,
    isComplete,
    runState,
    stepKindLabel,
    tcpEulerDeg,
    activeTime,
    progressPercent,
    targetPoseBase,
    targetWorldPosition,
    targetQuaternion,
    targetSupportHalfHeight,
    trajectoryWorldPoints,
    play,
    pause,
    togglePlay,
    resetSequence,
    seek,
    setSpeed,
    enterManual,
    onJointInput,
    resetManualHome,
    onTargetInput,
    solveTarget,
    applyTargetPreset,
    toggleVisibility,
    setTheme,
    selectObject,
    clearSelection,
    startRotation,
    beginDrag,
    moveDrag,
    endDrag,
    rotateSelected,
    setWorkbenchWidth,
    addAsset,
    removeAsset,
    selectRobot,
    toggleLock,
  }
}

export { ASSET_CATALOG }
