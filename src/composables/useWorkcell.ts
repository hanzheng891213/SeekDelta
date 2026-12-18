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
  getCellForWidth,
  getTargetWorldPose,
  worldToTargetBase,
  yawQuaternion,
  type AssetCategory,
  type AssetInstance,
  type AssetKind,
  type WorkcellState,
} from '../domain/assets'
import { WORKCELL } from '../domain/cell'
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
  AXIS_6R,
  HOME_JOINTS_DEG,
  clampToLimits,
  isWithinLimits,
  toolDownQuaternion,
} from '../domain/robot'
import { useI18n, type MessageKey } from '../i18n/messages'
import type { ThemeName } from '../rendering/palette'
import {
  buildStaticColliders,
  inspectArmCollisions,
  inspectObjectPlacement,
  makeOBB,
} from '../simulation/collision'
import { AssetPhysicsWorld, type PhysicsPose } from '../simulation/physics'
import {
  emptySequence,
  planManualJointPath,
  planWorkcellMotion,
  type PlanFailure,
} from '../simulation/planner'
import {
  forwardKinematics,
  generateDefaultSeeds,
  solveIK,
  type IKResult,
} from '../simulation/kinematics'
import {
  findSpawnPosition,
  resolveAssetDragPosition,
  resolveTargetDragPosition,
} from '../simulation/interaction'
import { quatFromTuple, quatToTuple } from '../simulation/math'
import {
  defaultTargetFields,
  getTargetPresets,
  TARGET_FIELDS,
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
const FIELD_DEFINITIONS = Object.fromEntries(TARGET_FIELDS.map((field) => [field.key, field])) as Record<
  TargetField,
  (typeof TARGET_FIELDS)[number]
>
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

interface DragSession {
  id: string
  kind: 'asset' | 'target'
  startJoints: number[]
  originAsset?: { position: Vec3; quaternion: Quat }
  originTarget?: TargetFields
  lastValidAsset?: { position: Vec3; quaternion: Quat }
  lastValidTarget?: { position: Vec3; yawDeg: number }
  valid: boolean
  freeLift?: boolean
}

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
  const robot = AXIS_6R
  const { t } = useI18n()

  const state = reactive<WorkcellState>(createInitialWorkcellState(WORKCELL))
  const cell = computed(() => getCellForWidth(WORKCELL, state.workbenchWidth))
  const activeWorkpiece = computed(() => activeAsset(state))

  const theme = ref<ThemeName>(readStoredTheme())
  const source = ref<InteractionSource>('sequence')
  const isPlaying = ref(false)
  const isSettling = ref(false)
  const isDragging = ref(false)
  const time = ref(0)
  const speed = ref<PlaybackSpeed>(1)
  const target = reactive<TargetFields>(defaultTargetFields(WORKCELL))
  const ikResult = ref<IKResult | null>(null)
  const ikCollisionBlocked = ref<string | null>(null)
  const selectedId = ref<string | null>(null)
  const selectionInvalid = ref(false)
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

  const initialJoints = HOME_JOINTS_DEG.map(degToRad)
  const initialTargetPose = getTargetWorldPose([target.x, target.y, target.z], target.yawDeg, cell.value)
  const initialPlan = planWorkcellMotion({
    robot,
    cell: cell.value,
    workpieces: snapshotAssets(state.workpieces),
    obstacles: snapshotAssets(state.obstacles),
    activeWorkpieceId: state.activeWorkpieceId ?? '',
    target: initialTargetPose,
    startJoints: initialJoints,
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
    return sampleSequence(sequence.value, time.value, robot)
  })

  const currentJoints = computed<number[]>(() => {
    if (source.value === 'manual' || !sequenceFrame.value) return [...manualJoints.value]
    return [...sequenceFrame.value.joints]
  })

  const currentTcp = computed<Pose>(() => forwardKinematics(robot, currentJoints.value).tcp)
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
  const targetPoseBase = computed<Pose>(() => ({
    position: [target.x, target.y, target.z],
    quaternion: toolDownQuaternion(degToRad(target.yawDeg)),
  }))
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
          detail: t('feedback.reachDetail', { reach: robot.reachRadius.toFixed(3) }),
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
  }

  function cancelPlanTimer(): void {
    if (planTimer !== null) clearTimeout(planTimer)
    planTimer = null
    planToken += 1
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
      const dt = Math.min(0.06, Math.max(0, (now - last) / 1000))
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

  function buildPlanRequest(startJoints: readonly number[]): Parameters<typeof planWorkcellMotion>[0] {
    const pose = getTargetWorldPose([target.x, target.y, target.z], target.yawDeg, cell.value)
    return {
      robot,
      cell: getCellForWidth(WORKCELL, state.workbenchWidth),
      workpieces: snapshotAssets(state.workpieces),
      obstacles: snapshotAssets(state.obstacles),
      activeWorkpieceId: state.activeWorkpieceId ?? '',
      target: { position: [...pose.position] as Vec3, quaternion: [...pose.quaternion] as Quat },
      startJoints: cloneJoints(startJoints),
    }
  }

  function scheduleReplan(startJoints: readonly number[] = manualJoints.value, delay = 24): void {
    cancelPlanTimer()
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
    stopPhysicsAnimation()
    manualJoints.value = cloneJoints(start)
    source.value = 'sequence'
    time.value = 0
    sequence.value = emptySequence(start)
    planError.value = null
    planState.value = 'planning'
    ikResult.value = null
    ikCollisionBlocked.value = null
    return start
  }

  function applyPhysicsPoses(poses: Record<string, PhysicsPose>): void {
    for (const asset of allAssets(state)) {
      const pose = poses[asset.id]
      if (!pose) continue
      asset.position = [...pose.position] as Vec3
      asset.quaternion = [...pose.quaternion] as Quat
    }
  }

  function startSettle(startJoints: readonly number[]): void {
    cancelPlanTimer()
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
    const world = new AssetPhysicsWorld(getCellForWidth(WORKCELL, state.workbenchWidth), snapshotAssets(allAssets(state)))
    physicsWorld = world
    isSettling.value = true
    const token = ++physicsToken
    let last = performance.now()
    let first = true
    const tick = (now: number): void => {
      if (token !== physicsToken || physicsWorld !== world) return
      const dt = first ? 1 / 60 : Math.min(0.05, Math.max(0, (now - last) / 1000))
      last = now
      first = false
      world.advance(dt)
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
    const needsReplan =
      source.value === 'manual' ||
      sequence.value.samples.length === 0 ||
      planState.value === 'error' ||
      planState.value === 'planning'
    if (needsReplan) {
      const start = cloneJoints(source.value === 'manual' ? manualJoints.value : currentJoints.value)
      const result = planWorkcellMotion(buildPlanRequest(start))
      planRevision.value += 1
      if (!result.ok) {
        sequence.value = emptySequence(start)
        planError.value = result.error
        planState.value = 'error'
        source.value = 'sequence'
        manualJoints.value = cloneJoints(start)
        time.value = 0
        return
      }
      sequence.value = result.sequence
      planError.value = null
      planState.value = 'ready'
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
    if (sequence.value.samples.length === 0 || planState.value === 'error' || planState.value === 'planning') {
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
    pause()
    cancelTween()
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
    if (!isWithinLimits(robot, joints)) return ['joint-limits']
    const activeId = state.activeWorkpieceId
    const hits = inspectArmCollisions({
      robot,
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
        manualJoints.value = [...targetValues]
      }
    }
    tweenRaf = requestAnimationFrame(step)
  }

  function tweenManualAlong(points: readonly number[][]): void {
    if (points.length < 2) return
    cancelTween()
    const path = points.map(cloneJoints)
    const lengths: number[] = [0]
    for (let index = 1; index < path.length; index += 1) {
      lengths.push(lengths[index - 1] + Math.hypot(...path[index].map((value, j) => value - path[index - 1][j])))
    }
    const total = lengths[lengths.length - 1]
    if (total < 1e-9) {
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
        manualJoints.value = cloneJoints(path[path.length - 1])
      }
    }
    tweenRaf = requestAnimationFrame(step)
  }

  function onJointInput(index: number, degrees: number): void {
    if (isPlaying.value || isSettling.value || !Number.isFinite(degrees)) return
    const joint = robot.joints[index]
    if (!joint) return
    const before = cloneJoints(source.value === 'manual' ? manualJoints.value : currentJoints.value)
    const clamped = clamp(degrees, radToDeg(joint.min), radToDeg(joint.max))
    const candidate = [...before]
    candidate[index] = degToRad(clamped)
    const wasLimited = Math.abs(clamped - degrees) > 1e-6
    if (!isWithinLimits(robot, candidate) || !armSweptFree(before, candidate)) {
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
    ikResult.value = null
    ikCollisionBlocked.value = null
    if (wasLimited) setSafetyLimit(joint.id, Math.round(radToDeg(joint.min) * 10) / 10, Math.round(radToDeg(joint.max) * 10) / 10)
    else setSafetyNormal()
  }

  function resetManualHome(): void {
    if (isPlaying.value || isSettling.value) return
    const before = cloneJoints(source.value === 'manual' ? manualJoints.value : currentJoints.value)
    const home = clampToLimits(robot, HOME_JOINTS_DEG.map(degToRad))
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
      robot,
      cell: cell.value,
      assets: snapshotAssets(allAssets(state)),
      activeWorkpieceId: state.activeWorkpieceId,
      start: before,
      goal: home,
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
    const definition = FIELD_DEFINITIONS[field]
    target[field] = clamp(value, definition.min, definition.max)
    scheduleReplan(start, 45)
  }

  function solveTarget(): void {
    if (isSettling.value) return
    if (isPlaying.value) pause()
    cancelTween()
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
    const seeds = uniqueSeedList([start, ...generateDefaultSeeds(robot, pose)])
    let offset = 0
    let lastResult: IKResult | null = null
    let blockedTargets: string[] = []
    while (offset < seeds.length) {
      const result = solveIK(robot, pose, {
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
              robot,
              cell: cell.value,
              assets: snapshotAssets(allAssets(state)),
              activeWorkpieceId: state.activeWorkpieceId,
              start,
              goal: result.joints,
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

  function snapTargetYToActive(): void {
    const active = activeWorkpiece.value
    if (!active) return
    const definition = assetDefinition(active.kind)
    const base = cell.value.robotBase
    const x = base[0] + target.x
    const z = base[2] + target.z
    const surfaces = getSupportSurfaces(cell.value, allAssets(state), active.id)
    const rest = findStableRestCenter(x, z, definition.dims, yawQuaternion(degToRad(target.yawDeg)), surfaces)
    if (!rest) return
    target.x = rest[0] - base[0]
    target.y = rest[1] - base[1]
    target.z = rest[2] - base[2]
  }

  function selectObject(id: string | null): void {
    if (id !== null && !(id in visibility) && !findAsset(state, id)) return
    if (id !== selectedId.value) selectionInvalid.value = false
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
    const spawn = findSpawnPosition(
      definition,
      cell.value,
      allAssets(state),
      buildStaticColliders(cell.value),
      robot,
      start,
      definition.category,
    )
    if (!spawn) {
      scheduleReplan(start, 20)
      return false
    }
    const instance = createAssetInstance(kind, nextAssetIndex(definition.category), spawn)
    if (definition.category === 'workpiece') state.workpieces.push(instance)
    else state.obstacles.push(instance)
    visibility[instance.id] = true
    selectedId.value = instance.id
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
    const start = beginSceneMutation()
    const list = asset.category === 'workpiece' ? state.workpieces : state.obstacles
    const index = list.findIndex((item) => item.id === id)
    if (index >= 0) list.splice(index, 1)
    delete visibility[id]
    if (selectedId.value === id) {
      selectedId.value = null
      selectionInvalid.value = false
    }
    if (state.activeWorkpieceId === id) {
      const next = state.workpieces[0] ?? null
      state.activeWorkpieceId = next?.id ?? null
      if (next) snapTargetYToActive()
    }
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
    selectionInvalid.value = false
    startSettle(start)
  }

  function rotateSelected(deltaDeg: number): void {
    if (!selectedId.value || isDragging.value || isSettling.value) return
    if (selectedId.value === 'target') {
      const start = beginSceneMutation()
      target.yawDeg = wrapDegrees(target.yawDeg + deltaDeg)
      selectionInvalid.value = false
      scheduleReplan(start, 20)
      return
    }
    const asset = findAsset(state, selectedId.value)
    if (!asset) return
    const displayed =
      asset.id === state.activeWorkpieceId
        ? effectiveAssets.value.find((item) => item.id === asset.id)
        : null
    const start = beginSceneMutation()
    if (displayed && asset.id === state.activeWorkpieceId) {
      asset.position = [...displayed.position] as Vec3
      asset.quaternion = [...displayed.quaternion] as Quat
    }
    const deltaQ = quatFromTuple(yawQuaternion(degToRad(deltaDeg)))
    const q = deltaQ.multiply(quatFromTuple(asset.quaternion))
    asset.quaternion = quatToTuple(q)
    selectionInvalid.value = false
    startSettle(start)
  }

  function beginDrag(id: string, _ray: SceneRay): void {
    if (isSettling.value) return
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
    if (dragSession) applyDragRay(_ray)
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
        robot,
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
        robot,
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
      robot,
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
    applyDragRay(ray)
  }

  onScopeDispose(() => {
    stopPlaybackLoop()
    cancelTween()
    cancelPlanTimer()
    stopPhysicsAnimation()
  })

  return {
    robot,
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
    beginDrag,
    moveDrag,
    endDrag,
    rotateSelected,
    setWorkbenchWidth,
    addAsset,
    removeAsset,
  }
}

export function getTargetFieldDefinition(field: TargetField) {
  return FIELD_DEFINITIONS[field]
}

export { ASSET_CATALOG }
