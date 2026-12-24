import { Euler, Quaternion } from 'three'
import { computed, onScopeDispose, reactive, ref, shallowRef, watch } from 'vue'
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
import {
  WORKCELL,
  getConveyorFrame,
  getConveyorPivotRange,
  normalizeConveyorYawDeg,
  type CellDefinition,
} from '../domain/cell'
import {
  DEFAULT_SAMPLE_INTERVAL,
  appendOperationEntry,
  appendSolveRun,
  createExperimentSnapshot,
  createOperationEntry,
  createSimulationEvent,
  createSolveRun,
  derivePlaybackStepEvents,
  formatRunId,
  type ExperimentSnapshot,
  type OperationDetails,
  type OperationEntry,
  type SimulationEventDraft,
  type SolveFailure,
  type SolveRun,
  type SolveTrigger,
} from '../domain/experimentLog'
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
  type RobotDefinition,
} from '../domain/robot'
import { useI18n, type MessageKey } from '../i18n/messages'
import type { ThemeName } from '../rendering/palette'
import {
  armSweepStepCount,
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
  resolveTaskOrientations,
  type PlanFailure,
  type PlanRequest,
  type PlanResult,
} from '../simulation/planner'
import {
  createManualCollisionQuery,
  manualSweepBlocker,
  runMotionJob,
  type MotionJob,
  type MotionReply,
} from '../simulation/motionJobs'
import {
  forwardKinematics,
  solveIK,
} from '../simulation/kinematics'
import {
  findSpawnPose,
  isAssetOffWorkbench,
  isPointOutsideWorkbench,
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
import { samplePartialSamples, sampleSequence } from '../simulation/sequence'
import { simulate } from '../simulation/simulate'
import {
  classifyEvaluation,
  type CandidateEvaluation,
  type FailureDiagnostics,
} from '../simulation/resultContract'
import {
  sampleWorkspace,
  WORKSPACE_DISTRIBUTION,
  WORKSPACE_SAMPLE_COUNT,
  WORKSPACE_SEED,
  type WorkspaceSampleResult,
} from '../simulation/workspaceStudy'
import type { MotionPlan } from '../domain/motionPlan'
import {
  findStableRestCenter,
  getSupportSurfaces,
} from '../simulation/support'
import type { SceneRay } from '../rendering/WorkcellScene'

export type PlaybackSpeed = 0.5 | 1 | 2
export type InteractionSource = 'sequence' | 'manual'
export type RunStateKey = 'ready' | 'running' | 'paused' | 'complete' | 'manual'
export type FeedbackTone = 'idle' | 'success' | 'warning' | 'danger'
export type PlanStateKey = 'ready' | 'planning' | 'settling' | 'stale' | 'error'

export interface SolveFeedback {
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

/** 位姿求解的目标：TCP 位置 (m) 与 XYZ 欧拉角 (deg)，基座系。 */
export interface PoseSolveTargetFields {
  x: number
  y: number
  z: number
  rx: number
  ry: number
  rz: number
}

/** “位姿求解”单次结果；与“任务求解”的四层评估完全独立，不产生任务轨迹或许可。 */
export interface PoseSolveOutcome {
  status: 'solved' | 'unreachable' | 'not-converged' | 'invalid-input' | 'collision-blocked'
  reason: string
  joints: number[] | null
  positionErrorMm: number | null
  orientationErrorDeg: number | null
  iterations: number
  seedsTried: number
  collision: string | null
}

const FIXED_OBJECT_IDS = ['robot', 'gripper', 'workbench', 'bin', 'conveyor', 'target', 'workArea'] as const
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
  /** 资产被拖出台面后进入“松开删除”态；移回台面会清除。 */
  deleteArmed?: boolean
  valid: boolean
  freeLift?: boolean
}

/** 最近一次点击“求解轨迹”时的完整位置快照；刷新只回到这里，而不是硬编码初始场景。 */
interface SolveSnapshot {
  state: WorkcellState
  target: TargetFields
  joints: number[]
  robotId: string
  visibility: Record<string, boolean>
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

function snapshotWorkcellState(source: WorkcellState): WorkcellState {
  return {
    workbenchWidth: source.workbenchWidth,
    conveyorOffset: [...source.conveyorOffset] as [number, number],
    conveyorYawDeg: source.conveyorYawDeg,
    binOffset: [...source.binOffset] as [number, number],
    conveyorLocked: source.conveyorLocked,
    binLocked: source.binLocked,
    containerCount: source.containerCount,
    workpieces: snapshotAssets(source.workpieces),
    obstacles: snapshotAssets(source.obstacles),
    activeWorkpieceId: source.activeWorkpieceId,
  }
}

function activeAsset(state: WorkcellState): AssetInstance | null {
  return state.workpieces.find((item) => item.id === state.activeWorkpieceId) ?? null
}

function wrapDegrees(value: number): number {
  return ((((value + 180) % 360) + 360) % 360) - 180
}

function createMotionJobRunner() {
  let worker: Worker | null = null
  let busy = false
  function dispose(): void {
    worker?.terminate()
    worker = null
    busy = false
  }
  function cancel(): void {
    if (busy) dispose()
  }
  function run(job: MotionJob, complete: (reply: MotionReply | null) => void): void {
    cancel()
    if (typeof Worker === 'undefined') {
      complete(runMotionJob(job))
      return
    }
    try {
      const activeWorker = worker ??= new Worker(
        new URL('../simulation/motion.worker.ts', import.meta.url),
        { type: 'module' },
      )
      busy = true
      const finish = (reply: MotionReply | null) => {
        if (activeWorker !== worker || !busy) return
        busy = false
        activeWorker.onmessage = null
        activeWorker.onmessageerror = null
        activeWorker.onerror = null
        if (!reply) dispose()
        complete(reply)
      }
      activeWorker.onmessage = (event: MessageEvent<MotionReply>) => finish(event.data)
      activeWorker.onmessageerror = () => finish(null)
      activeWorker.onerror = (event) => {
        event.preventDefault()
        finish(null)
      }
      activeWorker.postMessage(job)
    } catch {
      dispose()
      complete(null)
    }
  }
  return { run, cancel, dispose }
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
  const manualChecking = ref(false)
  const time = ref(0)
  const speed = ref<PlaybackSpeed>(1)
  const target = reactive<TargetFields>(defaultTargetFields(WORKCELL))
  const targetFields = computed(() => getTargetFields(cell.value, robot.value))
  const selectedId = ref<string | null>(null)
  const selectionInvalid = ref(false)
  const dragDeleteArmed = ref(false)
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

  /** 本次会话内存日志（新记录在前）；不写数据库 / localStorage。 */
  const operationLogs = shallowRef<OperationEntry[]>([])
  const solveRuns = shallowRef<SolveRun[]>([])

  const initialJoints = robotHomeJoints()
  const sequence = shallowRef<CompiledSequence>(emptySequence(initialJoints))
  // V1.0：初始加载不再自动求解；必须先由用户显式点击“任务求解”（或打开自动求解开关并记录来源）。
  const planState = ref<PlanStateKey>('stale')
  const planError = ref<PlanFailure | null>(null)
  const planRevision = ref(0)
  const manualJoints = ref<number[]>([...initialJoints])
  /** V1.0 最近一次任务求解的四层评估：候选 / 验证 / 正常执行许可 / 诊断回放资格。 */
  const evaluation = shallowRef<CandidateEvaluation | null>(null)
  const taskPlan = shallowRef<MotionPlan | null>(null)
  /** 上次任务求解的结构化方案：场景改动后仍可显式“按当前场景复核”，不会自动重规划。 */
  const retainedPlan = shallowRef<MotionPlan | null>(null)
  const selectedEventId = ref<string | null>(null)
  const diagnosticReplayActive = ref(false)
  /** 自动任务求解开关：默认关闭；开启后每次自动触发都作为 trigger='auto' 的记录。 */
  const autoSolveEnabled = ref(false)
  /** “位姿求解”独立输入与结果（不是任务求解）。 */
  const poseTarget = reactive<PoseSolveTargetFields>({ x: 0, y: 0, z: 0, rx: 0, ry: 0, rz: 0 })
  const poseSolveResult = shallowRef<PoseSolveOutcome | null>(null)
  /** 固定种子工作空间点云（joint-space-uniform 运动学采样）。 */
  const workspaceVisible = ref(false)
  const workspaceResult = shallowRef<WorkspaceSampleResult | null>(null)
  let lastSolveSnapshot: SolveSnapshot = {
    state: snapshotWorkcellState(state),
    target: { ...target },
    joints: cloneJoints(initialJoints),
    robotId: robotId.value,
    visibility: { ...visibility },
  }

  let runSequence = 0
  let activePlaybackRunId: string | null = null
  let dragSession: DragSession | null = null

  let playbackRaf = 0
  let tweenRaf = 0
  const planJobs = createMotionJobRunner()
  const manualJobs = createMotionJobRunner()
  let jogRaf = 0
  let jogTarget: { index: number; radians: number } | null = null
  let checkedJogPose: { query: ReturnType<typeof createManualCollisionQuery>; pose: readonly number[] } | null = null
  let dragBoundary: {
    query: ReturnType<typeof createManualCollisionQuery>
    pose: readonly number[]
    index: number
    direction: number
    hitAngle: number
  } | null = null
  let physicsRaf = 0
  let physicsToken = 0
  let physicsWorld: AssetPhysicsWorld | null = null
  let rotationTimer: ReturnType<typeof setTimeout> | null = null
  let jointMotionTimer: ReturnType<typeof setTimeout> | null = null
  let beltRaf = 0
  let beltLast = 0
  let disposed = false
  let autoSolveTimer: ReturnType<typeof setTimeout> | null = null

  function robotHomeJoints(def: RobotDefinition = robot.value): number[] {
    return clampToLimits(def, def.homeJointsDeg.map(degToRad))
  }

  function recordOperation(
    kind: OperationEntry['kind'],
    objectId?: string,
    details: OperationDetails = {},
  ): void {
    const entry = createOperationEntry({ kind, objectId, details })
    operationLogs.value = appendOperationEntry(operationLogs.value, entry)
  }

  /** 快照在 buildPlanRequest 之后采集；此时物理沉降完成，状态即当前实际场景。 */
  function snapshotFromRequest(request: PlanRequest): ExperimentSnapshot {
    return createExperimentSnapshot({
      robot: { id: request.robot.id, name: request.robot.name, modelVersion: request.robot.model },
      initialJoints: request.startJoints,
      workpieces: request.workpieces,
      obstacles: request.obstacles,
      target: {
        position: request.target.position,
        quaternion: request.target.quaternion,
        baseFields: { x: target.x, y: target.y, z: target.z, yawDeg: target.yawDeg },
      },
      task: { activeWorkpieceId: request.activeWorkpieceId ? request.activeWorkpieceId : null },
      layout: {
        workbenchWidth: request.cell.workbench.topSize[2],
        conveyorOffset: [state.conveyorOffset[0], state.conveyorOffset[1]],
        conveyorYawDeg: state.conveyorYawDeg,
        binOffset: [state.binOffset[0], state.binOffset[1]],
      },
      visibility: { ...visibility },
      sampleInterval: request.sampleInterval ?? DEFAULT_SAMPLE_INTERVAL,
    })
  }

  function evaluationPerformance(candidate: CandidateEvaluation, computeMs: number): SolveRun['performance'] {
    const measured = Number.isFinite(computeMs) && computeMs > 0 ? Math.round(computeMs * 1000) / 1000 : 0
    const seq = candidate.candidate.sequence
    return {
      computeMs: measured,
      stepCount: seq?.steps.length ?? 0,
      sampleCount: seq?.samples.length ?? candidate.candidate.partial?.samples.length ?? 0,
      validationSamples: candidate.validation.samples,
      validationSubsteps: candidate.validation.substeps,
      searchIterations: null,
    }
  }

  /** 记录层使用的失败摘要：由四层评估推导，不把“验证失败”与“未生成”写成同一种失败。 */
  /** 把 V1.0 结构化 failure 映射回旧日志使用的失败代码（展示兼容，不改变评估判定）。 */
  function legacyCodeForFailure(failure: FailureDiagnostics): PlanFailure['code'] {
    const reason = failure.reason
    const reasonCodes: Record<string, PlanFailure['code']> = {
      'no-active-workpiece': 'no-workpiece',
      'workpiece-not-upright': 'workpiece-not-upright',
      'non-finite-target': 'invalid-target',
      'target-not-upright': 'invalid-target',
      'grip-width-out-of-range': 'invalid-target',
      'target-not-supported': 'target-unsupported',
      'target-placement-collides': 'target-collision',
      'start-pose-collides': 'start-collision',
      'start-joints-out-of-limits': 'joint-limit',
      'compiled-sample-out-of-limits': 'joint-limit',
      'complete-candidate-failed-validation': 'validation-failed',
    }
    if (reason in reasonCodes) return reasonCodes[reason]
    if (reason.startsWith('invalid-search-budget') || reason.startsWith('invalid-ik-max-iterations')) return 'invalid-start'
    switch (failure.category) {
      case 'input-invalid':
        return 'invalid-start'
      case 'geometric-unreachable':
      case 'ik-collision-blocked':
        return 'pick-unreachable'
      case 'ik-not-converged':
        return 'moveL-failed'
      case 'search-budget-exhausted':
        return 'path-blocked'
      case 'candidate-validation-failed':
        return 'validation-failed'
      default:
        return 'path-blocked'
    }
  }

  function legacyObjectIdForFailure(failure: FailureDiagnostics): string | undefined {
    return failure.relatedObjects.find((item) => item.role === 'active-workpiece')?.id
  }

  function solveFailureFromEvaluation(candidate: CandidateEvaluation): SolveFailure | null {
    if (candidate.permit.normalExecution) return null
    const generationFailure = candidate.candidate.failure
    if (generationFailure) {
      const failures: SolveFailure = {
        code: legacyCodeForFailure(generationFailure),
        stage: generationFailure.stage,
        detail: generationFailure.wording,
      }
      const objectId = legacyObjectIdForFailure(generationFailure)
      if (objectId) failures.objectId = objectId
      return failures
    }
    const classification = classifyEvaluation(candidate)
    const failure: SolveFailure = {
      code: classification.reason ?? classification.category ?? 'unknown',
      detail: candidate.validation.note ?? candidate.validation.detail,
    }
    if (classification.phase) failure.stage = classification.phase
    if (candidate.candidate.generation === 'complete' && candidate.validation.events.length > 0) {
      failure.detail = `${candidate.validation.detail}（${candidate.validation.violations.length} violations / ${candidate.validation.events.length} events）`
    }
    return failure
  }

  function recordSolveRun(input: {
    trigger: SolveTrigger
    evaluation: CandidateEvaluation
    motionPlan: MotionPlan | null
    snapshot: ExperimentSnapshot
    computeMs: number
  }): SolveRun {
    runSequence += 1
    const e = input.evaluation
    const run = createSolveRun({
      runId: formatRunId(runSequence),
      trigger: input.trigger,
      status: e.permit.normalExecution ? 'success' : 'failure',
      failure: solveFailureFromEvaluation(e),
      snapshot: input.snapshot,
      performance: evaluationPerformance(e, input.computeMs),
      sequence: e.candidate.generation === 'complete' ? e.candidate.sequence : null,
      evaluation: e,
      motionPlan: input.motionPlan,
    })
    solveRuns.value = appendSolveRun(solveRuns.value, run)
    activePlaybackRunId = e.permit.normalExecution ? run.id : null
    return run
  }

  function appendSimulationEvent(runId: string, draft: SimulationEventDraft): void {
    const event = createSimulationEvent(draft)
    solveRuns.value = solveRuns.value.map((run) =>
      run.id === runId ? { ...run, simulationEvents: [...run.simulationEvents, event] } : run,
    )
  }

  /** 只由实际播放的 tick 调用；seek / 回滚不会走到这里。 */
  function emitPlaybackStepEvents(fromTime: number, toTime: number): void {
    const runId = activePlaybackRunId
    if (!runId || diagnosticReplayActive.value) return
    for (const draft of derivePlaybackStepEvents(sequence.value, fromTime, toTime)) {
      appendSimulationEvent(runId, draft)
    }
  }

  function captureSolveSnapshot(startJoints: readonly number[]): void {
    lastSolveSnapshot = {
      state: snapshotWorkcellState(state),
      target: { ...target },
      joints: cloneJoints(startJoints),
      robotId: robotId.value,
      visibility: { ...visibility },
    }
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

  watch(autoSolveEnabled, (enabled) => {
    if (!enabled) {
      if (autoSolveTimer !== null) {
        clearTimeout(autoSolveTimer)
        autoSolveTimer = null
      }
      return
    }
    scheduleAutoSolve()
  })

  const sequenceFrame = computed(() => {
    if (source.value !== 'sequence') return null
    const current = evaluation.value
    if (current?.candidate.generation === 'partial' && diagnosticReplayActive.value) {
      // 只有部分样本时，诊断回放严格限制在已保留样本的最后时刻，不补造剩余区间。
      return samplePartialSamples(current.candidate.partial?.samples ?? [], time.value, robot.value)
    }
    if (sequence.value.samples.length === 0) return null
    return sampleSequence(sequence.value, time.value, robot.value)
  })

  /** 诊断回放资格（来自评估契约，不信任外部 ok）。 */
  const diagnosticReplayAvailable = computed(() => {
    const current = evaluation.value
    return Boolean(current) && !current!.permit.normalExecution && current!.replay.eligibility !== 'none'
  })

  /** 可回放时长：完整候选为整条轨迹；部分候选只到最后一个已保留样本的时刻。 */
  const playbackDuration = computed(() => {
    const current = evaluation.value
    if (current?.candidate.generation === 'partial' && diagnosticReplayActive.value) {
      const samples = current.candidate.partial?.samples ?? []
      return samples.length > 0 ? samples[samples.length - 1].time : 0
    }
    return sequence.value.duration
  })

  /** 正常回放 = 完整生成 + 验证通过 + 许可；诊断回放只读同一批样本，不等于执行许可。 */
  const playbackAllowed = computed(() => {
    if (source.value === 'manual' || isSettling.value) return false
    if (evaluation.value?.permit.normalExecution === true && planState.value === 'ready' && !planDirty.value) {
      return true
    }
    return diagnosticReplayActive.value && diagnosticReplayAvailable.value
  })

  const currentJoints = computed<number[]>(() => {
    if (source.value === 'manual' || !sequenceFrame.value) return [...manualJoints.value]
    return [...sequenceFrame.value.joints]
  })
  const manualCollisionScene = computed(() => ({
    robot: robot.value,
    cell: cell.value,
    assets: snapshotAssets(allAssets(state)),
    activeWorkpieceId: state.activeWorkpieceId,
  }))
  const manualCollisionQuery = computed(() => createManualCollisionQuery(manualCollisionScene.value))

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
      playbackDuration.value > 0 &&
      time.value >= playbackDuration.value - 1e-6,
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
  const duration = computed(() => playbackDuration.value)
  const progressPercent = computed(() =>
    sequenceFrame.value && duration.value > 0 ? clamp(time.value / duration.value, 0, 1) : 0,
  )

  const targetWorldPose = computed(() => getTargetWorldPose([target.x, target.y, target.z], target.yawDeg, cell.value))
  const targetWorldPosition = computed<Vec3>(() => targetWorldPose.value.position)
  const targetQuaternion = computed<Quat>(() => targetWorldPose.value.quaternion)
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
    const current = evaluation.value
    const samples =
      current?.candidate.generation === 'partial'
        ? (current.candidate.partial?.samples ?? [])
        : sequence.value.samples
    return samples.map((sample) => [
      base[0] + sample.tcp.position[0],
      base[1] + sample.tcp.position[1],
      base[2] + sample.tcp.position[2],
    ])
  })

  const validationEvents = computed(() => evaluation.value?.validation.events ?? [])
  const selectedEvent = computed(
    () => validationEvents.value.find((event) => event.id === selectedEventId.value) ?? null,
  )
  /** 事件定位时传给三维场景的相关对象 ID（源对象 × 目标对象；未命中映射时由场景回落）。 */
  const eventHighlightIds = computed<string[]>(() => {
    const event = selectedEvent.value
    if (!event) return []
    return [event.source, event.targetId].filter((id): id is string => typeof id === 'string' && id.length > 0)
  })

  /** 固定种子点云的场景世界坐标（基座系 TCP 位置 + 机械臂基座偏移）。 */
  const workspaceWorldPoints = computed<Vec3[]>(() => {
    const result = workspaceResult.value
    if (!workspaceVisible.value || !result || result.robotId !== robot.value.id) return []
    const base = cell.value.robotBase
    return result.points.map((point) => [
      base[0] + point.tcp[0],
      base[1] + point.tcp[1],
      base[2] + point.tcp[2],
    ])
  })
  const workspaceInfo = computed(() => ({
    visible: workspaceVisible.value,
    sampleCount: workspaceResult.value?.sampleCount ?? WORKSPACE_SAMPLE_COUNT,
    seed: WORKSPACE_SEED,
    seedHex: `0x${WORKSPACE_SEED.toString(16)}`,
    distribution: WORKSPACE_DISTRIBUTION,
  }))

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

  const planValidated = computed(() => evaluation.value?.permit.normalExecution === true)
  const labelsVisible = computed(
    () => !isPlaying.value && !isSettling.value && !tweenActive.value && !jointMotionActive.value,
  )

  /** 右侧求解入口与舞台入口共用同一份任务求解反馈（由四层评估得出，不复用旧 ok）。 */
  const solveFeedback = computed<SolveFeedback>(() => {
    if (planState.value === 'planning') {
      return { tone: 'idle', title: t('feedback.planningTitle'), detail: t('feedback.planningDetail') }
    }
    if (planState.value === 'settling') {
      return { tone: 'idle', title: t('feedback.settlingTitle'), detail: t('feedback.settlingDetail') }
    }
    if (planState.value === 'stale') {
      return { tone: 'idle', title: t('feedback.staleTitle'), detail: t('feedback.staleDetail') }
    }
    const current = evaluation.value
    if (!current) {
      if (planState.value === 'error' && planError.value) {
        return {
          tone: 'danger',
          title: t('feedback.planFailedTitle'),
          detail: t('feedback.planFailedDetail', {
            reason: t(`plan.codes.${planError.value.code}` as MessageKey),
            detail: planError.value.detail,
          }),
        }
      }
      return { tone: 'idle', title: t('feedback.idleTitle'), detail: t('feedback.idleDetail') }
    }
    if (current.permit.normalExecution) {
      return {
        tone: 'success',
        title: t('feedback.successTitle'),
        detail: t('feedback.successDetail', {
          steps: sequence.value.steps.length,
          duration: sequence.value.duration.toFixed(2),
          samples: sequence.value.samples.length,
        }),
      }
    }
    if (current.candidate.generation === 'none') {
      const failure = current.candidate.failure
      return {
        tone: 'danger',
        title: t('feedback.noCandidateTitle'),
        detail: t('feedback.noCandidateDetail', {
          category: failure?.category ?? 'unknown',
          stage: failure?.stage ?? '—',
          wording: failure?.wording ?? t('app.planValidationFailed'),
        }),
      }
    }
    if (current.candidate.generation === 'partial') {
      return {
        tone: 'warning',
        title: t('feedback.partialTitle'),
        detail: t('feedback.partialDetail', {
          samples: current.candidate.partial?.samples.length ?? 0,
          stage: current.candidate.failure?.stage ?? '—',
        }),
      }
    }
    if (current.validation.status === 'failed') {
      return {
        tone: 'danger',
        title: t('feedback.validationFailedTitle'),
        detail: t('feedback.validationFailedDetail', {
          violations: current.validation.violations.length,
          events: current.validation.events.length,
        }),
      }
    }
    if (current.validation.status === 'passed') {
      return {
        tone: 'warning',
        title: t('feedback.notPermittedTitle'),
        detail: t('feedback.notPermittedDetail'),
      }
    }
    return {
      tone: 'warning',
      title: t('feedback.validationIncompleteTitle'),
      detail: t('feedback.validationIncompleteDetail'),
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

  function cancelPlanning(): void {
    planJobs.cancel()
    if (autoSolveTimer !== null) {
      clearTimeout(autoSolveTimer)
      autoSolveTimer = null
    }
  }

  /** 自动任务求解：仅在开关开启后、场景编辑进入 stale 且不处于拖动/沉降/手动模式时触发；每次都记来源。 */
  function scheduleAutoSolve(): void {
    if (autoSolveTimer !== null) {
      clearTimeout(autoSolveTimer)
      autoSolveTimer = null
    }
    if (!autoSolveEnabled.value || source.value === 'manual' || disposed) return
    autoSolveTimer = setTimeout(() => {
      autoSolveTimer = null
      if (disposed || !autoSolveEnabled.value) return
      if (planState.value !== 'stale' || isSettling.value || isDragging.value || isPlaying.value || manualChecking.value) return
      if (source.value === 'manual') return
      recordOperation('task.autoSolve', robot.value.id, { trigger: 'auto' })
      scheduleReplan(cloneJoints(manualJoints.value), 'auto')
    }, 400)
  }

  function setAutoSolveEnabled(enabled: boolean): void {
    autoSolveEnabled.value = Boolean(enabled)
  }

  function cancelJointDrag(): void {
    if (jogRaf) cancelAnimationFrame(jogRaf)
    jogRaf = 0
    jogTarget = null
    checkedJogPose = null
    dragBoundary = null
  }

  function cancelManualMotion(): void {
    cancelJointDrag()
    manualJobs.cancel()
    manualChecking.value = false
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

  function pausePlayback(): void {
    isPlaying.value = false
    stopPlaybackLoop()
  }

  /** 用户显式暂停：只有真实处于播放状态时才记录操作和 task.pause 仿真事件。 */
  function pause(): void {
    if (!isPlaying.value) {
      pausePlayback()
      return
    }
    const at = time.value
    pausePlayback()
    recordOperation('task.pause', undefined, { time: at })
    if (activePlaybackRunId) {
      appendSimulationEvent(activePlaybackRunId, { time: at, kind: 'task.pause' })
    }
  }

  function runPlaybackLoop(): void {
    stopPlaybackLoop()
    let last = performance.now()
    const tick = (now: number): void => {
      if (!isPlaying.value) return
      // 按真实时间推进（上限 0.35 s），低帧率/软件渲染时也不至于把 9.82 s 的轨迹拖成半分钟。
      const dt = Math.min(0.35, Math.max(0, (now - last) / 1000))
      last = now
      const length = playbackDuration.value
      const previous = time.value
      const next = previous + dt * speed.value
      if (next >= length) {
        time.value = length
        emitPlaybackStepEvents(previous, length)
        isPlaying.value = false
        playbackRaf = 0
        if (activePlaybackRunId) {
          appendSimulationEvent(activePlaybackRunId, { time: length, kind: 'task.end' })
        }
        return
      }
      time.value = next
      emitPlaybackStepEvents(previous, next)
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

  function buildPlanRequest(startJoints: readonly number[]): PlanRequest {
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

  /** 把评估结果折算回旧界面使用的 PlanFailure（仅用于简洁展示，不参与任何许可判定）。 */
  function legacyPlanFailureFromEvaluation(candidate: CandidateEvaluation): PlanFailure | null {
    const failure = candidate.candidate.failure
    if (!failure) return null
    const planFailure: PlanFailure = {
      code: legacyCodeForFailure(failure),
      detail: failure.wording,
      stage: failure.stage,
      diagnostics: failure,
    }
    const objectId = legacyObjectIdForFailure(failure)
    if (objectId) planFailure.objectId = objectId
    return planFailure
  }

  /**
   * 显式任务求解入口：只由用户点击“任务求解”或已开启的自动求解开关触发。
   * 场景拖动 / 沉降 / 旋转 / 目标移动时不再调用本函数。
   */
  function scheduleReplan(startJoints: readonly number[], trigger: SolveTrigger): void {
    cancelManualMotion()
    cancelPlanning()
    cancelRotationTimer()
    // 求解只更新轨迹；容器计数累计保存，直到用户点击底部刷新按钮。
    planDirty.value = false
    activePlacementCommitted.value = false
    const request = buildPlanRequest(startJoints)
    // 在 3R 目标偏航自动对齐之后记录用户本次点击求解时的位置快照，刷新将恢复到这里。
    captureSolveSnapshot(startJoints)
    manualJoints.value = cloneJoints(startJoints)
    sequence.value = emptySequence(startJoints)
    startPlanning(request, trigger, snapshotFromRequest(request))
  }

  /** 把一次任务求解 / 复验的四层评估应用到工作台状态（播放与面板都只读该评估）。 */
  function applySolveEvaluation(
    currentEvaluation: CandidateEvaluation,
    plan: MotionPlan | null,
    startJoints: readonly number[],
  ): void {
    evaluation.value = currentEvaluation
    taskPlan.value = plan
    if (plan) retainedPlan.value = plan
    selectedEventId.value = null
    diagnosticReplayActive.value = false
    const completeSequence =
      currentEvaluation.candidate.generation === 'complete' ? currentEvaluation.candidate.sequence : null
    if (completeSequence) {
      sequence.value = completeSequence
      planError.value = null
      planState.value = 'ready'
      planDirty.value = false
      setSafetyNormal()
      // 显式求解成功后回到轨迹模式，使播放/时间轴可直接使用新解。
      source.value = 'sequence'
      time.value = 0
      manualJoints.value = cloneJoints(completeSequence.steps[0]?.startJoint ?? startJoints)
      activePlacementCommitted.value = false
    } else {
      sequence.value = emptySequence(startJoints)
      planError.value = legacyPlanFailureFromEvaluation(currentEvaluation)
      planState.value = 'error'
      planDirty.value = false
      if (source.value !== 'manual') {
        source.value = 'sequence'
        time.value = 0
        manualJoints.value = cloneJoints(startJoints)
      }
    }
  }

  function startPlanning(request: PlanRequest, trigger: SolveTrigger, snapshot: ExperimentSnapshot): void {
    const { robot: model, ...input } = request
    const startJoints = request.startJoints
    planState.value = 'planning'
    planError.value = null
    evaluation.value = null
    taskPlan.value = null
    selectedEventId.value = null
    diagnosticReplayActive.value = false
    time.value = 0
    const scenario = {
      cell: request.cell,
      workpieces: request.workpieces,
      obstacles: request.obstacles,
      activeWorkpieceId: request.activeWorkpieceId,
      target: request.target,
    }
    planJobs.run({ kind: 'task', robotId: model.id, request: input }, (reply) => {
      let currentEvaluation: CandidateEvaluation
      let plan: MotionPlan | null = null
      if (reply?.kind === 'task') {
        currentEvaluation = reply.evaluation
        plan = reply.plan
      } else {
        const workerFailure: PlanResult = {
          ok: false,
          error: { code: 'worker-failed', detail: t('plan.codes.worker-failed') },
        }
        currentEvaluation = simulate(workerFailure, model, scenario, { source: 'auto-planner' })
      }
      const computeMs = reply?.kind === 'task' ? reply.computeMs : 0
      recordSolveRun({ trigger, evaluation: currentEvaluation, motionPlan: plan, snapshot, computeMs })
      planRevision.value += 1
      applySolveEvaluation(currentEvaluation, plan, startJoints)
    })
  }

  /** 用上次任务求解的结构化 MotionPlan 在当前场景重新验证：不重规划、不改写候选、不自动触发。 */
  function revalidateRetainedPlan(): void {
    const plan = retainedPlan.value
    if (!plan || plan.robotId !== robot.value.id) return
    if (planState.value === 'planning' || planState.value === 'settling' || isSettling.value) return
    if (isPlaying.value) pausePlayback()
    cancelManualMotion()
    cancelTween()
    cancelRotationTimer()
    cancelPlanning()
    planState.value = 'planning'
    planError.value = null
    evaluation.value = null
    taskPlan.value = null
    selectedEventId.value = null
    diagnosticReplayActive.value = false
    time.value = 0
    recordOperation('task.solve', robot.value.id, { trigger: 'revalidate' })
    const scenario = {
      cell: cell.value,
      workpieces: snapshotAssets(state.workpieces),
      obstacles: snapshotAssets(state.obstacles),
      activeWorkpieceId: state.activeWorkpieceId ?? '',
      target: {
        position: [...targetWorldPosition.value] as Vec3,
        quaternion: [...targetQuaternion.value] as Quat,
      },
    }
    const snapshot = snapshotFromRequest({
      robot: robot.value,
      cell: cell.value,
      workpieces: snapshotAssets(state.workpieces),
      obstacles: snapshotAssets(state.obstacles),
      activeWorkpieceId: state.activeWorkpieceId ?? '',
      target: scenario.target,
      startJoints: [...plan.initialJoints],
      homeJoints: robotHomeJoints(),
    })
    planJobs.run({ kind: 'validate', robotId: robot.value.id, plan, scenario }, (reply) => {
      if (!reply || reply.kind !== 'validate') {
        planError.value = { code: 'worker-failed', detail: t('plan.codes.worker-failed') }
        planState.value = 'error'
        return
      }
      recordSolveRun({
        trigger: 'revalidate',
        evaluation: reply.evaluation,
        motionPlan: plan,
        snapshot,
        computeMs: reply.computeMs,
      })
      planRevision.value += 1
      applySolveEvaluation(reply.evaluation, plan, plan.initialJoints)
    })
  }

  const canRevalidateRetainedPlan = computed(
    () =>
      retainedPlan.value !== null &&
      retainedPlan.value.robotId === robot.value.id &&
      planState.value === 'stale' &&
      !isSettling.value,
  )

  /** 只标记“旧轨迹已过期”，不启动求解；保留容器计数，等待用户手动求解。 */
  function markPlanStale(startJoints: readonly number[] = manualJoints.value): void {
    cancelPlanning()
    cancelRotationTimer()
    evaluation.value = null
    taskPlan.value = null
    selectedEventId.value = null
    diagnosticReplayActive.value = false
    planError.value = null
    planDirty.value = true
    planState.value = 'stale'
    sequence.value = emptySequence(cloneJoints(startJoints))
    time.value = 0
    activePlacementCommitted.value = false
    scheduleAutoSolve()
  }

  /** 场景修改的统一入口：冻结当前机械臂位姿、停止回放与沉降，并清空旧的动态轨迹（进入待求解）。 */
  function beginSceneMutation(): number[] {
    const start = cloneJoints(currentJoints.value)
    pausePlayback()
    cancelTween()
    cancelManualMotion()
    cancelPlanning()
    cancelRotationTimer()
    stopPhysicsAnimation()
    manualJoints.value = cloneJoints(start)
    source.value = 'sequence'
    markPlanStale(start)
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
    cancelPlanning()
    cancelRotationTimer()
    pausePlayback()
    cancelTween()
    stopPhysicsAnimation()
    const start = cloneJoints(startJoints)
    manualJoints.value = cloneJoints(start)
    source.value = 'sequence'
    time.value = 0
    sequence.value = emptySequence(start)
    evaluation.value = null
    taskPlan.value = null
    selectedEventId.value = null
    diagnosticReplayActive.value = false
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
        // 沉降只负责把物体放稳；轨迹必须由用户点击“求解轨迹”显式生成。
        markPlanStale(start)
        return
      }
      physicsRaf = requestAnimationFrame(tick)
    }
    physicsRaf = requestAnimationFrame(tick)
  }

  function play(): void {
    // 正常回放只接受 permit=true 的完整候选；验证失败候选仅在诊断回放模式下可播放同一批样本。
    if (isSettling.value || !playbackAllowed.value) return
    cancelManualMotion()
    cancelTween()
    pausePlayback()
    cancelPlanning()
    cancelRotationTimer()
    if (time.value >= playbackDuration.value - 1e-6) time.value = 0
    if (isPlaying.value) return
    isPlaying.value = true
    if (diagnosticReplayActive.value) {
      recordOperation('task.diagnosticPlay', undefined, {
        time: time.value,
        speed: speed.value,
        replay: evaluation.value?.replay.eligibility ?? 'none',
      })
    } else {
      recordOperation('task.play', undefined, { time: time.value, speed: speed.value })
      if (activePlaybackRunId) {
        appendSimulationEvent(activePlaybackRunId, { time: time.value, kind: 'task.start' })
      }
    }
    runPlaybackLoop()
  }

  function togglePlay(): void {
    if (isPlaying.value) pause()
    else play()
  }

  /**
   * 底部刷新按钮：回到用户上次点击“求解轨迹”时的位置快照（工件、障碍物、目标、布局、机械臂
   * 机型与关节角、显隐），同时清零容器计数，并为该状态重新生成轨迹。不是回到硬编码默认场景。
   * 主题、语言与播放速率属于界面偏好，保持不变。
   */
  function resetSequence(): void {
    const previousContainerCount = state.containerCount
    pausePlayback()
    cancelTween()
    cancelRotationTimer()
    cancelManualMotion()
    cancelPlanning()
    stopPhysicsAnimation()
    dragSession = null
    isDragging.value = false
    dragDeleteArmed.value = false
    selectionInvalid.value = false
    rotationMode.value = null
    selectedId.value = null

    const snapshot = lastSolveSnapshot
    Object.assign(state, snapshotWorkcellState(snapshot.state))
    state.containerCount = 0
    Object.assign(target, snapshot.target)
    robotId.value = snapshot.robotId
    for (const key of Object.keys(visibility)) delete visibility[key]
    Object.assign(visibility, snapshot.visibility)

    const start = cloneJoints(snapshot.joints)
    manualJoints.value = cloneJoints(start)
    source.value = 'sequence'
    time.value = 0
    activePlacementCommitted.value = false
    setSafetyNormal()
    recordOperation('task.reset', undefined, { trigger: 'reset', previousContainerCount })
    // 刷新恢复上次求解的起点后重放该求解，使播放/时间轴立即可用；不会把未被求解的场景改动保留下来。
    scheduleReplan(start, 'reset')
  }

  function seek(nextTime: number): void {
    if (!Number.isFinite(nextTime) || isSettling.value) return
    if (!(planState.value === 'ready' && !planDirty.value) && !diagnosticReplayActive.value) return
    if (playbackDuration.value <= 0) return
    cancelManualMotion()
    pausePlayback()
    cancelTween()
    cancelRotationTimer()
    source.value = 'sequence'
    time.value = clamp(nextTime, 0, playbackDuration.value)
  }

  /** 用户点击“任务求解”时调用：唯一会启动动态规划的用户入口。 */
  function solvePlan(): void {
    if (isSettling.value || planState.value === 'planning') return
    if (isPlaying.value) pausePlayback()
    cancelTween()
    cancelRotationTimer()
    const start = cloneJoints(source.value === 'manual' ? manualJoints.value : currentJoints.value)
    recordOperation('task.solve', robot.value.id, { trigger: 'manual' })
    scheduleReplan(start, 'manual')
  }

  /** 选择一条结构化违反事件：定位到其首个检测样本时刻并进入诊断查看（不授予执行许可）。 */
  function selectValidationEvent(eventId: string | null): void {
    if (eventId === null) {
      selectedEventId.value = null
      return
    }
    const current = evaluation.value
    const event = current?.validation.events.find((item) => item.id === eventId)
    if (!current || !event) return
    selectedEventId.value = event.id
    if (current.replay.eligibility === 'full-candidate' && current.candidate.sequence) {
      diagnosticReplayActive.value = true
      source.value = 'sequence'
      pausePlayback()
      cancelManualMotion()
      time.value = clamp(event.firstTime, 0, playbackDuration.value)
      recordOperation('task.diagnosticPlay', undefined, {
        event: event.id,
        time: time.value,
        action: 'locate',
      })
    }
  }

  /** 进入“诊断回放”：仅回放已保留证据（完整候选或部分样本），不是正常执行。 */
  function startDiagnosticReplay(): void {
    const current = evaluation.value
    if (!current || current.permit.normalExecution || current.replay.eligibility === 'none') return
    if (isSettling.value) return
    pausePlayback()
    cancelManualMotion()
    cancelTween()
    cancelRotationTimer()
    diagnosticReplayActive.value = true
    source.value = 'sequence'
    time.value = 0
    play()
  }

  /** 部分候选：把时间定位到最后一个有效样本（末态），不假造后续样本。 */
  function locatePartialEnd(): void {
    const current = evaluation.value
    if (!current || current.candidate.generation !== 'partial' || !current.candidate.partial?.lastValidPose) return
    diagnosticReplayActive.value = true
    source.value = 'sequence'
    pausePlayback()
    cancelManualMotion()
    time.value = clamp(current.candidate.partial.lastValidPose.time, 0, playbackDuration.value)
  }

  /** 固定种子工作空间点云：采样固定、同机重复一致；只做 FK，不含碰撞/任务可达判定。 */
  function rebuildWorkspace(): void {
    workspaceResult.value = sampleWorkspace(robot.value, {
      seed: WORKSPACE_SEED,
      sampleCount: WORKSPACE_SAMPLE_COUNT,
    })
  }

  function toggleWorkspace(): void {
    if (workspaceVisible.value) {
      workspaceVisible.value = false
      recordOperation('task.workspace', robot.value.id, { visible: false })
      return
    }
    if (!workspaceResult.value || workspaceResult.value.robotId !== robot.value.id) rebuildWorkspace()
    workspaceVisible.value = true
    recordOperation('task.workspace', robot.value.id, {
      visible: true,
      sampleCount: WORKSPACE_SAMPLE_COUNT,
      seed: WORKSPACE_SEED,
      distribution: WORKSPACE_DISTRIBUTION,
    })
  }

  function syncPoseTargetToCurrent(): void {
    Object.assign(poseTarget, {
      x: currentTcp.value.position[0],
      y: currentTcp.value.position[1],
      z: currentTcp.value.position[2],
      rx: tcpEulerDeg.value[0],
      ry: tcpEulerDeg.value[1],
      rz: tcpEulerDeg.value[2],
    })
    poseSolveResult.value = null
  }

  function setPoseTargetField(field: keyof PoseSolveTargetFields, value: number): void {
    if (!Number.isFinite(value)) return
    poseTarget[field] = value
    poseSolveResult.value = null
  }

  /**
   * “位姿求解”：用当前关节状态作初始种子求到给定 TCP 位姿。只返回能否到达该位姿的 IK 结果，
   * 不创建任务轨迹、不改变四层任务评估、不产生任何正常执行许可。
   */
  function solvePoseTarget(): void {
    const values = [poseTarget.x, poseTarget.y, poseTarget.z, poseTarget.rx, poseTarget.ry, poseTarget.rz]
    if (!values.every(Number.isFinite)) {
      poseSolveResult.value = {
        status: 'invalid-input',
        reason: 'invalid-target',
        joints: null,
        positionErrorMm: null,
        orientationErrorDeg: null,
        iterations: 0,
        seedsTried: 0,
        collision: null,
      }
      return
    }
    const euler = new Euler(degToRad(poseTarget.rx), degToRad(poseTarget.ry), degToRad(poseTarget.rz), 'XYZ')
    const orientation = new Quaternion().setFromEuler(euler)
    const pose: Pose = {
      position: [poseTarget.x, poseTarget.y, poseTarget.z] as Vec3,
      quaternion: [orientation.x, orientation.y, orientation.z, orientation.w] as Quat,
    }
    const result = solveIK(robot.value, pose, {
      seeds: [cloneJoints(currentJoints.value)],
      maxIterations: 180,
      positionTolerance: 5e-4,
      orientationTolerance: 2e-3,
    })
    if (result.status === 'solved' && result.joints) {
      const collision = manualCollisionQuery.value(result.joints)
      poseSolveResult.value = {
        status: collision ? 'collision-blocked' : 'solved',
        reason: collision ? 'collision' : result.reason,
        joints: cloneJoints(result.joints),
        positionErrorMm: result.positionError * 1000,
        orientationErrorDeg: radToDeg(result.orientationError),
        iterations: result.iterations,
        seedsTried: result.seedsTried,
        collision: collision || null,
      }
    } else {
      const invalid = result.status === 'invalid-input'
      poseSolveResult.value = {
        status: result.status === 'unreachable' ? 'unreachable' : invalid ? 'invalid-input' : 'not-converged',
        reason: result.reason,
        joints: null,
        positionErrorMm: invalid ? null : result.positionError * 1000,
        orientationErrorDeg: invalid ? null : radToDeg(result.orientationError),
        iterations: result.iterations,
        seedsTried: result.seedsTried,
        collision: null,
      }
    }
    recordOperation('task.poseSolve', robot.value.id, {
      status: poseSolveResult.value.status,
      reason: poseSolveResult.value.reason,
      x: poseTarget.x,
      y: poseTarget.y,
      z: poseTarget.z,
    })
  }

  /** 仅当位姿解 status='solved' 且经过连续碰撞检查后才可应用到手动关节状态。 */
  function applyPoseSolve(): void {
    const result = poseSolveResult.value
    if (!result || result.status !== 'solved' || !result.joints) return
    if (isPlaying.value) pausePlayback()
    cancelManualMotion()
    cancelTween()
    cancelRotationTimer()
    const before = cloneJoints(currentJoints.value)
    const blocker = manualSweepBlocker(robot.value, before, result.joints, manualCollisionQuery.value)
    if (blocker) {
      poseSolveResult.value = { ...result, status: 'collision-blocked', collision: blocker }
      setSafetyBlocked(blocker)
      return
    }
    source.value = 'manual'
    manualJoints.value = cloneJoints(result.joints)
    markPlanStale(manualJoints.value)
    setSafetyNormal()
    pulseJointMotion()
    recordOperation('task.poseSolve', robot.value.id, { applied: true })
  }

  function setSpeed(nextSpeed: PlaybackSpeed): void {
    speed.value = nextSpeed
  }

  function enterManual(): void {
    if (isPlaying.value) pausePlayback()
    cancelManualMotion()
    cancelTween()
    cancelRotationTimer()
    rotationMode.value = null
    if (source.value !== 'manual') {
      manualJoints.value = cloneJoints(currentJoints.value)
      source.value = 'manual'
    }
    markPlanStale(manualJoints.value)
    selectionInvalid.value = false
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

  function commitJoint(index: number, before: readonly number[], candidate: number[], wasLimited = false): void {
    const joint = robot.value.joints[index]
    const beforeDeg = radToDeg(before[index])
    const afterDeg = radToDeg(candidate[index])
    if (Math.abs(afterDeg - beforeDeg) > 1e-9) {
      const wasManual = source.value === 'manual'
      manualJoints.value = candidate
      source.value = 'manual'
      if (!wasManual || planState.value !== 'stale') markPlanStale(candidate)
      recordOperation('robot.joint', joint.id, {
        joint: joint.id,
        robot: robot.value.id,
        fromDeg: Math.round(beforeDeg * 100) / 100,
        toDeg: Math.round(afterDeg * 100) / 100,
        limited: wasLimited,
      })
      pulseJointMotion()
    }
    if (wasLimited) setSafetyLimit(joint.id, Math.round(radToDeg(joint.min) * 10) / 10, Math.round(radToDeg(joint.max) * 10) / 10)
    else setSafetyNormal()
  }

  function startManualJob(
    kind: 'joint' | 'home',
    from: readonly number[],
    to: readonly number[],
    complete: (reply: MotionReply) => void,
  ): void {
    const scene = manualCollisionScene.value
    const { robot: model, ...input } = scene
    manualChecking.value = true
    manualJobs.run({ kind, robotId: model.id, scene: input, from, to }, (reply) => {
      manualChecking.value = false
      if (!reply || scene !== manualCollisionScene.value ||
          currentJoints.value.some((angle, index) => Math.abs(angle - from[index]) > 1e-9)) {
        setSafetyBlocked(t('safety.checkFailed'))
        return
      }
      complete(reply)
    })
  }

  function onJointInput(index: number, degrees: number): void {
    const joint = robot.value.joints[index]
    if (!joint || isPlaying.value || isSettling.value || isDragging.value || !Number.isFinite(degrees)) return
    cancelManualMotion()
    cancelTween()
    const before = currentJoints.value
    const requested = degToRad(degrees)
    const candidate = [...before]
    candidate[index] = clamp(requested, joint.min, joint.max)
    const wasLimited = Math.abs(candidate[index] - requested) > 1e-8
    const apply = (blocker: string) => {
      if (blocker) setSafetyBlocked(blocker)
      else commitJoint(index, before, candidate, wasLimited)
    }
    if (armSweepStepCount(robot.value, before, candidate) <= 4) {
      apply(manualSweepBlocker(robot.value, before, candidate, manualCollisionQuery.value))
    } else {
      startManualJob('joint', before, candidate, (reply) => {
        if (reply.kind === 'joint') apply(reply.blocker)
      })
    }
  }

  function advanceJointDrag(): void {
    jogRaf = 0
    const goal = jogTarget
    if (!goal) return
    const { index, radians } = goal
    const from = currentJoints.value
    const direction = Math.sign(radians - from[index])
    const hitAt = manualCollisionQuery.value
    const boundary = dragBoundary
    if (boundary?.query === hitAt && boundary.pose === from && boundary.index === index &&
        boundary.direction === direction && (radians - boundary.hitAngle) * direction >= 0) {
      jogTarget = null
      return
    }
    if (direction === 0) {
      jogTarget = null
      return
    }
    const deadline = performance.now() + 5
    const startHit = checkedJogPose?.query === hitAt && checkedJogPose.pose === from ? '' : hitAt(from)
    if (startHit) {
      // A scene edit can leave the arm intersecting a moved object. Check the
      // complete escape before applying any pose while the arm is intersecting.
      onJointInput(index, radToDeg(radians))
      return
    }
    const candidate = [...from]
    candidate[index] = radians
    const steps = armSweepStepCount(robot.value, from, candidate)
    const increment = (radians - from[index]) / steps
    let lastSafe = from[index]
    let blocker = ''
    let checked = 0
    do {
      checked += 1
      candidate[index] = checked === steps ? radians : from[index] + checked * increment
      blocker = hitAt(candidate)
      if (blocker) break
      lastSafe = candidate[index]
    } while (checked < steps && checked < 24 && performance.now() < deadline)
    if (lastSafe !== from[index]) {
      const accepted = [...from]
      accepted[index] = lastSafe
      commitJoint(index, from, accepted)
    }
    checkedJogPose = { query: hitAt, pose: currentJoints.value }
    if (blocker) {
      setSafetyBlocked(blocker)
      dragBoundary = { query: hitAt, pose: currentJoints.value, index, direction, hitAngle: candidate[index] }
      jogTarget = null
    } else if (checked < steps) {
      jogRaf = requestAnimationFrame(advanceJointDrag)
    } else {
      dragBoundary = null
      jogTarget = null
    }
  }

  function onJointDrag(index: number, degrees: number): void {
    const joint = robot.value.joints[index]
    if (!joint || isPlaying.value || isSettling.value || isDragging.value || !Number.isFinite(degrees)) return
    manualJobs.cancel()
    manualChecking.value = false
    cancelTween()
    jogTarget = { index, radians: clamp(degToRad(degrees), joint.min, joint.max) }
    if (!jogRaf) jogRaf = requestAnimationFrame(advanceJointDrag)
  }

  function resetManualHome(): void {
    if (isPlaying.value || isSettling.value || isDragging.value) return
    cancelRotationTimer()
    cancelManualMotion()
    cancelTween()
    const before = currentJoints.value
    const home = robotHomeJoints()
    const changed = before.some((value, index) => Math.abs(value - home[index]) > 1e-9)
    startManualJob('home', before, home, (reply) => {
      if (reply.kind !== 'home') return
      const { blocker, path } = reply
      if (blocker && !path) {
        setSafetyBlocked(blocker)
        return
      }
      manualJoints.value = path ? cloneJoints(before) : home
      source.value = 'manual'
      markPlanStale(home)
      setSafetyNormal()
      if (changed) {
        recordOperation('robot.home', robot.value.id, {
          robot: robot.value.id,
          route: path ? 'planned' : 'direct',
          jointCount: home.length,
        })
      }
      if (path) tweenManualAlong(path)
    })
  }

  function onTargetInput(field: TargetField, value: number): void {
    if (!Number.isFinite(value)) return
    const previousValue = target[field]
    const previousY = target.y
    beginSceneMutation()
    const definition = targetFields.value.find((item) => item.key === field)
    if (!definition) return
    target[field] = clamp(value, definition.min, definition.max)
    // 目标只能稳定落在支撑面上：X/Z 变化时自动吸附到当前最高支撑面（台面/带面/箱底/物体顶面）。
    if (field === 'x' || field === 'z') snapTargetYToActive()
    if (
      Math.abs(target[field] - previousValue) > 1e-9 ||
      Math.abs(target.y - previousY) > 1e-9
    ) {
      recordOperation('target.update', 'target', {
        field,
        from: previousValue,
        to: target[field],
        fromY: previousY,
        y: target.y,
      })
    }
  }

  function applyTargetPreset(key: TargetPresetKey): void {
    if (isSettling.value) return
    const preset = targetPresets.value.find((item) => item.key === key)
    if (!preset) return
    const before = { x: target.x, y: target.y, z: target.z, yawDeg: target.yawDeg }
    beginSceneMutation()
    Object.assign(target, preset.values)
    const changed =
      Math.abs(target.x - before.x) > 1e-9 ||
      Math.abs(target.y - before.y) > 1e-9 ||
      Math.abs(target.z - before.z) > 1e-9 ||
      Math.abs(target.yawDeg - before.yawDeg) > 1e-9
    if (changed) {
      recordOperation('target.preset', 'target', {
        preset: key,
        x: target.x,
        y: target.y,
        z: target.z,
        yawDeg: target.yawDeg,
      })
    }
  }

  function toggleVisibility(id: string): void {
    if (!(id in visibility)) return
    const nextVisible = !visibility[id]
    visibility[id] = nextVisible
    recordOperation('object.visibility', id, { visible: nextVisible })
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
    const frame = getConveyorFrame(cell.value)
    const fallback = frame.point(Math.min(frame.length - 0.15, 0.16), cell.value.conveyor.beltTopY, 0)
    target.x = clamp(
      fallback[0] - cell.value.robotBase[0],
      limits.x.min,
      limits.x.max,
    )
    target.z = clamp(fallback[2] - cell.value.robotBase[2], limits.z.min, limits.z.max)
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
      beginSceneMutation()
      state.activeWorkpieceId = id
      snapTargetYToActive()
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
    recordOperation('asset.add', instance.id, {
      kind: instance.kind,
      category: definition.category,
      code: instance.code,
    })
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
    recordOperation('asset.delete', id, {
      kind: asset.kind,
      category: asset.category,
      code: asset.code,
    })
    startSettle(start)
    return true
  }

  function setWorkbenchWidth(width: number): void {
    if (!Number.isFinite(width)) return
    const next = clamp(Math.round(width * 20) / 20, MIN_WORKBENCH_WIDTH, MAX_WORKBENCH_WIDTH)
    if (Math.abs(next - state.workbenchWidth) < 1e-9) return
    if (isSettling.value) stopPhysicsAnimation()
    const previousWidth = state.workbenchWidth
    const start = beginSceneMutation()
    state.workbenchWidth = next
    const fields = targetFields.value
    for (const field of fields) target[field.key] = clamp(target[field.key], field.min, field.max)
    ensureTargetSupported()
    selectionInvalid.value = false
    recordOperation('layout.width', 'workbench', { from: previousWidth, to: next })
    startSettle(start)
  }

  function startRotation(id: string): void {
    if (id !== 'target' && id !== 'conveyor' && !findAsset(state, id)) return
    if (isPlaying.value) pausePlayback()
    selectObject(id)
    if (selectedId.value === id) rotationMode.value = id
  }

  function conveyorBaseCell(): CellDefinition {
    return getCellForWidth(WORKCELL, state.workbenchWidth)
  }

  /**
   * 旋转传送带到下一四向朝向，并在台面范围内寻找最近的合法落位。
   * 带面上的工件保持其带面局部坐标并随带一起偏航；其余物体不动。
   */
  function rotateConveyorTo(fromYaw: number, toYaw: number): boolean {
    const previousCell = cell.value
    const oldFrame = getConveyorFrame(previousCell)
    const baseCell = conveyorBaseCell()
    const riding = state.workpieces.filter((asset) => isAssetOnBelt(asset, previousCell))
    const ridingData = riding.map((asset) => ({
      asset,
      local: oldFrame.toLocal(asset.position[0], asset.position[2]),
      quaternion: [...asset.quaternion] as Quat,
    }))
    const range = getConveyorPivotRange(baseCell, toYaw)
    const clampedOld = {
      x: clamp(oldFrame.pivot[0], range.minX, range.maxX),
      z: clamp(oldFrame.pivot[2], range.minZ, range.maxZ),
    }
    const tiny = 1e-6
    const axisCandidates = (min: number, max: number, preferred: number): number[] => {
      const values = new Set<number>([preferred, min, max])
      const span = max - min
      if (span > tiny) {
        for (let step = 1; step <= 8; step += 1) {
          values.add(min + (span * step) / 9)
        }
      }
      return [...values].sort((a, b) => Math.abs(a - preferred) - Math.abs(b - preferred))
    }
    const xs = axisCandidates(range.minX, range.maxX, clampedOld.x)
    const zs = axisCandidates(range.minZ, range.maxZ, clampedOld.z)
    const basePivotX = (baseCell.conveyor.startX + baseCell.conveyor.endX) / 2
    const basePivotZ = baseCell.conveyor.centerZ
    const ridingIds = riding.map((asset) => asset.id)
    let chosen: { offsets: [number, number]; frame: ReturnType<typeof getConveyorFrame> } | null = null
    // 先保持 X（机器人侧可达性关键）再调 Z：避免为贴近旧 Z 而把传送带整体挪到更靠右、
    // 使带末端容器贴近目标位导致 6R 放置 IK/前臂碰撞。
    for (const x of xs) {
      for (const z of zs) {
        const offsets: [number, number] = [x - basePivotX, z - basePivotZ]
        const blockers = validateFixedLayout('conveyor', offsets, ridingIds, toYaw)
        if (blockers.length > 0) continue
        const candidateCell = getCellForWidth(WORKCELL, state.workbenchWidth, {
          conveyorOffset: offsets,
          conveyorYawDeg: toYaw,
        })
        chosen = { offsets, frame: getConveyorFrame(candidateCell) }
        break
      }
      if (chosen) break
    }
    if (!chosen) return false

    state.conveyorYawDeg = toYaw
    state.conveyorOffset = [...chosen.offsets] as [number, number]
    const deltaYawRad = degToRad(toYaw - fromYaw)
    for (const entry of ridingData) {
      const nextPosition = chosen.frame.point(entry.local.along, entry.asset.position[1], entry.local.across)
      entry.asset.position = [...nextPosition] as Vec3
      entry.asset.quaternion = quatToTuple(
        quatFromTuple(yawQuaternion(deltaYawRad)).multiply(quatFromTuple(entry.quaternion)),
      )
    }
    // 传送带转动后带面位置改变：目标若失去原支撑，自动吸附到当前最高支撑面。
    ensureTargetSupported()
    return true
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
      beginSceneMutation()
      const previousYawDeg = target.yawDeg
      target.yawDeg = wrapDegrees(target.yawDeg + deltaDeg)
      rotationMode.value = id
      selectionInvalid.value = false
      if (Math.abs(target.yawDeg - previousYawDeg) > 1e-9) {
        recordOperation('target.update', 'target', {
          field: 'yawDeg',
          from: previousYawDeg,
          to: target.yawDeg,
        })
      }
      return
    }
    if (id === 'conveyor') {
      if (axis !== 'yaw') return
      const steps = Math.round(deltaDeg / 90)
      if (steps === 0) return
      if (isPlaying.value) pausePlayback()
      if (isSettling.value) stopPhysicsAnimation()
      cancelRotationTimer()
      const fromYaw = normalizeConveyorYawDeg(state.conveyorYawDeg)
      const toYaw = normalizeConveyorYawDeg(fromYaw + steps * 90)
      if (toYaw === fromYaw) return
      const fromOffset: [number, number] = [state.conveyorOffset[0], state.conveyorOffset[1]]
      const start = beginSceneMutation()
      if (!rotateConveyorTo(fromYaw, toYaw)) {
        setSafetyBlocked('conveyor')
        return
      }
      rotationMode.value = id
      selectionInvalid.value = false
      recordOperation('layout.move', 'conveyor', {
        action: 'rotate',
        fromYawDeg: fromYaw,
        toYawDeg: toYaw,
        fromOffsetX: fromOffset[0],
        fromOffsetZ: fromOffset[1],
        offsetX: state.conveyorOffset[0],
        offsetZ: state.conveyorOffset[1],
      })
      startSettle(start)
      return
    }
    const asset = findAsset(state, id)
    if (!asset) return
    const displayed =
      asset.id === state.activeWorkpieceId
        ? effectiveAssets.value.find((item) => item.id === asset.id)
        : null
    if (isPlaying.value) pausePlayback()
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
    recordOperation('asset.rotate', id, { axis, deltaDeg, kind: asset.kind })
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
    if (kind === 'conveyor') {
      // 旋转后的带体+容器 footprint 决定可拖动范围；允许极小外探，保证四向都有合法落位。
      const range = getConveyorPivotRange(baseCell, normalizeConveyorYawDeg(state.conveyorYawDeg))
      const minDx = Math.min(range.minOffsetX, range.maxOffsetX)
      const maxDx = Math.max(range.minOffsetX, range.maxOffsetX)
      const minDz = Math.min(range.minOffsetZ, range.maxOffsetZ)
      const maxDz = Math.max(range.minOffsetZ, range.maxOffsetZ)
      return [clamp(offsets[0], minDx, maxDx), clamp(offsets[1], minDz, maxDz)]
    }
    const left = getWorkbenchLeftEdge(baseCell)
    const right = getWorkbenchRightEdge(baseCell)
    const halfDepth = baseCell.workbench.topSize[2] / 2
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
    conveyorYawOverride?: number,
  ): string[] {
    const conveyorYaw = normalizeConveyorYawDeg(
      kind === 'conveyor' ? (conveyorYawOverride ?? state.conveyorYawDeg) : state.conveyorYawDeg,
    )
    const candidateCell = getCellForWidth(WORKCELL, state.workbenchWidth, {
      conveyorOffset: kind === 'conveyor' ? offsets : state.conveyorOffset,
      binOffset: kind === 'bin' ? offsets : state.binOffset,
      conveyorYawDeg: conveyorYaw,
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
    dragDeleteArmed.value = false
    const start = beginSceneMutation()
    const planeY =
      kind === 'conveyor'
        ? cell.value.conveyor.beltTopY
        : cell.value.tableTopY + cell.value.bin.outer[1]
    const hit = rayPlaneXZ(ray, planeY)
    if (!hit) return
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
      deleteArmed: false,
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
    dragDeleteArmed.value = false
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
          deleteArmed: false,
        }
      : {
          id,
          kind: 'asset',
          startJoints: start,
          originAsset: asset ? { position: [...asset.position] as Vec3, quaternion: [...asset.quaternion] as Quat } : undefined,
          valid: false,
          deleteArmed: false,
        }
    if (dragSession) applyDragRay(ray)
  }

  function applyDragRay(ray: SceneRay): void {
    const session = dragSession
    if (!session) return
    if (session.kind === 'target') {
      session.deleteArmed = false
      dragDeleteArmed.value = false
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
      if (isPointOutsideWorkbench(position[0], position[2], cell.value)) {
        session.deleteArmed = true
        session.valid = false
        session.freeLift = false
        dragDeleteArmed.value = true
        selectionInvalid.value = false
        asset.position = position
        return
      }
      session.deleteArmed = false
      dragDeleteArmed.value = false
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
    if (isPointOutsideWorkbench(candidate.position[0], candidate.position[2], cell.value)) {
      session.deleteArmed = true
      session.valid = false
      dragDeleteArmed.value = true
      selectionInvalid.value = false
      asset.position = [...candidate.position] as Vec3
      return
    }
    session.deleteArmed = false
    dragDeleteArmed.value = false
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
    const deleteArmed = session.kind === 'asset' && session.deleteArmed === true
    dragSession = null
    isDragging.value = false
    dragDeleteArmed.value = false
    selectionInvalid.value = false
    if (session.kind === 'conveyor' || session.kind === 'bin') {
      // 传送带 / 料箱移动后端面与料箱底位置改变：目标落点若失去原支撑，自动吸附到当前最高支撑面。
      ensureTargetSupported()
      if (session.originOffsets) {
        const offsets = session.kind === 'conveyor' ? state.conveyorOffset : state.binOffset
        if (
          Math.abs(offsets[0] - session.originOffsets[0]) > 1e-9 ||
          Math.abs(offsets[1] - session.originOffsets[1]) > 1e-9
        ) {
          recordOperation('layout.move', session.kind, {
            action: 'drag',
            fromOffsetX: session.originOffsets[0],
            fromOffsetZ: session.originOffsets[1],
            offsetX: offsets[0],
            offsetZ: offsets[1],
          })
        }
      }
      if (session.moved) startSettle(session.startJoints)
      else markPlanStale(session.startJoints)
      return
    }
    if (deleteArmed) {
      // 资产被拖出台面区域即视作垃圾桶：松手直接删除并让其余物体沉降，计数保持不变。
      const removed = findAsset(state, session.id)
      deleteAssetsFromState(new Set([session.id]))
      recordOperation('asset.delete', session.id, {
        kind: removed?.kind ?? null,
        category: removed?.category ?? null,
        code: removed?.code ?? null,
        via: 'drag-out',
      })
      startSettle(session.startJoints)
      return
    }
    if (session.valid) {
      if (session.kind === 'target' && session.lastValidTarget) {
        const baseFields = worldToTargetBase(session.lastValidTarget.position, session.lastValidTarget.yawDeg, cell.value)
        target.x = baseFields.position[0]
        target.y = baseFields.position[1]
        target.z = baseFields.position[2]
        const origin = session.originTarget
        if (
          origin &&
          (Math.abs(target.x - origin.x) > 1e-9 ||
            Math.abs(target.y - origin.y) > 1e-9 ||
            Math.abs(target.z - origin.z) > 1e-9 ||
            Math.abs(target.yawDeg - origin.yawDeg) > 1e-9)
        ) {
          recordOperation('target.move', 'target', {
            fromX: origin.x,
            fromY: origin.y,
            fromZ: origin.z,
            fromYawDeg: origin.yawDeg,
            x: target.x,
            y: target.y,
            z: target.z,
            yawDeg: target.yawDeg,
          })
        }
        markPlanStale(session.startJoints)
        return
      }
      if (session.kind === 'asset') {
        // 若拖拽的是活动工件，开始拖拽时已提交显示位姿；这里只做沉降与重规划。
        const asset = findAsset(state, session.id)
        const origin = session.originAsset
        if (asset && origin) {
          const moved =
            Math.abs(asset.position[0] - origin.position[0]) > 1e-9 ||
            Math.abs(asset.position[1] - origin.position[1]) > 1e-9 ||
            Math.abs(asset.position[2] - origin.position[2]) > 1e-9 ||
            asset.quaternion.some((value, index) => Math.abs(value - origin.quaternion[index]) > 1e-9)
          if (moved) {
            recordOperation('asset.move', session.id, {
              kind: asset.kind,
              code: asset.code,
              fromX: origin.position[0],
              fromY: origin.position[1],
              fromZ: origin.position[2],
              x: asset.position[0],
              y: asset.position[1],
              z: asset.position[2],
            })
          }
        }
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
    markPlanStale(session.startJoints)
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
    cancelManualMotion()
    cancelPlanning()
    cancelTween()
    pausePlayback()
    stopPhysicsAnimation()
    const previousRobotId = robotId.value
    const start = robotHomeJoints(next)
    robotId.value = id
    manualJoints.value = cloneJoints(start)
    source.value = 'sequence'
    selectionInvalid.value = false
    rotationMode.value = null
    dragSession = null
    isDragging.value = false
    // 换臂后把目标夹回新臂可达/台面范围内；失支撑时回到默认目标。
    const fields = getTargetFields(cell.value, next)
    for (const field of fields) target[field.key] = clamp(target[field.key], field.min, field.max)
    ensureTargetSupported()
    markPlanStale(start)
    retainedPlan.value = null
    if (workspaceVisible.value) rebuildWorkspace()
    poseSolveResult.value = null
    // 切臂后旧提示不残留，但新 home 在当前布局中是否真的安全必须重新实测。
    const homeHit = manualCollisionQuery.value(start)
    if (homeHit) setSafetyBlocked(homeHit)
    else setSafetyNormal()
    recordOperation('robot.switch', id, { from: previousRobotId, to: id, modelVersion: next.model })
  }

  function toggleLock(id: 'conveyor' | 'bin'): void {
    if (id !== 'conveyor' && id !== 'bin') return
    if (dragSession && dragSession.id === id) return
    if (id === 'conveyor') state.conveyorLocked = !state.conveyorLocked
    else state.binLocked = !state.binLocked
    selectionInvalid.value = false
    recordOperation('layout.lock', id, {
      locked: id === 'conveyor' ? state.conveyorLocked : state.binLocked,
    })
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
    pausePlayback()
    cancelTween()
    cancelManualMotion()
    cancelPlanning()
    cancelRotationTimer()
    stopPlaybackLoop()
    const next = state.workpieces[0] ?? null
    state.activeWorkpieceId = next?.id ?? null
    if (next) snapTargetYToActive()
    manualJoints.value = cloneJoints(current)
    source.value = 'sequence'
    time.value = 0
    sequence.value = emptySequence(current)
    evaluation.value = null
    taskPlan.value = null
    selectedEventId.value = null
    diagnosticReplayActive.value = false
    planError.value = {
      code: 'workpiece-collected',
      stage: 'conveyor',
      detail: t('plan.collectedDetail' as MessageKey, { count: state.containerCount }),
    }
    planState.value = 'error'
    planDirty.value = false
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
    if (!isDragging.value && !isSettling.value && !manualChecking.value && !tweenActive.value && !jogTarget &&
        planState.value !== 'planning' && state.workpieces.length > 0) {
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
        // 播放完成后的皮带搬运只把轨迹标为过期（保留 COMPLETE 画面与 ready 读数），
        // 不自动求解；进入容器时仍由 collectDeliveredWorkpiece 置为可诊断的 error。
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
    cancelManualMotion()
    cancelPlanning()
    cancelRotationTimer()
    stopPhysicsAnimation()
    if (jointMotionTimer !== null) clearTimeout(jointMotionTimer)
    jointMotionTimer = null
    planJobs.dispose()
    manualJobs.dispose()
  })

  recordOperation('system.init', robot.value.id, {
    robot: robot.value.id,
    modelVersion: robot.value.model,
  })
  // V1.0：初始加载不自动求解；自动求解开关默认关闭，必须由用户显式打开并逐次记录来源。
  syncPoseTargetToCurrent()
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
    manualChecking,
    isDragging,
    time,
    duration,
    speed,
    visibility,
    visibleCount,
    target,
    targetPresets,
    solveFeedback,
    planState,
    planError,
    planRevision,
    safetyNotice,
    selectedId,
    selectionInvalid,
    dragDeleteArmed,
    selectionMovable,
    selectedAsset,
    selectionPosition,
    selectionOrientation,
    rotationMode,
    planValidated,
    labelsVisible,
    planDirty,
    evaluation,
    taskPlan,
    retainedPlan,
    canRevalidateRetainedPlan,
    revalidateRetainedPlan,
    validationEvents,
    selectedEvent,
    selectedEventId,
    eventHighlightIds,
    diagnosticReplayActive,
    diagnosticReplayAvailable,
    playbackAllowed,
    autoSolveEnabled,
    setAutoSolveEnabled,
    selectValidationEvent,
    startDiagnosticReplay,
    locatePartialEnd,
    poseTarget,
    poseSolveResult,
    solvePoseTarget,
    applyPoseSolve,
    syncPoseTargetToCurrent,
    setPoseTargetField,
    workspaceVisible,
    workspaceResult,
    workspaceWorldPoints,
    workspaceInfo,
    toggleWorkspace,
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
    targetWorldPosition,
    targetQuaternion,
    targetSupportHalfHeight,
    trajectoryWorldPoints,
    operationLogs,
    solveRuns,
    play,
    pause,
    togglePlay,
    resetSequence,
    seek,
    solvePlan,
    setSpeed,
    enterManual,
    onJointInput,
    onJointDrag,
    resetManualHome,
    onTargetInput,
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
