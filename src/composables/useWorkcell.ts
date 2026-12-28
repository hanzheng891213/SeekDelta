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
  toolDownQuaternion,
  type RobotDefinition,
} from '../domain/robot'
import { useI18n, type MessageKey } from '../i18n/messages'
import {
  validateManualGraspTeaching,
  type ManualGraspTeaching,
} from '../domain/manualGraspTeaching'
import {
  searchBoxGraspCandidates,
  type GraspCandidateSearch,
} from '../simulation/graspStrategies'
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
  planManualJointPath,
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
import { simulate, type SimulationScenario } from '../simulation/simulate'
import {
  classifyEvaluation,
  type CandidateEvaluation,
  type FailureDiagnostics,
  type PartialLastValidPose,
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
  applyPlanEdit,
  copyPlanAsNew,
  createPlanEditorState,
  deriveNewPlanId,
  redoPlanEdit,
  undoPlanEdit,
  validatePlanDraft,
  type PlanEdit,
  type PlanEditorState,
} from '../domain/motionPlanEditor'
import {
  createDefaultProjectConfig,
  createProjectPackage,
  parseProjectPackage,
  projectIndexFromPlanLibrary,
  projectPackageFingerprint,
  serializeProjectPackage,
  ProjectPackageValidationError,
  type ProjectPackage,
  type ProjectPackageIssue,
  type CreateProjectRunRecordInput,
  type ProjectRunResultSummary,
} from '../domain/projectPackage'
import {
  planLocalReplacement,
  type LocalReplacementPreview,
  type LocalReplacementRequest,
} from '../domain/localReplacement'
import { analyzeContinuation, createContinuationWorkingCopy } from '../domain/continuation'
import {
  convertTeachPointToMoveL,
  insertTeachPointsAsMoveJWaypoints,
  nextTeachPointId,
  teachPointFromCopy,
  teachPointFromJog,
  teachPointFromPauseFrame,
  teachPointFromPose,
} from '../domain/teachPoints'
import type { TeachPoint } from '../domain/motionPlan'
import {
  FALL_MOTION_CONFIG,
  appendFallHistory,
  createWorkpieceRuntimeState,
  postureOfQuaternion,
  snapshotForHistory,
  type FallHistoryKind,
  type WorkpieceRuntimeState,
  type WorkpieceStateSnapshot,
} from '../domain/workpieceRuntime'
import {
  buildDiagnosticSample,
  createDiagnosticSession,
  markDiagnosticOnly,
  summarizeReferenceSearch,
  type DiagnosticCollisionRef,
  type DiagnosticJogRecord,
  type DiagnosticReferenceRecord,
  type DiagnosticSessionRecord,
} from '../domain/diagnostic'
import {
  addPlanEntry,
  createPlanLibrary,
  findPlanEntry,
  markPlanEntryPassed,
  markReviewsStale,
  planFingerprint,
  setBaselinePlan,
  setPlanReviewTarget,
  setWorkingPlan,
  type PlanLibraryEntry,
  type PlanLibraryState,
  type PlanReviewRecord,
  type PlanTaskBinding,
  type TaskBindingDiff,
} from '../domain/planLibrary'
import {
  findStableRestCenter,
  getSupportSurfaces,
} from '../simulation/support'
import type { DiagnosticMarkers, SceneRay } from '../rendering/WorkcellScene'
import {
  buildTaskBinding,
  diffTaskBinding,
  gateEvaluationByBinding,
} from '../simulation/planReview'
import {
  assessRestingGrasp,
  classifyMotion,
  detectWorkpieceSupport,
  isOutsideWorld,
  sameSupport,
} from '../simulation/workpieceRuntime'

export type PlaybackSpeed = 0.5 | 1 | 2
export type InteractionSource = 'sequence' | 'manual'
export type RunStateKey = 'ready' | 'running' | 'paused' | 'complete' | 'manual'
export type FeedbackTone = 'idle' | 'success' | 'warning' | 'danger'
export type PlanStateKey = 'ready' | 'planning' | 'settling' | 'stale' | 'error'
export type ReviewBlockedCode = 'no-plan' | 'model-mismatch' | 'busy' | 'settling' | 'dragging'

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
  /** V2.0-2C 四判断：目标有解 / 姿态安全 / 从当前直接移动安全 / 相邻路径可连接。 */
  judgement?: PoseSolveJudgement | null
}

export interface PoseSolveJudgement {
  targetReachable: boolean
  targetPostureSafe: boolean
  directMoveSafe: boolean
  /** null = 未评估（例如无解 / 输入无效） */
  pathConnectable: boolean | null
  goalCollision: string | null
  directBlocker: string | null
}

/** V2.0 中断信息：全部来自候选 / 部分候选记录，不推算任何缺失位置。 */
export interface InterruptionInfo {
  commandId: string | null
  commandIndex: number | null
  frame: number | null
  frames: number | null
  lastSampleIndex: number | null
  lastSampleTime: number | null
  lastValidPose: PartialLastValidPose | null
  nextMissingTime: number | null
  nextMissingStepId: string | null
  failureIndex: number | null
  sampleCount: number
  failureCategory: string | null
  failureReason: string | null
  failureStage: string | null
}

/* -------------------------------------------------------------------------- */
/* V2.0-4 G04 · 手动抓取示教（草稿 / 保存动作 / 校验 / 求解结果）                */
/* -------------------------------------------------------------------------- */

export type ManualGraspPlaceOrigin = 'derived' | 'manual' | 'standard-down'

/** 面板表单的纯文本草稿：保留用户原始输入，解析与校验在 useWorkcell 内完成。 */
export interface ManualGraspFormState {
  label: string
  width: string
  aperture: string
  toolQuaternion: [string, string, string, string]
  graspPosition: [string, string, string]
  approachDir: [string, string, string]
  clearance: string
  placeToolQuaternion: [string, string, string, string]
}

export interface ManualGraspIssueView {
  field: string
  code: string
  message: string
}

export interface ManualGraspValidationView {
  ok: boolean
  issues: ManualGraspIssueView[]
  expectedAperture: number | null
  ruleVersion: string
}

/** 采用自动候选时的原值快照（用于“原值 / 新值”对照）。 */
export interface ManualGraspSeedRecord {
  candidateId: string
  strategy: string
  workpieceId: string | null
  original: {
    width: number
    aperture: number
    toolQuaternion: Quat
    graspPosition: Vec3
    approachDir: Vec3
  }
}

/** “使用标准朝下放置姿态”辅助：原值 → 新值（新值 = toolDown(目标偏航)）。 */
export interface ManualGraspPlaceHelperView {
  targetYawDeg: number
  previous: Quat | null
  applied: Quat
}

/** 保存为抓取动作的稳定记录：ID、原始参数（冻结）与求解痕迹；保存本身不授予许可。 */
export interface ManualGraspActionRecord {
  id: string
  label: string
  robotId: string
  workpieceId: string
  /** 保存时冻结的原始示教参数；后续草稿编辑不会改写。 */
  teaching: ManualGraspTeaching
  savedSeq: number
  seed: ManualGraspSeedRecord | null
  placeOrigin: ManualGraspPlaceOrigin
  placeHelper: ManualGraspPlaceHelperView | null
  commandIds: string[]
  planId: string | null
  lastOutcome: { state: 'passed' | 'failed'; code: string | null } | null
  /** 保存动作本身永远不授予正常执行许可。 */
  permitOnSave: false
}

export type ManualGraspResultState = 'passed' | 'failed' | 'rejected' | 'static-ok'

export interface ManualGraspResultView {
  actionId: string | null
  state: ManualGraspResultState
  phase: 'static' | 'solve'
  generation: string
  validation: string
  permit: boolean
  code: string | null
  detail: string
  commandIds: string[]
  violations: number
  acceptedContacts: number
  ruleVersion: string | null
  planId: string | null
  reviewRecordId: string | null
}

/** 工件相对工具 / 夹爪的绑定参数：q_tool⁻¹ × q_object（两者都在抓取时刻的世界系下）。 */
export interface ManualGraspBindingView {
  workpieceId: string
  source: 'saved' | 'draft'
  objectQuaternion: Quat
  toolQuaternion: Quat | null
  relativeQuaternion: Quat | null
  width: number | null
  aperture: number | null
  expectedAperture: number | null
}

export interface ManualGraspWorkpieceView {
  id: string
  code: string
  name: string
  kind: string
  position: Vec3
  quaternion: Quat
  posture: string
  supportKind: string | null
  supportObjectId: string | null
  supportFace: string | null
  motion: string | null
}

/** 当前自动求解失败时的真实原因（仅展示；来自 CandidateEvaluation，不另行推断）。 */
export interface ManualGraspAutoFailureView {
  code: string
  category: string
  phase: string
  stage: string
  wording: string
  notes: string[]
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

/** 诊断验证进入前的完整工作状态；退出时逐项恢复，隔离副本的任何姿态都不写回。 */
interface DiagnosticEntrySnapshot {
  robotId: string
  state: WorkcellState
  target: TargetFields
  joints: number[]
  source: InteractionSource
  time: number
  sequence: CompiledSequence
  evaluation: CandidateEvaluation | null
  taskPlan: MotionPlan | null
  planError: PlanFailure | null
  planState: PlanStateKey
  planDirty: boolean
  activePlacementCommitted: boolean
  diagnosticReplayActive: boolean
  selectedEventId: string | null
  selectedId: string | null
  visibility: Record<string, boolean>
}

/** 最近一次失败的任务求解输入；诊断参考轨迹只从它出发，不重新猜测需求。 */
interface FailedTaskSnapshot {
  robotId: string
  request: Omit<PlanRequest, 'robot'>
  scenario: SimulationScenario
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
    assetStates: JSON.parse(JSON.stringify(source.assetStates ?? {})) as WorkcellState['assetStates'],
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
  /** V2.0 方案库：基准 / 工作方案 / 规划候选与可复核方案；候选不会自动晋升。 */
  const planLibrary = shallowRef<PlanLibraryState>(createPlanLibrary())
  /** V2.0 历史复核记录：结果过期只标 stale，不删除原评估与轨迹证据。 */
  const reviewRecords = shallowRef<PlanReviewRecord[]>([])
  /** 场景 / 关节 / 配置版本；用于判定旧复核结果过期。 */
  const sceneRevision = ref(0)
  /** V2.0-1 诊断验证会话（隔离副本）；null = 未进入。 */
  const diagnosticSession = shallowRef<DiagnosticSessionRecord | null>(null)
  const diagnosticPaused = shallowRef<DiagnosticJogRecord | null>(null)
  const diagnosticHighlightIds = ref<string[]>([])
  const diagnosticReferenceRunning = ref(false)
  const lastFailedTask = shallowRef<FailedTaskSnapshot | null>(null)
  /** V2.0-3 方案编辑会话（另建副本）；null = 未编辑。 */
  const planEditor = shallowRef<PlanEditorState | null>(null)
  const selectedEditorCommandId = ref<string | null>(null)
  const planEditorError = ref<string | null>(null)
  /** V2.0-4 示教点（存于当前编辑草案 plan.teachPoints；稳定 ID）。 */
  const teachPoints = computed<TeachPoint[]>(() => planEditor.value?.plan.teachPoints ?? [])
  const selectedTeachPointId = ref<string | null>(null)
  const teachPointError = ref<string | null>(null)
  /** V2.0-5 B 局部替换：预览 / 待确认请求 / 错误。 */
  const localReplacementPreview = shallowRef<LocalReplacementPreview | null>(null)
  const localReplacementError = ref<string | null>(null)
  let pendingLocalReplacement: LocalReplacementRequest | null = null
  /** V2.0-5 A 部分轨迹续教：可用性分析（随评估 / 方案变化）+ 操作消息。 */
  const continuationMessage = ref<string | null>(null)
  const continuationAnalysis = computed(() => {
    const plan = taskPlan.value ?? reviewPlan.value ?? reviewPlanEntry.value?.plan ?? null
    return analyzeContinuation(evaluation.value, plan)
  })
  /** V2.0-4 三维示教点标记：世界坐标 = 机器人基座 + 位姿 / FK TCP；显隐与选中状态跟随面板。 */
  const teachPointMarkers = computed(() => {
    const base = cell.value.robotBase
    const list: Array<{ id: string; position: [number, number, number]; selected: boolean }> = []
    for (const point of teachPoints.value) {
      if (!point.visible) continue
      let position: [number, number, number] | null = null
      if (point.pose) {
        position = [base[0] + point.pose.position[0], base[1] + point.pose.position[1], base[2] + point.pose.position[2]]
      } else if (point.joints) {
        const tcp = forwardKinematics(robot.value, point.joints).tcp.position
        position = [base[0] + tcp[0], base[1] + tcp[1], base[2] + tcp[2]]
      }
      if (position) list.push({ id: point.id, position, selected: point.id === selectedTeachPointId.value })
    }
    return list
  })
  const selectedEventId = ref<string | null>(null)
  const diagnosticReplayActive = ref(false)
  /** 自动任务求解开关：默认关闭；开启后每次自动触发都作为 trigger='auto' 的记录。 */
  const autoSolveEnabled = ref(false)
  /** “位姿求解”独立输入与结果（不是任务求解）。 */
  const poseTarget = reactive<PoseSolveTargetFields>({ x: 0, y: 0, z: 0, rx: 0, ry: 0, rz: 0 })
  const poseSolveResult = shallowRef<PoseSolveOutcome | null>(null)
  /** V2.0-2C 三维预览：黄色目标坐标轴实时跟随位姿输入；求解后可切换半透明候选姿态。 */
  const showPoseCandidate = ref(true)
  const posePreview = computed(() => {
    const base = cell.value.robotBase
    const rotation = new Quaternion().setFromEuler(
      new Euler(degToRad(poseTarget.rx), degToRad(poseTarget.ry), degToRad(poseTarget.rz), 'XYZ'),
    )
    const target = {
      position: [base[0] + poseTarget.x, base[1] + poseTarget.y, base[2] + poseTarget.z] as [number, number, number],
      quaternion: [rotation.x, rotation.y, rotation.z, rotation.w] as [number, number, number, number],
    }
    const outcome = poseSolveResult.value
    let candidate: typeof target | null = null
    if (
      showPoseCandidate.value &&
      outcome?.joints &&
      (outcome.status === 'solved' || outcome.status === 'collision-blocked')
    ) {
      const tcp = forwardKinematics(robot.value, outcome.joints).tcp
      candidate = {
        position: [base[0] + tcp.position[0], base[1] + tcp.position[1], base[2] + tcp.position[2]],
        quaternion: [tcp.quaternion[0], tcp.quaternion[1], tcp.quaternion[2], tcp.quaternion[3]],
      }
    }
    return { target, candidate }
  })
  function togglePoseCandidate(): void {
    showPoseCandidate.value = !showPoseCandidate.value
  }

  /* ------------------------------------------------------------------ */
  /* V2.0-4 G04 · 手动抓取示教：草稿 / 保存动作 / 校验 / 真实求解与复核       */
  /* ------------------------------------------------------------------ */

  const manualGraspDraft = reactive<ManualGraspFormState>({
    label: t('grasp.defaultLabel'),
    width: '',
    aperture: '',
    toolQuaternion: ['', '', '', ''],
    graspPosition: ['', '', ''],
    approachDir: ['0', '1', '0'],
    clearance: '',
    placeToolQuaternion: ['', '', '', ''],
  })
  const manualGraspActions = shallowRef<ManualGraspActionRecord[]>([])
  const manualGraspActiveActionId = ref<string | null>(null)
  const manualGraspSeed = shallowRef<ManualGraspSeedRecord | null>(null)
  const manualGraspPlaceHelper = shallowRef<ManualGraspPlaceHelperView | null>(null)
  const manualGraspValidation = shallowRef<ManualGraspValidationView | null>(null)
  const manualGraspStaticResult = shallowRef<ManualGraspResultView | null>(null)
  const manualGraspMessage = ref<string | null>(null)
  /** 最近一次真实求解（manualGraspOnly）对应的动作 ID；仅用于把评估结果归因到手动动作。 */
  const manualGraspEvaluatedActionId = ref<string | null>(null)
  let manualGraspSeq = 0

  function manualGraspFieldNumber(text: string | undefined): number {
    const trimmed = String(text ?? '').trim()
    if (trimmed === '') return Number.NaN
    return Number(trimmed)
  }

  function manualGraspNumberText(value: number): string {
    if (!Number.isFinite(value)) return ''
    return String(Number(value.toFixed(12)))
  }

  function manualGraspQuatText(value: Quat): [string, string, string, string] {
    return [
      manualGraspNumberText(value[0]),
      manualGraspNumberText(value[1]),
      manualGraspNumberText(value[2]),
      manualGraspNumberText(value[3]),
    ]
  }

  function manualGraspVec3Text(value: Vec3): [string, string, string] {
    return [
      manualGraspNumberText(value[0]),
      manualGraspNumberText(value[1]),
      manualGraspNumberText(value[2]),
    ]
  }

  function manualGraspQuatUsable(value: Quat | undefined): value is Quat {
    if (!value || value.length !== 4) return false
    if (!value.every((item) => Number.isFinite(item))) return false
    return Math.abs(Math.hypot(value[0], value[1], value[2], value[3]) - 1) <= 0.01
  }

  function cloneManualGraspTeaching(teaching: ManualGraspTeaching): ManualGraspTeaching {
    return {
      ...teaching,
      toolQuaternion: [...teaching.toolQuaternion] as Quat,
      ...(teaching.graspPosition ? { graspPosition: [...teaching.graspPosition] as Vec3 } : {}),
      ...(teaching.approachDir ? { approachDir: [...teaching.approachDir] as Vec3 } : {}),
      ...(teaching.placeToolQuaternion
        ? { placeToolQuaternion: [...teaching.placeToolQuaternion] as Quat }
        : {}),
    }
  }

  function manualGraspNumberEqual(a: number | undefined, b: number | undefined): boolean {
    if (a === undefined || b === undefined) return a === b
    if (!Number.isFinite(a) || !Number.isFinite(b)) return Number.isNaN(a) && Number.isNaN(b)
    return Math.abs(a - b) <= 1e-9
  }

  function manualGraspNumbersEqual(
    a: readonly number[] | undefined,
    b: readonly number[] | undefined,
  ): boolean {
    if (!a || !b) return a === b
    return a.length === b.length && a.every((value, index) => manualGraspNumberEqual(value, b[index]))
  }

  /** 草稿解析值是否与已保存动作的冻结原始参数逐项一致（id 除外；id 由保存动作决定）。 */
  function manualGraspTeachingMatches(a: ManualGraspTeaching, b: ManualGraspTeaching): boolean {
    return (
      a.label === b.label &&
      manualGraspNumberEqual(a.width, b.width) &&
      manualGraspNumberEqual(a.aperture, b.aperture) &&
      manualGraspNumbersEqual(a.toolQuaternion, b.toolQuaternion) &&
      manualGraspNumbersEqual(a.graspPosition, b.graspPosition) &&
      manualGraspNumbersEqual(a.approachDir, b.approachDir) &&
      manualGraspNumberEqual(a.clearance, b.clearance) &&
      manualGraspNumbersEqual(a.placeToolQuaternion, b.placeToolQuaternion)
    )
  }

  /**
   * 读取草稿并执行“静态”校验：域名校验（宽度 / 开度 / 四元数 / 方向 / 间隙）+
   * 面板补充的 graspPosition 有限性与放置工具四元数归一化检查。
   * 这里不运行 IK / 碰撞 / 接近 / 脱离，也不产生任何许可。
   */
  function readManualGraspDraft(): { teaching: ManualGraspTeaching; validation: ManualGraspValidationView } {
    const fields = manualGraspDraft
    const width = manualGraspFieldNumber(fields.width)
    const aperture = manualGraspFieldNumber(fields.aperture)
    const toolQuaternion = fields.toolQuaternion.map(manualGraspFieldNumber) as Quat
    const posTexts = fields.graspPosition
    const graspPosition = posTexts.some((text) => String(text ?? '').trim() !== '')
      ? (posTexts.map(manualGraspFieldNumber) as Vec3)
      : undefined
    const dirTexts = fields.approachDir
    const approachDir = dirTexts.some((text) => String(text ?? '').trim() !== '')
      ? (dirTexts.map(manualGraspFieldNumber) as Vec3)
      : undefined
    const clearanceText = String(fields.clearance ?? '').trim()
    const clearance = clearanceText === '' ? undefined : Number(clearanceText)
    const placeTexts = fields.placeToolQuaternion
    const placeToolQuaternion = placeTexts.some((text) => String(text ?? '').trim() !== '')
      ? (placeTexts.map(manualGraspFieldNumber) as Quat)
      : undefined
    const label = String(fields.label ?? '').trim() || t('grasp.defaultLabel')
    const teaching: ManualGraspTeaching = {
      id: manualGraspActiveActionId.value ?? 'manual-grasp-draft',
      label,
      width,
      aperture,
      toolQuaternion,
      ...(graspPosition !== undefined ? { graspPosition } : {}),
      ...(approachDir !== undefined ? { approachDir } : {}),
      ...(clearance !== undefined ? { clearance } : {}),
      ...(placeToolQuaternion !== undefined ? { placeToolQuaternion } : {}),
    }
    const base = validateManualGraspTeaching(robot.value, teaching)
    const issues: ManualGraspIssueView[] = base.issues.map((item) => ({
      field: item.field,
      code: item.code,
      message: item.message,
    }))
    if (graspPosition !== undefined && !graspPosition.every((value) => Number.isFinite(value))) {
      issues.push({
        field: 'graspPosition',
        code: 'grasp-position-invalid',
        message: t('grasp.issue.graspPosition'),
      })
    }
    if (placeToolQuaternion !== undefined) {
      const finite = placeToolQuaternion.every((value) => Number.isFinite(value))
      const norm = Math.hypot(
        placeToolQuaternion[0],
        placeToolQuaternion[1],
        placeToolQuaternion[2],
        placeToolQuaternion[3],
      )
      if (!finite || Math.abs(norm - 1) > 0.01) {
        issues.push({
          field: 'placeToolQuaternion',
          code: 'place-quaternion-invalid',
          message: t('grasp.issue.placeQuaternion'),
        })
      }
    }
    return {
      teaching,
      validation: {
        ok: issues.length === 0,
        issues,
        expectedAperture: base.expectedAperture,
        ruleVersion: base.ruleVersion,
      },
    }
  }

  const manualGraspDraftCheck = computed(() => readManualGraspDraft())
  const manualGraspAutoSearch = computed<GraspCandidateSearch | null>(() => {
    const asset = activeWorkpiece.value
    if (!asset) return null
    return searchBoxGraspCandidates({ robot: robot.value, active: asset })
  })
  /** 当前自动求解失败的真实原因（手动示教求解结果不在此展示）。 */
  const manualGraspAutoFailure = computed<ManualGraspAutoFailureView | null>(() => {
    if (manualGraspEvaluatedActionId.value) return null
    const failure = evaluation.value?.candidate.failure ?? null
    if (!failure) return null
    return {
      code: failure.reason,
      category: failure.category,
      phase: failure.phase,
      stage: failure.stage,
      wording: failure.wording,
      notes: failure.notes.slice(0, 6),
    }
  })
  const manualGraspWorkpiece = computed<ManualGraspWorkpieceView | null>(() => {
    const asset = activeWorkpiece.value
    if (!asset) return null
    const runtime = state.assetStates?.[asset.id] ?? null
    const posture =
      runtime && runtime.posture !== 'unknown' ? runtime.posture : postureOfQuaternion(asset.quaternion)
    return {
      id: asset.id,
      code: asset.code,
      name: t(`assets.workpiece.${asset.kind}.name` as MessageKey),
      kind: asset.kind,
      position: [...asset.position] as Vec3,
      quaternion: [...asset.quaternion] as Quat,
      posture,
      supportKind: runtime?.support?.kind ?? null,
      supportObjectId: runtime?.support?.objectId ?? null,
      supportFace: runtime?.support?.contactFace ?? null,
      motion: runtime?.motion ?? null,
    }
  })
  const manualGraspActiveAction = computed<ManualGraspActionRecord | null>(() => {
    const id = manualGraspActiveActionId.value
    return id ? manualGraspActions.value.find((item) => item.id === id) ?? null : null
  })
  const manualGraspActiveTargetMatches = computed(() => {
    const action = manualGraspActiveAction.value
    const asset = activeWorkpiece.value
    return Boolean(
      action && asset && action.robotId === robot.value.id && action.workpieceId === asset.id,
    )
  })
  /** 草稿与已保存动作的原始参数一致、静态有效且机器人 / 工件匹配时，才视为“生效”。 */
  const manualGraspDraftMatchesActive = computed(() => {
    const action = manualGraspActiveAction.value
    if (!action || !manualGraspActiveTargetMatches.value) return false
    const check = manualGraspDraftCheck.value
    return check.validation.ok && manualGraspTeachingMatches(check.teaching, action.teaching)
  })
  const manualGraspExpectedAperture = computed<number | null>(
    () => manualGraspDraftCheck.value.validation.expectedAperture,
  )
  const manualGraspEffective = computed<ManualGraspTeaching | null>(() =>
    manualGraspDraftMatchesActive.value ? manualGraspActiveAction.value?.teaching ?? null : null,
  )
  const manualGraspEffectiveId = computed(() => manualGraspEffective.value?.id ?? null)
  /** 进入 buildPlanRequest 的手动示教字段（仅生效动作；始终 manualGraspOnly）。 */
  const manualGraspRequestFields = computed<Pick<PlanRequest, 'manualGrasp' | 'manualGraspOnly'>>(() => {
    const teaching = manualGraspEffective.value
    if (!teaching) return {}
    return { manualGrasp: cloneManualGraspTeaching(teaching), manualGraspOnly: true }
  })
  const manualGraspBinding = computed<ManualGraspBindingView | null>(() => {
    const asset = activeWorkpiece.value
    if (!asset) return null
    const effective = manualGraspEffective.value
    const check = manualGraspDraftCheck.value
    const teaching = effective ?? check.teaching
    const toolQuaternion = effective
      ? effective.toolQuaternion
      : manualGraspQuatUsable(check.teaching.toolQuaternion)
        ? check.teaching.toolQuaternion
        : null
    const objectQuaternion = [...asset.quaternion] as Quat
    let relativeQuaternion: Quat | null = null
    if (toolQuaternion) {
      relativeQuaternion = quatToTuple(
        quatFromTuple(toolQuaternion).invert().multiply(quatFromTuple(objectQuaternion)),
      )
    }
    return {
      workpieceId: asset.id,
      source: effective ? 'saved' : 'draft',
      objectQuaternion,
      toolQuaternion: toolQuaternion ? ([...toolQuaternion] as Quat) : null,
      relativeQuaternion,
      width: Number.isFinite(teaching.width) ? teaching.width : null,
      aperture: Number.isFinite(teaching.aperture) ? teaching.aperture : null,
      expectedAperture: check.validation.expectedAperture,
    }
  })
  /** 标准朝下放置姿态：与规划器默认 tool-down 放置一致（toolDown(目标偏航)）。 */
  const manualGraspStandardPlace = computed(() => {
    const yawDeg = target.yawDeg
    return {
      targetYawDeg: yawDeg,
      quaternion: toolDownQuaternion(degToRad(yawDeg)) as Quat,
    }
  })
  /** 未覆盖放置工具姿态时，规划器将按 targetQ × qObjectPick⁻¹ × qToolPick 推导的默认值。 */
  const manualGraspDerivedPlace = computed<Quat | null>(() => {
    const asset = activeWorkpiece.value
    const check = manualGraspDraftCheck.value
    if (!asset || !manualGraspQuatUsable(check.teaching.toolQuaternion)) return null
    const pose = getTargetWorldPose([target.x, target.y, target.z], target.yawDeg, cell.value)
    return quatToTuple(
      quatFromTuple(pose.quaternion)
        .multiply(quatFromTuple([...asset.quaternion] as Quat).invert())
        .multiply(quatFromTuple(check.teaching.toolQuaternion)),
    )
  })

  function manualGraspRejectedResult(
    code: string,
    detail: string,
    ruleVersion: string | null,
    actionId: string | null = null,
  ): ManualGraspResultView {
    return {
      actionId,
      state: 'rejected',
      phase: 'static',
      generation: 'none',
      validation: 'not-validated',
      permit: false,
      code,
      detail,
      commandIds: [],
      violations: 0,
      acceptedContacts: 0,
      ruleVersion,
      planId: null,
      reviewRecordId: null,
    }
  }

  /** 草稿被修改：清除旧校验 / 静态结果；若已有手动结果在当前草案下不再成立，则旧评估立即过期。 */
  function manualGraspDraftChanged(): void {
    manualGraspValidation.value = null
    manualGraspStaticResult.value = null
    const action = manualGraspActiveAction.value
    if (action && (evaluation.value !== null || planState.value === 'ready' || planState.value === 'error')) {
      // 修改草稿可能改变 manualGraspEffective：旧轨迹 / 旧许可不得继续显示为当前结果。
      markPlanStale(cloneJoints(currentJoints.value))
    }
  }

  function setManualGraspField(path: string, value: string): void {
    const text = value === null || value === undefined ? '' : String(value)
    const parts = path.split('.')
    const root = parts[0]
    if (parts.length === 1) {
      if (root === 'label' || root === 'width' || root === 'aperture' || root === 'clearance') {
        manualGraspDraft[root] = text
      } else {
        return
      }
    } else {
      const index = Number(parts[1])
      if (!Number.isInteger(index)) return
      if (root === 'toolQuaternion' || root === 'placeToolQuaternion') {
        if (index < 0 || index > 3) return
        manualGraspDraft[root][index] = text
      } else if (root === 'graspPosition' || root === 'approachDir') {
        if (index < 0 || index > 2) return
        manualGraspDraft[root][index] = text
      } else {
        return
      }
    }
    if (root === 'placeToolQuaternion') manualGraspPlaceHelper.value = null
    manualGraspDraftChanged()
    manualGraspMessage.value = null
  }

  function seedManualGraspFromCandidate(candidateId?: string): boolean {
    const search = manualGraspAutoSearch.value
    if (!search) {
      manualGraspMessage.value = t('grasp.message.noWorkpiece')
      return false
    }
    const candidate = candidateId
      ? search.candidates.find((item) => item.id === candidateId)
      : search.candidates[0]
    if (!candidate) {
      manualGraspMessage.value = t('grasp.message.noCandidate')
      return false
    }
    manualGraspDraft.width = manualGraspNumberText(candidate.width)
    manualGraspDraft.aperture = manualGraspNumberText(candidate.aperture)
    manualGraspDraft.toolQuaternion = manualGraspQuatText(candidate.toolQuaternion)
    manualGraspDraft.graspPosition = manualGraspVec3Text(candidate.graspPosition)
    manualGraspDraft.approachDir = manualGraspVec3Text(candidate.approachDir)
    manualGraspDraft.clearance = ''
    manualGraspSeed.value = {
      candidateId: candidate.id,
      strategy: candidate.strategy,
      workpieceId: state.activeWorkpieceId ?? null,
      original: {
        width: candidate.width,
        aperture: candidate.aperture,
        toolQuaternion: [...candidate.toolQuaternion] as Quat,
        graspPosition: [...candidate.graspPosition] as Vec3,
        approachDir: [...candidate.approachDir] as Vec3,
      },
    }
    manualGraspDraftChanged()
    manualGraspMessage.value = t('grasp.message.seeded', { id: candidate.id })
    return true
  }

  /** “使用标准朝下放置姿态”：填入 toolDown(目标偏航)，并记录原值 / 新值供追溯。 */
  function applyManualGraspStandardPlacePose(): void {
    const standard = manualGraspStandardPlace.value
    const before = readManualGraspDraft().teaching.placeToolQuaternion
    const previous = before && manualGraspQuatUsable(before) ? ([...before] as Quat) : null
    const applied = [...standard.quaternion] as Quat
    manualGraspDraft.placeToolQuaternion = manualGraspQuatText(applied)
    manualGraspPlaceHelper.value = {
      targetYawDeg: standard.targetYawDeg,
      previous,
      applied,
    }
    manualGraspDraftChanged()
    manualGraspMessage.value = t('grasp.message.standardPlaceApplied')
  }

  /** 清除放置工具姿态覆盖：回到规划器按公式推导。 */
  function clearManualGraspPlaceOverride(): void {
    manualGraspDraft.placeToolQuaternion = ['', '', '', '']
    manualGraspPlaceHelper.value = null
    manualGraspDraftChanged()
    manualGraspMessage.value = t('grasp.message.placeCleared')
  }

  function manualGraspPlaceOrigin(): ManualGraspPlaceOrigin {
    const check = manualGraspDraftCheck.value
    const place = check.teaching.placeToolQuaternion
    const helper = manualGraspPlaceHelper.value
    if (place && helper && manualGraspNumbersEqual(place, helper.applied)) return 'standard-down'
    if (place) return 'manual'
    return 'derived'
  }

  /** “验证抓取姿态”：只做静态输入校验（不运行规划，不产生许可）。 */
  function validateManualGraspDraft(): ManualGraspValidationView {
    const check = readManualGraspDraft()
    manualGraspValidation.value = check.validation
    if (check.validation.ok) {
      manualGraspStaticResult.value = {
        actionId: manualGraspEffective.value?.id ?? null,
        state: 'static-ok',
        phase: 'static',
        generation: 'none',
        validation: 'not-validated',
        permit: false,
        code: null,
        detail: t('grasp.result.staticOkDetail'),
        commandIds: [],
        violations: 0,
        acceptedContacts: 0,
        ruleVersion: check.validation.ruleVersion,
        planId: null,
        reviewRecordId: null,
      }
      manualGraspMessage.value = t('grasp.message.staticOk')
    } else {
      manualGraspStaticResult.value = manualGraspRejectedResult(
        check.validation.issues[0].code,
        check.validation.issues.map((item) => `${item.field}: ${item.message}`).join('；'),
        check.validation.ruleVersion,
        manualGraspActiveActionId.value,
      )
      manualGraspMessage.value = t('grasp.message.staticFailed', {
        count: check.validation.issues.length,
      })
    }
    return check.validation
  }

  /**
   * “保存为抓取动作”：校验通过才写入动作库，冻结原始参数并分配稳定 ID。
   * 保存使旧评估过期；不求解、不授予任何许可。
   */
  function saveManualGraspAction(): ManualGraspActionRecord | null {
    const check = readManualGraspDraft()
    manualGraspValidation.value = check.validation
    if (!check.validation.ok) {
      manualGraspStaticResult.value = manualGraspRejectedResult(
        check.validation.issues[0].code,
        check.validation.issues.map((item) => `${item.field}: ${item.message}`).join('；'),
        check.validation.ruleVersion,
        manualGraspActiveActionId.value,
      )
      manualGraspMessage.value = t('grasp.message.saveBlocked', {
        count: check.validation.issues.length,
      })
      return null
    }
    const asset = activeWorkpiece.value
    if (!asset) {
      manualGraspMessage.value = t('grasp.message.noWorkpiece')
      return null
    }
    const active = manualGraspActiveAction.value
    if (active && manualGraspDraftMatchesActive.value) {
      manualGraspMessage.value = t('grasp.message.alreadySaved', { id: active.id })
      return active
    }
    manualGraspSeq += 1
    const id = `manual-grasp-${manualGraspSeq}`
    const teaching = cloneManualGraspTeaching({ ...check.teaching, id, label: check.teaching.label ?? id })
    const seed = manualGraspSeed.value
    const helper = manualGraspPlaceHelper.value
    const record: ManualGraspActionRecord = {
      id,
      label: teaching.label ?? id,
      robotId: robot.value.id,
      workpieceId: asset.id,
      teaching,
      savedSeq: manualGraspSeq,
      seed:
        seed && seed.workpieceId === (state.activeWorkpieceId ?? null)
          ? {
              ...seed,
              original: {
                ...seed.original,
                toolQuaternion: [...seed.original.toolQuaternion] as Quat,
                graspPosition: [...seed.original.graspPosition] as Vec3,
                approachDir: [...seed.original.approachDir] as Vec3,
              },
            }
          : null,
      placeOrigin: manualGraspPlaceOrigin(),
      placeHelper: helper
        ? {
            targetYawDeg: helper.targetYawDeg,
            previous: helper.previous ? ([...helper.previous] as Quat) : null,
            applied: [...helper.applied] as Quat,
          }
        : null,
      commandIds: [],
      planId: null,
      lastOutcome: null,
      permitOnSave: false,
    }
    manualGraspActions.value = [...manualGraspActions.value, record]
    manualGraspActiveActionId.value = id
    manualGraspStaticResult.value = null
    // 新保存的动作立即成为生效的 manualGrasp 输入：旧自动 / 旧手动评估过期。
    markPlanStale(cloneJoints(currentJoints.value))
    manualGraspMessage.value = t('grasp.message.saved', { id })
    return record
  }

  /** 采用历史已保存动作：把冻结的原始参数回填草稿并设为当前动作（仍需重新验证）。 */
  function selectManualGraspAction(id: string): boolean {
    const record = manualGraspActions.value.find((item) => item.id === id)
    if (!record) return false
    manualGraspActiveActionId.value = record.id
    manualGraspDraft.label = record.teaching.label ?? t('grasp.defaultLabel')
    manualGraspDraft.width = manualGraspNumberText(record.teaching.width)
    manualGraspDraft.aperture = manualGraspNumberText(record.teaching.aperture)
    manualGraspDraft.toolQuaternion = manualGraspQuatText(record.teaching.toolQuaternion)
    manualGraspDraft.graspPosition = record.teaching.graspPosition
      ? manualGraspVec3Text(record.teaching.graspPosition)
      : ['', '', '']
    manualGraspDraft.approachDir = record.teaching.approachDir
      ? manualGraspVec3Text(record.teaching.approachDir)
      : ['', '', '']
    manualGraspDraft.clearance =
      record.teaching.clearance === undefined ? '' : manualGraspNumberText(record.teaching.clearance)
    manualGraspDraft.placeToolQuaternion = record.teaching.placeToolQuaternion
      ? manualGraspQuatText(record.teaching.placeToolQuaternion)
      : ['', '', '', '']
    manualGraspSeed.value = record.seed
      ? {
          ...record.seed,
          original: {
            ...record.seed.original,
            toolQuaternion: [...record.seed.original.toolQuaternion] as Quat,
            graspPosition: [...record.seed.original.graspPosition] as Vec3,
            approachDir: [...record.seed.original.approachDir] as Vec3,
          },
        }
      : null
    manualGraspPlaceHelper.value = record.placeHelper
      ? {
          targetYawDeg: record.placeHelper.targetYawDeg,
          previous: record.placeHelper.previous
            ? ([...record.placeHelper.previous] as Quat)
            : null,
          applied: [...record.placeHelper.applied] as Quat,
        }
      : null
    manualGraspValidation.value = null
    manualGraspStaticResult.value = null
    if (evaluation.value !== null || planState.value === 'ready' || planState.value === 'error') {
      markPlanStale(cloneJoints(currentJoints.value))
    }
    manualGraspMessage.value = manualGraspActiveTargetMatches.value
      ? t('grasp.message.selected', { id: record.id })
      : t('grasp.message.targetMismatch', { id: record.id })
    return true
  }

  /** 停用当前手动动作（历史保留）；当前求解回退到自动标准 / 有限候选。 */
  function deactivateManualGraspAction(): void {
    if (manualGraspActiveActionId.value === null) return
    manualGraspActiveActionId.value = null
    manualGraspValidation.value = null
    manualGraspStaticResult.value = null
    manualGraspPlaceHelper.value = null
    if (evaluation.value !== null || planState.value === 'ready' || planState.value === 'error') {
      markPlanStale(cloneJoints(currentJoints.value))
    }
    manualGraspMessage.value = t('grasp.message.deactivated')
  }

  /**
   * “验证接近与脱离并复核”：先做静态校验，再要求草稿与已保存动作一致，
   * 最后以 manualGraspOnly 触发真实 Worker 规划 + 统一 simulate 验证。
   * 静态失败 / 未保存 / 目标不匹配时明确拒绝，不启动规划，也不产生许可。
   */
  function verifyManualGrasp(): void {
    if (isSettling.value || planState.value === 'planning') {
      manualGraspMessage.value = t('grasp.message.busy')
      return
    }
    if (!activeWorkpiece.value) {
      manualGraspValidation.value = null
      manualGraspStaticResult.value = manualGraspRejectedResult(
        'no-active-workpiece',
        t('grasp.message.noWorkpiece'),
        null,
      )
      manualGraspMessage.value = t('grasp.message.noWorkpiece')
      return
    }
    const check = readManualGraspDraft()
    manualGraspValidation.value = check.validation
    if (!check.validation.ok) {
      manualGraspStaticResult.value = manualGraspRejectedResult(
        check.validation.issues[0].code,
        check.validation.issues.map((item) => `${item.field}: ${item.message}`).join('；'),
        check.validation.ruleVersion,
        manualGraspActiveActionId.value,
      )
      manualGraspMessage.value = t('grasp.message.verifyBlockedStatic', {
        count: check.validation.issues.length,
      })
      return
    }
    const action = manualGraspActiveAction.value
    if (!action) {
      manualGraspStaticResult.value = manualGraspRejectedResult(
        'no-saved-action',
        t('grasp.message.verifyNeedsSaved'),
        check.validation.ruleVersion,
      )
      manualGraspMessage.value = t('grasp.message.verifyNeedsSaved')
      return
    }
    if (!manualGraspActiveTargetMatches.value) {
      const detail = t('grasp.message.verifyMismatch', { id: action.id })
      manualGraspStaticResult.value = manualGraspRejectedResult(
        'action-target-mismatch',
        detail,
        check.validation.ruleVersion,
        action.id,
      )
      manualGraspMessage.value = detail
      return
    }
    if (!manualGraspDraftMatchesActive.value) {
      const detail = t('grasp.message.verifyDirty', { id: action.id })
      manualGraspStaticResult.value = manualGraspRejectedResult(
        'draft-unsaved',
        detail,
        check.validation.ruleVersion,
        action.id,
      )
      manualGraspMessage.value = detail
      return
    }
    manualGraspStaticResult.value = null
    manualGraspMessage.value = t('grasp.message.verifyStarted', { id: action.id })
    if (isPlaying.value) pausePlayback()
    const start = cloneJoints(source.value === 'manual' ? manualJoints.value : currentJoints.value)
    recordOperation('task.solve', robot.value.id, { trigger: 'manual' })
    scheduleReplan(start, 'manual')
  }

  // 机器人或活动工件改变：候选原值 / 标准放置辅助 / 静态校验不再对应当前工件。
  watch(
    () => [robotId.value, state.activeWorkpieceId] as const,
    () => {
      manualGraspSeed.value = null
      manualGraspPlaceHelper.value = null
      manualGraspValidation.value = null
      manualGraspStaticResult.value = null
    },
  )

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
  const diagnosticJobs = createMotionJobRunner()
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
  let librarySeq = 0
  let reviewSeq = 0
  let reviewEpoch = 0
  let diagnosticSeq = 0
  let diagnosticEpoch = 0
  let diagnosticEntrySnapshot: DiagnosticEntrySnapshot | null = null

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

  /** 当前场景（不含机器人对象；机器人单独取 robot.value）的纯数据快照。 */
  function currentSimulationScenario(): SimulationScenario {
    const pose = getTargetWorldPose([target.x, target.y, target.z], target.yawDeg, cell.value)
    return {
      cell: cell.value,
      workpieces: snapshotAssets(state.workpieces),
      obstacles: snapshotAssets(state.obstacles),
      activeWorkpieceId: state.activeWorkpieceId ?? '',
      target: { position: [...pose.position] as Vec3, quaternion: [...pose.quaternion] as Quat },
    }
  }

  function planOrigin(source: MotionPlan['source']): PlanLibraryEntry['origin'] {
    return source === 'auto-planner' || source === 'manual' || source === 'imported' || source === 'diagnostic-fixture'
      ? (source === 'diagnostic-fixture' ? 'diagnostic' : source)
      : 'unknown'
  }

  /** 场景、关节或配置变化：版本号 +1，把旧复核记录标为 stale（不删除），并使迟到结果失效。 */
  function invalidateSceneReviews(): void {
    sceneRevision.value += 1
    reviewEpoch += 1
    // 手动抓取结果的归因随场景 / 配置失效；旧评估不得再显示为当前手动求解结果。
    manualGraspEvaluatedActionId.value = null
    reviewRecords.value = markReviewsStale(
      reviewRecords.value,
      sceneRevision.value,
      '场景、关节或配置已改变，该结果已过期',
    )
    invalidateAssessment('场景、关节或配置已改变，旧抓取评估已过期')
  }

  function recordPlanReview(
    plan: MotionPlan,
    evaluation: CandidateEvaluation,
    mismatch: TaskBindingDiff | null,
    trigger: PlanReviewRecord['trigger'],
    taskBinding: PlanTaskBinding | null,
  ): PlanReviewRecord {
    reviewSeq += 1
    const record: PlanReviewRecord = {
      id: `RV-${String(reviewSeq).padStart(4, '0')}`,
      planId: plan.id,
      planLabel: plan.name,
      planSource: plan.source,
      planFingerprint: planFingerprint(plan),
      evaluation,
      taskBinding,
      mismatch,
      sceneRevision: sceneRevision.value,
      trigger,
      stale: false,
      staleReason: null,
      computedAtSeq: reviewSeq,
      note: null,
    }
    reviewRecords.value = [...reviewRecords.value, record].slice(-60)
    return record
  }

  /** 规划得到的新方案只作为候选进入方案库；不自动成为基准或工作方案。 */
  function registerPlannedPlan(plan: MotionPlan, evaluation: CandidateEvaluation): void {
    librarySeq += 1
    const binding = buildTaskBinding(robot.value, currentSimulationScenario())
    const passed = evaluation.permit.normalExecution
    planLibrary.value = addPlanEntry(planLibrary.value, {
      id: plan.id,
      plan,
      parentId: null,
      origin: planOrigin(plan.source),
      note: '任务求解候选',
      taskBinding: binding,
      createdSeq: librarySeq,
      passed,
      passedSeq: passed ? librarySeq : null,
    })
    planLibrary.value = setPlanReviewTarget(planLibrary.value, plan.id)
    retainedPlan.value = plan
    recordPlanReview(plan, evaluation, null, 'solve', binding)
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
      'workpiece-not-stable': 'workpiece-not-stable',
      'workpiece-out-of-bounds': 'workpiece-out-of-bounds',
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
    if (current?.candidate.generation === 'partial') {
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

  /** V2.0-2A 活动工件运行状态：运动 / 支撑 / 姿态 / 抓取评估 / 历史事件。 */
  const activeWorkpieceRuntime = computed<WorkpieceRuntimeState | null>(() => {
    const asset = activeWorkpiece.value
    if (!asset) return null
    return state.assetStates?.[asset.id] ?? null
  })
  const assetRuntimeStates = computed<Record<string, WorkpieceRuntimeState>>(() => state.assetStates ?? {})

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
    if (diagnosticHighlightIds.value.length > 0) return [...diagnosticHighlightIds.value]
    const event = selectedEvent.value
    if (!event) return []
    return [event.source, event.targetId].filter((id): id is string => typeof id === 'string' && id.length > 0)
  })

  /** V2.0：部分候选 / 无候选的中断事实（指令、帧、最后样本、首个缺失时间、原因）。 */
  const interruptionInfo = computed<InterruptionInfo | null>(() => {
    const current = evaluation.value
    if (!current) return null
    const candidate = current.candidate
    if (candidate.generation === 'complete') return null
    const inter = candidate.interruption ?? null
    const partial = candidate.partial
    const failure = candidate.failure
    return {
      commandId: inter?.commandId ?? partial?.nextMissingStepId ?? failure?.stage ?? null,
      commandIndex: inter?.commandIndex ?? null,
      frame: inter?.frame ?? null,
      frames: inter?.frames ?? null,
      lastSampleIndex: partial?.lastValidPose?.sampleIndex ?? null,
      lastSampleTime: partial?.lastValidPose?.time ?? null,
      lastValidPose: partial?.lastValidPose ?? null,
      nextMissingTime: partial?.nextMissingTime ?? null,
      nextMissingStepId: partial?.nextMissingStepId ?? null,
      failureIndex: partial?.failureIndex ?? null,
      sampleCount: partial?.samples.length ?? 0,
      failureCategory: failure?.category ?? null,
      failureReason: failure?.wording ?? null,
      failureStage: failure?.stage ?? null,
    }
  })

  /**
   * 失败目标点（红色标记）：只使用方案中明确写出的指令目标。
   * 若编译中断发生在 MoveL 中间帧（frame > 0），当前记录没有该帧的位姿，返回 null，
   * 面板显示“失败帧位姿未记录”，不推算补画。
   */
  const failedTargetWorld = computed<Vec3 | null>(() => {
    const info = interruptionInfo.value
    if (!info) return null
    if (info.frame !== null && info.frame > 0) return null
    const plan = taskPlan.value ?? reviewPlan.value
    if (!plan || !info.commandId) return null
    const command = plan.commands.find((item) => item.id === info.commandId)
    if (!command) return null
    const base = cell.value.robotBase
    if (command.kind === 'MoveL') {
      return [
        base[0] + command.targetPose.position[0],
        base[1] + command.targetPose.position[1],
        base[2] + command.targetPose.position[2],
      ]
    }
    if (command.kind === 'MoveJ') {
      const tcp = forwardKinematics(robot.value, command.targetJoints).tcp
      return [base[0] + tcp.position[0], base[1] + tcp.position[1], base[2] + tcp.position[2]]
    }
    return null
  })

  const diagnosticMarkers = computed<DiagnosticMarkers | null>(() => {
    const lastValid = interruptionInfo.value?.lastValidPose ?? null
    if (!lastValid && !failedTargetWorld.value) return null
    const base = cell.value.robotBase
    return {
      lastValid: lastValid
        ? [
            base[0] + lastValid.tcp.position[0],
            base[1] + lastValid.tcp.position[1],
            base[2] + lastValid.tcp.position[2],
          ]
        : null,
      failedTarget: failedTargetWorld.value,
    }
  })

  /** 部分候选的已生成段是未验证中性色，不能染成已通过的颜色。 */
  const trajectoryTone = computed<'normal' | 'unvalidated'>(() =>
    evaluation.value?.candidate.generation === 'partial' ? 'unvalidated' : 'normal',
  )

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
    // V2.0-4 G04：只有与当前草稿一致且针对当前机器人 / 工件的手动示教动作才进入请求；
    // manualGraspOnly 使真实 Worker 只尝试人工候选，不回退到自动标准 / 有限候选。
    const manualFields = manualGraspRequestFields.value
    return {
      robot: robot.value,
      cell: cell.value,
      workpieces: snapshotAssets(state.workpieces),
      obstacles: snapshotAssets(state.obstacles),
      activeWorkpieceId: state.activeWorkpieceId ?? '',
      target: { position: [...pose.position] as Vec3, quaternion: [...pose.quaternion] as Quat },
      startJoints: cloneJoints(startJoints),
      homeJoints: robotHomeJoints(),
      // 纯数据快照：Vue 响应式代理不能直接 postMessage 给 Worker。
      assetStates: JSON.parse(
        JSON.stringify(
          Object.fromEntries(
            Object.entries(state.assetStates ?? {}).map(([id, runtime]) => [
              id,
              { motion: runtime.motion, outOfBounds: runtime.outOfBounds },
            ]),
          ),
        ),
      ) as PlanRequest['assetStates'],
      ...manualFields,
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
    const epoch = ++reviewEpoch
    const manualActionId =
      request.manualGraspOnly && request.manualGrasp ? request.manualGrasp.id : null
    // 结果归因：只有真实以 manualGraspOnly 求解的评估才归到对应手动动作。
    manualGraspEvaluatedActionId.value = manualActionId
    manualGraspStaticResult.value = null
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
      // 迟到的后台结果不得覆盖新选择 / 新场景（epoch 在场景、选择或下一次复核时递增）。
      if (epoch !== reviewEpoch) return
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
      // 失败任务的原始输入（求解调用时的场景与配置）保留给诊断参考轨迹使用。
      lastFailedTask.value = currentEvaluation.permit.normalExecution
        ? null
        : {
            robotId: model.id,
            request: JSON.parse(JSON.stringify(input)) as Omit<PlanRequest, 'robot'>,
            scenario: JSON.parse(JSON.stringify(scenario)) as SimulationScenario,
          }
      if (plan) registerPlannedPlan(plan, currentEvaluation)
      applyGraspAssessmentFromEvaluation(currentEvaluation)
      applySolveEvaluation(currentEvaluation, plan, startJoints)
      if (manualActionId) {
        const passed = currentEvaluation.permit.normalExecution
        const failure = currentEvaluation.candidate.failure
        const code = passed
          ? null
          : failure?.reason ??
            (currentEvaluation.candidate.generation === 'complete'
              ? 'validation-failed'
              : 'not-validated')
        const commandIds = plan?.commands.map((command) => command.id) ?? []
        manualGraspActions.value = manualGraspActions.value.map((item) =>
          item.id === manualActionId
            ? {
                ...item,
                commandIds: [...commandIds],
                planId: plan?.id ?? null,
                lastOutcome: { state: passed ? 'passed' : 'failed', code },
              }
            : item,
        )
        manualGraspMessage.value = passed
          ? t('grasp.message.verifyPassed', { id: manualActionId })
          : t('grasp.message.verifyFailed', { id: manualActionId, code: code ?? 'failed' })
      }
    })
  }

  /** 当前复核对象：方案库显式选中的方案；V1.0 遗留的 retainedPlan 作为兜底。 */
  const reviewPlanEntry = computed<PlanLibraryEntry | null>(
    () => findPlanEntry(planLibrary.value, planLibrary.value.reviewId),
  )
  const reviewPlan = computed<MotionPlan | null>(() => reviewPlanEntry.value?.plan ?? retainedPlan.value)

  /** 「按当前场景复核」的禁用原因；null = 可以发起。 */
  const reviewBlockedCode = computed<ReviewBlockedCode | null>(() => {
    const plan = reviewPlan.value
    if (!plan) return 'no-plan'
    if (plan.robotId && plan.robotId !== robot.value.id) return 'model-mismatch'
    if (planState.value === 'planning') return 'busy'
    if (isSettling.value || planState.value === 'settling') return 'settling'
    if (isDragging.value) return 'dragging'
    return null
  })
  /** 兼容 V1.0 的导出名：现在表示“复核入口可用”，不再受 stale 限制。 */
  const canRevalidateRetainedPlan = computed(() => reviewBlockedCode.value === null)

  /** 当前复核方案最近一条记录（可为 stale）。 */
  const latestReviewForReviewPlan = computed<PlanReviewRecord | null>(() => {
    const planId = reviewPlanEntry.value?.id ?? null
    if (!planId) return null
    for (let index = reviewRecords.value.length - 1; index >= 0; index -= 1) {
      if (reviewRecords.value[index].planId === planId) return reviewRecords.value[index]
    }
    return null
  })

  /** 最近一条复核记录（任意方案），用于“旧结果已过期但原记录保留”的展示。 */
  const latestReviewRecord = computed<PlanReviewRecord | null>(
    () => reviewRecords.value[reviewRecords.value.length - 1] ?? null,
  )

  /**
   * V2.0-4 G04 手动抓取结果：通过 / 失败只读真实四层评估（evaluation / taskPlan / 复核记录）；
   * 静态校验或被拒绝（未进入求解）时展示静态结果，绝不自行给出许可。
   */
  const manualGraspResult = computed<ManualGraspResultView | null>(() => {
    const current = evaluation.value
    const evaluatedActionId = manualGraspEvaluatedActionId.value
    if (current && evaluatedActionId && evaluatedActionId === manualGraspActiveActionId.value) {
      const failure = current.candidate.failure
      const passed = current.permit.normalExecution
      const plan = taskPlan.value
      const code = passed
        ? null
        : failure?.reason ??
          (current.candidate.generation === 'complete' ? 'validation-failed' : 'not-validated')
      return {
        actionId: evaluatedActionId,
        state: passed ? 'passed' : 'failed',
        phase: 'solve',
        generation: current.candidate.generation,
        validation: current.validation.status,
        permit: passed,
        code,
        detail: failure
          ? failure.wording
          : passed
            ? t('grasp.result.passedDetail')
            : current.validation.note ?? current.validation.detail ?? t('grasp.result.failedDetail'),
        commandIds: plan?.commands.map((command) => command.id) ?? [],
        violations: current.validation.violations.length,
        acceptedContacts: current.validation.acceptedContacts?.length ?? 0,
        ruleVersion: current.validation.checks?.contactRulesVersion ?? null,
        planId: plan?.id ?? null,
        reviewRecordId: latestReviewRecord.value?.id ?? null,
      }
    }
    return manualGraspStaticResult.value
  })

  /**
   * 用当前复核对象的结构化 MotionPlan 在当前场景重新验证：
   * 显式从方案初态编译、不重规划、不改写方案；旧结果仅标 stale。
   */
  function revalidateRetainedPlan(): void {
    const plan = reviewPlan.value
    if (!plan || reviewBlockedCode.value) return
    if (isPlaying.value) pausePlayback()
    cancelManualMotion()
    cancelTween()
    cancelRotationTimer()
    cancelPlanning()
    const epoch = ++reviewEpoch
    const revision = sceneRevision.value
    planState.value = 'planning'
    planError.value = null
    evaluation.value = null
    taskPlan.value = null
    // 复核已有方案不是 manualGraspOnly 求解：不把结果归因到手动动作。
    manualGraspEvaluatedActionId.value = null
    selectedEventId.value = null
    diagnosticReplayActive.value = false
    time.value = 0
    recordOperation('task.solve', robot.value.id, { trigger: 'revalidate' })
    const scenario = currentSimulationScenario()
    const entry = reviewPlanEntry.value
    const binding = entry?.taskBinding ?? null
    const mismatch = diffTaskBinding(binding, buildTaskBinding(robot.value, scenario))
    const snapshot = snapshotFromRequest({
      robot: robot.value,
      cell: scenario.cell,
      workpieces: scenario.workpieces,
      obstacles: scenario.obstacles,
      activeWorkpieceId: scenario.activeWorkpieceId,
      target: scenario.target,
      startJoints: [...plan.initialJoints],
      homeJoints: robotHomeJoints(),
    })
    planJobs.run({ kind: 'validate', robotId: robot.value.id, plan, scenario }, (reply) => {
      // 计算期间切换模型、方案或场景：迟到结果不得覆盖新选择。
      if (epoch !== reviewEpoch || revision !== sceneRevision.value) return
      if (!reply || reply.kind !== 'validate') {
        planError.value = { code: 'worker-failed', detail: t('plan.codes.worker-failed') }
        planState.value = 'error'
        return
      }
      const gated = gateEvaluationByBinding(reply.evaluation, mismatch)
      recordSolveRun({
        trigger: 'revalidate',
        evaluation: gated,
        motionPlan: plan,
        snapshot,
        computeMs: reply.computeMs,
      })
      recordPlanReview(plan, gated, mismatch, 'revalidate', binding)
      if (gated.permit.normalExecution) {
        librarySeq += 1
        planLibrary.value = markPlanEntryPassed(planLibrary.value, plan.id, librarySeq)
      }
      planRevision.value += 1
      applySolveEvaluation(gated, plan, plan.initialJoints)
    })
  }

  /** 显式把方案设为基准（用户动作，不自动触发）。 */
  function designateBaseline(planId: string | null): void {
    const entry = findPlanEntry(planLibrary.value, planId)
    if (!entry) return
    planLibrary.value = setBaselinePlan(planLibrary.value, planId)
    recordOperation('plan.baseline', entry.id, { robot: robot.value.id })
  }

  /** 显式采用方案为工作方案（用户动作，不自动触发）。 */
  function adoptWorkingPlan(planId: string | null): void {
    const entry = findPlanEntry(planLibrary.value, planId)
    if (!entry) return
    planLibrary.value = setWorkingPlan(planLibrary.value, planId)
    recordOperation('plan.adopt', entry.id, { robot: robot.value.id })
  }

  /** 切换“按当前场景复核”的对象；旧 active 评估清空，历史记录保留并标记过期。 */
  function selectReviewPlan(planId: string | null): void {
    if (planLibrary.value.reviewId === planId) return
    if (planId !== null && !findPlanEntry(planLibrary.value, planId)) return
    planLibrary.value = setPlanReviewTarget(planLibrary.value, planId)
    reviewEpoch += 1
    cancelPlanning()
    cancelManualMotion()
    cancelTween()
    pausePlayback()
    evaluation.value = null
    taskPlan.value = null
    manualGraspEvaluatedActionId.value = null
    selectedEventId.value = null
    diagnosticReplayActive.value = false
    planError.value = null
    sequence.value = emptySequence(cloneJoints(manualJoints.value))
    planState.value = 'stale'
    planDirty.value = true
    time.value = 0
  }

  /**
   * 把一个外部 / 受控样例方案登记进方案库并设为复核对象（V2.0-0 受控验收入口，
   * V2.0-6 导入沿用同一入口）。不自动采用为基准或工作方案。
   */
  function registerExternalPlan(plan: MotionPlan, note = '受控样例'): void {
    librarySeq += 1
    planLibrary.value = addPlanEntry(planLibrary.value, {
      id: plan.id,
      plan,
      parentId: null,
      origin: planOrigin(plan.source),
      note,
      taskBinding: null,
      createdSeq: librarySeq,
      passed: false,
      passedSeq: null,
    })
    selectReviewPlan(plan.id)
    retainedPlan.value = plan
    recordOperation('plan.select', plan.id, { note })
  }

  /* ------------------------------------------------------------ V2.0-3 方案编辑 */

  function replaceLibraryPlan(plan: MotionPlan): void {
    planLibrary.value = {
      ...planLibrary.value,
      entries: planLibrary.value.entries.map((entry) =>
        entry.id === plan.id ? { ...entry, plan } : entry,
      ),
    }
  }

  /** 方案内容改变：旧评估 / 旧复核记录过期，当前草案回到待复核。 */
  function invalidateForPlanEdit(): void {
    evaluation.value = null
    taskPlan.value = null
    selectedEventId.value = null
    diagnosticReplayActive.value = false
    planError.value = null
    planState.value = 'stale'
    sequence.value = emptySequence(cloneJoints(manualJoints.value))
    time.value = 0
    invalidateSceneReviews()
  }

  /**
   * 从当前复核对象另建编辑副本：新方案 ID，未改指令 ID 不变；父方案与来源由方案库保存。
   * 不覆盖原方案，不自动采用为基准。
   */
  function beginPlanEdit(): void {
    const entry = reviewPlanEntry.value
    if (!entry) return
    const newId = deriveNewPlanId(planLibrary.value.entries.map((item) => item.id), entry.id)
    const newPlan = copyPlanAsNew(entry.plan, {
      id: newId,
      name: `${entry.plan.name} · 编辑`,
      source: 'manual',
    })
    librarySeq += 1
    planLibrary.value = addPlanEntry(planLibrary.value, {
      id: newId,
      plan: newPlan,
      parentId: entry.id,
      origin: 'manual',
      note: '方案编辑副本',
      taskBinding: entry.taskBinding,
      createdSeq: librarySeq,
      passed: false,
      passedSeq: null,
    })
    planLibrary.value = setPlanReviewTarget(planLibrary.value, newId)
    retainedPlan.value = newPlan
    planEditor.value = createPlanEditorState(newPlan, robot.value.joints.length)
    selectedEditorCommandId.value = newPlan.commands[0]?.id ?? null
    planEditorError.value = null
    selectedTeachPointId.value = null
    teachPointError.value = null
    localReplacementPreview.value = null
    localReplacementError.value = null
    pendingLocalReplacement = null
    invalidateForPlanEdit()
    recordOperation('plan.select', newId, { editedFrom: entry.id })
  }

  function syncAfterEditorChange(next: PlanEditorState): void {
    localReplacementPreview.value = null
    localReplacementError.value = null
    pendingLocalReplacement = null
    planEditor.value = next
    replaceLibraryPlan(next.plan)
    retainedPlan.value = next.plan
    invalidateForPlanEdit()
    if (
      selectedEditorCommandId.value &&
      !next.plan.commands.some((command) => command.id === selectedEditorCommandId.value)
    ) {
      selectedEditorCommandId.value = null
    }
  }

  function applyEditorEdit(edit: PlanEdit): void {
    const current = planEditor.value
    if (!current) return
    const outcome = applyPlanEdit(current, edit)
    if (outcome.error) {
      planEditorError.value = outcome.error
      return
    }
    if (outcome.state === current) return
    planEditorError.value = null
    syncAfterEditorChange(outcome.state)
  }

  function undoEditorEdit(): void {
    const current = planEditor.value
    if (!current) return
    const next = undoPlanEdit(current)
    if (next === current) return
    planEditorError.value = null
    syncAfterEditorChange(next)
  }

  function redoEditorEdit(): void {
    const current = planEditor.value
    if (!current) return
    const next = redoPlanEdit(current)
    if (next === current) return
    planEditorError.value = null
    syncAfterEditorChange(next)
  }

  function selectEditorCommand(id: string | null): void {
    if (id !== null && planEditor.value && !planEditor.value.plan.commands.some((c) => c.id === id)) return
    selectedEditorCommandId.value = id
  }

  function closePlanEditor(): void {
    planEditor.value = null
    selectedEditorCommandId.value = null
    planEditorError.value = null
    selectedTeachPointId.value = null
    teachPointError.value = null
    localReplacementPreview.value = null
    localReplacementError.value = null
    pendingLocalReplacement = null
  }

  /** 结构错误列表（只读展示；applyPlanEdit 已拒绝非法修改）。 */
  function planEditorIssues(): string[] {
    const editor = planEditor.value
    if (!editor) return []
    return validatePlanDraft(editor.plan, { dof: robot.value.joints.length }).map(
      (issue) => `${issue.path} ${issue.message}`,
    )
  }

  /* ------------------------------------------------------------ V2.0-4 示教点 */

  function requireTeachEditor(): PlanEditorState | null {
    const editor = planEditor.value
    if (!editor) {
      teachPointError.value = '请先在方案编辑器中另建编辑副本，再添加示教点。'
      return null
    }
    return editor
  }

  /** 来源 1：当前关节点动值（以关节角为准）。 */
  function addTeachPointFromJog(): void {
    const editor = requireTeachEditor()
    if (!editor) return
    const point = teachPointFromJog({
      id: nextTeachPointId(editor.plan),
      joints: currentJoints.value,
      rawInput: {
        jointDegrees: currentJoints.value.map((value) => ((value * 180) / Math.PI).toFixed(2)).join(', '),
        origin: 'current-joints',
      },
    })
    applyEditorEdit({ type: 'teach-add', point })
    if (planEditorError.value) {
      teachPointError.value = planEditorError.value
      return
    }
    teachPointError.value = null
    selectedTeachPointId.value = point.id
  }

  /** 来源 2：位姿候选（保留目标及选定逆解）。 */
  function addTeachPointFromPoseCandidate(): void {
    const editor = requireTeachEditor()
    if (!editor) return
    const outcome = poseSolveResult.value
    if (!outcome || !outcome.joints || (outcome.status !== 'solved' && outcome.status !== 'collision-blocked')) {
      teachPointError.value = '需要先求解得到一个有位姿候选的逆解，才能创建位姿示教点。'
      return
    }
    const orientation = new Quaternion().setFromEuler(
      new Euler(degToRad(poseTarget.rx), degToRad(poseTarget.ry), degToRad(poseTarget.rz), 'XYZ'),
    )
    const point = teachPointFromPose({
      id: nextTeachPointId(editor.plan),
      pose: {
        position: [poseTarget.x, poseTarget.y, poseTarget.z],
        quaternion: [orientation.x, orientation.y, orientation.z, orientation.w],
      },
      solutionJoints: outcome.joints,
      rawInput: {
        x: poseTarget.x,
        y: poseTarget.y,
        z: poseTarget.z,
        rxDeg: poseTarget.rx,
        ryDeg: poseTarget.ry,
        rzDeg: poseTarget.rz,
        candidateStatus: outcome.status,
        targetPostureSafe: outcome.judgement?.targetPostureSafe ?? false,
      },
    })
    applyEditorEdit({ type: 'teach-add', point })
    if (planEditorError.value) {
      teachPointError.value = planEditorError.value
      return
    }
    teachPointError.value = null
    selectedTeachPointId.value = point.id
  }

  /** 来源 3：已暂停的真实播放帧（只记录该帧，不把它当作原指令终点）。 */
  function addTeachPointFromPausedFrame(): void {
    const editor = requireTeachEditor()
    if (!editor) return
    if (isPlaying.value) {
      teachPointError.value = '播放中不能取暂停帧；请先暂停。'
      return
    }
    if (!(time.value > 0) || !currentStep.value || sequence.value.samples.length === 0) {
      teachPointError.value = '当前没有可用的暂停帧（需已有序列样本并停在一个中间时刻）。'
      return
    }
    const point = teachPointFromPauseFrame({
      id: nextTeachPointId(editor.plan),
      joints: currentJoints.value,
      pose: currentTcp.value,
      phase: currentStep.value.spec.phase,
      commandId: currentStep.value.spec.id,
      rawInput: {
        time: Number(time.value.toFixed(3)),
        stepId: currentStep.value.spec.id,
        stepIndex: currentStepIndex.value,
        sampleCount: sequence.value.samples.length,
      },
    })
    applyEditorEdit({ type: 'teach-add', point })
    if (planEditorError.value) {
      teachPointError.value = planEditorError.value
      return
    }
    teachPointError.value = null
    selectedTeachPointId.value = point.id
  }

  /** 来源 4：已有点副本（新 ID，保留来源关系）。 */
  function duplicateSelectedTeachPoint(): void {
    const editor = requireTeachEditor()
    if (!editor) return
    const list = editor.plan.teachPoints ?? []
    const sourceId = selectedTeachPointId.value ?? list[list.length - 1]?.id
    if (!sourceId) {
      teachPointError.value = '暂无可复制的示教点。'
      return
    }
    const copied = teachPointFromCopy(editor.plan, sourceId)
    if (!copied.point) {
      teachPointError.value = copied.error ?? '复制示教点失败'
      return
    }
    applyEditorEdit({ type: 'teach-add', point: copied.point })
    if (planEditorError.value) {
      teachPointError.value = planEditorError.value
      return
    }
    teachPointError.value = null
    selectedTeachPointId.value = copied.point.id
  }

  function selectTeachPoint(id: string | null): void {
    selectedTeachPointId.value = id
  }

  function moveTeachPoint(id: string, direction: 'up' | 'down'): void {
    applyEditorEdit({ type: 'teach-move', id, direction })
  }

  function removeTeachPointById(id: string): void {
    applyEditorEdit({ type: 'teach-remove', id })
    if (!planEditorError.value && selectedTeachPointId.value === id) selectedTeachPointId.value = null
  }

  function toggleTeachPointVisibilityById(id: string): void {
    applyEditorEdit({ type: 'teach-toggle', id })
  }

  /** 显式把所选示教点绑定为选中 MoveJ（或首个 MoveJ）指令的关节路点。 */
  function bindSelectedTeachPointAsWaypoint(): void {
    const editor = requireTeachEditor()
    if (!editor) return
    const pointId = selectedTeachPointId.value
    if (!pointId) {
      teachPointError.value = '请先选择一个示教点，再转换为 MoveJ 路点。'
      return
    }
    const selected = editor.plan.commands.find((command) => command.id === selectedEditorCommandId.value)
    const moveJ = selected?.kind === 'MoveJ' ? selected : editor.plan.commands.find((command) => command.kind === 'MoveJ')
    if (!moveJ) {
      teachPointError.value = '草案中没有 MoveJ 指令可绑定为路点。'
      return
    }
    const outcome = insertTeachPointsAsMoveJWaypoints(editor.plan, moveJ.id, [pointId])
    if (outcome.error) {
      teachPointError.value = outcome.error
      return
    }
    applyEditorEdit({ type: 'replace-plan', plan: outcome.plan })
    if (planEditorError.value) {
      teachPointError.value = planEditorError.value
      return
    }
    teachPointError.value = null
  }

  /** 显式把带目标位姿的所选示教点转换为 MoveL 指令（保留来源映射）。 */
  function convertSelectedTeachPointToMoveL(): void {
    const editor = requireTeachEditor()
    if (!editor) return
    const pointId = selectedTeachPointId.value
    if (!pointId) {
      teachPointError.value = '请先选择一个示教点，再转换为 MoveL 指令。'
      return
    }
    const outcome = convertTeachPointToMoveL(editor.plan, pointId, { beforeCommandId: selectedEditorCommandId.value })
    if (outcome.error) {
      teachPointError.value = outcome.error
      return
    }
    applyEditorEdit({ type: 'replace-plan', plan: outcome.plan })
    if (planEditorError.value) {
      teachPointError.value = planEditorError.value
      return
    }
    teachPointError.value = null
  }

  /* ------------------------------------------------------------ V2.0-5 局部替换（预览 / 确认 / 放弃） */

  /** 预览局部替换：不改方案 / 不生成评估；成功时保存待确认请求。 */
  function previewLocalReplacement(request: LocalReplacementRequest): boolean {
    const editor = planEditor.value
    localReplacementError.value = null
    localReplacementPreview.value = null
    pendingLocalReplacement = null
    if (!editor) {
      localReplacementError.value = '请先在方案编辑器中另建编辑副本，再做局部替换。'
      return false
    }
    const result = planLocalReplacement(editor.plan, request)
    if (!result.ok || !result.plan || !result.preview) {
      localReplacementError.value = result.error ?? '局部替换预览失败'
      return false
    }
    localReplacementPreview.value = result.preview
    pendingLocalReplacement = JSON.parse(JSON.stringify(request)) as LocalReplacementRequest
    return true
  }

  /** 确认替换：作为一次 replace-plan 编辑写入工作副本（可整次撤销）；随后仍需重新复核。 */
  function confirmLocalReplacement(): boolean {
    const editor = planEditor.value
    if (!editor || !pendingLocalReplacement) {
      localReplacementError.value = '没有待确认的局部替换预览。'
      return false
    }
    const result = planLocalReplacement(editor.plan, pendingLocalReplacement)
    if (!result.ok || !result.plan) {
      localReplacementError.value = result.error ?? '局部替换失败'
      return false
    }
    applyEditorEdit({ type: 'replace-plan', plan: result.plan })
    if (planEditorError.value) {
      localReplacementError.value = planEditorError.value
      return false
    }
    localReplacementError.value = null
    localReplacementPreview.value = null
    pendingLocalReplacement = null
    return true
  }

  function abandonLocalReplacement(): void {
    localReplacementPreview.value = null
    localReplacementError.value = null
    pendingLocalReplacement = null
  }

  /* ------------------------------------------------------------ V2.0-5 A 部分轨迹续教 */

  /**
   * 从部分候选的当前评估复制续教工作副本（新方案 ID，可进入方案编辑器继续示教）。
   * 不可续教 / 无可回退边界时明确说明原因，不改方案库。
   */
  function startContinuationFromInterruption(): boolean {
    continuationMessage.value = null
    const currentEvaluation = evaluation.value
    const plan = taskPlan.value ?? reviewPlan.value ?? reviewPlanEntry.value?.plan ?? null
    if (!currentEvaluation || !plan) {
      continuationMessage.value = '没有可续教的部分候选评估（需先生成部分轨迹并复核）。'
      return false
    }
    const analysis = analyzeContinuation(currentEvaluation, plan)
    if (!analysis.available || !analysis.preferred) {
      continuationMessage.value = analysis.reasons.join(' ') || '当前状态不可续教。'
      return false
    }
    const newId = deriveNewPlanId(planLibrary.value.entries.map((entry) => entry.id), plan.id)
    const result = createContinuationWorkingCopy(plan, analysis.preferred, { newPlanId: newId })
    if (!result.ok || !result.copy) {
      continuationMessage.value = result.error ?? '创建续教工作副本失败。'
      return false
    }
    librarySeq += 1
    planLibrary.value = addPlanEntry(planLibrary.value, {
      id: newId,
      plan: result.copy.plan,
      parentId: plan.id,
      origin: 'manual',
      note: '部分轨迹续教副本',
      taskBinding: reviewPlanEntry.value?.taskBinding ?? null,
      createdSeq: librarySeq,
      passed: false,
      passedSeq: null,
    })
    planLibrary.value = setPlanReviewTarget(planLibrary.value, newId)
    retainedPlan.value = result.copy.plan
    planEditor.value = createPlanEditorState(result.copy.plan, robot.value.joints.length)
    selectedEditorCommandId.value =
      result.copy.splitCommandId ?? result.copy.anchor.commandId ?? result.copy.plan.commands[0]?.id ?? null
    selectedTeachPointId.value = null
    teachPointError.value = null
    planEditorError.value = null
    localReplacementPreview.value = null
    localReplacementError.value = null
    pendingLocalReplacement = null
    invalidateForPlanEdit()
    continuationMessage.value =
      `已从${result.copy.mode === 'boundary' ? '最近完整指令边界' : '采样中断点的可表示前段'}复制续教工作副本 ${newId}：` +
      `${result.copy.notes.join(' ')} ${analysis.fallbackReason ?? ''}`.trim()
    return true
  }

  /* ------------------------------------------------------------ V2.0-6 项目包导出 / 导入 */

  const projectPackageMessage = ref<string | null>(null)
  const projectPackageIssues = ref<ProjectPackageIssue[]>([])
  const PROJECT_DRAFT_KEY = 'seekdelta.project.draft/1'
  const projectDraftAvailable = ref(false)

  function refreshProjectDraftFlag(): void {
    try {
      projectDraftAvailable.value =
        typeof localStorage !== 'undefined' && Boolean(localStorage.getItem(PROJECT_DRAFT_KEY))
    } catch {
      projectDraftAvailable.value = false
    }
  }
  refreshProjectDraftFlag()

  /** 把当前项目包写入浏览器 localStorage 草稿（刷新后可手动恢复）。 */
  function saveProjectDraft(): boolean {
    const pkg = collectProjectPackage()
    if (!pkg) return false
    try {
      localStorage.setItem(PROJECT_DRAFT_KEY, serializeProjectPackage(pkg))
      refreshProjectDraftFlag()
      projectPackageMessage.value = `已保存浏览器草稿：${pkg.plans.length} 个方案 → localStorage（刷新后点“恢复草稿”）。`
      return true
    } catch (error) {
      projectPackageIssues.value = [{ path: '$', code: 'draft.save', message: String((error as Error).message) }]
      projectPackageMessage.value = '保存浏览器草稿失败。'
      return false
    }
  }

  /** 从 localStorage 草稿恢复（与项目包导入相同：全量校验，失败不污染工作区）。 */
  function restoreProjectDraft(): boolean {
    projectPackageMessage.value = null
    projectPackageIssues.value = []
    let text: string | null = null
    try {
      text = typeof localStorage === 'undefined' ? null : localStorage.getItem(PROJECT_DRAFT_KEY)
    } catch {
      text = null
    }
    if (!text) {
      projectPackageMessage.value = '没有可恢复的浏览器草稿。'
      return false
    }
    const ok = importProjectPackageText(text)
    if (ok) {
      projectPackageMessage.value = `已从浏览器草稿恢复工作区：${projectPackageMessage.value ?? ''}`
    }
    return ok
  }

  /**
   * 把当前评估（reviewPlanEntry 的方案 + evaluation 的四层结果）转成运行记录摘要。
   * 没有评估 / 没有复核对象时返回空数组（不伪造历史运行）。
   */
  function buildRunRecordsForPackage(): CreateProjectRunRecordInput[] {
    const current = evaluation.value
    const entry = reviewPlanEntry.value
    if (!current || !entry) return []
    const candidate = current.candidate
    const sequence = candidate.sequence
    const partialSamples = candidate.partial?.samples ?? []
    const sampleCount = sequence?.samples.length ?? partialSamples.length
    const duration = sequence?.duration ?? candidate.partial?.lastValidPose?.time ?? 0
    const sampleInterval = sequence?.sampleInterval ?? entry.plan.sampleInterval
    const failure = candidate.failure
    const result: ProjectRunResultSummary = {
      status: current.permit.normalExecution ? 'success' : 'failure',
      generation: candidate.generation,
      validation: current.validation.status,
      normalExecution: current.permit.normalExecution,
      replay: current.replay.eligibility,
      failureCategory: failure?.category ?? null,
      failureCode: failure?.reason ?? null,
      failureStage: failure?.stage ?? null,
      failureDetail: failure?.wording ?? null,
    }
    return [
      {
        runId: 'RUN-0001',
        planId: entry.id,
        planFingerprint: planFingerprint(entry.plan),
        sceneFingerprint: null,
        createdAt: new Date().toISOString(),
        trigger: 'revalidate',
        executionMode: 'normal',
        softwareVersion: '2.0.0',
        seed: null,
        budget: null,
        samples:
          sampleCount > 0
            ? {
                count: sampleCount,
                duration: duration ?? 0,
                sampleInterval,
                trajectoryFingerprint: null,
              }
            : null,
        events: current.validation.events.map((event) => ({
          id: event.id,
          time: event.firstTime,
          kind: event.kind,
          objectId: event.targetId,
          stepId: event.stepId,
        })),
        failureIntervals: current.validation.events.map((event) => ({
          code: event.kind,
          detail: event.label || event.note || event.kind,
          stage: event.stepId,
          stepId: event.stepId,
          fromTime: event.firstTime,
          toTime: event.lastTime,
          fromSample: event.fromSampleIndex,
          toSample: event.toSampleIndex,
        })),
        result,
      },
    ]
  }

  /** 用当前方案库、场景快照、目标与配置构建项目包（导出前完整校验）；失败写入 issues。 */
  function collectProjectPackage(): ProjectPackage | null {
    try {
      return createProjectPackage({
        index: projectIndexFromPlanLibrary(planLibrary.value),
        scene: {
          robotId: robotId.value,
          state: snapshotWorkcellState(state),
          target: { x: target.x, y: target.y, z: target.z, yawDeg: target.yawDeg },
        },
        plans: planLibrary.value.entries.map((entry) => entry.plan),
        runRecords: buildRunRecordsForPackage(),
        config: createDefaultProjectConfig(),
      })
    } catch (error) {
      if (error instanceof ProjectPackageValidationError) {
        projectPackageIssues.value = error.issues.map((issue) => ({ ...issue }))
      } else {
        projectPackageIssues.value = [{ path: '$', code: 'export.failed', message: String((error as Error).message) }]
      }
      projectPackageMessage.value = '导出失败：项目包校验未通过，未生成文件。'
      return null
    }
  }

  /** 导出：返回项目包 JSON 文本（调用方负责下载）；失败返回 null。 */
  function exportProjectPackageJson(): string | null {
    projectPackageMessage.value = null
    projectPackageIssues.value = []
    const pkg = collectProjectPackage()
    if (!pkg) return null
    const json = serializeProjectPackage(pkg)
    projectPackageMessage.value = `已生成项目包：${pkg.plans.length} 个方案、${pkg.index.entries.length} 条方案索引（${projectPackageFingerprint(pkg)}）`
    return json
  }

  /**
   * 导入：先全量校验；任一 issue 都拒绝且不修改工作区。全部通过才切换工作区；
   * 历史 passed 仅供参考，导入后一律回到待复核（不继承任何当前许可）。
   */
  function importProjectPackageText(text: string): boolean {
    projectPackageMessage.value = null
    projectPackageIssues.value = []
    const parsed = parseProjectPackage(text)
    if (!parsed.ok) {
      projectPackageIssues.value = parsed.issues.map((issue) => ({ ...issue }))
      projectPackageMessage.value = `导入失败：${parsed.issues.length} 个问题，工作区未修改。`
      return false
    }
    const pkg = parsed.package
    const planById = new Map(pkg.plans.map((plan) => [plan.id, plan]))
    const entries = pkg.index.entries.map((entry) => ({
      ...entry,
      plan: JSON.parse(JSON.stringify(planById.get(entry.id))) as MotionPlan,
    }))
    const sceneState = JSON.parse(JSON.stringify(pkg.scene.state)) as WorkcellState

    // 全部必要数据准备完毕后才切换工作区（校验失败 / 异常都在前面返回）。
    pausePlayback()
    cancelPlanning()
    stopPhysicsAnimation()
    cancelManualMotion()
    cancelRotationTimer()
    dragSession = null
    isDragging.value = false
    dragDeleteArmed.value = false
    selectionInvalid.value = false
    rotationMode.value = null
    selectedId.value = null
    for (const key of Object.keys(state)) delete (state as unknown as Record<string, unknown>)[key]
    Object.assign(state, sceneState)
    robotId.value = pkg.scene.robotId
    Object.assign(target, pkg.scene.target)
    planLibrary.value = {
      entries,
      baselineId: pkg.index.baselineId,
      workingId: pkg.index.workingId,
      reviewId: pkg.index.reviewId,
    }
    retainedPlan.value =
      entries.find((entry) => entry.id === pkg.index.reviewId)?.plan ??
      entries.find((entry) => entry.id === pkg.index.workingId)?.plan ??
      entries.find((entry) => entry.id === pkg.index.baselineId)?.plan ??
      null
    planEditor.value = null
    selectedEditorCommandId.value = null
    planEditorError.value = null
    selectedTeachPointId.value = null
    teachPointError.value = null
    reviewRecords.value = []
    evaluation.value = null
    taskPlan.value = null
    selectedEventId.value = null
    planError.value = null
    planState.value = 'stale'
    sequence.value = emptySequence(cloneJoints(manualJoints.value))
    time.value = 0
    invalidateSceneReviews()
    projectPackageMessage.value =
      `已导入项目包：${pkg.plans.length} 个方案 / ${pkg.index.entries.length} 条方案索引（${projectPackageFingerprint(pkg)}）。` +
      '历史通过记录仅供查阅，当前无正常执行许可；请按当前场景重新复核。'
    return true
  }

  /** 只标记“旧轨迹已过期”，不启动求解；保留容器计数，等待用户手动求解。 */
  function markPlanStale(startJoints: readonly number[] = manualJoints.value): void {
    cancelPlanning()
    cancelRotationTimer()
    invalidateSceneReviews()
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
    // V2.0-2A：离开台面不再删除。有限世界地面 / 物理边界接住它，身份与状态继续保留。
  }

  let fallEventSeq = 0
  let runtimeSnapshots: Record<string, WorkpieceStateSnapshot> = {}

  function nextFallEventId(): string {
    fallEventSeq += 1
    return `FALL-${String(fallEventSeq).padStart(4, '0')}`
  }

  function runtimeSnapshotFor(asset: AssetInstance): WorkpieceStateSnapshot {
    const runtime = state.assetStates?.[asset.id] ?? createWorkpieceRuntimeState()
    return snapshotForHistory({
      motion: runtime.motion,
      support: runtime.support,
      posture: runtime.posture,
      position: asset.position,
      quaternion: asset.quaternion,
    })
  }

  function ensureRuntimeStates(): void {
    if (!state.assetStates) state.assetStates = {}
    const assets = allAssets(state)
    for (const asset of assets) {
      if (!state.assetStates[asset.id]) {
        const runtime = createWorkpieceRuntimeState()
        runtime.posture = postureOfQuaternion(asset.quaternion)
        runtime.support = detectWorkpieceSupport(asset, cell.value, assets)
        runtime.stableSeconds = FALL_MOTION_CONFIG.restHoldSeconds
        state.assetStates[asset.id] = runtime
      }
      if (!runtimeSnapshots[asset.id]) runtimeSnapshots[asset.id] = runtimeSnapshotFor(asset)
    }
  }

  /** 场景 / 关节改变时，把旧抓取评估标为过期；不删除历史事件。 */
  function invalidateAssessment(reason: string): void {
    if (!state.assetStates) return
    for (const runtime of Object.values(state.assetStates)) {
      if (runtime.assessment.status !== 'not-evaluated') {
        runtime.assessment = { status: 'not-evaluated', reason, evaluatedAtRevision: null }
      }
    }
  }

  function updateRuntimeFromPhysics(world: AssetPhysicsWorld, elapsedSeconds: number): void {
    ensureRuntimeStates()
    const motionStates = world.getMotionStates()
    const assets = allAssets(state)
    for (const asset of assets) {
      const runtime = state.assetStates![asset.id]
      if (runtime.outOfBounds) continue
      const motion = motionStates[asset.id]
      if (!motion) continue
      const before = runtimeSnapshots[asset.id] ?? runtimeSnapshotFor(asset)
      const outside = isOutsideWorld(asset.position)
      if (outside.outside) {
        const frozen = world.freezeBody(asset.id)
        if (frozen) {
          asset.position = [...frozen.position] as Vec3
          asset.quaternion = [...frozen.quaternion] as Quat
        }
        runtime.outOfBounds = { reason: outside.reason, time: world.elapsed, position: [...asset.position] as Vec3 }
        runtime.motion = 'out-of-bounds'
        runtime.stableSeconds = 0
        runtime.support = detectWorkpieceSupport(asset, cell.value, assets)
        runtime.posture = postureOfQuaternion(asset.quaternion)
        runtime.assessment = {
          status: 'not-evaluated',
          reason: `已越界（${outside.reason}），不作为正常抓取目标`,
          evaluatedAtRevision: null,
        }
        const after = runtimeSnapshotFor(asset)
        appendFallHistory(
          runtime,
          { kind: 'out-of-bounds', time: world.elapsed, objectId: asset.id, before, after, reason: outside.reason },
          nextFallEventId,
        )
        runtimeSnapshots[asset.id] = after
        continue
      }
      const nextMotion = classifyMotion(motion.linear, motion.angular)
      const nextSupport = detectWorkpieceSupport(asset, cell.value, assets)
      const nextPosture = postureOfQuaternion(asset.quaternion)
      const after = snapshotForHistory({
        motion: nextMotion,
        support: nextSupport,
        posture: nextPosture,
        position: asset.position,
        quaternion: asset.quaternion,
      })
      const emit = (kind: FallHistoryKind, reason: string | null = null): void => {
        appendFallHistory(
          runtime,
          { kind, time: world.elapsed, objectId: asset.id, before, after, reason },
          nextFallEventId,
        )
      }
      if (runtime.support.kind === 'table' && nextSupport.kind !== 'table') {
        emit('leave-table', `离开台面，当前支撑 ${nextSupport.kind}`)
      }
      if (runtime.support.kind === 'none' && nextSupport.kind !== 'none') {
        emit('landed', `接触支撑 ${nextSupport.objectId ?? nextSupport.kind}`)
      }
      if (
        runtime.support.kind !== 'none' &&
        nextSupport.kind !== 'none' &&
        !sameSupport(runtime.support, nextSupport) &&
        !(runtime.support.kind === 'table' && nextSupport.kind !== 'table')
      ) {
        emit('support-changed', `${runtime.support.objectId ?? runtime.support.kind} → ${nextSupport.objectId ?? nextSupport.kind}`)
      }
      const wasStable = runtime.stableSeconds >= FALL_MOTION_CONFIG.restHoldSeconds
      if (nextMotion === 'resting') runtime.stableSeconds += elapsedSeconds
      else runtime.stableSeconds = 0
      if (nextMotion !== 'resting' && runtime.assessment.status !== 'waiting-stable') {
        runtime.assessment = {
          status: 'waiting-stable',
          reason: `工件仍在运动（${nextMotion}），等待稳定后再评估；不是永久拒绝`,
          evaluatedAtRevision: null,
        }
      } else if (
        nextMotion === 'resting' &&
        runtime.assessment.status === 'waiting-stable' &&
        runtime.stableSeconds >= FALL_MOTION_CONFIG.restHoldSeconds
      ) {
        runtime.assessment = { status: 'not-evaluated', reason: '', evaluatedAtRevision: null }
      }
      if (!wasStable && runtime.stableSeconds >= FALL_MOTION_CONFIG.restHoldSeconds) {
        emit('stabilized', `静止持续 ${runtime.stableSeconds.toFixed(3)} s`)
      }
      runtime.motion = nextMotion
      runtime.support = nextSupport
      runtime.posture = nextPosture
      runtime.lastLinearSpeed = Math.hypot(motion.linear[0], motion.linear[1], motion.linear[2])
      runtime.lastAngularSpeed = Math.hypot(motion.angular[0], motion.angular[1], motion.angular[2])
      runtimeSnapshots[asset.id] = after
    }
  }

  function finalizeWorkpieceRuntime(settled: boolean, physicsElapsed: number): void {
    ensureRuntimeStates()
    const assets = allAssets(state)
    for (const asset of assets) {
      const runtime = state.assetStates![asset.id]
      const before = runtimeSnapshots[asset.id] ?? runtimeSnapshotFor(asset)
      runtime.posture = postureOfQuaternion(asset.quaternion)
      runtime.support = detectWorkpieceSupport(asset, cell.value, assets)
      if (!runtime.outOfBounds) {
        const wasStable = runtime.stableSeconds >= FALL_MOTION_CONFIG.restHoldSeconds
        if (settled) {
          runtime.motion = 'resting'
          runtime.stableSeconds = Math.max(runtime.stableSeconds, FALL_MOTION_CONFIG.restHoldSeconds)
          if (!wasStable) {
            appendFallHistory(
              runtime,
              {
                kind: 'stabilized',
                time: physicsElapsed,
                objectId: asset.id,
                before,
                after: runtimeSnapshotFor(asset),
                reason: '沉降结束并达到静止阈值',
              },
              nextFallEventId,
            )
          }
        }
        runtime.assessment = assessRestingGrasp(asset, runtime, robot.value, sceneRevision.value)
      }
      runtimeSnapshots[asset.id] = runtimeSnapshotFor(asset)
    }
  }

  /** 重新评估当前活动工件的静止 / 支撑 / 姿态 / 抓取前置状态。 */
  function reevaluateActiveWorkpiece(): void {
    ensureRuntimeStates()
    const asset = activeWorkpiece.value
    if (!asset) return
    const runtime = state.assetStates![asset.id]
    if (runtime.motion !== 'resting' || runtime.stableSeconds < FALL_MOTION_CONFIG.restHoldSeconds) {
      // 仍在运动：重新沉降（继续积分），不永久禁用。
      startSettle(cloneJoints(currentJoints.value))
      return
    }
    runtime.posture = postureOfQuaternion(asset.quaternion)
    runtime.support = detectWorkpieceSupport(asset, cell.value, allAssets(state))
    runtime.assessment = assessRestingGrasp(asset, runtime, robot.value, sceneRevision.value)
  }

  /**
   * 受控验收入口（V2.0-2A 跌落 / 越界样例）：把指定资产放到给定位置并重新沉降。
   * 不跳过物理或验证；只是把“从哪掉落”作为显式输入。
   */
  function placeAssetForTest(id: string, position: Vec3, quaternion?: Quat): boolean {
    const asset = findAsset(state, id)
    if (!asset || isSettling.value || isPlaying.value) return false
    const start = beginSceneMutation()
    asset.position = [...position] as Vec3
    if (quaternion) asset.quaternion = [...quaternion] as Quat
    const runtime = state.assetStates?.[id]
    if (runtime) {
      runtime.outOfBounds = null
      runtime.motion = 'resting'
      runtime.stableSeconds = 0
      runtime.assessment = { status: 'not-evaluated', reason: '', evaluatedAtRevision: null }
      runtime.history = []
    }
    startSettle(start)
    return true
  }

  /** 最近一次求解结果映射到抓取评估（仅活动工件的真实候选结果）。 */
  function applyGraspAssessmentFromEvaluation(result: CandidateEvaluation): void {
    const asset = activeWorkpiece.value
    if (!asset) return
    ensureRuntimeStates()
    const runtime = state.assetStates![asset.id]
    if (result.permit.normalExecution) {
      runtime.assessment = {
        status: 'graspable',
        reason: '任务求解完整通过（抓取—放置全过程已验证）',
        evaluatedAtRevision: sceneRevision.value,
      }
      return
    }
    const failure = result.candidate.failure
    if (!failure) return
    const reason = failure.wording || failure.reason
    if (failure.category === 'search-budget-exhausted') {
      runtime.assessment = { status: 'budget-exhausted', reason, evaluatedAtRevision: sceneRevision.value }
      return
    }
    if (failure.stage === 'pick-lift' || failure.reason.includes('lift')) {
      runtime.assessment = { status: 'cannot-detach', reason, evaluatedAtRevision: sceneRevision.value }
      return
    }
    if (failure.stage === 'pick-approach' || failure.reason.includes('approach')) {
      runtime.assessment = { status: 'approach-blocked', reason, evaluatedAtRevision: sceneRevision.value }
      return
    }
    if (failure.category === 'geometric-unreachable' || failure.category === 'ik-not-converged') {
      runtime.assessment = { status: 'posture-unreachable', reason, evaluatedAtRevision: sceneRevision.value }
      return
    }
    if (failure.category === 'ik-collision-blocked') {
      runtime.assessment = { status: 'approach-blocked', reason, evaluatedAtRevision: sceneRevision.value }
    }
  }

  function startSettle(startJoints: readonly number[]): void {
    cancelPlanning()
    cancelRotationTimer()
    invalidateSceneReviews()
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
      updateRuntimeFromPhysics(world, dt)
      if (world.elapsed >= PHYSICS_ANIMATION_MAX_SECONDS || (world.elapsed >= 0.55 && world.isSettled())) {
        const settled = world.elapsed >= 0.55 && world.isSettled()
        applyPhysicsPoses(world.getPoses())
        physicsWorld = null
        physicsRaf = 0
        isSettling.value = false
        // 沉降只负责把物体放稳；轨迹必须由用户点击“求解轨迹”显式生成。
        markPlanStale(start)
        // markPlanStale 会把旧评估标为过期；结算后的抓取前置评估必须在它之后写入。
        finalizeWorkpieceRuntime(settled, world.elapsed)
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
  function computePoseJudgement(outcome: PoseSolveOutcome): PoseSolveJudgement {
    const reachable = outcome.status === 'solved' || outcome.status === 'collision-blocked'
    if (!reachable || !outcome.joints) {
      return {
        targetReachable: reachable,
        targetPostureSafe: false,
        directMoveSafe: false,
        pathConnectable: null,
        goalCollision: outcome.collision ?? null,
        directBlocker: null,
      }
    }
    const directBlocker =
      manualSweepBlocker(robot.value, currentJoints.value, outcome.joints, manualCollisionQuery.value) || null
    let pathConnectable: boolean | null = null
    if (outcome.status === 'solved' && !directBlocker) pathConnectable = true
    else {
      const path = planManualJointPath({
        robot: robot.value,
        cell: cell.value,
        assets: snapshotAssets(allAssets(state)),
        activeWorkpieceId: state.activeWorkpieceId,
        start: currentJoints.value,
        goal: outcome.joints,
        homeJoints: robotHomeJoints(),
      })
      pathConnectable = path !== null
    }
    return {
      targetReachable: true,
      targetPostureSafe: outcome.status === 'solved',
      directMoveSafe: outcome.status === 'solved' && !directBlocker,
      pathConnectable,
      goalCollision: outcome.status === 'collision-blocked' ? outcome.collision : null,
      directBlocker,
    }
  }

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
    if (poseSolveResult.value) {
      poseSolveResult.value = { ...poseSolveResult.value, judgement: computePoseJudgement(poseSolveResult.value) }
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
    if (!result || !result.joints) return
    if (result.status !== 'solved' && !diagnosticSession.value) return
    if (diagnosticSession.value) {
      if (isPlaying.value) pausePlayback()
      cancelManualMotion()
      cancelTween()
      cancelRotationTimer()
      runDiagnosticMove(cloneJoints(result.joints), 'pose-apply', null)
      return
    }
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
    if (diagnosticSession.value) {
      runDiagnosticJog(index, degrees)
      return
    }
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
    if (diagnosticSession.value) {
      runDiagnosticJog(index, degrees)
      return
    }
    manualJobs.cancel()
    manualChecking.value = false
    cancelTween()
    jogTarget = { index, radians: clamp(degToRad(degrees), joint.min, joint.max) }
    if (!jogRaf) jogRaf = requestAnimationFrame(advanceJointDrag)
  }

  /* ------------------------------------------------------ V2.0-1 诊断验证（隔离副本） */

  function diagnosticHitsAt(joints: readonly number[]): DiagnosticCollisionRef | null {
    const [hit] = inspectArmCollisions({
      robot: robot.value,
      cell: cell.value,
      joints: [...joints],
      aperture: 1,
      assets: snapshotAssets(allAssets(state)),
      staticColliders: buildStaticColliders(cell.value),
      ignoreGripperAssetIds: state.activeWorkpieceId ? [state.activeWorkpieceId] : [],
      stopAtFirstHit: true,
    })
    return hit ? { source: hit.source, targetId: hit.targetId, targetKind: hit.targetKind } : null
  }

  /** 显式进入诊断验证：复制当前工作状态为隔离副本，允许几何碰撞并保持检测与记录。 */
  function enterDiagnosticMode(): void {
    if (diagnosticSession.value) return
    if (isPlaying.value || isSettling.value || planState.value === 'planning' || isDragging.value) return
    cancelManualMotion()
    cancelTween()
    cancelRotationTimer()
    pausePlayback()
    const joints = cloneJoints(currentJoints.value)
    diagnosticEntrySnapshot = {
      robotId: robotId.value,
      state: snapshotWorkcellState(state),
      target: { ...target },
      joints: [...joints],
      source: source.value,
      time: time.value,
      sequence: sequence.value,
      evaluation: evaluation.value,
      taskPlan: taskPlan.value,
      planError: planError.value,
      planState: planState.value,
      planDirty: planDirty.value,
      activePlacementCommitted: activePlacementCommitted.value,
      diagnosticReplayActive: diagnosticReplayActive.value,
      selectedEventId: selectedEventId.value,
      selectedId: selectedId.value,
      visibility: { ...visibility },
    }
    diagnosticSeq += 1
    diagnosticSession.value = createDiagnosticSession({
      id: `DIAG-${String(diagnosticSeq).padStart(4, '0')}`,
      enteredAt: new Date().toISOString(),
      entryJoints: joints,
      entrySimulatedTime: time.value,
      entryCommandId: currentStep.value?.spec.id ?? null,
    })
    diagnosticPaused.value = null
    diagnosticHighlightIds.value = []
    manualJoints.value = cloneJoints(joints)
    source.value = 'manual'
    recordOperation('diagnostic.enter', robot.value.id, { sessionId: diagnosticSession.value.id })
  }

  /** 退出诊断验证：恢复进入前的场景、关节、评估与选择；诊断姿态不写回。 */
  function exitDiagnosticMode(): void {
    const snap = diagnosticEntrySnapshot
    if (!snap || !diagnosticSession.value) return
    diagnosticEpoch += 1
    diagnosticJobs.cancel()
    diagnosticReferenceRunning.value = false
    cancelManualMotion()
    cancelTween()
    robotId.value = snap.robotId
    Object.assign(state, snapshotWorkcellState(snap.state))
    Object.assign(target, snap.target)
    manualJoints.value = [...snap.joints]
    source.value = snap.source
    time.value = snap.time
    sequence.value = snap.sequence
    evaluation.value = snap.evaluation
    taskPlan.value = snap.taskPlan
    planError.value = snap.planError
    planState.value = snap.planState
    planDirty.value = snap.planDirty
    activePlacementCommitted.value = snap.activePlacementCommitted
    diagnosticReplayActive.value = snap.diagnosticReplayActive
    selectedEventId.value = snap.selectedEventId
    selectedId.value = snap.selectedId
    for (const key of Object.keys(visibility)) delete visibility[key]
    Object.assign(visibility, snap.visibility)
    diagnosticSession.value = null
    diagnosticPaused.value = null
    diagnosticHighlightIds.value = []
    diagnosticEntrySnapshot = null
    recordOperation('diagnostic.exit', robot.value.id, { restored: true })
  }

  /** 诊断移动：沿关节空间直线逐样本检测，默认首碰暂停；可显式继续查看。 */
  function runDiagnosticMove(attempted: number[], kind: 'jog' | 'pose-apply', jointIndex: number | null): void {
    const session = diagnosticSession.value
    if (!session) return
    const from = cloneJoints(manualJoints.value)
    const steps = Math.max(1, armSweepStepCount(robot.value, from, attempted))
    let hit: DiagnosticCollisionRef | null = null
    let hitStep = 0
    for (let step = 1; step <= steps; step += 1) {
      const pose = from.map((value, index) => value + (attempted[index] - value) * (step / steps))
      const found = diagnosticHitsAt(pose)
      if (found) {
        hit = found
        hitStep = step
        break
      }
    }
    diagnosticSeq += 1
    const safeStep = hit ? Math.max(0, hitStep - 1) : steps
    const pausedAt = hit
      ? from.map((value, index) => value + (attempted[index] - value) * (safeStep / steps))
      : null
    const hitPose = hit
      ? from.map((value, index) => value + (attempted[index] - value) * (hitStep / steps))
      : null
    const axis = jointIndex ?? 0
    const record: DiagnosticJogRecord = {
      id: `DIAG-JOG-${String(diagnosticSeq).padStart(4, '0')}`,
      operationId: `DIAG-OP-${String(diagnosticSeq).padStart(4, '0')}`,
      kind,
      commandId: session.entryCommandId,
      simulatedTime: time.value,
      fromJoints: from,
      attemptedJoints: cloneJoints(attempted),
      pausedAtJoints: pausedAt,
      continuedToJoints: null,
      hit,
      hitFromDeg: hit && pausedAt && hitPose ? radToDeg(pausedAt[axis]) : null,
      hitToDeg: hit && hitPose ? radToDeg(hitPose[axis]) : null,
      continued: false,
    }
    manualJoints.value = cloneJoints(hit && pausedAt ? pausedAt : attempted)
    diagnosticPaused.value = hit ? record : null
    diagnosticHighlightIds.value = hit ? [hit.source, hit.targetId] : []
    diagnosticSession.value = { ...session, records: [...session.records, record] }
    recordOperation('diagnostic.jog', robot.value.id, {
      operationId: record.operationId,
      kind,
      commandId: record.commandId ?? '',
      simulatedTime: Math.round(record.simulatedTime * 1000) / 1000,
      hit: hit ? `${hit.source}×${hit.targetId}` : 'none',
      hitFromDeg: record.hitFromDeg ?? '',
      hitToDeg: record.hitToDeg ?? '',
    })
    pulseJointMotion()
  }

  function runDiagnosticJog(index: number, degrees: number): void {
    const joint = robot.value.joints[index]
    if (!diagnosticSession.value || !joint || !Number.isFinite(degrees)) return
    const attempted = cloneJoints(manualJoints.value)
    attempted[index] = clamp(degToRad(degrees), joint.min, joint.max)
    runDiagnosticMove(attempted, 'jog', index)
  }

  /** 首碰暂停后显式继续：把关节写到原本请求的尝试目标并保留“已续看”标记。 */
  function continueDiagnosticJog(): void {
    const session = diagnosticSession.value
    const paused = diagnosticPaused.value
    if (!session || !paused) return
    manualJoints.value = cloneJoints(paused.attemptedJoints)
    diagnosticSession.value = {
      ...session,
      records: session.records.map((record) =>
        record.id === paused.id
          ? { ...record, continued: true, continuedToJoints: cloneJoints(record.attemptedJoints) }
          : record,
      ),
    }
    diagnosticPaused.value = null
    recordOperation('diagnostic.jog', robot.value.id, { operationId: paused.operationId, continued: true })
    pulseJointMotion()
  }

  /** 回放一条诊断记录（从起点的关节路径到暂停/继续后的位置）。 */
  function replayDiagnosticRecord(recordId: string): void {
    const session = diagnosticSession.value
    if (!session) return
    const record = session.records.find((item) => item.id === recordId)
    if (!record) return
    const target = record.continued && record.continuedToJoints
      ? record.continuedToJoints
      : record.pausedAtJoints ?? record.attemptedJoints
    const path: number[][] = []
    const samples = 18
    for (let step = 0; step <= samples; step += 1) {
      path.push(record.fromJoints.map((value, index) => value + (target[index] - value) * (step / samples)))
    }
    tweenManualAlong(path)
  }

  function downloadText(filename: string, content: string): void {
    if (typeof document === 'undefined' || typeof URL === 'undefined' || typeof URL.createObjectURL !== 'function') return
    const blob = new Blob([content], { type: 'application/json;charset=utf-8' })
    const url = URL.createObjectURL(blob)
    const anchor = document.createElement('a')
    anchor.href = url
    anchor.download = filename
    anchor.rel = 'noopener'
    anchor.style.display = 'none'
    document.body.appendChild(anchor)
    anchor.click()
    anchor.remove()
    setTimeout(() => URL.revokeObjectURL(url), 1000)
  }

  /** 保存独立诊断失败样例；固定 permit=false，不授予正常执行许可。 */
  function saveDiagnosticSample(): void {
    const session = diagnosticSession.value
    if (!session) return
    const sample = buildDiagnosticSample({
      session,
      robotId: robot.value.id,
      planId: taskPlan.value?.id ?? reviewPlan.value?.id ?? null,
      exitedAndRestored: false,
    })
    downloadText(`seekdelta-diagnostic-${session.id}.json`, JSON.stringify(sample, null, 2))
    recordOperation('diagnostic.save', robot.value.id, { sessionId: session.id })
  }

  const diagnosticJointOptions = computed(() =>
    robot.value.joints.map((joint, index) => ({
      index,
      id: joint.id,
      label: joint.label,
      minDeg: radToDeg(joint.min),
      maxDeg: radToDeg(joint.max),
      currentDeg: radToDeg(currentJoints.value[index] ?? 0),
    })),
  )
  const diagnosticObstacleOptions = computed(() =>
    (lastFailedTask.value?.request.obstacles ?? []).map((obstacle) => ({
      id: obstacle.id,
      label: `${obstacle.code ?? obstacle.id} · ${obstacle.kind}`,
    })),
  )
  const canGenerateDiagnosticReference = computed(() => {
    if (!diagnosticSession.value) return false
    if (diagnosticReferenceRunning.value) return false
    const failed = lastFailedTask.value
    const current = evaluation.value
    if (!failed || !current || current.permit.normalExecution) return false
    if (current.candidate.generation === 'partial') return true
    const failure = current.candidate.failure
    if (!failure) return false
    return failure.category === 'search-budget-exhausted' || failure.phase === 'path-search'
  })

  function updateDiagnosticReference(id: string, patch: Partial<DiagnosticReferenceRecord>): void {
    const session = diagnosticSession.value
    if (!session) return
    diagnosticSession.value = {
      ...session,
      references: session.references.map((reference) =>
        reference.id === id ? { ...reference, ...patch } : reference,
      ),
    }
  }

  /**
   * 显式生成诊断参考轨迹：只用最近一次失败任务的输入，在隔离副本里忽略选定外部障碍物，
   * 保留自碰撞 / 关节限制 / 其他约束；生成后回到原完整场景复核，并固定为诊断专用。
   */
  function generateDiagnosticReference(ignoredObstacleIds: readonly string[]): void {
    const failed = lastFailedTask.value
    const session = diagnosticSession.value
    if (!failed || !session || !canGenerateDiagnosticReference.value) return
    diagnosticSeq += 1
    const recordId = `DIAG-REF-${String(diagnosticSeq).padStart(4, '0')}`
    const ignoredSet = new Set(ignoredObstacleIds)
    const ignored = failed.request.obstacles.filter((item) => ignoredSet.has(item.id)).map((item) => item.id)
    const request: Omit<PlanRequest, 'robot'> = JSON.parse(JSON.stringify(failed.request))
    request.obstacles = request.obstacles.filter((item) => !ignoredSet.has(item.id))
    const record: DiagnosticReferenceRecord = {
      id: recordId,
      status: 'running',
      ignoredObstacleIds: ignored,
      seed: null,
      budget: { configured: null, actual: null },
      computeMs: null,
      sampling: { sampleInterval: request.sampleInterval ?? null, samples: null },
      exitReason: 'running',
      plan: null,
      filteredEvaluation: null,
      fullEvaluation: null,
      diagnosticOnly: true,
      normalExecutionPermitted: false,
    }
    diagnosticSession.value = { ...session, references: [...session.references, record] }
    diagnosticReferenceRunning.value = true
    const epoch = ++diagnosticEpoch
    const fullScenario: SimulationScenario = JSON.parse(JSON.stringify(failed.scenario))
    recordOperation('diagnostic.reference', failed.robotId, { referenceId: recordId, ignored: ignored.join(',') })
    diagnosticJobs.run({ kind: 'task', robotId: failed.robotId, request }, (reply) => {
      if (epoch !== diagnosticEpoch) return
      diagnosticReferenceRunning.value = false
      const attempts = reply?.kind === 'task' ? reply.searchAttempts ?? [] : []
      const search = summarizeReferenceSearch(attempts)
      const filtered = reply?.kind === 'task' ? markDiagnosticOnly(reply.evaluation) : null
      const plan = reply?.kind === 'task' ? reply.plan : null
      if (reply?.kind !== 'task' || !plan) {
        updateDiagnosticReference(recordId, {
          status: 'failed',
          seed: search.seed,
          budget: search.budget,
          computeMs: reply?.kind === 'task' ? reply.computeMs : null,
          filteredEvaluation: filtered,
          exitReason: filtered?.candidate.failure?.wording ?? t('plan.codes.worker-failed'),
        })
        return
      }
      const robotDef = getRobotDefinition(failed.robotId)
      const fullEvaluation = markDiagnosticOnly(simulate(plan, robotDef, fullScenario, { source: 'auto-planner' }))
      const samples = fullEvaluation.candidate.sequence?.samples.length
        ?? fullEvaluation.candidate.partial?.samples.length
        ?? null
      updateDiagnosticReference(recordId, {
        status: 'complete',
        seed: search.seed,
        budget: search.budget,
        computeMs: reply.computeMs,
        sampling: { sampleInterval: plan.sampleInterval, samples },
        exitReason: fullEvaluation.validation.status === 'passed'
          ? '已生成；原完整场景验证通过，但诊断专用，无正常执行许可'
          : `已生成；原完整场景验证 ${fullEvaluation.validation.status}，诊断专用`,
        plan,
        filteredEvaluation: filtered,
        fullEvaluation,
      })
    })
  }

  function cancelDiagnosticReference(): void {
    if (!diagnosticReferenceRunning.value) return
    diagnosticEpoch += 1
    diagnosticJobs.cancel()
    diagnosticReferenceRunning.value = false
    const session = diagnosticSession.value
    const running = session?.references.find((item) => item.status === 'running')
    if (running) updateDiagnosticReference(running.id, { status: 'cancelled', exitReason: '用户取消计算' })
    recordOperation('diagnostic.reference', robot.value.id, { cancelled: true })
  }

  function resetManualHome(): void {
    if (isPlaying.value || isSettling.value || isDragging.value) return
    if (diagnosticSession.value) {
      runDiagnosticMove(robotHomeJoints(), 'jog', null)
      return
    }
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
    recordManualDeleteEvent(asset, 'button')
    deleteAssetsFromState(new Set([id]))
    recordOperation('asset.delete', id, {
      kind: asset.kind,
      category: asset.category,
      code: asset.code,
    })
    startSettle(start)
    return true
  }

  /** 主动删除也写入历史事件（与越界等自动事件分开），保留删除前的运动 / 支撑 / 姿态。 */
  function recordManualDeleteEvent(asset: AssetInstance | null | undefined, via: 'drag-out' | 'button'): void {
    if (!asset) return
    const runtime = state.assetStates?.[asset.id]
    if (!runtime) return
    appendFallHistory(
      runtime,
      {
        kind: 'manual-delete',
        time: physicsWorld?.elapsed ?? 0,
        objectId: asset.id,
        before: snapshotForHistory({
          motion: runtime.motion,
          support: runtime.support,
          posture: runtime.posture,
          position: asset.position,
          quaternion: asset.quaternion,
        }),
        after: null,
        reason: via === 'drag-out' ? '拖出台面松手删除（主动删除）' : '按钮删除（主动删除）',
      },
      nextFallEventId,
    )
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
      recordManualDeleteEvent(removed, 'drag-out')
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
    invalidateSceneReviews()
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
  ensureRuntimeStates()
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
    planLibrary,
    reviewRecords,
    sceneRevision,
    reviewPlanEntry,
    reviewPlan,
    reviewBlockedCode,
    latestReviewForReviewPlan,
    latestReviewRecord,
    canRevalidateRetainedPlan,
    revalidateRetainedPlan,
    designateBaseline,
    adoptWorkingPlan,
    selectReviewPlan,
    registerExternalPlan,
    planEditor,
    selectedEditorCommandId,
    planEditorError,
    beginPlanEdit,
    applyEditorEdit,
    undoEditorEdit,
    redoEditorEdit,
    selectEditorCommand,
    closePlanEditor,
    planEditorIssues,
    teachPoints,
    teachPointMarkers,
    projectPackageMessage,
    projectPackageIssues,
    exportProjectPackageJson,
    importProjectPackageText,
    projectDraftAvailable,
    saveProjectDraft,
    restoreProjectDraft,
    localReplacementPreview,
    localReplacementError,
    previewLocalReplacement,
    confirmLocalReplacement,
    abandonLocalReplacement,
    continuationMessage,
    continuationAnalysis,
    startContinuationFromInterruption,
    selectedTeachPointId,
    teachPointError,
    addTeachPointFromJog,
    addTeachPointFromPoseCandidate,
    addTeachPointFromPausedFrame,
    duplicateSelectedTeachPoint,
    selectTeachPoint,
    moveTeachPoint,
    removeTeachPointById,
    toggleTeachPointVisibilityById,
    bindSelectedTeachPointAsWaypoint,
    convertSelectedTeachPointToMoveL,
    manualGraspDraft,
    manualGraspActions,
    manualGraspActiveActionId,
    manualGraspActiveTargetMatches,
    manualGraspDraftMatchesActive,
    manualGraspEffectiveId,
    manualGraspExpectedAperture,
    manualGraspRequestFields,
    manualGraspAutoSearch,
    manualGraspAutoFailure,
    manualGraspWorkpiece,
    manualGraspBinding,
    manualGraspStandardPlace,
    manualGraspDerivedPlace,
    manualGraspPlaceHelper,
    manualGraspSeed,
    manualGraspValidation,
    manualGraspResult,
    manualGraspMessage,
    setManualGraspField,
    seedManualGraspFromCandidate,
    applyManualGraspStandardPlacePose,
    clearManualGraspPlaceOverride,
    validateManualGraspDraft,
    saveManualGraspAction,
    selectManualGraspAction,
    deactivateManualGraspAction,
    verifyManualGrasp,
    diagnosticSession,
    diagnosticPaused,
    diagnosticHighlightIds,
    diagnosticReferenceRunning,
    diagnosticJointOptions,
    diagnosticObstacleOptions,
    canGenerateDiagnosticReference,
    enterDiagnosticMode,
    exitDiagnosticMode,
    runDiagnosticJog,
    continueDiagnosticJog,
    replayDiagnosticRecord,
    saveDiagnosticSample,
    generateDiagnosticReference,
    cancelDiagnosticReference,
    validationEvents,
    selectedEvent,
    selectedEventId,
    eventHighlightIds,
    interruptionInfo,
    failedTargetWorld,
    diagnosticMarkers,
    trajectoryTone,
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
    posePreview,
    showPoseCandidate,
    togglePoseCandidate,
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
    activeWorkpieceRuntime,
    assetRuntimeStates,
    reevaluateActiveWorkpiece,
    placeAssetForTest,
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
