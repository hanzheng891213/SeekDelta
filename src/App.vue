<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import CatalogModal from './components/CatalogModal.vue'
import InspectorPanel from './components/InspectorPanel.vue'
import JointPanel from './components/JointPanel.vue'
import LogModal from './components/LogModal.vue'
import ObjectPanel from './components/ObjectPanel.vue'
import PoseSolvePanel from './components/PoseSolvePanel.vue'
import SimulationStage from './components/SimulationStage.vue'
import StageContextMenu, { type StageContextMenuTarget } from './components/StageContextMenu.vue'
import TimelineDock from './components/TimelineDock.vue'
import TopBar from './components/TopBar.vue'
import UiIcon from './components/UiIcon.vue'
import VerificationPanel from './components/VerificationPanel.vue'
import DiagnosticPanel from './components/DiagnosticPanel.vue'
import WorkpieceStatePanel from './components/WorkpieceStatePanel.vue'
import PlanEditorPanel from './components/PlanEditorPanel.vue'
import TeachPointPanel from './components/TeachPointPanel.vue'
import ManualGraspPanel from './components/ManualGraspPanel.vue'
import ProjectPackagePanel from './components/ProjectPackagePanel.vue'
import LocalReplacementPanel from './components/LocalReplacementPanel.vue'
import ContinuationPanel from './components/ContinuationPanel.vue'
import { useWorkcell } from './composables/useWorkcell'
import { SCENE_OBJECTS } from './domain/cell'
import { MIN_WORKBENCH_WIDTH, MAX_WORKBENCH_WIDTH } from './domain/assets'
import type { AssetCategory, AssetKind } from './domain/assets'
import { radToDeg } from './domain/math'
import { localizedStepLabel, useI18n, type MessageKey } from './i18n/messages'
import type { CameraView, SceneRay } from './rendering/WorkcellScene'
import type { RotateAxis } from './simulation/manipulation'

const {
  robot,
  robots,
  cell,
  state,
  sequence,
  theme,
  source,
  isPlaying,
  isSettling,
  manualChecking,
  speed,
  visibility,
  visibleCount,
  target,
  targetFields,
  targetPresets,
  solveFeedback,
  planState,
  planError,
  planRevision,
  planValidated,
  operationLogs,
  solveRuns,
  labelsVisible,
  safetyNotice,
  selectedId,
  selectionInvalid,
  dragDeleteArmed,
  selectedAsset,
  selectionPosition,
  selectionOrientation,
  rotationMode,
  currentJoints,
  currentTcp,
  currentAperture,
  apertureLabel,
  workpieceLabel,
  effectiveAssets,
  currentStepIndex,
  currentStep,
  isComplete,
  runState,
  stepKindLabel,
  tcpEulerDeg,
  activeTime,
  duration,
  targetWorldPosition,
  targetQuaternion,
  targetSupportHalfHeight,
  trajectoryWorldPoints,
  togglePlay,
  resetSequence,
  seek,
  solvePlan,
  setSpeed,
  onJointInput,
  onJointDrag,
  resetManualHome,
  onTargetInput,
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
  selectRobot,
  toggleLock,
  evaluation,
  taskPlan,
  planLibrary,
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
  diagnosticReferenceRunning,
  diagnosticJointOptions,
  diagnosticObstacleOptions,
  canGenerateDiagnosticReference,
  activeWorkpieceRuntime,
  reevaluateActiveWorkpiece,
  placeAssetForTest,
  enterDiagnosticMode,
  exitDiagnosticMode,
  runDiagnosticJog,
  continueDiagnosticJog,
  replayDiagnosticRecord,
  saveDiagnosticSample,
  generateDiagnosticReference,
  cancelDiagnosticReference,
  interruptionInfo,
  failedTargetWorld,
  diagnosticMarkers,
  trajectoryTone,
  selectedEvent,
  selectedEventId,
  eventHighlightIds,
  diagnosticReplayActive,
  diagnosticReplayAvailable,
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
  workspaceWorldPoints,
  workspaceInfo,
  toggleWorkspace,
  playbackAllowed,
} = useWorkcell()

const stageRef = ref<InstanceType<typeof SimulationStage> | null>(null)
const { t, locale } = useI18n()
const activeView = ref<CameraView>('iso')
const trajectoryVisible = ref(false)
const catalogCategory = ref<AssetCategory | null>(null)
const stageMenu = ref<StageContextMenuTarget | null>(null)
const logsOpen = ref(false)
type NoticeTone = 'info' | 'success' | 'warning' | 'danger'
const notice = ref<{ id: string; text: string; tone: NoticeTone }>()
let timeout: ReturnType<typeof setTimeout>
function notify(id: string, text: string, tone: NoticeTone = 'info') {
  clearTimeout(timeout)
  notice.value = { id, text, tone }
  timeout = setTimeout(() => { notice.value = undefined }, tone === 'danger' || tone === 'warning' ? 9000 : 4000)
}
onBeforeUnmount(() => clearTimeout(timeout))
watch(planState, (state, previous) => {
  if (state === 'planning' || state === 'stale') {
    if (notice.value?.id === 'ik-status') notice.value = undefined
    return
  }
  if (previous !== 'planning' && state !== 'error') return
  const { tone, title, detail } = solveFeedback.value
  if (tone !== 'idle') notify('ik-status', title + ' · ' + detail, tone)
})
watch(projectPackageMessage, text => {
  if (!text) return
  notify('project-package-message', text, projectPackageIssues.value.length ? 'danger' : 'info')
  projectPackageMessage.value = null
})
watch(continuationMessage, text => {
  if (!text) return
  notify('continuation-message', text)
  continuationMessage.value = null
})
watch(manualGraspMessage, text => {
  if (!text) return
  const failed = manualGraspValidation.value?.ok === false || manualGraspResult.value?.permit === false
  notify('manual-grasp-message', text, failed ? 'warning' : 'info')
  manualGraspMessage.value = null
})

const pages = {
  scene: ['scene'],
  solve: ['verify', 'pose'],
  teach: ['points', 'grasp', 'continue'],
  edit: ['editor', 'replace'],
  inspect: ['diagnostic', 'runtime'],
  project: ['project'],
  display: [],
} as const
type Page = keyof typeof pages
type Tool = typeof pages[Page][number]
const page = ref<Page>('scene')
const activeTools = ref<Partial<Record<Page, Tool>>>({})
const tool = computed(() => activeTools.value[page.value] ?? pages[page.value][0])
function openPage(next: Page) {
  stageMenu.value = null
  page.value = next
}


const views = computed<Array<{ key: CameraView; label: string; title: string }>>(() => [
  { key: 'iso', label: locale.value === 'zh' ? '轴测' : 'ISO', title: t('app.viewIso') },
  { key: 'front', label: locale.value === 'zh' ? '前视' : 'FRONT', title: t('app.viewFront') },
  { key: 'top', label: locale.value === 'zh' ? '俯视' : 'TOP', title: t('app.viewTop') },
])

const isManual = computed(() => source.value === 'manual')
const partialTimeline = computed(() => {
  const info = interruptionInfo.value
  if (!evaluation.value || evaluation.value.candidate.generation !== 'partial' || !info) return null
  return { count: info.sampleCount, nextMissingTime: info.nextMissingTime }
})
const jointDegrees = computed(() => currentJoints.value.map((value) => radToDeg(value)))

/** 拖动候选：资产、目标，以及未锁定的传送带 / 物料箱。锁定时只可选中，不可拖动。 */
const movableIds = computed(() => {
  const ids = [
    ...state.workpieces.map((asset) => asset.id),
    ...state.obstacles.map((asset) => asset.id),
    'target',
  ]
  if (!state.conveyorLocked) ids.push('conveyor')
  if (!state.binLocked) ids.push('bin')
  return ids
})

const selectedAssetId = computed(() => {
  const id = selectedId.value
  if (!id) return false
  return state.workpieces.some((asset) => asset.id === id) || state.obstacles.some((asset) => asset.id === id)
})
const viewHeading = computed(() => {
  if (isManual.value) return t('app.manualHeading')
  if (planState.value === 'planning') return t('plan.statusPlanning')
  if (planState.value === 'settling') return t('plan.statusSettling')
  if (planState.value === 'stale') return t('app.noPlanHeading')
  if (!currentStep.value) return t('app.noPlanHeading')
  return t('app.stepHeading', {
    index: pad2(currentStepIndex.value + 1),
    total: pad2(sequence.value.steps.length),
    label: localizedStepLabel(currentStep.value.spec.id, currentStep.value.spec.label),
  })
})

const planReason = computed(() => {
  const code = planError.value?.code
  return code ? t(`plan.codes.${code}` as MessageKey) : t('plan.codes.invalid-start')
})

const planStatusText = computed(() => {
  if (planState.value === 'ready') {
    return t('plan.statusReady', { steps: sequence.value.steps.length, duration: duration.value.toFixed(2) })
  }
  if (planState.value === 'planning') return t('plan.statusPlanning')
  if (planState.value === 'settling') return t('plan.statusSettling')
  if (planState.value === 'stale') return t('plan.statusStale')
  return t('plan.statusError', { reason: planReason.value })
})

const planStatusTitle = computed(() => {
  if (planState.value === 'ready') {
    return `${t('plan.readyTitle', {
      steps: sequence.value.steps.length,
      samples: sequence.value.samples.length,
      duration: duration.value.toFixed(2),
    })}${sequence.value.steps.some((step) => (step.waypoints?.length ?? 0) > 2) ? ' · RRT' : ''}${
      planValidated.value ? ` · ${t('app.planValidated')}` : ''
    }`
  }
  if (planState.value === 'error' && planError.value) {
    return `${t('plan.errorPrefix', { reason: planReason.value })} ${planError.value.detail}`
  }
  if (planState.value === 'stale') return t('plan.staleTitle')
  return planStatusText.value
})

const safetyText = computed(() => {
  if (manualChecking.value) return t('safety.checking')
  if (safetyNotice.kind === 'blocked') return `${t('safety.blocked')} · ${safetyNotice.targets}`
  if (safetyNotice.kind === 'limit') return `${t('safety.limit')} · ${safetyNotice.joint}`
  return t('safety.normal')
})

const safetyTitle = computed(() => {
  if (manualChecking.value) return t('safety.checking')
  if (safetyNotice.kind === 'blocked') return t('safety.blockedDetail', { targets: safetyNotice.targets })
  if (safetyNotice.kind === 'limit') {
    return t('safety.limitDetail', {
      joint: safetyNotice.joint,
      min: safetyNotice.min,
      max: safetyNotice.max,
    })
  }
  return t('safety.normal')
})

const selectionInfo = computed(() => {
  const id = selectedId.value
  if (!id) return null
  const orientation = selectionOrientation.value
  if (id === 'target') {
    return {
      code: 'T-01',
      name: t('selection.target'),
      kind: t('scene.target.label'),
      movable: true,
      isTarget: true,
      isAsset: false,
      isConveyor: false,
      rotatable: true,
      orientation,
      position: selectionPosition.value,
      lockState: null as 'locked' | 'unlocked' | null,
      containerCount: null as number | null,
    }
  }
  const asset = selectedAsset.value
  if (asset) {
    return {
      code: asset.code,
      name: t(`assets.${asset.category}.${asset.kind}.name` as MessageKey),
      kind: t(asset.category === 'workpiece' ? 'selection.workpiece' : 'selection.obstacle'),
      movable: true,
      isTarget: false,
      isAsset: true,
      isConveyor: false,
      rotatable: true,
      orientation,
      position: selectionPosition.value,
      lockState: null as 'locked' | 'unlocked' | null,
      containerCount: null as number | null,
    }
  }
  if (id === 'conveyor') {
    return {
      code: 'C-01',
      name: t('scene.conveyor.label'),
      kind: t('objects.workcellGroup'),
      movable: !state.conveyorLocked,
      isTarget: false,
      isAsset: false,
      isConveyor: true,
      rotatable: true,
      orientation: [0, state.conveyorYawDeg, 0] as [number, number, number],
      position: [
        (cell.value.conveyor.startX + cell.value.conveyor.endX) / 2,
        cell.value.conveyor.beltTopY,
        cell.value.conveyor.centerZ,
      ] as [number, number, number],
      lockState: (state.conveyorLocked ? 'locked' : 'unlocked') as 'locked' | 'unlocked',
      containerCount: state.containerCount,
    }
  }
  if (id === 'bin') {
    return {
      code: 'B-01',
      name: t('scene.bin.label'),
      kind: t('objects.workcellGroup'),
      movable: !state.binLocked,
      isTarget: false,
      isAsset: false,
      isConveyor: false,
      rotatable: false,
      orientation: null,
      position: [
        cell.value.bin.position[0],
        cell.value.tableTopY + cell.value.bin.outer[1] / 2,
        cell.value.bin.position[2],
      ] as [number, number, number],
      lockState: (state.binLocked ? 'locked' : 'unlocked') as 'locked' | 'unlocked',
      containerCount: null as number | null,
    }
  }
  const meta = SCENE_OBJECTS.find((item) => item.id === id)
  if (!meta) return null
  return {
    code: meta.code,
    name: id === 'robot' ? robot.value.name : t(`scene.${meta.id}.label`),
    kind: meta.category === 'robot' ? t('objects.robotGroup') : t('objects.workcellGroup'),
    movable: false,
    isTarget: false,
    isAsset: false,
    isConveyor: false,
    rotatable: false,
    orientation: null,
    position: null,
    lockState: null as 'locked' | 'unlocked' | null,
    containerCount: null as number | null,
  }
})

const sampleRate = computed(() =>
  sequence.value.samples.length > 0 ? Math.round(1 / sequence.value.sampleInterval) : 0,
)

const planValidationText = computed(() => {
  if (planState.value !== 'ready') return ''
  return planValidated.value ? t('app.planValidated') : t('app.planValidationFailed')
})

const activeHint = computed(() => {
  if (selectedId.value === 'conveyor') return t('app.hintRotateConveyor')
  if (selectedId.value === 'target') return t('app.hintRotateTarget')
  if (selectedAssetId.value) return t('app.hintRotateSelected')
  return null
})

function pad2(value: number): string {
  return String(value).padStart(2, '0')
}

function fmt(value: number, digits = 3): string {
  return value.toFixed(digits)
}

function selectView(view: CameraView): void {
  activeView.value = view
  stageRef.value?.setView(view)
}

function toggleTrajectory(): void {
  trajectoryVisible.value = !trajectoryVisible.value
  stageRef.value?.setTrajectoryVisible(trajectoryVisible.value)
}

function handleReset(): void {
  resetSequence()
}

function handleSeek(nextTime: number): void {
  seek(nextTime)
}

function handleSpeed(nextSpeed: 0.5 | 1 | 2): void {
  setSpeed(nextSpeed)
}

function openCatalog(category: AssetCategory): void {
  catalogCategory.value = category
}

function handleCatalogAdd(kind: AssetKind): void {
  addAsset(kind)
  catalogCategory.value = null
}

function handleDragStart(id: string, ray: SceneRay): void {
  beginDrag(id, ray)
}

function selectFromStage(id: string | null): void {
  if (id !== null && id.startsWith('teach:')) {
    selectTeachPoint(id.slice('teach:'.length))
    return
  }
  if (id === null) clearSelection()
  else selectObject(id)
}

function exportProjectPackageFile(): void {
  const json = exportProjectPackageJson()
  if (!json) return
  const blob = new Blob([json], { type: 'application/json' })
  const url = URL.createObjectURL(blob)
  const anchor = document.createElement('a')
  anchor.href = url
  anchor.download = 'seekdelta-project.json'
  document.body.appendChild(anchor)
  anchor.click()
  anchor.remove()
  URL.revokeObjectURL(url)
}

function importProjectPackageFile(text: string): void {
  importProjectPackageText(text)
}

function handleRotateAsset(id: string): void {
  // 左栏“旋转 90°”与舞台右键菜单语义一致：立即绕 Y 旋转 90°，而不是仅进入旋转模式。
  selectObject(id)
  rotateSelected(90, 'yaw')
}

function stageMenuTarget(id: string): StageContextMenuTarget | null {
  if (id === 'conveyor') {
    return { id, code: 'C-01', name: t('scene.conveyor.label'), kind: 'conveyor', x: 0, y: 0 }
  }
  const asset = state.workpieces.find((item) => item.id === id) ?? state.obstacles.find((item) => item.id === id)
  if (!asset) return null
  return {
    id,
    code: asset.code,
    name: t(`assets.${asset.category}.${asset.kind}.name` as MessageKey),
    kind: 'asset',
    x: 0,
    y: 0,
  }
}

/** 舞台右键：只对资产（工件/障碍物）与传送带开放旋转/删除菜单。 */
function handleStageContextMenu(id: string, x: number, y: number): void {
  const target = stageMenuTarget(id)
  if (!target) {
    stageMenu.value = null
    return
  }
  selectObject(id)
  stageMenu.value = { ...target, x, y }
}

function handleStageRotate(id: string): void {
  stageMenu.value = null
  selectObject(id)
  rotateSelected(90, 'yaw')
}

function handleStageDelete(id: string): void {
  stageMenu.value = null
  removeAsset(id)
}

function handleSelectRobot(id: string): void {
  selectRobot(id)
}

function handleToggleLock(id: 'conveyor' | 'bin'): void {
  toggleLock(id)
}

function handleRotate(axis: RotateAxis, deltaDeg: number): void {
  rotateSelected(deltaDeg, axis)
}

function isTypingTarget(target: EventTarget | null): boolean {
  if (!(target instanceof HTMLElement)) return false
  if (target.isContentEditable) return true
  return Boolean(target.closest('input, textarea, select, [contenteditable="true"], .timeline-dock, [role="slider"]'))
}

/**
 * 键盘旋转：
 * - 工件/障碍物：←/→ 绕 Z、↑/↓ 绕 X，每次 90°（一次翻一个面）；
 * - 传送带：仅 ←/→ 绕 Y，每次 90°（四向），↑/↓ 忽略；
 * - 目标点：仅 ←/→ 偏航 15°，保持精细调整。
 * 输入框、时间轴与滑块聚焦时不拦截；Esc 取消选择。
 */
function onWindowKeyDown(event: KeyboardEvent): void {
  if (event.defaultPrevented || event.ctrlKey || event.metaKey || event.altKey) return
  if (logsOpen.value || document.querySelector('dialog[open]')) return
  if (isTypingTarget(event.target)) return
  if (event.key === 'Escape') {
    if (selectedId.value) {
      event.preventDefault()
      clearSelection()
    }
    return
  }
  const id = selectedId.value
  if (!id) return
  const isTarget = id === 'target'
  const isAsset = selectedAssetId.value
  const isConveyor = id === 'conveyor'
  if (!isTarget && !isAsset && !isConveyor) return
  if (isConveyor) {
    if (event.key === 'ArrowLeft') {
      event.preventDefault()
      rotateSelected(90, 'yaw')
    } else if (event.key === 'ArrowRight') {
      event.preventDefault()
      rotateSelected(-90, 'yaw')
    }
    return
  }
  if (isTarget) {
    if (event.key === 'ArrowLeft') {
      event.preventDefault()
      rotateSelected(15, 'yaw')
    } else if (event.key === 'ArrowRight') {
      event.preventDefault()
      rotateSelected(-15, 'yaw')
    }
    return
  }
  let axis: RotateAxis = 'yaw'
  let delta = 0
  if (event.key === 'ArrowLeft') {
    axis = 'roll'
    delta = 90
  } else if (event.key === 'ArrowRight') {
    axis = 'roll'
    delta = -90
  } else if (event.key === 'ArrowUp') {
    axis = 'pitch'
    delta = 90
  } else if (event.key === 'ArrowDown') {
    axis = 'pitch'
    delta = -90
  } else return
  event.preventDefault()
  rotateSelected(delta, axis)
}

watch(
  [robot, locale],
  ([next]) => {
    if (typeof document === 'undefined') return
    document.title = t('app.titleForRobot', { robot: next.name })
    document
      .querySelector('meta[name="description"]')
      ?.setAttribute('content', t('app.robotDescription', { robot: next.name, dof: next.dof }))
  },
  { immediate: true },
)

onMounted(() => {
  window.addEventListener('keydown', onWindowKeyDown)
  // V2.0-0 受控验收 / V2.0-6 导入共用的外部方案入口（只登记为复核候选，不自动采用）。
  ;(window as typeof window & { __SEEKDELTA_V20__?: unknown }).__SEEKDELTA_V20__ = {
    registerExternalPlan,
    placeAssetForTest,
    reevaluateActiveWorkpiece,
    // 只读测试辅助：当前目标世界位姿（用于把侧放立方体放到同一落点）与生效的手动抓取请求字段。
    readManualGraspContext: () => ({
      targetWorldPosition: [...targetWorldPosition.value],
      targetYawDeg: target.yawDeg,
      targetQuaternion: [...targetQuaternion.value],
      effectiveId: manualGraspEffectiveId.value,
      request: JSON.parse(JSON.stringify(manualGraspRequestFields.value)) as unknown,
    }),
  }
})

onBeforeUnmount(() => {
  window.removeEventListener('keydown', onWindowKeyDown)
})
</script>

<template>
  <div class="app-shell">
    <TopBar :theme="theme" :cell-id="cell.id" :robot="robot" @update:theme="setTheme">
      <nav class="page-nav" :aria-label="t('nav.pages')">
        <button
          v-for="(_, key) in pages" :key="key" type="button"
          :data-testid="`page-${key}`" :aria-current="page === key ? 'page' : undefined"
          @click="openPage(key)"
        >{{ t(`nav.${key}`) }}</button>
      </nav>
      <template #actions>
        <button type="button" class="logs-shortcut" data-testid="open-logs" aria-haspopup="dialog"
          :aria-label="t('logs.openAria', { count: solveRuns.length })" :title="t('logs.openTitle')" @click="logsOpen = true">
          <UiIcon name="log" :size="15" />{{ t('logs.open') }}
        </button>
      </template>
    </TopBar>

    <main class="workspace" :class="{ 'is-display': page === 'display' }">
      <InspectorPanel
        :tool="tool"
        :tcp-position="currentTcp.position"
        :tcp-euler-deg="tcpEulerDeg"
        :target="target"
        :target-fields="targetFields"
        :target-presets="targetPresets"
        :selection-info="selectionInfo"
        :selection-invalid="selectionInvalid"
        :robot="robot"
        :rotation-mode="Boolean(rotationMode) && rotationMode === selectedId"
        @update-target="onTargetInput"
        @apply-preset="applyTargetPreset"
      >
        <template #joints>
          <JointPanel
            :robot="robot"
            :joint-degrees="jointDegrees"
            :disabled="isPlaying || isSettling"
            @input-joint="onJointInput"
            @drag-joint="onJointDrag"
            @reset-home="resetManualHome"
          />
        </template>
        <template #stage>
          <section class="stage" :aria-label="t('app.stageAria')">
            <SimulationStage
              ref="stageRef"
              :theme="theme"
              :robot="robot"
              :cell="cell"
              :joints="currentJoints"
              :aperture="currentAperture"
              :assets="effectiveAssets"
              :target-world-position="targetWorldPosition"
              :target-quaternion="targetQuaternion"
              :target-support-half-height="targetSupportHalfHeight"
              :visibility="visibility"
              :trajectory-world-points="trajectoryWorldPoints"
              :workspace-world-points="workspaceWorldPoints"
              :workspace-visible="workspaceVisible"
              :event-highlight-ids="eventHighlightIds"
              :trajectory-tone="trajectoryTone"
              :diagnostic-markers="diagnosticMarkers"
              :teach-point-markers="teachPointMarkers"
              :pose-preview="posePreview"
              :selection-id="selectedId"
              :selection-invalid="selectionInvalid"
              :movable-ids="movableIds"
              :labels-visible="labelsVisible"
              :container-count="state.containerCount"
              @select="selectFromStage"
              @drag-start="handleDragStart"
              @drag-move="moveDrag"
              @drag-end="endDrag"
              @rotate="handleRotate"
              @context-menu="handleStageContextMenu"
            />

            <div class="stage-hud stage-hud--top-left">
              <div class="hud-kicker">
                <span class="hud-signal" aria-hidden="true"></span>
                {{ cell.id }}
                <span class="hud-slash">/</span>
                <span class="hud-kicker-tail">{{ robot.dof }}R</span>
              </div>
              <h1>{{ t('app.hudTitle') }}</h1>
              <div class="hud-statusline">
                <span class="run-badge" :class="`is-${runState.key}`" data-testid="run-status" :data-code="runState.code">
                  <template v-if="locale === 'en'">{{ runState.code }} · </template>{{ runState.label }}
                </span>
                <span class="hud-step" data-testid="hud-step">{{ viewHeading }}</span>
              </div>
            </div>

            <div class="stage-status-cluster">
              <div
                class="stage-plan-badge"
                :class="`is-${planState}`"
                :title="planStatusTitle"
                data-testid="plan-status"
                :data-state="planState"
                :data-plan-revision="planRevision"
              >
                {{ page === 'display' && planState === 'stale' ? t('app.noPlanHeading') : planStatusText }}
              </div>
              <button
                type="button"
                v-show="page !== 'display'"
                class="stage-solve-button"
                :class="{ 'is-stale': planState === 'stale' }"
                :disabled="planState === 'planning' || planState === 'settling'"
                :title="t('plan.solveTitle')"
                data-testid="solve-plan"
                @click="solvePlan"
              >
                {{ t('plan.solve') }}
              </button>
              <span
                v-if="planState === 'ready'"
                class="run-badge safety-badge"
                :class="planValidated ? 'is-success' : 'is-danger'"
                :title="planStatusTitle"
                data-testid="plan-validation"
                :data-validated="planValidated"
              >
                {{ planValidationText }}
              </span>
              <span
                class="run-badge safety-badge"
                :class="`is-${safetyNotice.tone}`"
                :title="safetyTitle"
                data-testid="safety-status"
                :data-kind="safetyNotice.kind"
                :data-checking="manualChecking"
              >
                {{ safetyText }}
              </span>
            </div>

            <div class="stage-tools">
              <div class="stage-toolbar" role="group" :aria-label="t('app.cameraViewsAria')">
                <button
                  v-for="view in views"
                  :key="view.key"
                  type="button"
                  class="stage-tool"
                  :aria-pressed="activeView === view.key"
                  :title="view.title"
                  :data-testid="`view-${view.key}`"
                  @click="selectView(view.key)"
                >
                  {{ view.label }}
                </button>
              </div>
              <div class="stage-toolbar stage-toolbar--tools" role="group" :aria-label="t('app.overlaysAria')">
                <button
                  type="button"
                  class="stage-tool stage-tool--icon"
                  :aria-pressed="trajectoryVisible"
                  :title="t('app.trajectoryTitle')"
                  data-testid="toggle-trajectory"
                  @click="toggleTrajectory"
                >
                  <UiIcon name="route" :size="14" />
                  {{ t('app.trajectory') }}
                </button>
                <button
                  type="button"
                  class="stage-tool stage-tool--icon"
                  :aria-pressed="workspaceVisible"
                  :title="t('app.workspaceTitle')"
                  data-testid="toggle-workspace"
                  @click="toggleWorkspace"
                >
                  <UiIcon name="axes" :size="14" />
                  {{ t('app.workspace') }}
                </button>
              </div>
            </div>

            <div v-show="page !== 'display'" class="stage-width stage-toolbar" role="group"
              :aria-label="t('objects.widthAria')" :title="t('objects.widthNote')">
              <button class="stage-tool" type="button" data-testid="width-minus" :aria-label="t('nav.narrow')"
                :disabled="state.workbenchWidth <= MIN_WORKBENCH_WIDTH" @click="setWorkbenchWidth(state.workbenchWidth - 0.05)">−</button>
              <output data-testid="workbench-width-value">{{ t('nav.width') }} {{ state.workbenchWidth.toFixed(2) }} m</output>
              <button class="stage-tool" type="button" data-testid="width-plus" :aria-label="t('nav.widen')"
                :disabled="state.workbenchWidth >= MAX_WORKBENCH_WIDTH" @click="setWorkbenchWidth(state.workbenchWidth + 0.05)">+</button>
            </div>

            <div v-if="workspaceVisible" class="stage-workspace-note" data-testid="workspace-info">
              <strong>
                {{ t('workspace.info', { count: workspaceInfo.sampleCount, seed: workspaceInfo.seedHex, distribution: workspaceInfo.distribution }) }}
              </strong>
              <span>{{ t('workspace.meaning') }}</span>
            </div>

            <div class="stage-readout" :aria-label="t('app.telemetryAria')">
              <div class="readout-cell readout-cell--coordinates">
                <span class="readout-label">{{ t('app.tcpLabel') }}</span>
                <strong class="readout-value">
                  X {{ fmt(currentTcp.position[0]) }}<i>·</i>Y {{ fmt(currentTcp.position[1]) }}<i>·</i>Z {{ fmt(currentTcp.position[2]) }}
                </strong>
              </div>
              <div class="readout-divider" aria-hidden="true"></div>
              <div class="readout-cell">
                <span class="readout-label">{{ t('app.apertureLabel') }}</span>
                <strong class="readout-value">{{ apertureLabel }}</strong>
              </div>
              <div class="readout-divider" aria-hidden="true"></div>
              <div class="readout-cell">
                <span class="readout-label">{{ t('app.workpieceLabel') }}</span>
                <strong class="readout-value">{{ workpieceLabel }}</strong>
              </div>
              <div class="readout-divider readout-divider--hide" aria-hidden="true"></div>
              <div class="readout-cell readout-cell--optional">
                <span class="readout-label">{{ t('app.sampleLabel') }}</span>
                <strong class="readout-value">{{ sequence.samples.length }} <i>·</i> {{ sampleRate }} Hz</strong>
              </div>
              <div class="readout-divider readout-divider--hide" aria-hidden="true"></div>
              <div class="readout-cell readout-cell--optional" data-testid="container-readout">
                <span class="readout-label">{{ t('selection.containerCount') }}</span>
                <strong class="readout-value" data-testid="container-readout-value">{{ String(state.containerCount).padStart(2, '0') }}</strong>
              </div>
            </div>

            <div v-if="activeHint" class="stage-hint" aria-hidden="true" data-testid="stage-hint">
              <span class="hint-key">{{ selectedId === 'conveyor' || selectedId === 'target' ? 'WHEEL / ←→' : 'WHEEL / ←→↑↓' }}</span> {{ activeHint }}
            </div>
            <div v-else class="stage-hint" aria-hidden="true" data-testid="stage-hint">
              <span class="hint-key">LMB</span> {{ t('app.hintRotate') }}
              <span class="hint-sep">/</span>
              <span class="hint-key">RMB</span> {{ t('app.hintPan') }}
              <span class="hint-sep">/</span>
              <span class="hint-key">WHEEL</span> {{ t('app.hintZoom') }}
            </div>
            <div
              v-if="dragDeleteArmed"
              class="stage-trash-note"
              role="status"
              aria-live="polite"
              data-testid="drag-delete-indicator"
            >
              <UiIcon name="trash" :size="16" />
              <span>{{ t('stage.deleteArmed') }}</span>
            </div>

            <div class="stage-corner stage-corner--tl" aria-hidden="true"></div>
            <div class="stage-corner stage-corner--tr" aria-hidden="true"></div>
            <div class="stage-corner stage-corner--bl" aria-hidden="true"></div>
            <div class="stage-corner stage-corner--br" aria-hidden="true"></div>
          </section>

        </template>
        <template #tools>
          <nav v-if="pages[page].length > 1" class="tool-nav" :aria-label="t(`nav.${page}`)">
            <button v-for="item in pages[page]" :key="item" type="button"
              :data-testid="`tool-${item}`" :aria-pressed="tool === item" @click="activeTools[page] = item">
              {{ t(`nav.${item}`) }}
            </button>
          </nav>
        </template>
        <template #panels>
          <ObjectPanel
            v-show="tool === 'scene'"
            :objects="SCENE_OBJECTS"
            :robot="robot"
            :robots="robots"
            :workpieces="state.workpieces"
            :obstacles="state.obstacles"
            :visibility="visibility"
            :visible-count="visibleCount"
            :selected-id="selectedId"
            :active-workpiece-id="state.activeWorkpieceId"
            :conveyor-locked="state.conveyorLocked"
            :bin-locked="state.binLocked"
            :container-count="state.containerCount"
            @select="selectObject"
            @toggle="toggleVisibility"
            @open-catalog="openCatalog"
            @remove-asset="removeAsset"
            @rotate-asset="handleRotateAsset"
            @toggle-lock="handleToggleLock"
            @select-robot="handleSelectRobot"
          />
          <VerificationPanel
            v-show="tool === 'verify'"
            :evaluation="evaluation"
            :plan="taskPlan"
            :selected-event-id="selectedEventId"
            :selected-event="selectedEvent"
            :diagnostic-replay-active="diagnosticReplayActive"
            :diagnostic-replay-available="diagnosticReplayAvailable"
            :auto-solve-enabled="autoSolveEnabled"
            :can-revalidate="canRevalidateRetainedPlan"
            :plan-library="planLibrary"
            :review-plan="reviewPlan"
            :review-plan-entry="reviewPlanEntry"
            :review-blocked-code="reviewBlockedCode"
            :scene-revision="sceneRevision"
            :robot-id="robot.id"
            :latest-review="latestReviewForReviewPlan"
            :latest-review-record="latestReviewRecord"
            :interruption="interruptionInfo"
            :failed-target-world="failedTargetWorld"
            @select-event="selectValidationEvent"
            @diagnostic-replay="startDiagnosticReplay"
            @locate-partial-end="locatePartialEnd"
            @update:auto-solve="setAutoSolveEnabled"
            @revalidate="revalidateRetainedPlan"
            @select-review-plan="selectReviewPlan"
            @designate-baseline="designateBaseline"
            @adopt-working="adoptWorkingPlan"
          />
          <ManualGraspPanel
            v-show="tool === 'grasp'"
            :robot-id="robot.id"
            :robot-name="robot.name"
            :workpiece="manualGraspWorkpiece"
            :auto-search="manualGraspAutoSearch"
            :auto-failure="manualGraspAutoFailure"
            :draft="manualGraspDraft"
            :actions="manualGraspActions"
            :active-action-id="manualGraspActiveActionId"
            :active-effective="manualGraspDraftMatchesActive"
            :active-target-matches="manualGraspActiveTargetMatches"
            :validation="manualGraspValidation"
            :expected-aperture="manualGraspExpectedAperture"
            :result="manualGraspResult"
            :binding="manualGraspBinding"
            :standard-place="manualGraspStandardPlace"
            :derived-place="manualGraspDerivedPlace"
            :place-helper="manualGraspPlaceHelper"
            :seed="manualGraspSeed"
            :disabled="planState === 'planning' || planState === 'settling'"
            :solving="planState === 'planning'"
            @update-field="setManualGraspField"
            @seed-candidate="seedManualGraspFromCandidate"
            @apply-standard-place="applyManualGraspStandardPlacePose"
            @clear-place="clearManualGraspPlaceOverride"
            @validate="validateManualGraspDraft"
            @verify="verifyManualGrasp"
            @save="saveManualGraspAction"
            @select-action="selectManualGraspAction"
            @deactivate="deactivateManualGraspAction"
          />
          <PoseSolvePanel
            v-show="tool === 'pose'"
            :pose-target="poseTarget"
            :pose-result="poseSolveResult"
            :candidate-visible="showPoseCandidate"
            :disabled="planState === 'planning' || planState === 'settling' || isPlaying"
            @update-field="setPoseTargetField"
            @sync-current="syncPoseTargetToCurrent"
            @solve="solvePoseTarget"
            @apply="applyPoseSolve"
            @toggle-candidate="togglePoseCandidate"
          />
          <PlanEditorPanel
            v-show="tool === 'editor'"
            :editor="planEditor"
            :selected-id="selectedEditorCommandId"
            :error="planEditorError"
            :issues="planEditorIssues()"
            :can-begin="Boolean(reviewPlanEntry)"
            @begin="beginPlanEdit"
            @undo="undoEditorEdit"
            @redo="redoEditorEdit"
            @select="selectEditorCommand"
            @edit="applyEditorEdit"
            @close="closePlanEditor"
          />
          <TeachPointPanel
            v-show="tool === 'points'"
            :points="teachPoints"
            :selected-id="selectedTeachPointId"
            :error="teachPointError"
            :editor-active="Boolean(planEditor)"
            @add-jog="addTeachPointFromJog"
            @add-pose="addTeachPointFromPoseCandidate"
            @add-pause="addTeachPointFromPausedFrame"
            @duplicate="duplicateSelectedTeachPoint"
            @select="selectTeachPoint"
            @move="moveTeachPoint"
            @remove="removeTeachPointById"
            @toggle-visibility="toggleTeachPointVisibilityById"
            @convert-waypoints="bindSelectedTeachPointAsWaypoint"
            @convert-movel="convertSelectedTeachPointToMoveL"
          />
          <LocalReplacementPanel
            v-show="tool === 'replace'"
            :editor-active="Boolean(planEditor)"
            :preview="localReplacementPreview"
            :error="localReplacementError"
            :teach-points="teachPoints"
            :command-ids="planEditor?.plan.commands.map((command) => command.id) ?? []"
            @preview="previewLocalReplacement"
            @confirm="confirmLocalReplacement"
            @abandon="abandonLocalReplacement"
          />
          <ContinuationPanel
            v-show="tool === 'continue'"
            :analysis="continuationAnalysis"
            @start="startContinuationFromInterruption"
          />
          <ProjectPackagePanel
            v-show="tool === 'project'"
            :issues="projectPackageIssues"
            :draft-available="projectDraftAvailable"
            @export="exportProjectPackageFile"
            @import="importProjectPackageFile"
            @save-draft="saveProjectDraft"
            @restore-draft="restoreProjectDraft"
          />
          <DiagnosticPanel
            v-show="tool === 'diagnostic'"
            :session="diagnosticSession"
            :paused="diagnosticPaused"
            :joint-options="diagnosticJointOptions"
            :obstacle-options="diagnosticObstacleOptions"
            :reference-running="diagnosticReferenceRunning"
            :can-generate-reference="canGenerateDiagnosticReference"
            :disabled="planState === 'planning' || planState === 'settling' || isPlaying || isSettling"
            @enter="enterDiagnosticMode"
            @exit="exitDiagnosticMode"
            @jog="runDiagnosticJog"
            @continue="continueDiagnosticJog"
            @replay="replayDiagnosticRecord"
            @save="saveDiagnosticSample"
            @generate-reference="generateDiagnosticReference"
            @cancel-reference="cancelDiagnosticReference"
          />
          <WorkpieceStatePanel
            v-show="tool === 'runtime'"
            :runtime="activeWorkpieceRuntime"
            :asset-id="state.activeWorkpieceId"
            :is-settling="isSettling"
            @reevaluate="reevaluateActiveWorkpiece"
          />
        </template>
      </InspectorPanel>
    </main>

    <TimelineDock
      :steps="sequence.steps"
      :current-time="activeTime"
      :duration="duration"
      :is-playing="isPlaying"
      :is-complete="isComplete"
      :is-manual="isManual"
      :speed="speed"
      :current-step-index="currentStepIndex"
      :step-kind-label="stepKindLabel"
      :workpiece-label="workpieceLabel"
      :aperture-label="apertureLabel"
      :can-play="playbackAllowed"
      :diagnostic="diagnosticReplayActive"
      :partial="partialTimeline"
      @toggle-play="togglePlay"
      @reset="handleReset"
      @seek="handleSeek"
      @update:speed="handleSpeed"
    />

    <div v-if="notice" class="work-notice" :data-tone="notice.tone" :data-testid="notice.id"
      :role="notice.tone === 'danger' ? 'alert' : 'status'">
      <UiIcon :name="notice.tone === 'success' ? 'check' : notice.tone === 'info' ? 'info' : 'warn'" :size="16" />
      <span>{{ notice.text }}</span>
      <button type="button" :aria-label="t('nav.close')" @click="notice = undefined">×</button>
    </div>

    <CatalogModal
      v-if="catalogCategory"
      :category="catalogCategory"
      :max-grip-width="robot.gripper.maxGraspWidth"
      @close="catalogCategory = null"
      @add="handleCatalogAdd"
    />
    <LogModal
      v-if="logsOpen"
      :operations="operationLogs"
      :runs="solveRuns"
      @close="logsOpen = false"
    />
    <StageContextMenu
      :menu="stageMenu"
      @rotate="handleStageRotate"
      @delete="handleStageDelete"
      @close="stageMenu = null"
    />
  </div>
</template>
