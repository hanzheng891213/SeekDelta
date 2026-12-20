<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import CatalogModal from './components/CatalogModal.vue'
import InspectorPanel from './components/InspectorPanel.vue'
import JointPanel from './components/JointPanel.vue'
import ObjectPanel from './components/ObjectPanel.vue'
import SimulationStage from './components/SimulationStage.vue'
import TimelineDock from './components/TimelineDock.vue'
import TopBar from './components/TopBar.vue'
import UiIcon from './components/UiIcon.vue'
import { useWorkcell } from './composables/useWorkcell'
import { SCENE_OBJECTS } from './domain/cell'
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
  speed,
  visibility,
  visibleCount,
  target,
  targetFields,
  targetPresets,
  ikFeedback,
  planState,
  planError,
  planRevision,
  planValidated,
  labelsVisible,
  safetyNotice,
  selectedId,
  selectionInvalid,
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
  setSpeed,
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
} = useWorkcell()

const stageRef = ref<InstanceType<typeof SimulationStage> | null>(null)
const { t, locale } = useI18n()
const activeView = ref<CameraView>('iso')
const axesVisible = ref(true)
const trajectoryVisible = ref(false)
const catalogCategory = ref<AssetCategory | null>(null)

const views = computed<Array<{ key: CameraView; label: string; title: string }>>(() => [
  { key: 'iso', label: 'ISO', title: t('app.viewIso') },
  { key: 'front', label: 'FRONT', title: t('app.viewFront') },
  { key: 'top', label: 'TOP', title: t('app.viewTop') },
])

const isManual = computed(() => source.value === 'manual')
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
const selectedRotatable = computed(() => selectedAssetId.value || selectedId.value === 'target')

const viewHeading = computed(() => {
  if (isManual.value) return t('app.manualHeading')
  if (planState.value === 'planning') return t('plan.statusPlanning')
  if (planState.value === 'settling') return t('plan.statusSettling')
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
  return planStatusText.value
})

const safetyText = computed(() => {
  if (safetyNotice.kind === 'blocked') return `${t('safety.blocked')} · ${safetyNotice.targets}`
  if (safetyNotice.kind === 'limit') return `${t('safety.limit')} · ${safetyNotice.joint}`
  return t('safety.normal')
})

const safetyTitle = computed(() => {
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
      rotatable: false,
      orientation: null,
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
  if (selectedRotatable.value) return t('app.hintRotateSelected')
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

function toggleAxes(): void {
  axesVisible.value = !axesVisible.value
  stageRef.value?.setAxesVisible(axesVisible.value)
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
  if (id === null) clearSelection()
  else selectObject(id)
}

function handleRotateAsset(id: string): void {
  startRotation(id)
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
 * 选中工件 / 障碍物 / 目标后的键盘旋转：←/→ 偏航、↑/↓ 俯仰、Shift+←/→ 翻滚。
 * 输入框、时间轴与滑块聚焦时不拦截；Esc 取消选择。
 */
function onWindowKeyDown(event: KeyboardEvent): void {
  if (event.defaultPrevented || event.ctrlKey || event.metaKey || event.altKey) return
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
  if (!isTarget && !isAsset) return
  let axis: RotateAxis = 'yaw'
  let delta = 0
  if (event.key === 'ArrowLeft') delta = 15
  else if (event.key === 'ArrowRight') delta = -15
  else if (event.key === 'ArrowUp') {
    axis = 'pitch'
    delta = 15
  } else if (event.key === 'ArrowDown') {
    axis = 'pitch'
    delta = -15
  } else return
  if (event.shiftKey && axis === 'yaw') axis = 'roll'
  if (isTarget && axis !== 'yaw') return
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
})

onBeforeUnmount(() => {
  window.removeEventListener('keydown', onWindowKeyDown)
})
</script>

<template>
  <div class="app-shell">
    <TopBar :theme="theme" :cell-id="cell.id" :robot="robot" @update:theme="setTheme" />

    <main class="workspace">
      <aside class="left-rail" :aria-label="t('app.workspaceAria')">
        <JointPanel
          :robot="robot"
          :joint-degrees="jointDegrees"
          :disabled="isPlaying"
          @input-joint="onJointInput"
          @reset-home="resetManualHome"
        />
        <ObjectPanel
          :objects="SCENE_OBJECTS"
          :robot="robot"
          :robots="robots"
          :workpieces="state.workpieces"
          :obstacles="state.obstacles"
          :visibility="visibility"
          :visible-count="visibleCount"
          :selected-id="selectedId"
          :active-workpiece-id="state.activeWorkpieceId"
          :workbench-width="state.workbenchWidth"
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
          @update:workbench-width="setWorkbenchWidth"
        />
      </aside>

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
        />

        <div class="stage-vignette" aria-hidden="true"></div>

        <div class="stage-hud stage-hud--top-left">
          <div class="hud-kicker">
            <span class="hud-signal" aria-hidden="true"></span>
             DIGITAL TWIN / {{ cell.id }}
            <span class="hud-slash">/</span>
            <span class="hud-kicker-tail">{{ robot.dof }}R WORKCELL</span>
          </div>
          <h1>{{ t('app.hudTitle') }}</h1>
          <div class="hud-statusline">
            <span class="run-badge" :class="`is-${runState.key}`" data-testid="run-status">
              {{ runState.code }} · {{ runState.label }}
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
            {{ planStatusText }}
          </div>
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
              :aria-pressed="axesVisible"
              :title="t('app.axesTitle')"
              data-testid="toggle-axes"
              @click="toggleAxes"
            >
              <UiIcon name="axes" :size="14" />
              {{ t('app.axes') }}
            </button>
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
          </div>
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
          <span class="hint-key">WHEEL / ←→↑↓</span> {{ activeHint }}
        </div>
        <div v-else class="stage-hint" aria-hidden="true" data-testid="stage-hint">
          <span class="hint-key">LMB</span> {{ t('app.hintRotate') }}
          <span class="hint-sep">/</span>
          <span class="hint-key">RMB</span> {{ t('app.hintPan') }}
          <span class="hint-sep">/</span>
          <span class="hint-key">WHEEL</span> {{ t('app.hintZoom') }}
        </div>

        <div class="stage-corner stage-corner--tl" aria-hidden="true"></div>
        <div class="stage-corner stage-corner--tr" aria-hidden="true"></div>
        <div class="stage-corner stage-corner--bl" aria-hidden="true"></div>
        <div class="stage-corner stage-corner--br" aria-hidden="true"></div>
      </section>

      <InspectorPanel
        :tcp-position="currentTcp.position"
        :tcp-euler-deg="tcpEulerDeg"
        :target="target"
        :target-fields="targetFields"
        :target-presets="targetPresets"
        :ik-feedback="ikFeedback"
        :selection-info="selectionInfo"
        :selection-invalid="selectionInvalid"
        :robot="robot"
        :rotation-mode="Boolean(rotationMode) && rotationMode === selectedId"
        @update-target="onTargetInput"
        @apply-preset="applyTargetPreset"
        @solve="solveTarget"
      />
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
      @toggle-play="togglePlay"
      @reset="handleReset"
      @seek="handleSeek"
      @update:speed="handleSpeed"
    />

    <CatalogModal
      v-if="catalogCategory"
      :category="catalogCategory"
      :max-grip-width="robot.gripper.maxGraspWidth"
      @close="catalogCategory = null"
      @add="handleCatalogAdd"
    />
  </div>
</template>
