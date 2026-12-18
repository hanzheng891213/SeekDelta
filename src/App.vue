<script setup lang="ts">
import { computed, ref } from 'vue'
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
import { TARGET_FIELDS } from './simulation/preset'

const {
  robot,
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
  targetPresets,
  ikFeedback,
  planState,
  planError,
  planRevision,
  safetyNotice,
  selectedId,
  selectionInvalid,
  selectedAsset,
  selectionPosition,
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
  beginDrag,
  moveDrag,
  endDrag,
  rotateSelected,
  setWorkbenchWidth,
  addAsset,
  removeAsset,
} = useWorkcell()

const stageRef = ref<InstanceType<typeof SimulationStage> | null>(null)
const { t } = useI18n()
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
const movableIds = computed(() => [
  ...state.workpieces.map((asset) => asset.id),
  ...state.obstacles.map((asset) => asset.id),
  'target',
])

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
    })}${sequence.value.steps.some((step) => (step.waypoints?.length ?? 0) > 2) ? ' · RRT' : ''}`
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
  if (id === 'target') {
    return {
      code: 'T-01',
      name: t('selection.target'),
      kind: t('scene.target.label'),
      movable: true,
      isTarget: true,
      position: selectionPosition.value,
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
      position: selectionPosition.value,
    }
  }
  const meta = SCENE_OBJECTS.find((item) => item.id === id)
  if (!meta) return null
  return {
    code: meta.code,
    name: t(`scene.${meta.id}.label`),
    kind: meta.category === 'robot' ? t('objects.robotGroup') : t('objects.workcellGroup'),
    movable: false,
    isTarget: false,
    position: null,
  }
})

const sampleRate = computed(() =>
  sequence.value.samples.length > 0 ? Math.round(1 / sequence.value.sampleInterval) : 0,
)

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
</script>

<template>
  <div class="app-shell">
    <TopBar :theme="theme" :cell-id="cell.id" @update:theme="setTheme" />

    <main class="workspace">
      <aside class="left-rail" :aria-label="t('app.workspaceAria')">
        <ObjectPanel
          :objects="SCENE_OBJECTS"
          :workpieces="state.workpieces"
          :obstacles="state.obstacles"
          :visibility="visibility"
          :visible-count="visibleCount"
          :selected-id="selectedId"
          :active-workpiece-id="state.activeWorkpieceId"
          :workbench-width="state.workbenchWidth"
          @select="selectObject"
          @toggle="toggleVisibility"
          @open-catalog="openCatalog"
          @remove-asset="removeAsset"
          @update:workbench-width="setWorkbenchWidth"
        />
        <JointPanel
          :robot="robot"
          :joint-degrees="jointDegrees"
          :disabled="isPlaying"
          @input-joint="onJointInput"
          @reset-home="resetManualHome"
        />
      </aside>

      <section class="stage" :aria-label="t('app.stageAria')">
        <SimulationStage
          ref="stageRef"
          :theme="theme"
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
          @select="selectFromStage"
          @drag-start="handleDragStart"
          @drag-move="moveDrag"
          @drag-end="endDrag"
        />

        <div class="stage-vignette" aria-hidden="true"></div>

        <div class="stage-hud stage-hud--top-left">
          <div class="hud-kicker">
            <span class="hud-signal" aria-hidden="true"></span>
             DIGITAL TWIN / {{ cell.id }}
            <span class="hud-slash">/</span>
            <span class="hud-kicker-tail">6R WORKCELL</span>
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
        </div>

        <div class="stage-hint" aria-hidden="true">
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
        :target-fields="TARGET_FIELDS"
        :target-presets="targetPresets"
        :ik-feedback="ikFeedback"
        :selection-info="selectionInfo"
        :selection-invalid="selectionInvalid"
        @update-target="onTargetInput"
        @apply-preset="applyTargetPreset"
        @solve="solveTarget"
        @rotate-selected="rotateSelected"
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
