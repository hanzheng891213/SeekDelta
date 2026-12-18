<script setup lang="ts">
import { computed, ref } from 'vue'
import InspectorPanel from './components/InspectorPanel.vue'
import JointPanel from './components/JointPanel.vue'
import ObjectPanel from './components/ObjectPanel.vue'
import SimulationStage from './components/SimulationStage.vue'
import TimelineDock from './components/TimelineDock.vue'
import TopBar from './components/TopBar.vue'
import UiIcon from './components/UiIcon.vue'
import { useWorkcell } from './composables/useWorkcell'
import { SCENE_OBJECTS } from './domain/cell'
import { radToDeg } from './domain/math'
import type { CameraView } from './rendering/WorkcellScene'
import {
  PRESET_TRAJECTORY_WORLD,
  TARGET_FIELDS,
  TARGET_PRESETS,
} from './simulation/preset'

const {
  robot,
  cell,
  sequence,
  theme,
  source,
  isPlaying,
  speed,
  visibility,
  visibleCount,
  target,
  ikFeedback,
  currentJoints,
  currentTcp,
  currentAperture,
  apertureLabel,
  workpieceLabel,
  workpiecePose,
  currentStepIndex,
  currentStep,
  isComplete,
  runState,
  stepKindLabel,
  tcpEulerDeg,
  activeTime,
  targetWorldPosition,
  targetQuaternion,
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
} = useWorkcell()

const stageRef = ref<InstanceType<typeof SimulationStage> | null>(null)
const activeView = ref<CameraView>('iso')
const axesVisible = ref(true)
const trajectoryVisible = ref(false)

const views: Array<{ key: CameraView; label: string; title: string }> = [
  { key: 'iso', label: 'ISO', title: '轴测视角' },
  { key: 'front', label: 'FRONT', title: '前视视角' },
  { key: 'top', label: 'TOP', title: '俯视视角' },
]

const isManual = computed(() => source.value === 'manual')
const jointDegrees = computed(() => currentJoints.value.map((value) => radToDeg(value)))
const viewHeading = computed(() => {
  if (isManual.value) return 'MANUAL JOG · 手动示教'
  return `${pad2(currentStepIndex.value + 1)} / ${pad2(sequence.steps.length)} · ${currentStep.value.spec.label}`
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

function handleSeek(time: number): void {
  seek(time)
}

function handleSpeed(nextSpeed: 0.5 | 1 | 2): void {
  setSpeed(nextSpeed)
}
</script>

<template>
  <div class="app-shell">
    <TopBar :theme="theme" :cell-id="cell.id" @update:theme="setTheme" />

    <main class="workspace">
      <aside class="left-rail" aria-label="场景对象与关节控制">
        <ObjectPanel
          :objects="SCENE_OBJECTS"
          :visibility="visibility"
          :visible-count="visibleCount"
          @toggle="toggleVisibility"
        />
        <JointPanel
          :robot="robot"
          :joint-degrees="jointDegrees"
          :disabled="isPlaying"
          @input-joint="onJointInput"
          @reset-home="resetManualHome"
        />
      </aside>

      <section class="stage" aria-label="三维仿真视口与实时遥测">
        <SimulationStage
          ref="stageRef"
          :theme="theme"
          :joints="currentJoints"
          :aperture="currentAperture"
          :workpiece-pose="workpiecePose"
          :target-world-position="targetWorldPosition"
          :target-quaternion="targetQuaternion"
          :visibility="visibility"
          :trajectory-world-points="PRESET_TRAJECTORY_WORLD"
        />

        <div class="stage-vignette" aria-hidden="true"></div>

        <div class="stage-hud stage-hud--top-left">
          <div class="hud-kicker">
            <span class="hud-signal" aria-hidden="true"></span>
            DIGITAL TWIN / {{ cell.id }}
            <span class="hud-slash">/</span>
            6R WORKCELL
          </div>
          <h1>抓取—放置作业单元</h1>
          <div class="hud-statusline">
            <span class="run-badge" :class="`is-${runState.key}`" data-testid="run-status">
              {{ runState.code }} · {{ runState.label }}
            </span>
            <span class="hud-step" data-testid="hud-step">{{ viewHeading }}</span>
          </div>
        </div>

        <div class="stage-tools">
          <div class="stage-toolbar" role="group" aria-label="相机视角">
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
          <div class="stage-toolbar stage-toolbar--tools" role="group" aria-label="场景叠加层">
            <button
              type="button"
              class="stage-tool stage-tool--icon"
              :aria-pressed="axesVisible"
              title="显示/隐藏基座坐标系"
              data-testid="toggle-axes"
              @click="toggleAxes"
            >
              <UiIcon name="axes" :size="14" />
              坐标轴
            </button>
            <button
              type="button"
              class="stage-tool stage-tool--icon"
              :aria-pressed="trajectoryVisible"
              title="显示/隐藏预计算 TCP 轨迹"
              data-testid="toggle-trajectory"
              @click="toggleTrajectory"
            >
              <UiIcon name="route" :size="14" />
              轨迹
            </button>
          </div>
        </div>

        <div class="stage-readout" aria-label="实时状态">
          <div class="readout-cell readout-cell--coordinates">
            <span class="readout-label">TCP · 基座系 / m</span>
            <strong class="readout-value">
              X {{ fmt(currentTcp.position[0]) }}<i>·</i>Y {{ fmt(currentTcp.position[1]) }}<i>·</i>Z {{ fmt(currentTcp.position[2]) }}
            </strong>
          </div>
          <div class="readout-divider" aria-hidden="true"></div>
          <div class="readout-cell">
            <span class="readout-label">夹爪开度</span>
            <strong class="readout-value">{{ apertureLabel }}</strong>
          </div>
          <div class="readout-divider" aria-hidden="true"></div>
          <div class="readout-cell">
            <span class="readout-label">工件状态</span>
            <strong class="readout-value">{{ workpieceLabel }}</strong>
          </div>
          <div class="readout-divider readout-divider--hide" aria-hidden="true"></div>
          <div class="readout-cell readout-cell--optional">
            <span class="readout-label">样本 / 采样</span>
            <strong class="readout-value">{{ sequence.samples.length }} <i>·</i> 50 Hz</strong>
          </div>
        </div>

        <div class="stage-hint" aria-hidden="true">
          <span class="hint-key">LMB</span> 旋转
          <span class="hint-sep">/</span>
          <span class="hint-key">RMB</span> 平移
          <span class="hint-sep">/</span>
          <span class="hint-key">WHEEL</span> 缩放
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
        :target-presets="TARGET_PRESETS"
        :ik-feedback="ikFeedback"
        @update-target="onTargetInput"
        @apply-preset="applyTargetPreset"
        @solve="solveTarget"
      />
    </main>

    <TimelineDock
      :steps="sequence.steps"
      :current-time="activeTime"
      :duration="sequence.duration"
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
  </div>
</template>
