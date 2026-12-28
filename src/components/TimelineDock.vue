<script setup lang="ts">
import { computed, ref } from 'vue'
import { useMobileDisclosure } from '../composables/useMobileDisclosure'
import type { PlaybackSpeed } from '../composables/useWorkcell'
import type { CompiledStep, MotionStepKind } from '../domain/motion'
import { localizedStepLabel, useI18n } from '../i18n/messages'
import UiIcon from './UiIcon.vue'

const props = defineProps<{
  steps: CompiledStep[]
  currentTime: number
  duration: number
  isPlaying: boolean
  isComplete: boolean
  isManual: boolean
  speed: PlaybackSpeed
  currentStepIndex: number
  stepKindLabel: string
  workpieceLabel: string
  apertureLabel: string
  canPlay?: boolean
  diagnostic?: boolean
  partial?: { count: number; nextMissingTime: number | null } | null
}>()

const emit = defineEmits<{
  (event: 'toggle-play'): void
  (event: 'reset'): void
  (event: 'seek', time: number): void
  (event: 'update:speed', speed: PlaybackSpeed): void
}>()

const { t } = useI18n()
const { isMobile, expanded, toggle } = useMobileDisclosure()
const trackRef = ref<HTMLDivElement | null>(null)
const speeds: PlaybackSpeed[] = [0.5, 1, 2]
let dragging = false

function pad(index: number): string {
  return String(index + 1).padStart(2, '0')
}

function formatTime(seconds: number): string {
  return Math.max(0, seconds).toFixed(2).padStart(5, '0')
}

function kindCaption(kind: MotionStepKind): string {
  return kind === 'MoveJ' ? 'MOVEJ' : kind === 'MoveL' ? 'MOVEL' : 'GRIP'
}

const segments = computed(() =>
  props.steps.length === 0 && props.partial
    ? [
        {
          id: 'partial-existing',
          index: 0,
          number: 'P',
          title: t('timeline.partialSegmentTitle'),
          kind: 'PART',
          duration: Math.max(1e-6, props.duration),
          fillPct: props.duration > 0 ? Math.min(100, Math.max(0, (props.currentTime / props.duration) * 100)) : 0,
          isActive: props.isPlaying,
          isDone: false,
          partial: true,
        },
      ]
    : props.steps.map((step, index) => {
    const span = Math.max(1e-6, step.endTime - step.startTime)
    const rawFill = props.isManual ? 0 : (props.currentTime - step.startTime) / span
    const fill = Math.min(1, Math.max(0, rawFill))
    const isActive = !props.isManual && index === props.currentStepIndex && !props.isComplete
    const isDone = !props.isManual && (index < props.currentStepIndex || props.isComplete)
    return {
      id: step.spec.id,
      index,
      number: pad(index),
      title: localizedStepLabel(step.spec.id, step.spec.label),
      kind: kindCaption(step.spec.kind),
      duration: span,
      fillPct: fill * 100,
      isActive,
      isDone,
      partial: false,
    }
  }),
)

const headline = computed(() => {
  if (props.isManual) return t('timeline.manualHeadline')
  if (props.steps.length === 0 && props.partial) {
    return t('timeline.partialHeadline', { count: props.partial.count })
  }
  if (props.diagnostic && props.steps.length === 0) return t('verify.diagnosticReplay')
  if (props.isComplete && !props.isPlaying) return t('timeline.completeHeadline')
  const step = props.steps[props.currentStepIndex]
  const total = String(props.steps.length).padStart(2, '0')
  return step
    ? t('timeline.heading', {
        index: pad(props.currentStepIndex),
        total,
        label: localizedStepLabel(step.spec.id, step.spec.label),
      })
    : t('timeline.sequenceFallback')
})

const eyebrow = computed(() => {
  if (props.isManual) return 'MOTION SEQUENCE · MANUAL HOLD'
  if (props.steps.length === 0 && props.partial) return 'MOTION SEQUENCE · PARTIAL SAMPLES · UNVALIDATED'
  if (props.diagnostic && props.steps.length === 0) return 'MOTION SEQUENCE · PARTIAL SAMPLES'
  if (props.isComplete) return 'MOTION SEQUENCE · COMPLETE'
  if (props.isPlaying) return 'MOTION SEQUENCE · RUNNING'
  return 'MOTION SEQUENCE · DYNAMIC PLAN'
})

const playLabel = computed(() => {
  if (props.isPlaying) return t('timeline.pauseTask')
  if (props.canPlay === false) return t('timeline.playSequence')
  if (props.steps.length === 0 && props.partial) return t('verify.playExisting')
  if (props.diagnostic) return t('verify.diagnosticReplay')
  if (props.isComplete) return t('timeline.replayTask')
  return props.isManual || props.steps.length === 0 ? t('timeline.playSequence') : t('timeline.playTask')
})

const currentStepNumber = computed(() => (props.isManual ? '--' : pad(Math.max(0, props.currentStepIndex))))
const totalStepNumber = computed(() => String(props.steps.length).padStart(2, '0'))
const isCollapsed = computed(() => isMobile.value && !expanded.value)
const toggleLabel = computed(() => t(expanded.value ? 'panel.collapse' : 'panel.expand', { label: t('timeline.panelLabel') }))
const scaleTicks = computed(() => [0, 1, 2].map((index) => formatTime((props.duration * index) / 3)))
const partialMissingText = computed(() =>
  props.partial?.nextMissingTime !== null && props.partial?.nextMissingTime !== undefined
    ? props.partial.nextMissingTime.toFixed(3)
    : t('verify.interruptionUnknown'),
)

function emitSeekFromClientX(clientX: number): void {
  const element = trackRef.value
  if (!element) return
  const rect = element.getBoundingClientRect()
  if (rect.width <= 0) return
  const ratio = Math.min(1, Math.max(0, (clientX - rect.left) / rect.width))
  emit('seek', ratio * props.duration)
}

function onPointerDown(event: PointerEvent): void {
  if (event.pointerType === 'mouse' && event.button !== 0) return
  dragging = true
  try {
    trackRef.value?.setPointerCapture(event.pointerId)
  } catch {
    // 某些输入设备不支持指针捕获，仍可单击定位。
  }
  emitSeekFromClientX(event.clientX)
}

function onPointerMove(event: PointerEvent): void {
  if (dragging) emitSeekFromClientX(event.clientX)
}

function onPointerEnd(event: PointerEvent): void {
  if (!dragging) return
  dragging = false
  try {
    if (trackRef.value?.hasPointerCapture(event.pointerId)) trackRef.value.releasePointerCapture(event.pointerId)
  } catch {
    // 释放失败不影响后续单击定位。
  }
}

function onKeyDown(event: KeyboardEvent): void {
  let next: number | null = null
  if (event.key === 'ArrowRight') next = props.currentTime + (event.shiftKey ? 1 : 0.25)
  else if (event.key === 'ArrowLeft') next = props.currentTime - (event.shiftKey ? 1 : 0.25)
  else if (event.key === 'Home') next = 0
  else if (event.key === 'End') next = props.duration
  if (next === null) return
  event.preventDefault()
  emit('seek', Math.min(props.duration, Math.max(0, next)))
}
</script>

<template>
  <footer class="timeline-dock" :class="{ 'is-mobile-collapsed': isCollapsed }" :aria-label="t('timeline.aria')">
    <div class="transport-block">
      <div class="transport-buttons">
        <button
          type="button"
          class="play-button"
          :aria-label="playLabel"
          :title="playLabel"
          :disabled="canPlay === false"
          data-testid="transport-play"
          @click="emit('toggle-play')"
        >
          <UiIcon :name="isPlaying ? 'pause' : 'play'" :size="18" />
        </button>
        <button
          type="button"
          class="reset-button"
          :aria-label="t('timeline.resetAria')"
          :title="t('timeline.resetTitle')"
          data-testid="transport-reset"
          @click="emit('reset')"
        >
          <UiIcon name="reset" :size="15" />
        </button>
      </div>
      <div class="now-copy">
        <span class="eyebrow">{{ eyebrow }}</span>
        <div class="now-title" data-testid="now-playing">{{ headline }}</div>
        <div class="now-meta">
          <span class="kind-chip">{{ stepKindLabel }}</span>
          <span>{{ t('timeline.gripper') }} <b>{{ apertureLabel }}</b></span>
          <span>{{ t('timeline.workpiece') }} <b>{{ workpieceLabel }}</b></span>
        </div>
      </div>
      <button
        type="button"
        class="panel-toggle timeline-panel-toggle"
        :aria-expanded="expanded"
        aria-controls="timeline-collapse"
        :aria-label="toggleLabel"
        :title="toggleLabel"
        data-testid="timeline-panel-toggle"
        @click="toggle"
      >
        <svg class="panel-toggle-chevron" viewBox="0 0 12 8" aria-hidden="true">
          <path d="M1 1.5 6 6.5l5-5" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="square" />
        </svg>
      </button>
    </div>

    <div
      id="timeline-collapse"
      class="timeline-panel mobile-collapse"
      :class="{ 'is-collapsed': isCollapsed }"
      :inert="isCollapsed ? true : undefined"
      :aria-hidden="isCollapsed ? 'true' : undefined"
    >
      <div class="mobile-collapse-inner">
        <div class="timeline-detail-grid">
          <div class="timeline-main">
            <div class="timeline-meta">
              <span class="timeline-label">{{ t('timeline.motionLabel', { count: steps.length, duration: duration.toFixed(2) }) }}</span>
              <span class="time-readout" data-testid="timeline-time">{{ formatTime(currentTime) }} <i>/ {{ formatTime(duration) }} s</i></span>
            </div>
            <div
              ref="trackRef"
              class="timeline-track"
              :class="{ 'is-manual': isManual }"
              role="slider"
              tabindex="0"
              :aria-label="t('timeline.trackAria')"
              aria-valuemin="0"
              :aria-valuemax="duration"
              :aria-valuenow="Number(currentTime.toFixed(2))"
              :aria-valuetext="t('timeline.valueText', { current: formatTime(currentTime), duration: formatTime(duration) })"
              data-testid="timeline-track"
              @pointerdown="onPointerDown"
              @pointermove="onPointerMove"
              @pointerup="onPointerEnd"
              @pointercancel="onPointerEnd"
              @keydown="onKeyDown"
            >
              <div
                v-for="segment in segments"
                :key="segment.id"
                class="timeline-segment"
                :class="{ 'is-active': segment.isActive, 'is-done': segment.isDone, 'is-partial': segment.partial }"
                :data-testid="segment.partial ? 'timeline-partial-segment' : undefined"
                :style="{ flexGrow: segment.duration }"
                :title="`${segment.number} · ${segment.title} · ${segment.kind}`"
                :aria-label="`${segment.number} ${segment.title}`"
              >
                <span class="segment-fill" :style="{ width: `${segment.fillPct}%` }"></span>
                <span class="segment-index">{{ segment.number }}</span>
              </div>
              <span class="playhead" :style="{ left: `${duration > 0 ? Math.min(100, Math.max(0, (currentTime / duration) * 100)) : 0}%` }"></span>
            </div>
            <div class="timeline-scale" aria-hidden="true">
              <span v-for="(tick, index) in scaleTicks" :key="index">{{ tick }}</span>
              <span>{{ formatTime(duration) }} s</span>
            </div>
            <p
              v-if="steps.length === 0 && partial"
              class="timeline-partial-note"
              data-testid="timeline-partial-note"
            >
              {{ t('timeline.partialNote', { count: partial.count, missing: partialMissingText }) }}
            </p>
          </div>

          <div class="dock-meta">
            <div class="speed-control" role="group" :aria-label="t('timeline.speedAria')">
              <span>{{ t('timeline.speed') }}</span>
              <button
                v-for="item in speeds"
                :key="item"
                type="button"
                class="speed-button"
                :aria-pressed="speed === item"
                :aria-label="t('timeline.speedButton', { speed: item })"
                :data-testid="`speed-${item}`"
                @click="emit('update:speed', item)"
              >
                {{ item }}×
              </button>
            </div>
            <div class="step-counter">
              <span class="eyebrow">ACTIVE STEP</span>
              <strong>{{ currentStepNumber }}<i>/{{ totalStepNumber }}</i></strong>
            </div>
          </div>
        </div>
      </div>
    </div>
  </footer>
</template>

<style scoped>
.timeline-dock {
  display: grid;
  grid-template-columns: 366px minmax(0, 1fr);
  align-items: stretch;
  gap: 18px;
  height: 124px;
  padding: 12px 18px;
  background: var(--dock-bg);
  color: var(--dock-fg);
  border-top: 1px solid var(--color-border-subtle);
}

.timeline-panel {
  min-width: 0;
}

.timeline-panel > .mobile-collapse-inner {
  height: 100%;
}

.timeline-detail-grid {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 190px;
  align-items: stretch;
  gap: 18px;
  height: 100%;
}

.transport-block {
  display: flex;
  align-items: center;
  gap: 12px;
  min-width: 0;
  padding-right: 16px;
  border-right: 1px solid var(--color-border-subtle);
}

.transport-buttons {
  display: flex;
  align-items: center;
  gap: 6px;
  flex: none;
}

.play-button {
  display: grid;
  place-items: center;
  width: 44px;
  height: 44px;
  padding: 0;
  border: 1px solid var(--color-accent);
  border-radius: 1px;
  background: var(--color-accent);
  color: var(--color-on-accent);
  cursor: pointer;
  transition:
    background-color var(--motion-fast) var(--ease-out),
    border-color var(--motion-fast) var(--ease-out),
    transform var(--motion-fast) var(--ease-out);
}

.play-button:hover {
  background: var(--color-accent-hover);
  border-color: var(--color-accent-hover);
}

.play-button:disabled {
  border-color: var(--color-border-default);
  background: var(--color-surface-sunken);
  color: var(--color-text-tertiary);
  cursor: not-allowed;
  transform: none;
}

.play-button:active {
  transform: scale(0.98);
  background: var(--color-accent-active);
}

.play-button:focus-visible,
.reset-button:focus-visible,
.speed-button:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
}

.reset-button {
  display: grid;
  place-items: center;
  width: 33px;
  height: 33px;
  padding: 0;
  border: 1px solid var(--color-border-default);
  border-radius: 1px;
  background: transparent;
  color: var(--color-text-secondary);
  cursor: pointer;
  transition:
    color var(--motion-fast) var(--ease-out),
    border-color var(--motion-fast) var(--ease-out),
    background-color var(--motion-fast) var(--ease-out),
    transform var(--motion-fast) var(--ease-out);
}

.reset-button:hover {
  color: var(--color-accent);
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
}

.reset-button:active {
  transform: scale(0.98);
}

.now-copy {
  flex: 1 1 auto;
  min-width: 0;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.now-title {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  color: var(--color-text-primary);
  font-size: 13px;
  line-height: 1.35;
  font-weight: 600;
  letter-spacing: 0.015em;
}

.now-meta {
  display: flex;
  align-items: center;
  gap: 9px;
  color: var(--color-text-tertiary);
  font-size: 10px;
  line-height: 1.35;
  white-space: nowrap;
}

.now-meta b {
  color: var(--color-text-secondary);
  font-family: var(--font-numeric);
  font-weight: 500;
  font-variant-numeric: tabular-nums;
}

.kind-chip {
  padding: 1px 5px;
  border: 1px solid var(--color-border-subtle);
  color: var(--color-accent);
  font-family: var(--font-mono);
  font-size: 8.5px;
  letter-spacing: 0.03em;
}

.timeline-main {
  display: flex;
  flex-direction: column;
  justify-content: center;
  gap: 7px;
  min-width: 0;
}

.timeline-meta {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  gap: 12px;
}

.timeline-label {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9px;
  letter-spacing: 0.055em;
}

.time-readout {
  flex: none;
  color: var(--color-text-primary);
  font-family: var(--font-numeric);
  font-size: 11.5px;
  font-variant-numeric: tabular-nums;
  letter-spacing: 0.01em;
}

.time-readout i {
  color: var(--color-text-tertiary);
  font-style: normal;
}

.timeline-track {
  position: relative;
  display: flex;
  align-items: stretch;
  gap: 3px;
  height: 35px;
  cursor: pointer;
  touch-action: none;
  user-select: none;
}

.timeline-track:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 4px;
}

.timeline-segment {
  position: relative;
  display: flex;
  align-items: center;
  justify-content: center;
  flex-basis: 0;
  min-width: 0;
  overflow: hidden;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
  transition:
    border-color var(--motion-fast) var(--ease-out),
    background-color var(--motion-fast) var(--ease-out),
    opacity var(--motion-fast) var(--ease-out);
}

.timeline-segment:hover {
  border-color: var(--color-border-default);
  opacity: 0.9;
}

.timeline-track.is-manual .timeline-segment {
  opacity: 0.52;
}

.timeline-segment.is-done {
  border-color: var(--color-accent-border);
}

.timeline-segment.is-active {
  border-color: var(--color-accent);
  background: var(--color-accent-subtle);
}

.timeline-segment.is-partial {
  border-style: dashed;
  border-color: var(--color-text-tertiary);
  background: var(--color-surface-sunken);
}

.timeline-segment.is-partial .segment-fill {
  background: var(--color-border-strong);
  opacity: 0.35;
}

.timeline-segment.is-partial .segment-index {
  color: var(--color-text-secondary);
}

.timeline-partial-note {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.45;
  color: var(--color-warning);
}

.segment-fill {
  position: absolute;
  top: 0;
  bottom: 0;
  left: 0;
  background: var(--color-accent-subtle);
  transition: width var(--motion-fast) linear;
}

.timeline-segment.is-done .segment-fill {
  background: var(--color-accent-subtle);
  opacity: 0.72;
}

.timeline-segment.is-active .segment-fill {
  background: var(--color-accent-subtle);
}

.timeline-segment.is-active::after {
  content: '';
  position: absolute;
  left: 0;
  right: 0;
  bottom: -1px;
  height: 2px;
  background: var(--color-accent);
  opacity: 0.6;
}

.segment-index {
  position: relative;
  z-index: 1;
  color: var(--color-text-tertiary);
  font-family: var(--font-numeric);
  font-size: 9.5px;
  line-height: 1;
  letter-spacing: 0.02em;
}

.timeline-segment.is-active .segment-index,
.timeline-segment.is-done .segment-index {
  color: var(--color-accent);
}

.playhead {
  position: absolute;
  top: -5px;
  bottom: -5px;
  z-index: 3;
  width: 2px;
  background: var(--color-highlight);
  transform: translateX(-1px);
  pointer-events: none;
  box-shadow: 0 0 0 1px var(--color-surface);
}

.playhead::before {
  content: '';
  position: absolute;
  top: -2px;
  left: -3px;
  width: 8px;
  height: 8px;
  background: var(--color-highlight);
  transform: rotate(45deg);
}

.timeline-scale {
  display: flex;
  justify-content: space-between;
  color: var(--color-text-tertiary);
  font-family: var(--font-numeric);
  font-size: 8px;
  line-height: 1;
  letter-spacing: 0.03em;
}

.dock-meta {
  display: flex;
  flex-direction: column;
  justify-content: center;
  gap: 9px;
  padding-left: 16px;
  border-left: 1px solid var(--color-border-subtle);
}

.speed-control {
  display: flex;
  align-items: center;
  gap: 4px;
}

.speed-control > span {
  margin-right: 3px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9px;
  letter-spacing: 0.03em;
}

.speed-button {
  flex: 1;
  height: 25px;
  padding: 0;
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  background: transparent;
  color: var(--color-text-tertiary);
  font-family: var(--font-numeric);
  font-size: 9.5px;
  cursor: pointer;
  transition:
    color var(--motion-fast) var(--ease-out),
    border-color var(--motion-fast) var(--ease-out),
    background-color var(--motion-fast) var(--ease-out),
    transform var(--motion-fast) var(--ease-out);
}

.speed-button:hover {
  color: var(--color-text-primary);
  border-color: var(--color-border-default);
}

.speed-button:active {
  transform: scale(0.98);
}

.speed-button[aria-pressed='true'] {
  color: var(--color-accent);
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
}

.step-counter {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  border-top: 1px solid var(--color-border-subtle);
  padding-top: 7px;
}

.step-counter strong {
  color: var(--color-text-primary);
  font-family: var(--font-numeric);
  font-size: 13px;
  line-height: 1;
  font-weight: 550;
  font-variant-numeric: tabular-nums;
}

.step-counter strong i {
  color: var(--color-text-tertiary);
  font-size: 10px;
  font-style: normal;
  font-weight: 400;
}

@media (max-width: 1280px) {
  .timeline-dock {
    grid-template-columns: 324px minmax(0, 1fr);
    gap: 14px;
    padding-left: 14px;
    padding-right: 14px;
  }

  .timeline-detail-grid {
    grid-template-columns: minmax(0, 1fr) 170px;
    gap: 14px;
  }

  .now-meta {
    gap: 6px;
  }
}

@media (max-width: 1060px) {
  .timeline-dock {
    grid-template-columns: 300px minmax(0, 1fr);
  }

  .timeline-detail-grid {
    grid-template-columns: minmax(0, 1fr) 160px;
  }

  .now-meta > span:last-child {
    display: none;
  }
}

@media (max-width: 1024px) {
  .timeline-dock {
    order: 2;
    flex: none;
    grid-template-columns: minmax(0, 1fr);
    gap: 11px;
    height: auto;
    padding: 12px 14px 13px;
  }

  .timeline-detail-grid {
    grid-template-columns: minmax(0, 1fr);
    gap: 11px;
    height: auto;
  }

  .transport-block {
    gap: 12px;
    padding-right: 0;
    padding-bottom: 10px;
    border-right: 0;
    border-bottom: 1px solid var(--color-border-subtle);
    transition:
      padding-bottom var(--motion-base) var(--ease-out),
      border-color var(--motion-fast) var(--ease-out);
  }

  .timeline-dock.is-mobile-collapsed .transport-block {
    padding-bottom: 0;
    border-bottom-color: transparent;
  }

  .timeline-dock.is-mobile-collapsed .now-meta {
    display: none;
  }

  .play-button {
    width: 46px;
    height: 46px;
  }

  .reset-button {
    width: 36px;
    height: 36px;
  }

  .timeline-main {
    gap: 8px;
  }

  .timeline-track {
    height: 38px;
  }

  .dock-meta {
    flex-direction: row;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 8px 18px;
    padding-top: 10px;
    padding-left: 0;
    border-top: 1px solid var(--color-border-subtle);
    border-left: 0;
  }

  .speed-control {
    flex: 1 1 200px;
  }

  .speed-button {
    height: 32px;
  }

  .step-counter {
    flex: 0 1 auto;
    gap: 10px;
    padding-top: 0;
    border-top: 0;
  }
}

@media (max-width: 480px) {
  .now-meta {
    flex-wrap: wrap;
    white-space: normal;
    row-gap: 3px;
  }

  .now-title {
    white-space: normal;
  }
}
</style>
