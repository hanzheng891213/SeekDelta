<script setup lang="ts">
import { computed, ref } from 'vue'
import type { PlaybackSpeed } from '../composables/useWorkcell'
import type { CompiledStep, MotionStepKind } from '../domain/motion'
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
}>()

const emit = defineEmits<{
  (event: 'toggle-play'): void
  (event: 'reset'): void
  (event: 'seek', time: number): void
  (event: 'update:speed', speed: PlaybackSpeed): void
}>()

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
  props.steps.map((step, index) => {
    const span = Math.max(1e-6, step.endTime - step.startTime)
    const rawFill = props.isManual ? 0 : (props.currentTime - step.startTime) / span
    const fill = Math.min(1, Math.max(0, rawFill))
    const isActive = !props.isManual && index === props.currentStepIndex && !props.isComplete
    const isDone = !props.isManual && (index < props.currentStepIndex || props.isComplete)
    const shortLabel = step.spec.label.replace(/^(夹持|放置后|高位置)/, '')
    return {
      id: step.spec.id,
      index,
      number: pad(index),
      title: step.spec.label,
      kind: kindCaption(step.spec.kind),
      duration: span,
      fillPct: fill * 100,
      isActive,
      isDone,
      shortLabel,
    }
  }),
)

const headline = computed(() => {
  if (props.isManual) return '手动示教 · 关节或 IK 已接管'
  if (props.isComplete && !props.isPlaying) return '任务完成 · 工件已放置到传送带'
  const step = props.steps[props.currentStepIndex]
  const total = String(props.steps.length).padStart(2, '0')
  return step ? `${pad(props.currentStepIndex)} / ${total} · ${step.spec.label}` : '任务序列'
})

const eyebrow = computed(() => {
  if (props.isManual) return 'MOTION SEQUENCE · MANUAL HOLD'
  if (props.isComplete) return 'MOTION SEQUENCE · COMPLETE'
  if (props.isPlaying) return 'MOTION SEQUENCE · RUNNING'
  return 'MOTION SEQUENCE · 50 HZ SAMPLES'
})

const playLabel = computed(() => {
  if (props.isPlaying) return '暂停任务'
  if (props.isComplete) return '重新播放任务'
  return props.isManual ? '播放预置运动序列' : '播放任务'
})

const currentStepNumber = computed(() => (props.isManual ? '--' : pad(Math.max(0, props.currentStepIndex))))
const totalStepNumber = computed(() => String(props.steps.length).padStart(2, '0'))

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
  <footer class="timeline-dock" aria-label="运动序列与回放控制">
    <div class="transport-block">
      <div class="transport-buttons">
        <button
          type="button"
          class="play-button"
          :aria-label="playLabel"
          :title="playLabel"
          data-testid="transport-play"
          @click="emit('toggle-play')"
        >
          <UiIcon :name="isPlaying ? 'pause' : 'play'" :size="18" />
        </button>
        <button
          type="button"
          class="reset-button"
          aria-label="复位任务至初始状态"
          title="复位任务"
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
          <span>夹爪 <b>{{ apertureLabel }}</b></span>
          <span>工件 <b>{{ workpieceLabel }}</b></span>
        </div>
      </div>
    </div>

    <div class="timeline-main">
      <div class="timeline-meta">
        <span class="timeline-label">运动序列 / {{ steps.length }} STEPS · {{ duration.toFixed(2) }} s</span>
        <span class="time-readout" data-testid="timeline-time">{{ formatTime(currentTime) }} <i>/ {{ formatTime(duration) }} s</i></span>
      </div>
      <div
        ref="trackRef"
        class="timeline-track"
        :class="{ 'is-manual': isManual }"
        role="slider"
        tabindex="0"
        aria-label="运动序列时间轴，方向键步进，Home 到起点，End 到终点"
        aria-valuemin="0"
        :aria-valuemax="duration"
        :aria-valuenow="Number(currentTime.toFixed(2))"
        :aria-valuetext="`${formatTime(currentTime)} 秒，共 ${formatTime(duration)} 秒`"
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
          :class="{ 'is-active': segment.isActive, 'is-done': segment.isDone }"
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
        <span>00.00</span>
        <span>03.00</span>
        <span>06.00</span>
        <span>{{ formatTime(duration) }} s</span>
      </div>
    </div>

    <div class="dock-meta">
      <div class="speed-control" role="group" aria-label="回放速率">
        <span>速率</span>
        <button
          v-for="item in speeds"
          :key="item"
          type="button"
          class="speed-button"
          :aria-pressed="speed === item"
          :aria-label="`${item} 倍速`"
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
  </footer>
</template>

<style scoped>
.timeline-dock {
  display: grid;
  grid-template-columns: 366px minmax(0, 1fr) 190px;
  align-items: stretch;
  gap: 18px;
  height: 124px;
  padding: 12px 18px;
  background: var(--dock-bg);
  color: var(--dock-fg);
  border-top: 1px solid var(--color-border-subtle);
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
  transition: background 140ms ease, border-color 140ms ease, transform 100ms ease;
}

.play-button:hover {
  background: var(--color-accent-hover);
  border-color: var(--color-accent-hover);
}

.play-button:active {
  transform: translateY(1px);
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
  transition: color 120ms ease, border-color 120ms ease, background 120ms ease;
}

.reset-button:hover {
  color: var(--color-accent);
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
}

.now-copy {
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
  font-weight: 500;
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
  font-family: var(--font-mono);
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
  transition: border-color 140ms ease, background 140ms ease;
}

.timeline-segment:hover {
  border-color: var(--color-border-default);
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

.segment-fill {
  position: absolute;
  top: 0;
  bottom: 0;
  left: 0;
  background: var(--color-accent-subtle);
  transition: width 80ms linear;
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
  font-family: var(--font-mono);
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
  font-family: var(--font-mono);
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
  font-family: var(--font-mono);
  font-size: 9.5px;
  cursor: pointer;
  transition: color 120ms ease, border-color 120ms ease, background 120ms ease;
}

.speed-button:hover {
  color: var(--color-text-primary);
  border-color: var(--color-border-default);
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
  font-family: var(--font-mono);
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
    grid-template-columns: 324px minmax(0, 1fr) 170px;
    gap: 14px;
    padding-left: 14px;
    padding-right: 14px;
  }

  .now-meta {
    gap: 6px;
  }
}

@media (max-width: 1060px) {
  .timeline-dock {
    grid-template-columns: 300px minmax(0, 1fr) 160px;
  }

  .now-meta > span:last-child {
    display: none;
  }
}
</style>
