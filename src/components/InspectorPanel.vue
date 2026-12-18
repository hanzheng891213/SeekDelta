<script setup lang="ts">
import { computed } from 'vue'
import type { IKFeedback } from '../composables/useWorkcell'
import type { Vec3 } from '../domain/math'
import type { TargetField, TargetFieldDefinition, TargetFields, TargetPreset, TargetPresetKey } from '../simulation/preset'
import UiIcon from './UiIcon.vue'

const props = defineProps<{
  tcpPosition: Vec3
  tcpEulerDeg: [number, number, number]
  target: TargetFields
  targetFields: TargetFieldDefinition[]
  targetPresets: TargetPreset[]
  ikFeedback: IKFeedback
}>()

const emit = defineEmits<{
  (event: 'update-target', field: TargetField, value: number): void
  (event: 'apply-preset', key: TargetPresetKey): void
  (event: 'solve'): void
}>()

const activePreset = computed<TargetPresetKey | null>(() => {
  const match = props.targetPresets.find((preset) =>
    (Object.keys(preset.values) as TargetField[]).every((field) => Math.abs(preset.values[field] - props.target[field]) <= 0.011),
  )
  return match?.key ?? null
})

const feedbackIcon = computed(() => {
  if (props.ikFeedback.tone === 'success') return 'check' as const
  if (props.ikFeedback.tone === 'warning' || props.ikFeedback.tone === 'danger') return 'warn' as const
  return 'info' as const
})

function fmt(value: number, digits: number): string {
  const rounded = Math.abs(value) < 0.5 * 10 ** -digits ? 0 : value
  return rounded.toFixed(digits)
}

function fieldDisplay(field: TargetFieldDefinition, value: number): string {
  return fmt(value, field.decimals)
}

function rangePercent(field: TargetFieldDefinition): string {
  const pct = ((props.target[field.key] - field.min) / (field.max - field.min)) * 100
  return `--pct: ${Math.max(0, Math.min(100, pct))}%`
}

function readNumber(event: Event): number {
  return Number((event.target as HTMLInputElement).value)
}

function onRangeInput(field: TargetFieldDefinition, event: Event): void {
  const value = readNumber(event)
  if (Number.isFinite(value)) emit('update-target', field.key, value)
}

function onNumberChange(field: TargetFieldDefinition, event: Event): void {
  const value = readNumber(event)
  if (Number.isFinite(value)) emit('update-target', field.key, value)
}
</script>

<template>
  <aside class="inspector" aria-label="运动学检查器">
    <section class="data-panel pose-panel" aria-labelledby="tcp-heading">
      <header class="section-heading">
        <div>
          <span class="eyebrow">END EFFECTOR · LIVE</span>
          <h2 id="tcp-heading">末端位姿</h2>
        </div>
        <span class="frame-chip">BASE FRAME</span>
      </header>

      <div class="coord-group">
        <div class="coord-caption">
          <span>位置 / POSITION</span>
          <span class="coord-unit">m</span>
        </div>
        <div class="coord-grid">
          <div class="coord-cell">
            <span class="coord-axis">X</span>
            <strong data-testid="tcp-x">{{ fmt(tcpPosition[0], 3) }}</strong>
          </div>
          <div class="coord-cell">
            <span class="coord-axis">Y</span>
            <strong data-testid="tcp-y">{{ fmt(tcpPosition[1], 3) }}</strong>
          </div>
          <div class="coord-cell">
            <span class="coord-axis">Z</span>
            <strong data-testid="tcp-z">{{ fmt(tcpPosition[2], 3) }}</strong>
          </div>
        </div>
      </div>

      <div class="coord-group">
        <div class="coord-caption">
          <span>姿态 / ORIENTATION</span>
          <span class="coord-unit">° · XYZ EULER</span>
        </div>
        <div class="coord-grid">
          <div class="coord-cell">
            <span class="coord-axis">RX</span>
            <strong data-testid="tcp-rx">{{ fmt(tcpEulerDeg[0], 1) }}</strong>
          </div>
          <div class="coord-cell">
            <span class="coord-axis">RY</span>
            <strong data-testid="tcp-ry">{{ fmt(tcpEulerDeg[1], 1) }}</strong>
          </div>
          <div class="coord-cell">
            <span class="coord-axis">RZ</span>
            <strong data-testid="tcp-rz">{{ fmt(tcpEulerDeg[2], 1) }}</strong>
          </div>
        </div>
      </div>

      <div class="frame-note">
        <span class="frame-note-mark" aria-hidden="true"></span>
        工具中心点 TCP · 基座系 · 实时由已存轨迹样本或当前关节角计算
      </div>
    </section>

    <section class="data-panel target-panel" aria-labelledby="target-heading">
      <header class="section-heading">
        <div>
          <span class="eyebrow">INVERSE KINEMATICS</span>
          <h2 id="target-heading">目标位姿 · IK</h2>
        </div>
        <span class="solver-chip">DLS</span>
      </header>

      <div class="preset-row" role="group" aria-label="目标预设">
        <button
          v-for="preset in targetPresets"
          :key="preset.key"
          type="button"
          class="preset-button"
          :class="{ 'is-matching': activePreset === preset.key }"
          :title="preset.hint"
          :data-testid="`preset-${preset.key}`"
          @click="emit('apply-preset', preset.key)"
        >
          {{ preset.label }}
        </button>
      </div>

      <div class="target-fields">
        <div v-for="field in targetFields" :key="field.key" class="target-row">
          <label class="target-label" :for="`target-${field.key}-number`">{{ field.label }}</label>
          <input
            class="range target-range"
            type="range"
            :min="field.min"
            :max="field.max"
            :step="field.step"
            :value="target[field.key]"
            :style="rangePercent(field)"
            :aria-label="`目标 ${field.label}（${field.unit}）`"
            :data-testid="`target-${field.key}-range`"
            @input="onRangeInput(field, $event)"
          />
          <span class="target-value-wrap">
            <input
              :id="`target-${field.key}-number`"
              class="target-number"
              type="number"
              :min="field.min"
              :max="field.max"
              :step="field.step"
              :value="fieldDisplay(field, target[field.key])"
              :data-testid="`target-${field.key}`"
              @change="onNumberChange(field, $event)"
            />
            <span class="target-unit">{{ field.unit }}</span>
          </span>
        </div>
      </div>

      <button type="button" class="solve-button" data-testid="solve-ik" @click="emit('solve')">
        <UiIcon name="target" :size="15" />
        <span>求解并应用</span>
        <span class="solve-button-code">SOLVE IK <i>→</i></span>
      </button>

      <div class="ik-feedback" :class="`tone-${ikFeedback.tone}`" role="status" aria-live="polite" data-testid="ik-status" :data-tone="ikFeedback.tone">
        <span class="feedback-icon"><UiIcon :name="feedbackIcon" :size="14" /></span>
        <div class="feedback-copy">
          <strong>{{ ikFeedback.title }}</strong>
          <p>{{ ikFeedback.detail }}</p>
        </div>
      </div>

      <p class="target-footnote">
        姿态约定：工具 +X 轴垂直向下（<code>R<sub>z</sub>(-90°)</code>），再绕世界 Y 轴旋转 YAW。目标坐标位于基座系，Y 轴向上。
      </p>
    </section>
  </aside>
</template>

<style scoped>
.inspector {
  display: flex;
  flex-direction: column;
  gap: 10px;
  padding: 12px;
  background: var(--color-surface);
  min-width: 0;
  overflow-y: auto;
}

.data-panel {
  padding: 13px 13px 12px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  position: relative;
}

.data-panel::before {
  content: '';
  position: absolute;
  top: -1px;
  left: -1px;
  width: 24px;
  height: 1px;
  background: var(--color-accent);
}

.frame-chip,
.solver-chip {
  align-self: flex-start;
  flex: none;
  padding: 3px 6px;
  border: 1px solid var(--color-border-subtle);
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  letter-spacing: 0.08em;
  line-height: 1.1;
}

.solver-chip {
  color: var(--color-accent);
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
}

.coord-group + .coord-group {
  margin-top: 12px;
  padding-top: 11px;
  border-top: 1px solid var(--color-border-subtle);
}

.coord-caption {
  display: flex;
  justify-content: space-between;
  align-items: baseline;
  margin-bottom: 6px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9px;
  letter-spacing: 0.05em;
}

.coord-unit {
  color: var(--color-text-tertiary);
  font-size: 8.5px;
  letter-spacing: 0.02em;
}

.coord-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 5px;
}

.coord-cell {
  position: relative;
  display: flex;
  flex-direction: column;
  gap: 5px;
  padding: 7px 8px 8px;
  background: var(--color-surface);
  border: 1px solid var(--color-border-subtle);
  min-width: 0;
}

.coord-axis {
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  letter-spacing: 0.08em;
}

.coord-cell strong {
  color: var(--color-text-primary);
  font-family: var(--font-mono);
  font-size: 15px;
  line-height: 1.1;
  font-weight: 550;
  letter-spacing: -0.035em;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}

.frame-note {
  display: flex;
  align-items: flex-start;
  gap: 7px;
  margin-top: 11px;
  padding-top: 9px;
  border-top: 1px solid var(--color-border-subtle);
  color: var(--color-text-tertiary);
  font-size: 10px;
  line-height: 1.55;
}

.frame-note-mark {
  width: 4px;
  height: 4px;
  flex: none;
  margin-top: 4px;
  background: var(--color-accent);
}

.preset-row {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 5px;
  margin-bottom: 12px;
}

.preset-button {
  height: 28px;
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  background: var(--color-surface);
  color: var(--color-text-secondary);
  font-family: inherit;
  font-size: 11px;
  letter-spacing: 0.02em;
  cursor: pointer;
  transition: color 120ms ease, border-color 120ms ease, background 120ms ease;
}

.preset-button:hover,
.preset-button:focus-visible {
  border-color: var(--color-accent-border);
  color: var(--color-accent);
  background: var(--color-accent-subtle);
}

.preset-button.is-matching {
  border-color: var(--color-accent-border);
  color: var(--color-accent);
  background: var(--color-accent-subtle);
}

.preset-button:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
}

.target-fields {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.target-row {
  display: grid;
  grid-template-columns: 31px minmax(0, 1fr) 77px;
  align-items: center;
  column-gap: 8px;
}

.target-label {
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9.5px;
  letter-spacing: 0.04em;
}

.target-range {
  width: 100%;
  height: 17px;
  margin: 0;
  padding: 0;
  appearance: none;
  -webkit-appearance: none;
  background: transparent;
  cursor: pointer;
}

.target-range:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 3px;
}

.target-range::-webkit-slider-runnable-track {
  height: 3px;
  background: linear-gradient(
    to right,
    var(--color-accent) 0 var(--pct),
    var(--color-border-subtle) var(--pct) 100%
  );
}

.target-range::-webkit-slider-thumb {
  width: 9px;
  height: 14px;
  margin-top: -5.5px;
  -webkit-appearance: none;
  appearance: none;
  border: 1px solid var(--color-accent-border);
  border-radius: 1px;
  background: var(--color-accent);
  box-shadow: 0 0 0 2px var(--color-surface-sunken);
}

.target-range::-moz-range-track {
  height: 3px;
  background: var(--color-border-subtle);
}

.target-range::-moz-range-progress {
  height: 3px;
  background: var(--color-accent);
}

.target-range::-moz-range-thumb {
  width: 8px;
  height: 13px;
  border: 1px solid var(--color-accent-border);
  border-radius: 1px;
  background: var(--color-accent);
}

.target-value-wrap {
  display: flex;
  align-items: center;
  justify-content: flex-end;
  gap: 2px;
}

.target-number {
  width: 55px;
  height: 27px;
  padding: 0 4px;
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-family: var(--font-mono);
  font-size: 11.5px;
  font-weight: 550;
  text-align: right;
  font-variant-numeric: tabular-nums;
}

.target-number:hover {
  border-color: var(--color-border-default);
}

.target-number:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 1px;
}

.target-unit {
  width: 15px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9px;
  text-align: right;
}

.solve-button {
  display: flex;
  align-items: center;
  gap: 8px;
  width: 100%;
  height: 38px;
  margin-top: 13px;
  padding: 0 10px 0 12px;
  border: 1px solid var(--color-accent);
  border-radius: 1px;
  background: var(--color-accent);
  color: var(--color-on-accent);
  font-family: inherit;
  font-size: 12px;
  font-weight: 650;
  letter-spacing: 0.03em;
  cursor: pointer;
  transition: background 140ms ease, border-color 140ms ease;
}

.solve-button:hover {
  background: var(--color-accent-hover);
  border-color: var(--color-accent-hover);
}

.solve-button:active {
  background: var(--color-accent-active);
}

.solve-button:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
}

.solve-button-code {
  margin-left: auto;
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 600;
  letter-spacing: 0.06em;
  opacity: 0.78;
}

.solve-button-code i {
  font-style: normal;
  margin-left: 3px;
}

.ik-feedback {
  display: flex;
  gap: 8px;
  margin-top: 10px;
  padding: 8px 9px;
  border: 1px solid var(--color-border-subtle);
  border-left-width: 2px;
  background: var(--color-surface);
}

.feedback-icon {
  flex: none;
  padding-top: 1px;
}

.feedback-copy {
  min-width: 0;
}

.feedback-copy strong {
  display: block;
  font-size: 11.5px;
  line-height: 1.3;
  font-weight: 650;
  letter-spacing: 0.01em;
}

.feedback-copy p {
  margin: 4px 0 0;
  font-size: 10px;
  line-height: 1.55;
  color: var(--color-text-tertiary);
}

.ik-feedback.tone-idle {
  border-left-color: var(--color-border-default);
  color: var(--color-text-secondary);
}

.ik-feedback.tone-idle .feedback-icon {
  color: var(--color-text-tertiary);
}

.ik-feedback.tone-success {
  background: var(--color-success-surface);
  border-color: var(--color-success-border);
  border-left-color: var(--color-success-solid);
}

.ik-feedback.tone-success .feedback-icon,
.ik-feedback.tone-success strong {
  color: var(--color-success);
}

.ik-feedback.tone-warning {
  background: var(--color-warning-surface);
  border-color: var(--color-warning-border);
  border-left-color: var(--color-warning-solid);
}

.ik-feedback.tone-warning .feedback-icon,
.ik-feedback.tone-warning strong {
  color: var(--color-warning);
}

.ik-feedback.tone-warning .feedback-copy p {
  color: var(--color-text-secondary);
}

.ik-feedback.tone-danger {
  background: var(--color-danger-surface);
  border-color: var(--color-danger-border);
  border-left-color: var(--color-danger-solid);
}

.ik-feedback.tone-danger .feedback-icon,
.ik-feedback.tone-danger strong {
  color: var(--color-danger);
}

.ik-feedback.tone-danger .feedback-copy p {
  color: var(--color-text-secondary);
}

.target-footnote {
  margin: 8px 0 0;
  color: var(--color-text-tertiary);
  font-size: 9.5px;
  line-height: 1.6;
}

.target-footnote code {
  padding: 1px 3px;
  background: var(--color-surface);
  border: 1px solid var(--color-border-subtle);
  color: var(--color-text-secondary);
  font-family: var(--font-mono);
  font-size: 9px;
  white-space: nowrap;
}
</style>
