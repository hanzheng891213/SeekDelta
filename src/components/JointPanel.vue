<script setup lang="ts">
import { computed } from 'vue'
import { radToDeg, type Vec3 } from '../domain/math'
import type { RobotDefinition } from '../domain/robot'
import UiIcon from './UiIcon.vue'

const props = defineProps<{
  robot: RobotDefinition
  jointDegrees: number[]
  disabled: boolean
}>()

const emit = defineEmits<{
  (event: 'input-joint', index: number, degrees: number): void
  (event: 'reset-home'): void
}>()

const joints = computed(() =>
  props.robot.joints.map((joint, index) => {
    const min = radToDeg(joint.min)
    const max = radToDeg(joint.max)
    const value = props.jointDegrees[index] ?? 0
    const pct = Math.min(100, Math.max(0, ((value - min) / (max - min)) * 100))
    return { ...joint, index, min, max, value, pct, axisLetter: axisLetter(joint.axis) }
  }),
)

function axisLetter(axis: Vec3): string {
  const values = axis.map((value) => Math.abs(value))
  return ['X', 'Y', 'Z'][values.indexOf(Math.max(...values))] ?? '?'
}

function readValue(event: Event): number {
  const target = event.target as HTMLInputElement
  return Number(target.value)
}

function onRangeInput(index: number, event: Event): void {
  const value = readValue(event)
  if (Number.isFinite(value)) emit('input-joint', index, value)
}

function onNumberChange(index: number, event: Event): void {
  const value = readValue(event)
  if (Number.isFinite(value)) emit('input-joint', index, value)
}

function display(value: number): string {
  return (Math.round(value * 10) / 10).toFixed(1)
}
</script>

<template>
  <section class="panel-section joint-panel" aria-labelledby="joints-heading">
    <header class="section-heading">
      <div>
        <span class="eyebrow">AXIS CONTROL</span>
        <h2 id="joints-heading">关节点动</h2>
      </div>
      <button
        type="button"
        class="small-action"
        title="回到预定义安全位并进入手动模式"
        data-testid="joints-home"
        @click="emit('reset-home')"
      >
        <UiIcon name="reset" :size="12" />
        安全位
      </button>
    </header>

    <div class="joint-list" :class="{ 'is-disabled': disabled }">
      <div v-for="joint in joints" :key="joint.id" class="joint-row">
        <div class="joint-row-head">
          <span class="joint-id">{{ joint.id }}</span>
          <span class="joint-label">{{ joint.label }}</span>
          <span class="joint-axis" :title="`局部旋转轴 ${joint.axisLetter}`">{{ joint.axisLetter }}</span>
          <span class="joint-value">
            <input
              class="joint-number"
              type="number"
              :value="display(joint.value)"
              :min="joint.min"
              :max="joint.max"
              step="0.5"
              :disabled="disabled"
              :aria-label="`${joint.id} ${joint.label}角度（度）`"
              :data-testid="`joint-${joint.id}-number`"
              @change="onNumberChange(joint.index, $event)"
            />
            <span class="joint-unit">°</span>
          </span>
        </div>
        <input
          class="range"
          type="range"
          :value="joint.value"
          :min="joint.min"
          :max="joint.max"
          step="0.25"
          :disabled="disabled"
          :aria-label="`${joint.id} ${joint.label}`"
          :data-testid="`joint-${joint.id}-range`"
          :style="{ '--pct': `${joint.pct}%` }"
          @input="onRangeInput(joint.index, $event)"
        />
      </div>
    </div>

    <p class="joint-footnote" :class="{ 'is-locked': disabled }" title="核心计算使用弧度；输入越界会钳位到关节限位。">
      <template v-if="disabled">自动播放中 · 暂停后可接管点动</template>
      <template v-else>单位 ° · 越界钳位限位 · 编辑进入手动示教</template>
    </p>
  </section>
</template>

<style scoped>
.joint-panel {
  border-top: 1px solid var(--color-border-subtle);
  padding-top: 13px;
}

.small-action {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 25px;
  padding: 0 8px;
  border: 1px solid var(--color-border-default);
  border-radius: 1px;
  background: transparent;
  color: var(--color-text-secondary);
  font-family: var(--font-mono);
  font-size: 10px;
  letter-spacing: 0.02em;
  cursor: pointer;
  transition: background 120ms ease, color 120ms ease, border-color 120ms ease;
}

.small-action:hover,
.small-action:focus-visible {
  color: var(--color-accent);
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
}

.small-action:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
}

.joint-list {
  display: flex;
  flex-direction: column;
}

.joint-row {
  padding: 3px 0 2px;
  border-bottom: 1px solid var(--color-border-subtle);
}

.joint-row:last-child {
  border-bottom: none;
}

.joint-row-head {
  display: grid;
  grid-template-columns: 27px minmax(0, 1fr) 18px 59px;
  align-items: center;
  column-gap: 7px;
}

.joint-id {
  display: inline-grid;
  place-items: center;
  width: 27px;
  height: 19px;
  background: var(--color-accent-subtle);
  border-left: 2px solid var(--color-accent);
  color: var(--color-accent);
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 700;
  letter-spacing: 0.02em;
}

.joint-label {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  color: var(--color-text-secondary);
  font-size: 11.5px;
  letter-spacing: 0.015em;
}

.joint-axis {
  display: inline-grid;
  place-items: center;
  width: 17px;
  height: 17px;
  border: 1px solid var(--color-border-subtle);
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
}

.joint-value {
  display: flex;
  align-items: center;
  justify-content: flex-end;
  gap: 2px;
}

.joint-number {
  width: 50px;
  height: 23px;
  padding: 0 3px;
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  background: var(--color-surface-sunken);
  color: var(--color-text-primary);
  font-family: var(--font-mono);
  font-size: 11.5px;
  font-weight: 600;
  text-align: right;
  font-variant-numeric: tabular-nums;
  transition: border-color 120ms ease, background 120ms ease;
}

.joint-number:hover:not(:disabled) {
  border-color: var(--color-border-default);
}

.joint-number:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 1px;
  border-color: var(--color-accent-border);
}

.joint-number:disabled {
  opacity: 0.64;
  cursor: not-allowed;
}

.joint-unit {
  width: 7px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 10px;
}

.range {
  display: block;
  width: 100%;
  height: 15px;
  margin: 1px 0 0;
  padding: 0;
  appearance: none;
  -webkit-appearance: none;
  background: transparent;
  cursor: pointer;
}

.range:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 3px;
  border-radius: 1px;
}

.range::-webkit-slider-runnable-track {
  width: 100%;
  height: 3px;
  border-radius: 0;
  background: linear-gradient(
    to right,
    var(--color-accent) 0 var(--pct),
    var(--color-border-subtle) var(--pct) 100%
  );
}

.range::-webkit-slider-thumb {
  width: 10px;
  height: 14px;
  margin-top: -5.5px;
  -webkit-appearance: none;
  appearance: none;
  border: 1px solid var(--color-accent-border);
  border-radius: 1px;
  background: var(--color-accent);
  box-shadow: 0 0 0 2px var(--color-surface);
}

.range::-moz-range-track {
  height: 3px;
  background: var(--color-border-subtle);
}

.range::-moz-range-progress {
  height: 3px;
  background: var(--color-accent);
}

.range::-moz-range-thumb {
  width: 9px;
  height: 13px;
  border: 1px solid var(--color-accent-border);
  border-radius: 1px;
  background: var(--color-accent);
}

.range:disabled {
  opacity: 0.52;
  cursor: not-allowed;
}

.joint-footnote {
  margin: 5px 2px 0;
  color: var(--color-text-tertiary);
  font-size: 10px;
  line-height: 1.45;
}

.joint-footnote.is-locked {
  color: var(--color-warning);
}
</style>
