<script setup lang="ts">
import { computed, nextTick } from 'vue'
import { useMobileDisclosure } from '../composables/useMobileDisclosure'
import { radToDeg, type Vec3 } from '../domain/math'
import type { RobotDefinition } from '../domain/robot'
import { useI18n, type MessageKey } from '../i18n/messages'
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

const { t } = useI18n()
const { isMobile, expanded, toggle } = useMobileDisclosure()
const panelLabel = computed(() => t('joints.heading'))
const toggleLabel = computed(() => t(expanded.value ? 'panel.collapse' : 'panel.expand', { label: panelLabel.value }))
const JOINT_LABEL_KEYS: Record<string, MessageKey> = {
  J1: 'joints.J1.label',
  J2: 'joints.J2.label',
  J3: 'joints.J3.label',
  J4: 'joints.J4.label',
  J5: 'joints.J5.label',
  J6: 'joints.J6.label',
}

function jointLabel(id: string, fallback: string): string {
  const key = JOINT_LABEL_KEYS[id]
  return key ? t(key) : fallback
}

const joints = computed(() =>
  props.robot.joints.map((joint, index) => {
    const min = radToDeg(joint.min)
    const max = radToDeg(joint.max)
    const value = props.jointDegrees[index] ?? 0
    const pct = Math.min(100, Math.max(0, ((value - min) / (max - min)) * 100))
    return {
      ...joint,
      label: jointLabel(joint.id, joint.label),
      index,
      min,
      max,
      value,
      pct,
      axisLetter: axisLetter(joint.axis),
    }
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

async function onRangeInput(index: number, event: Event): Promise<void> {
  const value = readValue(event)
  if (Number.isFinite(value)) emit('input-joint', index, value)
  // 被碰撞防护拒绝或用限位钳位后，把原生输入控件回写到机械臂的真实角度，避免显示与状态脱节。
  await nextTick()
  const input = event.target as HTMLInputElement
  input.value = display(props.jointDegrees[index] ?? 0)
}

async function onNumberChange(index: number, event: Event): Promise<void> {
  const value = readValue(event)
  if (Number.isFinite(value)) emit('input-joint', index, value)
  await nextTick()
  const input = event.target as HTMLInputElement
  input.value = display(props.jointDegrees[index] ?? 0)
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
        <h2 id="joints-heading">{{ t('joints.heading') }}</h2>
      </div>
      <button
        type="button"
        class="panel-toggle"
        :aria-expanded="expanded"
        aria-controls="joints-collapse"
        :aria-label="toggleLabel"
        :title="toggleLabel"
        data-testid="joints-panel-toggle"
        @click="toggle"
      >
        <svg class="panel-toggle-chevron" viewBox="0 0 12 8" aria-hidden="true">
          <path d="M1 1.5 6 6.5l5-5" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="square" />
        </svg>
      </button>
    </header>

    <div
      id="joints-collapse"
      class="mobile-collapse"
      :class="{ 'is-collapsed': isMobile && !expanded }"
      :inert="isMobile && !expanded ? true : undefined"
      :aria-hidden="isMobile && !expanded ? 'true' : undefined"
    >
      <div class="mobile-collapse-inner">
        <div class="joint-toolbar">
          <button
            type="button"
            class="small-action"
            :title="t('joints.homeTitle')"
            data-testid="joints-home"
            @click="emit('reset-home')"
          >
            <UiIcon name="reset" :size="12" />
            {{ t('joints.home') }}
          </button>
        </div>

        <div class="joint-list" :class="{ 'is-disabled': disabled }">
          <div v-for="joint in joints" :key="joint.id" class="joint-row">
            <div class="joint-row-head">
              <span class="joint-id">{{ joint.id }}</span>
              <span class="joint-label">{{ joint.label }}</span>
              <span class="joint-axis" :title="t('joints.axisTitle', { axis: joint.axisLetter })">{{ joint.axisLetter }}</span>
              <span class="joint-value">
                <input
                  class="joint-number"
                  type="number"
                  :value="display(joint.value)"
                  :min="joint.min"
                  :max="joint.max"
                  step="0.5"
                  :disabled="disabled"
                  :aria-label="t('joints.numberAria', { id: joint.id, label: joint.label })"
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
              :aria-label="t('joints.rangeAria', { id: joint.id, label: joint.label })"
              :data-testid="`joint-${joint.id}-range`"
              :style="{ '--pct': `${joint.pct}%` }"
              @input="onRangeInput(joint.index, $event)"
            />
          </div>
        </div>

        <p class="joint-footnote" :class="{ 'is-locked': disabled }" :title="t('joints.footnoteTitle')">
          {{ disabled ? t('joints.locked') : t('joints.footnote') }}
        </p>
      </div>
    </div>
  </section>
</template>

<style scoped>
.joint-panel {
  border-top: 1px solid var(--color-border-subtle);
  padding-top: 13px;
}

.joint-toolbar {
  display: flex;
  justify-content: flex-end;
  margin: -3px 0 7px;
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
  transition:
    background-color var(--motion-fast) ease,
    color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    transform var(--motion-base) var(--ease-out);
}

.small-action:hover {
  color: var(--color-accent);
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
  transform: translateY(-1px);
}

.small-action:hover .ui-icon {
  transform: rotate(-24deg);
}

.small-action .ui-icon {
  transition: transform var(--motion-base) var(--ease-spring);
}

.small-action:active {
  transform: scale(0.96);
}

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
  font-family: var(--font-numeric);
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
  height: 10px;
  margin-top: -3.5px;
  -webkit-appearance: none;
  appearance: none;
  border: 1px solid var(--color-accent-border);
  border-radius: 0;
  background: var(--color-accent);
  box-shadow: 0 0 0 2px var(--color-surface);
  transform: rotate(45deg);
  transition:
    transform var(--motion-fast) var(--ease-spring),
    box-shadow var(--motion-fast) ease;
}

.range:hover::-webkit-slider-thumb {
  transform: rotate(45deg) scale(1.16);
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
  width: 10px;
  height: 10px;
  border: 1px solid var(--color-accent-border);
  border-radius: 0;
  background: var(--color-accent);
  transform: rotate(45deg);
}

.range:hover::-moz-range-thumb {
  transform: rotate(45deg) scale(1.16);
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

@media (max-width: 1024px) {
  .joint-panel {
    padding-top: 12px;
    padding-bottom: 12px;
  }

  .joint-toolbar {
    margin-top: 0;
    margin-bottom: 8px;
  }

  .small-action {
    height: 32px;
    padding: 0 10px;
  }

  .joint-row {
    padding: 5px 0 3px;
  }

  .joint-label {
    font-size: 12.5px;
  }

  .joint-number {
    height: 32px;
    font-size: 12px;
  }

  .range {
    height: 24px;
  }
}
</style>
