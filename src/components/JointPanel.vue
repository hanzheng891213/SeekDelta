<script setup lang="ts">
import { computed, nextTick } from 'vue'
import { useMobileDisclosure } from '../composables/useMobileDisclosure'
import { radToDeg, type Vec3 } from '../domain/math'
import type { JointDefinition, RobotDefinition } from '../domain/robot'
import { useI18n, type MessageKey } from '../i18n/messages'
import UiIcon from './UiIcon.vue'

type RobotWithCatalog = RobotDefinition & { shortName?: string; dof?: number; family?: string }

const props = defineProps<{
  robot: RobotDefinition
  jointDegrees: number[]
  disabled: boolean
}>()

const emit = defineEmits<{
  (event: 'input-joint', index: number, degrees: number): void
  (event: 'drag-joint', index: number, degrees: number): void
  (event: 'reset-home'): void
}>()

const { t, locale } = useI18n()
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
  J7: 'joints.J7.label',
}

/** 7R 的 J4–J6 与 6R 语义不同：三段俯仰 + 腕部滚转 / 俯仰，J7 为末端回转。 */
const SEVEN_R_LABEL_KEYS: Record<string, MessageKey> = {
  J4: 'joints.7r.J4.label',
  J5: 'joints.7r.J5.label',
  J6: 'joints.7r.J6.label',
}

const robotDef = computed<RobotWithCatalog>(() => props.robot as RobotWithCatalog)
const isThreeAxis = computed(
  () => robotDef.value.family === '3r-level' || robotDef.value.id === 'axis-3r' || robotDef.value.joints.length === 3,
)
const isSevenAxis = computed(
  () => robotDef.value.family === '7r' || robotDef.value.id === 'axis-7r' || robotDef.value.joints.length === 7,
)
const robotDof = computed(() => robotDef.value.dof ?? robotDef.value.joints.length)
const robotBadge = computed(() =>
  t('joints.robotBadge', {
    name: robotDef.value.shortName?.trim() || robotDef.value.name || robotDef.value.id,
    dof: robotDof.value,
  }),
)
const robotNote = computed(() => {
  if (isThreeAxis.value) return t('joints.3r.passiveNote')
  if (isSevenAxis.value) return t('joints.7r.note')
  return ''
})

function titleCase(value: string): string {
  const trimmed = value.trim()
  if (!trimmed) return ''
  return trimmed.charAt(0).toUpperCase() + trimmed.slice(1).toLowerCase()
}

function jointLabel(joint: JointDefinition): string {
  const key = isSevenAxis.value ? (SEVEN_R_LABEL_KEYS[joint.id] ?? JOINT_LABEL_KEYS[joint.id]) : JOINT_LABEL_KEYS[joint.id]
  if (key) return t(key)
  // 非 J1–J7 的额外关节：中文用机器人定义标签，英文用工程短名并转为句首大写。
  return locale.value === 'zh' ? joint.label || joint.name || joint.id : titleCase(joint.name || joint.label || joint.id)
}

const joints = computed(() =>
  robotDef.value.joints.map((joint, index) => {
    const min = radToDeg(joint.min)
    const max = radToDeg(joint.max)
    const value = props.jointDegrees[index] ?? 0
    const span = max - min
    const pct = span > 0 ? Math.min(100, Math.max(0, ((value - min) / span) * 100)) : 50
    return {
      ...joint,
      label: jointLabel(joint),
      index,
      min,
      max,
      value,
      pct,
      axisLetter: axisLetter(joint.axis),
      rangeAria: t('joints.rangeAria', { id: joint.id, label: jointLabel(joint) }),
      numberAria: t('joints.numberAria', { id: joint.id, label: jointLabel(joint) }),
    }
  }),
)

function axisLetter(axis: Vec3): string {
  const values = axis.map((value) => Math.abs(value))
  return ['X', 'Y', 'Z'][values.indexOf(Math.max(...values))] ?? '?'
}

function onRangeInput(index: number, event: Event): void {
  const input = event.target as HTMLInputElement
  const requested = input.valueAsNumber
  // Native pointer input moves the thumb before emitting input. Restore the checked
  // value before the browser paints, even if the next jog is blocked or still pending.
  input.value = String(props.jointDegrees[index] ?? 0)
  if (Number.isFinite(requested)) emit('drag-joint', index, requested)
}

function onRangeKey(joint: (typeof joints.value)[number], event: KeyboardEvent): void {
  const increment = (joint.max - joint.min) / 10
  const values: Record<string, number> = {
    ArrowLeft: joint.value - 0.25,
    ArrowDown: joint.value - 0.25,
    ArrowRight: joint.value + 0.25,
    ArrowUp: joint.value + 0.25,
    PageDown: joint.value - increment,
    PageUp: joint.value + increment,
    Home: joint.min,
    End: joint.max,
  }
  const requested = values[event.key]
  if (!Number.isFinite(requested)) return
  event.preventDefault()
  emit('drag-joint', joint.index, requested)
}

async function onNumberChange(index: number, event: Event): Promise<void> {
  const input = event.target as HTMLInputElement
  const value = input.valueAsNumber
  if (Number.isFinite(value)) emit('input-joint', index, value)
  await nextTick()
  input.value = display(props.jointDegrees[index] ?? 0)
}

function display(value: number): string {
  return (Math.round(value * 10) / 10).toFixed(1)
}
</script>

<template>
  <section
    class="panel-section joint-panel"
    :class="{ 'is-seven-axis': isSevenAxis }"
    aria-labelledby="joints-heading"
    data-testid="joints-panel"
  >
    <header class="section-heading">
      <div class="joint-heading">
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
          <span class="joint-robot-badge" data-testid="joints-robot-badge">{{ robotBadge }}</span>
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
            <span class="joint-id">{{ joint.id }}</span>
            <span class="joint-label" :title="joint.label">{{ joint.label }}</span>
            <input
              class="range joint-range"
              type="range"
              :value="joint.value"
              :min="joint.min"
              :max="joint.max"
              step="any"
              :disabled="disabled"
              :aria-label="joint.rangeAria"
              :data-testid="`joint-${joint.id}-range`"
              :style="{ '--pct': `${joint.pct}%` }"
              @input="onRangeInput(joint.index, $event)"
              @keydown="onRangeKey(joint, $event)"
            />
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
                :aria-label="joint.numberAria"
                :data-testid="`joint-${joint.id}-number`"
                @change="onNumberChange(joint.index, $event)"
              />
              <span class="joint-unit">°</span>
            </span>
          </div>
        </div>

        <p v-if="robotNote" class="joint-robot-note" data-testid="joints-port-note">{{ robotNote }}</p>
        <p class="joint-footnote" :class="{ 'is-locked': disabled }" :title="t('joints.footnoteTitle')">
          {{ disabled ? t('joints.locked') : t('joints.footnote') }}
        </p>
      </div>
    </div>
  </section>
</template>

<style scoped>
.joint-panel {
  padding-top: 7px;
  padding-bottom: 6px;
}

.joint-panel .section-heading {
  align-items: center;
  gap: 6px;
  margin-bottom: 4px;
}

.joint-heading {
  display: flex;
  align-items: baseline;
  gap: 6px;
  min-width: 0;
}

.joint-panel .section-heading h2 {
  margin: 0;
  font-size: 13.5px;
}

.joint-toolbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin: 0 0 4px;
}

.joint-robot-badge {
  min-width: 0;
  overflow: hidden;
  padding: 1px 5px;
  border: 1px solid var(--color-accent-border);
  background: var(--color-accent-subtle);
  color: var(--color-accent);
  font-family: var(--font-mono);
  font-size: 8px;
  line-height: 1.3;
  letter-spacing: 0.05em;
  white-space: nowrap;
  text-overflow: ellipsis;
}

.small-action {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  flex: none;
  height: 21px;
  padding: 0 7px;
  border: 1px solid var(--color-border-default);
  border-radius: 1px;
  background: transparent;
  color: var(--color-text-secondary);
  font-family: var(--font-mono);
  font-size: 9.5px;
  letter-spacing: 0.02em;
  cursor: pointer;
  transition:
    background-color var(--motion-fast) var(--ease-out),
    color var(--motion-fast) var(--ease-out),
    border-color var(--motion-fast) var(--ease-out);
}

.small-action:hover {
  color: var(--color-accent);
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
}

.small-action:active {
  background: var(--color-surface-active);
}

.small-action:focus-visible {
  color: var(--color-accent);
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
}

.joint-list {
  display: flex;
  flex-direction: column;
}

/* 单行关节：J 编号 + 标签 + 滑块 + 轴 + 数值，6 行约 160 px，7R 自适应。 */
.joint-row {
  display: grid;
  grid-template-columns: 25px 48px minmax(36px, 1fr) 13px 51px;
  align-items: center;
  column-gap: 4px;
  height: 27px;
  padding: 0;
  border-bottom: 1px solid var(--color-border-subtle);
}

.joint-row:last-child {
  border-bottom: none;
}

.joint-id {
  display: inline-grid;
  place-items: center;
  width: 25px;
  height: 17px;
  background: var(--color-accent-subtle);
  border-left: 2px solid var(--color-accent);
  color: var(--color-accent);
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  letter-spacing: 0.02em;
}

.joint-label {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  color: var(--color-text-secondary);
  font-size: 11px;
  letter-spacing: 0.01em;
}

.joint-axis {
  display: inline-grid;
  place-items: center;
  width: 13px;
  height: 13px;
  border: 1px solid var(--color-border-subtle);
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 7.5px;
}

.joint-value {
  display: flex;
  align-items: center;
  justify-content: flex-end;
  gap: 1px;
  width: 51px;
}

.joint-number {
  width: 41px;
  height: 21px;
  padding: 0 3px;
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  background: var(--color-surface-sunken);
  color: var(--color-text-primary);
  font-family: var(--font-numeric);
  font-size: 10.5px;
  font-weight: 600;
  text-align: right;
  font-variant-numeric: tabular-nums;
  transition:
    border-color var(--motion-fast) var(--ease-out),
    background-color var(--motion-fast) var(--ease-out);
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
  width: 6px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9px;
}

.range {
  display: block;
  width: 100%;
  height: 16px;
  margin: 0;
  padding: 0;
  appearance: none;
  -webkit-appearance: none;
  background: transparent;
  cursor: pointer;
}

.joint-range {
  min-width: 0;
}

.range:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
  border-radius: 1px;
}

.range::-webkit-slider-runnable-track {
  width: 100%;
  height: 3px;
  border-radius: 0;
  background: var(--color-border-subtle);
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
}

.range:hover::-webkit-slider-thumb {
  border-color: var(--color-accent);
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
  border-color: var(--color-accent);
}

.range:disabled {
  opacity: 0.52;
  cursor: not-allowed;
}

.joint-robot-note {
  margin: 3px 2px 0;
  color: var(--color-text-tertiary);
  font-size: 8.5px;
  line-height: 1.35;
}

.joint-footnote {
  margin: 2px 2px 0;
  color: var(--color-text-tertiary);
  font-size: 9px;
  line-height: 1.35;
}

.joint-footnote.is-locked {
  color: var(--color-warning);
}

/* 1366×768 等紧凑桌面视口：再收 1 px 行高，给左栏对象区让出空间。 */
@media (min-width: 1025px) and (max-width: 1380px), (min-width: 1025px) and (max-height: 820px) {
  .joint-panel {
    padding-top: 5px;
    padding-bottom: 5px;
  }

  .joint-panel .section-heading {
    margin-bottom: 3px;
  }

  .joint-toolbar {
    margin-bottom: 3px;
  }

  .joint-row {
    height: 25px;
  }

  .joint-label {
    font-size: 10.5px;
  }

  .joint-number {
    height: 20px;
  }

  .small-action {
    height: 20px;
  }

  .joint-robot-note,
  .joint-footnote {
    font-size: 8.5px;
  }

  /* 7R 关节更多：紧凑视口下隐藏冗余构型说明，优先保证工作台宽度滑块可见。 */
  .joint-panel.is-seven-axis .joint-robot-note {
    display: none;
  }

  .joint-panel.is-seven-axis .joint-row {
    height: 24px;
  }

  .joint-panel.is-seven-axis .joint-number {
    height: 19px;
  }
}

@media (max-width: 1024px) {
  .joint-panel {
    padding: 12px 14px;
  }

  .joint-panel .section-heading {
    margin-bottom: 8px;
  }

  .joint-toolbar {
    margin-bottom: 6px;
  }

  .small-action {
    height: 32px;
    padding: 0 10px;
  }

  .joint-row {
    grid-template-columns: 27px 54px minmax(48px, 1fr) 16px 58px;
    column-gap: 6px;
    height: 36px;
  }

  .joint-id {
    width: 27px;
    height: 19px;
    font-size: 10px;
  }

  .joint-label {
    font-size: 12.5px;
  }

  .joint-axis {
    width: 16px;
    height: 16px;
    font-size: 8.5px;
  }

  .joint-value {
    width: 58px;
  }

  .joint-number {
    width: 46px;
    height: 30px;
    font-size: 12px;
  }

  .joint-unit {
    width: 7px;
    font-size: 10px;
  }

  .joint-range {
    height: 22px;
  }

  .joint-robot-note,
  .joint-footnote {
    font-size: 10px;
  }
}
</style>
