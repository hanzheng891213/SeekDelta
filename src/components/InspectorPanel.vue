<script setup lang="ts">
import { computed } from 'vue'
import type { SolveFeedback } from '../composables/useWorkcell'
import { useMobileDisclosure } from '../composables/useMobileDisclosure'
import type { Vec3 } from '../domain/math'
import type { RobotDefinition } from '../domain/robot'
import { useI18n } from '../i18n/messages'
import type { TargetField, TargetFieldDefinition, TargetFields, TargetPreset, TargetPresetKey } from '../simulation/preset'
import UiIcon from './UiIcon.vue'

type RobotWithCatalog = RobotDefinition & {
  shortName?: string
  dof?: number
  family?: string
  orientationMode?: string
}

interface SelectionInfo {
  code: string
  name: string
  kind: string
  movable: boolean
  isTarget: boolean
  position: Vec3 | null
  isAsset?: boolean
  isConveyor?: boolean
  rotatable?: boolean
  lockState?: 'locked' | 'unlocked' | null
  containerCount?: number | null
  orientation?: [number, number, number] | null
}

const props = withDefaults(
  defineProps<{
    tcpPosition: Vec3
    tcpEulerDeg: [number, number, number]
    target: TargetFields
    targetFields: TargetFieldDefinition[]
    targetPresets: TargetPreset[]
    solveFeedback: SolveFeedback
    solveDisabled?: boolean
    selectionInfo: SelectionInfo | null
    selectionInvalid: boolean
    robot?: RobotDefinition
    rotationMode?: boolean
    runCount?: number
  }>(),
  { robot: undefined, rotationMode: false, solveDisabled: false, runCount: 0 },
)

const emit = defineEmits<{
  (event: 'update-target', field: TargetField, value: number): void
  (event: 'apply-preset', key: TargetPresetKey): void
  (event: 'solve'): void
  (event: 'open-logs'): void
}>()

const { t } = useI18n()
const { expanded: selectionExpanded, toggle: toggleSelection } = useMobileDisclosure()
const { isMobile, expanded: poseExpanded, toggle: togglePose } = useMobileDisclosure()
const { expanded: targetExpanded, toggle: toggleTarget } = useMobileDisclosure()
const selectionToggleLabel = computed(() => t(selectionExpanded.value ? 'panel.collapse' : 'panel.expand', { label: t('selection.heading') }))
const poseToggleLabel = computed(() => t(poseExpanded.value ? 'panel.collapse' : 'panel.expand', { label: t('inspector.tcpHeading') }))
const targetToggleLabel = computed(() => t(targetExpanded.value ? 'panel.collapse' : 'panel.expand', { label: t('inspector.targetHeading') }))
const isTargetCompact = computed(() => isMobile.value && !targetExpanded.value)
const runCountDisplay = computed(() => (Number.isFinite(props.runCount) ? Math.max(0, Math.trunc(props.runCount)) : 0))

const robotDef = computed<RobotWithCatalog | null>(() => (props.robot ?? null) as RobotWithCatalog | null)
const robotDof = computed(() => robotDef.value?.dof ?? robotDef.value?.joints.length ?? 6)
/** 3R 的工具偏航与取放方位耦合：目标 YAW 自动对齐，手动 YAW 被忽略。 */
const isYawCoupled = computed(
  () =>
    robotDef.value?.orientationMode === 'yaw-coupled' ||
    robotDef.value?.family === '3r-level' ||
    robotDef.value?.id === 'axis-3r' ||
    robotDof.value === 3,
)

const selection = computed(() => props.selectionInfo)
const canRotate = computed(() => Boolean(selection.value?.rotatable))
const canDrag = computed(() => Boolean(selection.value?.movable))
const selectionLocked = computed(() => selection.value?.lockState === 'locked')
const showLockState = computed(() => selection.value?.lockState === 'locked' || selection.value?.lockState === 'unlocked')
const showContainerCount = computed(() => {
  const info = selection.value
  if (!info) return false
  if (info.isConveyor === true) return true
  return info.isConveyor === undefined && info.containerCount != null
})
const containerValue = computed(() => {
  const count = selection.value?.containerCount
  return pad2(typeof count === 'number' && Number.isFinite(count) ? count : 0)
})
const isRotating = computed(() => props.rotationMode && canRotate.value)

const selectionBadgeText = computed(() => {
  const info = selection.value
  if (!info) return ''
  if (props.selectionInvalid) return t('selection.illegal')
  if (info.lockState === 'locked') return t('objects.locked')
  return info.movable ? t('selection.movable') : t('selection.fixed')
})

const orientationDisplay = computed(() => {
  const info = selection.value
  if (!info || info.isTarget) return null
  const values = info.orientation
  if (!values || values.length < 3) return null
  return { rx: fmt(values[0], 1), ry: fmt(values[1], 1), rz: fmt(values[2], 1) }
})
const showOrientation = computed(() => Boolean(selection.value && (selection.value.isTarget || orientationDisplay.value)))

const rotateHintText = computed(() => {
  const info = selection.value
  if (!info || !canRotate.value) return ''
  if (isRotating.value) return t('selection.rotateModeHint')
  return t(
    info.isTarget
      ? 'selection.rotateHintTarget'
      : info.isConveyor
        ? 'selection.rotateHintConveyor'
        : 'selection.rotateHint',
  )
})
const dragHintText = computed(() => {
  const info = selection.value
  if (!info || !canDrag.value) return ''
  if (info.isTarget) return t('selection.targetHint')
  return `${t('selection.dragHint')} ${t('selection.freeHint')}`
})

function presetLabel(preset: TargetPreset): string {
  return t(`presets.${preset.key}.label`)
}

function presetHint(preset: TargetPreset): string {
  return t(`presets.${preset.key}.hint`)
}

const activePreset = computed<TargetPresetKey | null>(() => {
  const match = props.targetPresets.find((preset) =>
    (Object.keys(preset.values) as TargetField[]).every((field) => Math.abs(preset.values[field] - props.target[field]) <= 0.011),
  )
  return match?.key ?? null
})

const feedbackIcon = computed(() => {
  if (props.solveFeedback.tone === 'success') return 'check' as const
  if (props.solveFeedback.tone === 'warning' || props.solveFeedback.tone === 'danger') return 'warn' as const
  return 'info' as const
})

const targetFootnoteTitle = computed(
  () => `${t('inspector.targetFootnoteBefore')}Rz(-90°)${t('inspector.targetFootnoteAfter')}`,
)

function pad2(value: number): string {
  return String(Math.max(0, Math.trunc(value))).padStart(2, '0')
}

function fmt(value: number, digits: number): string {
  const rounded = Math.abs(value) < 0.5 * 10 ** -digits ? 0 : value
  return rounded.toFixed(digits)
}

function fieldDisplay(field: TargetFieldDefinition, value: number): string {
  return fmt(value, field.decimals)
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
  <aside class="inspector" :aria-label="t('inspector.aria')" data-testid="inspector">
    <!-- 1 · 目标位姿（置顶）：预设 / 字段 / 求解 / 反馈 -->
    <section
      class="data-panel target-panel"
      :class="{
        'is-body-collapsed': isMobile && !targetExpanded,
        'is-auto-yaw': isYawCoupled,
      }"
      aria-labelledby="target-heading"
      data-testid="target-panel"
      :data-auto-yaw="isYawCoupled ? 'true' : 'false'"
    >
      <header class="section-heading">
        <div>
          <span class="eyebrow">INVERSE KINEMATICS</span>
          <h2 id="target-heading">{{ t('inspector.targetHeading') }}</h2>
        </div>
        <div class="heading-tools">
          <span class="solver-chip">DLS · {{ robotDof }} DOF</span>
          <button
            type="button"
            class="panel-toggle"
            :aria-expanded="targetExpanded"
            aria-controls="ik-collapse"
            :aria-label="targetToggleLabel"
            :title="targetToggleLabel"
            data-testid="ik-panel-toggle"
            @click="toggleTarget"
          >
            <svg class="panel-toggle-chevron" viewBox="0 0 12 8" aria-hidden="true">
              <path d="M1 1.5 6 6.5l5-5" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="square" />
            </svg>
          </button>
        </div>
      </header>

      <div
        id="ik-collapse"
        class="mobile-collapse"
        :class="{ 'is-collapsed': isMobile && !targetExpanded }"
        :inert="isMobile && !targetExpanded ? true : undefined"
        :aria-hidden="isMobile && !targetExpanded ? 'true' : undefined"
      >
        <div class="mobile-collapse-inner">
          <div class="preset-row" role="group" :aria-label="t('inspector.presetsAria')">
            <button
              v-for="preset in targetPresets"
              :key="preset.key"
              type="button"
              class="preset-button"
              :class="{ 'is-matching': activePreset === preset.key }"
              :title="presetHint(preset)"
              :data-testid="`preset-${preset.key}`"
              @click="emit('apply-preset', preset.key)"
            >
              {{ presetLabel(preset) }}
            </button>
          </div>

          <div class="target-fields">
            <div v-for="field in targetFields" :key="field.key" class="target-row">
              <label class="target-label" :for="`target-${field.key}-number`">
                {{ field.label }}
                <span v-if="field.key === 'yawDeg' && isYawCoupled" class="target-auto-tag" :title="t('selection.yawAutoHint')">{{ t('selection.yawAutoShort') }}</span>
              </label>
              <input
                class="range target-range"
                type="range"
                :min="field.min"
                :max="field.max"
                :step="field.step"
                :value="target[field.key]"
                :aria-label="t('inspector.targetFieldAria', { label: field.label, unit: field.unit })"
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

          <p v-if="isYawCoupled" class="target-auto-hint" data-testid="target-auto-yaw">
            <UiIcon name="info" :size="12" />
            <span>{{ t('selection.yawAutoHint') }}</span>
          </p>
        </div>
      </div>

      <button
        type="button"
        class="solve-button"
        data-testid="solve-ik"
        :disabled="solveDisabled"
        @click="emit('solve')"
      >
        <UiIcon name="target" :size="14" />
        <span>{{ t('inspector.solve') }}</span>
        <span class="solve-button-code">{{ t('inspector.solveCode') }} <i>→</i></span>
      </button>

      <div
        class="ik-feedback"
        :class="[`tone-${solveFeedback.tone}`, { 'is-compact': isTargetCompact }]"
        role="status"
        aria-live="polite"
        data-testid="ik-status"
        :data-tone="solveFeedback.tone"
      >
        <span class="feedback-icon"><UiIcon :name="feedbackIcon" :size="13" /></span>
        <div class="feedback-copy">
          <strong>{{ solveFeedback.title }}</strong>
          <p v-if="!isTargetCompact" :title="solveFeedback.detail">{{ solveFeedback.detail }}</p>
        </div>
      </div>

      <p v-if="!isMobile || targetExpanded" class="target-footnote" :title="targetFootnoteTitle">
        {{ t('inspector.targetFootnoteBefore') }}<code>R<sub>z</sub>(-90°)</code>{{ t('inspector.targetFootnoteAfter') }}
      </p>
    </section>

    <!-- V1.0 · 结构化验证结果与独立位姿求解（由 App 通过插槽注入） -->
    <slot name="v10" />

    <!-- 2 · 选中对象 -->
    <section
      class="data-panel selection-panel"
      :class="{
        'is-body-collapsed': isMobile && !selectionExpanded,
        'is-rotating': isRotating,
      }"
      aria-labelledby="selection-heading"
      data-testid="selection-panel"
      :data-rotating="isRotating ? 'true' : 'false'"
      :data-rotation-mode="isRotating ? 'true' : 'false'"
    >
      <header class="section-heading">
        <div>
          <span class="eyebrow">OBJECT / SELECTION</span>
          <h2 id="selection-heading">{{ t('selection.heading') }}</h2>
        </div>
        <div class="heading-tools">
          <span v-if="isRotating" class="rotation-mode-tag" data-testid="selection-rotation-mode">{{ t('selection.rotationMode') }}</span>
          <span
            v-if="selectionInfo"
            class="selection-badge"
            :class="{
              'is-movable': selectionInfo.movable && selectionInfo.lockState !== 'locked',
              'is-locked': selectionInfo.lockState === 'locked',
              'is-invalid': selectionInvalid,
            }"
            data-testid="selection-badge"
          >
            {{ selectionBadgeText }}
          </span>
          <button
            type="button"
            class="panel-toggle"
            :aria-expanded="selectionExpanded"
            aria-controls="selection-collapse"
            :aria-label="selectionToggleLabel"
            :title="selectionToggleLabel"
            data-testid="selection-panel-toggle"
            @click="toggleSelection"
          >
            <svg class="panel-toggle-chevron" viewBox="0 0 12 8" aria-hidden="true">
              <path d="M1 1.5 6 6.5l5-5" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="square" />
            </svg>
          </button>
        </div>
      </header>

      <div
        id="selection-collapse"
        class="mobile-collapse"
        :class="{ 'is-collapsed': isMobile && !selectionExpanded }"
        :inert="isMobile && !selectionExpanded ? true : undefined"
        :aria-hidden="isMobile && !selectionExpanded ? 'true' : undefined"
      >
        <div class="mobile-collapse-inner">
          <div v-if="!selectionInfo" class="selection-empty">
            <strong>{{ t('selection.emptyTitle') }}</strong>
            <p>{{ t('selection.emptyDetail') }}</p>
          </div>

          <template v-else>
            <div class="selection-identity">
              <span class="selection-code">{{ selectionInfo.code }}</span>
              <div>
                <strong data-testid="selection-name">{{ selectionInfo.name }}</strong>
                <small>{{ selectionInfo.kind }}</small>
              </div>
            </div>

            <div v-if="selectionInfo.position" class="selection-coords">
              <span class="coord-caption">{{ t('selection.worldPos') }}</span>
              <div class="selection-coord-grid" data-testid="selection-position">
                <span>X <b>{{ fmt(selectionInfo.position[0], 3) }}</b></span>
                <span>Y <b>{{ fmt(selectionInfo.position[1], 3) }}</b></span>
                <span>Z <b>{{ fmt(selectionInfo.position[2], 3) }}</b></span>
              </div>
            </div>

            <div
              v-if="showOrientation"
              class="selection-orientation"
              data-testid="selection-orientation"
              :data-target="selectionInfo.isTarget ? 'true' : 'false'"
              :data-ry="orientationDisplay?.ry ?? (selectionInfo.isTarget ? fmt(target.yawDeg, 1) : '')"
              :data-conveyor-yaw="selectionInfo.isConveyor ? fmt(selectionInfo.orientation?.[1] ?? 0, 1) : undefined"
            >
              <span class="coord-caption">{{ t('selection.orientation') }}</span>
              <div v-if="selectionInfo.isTarget" class="selection-orientation-values">
                <span>YAW <b>{{ fmt(target.yawDeg, 1) }}°</b></span>
                <span v-if="isYawCoupled" class="selection-auto-tag" :title="t('selection.yawAutoHint')">{{ t('selection.yawAutoShort') }}</span>
              </div>
              <div v-else class="selection-orientation-values">
                <span>RX <b>{{ orientationDisplay?.rx ?? '0.0' }}°</b></span>
                <span>RY <b>{{ orientationDisplay?.ry ?? '0.0' }}°</b></span>
                <span>RZ <b>{{ orientationDisplay?.rz ?? '0.0' }}°</b></span>
              </div>
            </div>

            <div v-if="showLockState || showContainerCount" class="selection-meta-row">
              <span
                v-if="showLockState"
                class="selection-pill"
                :class="{ 'is-locked': selectionLocked }"
                data-testid="selection-lock-state"
                :data-locked="selectionLocked ? 'true' : 'false'"
                :title="t('selection.lockState')"
              >
                <UiIcon :name="selectionLocked ? 'lock' : 'unlock'" :size="11" />
                <span>{{ selectionLocked ? t('selection.lockLocked') : t('selection.lockUnlocked') }}</span>
              </span>
              <span
                v-if="showContainerCount"
                class="selection-pill selection-pill--count"
                data-testid="selection-container-count"
                :data-count="selectionInfo.containerCount ?? 0"
                :title="t('objects.containerCountTitle', { count: selectionInfo.containerCount ?? 0 })"
              >
                <span class="selection-pill-label">{{ t('selection.containerCount') }}</span>
                <strong>OUT {{ containerValue }}</strong>
              </span>
            </div>

            <div
              v-if="canRotate || canDrag"
              class="selection-hints"
              data-testid="selection-hint"
              :data-rotating="isRotating ? 'true' : 'false'"
            >
              <p
                v-if="canRotate"
                class="selection-hint selection-hint--rotate"
                :class="{ 'is-rotating': isRotating }"
              >
                <UiIcon name="info" :size="12" />
                <span>{{ rotateHintText }}</span>
              </p>
              <p v-if="canDrag" class="selection-hint selection-hint--drag">
                {{ dragHintText }}
              </p>
            </div>
          </template>
        </div>
      </div>
    </section>

    <!-- 3 · 末端位姿（压缩为位置 / 姿态两行内联） -->
    <section
      class="data-panel pose-panel"
      :class="{ 'is-body-collapsed': isMobile && !poseExpanded }"
      aria-labelledby="tcp-heading"
      data-testid="pose-panel"
    >
      <header class="section-heading">
        <div>
          <span class="eyebrow">END EFFECTOR · LIVE</span>
          <h2 id="tcp-heading">{{ t('inspector.tcpHeading') }}</h2>
        </div>
        <div class="heading-tools">
          <span class="frame-chip">BASE FRAME</span>
          <button
            type="button"
            class="panel-toggle"
            :aria-expanded="poseExpanded"
            aria-controls="pose-collapse"
            :aria-label="poseToggleLabel"
            :title="poseToggleLabel"
            data-testid="pose-panel-toggle"
            @click="togglePose"
          >
            <svg class="panel-toggle-chevron" viewBox="0 0 12 8" aria-hidden="true">
              <path d="M1 1.5 6 6.5l5-5" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="square" />
            </svg>
          </button>
        </div>
      </header>

      <div
        id="pose-collapse"
        class="mobile-collapse"
        :class="{ 'is-collapsed': isMobile && !poseExpanded }"
        :inert="isMobile && !poseExpanded ? true : undefined"
        :aria-hidden="isMobile && !poseExpanded ? 'true' : undefined"
      >
        <div class="mobile-collapse-inner">
          <div class="pose-rows">
            <div class="pose-row">
              <span class="pose-caption">{{ t('inspector.positionCaption') }}<i>m</i></span>
              <div class="pose-values">
                <span class="pose-value"><em>X</em><strong data-testid="tcp-x">{{ fmt(tcpPosition[0], 3) }}</strong></span>
                <span class="pose-value"><em>Y</em><strong data-testid="tcp-y">{{ fmt(tcpPosition[1], 3) }}</strong></span>
                <span class="pose-value"><em>Z</em><strong data-testid="tcp-z">{{ fmt(tcpPosition[2], 3) }}</strong></span>
              </div>
            </div>
            <div class="pose-row">
              <span class="pose-caption">{{ t('inspector.orientationCaption') }}<i>°</i></span>
              <div class="pose-values">
                <span class="pose-value"><em>RX</em><strong data-testid="tcp-rx">{{ fmt(tcpEulerDeg[0], 1) }}</strong></span>
                <span class="pose-value"><em>RY</em><strong data-testid="tcp-ry">{{ fmt(tcpEulerDeg[1], 1) }}</strong></span>
                <span class="pose-value"><em>RZ</em><strong data-testid="tcp-rz">{{ fmt(tcpEulerDeg[2], 1) }}</strong></span>
              </div>
            </div>
          </div>
          <p class="pose-note" :title="t('inspector.frameNote')">{{ t('inspector.frameNote') }}</p>
        </div>
      </div>
    </section>

    <!-- 4 · 任务日志入口 -->
    <button
      type="button"
      class="log-entry"
      data-testid="open-logs"
      aria-haspopup="dialog"
      :aria-label="t('logs.openAria', { count: runCountDisplay })"
      :title="t('logs.openTitle')"
      @click="emit('open-logs')"
    >
      <UiIcon name="log" :size="14" />
      <span class="log-entry-title">{{ t('logs.open') }}</span>
      <span class="log-entry-count">{{ runCountDisplay }}</span>
      <UiIcon name="chevronRight" :size="13" />
    </button>
  </aside>
</template>

<style scoped>
.inspector {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 8px 10px;
  background: var(--color-surface);
  min-width: 0;
  overflow-y: auto;
}

.data-panel {
  padding: 8px 10px 9px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  position: relative;
}

.data-panel .section-heading {
  margin-bottom: 6px;
}

.heading-tools {
  display: flex;
  align-items: center;
  gap: 6px;
  flex: none;
}

.data-panel .section-heading > div:first-child {
  min-width: 0;
}

.data-panel::before {
  content: '';
  position: absolute;
  top: -1px;
  left: -1px;
  width: 22px;
  height: 1px;
  background: var(--color-accent);
}

.target-panel.is-auto-yaw::before {
  width: 34px;
}

.frame-chip,
.solver-chip {
  align-self: flex-start;
  flex: none;
  padding: 2px 5px;
  border: 1px solid var(--color-border-subtle);
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8px;
  letter-spacing: 0.06em;
  line-height: 1.15;
  white-space: nowrap;
}

.solver-chip {
  color: var(--color-accent);
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
}

/* ------------------------------------------------------------ target panel */

.preset-row {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 4px;
  margin-bottom: 7px;
}

.preset-button {
  height: 26px;
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  background: var(--color-surface);
  color: var(--color-text-secondary);
  font-family: inherit;
  font-size: 11px;
  letter-spacing: 0.02em;
  cursor: pointer;
  transition:
    color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    background-color var(--motion-fast) ease;
}

.preset-button:hover {
  border-color: var(--color-accent-border);
  color: var(--color-accent);
  background: var(--color-accent-subtle);
}

.preset-button:active {
  background: var(--color-surface-active);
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
  gap: 4px;
}

.target-row {
  display: grid;
  grid-template-columns: 36px minmax(0, 1fr) 74px;
  align-items: center;
  column-gap: 7px;
}

.target-label {
  display: inline-flex;
  align-items: center;
  gap: 3px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9px;
  letter-spacing: 0.04em;
  white-space: nowrap;
}

.target-auto-tag {
  padding: 0 2px;
  border: 1px solid var(--color-info-border);
  color: var(--color-info);
  font-family: var(--font-mono);
  font-size: 7px;
  line-height: 1.25;
  letter-spacing: 0.02em;
}

.target-range {
  width: 100%;
  height: 16px;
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
  background: var(--color-border-subtle);
}

.target-range::-webkit-slider-thumb {
  width: 10px;
  height: 10px;
  margin-top: -3.5px;
  -webkit-appearance: none;
  appearance: none;
  border: 1px solid var(--color-accent-border);
  border-radius: 0;
  background: var(--color-accent);
  box-shadow: 0 0 0 2px var(--color-surface-sunken);
  transform: rotate(45deg);
  transition:
    transform var(--motion-base) var(--ease-out),
    box-shadow var(--motion-fast) ease;
}

.target-range:hover::-webkit-slider-thumb {
  transform: rotate(45deg) scale(1.16);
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
  width: 10px;
  height: 10px;
  border: 1px solid var(--color-accent-border);
  border-radius: 0;
  background: var(--color-accent);
  transform: rotate(45deg);
}

.target-range:hover::-moz-range-thumb {
  transform: rotate(45deg) scale(1.16);
}

.target-value-wrap {
  display: flex;
  align-items: center;
  justify-content: flex-end;
  gap: 2px;
}

.target-number {
  width: 52px;
  height: 24px;
  padding: 0 4px;
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-family: var(--font-numeric);
  font-size: 11px;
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
  width: 14px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  text-align: right;
}

.target-auto-hint {
  display: flex;
  align-items: flex-start;
  gap: 5px;
  margin: 6px 0 0;
  padding: 4px 6px;
  border: 1px solid var(--color-info-border);
  background: var(--color-info-surface);
  color: var(--color-text-secondary);
  font-size: 9.5px;
  line-height: 1.45;
}

.target-auto-hint .ui-icon {
  flex: none;
  margin-top: 1px;
  color: var(--color-info);
}

.solve-button {
  display: flex;
  align-items: center;
  gap: 7px;
  width: 100%;
  height: 32px;
  margin-top: 8px;
  padding: 0 9px 0 10px;
  border: 1px solid var(--color-accent);
  border-radius: 1px;
  background: var(--color-accent);
  color: var(--color-on-accent);
  font-family: inherit;
  font-size: 11.5px;
  font-weight: 650;
  letter-spacing: 0.03em;
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease;
}

.solve-button:hover {
  background: var(--color-accent-hover);
  border-color: var(--color-accent-hover);
}

.solve-button:active {
  background: var(--color-accent-active);
}

.solve-button:disabled {
  cursor: not-allowed;
  opacity: 0.55;
}

.solve-button:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
}

.solve-button-code {
  margin-left: auto;
  font-family: var(--font-mono);
  font-size: 8.5px;
  font-weight: 600;
  letter-spacing: 0.06em;
  opacity: 0.78;
}

.solve-button-code i {
  display: inline-block;
  font-style: normal;
  margin-left: 3px;
}

.ik-feedback {
  display: flex;
  gap: 7px;
  margin-top: 7px;
  padding: 6px 8px;
  border: 1px solid var(--color-border-subtle);
  border-left-width: 2px;
  background: var(--color-surface);
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease;
}

.ik-feedback.is-compact {
  margin-top: 6px;
  padding: 5px 7px;
}

.ik-feedback.is-compact .feedback-icon {
  padding-top: 0;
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
  font-size: 11px;
  line-height: 1.3;
  font-weight: 650;
  letter-spacing: 0.01em;
}

.feedback-copy p {
  margin: 2px 0 0;
  font-size: 9.5px;
  line-height: 1.45;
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
  margin: 5px 0 0;
  overflow: hidden;
  color: var(--color-text-tertiary);
  font-size: 8.5px;
  line-height: 1.4;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.target-footnote code {
  padding: 0 2px;
  background: var(--color-surface);
  border: 1px solid var(--color-border-subtle);
  color: var(--color-text-secondary);
  font-family: var(--font-mono);
  font-size: 8px;
  white-space: nowrap;
}

/* ------------------------------------------------------------ pose panel */

.pose-rows {
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.pose-row {
  display: flex;
  align-items: center;
  gap: 8px;
  min-width: 0;
}

.pose-caption {
  display: inline-flex;
  align-items: baseline;
  gap: 3px;
  flex: none;
  width: 88px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 7.5px;
  letter-spacing: 0.03em;
  white-space: nowrap;
}

.pose-caption i {
  font-style: normal;
  font-size: 7px;
  opacity: 0.8;
}

.pose-values {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  gap: 5px;
  flex: 1;
  min-width: 0;
  white-space: nowrap;
}

.pose-value {
  display: inline-flex;
  align-items: baseline;
  gap: 3px;
  min-width: 0;
}

.pose-value em {
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8px;
  font-style: normal;
  letter-spacing: 0.04em;
}

.pose-value strong {
  color: var(--color-text-primary);
  font-family: var(--font-numeric);
  font-size: 11.5px;
  line-height: 1.1;
  font-weight: 550;
  letter-spacing: -0.02em;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}

.pose-note {
  margin: 5px 0 0;
  overflow: hidden;
  color: var(--color-text-tertiary);
  font-size: 8.5px;
  line-height: 1.4;
  text-overflow: ellipsis;
  white-space: nowrap;
}

/* ------------------------------------------------------------ log entry */

.log-entry {
  display: flex;
  align-items: center;
  gap: 7px;
  flex: none;
  width: 100%;
  height: 34px;
  padding: 0 9px 0 10px;
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  background: var(--color-surface-sunken);
  color: var(--color-text-secondary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 600;
  letter-spacing: 0.03em;
  text-align: left;
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    color var(--motion-fast) ease;
}

.log-entry > .ui-icon:first-child {
  color: var(--color-accent);
}

.log-entry-title {
  min-width: 0;
  color: var(--color-text-primary);
}

.log-entry-count {
  margin-left: auto;
  color: var(--color-text-secondary);
  font-family: var(--font-numeric);
  font-size: 11px;
  font-weight: 550;
  font-variant-numeric: tabular-nums;
  line-height: 1;
}

.log-entry > .ui-icon:last-child {
  color: var(--color-text-tertiary);
  transition: color var(--motion-fast) ease;
}

.log-entry:hover {
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
  color: var(--color-accent);
}

.log-entry:hover .log-entry-title {
  color: var(--color-accent);
}

.log-entry:hover > .ui-icon:last-child {
  color: var(--color-accent);
}

.log-entry:active {
  transform: scale(0.98);
}

.log-entry:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
}

@media (max-width: 1024px) {
  .inspector {
    overflow: visible;
    gap: 8px;
    padding: 10px 12px 18px;
    border-top: 1px solid var(--color-border-subtle);
  }

  .data-panel {
    padding: 10px 12px;
  }

  .log-entry {
    height: 42px;
    padding: 0 11px 0 12px;
    font-size: 12px;
  }

  .log-entry-count {
    font-size: 12px;
  }

  .data-panel.is-body-collapsed .section-heading {
    margin-bottom: 0;
  }

  .heading-tools {
    gap: 6px;
  }

  .frame-chip {
    display: none;
  }

  .solve-button {
    height: 40px;
    margin-top: 8px;
    font-size: 12.5px;
  }

  .preset-button {
    height: 34px;
    font-size: 12px;
  }

  .target-row {
    grid-template-columns: 40px minmax(0, 1fr) 82px;
    column-gap: 8px;
  }

  .target-label {
    font-size: 10px;
  }

  .target-number {
    width: 58px;
    height: 32px;
    font-size: 12px;
  }

  .target-range {
    height: 22px;
  }

  .feedback-copy strong {
    font-size: 12px;
  }

  .feedback-copy p {
    font-size: 10.5px;
  }

  .target-footnote {
    overflow: visible;
    white-space: normal;
    font-size: 9.5px;
  }

  .pose-caption {
    width: 98px;
    font-size: 8.5px;
  }

  .pose-value strong {
    font-size: 12.5px;
  }

  .pose-note {
    overflow: visible;
    white-space: normal;
    font-size: 9.5px;
  }
}

/* 1366×768 等矮视口：进一步压缩右栏，让目标 / 选中 / 末端三块尽量一屏看全。 */
@media (min-width: 1025px) and (max-height: 820px) {
  .inspector {
    gap: 4px;
    padding: 6px 9px;
  }

  .data-panel {
    padding: 6px 9px 7px;
  }

  .log-entry {
    height: 27px;
    font-size: 10.5px;
  }

  .log-entry-count {
    font-size: 10.5px;
  }

  .data-panel .section-heading {
    margin-bottom: 4px;
  }

  .data-panel .section-heading h2 {
    margin-top: 2px;
    font-size: 13px;
  }

  .data-panel .eyebrow {
    font-size: 8px;
  }

  .frame-chip,
  .solver-chip {
    padding: 1px 4px;
    font-size: 7.5px;
  }

  .preset-row {
    gap: 3px;
    margin-bottom: 5px;
  }

  .preset-button {
    height: 22px;
    font-size: 10.5px;
  }

  .target-fields {
    gap: 2px;
  }

  .target-row {
    grid-template-columns: 32px minmax(0, 1fr) 70px;
    column-gap: 6px;
  }

  .target-label {
    font-size: 8.5px;
  }

  .target-range {
    height: 13px;
  }

  .target-number {
    width: 49px;
    height: 21px;
    font-size: 10.5px;
  }

  .target-auto-hint {
    margin-top: 4px;
    padding: 3px 5px;
    font-size: 9px;
    line-height: 1.35;
  }

  .solve-button {
    height: 27px;
    margin-top: 5px;
    font-size: 11px;
  }

  .solve-button-code {
    font-size: 8px;
  }

  .ik-feedback {
    gap: 6px;
    margin-top: 5px;
    padding: 4px 7px;
  }

  .feedback-copy strong {
    font-size: 10.5px;
  }

  .feedback-copy p {
    font-size: 9px;
    line-height: 1.35;
  }

  .target-footnote {
    display: none;
  }

  .selection-identity {
    padding: 3px 6px;
  }

  .selection-identity strong {
    font-size: 11px;
  }

  .selection-coords {
    margin-top: 4px;
  }

  .selection-panel .coord-caption {
    margin-bottom: 2px;
  }

  .selection-coord-grid span {
    padding: 2px 5px;
  }

  .selection-orientation {
    margin-top: 4px;
    padding-top: 4px;
  }

  .selection-meta-row {
    margin-top: 4px;
  }

  .selection-hints {
    gap: 2px;
    margin-top: 4px;
  }

  .selection-hint {
    font-size: 9px;
    line-height: 1.4;
  }

  .pose-rows {
    gap: 2px;
  }

  .pose-caption {
    width: 82px;
    font-size: 7px;
  }

  .pose-value strong {
    font-size: 11px;
  }

  .pose-note {
    margin-top: 3px;
    font-size: 8px;
  }
}

@media (min-width: 1025px) and (max-height: 750px) {
  .feedback-copy p {
    display: -webkit-box;
    overflow: hidden;
    -webkit-box-orient: vertical;
    -webkit-line-clamp: 1;
  }

  .target-auto-hint {
    padding: 2px 5px;
  }

  .pose-note {
    display: none;
  }
}

@media (prefers-reduced-motion: reduce) {
  .log-entry,
  .log-entry > .ui-icon:last-child {
    transition: none;
  }

  .log-entry:active {
    transform: none;
  }
}
</style>
