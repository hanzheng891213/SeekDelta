<script setup lang="ts">
import { computed } from 'vue'
import type { PoseSolveOutcome, PoseSolveTargetFields } from '../composables/useWorkcell'
import { useI18n, type MessageKey } from '../i18n/messages'
import UiIcon from './UiIcon.vue'

const props = defineProps<{
  poseTarget: PoseSolveTargetFields
  poseResult: PoseSolveOutcome | null
  disabled?: boolean
}>()

const emit = defineEmits<{
  (event: 'update-field', field: keyof PoseSolveTargetFields, value: number): void
  (event: 'sync-current'): void
  (event: 'solve'): void
  (event: 'apply'): void
}>()

const { t } = useI18n()

const fields: Array<{ key: keyof PoseSolveTargetFields; labelKey: MessageKey; step: number }> = [
  { key: 'x', labelKey: 'pose.field.x', step: 0.01 },
  { key: 'y', labelKey: 'pose.field.y', step: 0.01 },
  { key: 'z', labelKey: 'pose.field.z', step: 0.01 },
  { key: 'rx', labelKey: 'pose.field.rx', step: 1 },
  { key: 'ry', labelKey: 'pose.field.ry', step: 1 },
  { key: 'rz', labelKey: 'pose.field.rz', step: 1 },
]

const status = computed(() => props.poseResult?.status ?? 'idle')
const statusLabel = computed(() => t(`pose.status.${status.value}` as MessageKey))
const canApply = computed(() => props.poseResult?.status === 'solved' && Boolean(props.poseResult.joints))

const residualText = computed(() => {
  const result = props.poseResult
  if (!result) return null
  if (result.positionErrorMm === null || result.orientationErrorDeg === null) return null
  return t('pose.residual', {
    position: result.positionErrorMm.toFixed(3),
    orientation: result.orientationErrorDeg.toFixed(3),
    iterations: result.iterations,
    seeds: result.seedsTried,
  })
})

const statusTone = computed(() => {
  if (status.value === 'solved') return 'success'
  if (status.value === 'idle') return 'idle'
  if (status.value === 'collision-blocked') return 'warning'
  return 'danger'
})

function display(field: keyof PoseSolveTargetFields): string {
  const value = props.poseTarget[field]
  return Number.isInteger(value) ? String(value) : value.toFixed(4)
}

function onFieldChange(field: keyof PoseSolveTargetFields, event: Event): void {
  const value = Number((event.target as HTMLInputElement).value)
  if (Number.isFinite(value)) emit('update-field', field, value)
}
</script>

<template>
  <section class="pose-solve-panel data-panel" aria-labelledby="pose-solve-heading" data-testid="pose-solve-panel">
    <header class="pose-solve-heading">
      <div>
        <span class="eyebrow">{{ t('pose.eyebrow') }}</span>
        <h2 id="pose-solve-heading">{{ t('pose.heading') }}</h2>
      </div>
      <span class="pose-solve-chip">DLS · 6 DOF</span>
    </header>

    <p class="pose-solve-note">{{ t('pose.note') }}</p>

    <div class="pose-solve-fields">
      <label v-for="field in fields" :key="field.key" class="pose-solve-field">
        <span>{{ t(field.labelKey) }}</span>
        <input
          type="number"
          :step="field.step"
          :value="display(field.key)"
          :data-testid="`pose-${field.key}`"
          @change="onFieldChange(field.key, $event)"
        />
      </label>
    </div>

    <div class="pose-solve-actions">
      <button type="button" class="pose-solve-secondary" data-testid="pose-sync-current" @click="emit('sync-current')">
        {{ t('pose.syncCurrent') }}
      </button>
      <button type="button" class="pose-solve-primary" data-testid="solve-pose" :disabled="disabled" @click="emit('solve')">
        <UiIcon name="target" :size="13" />
        <span>{{ t('pose.solve') }}</span>
        <span class="pose-solve-code">{{ t('pose.solveCode') }}</span>
      </button>
    </div>

    <div
      class="pose-solve-status"
      :class="`tone-${statusTone}`"
      role="status"
      aria-live="polite"
      data-testid="pose-solve-status"
      :data-status="status"
    >
      <strong>{{ statusLabel }}</strong>
      <p v-if="status !== 'idle'">
        <span v-if="residualText">{{ residualText }}</span>
        <span v-if="poseResult?.collision"> · {{ t('pose.collision', { targets: poseResult.collision }) }}</span>
      </p>
      <p v-if="poseResult?.reason && status !== 'solved'" class="pose-solve-reason">
        {{ t('pose.reason', { reason: poseResult.reason }) }}
      </p>
      <p v-if="status === 'solved'" class="pose-solve-hint">{{ t('pose.appliedHint') }}</p>
      <p v-else-if="status !== 'idle'" class="pose-solve-hint">{{ t('pose.failedKeepsPose') }}</p>
    </div>

    <button
      v-if="poseResult && poseResult.status === 'collision-blocked'"
      type="button"
      class="pose-solve-apply"
      disabled
      data-testid="pose-apply"
    >
      {{ t('pose.apply') }}
    </button>
    <button
      v-else-if="poseResult"
      type="button"
      class="pose-solve-apply"
      :disabled="!canApply"
      data-testid="pose-apply"
      @click="emit('apply')"
    >
      {{ t('pose.apply') }}
    </button>
  </section>
</template>

<style scoped>
.pose-solve-panel {
  display: flex;
  flex-direction: column;
  gap: 7px;
  padding: 9px 10px 10px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
}

.pose-solve-heading {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 8px;
}

.pose-solve-heading h2 {
  margin: 3px 0 0;
  font-size: 13px;
  font-weight: 600;
  line-height: 1.25;
  color: var(--color-text-primary);
}

.pose-solve-chip {
  flex: none;
  padding: 1px 5px;
  border: 1px solid var(--color-border-subtle);
  font-family: var(--font-mono);
  font-size: 8px;
  color: var(--color-text-tertiary);
  white-space: nowrap;
}

.pose-solve-note {
  margin: 0;
  font-size: 9px;
  line-height: 1.6;
  color: var(--color-text-secondary);
}

.pose-solve-fields {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 5px;
}

.pose-solve-field {
  display: flex;
  flex-direction: column;
  gap: 2px;
  min-width: 0;
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.pose-solve-field input {
  width: 100%;
  min-width: 0;
  box-sizing: border-box;
  padding: 3px 4px;
  border: 1px solid var(--color-border-default);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-family: var(--font-numeric);
  font-size: 10px;
}

.pose-solve-field input:focus-visible {
  outline: 1px solid var(--color-focus-ring);
  outline-offset: 1px;
}

.pose-solve-actions {
  display: flex;
  gap: 5px;
  flex-wrap: wrap;
}

.pose-solve-secondary,
.pose-solve-primary,
.pose-solve-apply {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  padding: 4px 7px;
  border: 1px solid var(--color-border-strong);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-size: 9.5px;
  cursor: pointer;
}

.pose-solve-primary {
  flex: 1 1 auto;
  justify-content: center;
  border-color: var(--color-accent);
  background: var(--color-accent-subtle);
}

.pose-solve-primary:disabled,
.pose-solve-apply:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.pose-solve-code {
  font-family: var(--font-mono);
  font-size: 7.5px;
  letter-spacing: 0.04em;
  color: var(--color-text-tertiary);
}

.pose-solve-apply {
  width: 100%;
  justify-content: center;
}

.pose-solve-status {
  display: flex;
  flex-direction: column;
  gap: 2px;
  padding: 5px 6px;
  border-left: 2px solid var(--color-border-default);
  background: var(--color-surface);
}

.pose-solve-status strong {
  font-size: 10px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.pose-solve-status p {
  margin: 0;
  font-size: 9px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.pose-solve-status.tone-success {
  border-left-color: var(--color-success);
}

.pose-solve-status.tone-danger {
  border-left-color: var(--color-danger);
}

.pose-solve-status.tone-warning {
  border-left-color: var(--color-warning);
}

.pose-solve-hint,
.pose-solve-reason {
  color: var(--color-text-tertiary);
}
</style>
