<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import type {
  DiagnosticJogRecord,
  DiagnosticReferenceRecord,
  DiagnosticSessionRecord,
} from '../domain/diagnostic'
import { useI18n, type MessageKey } from '../i18n/messages'
import UiIcon from './UiIcon.vue'

interface JointOption {
  index: number
  id: string
  label: string
  minDeg: number
  maxDeg: number
  currentDeg: number
}

interface ObstacleOption {
  id: string
  label: string
}

const props = defineProps<{
  session: DiagnosticSessionRecord | null
  paused: DiagnosticJogRecord | null
  jointOptions: JointOption[]
  obstacleOptions: ObstacleOption[]
  referenceRunning: boolean
  canGenerateReference: boolean
  disabled: boolean
}>()

const emit = defineEmits<{
  (event: 'enter'): void
  (event: 'exit'): void
  (event: 'jog', index: number, degrees: number): void
  (event: 'continue'): void
  (event: 'replay', id: string): void
  (event: 'save'): void
  (event: 'generate-reference', ids: string[]): void
  (event: 'cancel-reference'): void
}>()

const { t } = useI18n()
const selectedJoint = ref(0)
const targetDeg = ref(0)
const ignoredIds = ref<string[]>([])

const currentOption = computed<JointOption | null>(
  () => props.jointOptions.find((item) => item.index === selectedJoint.value) ?? props.jointOptions[0] ?? null,
)
const lastRecord = computed<DiagnosticJogRecord | null>(() => {
  const records = props.session?.records ?? []
  return records.length > 0 ? records[records.length - 1] : null
})

watch(
  () => props.session?.id,
  (id) => {
    if (!id) return
    targetDeg.value = Math.round((currentOption.value?.currentDeg ?? 0) * 100) / 100
    ignoredIds.value = [...props.obstacleOptions.map((item) => item.id)]
  },
  { immediate: true },
)

watch(selectedJoint, () => {
  targetDeg.value = Math.round((currentOption.value?.currentDeg ?? 0) * 100) / 100
})

function onJog(): void {
  if (!currentOption.value || !Number.isFinite(targetDeg.value)) return
  emit('jog', currentOption.value.index, targetDeg.value)
}

function toggleIgnored(id: string, checked: boolean): void {
  ignoredIds.value = checked
    ? [...new Set([...ignoredIds.value, id])]
    : ignoredIds.value.filter((item) => item !== id)
}

function pairLabel(record: DiagnosticJogRecord): string {
  return record.hit ? `${record.hit.source} × ${record.hit.targetId}` : t('diag.hitNone')
}

function referenceStatusLabel(status: DiagnosticReferenceRecord['status']): string {
  return t(`diag.referenceStatus.${status}` as MessageKey)
}

function referenceKind(record: DiagnosticJogRecord): string {
  return t(`diag.kind.${record.kind}` as MessageKey)
}
</script>

<template>
  <section class="diagnostic-panel data-panel" aria-labelledby="diagnostic-heading" data-testid="diagnostic-panel">
    <header class="diag-heading">
      <div>
        <span class="eyebrow">V2.0 · DIAGNOSTIC</span>
        <h2 id="diagnostic-heading">{{ t('diag.heading') }}</h2>
      </div>
      <span v-if="session" class="diag-badge" data-testid="diagnostic-badge">{{ t('diag.badge') }}</span>
    </header>

    <template v-if="!session">
      <button
        type="button"
        class="diag-action diag-action--primary"
        data-testid="enter-diagnostic"
        :disabled="disabled"
        @click="emit('enter')"
      >
        <UiIcon name="warn" :size="12" />
        <span>{{ t('diag.enter') }}</span>
      </button>
      <p class="diag-hint">{{ t('diag.hint') }}</p>
    </template>

    <template v-else>
      <p class="diag-hint" data-testid="diagnostic-session-id">{{ session.id }} · {{ t('diag.hint') }}</p>
      <div class="diag-row">
        <label class="diag-field">
          <span>{{ t('diag.joint') }}</span>
          <select v-model.number="selectedJoint" data-testid="diagnostic-joint-select">
            <option v-for="item in jointOptions" :key="item.index" :value="item.index">{{ item.id }}</option>
          </select>
        </label>
        <label class="diag-field">
          <span>{{ t('diag.targetDeg') }}</span>
          <input v-model.number="targetDeg" type="number" step="0.5" data-testid="diagnostic-jog-target" />
        </label>
        <button type="button" class="diag-action" data-testid="diagnostic-jog" @click="onJog">
          {{ t('diag.jog') }}
        </button>
      </div>
      <p v-if="currentOption" class="diag-meta" data-testid="diagnostic-joint-meta">
        {{
          t('diag.current', {
            current: currentOption.currentDeg.toFixed(2),
            min: currentOption.minDeg.toFixed(1),
            max: currentOption.maxDeg.toFixed(1),
          })
        }}
      </p>

      <div v-if="paused" class="diag-paused" data-testid="diagnostic-paused">
        <strong>{{ t('diag.pausedTitle') }}</strong>
        <p data-testid="diagnostic-paused-detail">
          {{
            t('diag.paused', {
              pair: pairLabel(paused),
              index: paused.operationId,
              from: paused.hitFromDeg === null ? '—' : paused.hitFromDeg.toFixed(2),
              to: paused.hitToDeg === null ? '—' : paused.hitToDeg.toFixed(2),
              command: paused.commandId ?? '—',
            })
          }}
        </p>
        <div class="diag-actions">
          <button type="button" class="diag-action" data-testid="diagnostic-continue" @click="emit('continue')">
            {{ t('diag.continue') }}
          </button>
          <button
            type="button"
            class="diag-action"
            data-testid="diagnostic-replay-record"
            @click="emit('replay', paused.id)"
          >
            {{ t('diag.replay') }}
          </button>
        </div>
      </div>

      <p v-if="lastRecord" class="diag-meta" data-testid="diagnostic-last-record">
        {{
          t('diag.lastRecord', {
            id: lastRecord.id,
            kind: referenceKind(lastRecord),
            pair: pairLabel(lastRecord),
            time: lastRecord.simulatedTime.toFixed(3),
            command: lastRecord.commandId ?? '—',
          })
        }}
        <button
          v-if="lastRecord.id !== paused?.id"
          type="button"
          class="diag-action diag-action--inline"
          data-testid="diagnostic-replay-last"
          @click="emit('replay', lastRecord.id)"
        >
          {{ t('diag.replay') }}
        </button>
      </p>

      <div class="diag-actions">
        <button type="button" class="diag-action" data-testid="diagnostic-save" @click="emit('save')">
          {{ t('diag.save') }}
        </button>
        <button type="button" class="diag-action" data-testid="exit-diagnostic" @click="emit('exit')">
          {{ t('diag.exit') }}
        </button>
      </div>

      <div class="diag-reference">
        <h3>{{ t('diag.referenceHeading') }}</h3>
        <p class="diag-hint">{{ t('diag.referenceNote') }}</p>
        <template v-if="canGenerateReference || referenceRunning">
          <fieldset v-if="!referenceRunning" class="diag-obstacles">
            <legend>{{ t('diag.ignore') }}</legend>
            <label v-for="item in obstacleOptions" :key="item.id" class="diag-obstacle">
              <input
                type="checkbox"
                :checked="ignoredIds.includes(item.id)"
                :data-testid="`reference-ignore-${item.id}`"
                @change="toggleIgnored(item.id, ($event.target as HTMLInputElement).checked)"
              />
              <span>{{ item.label }}</span>
            </label>
          </fieldset>
          <button
            v-if="!referenceRunning"
            type="button"
            class="diag-action"
            data-testid="generate-diagnostic-reference"
            @click="emit('generate-reference', ignoredIds)"
          >
            {{ t('diag.generateReference') }}
          </button>
          <button
            v-else
            type="button"
            class="diag-action diag-action--danger"
            data-testid="cancel-diagnostic-reference"
            @click="emit('cancel-reference')"
          >
            {{ t('diag.cancelReference') }}
          </button>
        </template>
        <p v-else class="diag-meta" data-testid="reference-unavailable">{{ t('diag.referenceUnavailable') }}</p>

        <ul v-if="session.references.length" class="diag-reference-list" role="list">
          <li
            v-for="reference in session.references"
            :key="reference.id"
            class="diag-reference-item"
            :data-testid="`diagnostic-reference-${reference.id}`"
            :data-status="reference.status"
          >
            <strong>{{ reference.id }} · {{ referenceStatusLabel(reference.status) }}</strong>
            <p>
              {{
                t('diag.referenceMeta', {
                  ignored: reference.ignoredObstacleIds.join(', ') || '—',
                  seed: reference.seed === null ? '—' : `0x${reference.seed.toString(16)}`,
                  configured: reference.budget.configured ?? '—',
                  actual: reference.budget.actual ?? '—',
                  ms: reference.computeMs === null ? '—' : reference.computeMs.toFixed(1),
                  interval: reference.sampling.sampleInterval ?? '—',
                  samples: reference.sampling.samples ?? '—',
                })
              }}
            </p>
            <p v-if="reference.fullEvaluation" data-testid="diagnostic-reference-full">
              {{
                t('diag.referenceFull', {
                  generation: reference.fullEvaluation.candidate.generation,
                  validation: reference.fullEvaluation.validation.status,
                  events: reference.fullEvaluation.validation.events.length,
                })
              }}
            </p>
            <p class="diag-meta" data-testid="diagnostic-reference-exit">
              {{ t('diag.referenceExit', { reason: reference.exitReason }) }}
            </p>
          </li>
        </ul>
      </div>
    </template>
  </section>
</template>

<style scoped>
.diagnostic-panel {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 9px 10px 10px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-left: 2px solid var(--scene-diagnostic);
  border-radius: 1px;
}

.diag-heading {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 8px;
}

.diag-heading h2 {
  margin: 3px 0 0;
  font-size: 13px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.diag-badge {
  padding: 2px 5px;
  border: 1px solid var(--scene-diagnostic);
  color: var(--color-text-primary);
  font-size: 8.5px;
  line-height: 1.4;
  text-align: right;
}

.diag-hint,
.diag-meta {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-tertiary);
  overflow-wrap: anywhere;
}

.diag-row {
  display: flex;
  align-items: flex-end;
  gap: 5px;
  flex-wrap: wrap;
}

.diag-field {
  display: flex;
  flex-direction: column;
  gap: 2px;
  font-size: 8.5px;
  color: var(--color-text-secondary);
}

.diag-field select,
.diag-field input {
  height: 24px;
  width: 66px;
  padding: 0 3px;
  border: 1px solid var(--color-border-default);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-size: 9.5px;
}

.diag-action {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  min-height: 24px;
  padding: 3px 8px;
  border: 1px solid var(--color-border-strong);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-size: 9.5px;
  cursor: pointer;
}

.diag-action:hover:not(:disabled),
.diag-action:focus-visible {
  border-color: var(--color-accent);
}

.diag-action:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.diag-action--primary {
  border-color: var(--scene-diagnostic);
}

.diag-action--danger {
  border-color: var(--color-danger);
  color: var(--color-danger);
}

.diag-action--inline {
  min-height: 18px;
  padding: 1px 5px;
  margin-left: 4px;
}

.diag-actions {
  display: flex;
  flex-wrap: wrap;
  gap: 5px;
}

.diag-paused {
  padding: 5px 6px;
  border: 1px solid var(--color-warning);
  background: var(--color-surface);
}

.diag-paused strong {
  font-size: 9.5px;
  color: var(--color-warning);
}

.diag-paused p {
  margin: 2px 0 4px;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.diag-reference {
  display: flex;
  flex-direction: column;
  gap: 4px;
  padding-top: 5px;
  border-top: 1px solid var(--color-border-subtle);
}

.diag-reference h3 {
  margin: 0;
  font-size: 10px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.diag-obstacles {
  display: flex;
  flex-wrap: wrap;
  gap: 3px 10px;
  margin: 0;
  padding: 4px 5px;
  border: 1px solid var(--color-border-subtle);
  font-size: 8.5px;
  color: var(--color-text-secondary);
}

.diag-obstacles legend {
  padding: 0 3px;
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.diag-obstacle {
  display: inline-flex;
  align-items: center;
  gap: 3px;
}

.diag-reference-list {
  list-style: none;
  margin: 0;
  padding: 0;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.diag-reference-item {
  padding: 4px 5px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface);
}

.diag-reference-item strong {
  font-size: 9px;
  color: var(--color-text-primary);
}

.diag-reference-item p {
  margin: 2px 0 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}
</style>
