<script setup lang="ts">
import { computed, ref } from 'vue'
import type { MotionPlan } from '../domain/motionPlan'
import { motionPlanCommandCounts } from '../domain/motionPlan'
import type {
  PlanLibraryEntry,
  PlanLibraryState,
  PlanReviewRecord,
} from '../domain/planLibrary'
import { planFingerprint } from '../domain/planLibrary'
import { useI18n, type MessageKey } from '../i18n/messages'
import type { InterruptionInfo } from '../composables/useWorkcell'
import type { CandidateEvaluation, ValidationEvent } from '../simulation/resultContract'
import UiIcon from './UiIcon.vue'

const props = defineProps<{
  evaluation: CandidateEvaluation | null
  plan: MotionPlan | null
  selectedEventId: string | null
  selectedEvent: ValidationEvent | null
  diagnosticReplayActive: boolean
  diagnosticReplayAvailable: boolean
  autoSolveEnabled: boolean
  canRevalidate: boolean
  planLibrary?: PlanLibraryState
  reviewPlan?: MotionPlan | null
  reviewPlanEntry?: PlanLibraryEntry | null
  reviewBlockedCode?: string | null
  sceneRevision?: number
  robotId?: string
  latestReview?: PlanReviewRecord | null
  latestReviewRecord?: PlanReviewRecord | null
  interruption?: InterruptionInfo | null
  failedTargetWorld?: [number, number, number] | null
}>()

const emit = defineEmits<{
  (event: 'select-event', id: string | null): void
  (event: 'diagnostic-replay'): void
  (event: 'locate-partial-end'): void
  (event: 'update:auto-solve', value: boolean): void
  (event: 'revalidate'): void
  (event: 'select-review-plan', id: string | null): void
  (event: 'designate-baseline', id: string | null): void
  (event: 'adopt-working', id: string | null): void
}>()

const { t } = useI18n()

const failedTargetPinned = ref(false)

const generation = computed(() => props.evaluation?.candidate.generation ?? 'none')
const validationStatus = computed(() => props.evaluation?.validation.status ?? 'not-validated')
const replay = computed(() => props.evaluation?.replay.eligibility ?? 'none')
const permit = computed(() => props.evaluation?.permit.normalExecution === true)

const generationLabel = computed(() => t(`verify.generation.${generation.value}` as MessageKey))
const validationLabel = computed(() => t(`verify.validation.${validationStatus.value}` as MessageKey))
const replayLabel = computed(() => t(`verify.replay.${replay.value}` as MessageKey))

const library = computed<PlanLibraryState>(
  () => props.planLibrary ?? { entries: [], baselineId: null, workingId: null, reviewId: null },
)
const entries = computed<PlanLibraryEntry[]>(() => library.value.entries)
const baselineEntry = computed<PlanLibraryEntry | null>(
  () => entries.value.find((entry) => entry.id === library.value.baselineId) ?? null,
)
const workingEntry = computed<PlanLibraryEntry | null>(
  () => entries.value.find((entry) => entry.id === library.value.workingId) ?? null,
)
const reviewBlockedText = computed(() =>
  props.reviewBlockedCode ? t(`verify.reviewBlocked.${props.reviewBlockedCode}` as MessageKey) : '',
)
const staleRecord = computed<PlanReviewRecord | null>(() =>
  props.latestReview && props.latestReview.stale ? props.latestReview : null,
)
const staleRecordSummary = computed(() => {
  const record = staleRecord.value
  if (!record) return ''
  return t('verify.staleSummary', {
    generation: record.evaluation.candidate.generation,
    validation: record.evaluation.validation.status,
    events: record.evaluation.validation.events.length,
  })
})
const reviewTargetSummary = computed(() => {
  const entry = props.reviewPlanEntry
  if (!entry) return t('verify.reviewTargetNone')
  return t('verify.reviewTargetSummary', {
    label: entry.plan.name,
    source: entry.origin,
    id: entry.id,
  })
})
const reviewFingerprint = computed(() => (props.reviewPlan ? planFingerprint(props.reviewPlan) : ''))
const reviewInitialJoints = computed(() => (props.reviewPlan ? JSON.stringify(props.reviewPlan.initialJoints) : ''))

function reviewOptionLabel(entry: PlanLibraryEntry): string {
  return t('verify.planOption', {
    name: entry.plan.name,
    origin: entry.origin,
    id: entry.id,
    passed: entry.passed ? t('verify.passedTag') : '',
  })
}

function onReviewPlanChange(event: Event): void {
  const value = (event.target as HTMLSelectElement).value
  emit('select-review-plan', value ? value : null)
}

const interruptionFact = computed<InterruptionInfo | null>(() => props.interruption ?? null)
const interruptionFrameText = computed(() => {
  const info = interruptionFact.value
  if (!info || info.frame === null || info.frames === null) return t('verify.interruptionNone')
  return t('verify.interruptionFrameValue', { frame: info.frame, frames: info.frames })
})
const interruptionLastSampleText = computed(() => {
  const info = interruptionFact.value
  if (!info || info.lastSampleIndex === null || info.lastSampleTime === null) return t('verify.interruptionNone')
  return t('verify.interruptionSampleValue', {
    index: info.lastSampleIndex,
    time: info.lastSampleTime.toFixed(3),
  })
})
const interruptionNextMissingText = computed(() => {
  const info = interruptionFact.value
  if (!info || info.nextMissingTime === null) return t('verify.interruptionUnknown')
  return t('verify.interruptionMissingValue', { time: info.nextMissingTime.toFixed(3) })
})

const generationDetail = computed(() => {
  const e = props.evaluation
  if (!e) return ''
  if (e.candidate.generation === 'complete') {
    return t('verify.detail.complete', {
      steps: e.candidate.sequence?.steps.length ?? 0,
      samples: e.candidate.sequence?.samples.length ?? 0,
    })
  }
  if (e.candidate.generation === 'partial') {
    return t('verify.detail.partial', { samples: e.candidate.partial?.samples.length ?? 0 })
  }
  return t('verify.detail.none')
})

const checkedDetail = computed(() => {
  const e = props.evaluation
  if (!e) return ''
  if (e.validation.status === 'passed' || e.validation.status === 'failed') {
    return t('verify.detail.checked', { samples: e.validation.samples, substeps: e.validation.substeps })
  }
  return t('verify.detail.unchecked')
})

const events = computed<ValidationEvent[]>(() => props.evaluation?.validation.events ?? [])
const failure = computed(() => props.evaluation?.candidate.failure ?? null)
const checks = computed(() => props.evaluation?.validation.checks ?? null)
const issues = computed(() => props.evaluation?.issues ?? [])

const checkRule = computed(() => {
  const value = checks.value
  if (!value) return t('verify.checksMissing')
  return t('verify.eventRule', {
    interval: value.sampleInterval ?? '—',
    substeps: value.substepsChecked,
    tolerance: (value.contactToleranceM * 1000).toFixed(1),
  })
})

const planSummary = computed(() => {
  const plan = props.plan
  if (!plan) return null
  const counts = motionPlanCommandCounts(plan)
  return t('verify.planSummary', {
    total: counts.total,
    moveJ: counts.moveJ,
    moveL: counts.moveL,
    gripper: counts.gripper,
    source: plan.source,
  })
})

const partial = computed(() => (props.evaluation?.candidate.generation === 'partial' ? props.evaluation.candidate.partial : null))
const showDiagnosticReplay = computed(() => Boolean(props.evaluation) && !permit.value && replay.value !== 'none')
const selectedSummary = computed(() => {
  const event = props.selectedEvent
  if (!event) return null
  return t('verify.selected', {
    id: event.id,
    source: event.source ?? '—',
    target: event.targetId ?? '—',
    time: event.firstTime.toFixed(3),
  })
})

function eventKindLabel(kind: ValidationEvent['kind']): string {
  return t(`verify.eventKind.${kind}` as MessageKey)
}

function eventMeta(event: ValidationEvent): string {
  return t('verify.eventMeta', {
    step: event.stepId ?? '—',
    from: event.fromSampleIndex ?? '—',
    to: event.toSampleIndex ?? '—',
    first: event.firstTime.toFixed(3),
    last: event.lastTime.toFixed(3),
    count: event.violationCount,
  })
}

function onAutoSolveChange(event: Event): void {
  emit('update:auto-solve', (event.target as HTMLInputElement).checked)
}

function residualText(): string | null {
  const ik = failure.value?.ik
  if (!ik) return null
  if (ik.positionError === null || ik.orientationError === null) return null
  return t('pose.residual', {
    position: (ik.positionError * 1000).toFixed(3),
    orientation: ((ik.orientationError * 180) / Math.PI).toFixed(3),
    iterations: ik.iterations ?? '—',
    seeds: ik.seedsTried ?? '—',
  })
}
</script>

<template>
  <section class="verification-panel data-panel" aria-labelledby="verification-heading" data-testid="verification-panel">
    <header class="verify-heading">
      <div>
        <span class="eyebrow">{{ t('verify.eyebrow') }}</span>
        <h2 id="verification-heading">{{ t('verify.heading') }}</h2>
      </div>
      <label class="auto-solve-toggle" :title="t('inspector.autoSolveHint')">
        <input
          type="checkbox"
          :checked="autoSolveEnabled"
          data-testid="auto-solve-toggle"
          @change="onAutoSolveChange"
        />
        <span>{{ t('inspector.autoSolve') }}</span>
      </label>
    </header>

    <div class="verify-plan-library" data-testid="plan-library">
      <div class="verify-plan-row">
        <label class="verify-plan-label" for="review-plan-select">{{ t('verify.reviewTarget') }}</label>
        <select
          id="review-plan-select"
          class="verify-plan-select"
          data-testid="review-plan-select"
          :value="library.reviewId ?? ''"
          :disabled="entries.length === 0"
          @change="onReviewPlanChange"
        >
          <option value="">{{ t('verify.reviewTargetNone') }}</option>
          <option v-for="entry in entries" :key="entry.id" :value="entry.id">
            {{ reviewOptionLabel(entry) }}
          </option>
        </select>
      </div>
      <p
        class="verify-plan-meta"
        data-testid="review-target-summary"
        :data-plan-id="reviewPlanEntry?.id ?? ''"
        :data-plan-fingerprint="reviewFingerprint"
        :data-plan-initial-joints="reviewInitialJoints"
      >{{ reviewTargetSummary }}</p>
      <p class="verify-plan-meta" data-testid="review-scene-summary">
        {{ t('verify.reviewScene', { revision: sceneRevision ?? 0, robot: robotId ?? '—' }) }}
      </p>
      <p class="verify-plan-meta verify-plan-roles">
        <span data-testid="baseline-plan">{{
          baselineEntry ? t('verify.baseline', { name: baselineEntry.plan.name }) : t('verify.baselineNone')
        }}</span>
        <span data-testid="working-plan">{{
          workingEntry ? t('verify.working', { name: workingEntry.plan.name }) : t('verify.workingNone')
        }}</span>
      </p>
      <div class="verify-revalidate">
        <button
          type="button"
          class="verify-action"
          data-testid="revalidate-retained"
          :disabled="!canRevalidate"
          :data-blocked-reason="reviewBlockedCode ?? ''"
          :title="canRevalidate ? t('verify.revalidateHint') : reviewBlockedText"
          @click="emit('revalidate')"
        >
          <UiIcon name="check" :size="12" />
          <span>{{ t('verify.revalidate') }}</span>
        </button>
        <button
          type="button"
          class="verify-action"
          data-testid="set-baseline"
          :disabled="!reviewPlanEntry || library.baselineId === reviewPlanEntry.id"
          @click="emit('designate-baseline', reviewPlanEntry?.id ?? null)"
        >
          {{ t('verify.setBaseline') }}
        </button>
        <button
          type="button"
          class="verify-action"
          data-testid="adopt-working"
          :disabled="!reviewPlanEntry || library.workingId === reviewPlanEntry.id"
          @click="emit('adopt-working', reviewPlanEntry?.id ?? null)"
        >
          {{ t('verify.adoptWorking') }}
        </button>
      </div>
      <p v-if="reviewBlockedCode" class="verify-plan-blocked" data-testid="review-blocked-reason">
        {{ reviewBlockedText }}
      </p>
      <p v-else class="verify-action-hint">{{ t('verify.revalidateHint') }}</p>
    </div>

    <div v-if="staleRecord" class="verify-stale-record" data-testid="stale-review-record">
        <strong>{{ t('verify.staleTitle') }}</strong>
        <p data-testid="stale-review-body">
          {{
            t('verify.staleBody', {
              id: staleRecord.id,
              plan: staleRecord.planLabel,
              revision: staleRecord.sceneRevision,
              reason: staleRecord.staleReason ?? '',
            })
          }}
        </p>
        <p data-testid="stale-review-summary">{{ staleRecordSummary }}</p>
    </div>

    <template v-if="!evaluation">
      <p class="verify-empty" data-testid="verify-empty">{{ t('verify.empty') }}</p>
    </template>

    <template v-else>
      <div class="verify-grid">
        <div class="verify-card" data-testid="result-generation" :data-value="generation">
          <span class="verify-card-label">{{ t('verify.generation') }}</span>
          <strong>{{ generationLabel }}</strong>
          <small>{{ generationDetail }}</small>
        </div>
        <div class="verify-card" data-testid="result-validation" :data-value="validationStatus">
          <span class="verify-card-label">{{ t('verify.validation') }}</span>
          <strong>{{ validationLabel }}</strong>
          <small>{{ checkedDetail }}</small>
        </div>
        <div class="verify-card" data-testid="result-permit" :data-value="permit ? 'true' : 'false'">
          <span class="verify-card-label">{{ t('verify.permit') }}</span>
          <strong>{{ permit ? t('verify.permit.allowed') : t('verify.permit.denied') }}</strong>
          <small>{{ evaluation.permit.reason }}</small>
        </div>
        <div class="verify-card" data-testid="result-replay" :data-value="replay">
          <span class="verify-card-label">{{ t('verify.replay') }}</span>
          <strong>{{ replayLabel }}</strong>
          <small>{{ evaluation.replay.reason }}</small>
        </div>
      </div>

      <div v-if="interruption" class="verify-interruption" data-testid="interruption-panel">
        <h3>{{ t('verify.interruptionHeading') }}</h3>
        <dl>
          <div>
            <dt>{{ t('verify.interruptionCommand') }}</dt>
            <dd class="mono" data-testid="interruption-command">{{
              interruption.commandId ?? t('verify.interruptionNone')
            }}</dd>
          </div>
          <div>
            <dt>{{ t('verify.interruptionFrame') }}</dt>
            <dd class="mono" data-testid="interruption-frame">{{ interruptionFrameText }}</dd>
          </div>
          <div>
            <dt>{{ t('verify.interruptionLastSample') }}</dt>
            <dd class="mono" data-testid="interruption-last-sample">{{ interruptionLastSampleText }}</dd>
          </div>
          <div>
            <dt>{{ t('verify.interruptionNextMissing') }}</dt>
            <dd class="mono" data-testid="interruption-next-missing">{{ interruptionNextMissingText }}</dd>
          </div>
        </dl>
        <p class="verify-failure-wording" data-testid="interruption-reason">
          {{ interruption.failureReason ?? '—' }}
        </p>
        <p class="verify-plan-meta" data-testid="interruption-sample-meta">
          {{ t('verify.partialSampleMeta', { count: interruption.sampleCount }) }}
        </p>
        <p v-if="interruption.frame !== null && interruption.frame > 0" class="verify-plan-meta">
          {{ t('verify.interruptionUnknownTarget') }}
        </p>
        <p v-else-if="failedTargetWorld" class="verify-plan-meta" data-testid="interruption-target-kind">
          {{ t('verify.interruptionCommandTarget') }}
        </p>
      </div>

      <p v-if="planSummary" class="verify-plan-summary" data-testid="verify-plan-summary">{{ planSummary }}</p>

      <p v-if="issues.length" class="verify-issue" data-testid="result-issues">
        <UiIcon name="warn" :size="12" />
        <span>{{ issues.map((issue) => issue.code).join(', ') }}</span>
      </p>

      <div v-if="failure" class="verify-failure" data-testid="verify-failure">
        <h3>{{ t('verify.failureHeading') }}</h3>
        <dl>
          <div>
            <dt>{{ t('verify.failureCategory') }}</dt>
            <dd class="mono">{{ failure.category }}</dd>
          </div>
          <div>
            <dt>{{ t('verify.failureStage') }}</dt>
            <dd class="mono">{{ failure.stage }}</dd>
          </div>
          <div>
            <dt>{{ t('verify.failureReason') }}</dt>
            <dd class="mono">{{ failure.reason }}</dd>
          </div>
        </dl>
        <p class="verify-failure-wording">{{ failure.wording }}</p>
        <p v-if="residualText()" class="verify-failure-residual mono">{{ residualText() }}</p>
        <p v-if="failure.notes.length" class="verify-failure-note">{{ failure.notes.join(' · ') }}</p>
      </div>

      <div v-if="events.length" class="verify-events" data-testid="validation-events">
        <h3>{{ t('verify.eventsHeading', { count: events.length }) }}</h3>
        <ol class="verify-event-list" role="list">
          <li v-for="event in events" :key="event.id">
            <button
              type="button"
              class="verify-event-button"
              :class="{ 'is-selected': event.id === selectedEventId }"
              :data-testid="`validation-event-${event.id}`"
              :aria-pressed="event.id === selectedEventId"
              @click="emit('select-event', event.id)"
            >
              <span class="verify-event-kind">{{ eventKindLabel(event.kind) }}</span>
              <strong>{{ event.source ?? '—' }} × {{ event.targetId ?? '—' }}</strong>
              <span class="verify-event-meta">{{ eventMeta(event) }}</span>
            </button>
          </li>
        </ol>
        <p class="verify-rule">{{ checkRule }}</p>
        <p v-if="selectedSummary" class="verify-selected" data-testid="selected-event-summary">
          {{ selectedSummary }}
        </p>
        <p class="verify-highlight-note">{{ t('verify.highlightNote') }}</p>
      </div>
      <p v-else-if="evaluation.validation.status === 'passed'" class="verify-events-empty">
        {{ t('verify.eventsEmpty') }}
      </p>

      <div v-if="showDiagnosticReplay || partial" class="verify-actions">
        <button
          v-if="showDiagnosticReplay"
          type="button"
          class="verify-action verify-action--diagnostic"
          :class="{ 'is-active': diagnosticReplayActive }"
          data-testid="diagnostic-replay"
          :aria-pressed="diagnosticReplayActive"
          :disabled="!diagnosticReplayAvailable"
          @click="emit('diagnostic-replay')"
        >
          <UiIcon name="route" :size="12" />
          <span>{{
            diagnosticReplayActive
              ? t('verify.diagnosticReplayActive')
              : partial
                ? t('verify.playExisting')
                : t('verify.diagnosticReplay')
          }}</span>
        </button>
        <button
          v-if="partial"
          type="button"
          class="verify-action"
          data-testid="partial-locate-end"
          @click="emit('locate-partial-end')"
        >
          <span>{{ t('verify.partialLocateEnd') }}</span>
        </button>
        <button
          v-if="partial"
          type="button"
          class="verify-action"
          data-testid="view-failed-target"
          :disabled="!failedTargetWorld"
          @click="failedTargetPinned = !failedTargetPinned"
        >
          {{ t('verify.viewFailedTarget') }}
        </button>
        <p
          v-if="partial && failedTargetPinned"
          class="verify-action-hint"
          data-testid="failed-target-note"
        >
          {{ t('verify.failedTargetShown') }}
        </p>
        <p v-if="showDiagnosticReplay" class="verify-action-hint">{{ t('verify.diagnosticReplayHint') }}</p>
      </div>
    </template>
  </section>
</template>

<style scoped>
.verification-panel {
  display: flex;
  flex-direction: column;
  gap: 8px;
  padding: 9px 10px 10px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
}

.verify-heading {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 8px;
}

.verify-heading h2 {
  margin: 3px 0 0;
  font-size: 13px;
  font-weight: 600;
  line-height: 1.25;
  color: var(--color-text-primary);
}

.auto-solve-toggle {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  flex: 0 1 auto;
  font-size: 9px;
  line-height: 1.35;
  color: var(--color-text-secondary);
  text-align: right;
  cursor: pointer;
}

.auto-solve-toggle input {
  accent-color: var(--color-accent);
  width: 12px;
  height: 12px;
  margin: 0;
}

.verify-empty {
  margin: 0;
  font-size: 10px;
  line-height: 1.65;
  color: var(--color-text-secondary);
}

.verify-plan-library {
  display: flex;
  flex-direction: column;
  gap: 4px;
  padding: 7px 8px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface);
}

.verify-plan-row {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 0;
}

.verify-plan-label {
  flex: none;
  font-size: 9px;
  color: var(--color-text-secondary);
}

.verify-plan-select {
  flex: 1 1 auto;
  min-width: 0;
  height: 24px;
  padding: 0 4px;
  border: 1px solid var(--color-border-default);
  background: var(--color-surface-sunken);
  color: var(--color-text-primary);
  font-size: 9.5px;
}

.verify-plan-meta {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-tertiary);
  overflow-wrap: anywhere;
}

.verify-plan-roles {
  display: flex;
  flex-wrap: wrap;
  gap: 4px 10px;
  color: var(--color-text-secondary);
}

.verify-plan-blocked {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-warning);
}

.verify-stale-record {
  display: flex;
  flex-direction: column;
  gap: 2px;
  padding: 6px 7px;
  border: 1px dashed var(--color-border-strong);
  background: var(--color-surface);
}

.verify-stale-record strong {
  font-size: 9.5px;
  font-weight: 600;
  color: var(--color-warning);
}

.verify-stale-record p {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.verify-interruption {
  display: flex;
  flex-direction: column;
  gap: 4px;
  padding: 6px 7px;
  border: 1px solid var(--color-border-subtle);
  border-left: 2px solid var(--color-warning);
  background: var(--color-surface);
}

.verify-interruption h3 {
  margin: 0;
  font-size: 10px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.verify-interruption dl {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 3px 8px;
  margin: 0;
}

.verify-interruption dl div {
  min-width: 0;
}

.verify-interruption dt {
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.verify-interruption dd {
  margin: 0;
  font-size: 9px;
  color: var(--color-text-primary);
  overflow-wrap: anywhere;
}

.verify-revalidate {
  display: flex;
  flex-wrap: wrap;
  gap: 5px;
}

.verify-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 5px;
}

.verify-card {
  display: flex;
  flex-direction: column;
  gap: 2px;
  min-width: 0;
  padding: 5px 6px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface);
}

.verify-card-label {
  font-family: var(--font-mono);
  font-size: 8px;
  letter-spacing: 0.08em;
  text-transform: uppercase;
  color: var(--color-text-tertiary);
}

.verify-card strong {
  font-size: 11px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.verify-card small {
  font-size: 8.5px;
  line-height: 1.45;
  color: var(--color-text-tertiary);
  overflow-wrap: anywhere;
}

.verify-card[data-value='complete'] strong,
.verify-card[data-value='passed'] strong,
.verify-card[data-value='true'] strong {
  color: var(--color-success);
}

.verify-card[data-value='failed'] strong,
.verify-card[data-value='none'] strong {
  color: var(--color-danger);
}

.verify-card[data-value='partial'] strong,
.verify-card[data-value='incomplete'] strong,
.verify-card[data-value='not-validated'] strong {
  color: var(--color-warning);
}

.verify-plan-summary,
.verify-rule,
.verify-highlight-note,
.verify-events-empty,
.verify-event-meta,
.verify-selected {
  margin: 0;
  font-size: 9px;
  line-height: 1.55;
  color: var(--color-text-tertiary);
}

.verify-plan-summary {
  color: var(--color-text-secondary);
}

.verify-issue {
  display: flex;
  align-items: flex-start;
  gap: 4px;
  margin: 0;
  font-size: 9px;
  line-height: 1.5;
  color: var(--color-danger);
}

.verify-failure h3,
.verify-events h3 {
  margin: 0 0 5px;
  font-size: 10px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.verify-failure dl {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 4px;
  margin: 0 0 4px;
}

.verify-failure dl div {
  min-width: 0;
}

.verify-failure dt {
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.verify-failure dd {
  margin: 0;
  font-size: 9px;
  overflow-wrap: anywhere;
  color: var(--color-text-primary);
}

.verify-failure-wording,
.verify-failure-residual,
.verify-failure-note {
  margin: 0 0 3px;
  font-size: 9px;
  line-height: 1.55;
  color: var(--color-text-secondary);
}

.verify-failure-note {
  color: var(--color-text-tertiary);
}

.verify-event-list {
  list-style: none;
  margin: 0 0 5px;
  padding: 0;
  display: flex;
  flex-direction: column;
  gap: 3px;
  max-height: 190px;
  overflow-y: auto;
}

.verify-event-button {
  display: grid;
  grid-template-columns: auto minmax(0, 1fr);
  gap: 1px 6px;
  width: 100%;
  padding: 4px 6px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface);
  color: var(--color-text-primary);
  text-align: left;
  cursor: pointer;
  font: inherit;
}

.verify-event-button:hover,
.verify-event-button:focus-visible {
  border-color: var(--color-border-strong);
}

.verify-event-button.is-selected {
  border-color: var(--color-accent);
  background: var(--color-accent-subtle);
}

.verify-event-kind {
  grid-row: 1 / span 2;
  align-self: center;
  padding: 1px 4px;
  border: 1px solid var(--color-danger);
  font-size: 8px;
  line-height: 1.4;
  color: var(--color-danger);
  white-space: nowrap;
}

.verify-event-button strong {
  font-size: 9.5px;
  font-weight: 600;
  overflow-wrap: anywhere;
}

.verify-event-meta {
  grid-column: 2;
}

.verify-selected {
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.verify-actions {
  display: flex;
  flex-wrap: wrap;
  gap: 5px;
}

.verify-action {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  padding: 4px 8px;
  border: 1px solid var(--color-border-strong);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-size: 9.5px;
  cursor: pointer;
}

.verify-action:hover:not(:disabled),
.verify-action:focus-visible {
  border-color: var(--color-accent);
}

.verify-action:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.verify-action--diagnostic,
.verify-action--diagnostic.is-active {
  border-color: var(--color-warning);
  color: var(--color-warning);
}

.verify-action-hint {
  flex: 1 1 100%;
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-tertiary);
}

.mono {
  font-family: var(--font-mono);
}
</style>
