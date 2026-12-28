<script setup lang="ts">
import { computed } from 'vue'
import type {
  ManualGraspActionRecord,
  ManualGraspAutoFailureView,
  ManualGraspBindingView,
  ManualGraspFormState,
  ManualGraspPlaceHelperView,
  ManualGraspResultView,
  ManualGraspSeedRecord,
  ManualGraspValidationView,
  ManualGraspWorkpieceView,
} from '../composables/useWorkcell'
import type { Quat, Vec3 } from '../domain/math'
import type { GraspCandidateSearch } from '../simulation/graspStrategies'
import { useI18n, type MessageKey } from '../i18n/messages'

const props = defineProps<{
  robotId: string
  robotName: string
  workpiece: ManualGraspWorkpieceView | null
  autoSearch: GraspCandidateSearch | null
  autoFailure: ManualGraspAutoFailureView | null
  draft: ManualGraspFormState
  actions: ManualGraspActionRecord[]
  activeActionId: string | null
  activeEffective: boolean
  activeTargetMatches: boolean
  validation: ManualGraspValidationView | null
  expectedAperture: number | null
  result: ManualGraspResultView | null
  binding: ManualGraspBindingView | null
  standardPlace: { targetYawDeg: number; quaternion: Quat }
  derivedPlace: Quat | null
  placeHelper: ManualGraspPlaceHelperView | null
  seed: ManualGraspSeedRecord | null
  disabled: boolean
  solving: boolean
}>()

const emit = defineEmits<{
  (event: 'update-field', path: string, value: string): void
  (event: 'seed-candidate', candidateId?: string): void
  (event: 'apply-standard-place'): void
  (event: 'clear-place'): void
  (event: 'validate'): void
  (event: 'verify'): void
  (event: 'save'): void
  (event: 'select-action', id: string): void
  (event: 'deactivate'): void
}>()

const { t } = useI18n()

/** 四元数 / 向量输入的固定轴顺序；testid 后缀使用小写轴名。 */
const AXES4 = ['x', 'y', 'z', 'w'] as const
const AXES3 = ['x', 'y', 'z'] as const

const autoCandidates = computed(() => props.autoSearch?.candidates ?? [])
const autoNotes = computed(() => props.autoSearch?.notes ?? [])
const autoRejections = computed(() => props.autoSearch?.rejections ?? [])

function onInput(path: string, event: Event): void {
  emit('update-field', path, (event.target as HTMLInputElement).value)
}

function fmtNumber(value: number | null | undefined, digits = 4): string {
  if (value === null || value === undefined || !Number.isFinite(value)) return '—'
  return value.toFixed(digits)
}

function fmtVec(value: Vec3 | null | undefined, digits = 4): string {
  if (!value) return '—'
  return value.map((item) => item.toFixed(digits)).join(', ')
}

function fmtQuat(value: Quat | null | undefined, digits = 6): string {
  if (!value) return '—'
  return value.map((item) => item.toFixed(digits)).join(', ')
}

function strategyLabel(strategy: string | null | undefined): string {
  if (!strategy) return t('grasp.auto.strategy.none')
  return t(`grasp.auto.strategy.${strategy}` as MessageKey) || strategy
}

function postureLabel(posture: string | undefined): string {
  return t(`grasp.posture.${posture ?? 'unknown'}` as MessageKey) || t('grasp.posture.unknown')
}

function supportLabel(workpiece: ManualGraspWorkpieceView | null): string {
  if (!workpiece || !workpiece.supportKind) return t('grasp.support.none')
  const parts = [t(`grasp.support.${workpiece.supportKind}` as MessageKey) || workpiece.supportKind]
  if (workpiece.supportObjectId) parts.push(workpiece.supportObjectId)
  if (workpiece.supportFace) parts.push(workpiece.supportFace)
  return parts.join(' · ')
}

function placeOriginLabel(action: ManualGraspActionRecord): string {
  return t(`grasp.saved.placeOrigin.${action.placeOrigin}` as MessageKey)
}

function outcomeText(action: ManualGraspActionRecord): string {
  if (!action.lastOutcome) return t('grasp.saved.outcome.none')
  if (action.lastOutcome.state === 'passed') {
    return `${t('grasp.saved.outcome.passed')}${action.planId ? ` · ${action.planId}` : ''}`
  }
  return `${t('grasp.saved.outcome.failed')}${action.lastOutcome.code ? ` · ${action.lastOutcome.code}` : ''}`
}

function actionParamsJson(action: ManualGraspActionRecord): string {
  return JSON.stringify(action.teaching, null, 2)
}

function resultStateLabel(state: ManualGraspResultView['state']): string {
  return t(`grasp.result.state.${state}` as MessageKey)
}
</script>

<template>
  <section
    class="mg-panel data-panel"
    data-testid="manual-grasp-panel"
    aria-labelledby="manual-grasp-heading"
  >
    <header class="mg-heading">
      <div>
        <span class="eyebrow">V2.0-4 · MANUAL GRASP TEACHING · G04</span>
        <h2 id="manual-grasp-heading">{{ t('grasp.heading') }}</h2>
      </div>
      <span class="mg-robot" data-testid="manual-grasp-robot">{{ robotName }} · {{ robotId }}</span>
    </header>
    <p class="mg-note">{{ t('grasp.note') }}</p>
    <p class="mg-warning" data-testid="manual-grasp-disclaimer">{{ t('grasp.disclaimer') }}</p>

    <div
      class="mg-block"
      data-testid="manual-grasp-workpiece"
      :data-workpiece-id="workpiece?.id ?? ''"
      :data-posture="workpiece?.posture ?? ''"
      :data-position="workpiece ? JSON.stringify(workpiece.position) : ''"
      :data-quaternion="workpiece ? JSON.stringify(workpiece.quaternion) : ''"
      :data-support="workpiece?.supportKind ?? ''"
      :data-motion="workpiece?.motion ?? ''"
    >
      <h3>{{ t('grasp.workpiece.heading') }}</h3>
      <template v-if="workpiece">
        <p class="mg-line">
          <strong>{{ workpiece.code }}</strong> · {{ workpiece.id }} · {{ workpiece.name }} ·
          {{ workpiece.kind }}
        </p>
        <p class="mg-mono" data-testid="manual-grasp-workpiece-pose">
          pos [{{ fmtVec(workpiece.position) }}] · q [{{ fmtQuat(workpiece.quaternion) }}]
        </p>
        <p class="mg-line">
          {{ t('grasp.workpiece.posture') }}:
          <span data-testid="manual-grasp-workpiece-posture" :data-value="workpiece.posture">{{
            postureLabel(workpiece.posture)
          }}</span>
          · {{ t('grasp.workpiece.support') }}:
          <span data-testid="manual-grasp-workpiece-support">{{ supportLabel(workpiece) }}</span>
          · {{ t('grasp.workpiece.motion') }}:
          <span data-testid="manual-grasp-workpiece-motion">{{ workpiece.motion ?? '—' }}</span>
        </p>
      </template>
      <p v-else class="mg-note" data-testid="manual-grasp-workpiece-none">
        {{ t('grasp.workpiece.none') }}
      </p>
    </div>

    <details
      class="mg-block"
      data-testid="manual-grasp-auto"
      :data-strategy="autoSearch?.strategy ?? 'none'"
      :data-candidate-count="autoCandidates.length"
      :data-rejection-count="autoRejections.length"
    >
      <summary>{{ t('grasp.auto.heading') }}</summary>
      <p class="mg-line">
        {{ t('grasp.auto.strategyLabel') }}:
        <span data-testid="manual-grasp-auto-strategy" :data-value="autoSearch?.strategy ?? 'none'">{{
          strategyLabel(autoSearch?.strategy)
        }}</span>
        · {{ t('grasp.auto.candidatesLabel') }}:
        <span data-testid="manual-grasp-auto-count">{{ autoCandidates.length }}</span>
        · {{ t('grasp.auto.rejectionsLabel') }}:
        <span data-testid="manual-grasp-auto-rejections-count">{{ autoRejections.length }}</span>
      </p>
      <p class="mg-note">{{ t('grasp.auto.hypothesisNote') }}</p>

      <div
        v-if="autoFailure"
        class="mg-failure"
        data-testid="manual-grasp-auto-failure"
        :data-code="autoFailure.code"
        :data-category="autoFailure.category"
        :data-phase="autoFailure.phase"
        :data-stage="autoFailure.stage"
      >
        <p class="mg-line">
          <strong class="mg-mono">{{ autoFailure.code }}</strong> · {{ autoFailure.category }} ·
          {{ autoFailure.stage }}
        </p>
        <p class="mg-line">{{ autoFailure.wording }}</p>
        <ul v-if="autoFailure.notes.length" class="mg-list" data-testid="manual-grasp-auto-failure-notes">
          <li v-for="(note, index) in autoFailure.notes" :key="index">{{ note }}</li>
        </ul>
      </div>
      <p v-else class="mg-note" data-testid="manual-grasp-auto-failure-none">
        {{ t('grasp.auto.failureNone') }}
      </p>

      <ul v-if="autoNotes.length" class="mg-list" data-testid="manual-grasp-auto-notes">
        <li v-for="(note, index) in autoNotes" :key="index">{{ note }}</li>
      </ul>
      <ul v-if="autoRejections.length" class="mg-list" data-testid="manual-grasp-auto-rejections">
        <li
          v-for="(rejection, index) in autoRejections"
          :key="index"
          :data-reason="rejection.reason"
        >
          {{ rejection.reason }}
        </li>
      </ul>
      <p v-else class="mg-note" data-testid="manual-grasp-auto-rejections-empty">
        {{ t('grasp.auto.rejectionsEmpty') }}
      </p>

      <ol v-if="autoCandidates.length" class="mg-candidates" data-testid="manual-grasp-auto-candidates">
        <li
          v-for="candidate in autoCandidates"
          :key="candidate.id"
          :data-testid="`manual-grasp-candidate-${candidate.id}`"
          :data-candidate-id="candidate.id"
          :data-strategy="candidate.strategy"
        >
          <span class="mg-mono">{{ candidate.id }}</span>
          <span>{{ strategyLabel(candidate.strategy) }}</span>
          <span class="mg-mono">w {{ candidate.width.toFixed(3) }} m · a {{ candidate.aperture.toFixed(3) }}</span>
          <button
            type="button"
            class="mg-mini"
            :data-testid="`manual-grasp-use-candidate-${candidate.id}`"
            :disabled="disabled"
            @click="emit('seed-candidate', candidate.id)"
          >
            {{ t('grasp.auto.useCandidate') }}
          </button>
        </li>
      </ol>
      <button
        type="button"
        class="mg-btn"
        data-testid="manual-grasp-use-first-candidate"
        :disabled="disabled || autoCandidates.length === 0"
        @click="emit('seed-candidate', undefined)"
      >
        {{ t('grasp.auto.useFirst') }}
      </button>
      <p class="mg-note">{{ t('grasp.auto.manualHint') }}</p>
    </details>

    <div class="mg-block" data-testid="manual-grasp-form">
      <h3>{{ t('grasp.form.heading') }}</h3>
      <div class="mg-grid">
        <label class="mg-field">
          <span>{{ t('grasp.field.label') }}</span>
          <input
            type="text"
            :value="draft.label"
            data-testid="manual-grasp-label"
            @input="onInput('label', $event)"
          />
        </label>
        <label class="mg-field">
          <span>{{ t('grasp.field.width') }}</span>
          <input
            type="text"
            inputmode="decimal"
            :value="draft.width"
            data-testid="manual-grasp-width"
            @input="onInput('width', $event)"
          />
        </label>
        <label class="mg-field">
          <span>{{ t('grasp.field.aperture') }}</span>
          <input
            type="text"
            inputmode="decimal"
            :value="draft.aperture"
            data-testid="manual-grasp-aperture"
            @input="onInput('aperture', $event)"
          />
        </label>
        <label class="mg-field">
          <span>{{ t('grasp.field.clearance') }}</span>
          <input
            type="text"
            inputmode="decimal"
            :value="draft.clearance"
            data-testid="manual-grasp-clearance"
            @input="onInput('clearance', $event)"
          />
        </label>
      </div>
      <p class="mg-hint">
        {{ t('grasp.field.expectedAperture') }}:
        <span data-testid="manual-grasp-expected-aperture" :data-value="expectedAperture ?? ''">{{
          expectedAperture === null ? '—' : expectedAperture.toFixed(4)
        }}</span>
      </p>

      <div class="mg-vector" data-testid="manual-grasp-tool-quaternion">
        <span class="mg-vector-label">{{ t('grasp.field.toolQuaternion') }}</span>
        <label v-for="(axis, index) in AXES4" :key="`tool-${axis}`" class="mg-axis">
          <span>{{ axis }}</span>
          <input
            type="text"
            inputmode="decimal"
            :value="draft.toolQuaternion[index]"
            :data-testid="`manual-grasp-tool-${axis}`"
            @input="onInput(`toolQuaternion.${index}`, $event)"
          />
        </label>
      </div>

      <div class="mg-vector" data-testid="manual-grasp-grasp-position">
        <span class="mg-vector-label">{{ t('grasp.field.graspPosition') }}</span>
        <label v-for="(axis, index) in AXES3" :key="`pos-${axis}`" class="mg-axis">
          <span>{{ axis }}</span>
          <input
            type="text"
            inputmode="decimal"
            :value="draft.graspPosition[index]"
            :data-testid="`manual-grasp-pos-${axis}`"
            @input="onInput(`graspPosition.${index}`, $event)"
          />
        </label>
      </div>

      <div class="mg-vector" data-testid="manual-grasp-approach-dir">
        <span class="mg-vector-label">{{ t('grasp.field.approachDir') }}</span>
        <label v-for="(axis, index) in AXES3" :key="`approach-${axis}`" class="mg-axis">
          <span>{{ axis }}</span>
          <input
            type="text"
            inputmode="decimal"
            :value="draft.approachDir[index]"
            :data-testid="`manual-grasp-approach-${axis}`"
            @input="onInput(`approachDir.${index}`, $event)"
          />
        </label>
      </div>

      <div class="mg-vector" data-testid="manual-grasp-place-quaternion">
        <span class="mg-vector-label">{{ t('grasp.field.placeToolQuaternion') }}</span>
        <label v-for="(axis, index) in AXES4" :key="`place-${axis}`" class="mg-axis">
          <span>{{ axis }}</span>
          <input
            type="text"
            inputmode="decimal"
            :value="draft.placeToolQuaternion[index]"
            :data-testid="`manual-grasp-place-${axis}`"
            @input="onInput(`placeToolQuaternion.${index}`, $event)"
          />
        </label>
      </div>

      <div class="mg-helper" data-testid="manual-grasp-place-helper">
        <p
          class="mg-mono"
          data-testid="manual-grasp-standard-place"
          :data-quaternion="JSON.stringify(standardPlace.quaternion)"
          :data-yaw="standardPlace.targetYawDeg"
        >
          {{ t('grasp.helper.standardPlaceHint', { yaw: standardPlace.targetYawDeg.toFixed(1) }) }}:
          [{{ fmtQuat(standardPlace.quaternion) }}]
        </p>
        <p
          class="mg-mono"
          data-testid="manual-grasp-derived-place"
          :data-quaternion="derivedPlace ? JSON.stringify(derivedPlace) : ''"
        >
          {{ t('grasp.helper.derivedValue') }}: [{{ fmtQuat(derivedPlace) }}]
        </p>
        <div class="mg-actions">
          <button
            type="button"
            class="mg-btn"
            data-testid="manual-grasp-use-standard-place"
            :disabled="disabled"
            @click="emit('apply-standard-place')"
          >
            {{ t('grasp.helper.standardPlace') }}
          </button>
          <button
            type="button"
            class="mg-btn"
            data-testid="manual-grasp-clear-place"
            :disabled="disabled"
            @click="emit('clear-place')"
          >
            {{ t('grasp.helper.clearPlace') }}
          </button>
        </div>
        <p class="mg-note">{{ t('grasp.helper.note') }}</p>
      </div>
    </div>

    <details class="mg-block" data-testid="manual-grasp-origin">
      <summary>{{ t('grasp.origin.heading') }}</summary>
      <template v-if="seed">
        <p
          class="mg-line"
          data-testid="manual-grasp-seed"
          :data-candidate-id="seed.candidateId"
          :data-original="JSON.stringify(seed.original)"
        >
          {{ t('grasp.origin.seedLine', { id: seed.candidateId, strategy: strategyLabel(seed.strategy) }) }}
        </p>
        <p class="mg-mono" data-testid="manual-grasp-seed-values">
          {{ t('grasp.origin.originalValues') }}: width {{ fmtNumber(seed.original.width) }} m ·
          aperture {{ fmtNumber(seed.original.aperture) }} · q_tool [{{ fmtQuat(seed.original.toolQuaternion) }}]
          · graspPosition [{{ fmtVec(seed.original.graspPosition) }}] · approachDir
          [{{ fmtVec(seed.original.approachDir) }}]
        </p>
      </template>
      <p v-else class="mg-note" data-testid="manual-grasp-seed-none">{{ t('grasp.origin.none') }}</p>
      <p
        class="mg-mono"
        data-testid="manual-grasp-place-diff"
        :data-original="placeHelper?.previous ? JSON.stringify(placeHelper.previous) : ''"
        :data-applied="placeHelper ? JSON.stringify(placeHelper.applied) : ''"
      >
        <template v-if="placeHelper">
          {{ t('grasp.helper.originalNew') }}:
          {{ placeHelper.previous ? '[' + fmtQuat(placeHelper.previous) + ']' : t('grasp.helper.originalUnset') }}
          → [{{ fmtQuat(placeHelper.applied) }}]
        </template>
        <template v-else>{{ t('grasp.helper.noneYet') }}</template>
      </p>
      <p class="mg-note">{{ t('grasp.origin.placeOriginNote') }}</p>
    </details>

    <details
      class="mg-block"
      data-testid="manual-grasp-binding"
      :data-relative-quaternion="binding?.relativeQuaternion ? JSON.stringify(binding.relativeQuaternion) : ''"
      :data-relative-to-tool="binding?.relativeQuaternion ? JSON.stringify(binding.relativeQuaternion) : ''"
      :data-object-quaternion="binding ? JSON.stringify(binding.objectQuaternion) : ''"
      :data-tool-quaternion="binding?.toolQuaternion ? JSON.stringify(binding.toolQuaternion) : ''"
      :data-width="binding?.width ?? ''"
      :data-aperture="binding?.aperture ?? ''"
    >
      <summary>{{ t('grasp.binding.heading') }}</summary>
      <template v-if="binding">
        <p class="mg-line" data-testid="manual-grasp-binding-source">
          {{ t('grasp.binding.workpieceLabel') }}: {{ binding.workpieceId }} ·
          {{ binding.source === 'saved' ? t('grasp.binding.source.saved') : t('grasp.binding.source.draft') }}
        </p>
        <p class="mg-mono" data-testid="manual-grasp-binding-relative">
          {{ t('grasp.binding.relative') }} = [{{ fmtQuat(binding.relativeQuaternion) }}]
        </p>
        <p class="mg-mono">
          q_object [{{ fmtQuat(binding.objectQuaternion) }}] · q_tool [{{ fmtQuat(binding.toolQuaternion) }}]
        </p>
        <p class="mg-line">
          {{ t('grasp.binding.widthAperture', {
            width: fmtNumber(binding.width),
            aperture: fmtNumber(binding.aperture),
            expected: fmtNumber(binding.expectedAperture),
          }) }}
        </p>
        <p v-if="!binding.toolQuaternion" class="mg-note" data-testid="manual-grasp-binding-missing">
          {{ t('grasp.binding.missingTool') }}
        </p>
      </template>
      <p v-else class="mg-note">{{ t('grasp.binding.noWorkpiece') }}</p>
      <p class="mg-note" data-testid="manual-grasp-binding-note">{{ t('grasp.binding.note') }}</p>
    </details>

    <div class="mg-actions" data-testid="manual-grasp-actions">
      <button
        type="button"
        class="mg-btn"
        data-testid="manual-grasp-validate"
        :disabled="disabled"
        @click="emit('validate')"
      >
        {{ t('grasp.actions.validate') }}
      </button>
      <button
        type="button"
        class="mg-btn mg-btn--primary"
        data-testid="manual-grasp-verify"
        :disabled="disabled"
        @click="emit('verify')"
      >
        {{ solving ? t('grasp.actions.solving') : t('grasp.actions.verify') }}
      </button>
      <button
        type="button"
        class="mg-btn mg-btn--primary"
        data-testid="manual-grasp-save"
        :disabled="disabled"
        @click="emit('save')"
      >
        {{ t('grasp.actions.save') }}
      </button>
      <button
        type="button"
        class="mg-btn"
        data-testid="manual-grasp-deactivate"
        :disabled="disabled || !activeActionId"
        @click="emit('deactivate')"
      >
        {{ t('grasp.actions.deactivate') }}
      </button>
    </div>

    <div
      class="mg-block"
      data-testid="manual-grasp-validation"
      :data-ok="validation ? String(validation.ok) : ''"
      :data-rule-version="validation?.ruleVersion ?? ''"
    >
      <h3>{{ t('grasp.validation.heading') }}</h3>
      <p v-if="!validation" class="mg-note" data-testid="manual-grasp-validation-notrun">
        {{ t('grasp.validation.notRun') }}
      </p>
      <template v-else>
        <p
          class="mg-line"
          :class="validation.ok ? 'mg-ok' : 'mg-bad'"
          data-testid="manual-grasp-validation-status"
          :data-ok="String(validation.ok)"
        >
          {{
            validation.ok
              ? t('grasp.validation.ok')
              : t('grasp.validation.failed', { count: validation.issues.length })
          }}
        </p>
        <ul v-if="validation.issues.length" class="mg-list mg-issues" data-testid="manual-grasp-issues">
          <li
            v-for="issue in validation.issues"
            :key="issue.code"
            :data-testid="`manual-grasp-issue-${issue.code}`"
            :data-field="issue.field"
            :data-code="issue.code"
          >
            <code>{{ issue.field }}</code> · <code>{{ issue.code }}</code> · {{ issue.message }}
          </li>
        </ul>
        <p class="mg-hint">
          {{ t('grasp.validation.expectedAperture') }}:
          {{ validation.expectedAperture === null ? '—' : validation.expectedAperture.toFixed(4) }}
          · {{ t('grasp.validation.ruleVersion') }}: {{ validation.ruleVersion }}
        </p>
      </template>
    </div>

    <div
      class="mg-block"
      data-testid="manual-grasp-result"
      :data-state="result?.state ?? 'none'"
      :data-phase="result?.phase ?? ''"
      :data-generation="result?.generation ?? ''"
      :data-validation="result?.validation ?? ''"
      :data-permit="result ? String(result.permit) : 'false'"
      :data-code="result?.code ?? ''"
      :data-action-id="result?.actionId ?? ''"
      :data-plan-id="result?.planId ?? ''"
      :data-review-id="result?.reviewRecordId ?? ''"
    >
      <h3>{{ t('grasp.result.heading') }}</h3>
      <p v-if="!result" class="mg-note" data-testid="manual-grasp-result-none">
        {{ t('grasp.result.none') }}
      </p>
      <template v-else>
        <p
          class="mg-line"
          :class="result.permit ? 'mg-ok' : 'mg-bad'"
          data-testid="manual-grasp-result-state"
        >
          {{ resultStateLabel(result.state) }} ·
          {{ result.phase === 'solve' ? t('grasp.result.phaseSolve') : t('grasp.result.phaseStatic') }}
          <span v-if="result.actionId"> · {{ result.actionId }}</span>
        </p>
        <p class="mg-mono" data-testid="manual-grasp-result-grid">
          generation {{ result.generation }} · validation {{ result.validation }} · permit
          {{ result.permit ? 'true' : 'false' }}
        </p>
        <p v-if="result.code" class="mg-line mg-bad" data-testid="manual-grasp-result-code">
          {{ t('grasp.result.code') }}: <code>{{ result.code }}</code>
        </p>
        <p class="mg-line" data-testid="manual-grasp-result-detail">{{ result.detail }}</p>
        <template v-if="result.phase === 'solve'">
          <p class="mg-mono" data-testid="manual-grasp-result-commands">
            {{ t('grasp.result.commands') }}: {{ result.commandIds.join(', ') || '—' }}
          </p>
          <p class="mg-mono" data-testid="manual-grasp-result-ids">
            {{ t('grasp.result.planId') }}: {{ result.planId ?? '—' }} · {{ t('grasp.result.reviewRecord') }}:
            {{ result.reviewRecordId ?? '—' }}
          </p>
          <p class="mg-line">
            {{ t('grasp.result.violations', { violations: result.violations, contacts: result.acceptedContacts }) }}
          </p>
        </template>
        <p class="mg-note">{{ t('grasp.result.noPermitNote') }}</p>
      </template>
    </div>

    <details class="mg-block" data-testid="manual-grasp-saved">
      <summary>{{ t('grasp.saved.heading') }}</summary>
      <p
        class="mg-line"
        data-testid="manual-grasp-effective"
        :data-effective="String(activeEffective)"
        :data-action-id="activeActionId ?? ''"
      >
        <template v-if="activeEffective">
          {{ t('grasp.saved.activeEffective', { id: activeActionId ?? '' }) }}
        </template>
        <template v-else-if="activeActionId && activeTargetMatches">
          {{ t('grasp.saved.activeDirty', { id: activeActionId }) }}
        </template>
        <template v-else-if="activeActionId">
          {{ t('grasp.saved.activeTargetMismatch', { id: activeActionId }) }}
        </template>
        <template v-else>{{ t('grasp.saved.activeNone') }}</template>
      </p>
      <p class="mg-note">{{ t('grasp.saved.note') }}</p>
      <p v-if="actions.length === 0" class="mg-note" data-testid="manual-grasp-actions-empty">
        {{ t('grasp.saved.empty') }}
      </p>
      <ol v-if="actions.length" class="mg-action-list" data-testid="manual-grasp-actions">
        <li
          v-for="action in actions"
          :key="action.id"
          :data-testid="`manual-grasp-action-${action.id}`"
          :data-action-id="action.id"
          :data-permit="'false'"
          :data-active="String(action.id === activeActionId)"
          :data-outcome="action.lastOutcome?.state ?? 'none'"
          :data-outcome-code="action.lastOutcome?.code ?? ''"
        >
          <p class="mg-line">
            <strong class="mg-mono">{{ action.id }}</strong> · {{ action.label }} · {{ action.robotId }} /
            {{ action.workpieceId }}
          </p>
          <p class="mg-mono">
            {{ t('grasp.saved.savedSeq', { seq: action.savedSeq }) }} · {{ placeOriginLabel(action) }} ·
            {{ t('grasp.saved.permitOnSave') }}
          </p>
          <p class="mg-mono" :data-testid="`manual-grasp-action-outcome-${action.id}`">
            {{ t('grasp.saved.outcome') }}: {{ outcomeText(action) }}
          </p>
          <p class="mg-mono" :data-testid="`manual-grasp-action-commands-${action.id}`">
            {{ t('grasp.saved.commands') }}: {{ action.commandIds.join(', ') || t('grasp.saved.noCommands') }}
          </p>
          <p
            v-if="action.seed"
            class="mg-mono"
            :data-testid="`manual-grasp-action-seed-${action.id}`"
            :data-candidate-id="action.seed.candidateId"
            :data-original="JSON.stringify(action.seed.original)"
          >
            {{ t('grasp.saved.seed') }}: {{ action.seed.candidateId }}
          </p>
          <p
            v-if="action.placeHelper"
            class="mg-mono"
            :data-testid="`manual-grasp-action-place-trace-${action.id}`"
            :data-original="action.placeHelper.previous ? JSON.stringify(action.placeHelper.previous) : ''"
            :data-applied="JSON.stringify(action.placeHelper.applied)"
          >
            {{ t('grasp.helper.originalNew') }}: [{{ fmtQuat(action.placeHelper.previous) }}] → [{{
              fmtQuat(action.placeHelper.applied)
            }}]
          </p>
          <details class="mg-raw">
            <summary>{{ t('grasp.saved.rawParams') }}</summary>
            <pre :data-testid="`manual-grasp-action-params-${action.id}`">{{ actionParamsJson(action) }}</pre>
          </details>
          <button
            type="button"
            class="mg-mini"
            :data-testid="`manual-grasp-select-${action.id}`"
            :disabled="disabled"
            @click="emit('select-action', action.id)"
          >
            {{ action.id === activeActionId ? t('grasp.saved.selected') : t('grasp.saved.select') }}
          </button>
        </li>
      </ol>
      <p class="mg-note" data-testid="manual-grasp-saved-disclaimer">{{ t('grasp.saved.historyNote') }}</p>
    </details>
  </section>
</template>

<style scoped>
.mg-panel {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 9px 10px 10px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
}

.mg-heading {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 6px;
}

.mg-heading h2 {
  margin: 3px 0 0;
  font-size: 13px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.mg-robot {
  padding: 1px 5px;
  border: 1px solid var(--color-border-subtle);
  font-family: var(--font-mono);
  font-size: 8px;
  color: var(--color-text-secondary);
  white-space: nowrap;
}

.mg-note,
.mg-hint {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.mg-warning {
  margin: 0;
  padding: 3px 5px;
  border-left: 2px solid var(--color-warning);
  background: var(--color-surface);
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-primary);
  overflow-wrap: anywhere;
}

.mg-block {
  display: flex;
  flex-direction: column;
  gap: 3px;
  padding: 5px 6px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface);
}

.mg-block h3 {
  margin: 0;
  font-size: 9px;
  font-weight: 600;
  letter-spacing: 0.04em;
  color: var(--color-text-primary);
}

.mg-line {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.mg-mono {
  margin: 0;
  font-family: var(--font-mono);
  font-size: 8px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.mg-ok {
  color: var(--color-success);
}

.mg-bad {
  color: var(--color-danger);
}

.mg-failure {
  display: flex;
  flex-direction: column;
  gap: 2px;
  padding: 3px 5px;
  border-left: 2px solid var(--color-danger);
  background: var(--color-surface-sunken);
}

.mg-list {
  margin: 0;
  padding: 0 0 0 14px;
  display: flex;
  flex-direction: column;
  gap: 2px;
  font-size: 8px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.mg-issues {
  color: var(--color-danger);
}

.mg-issues code,
.mg-list code {
  font-family: var(--font-mono);
}

.mg-candidates {
  list-style: none;
  margin: 0;
  padding: 0;
  max-height: 132px;
  overflow: auto;
  display: flex;
  flex-direction: column;
  gap: 2px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
}

.mg-candidates li {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 4px;
  padding: 2px 4px;
  font-size: 8px;
  line-height: 1.4;
  color: var(--color-text-secondary);
  border-bottom: 1px solid var(--color-border-subtle);
}

.mg-candidates li:last-child {
  border-bottom: 0;
}

.mg-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 4px;
}

.mg-field {
  display: flex;
  flex-direction: column;
  gap: 2px;
  min-width: 0;
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.mg-field input {
  width: 100%;
  min-width: 0;
  box-sizing: border-box;
  padding: 2px 4px;
  border: 1px solid var(--color-border-default);
  background: var(--color-surface-sunken);
  color: var(--color-text-primary);
  font-family: var(--font-mono);
  font-size: 9px;
}

.mg-vector {
  display: flex;
  flex-wrap: wrap;
  align-items: flex-end;
  gap: 3px;
}

.mg-vector-label {
  flex: 1 0 100%;
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.mg-axis {
  display: flex;
  flex-direction: column;
  gap: 1px;
  flex: 1 1 54px;
  min-width: 0;
  font-family: var(--font-mono);
  font-size: 7.5px;
  color: var(--color-text-tertiary);
}

.mg-axis input {
  width: 100%;
  min-width: 0;
  box-sizing: border-box;
  padding: 2px 3px;
  border: 1px solid var(--color-border-default);
  background: var(--color-surface-sunken);
  color: var(--color-text-primary);
  font-family: var(--font-mono);
  font-size: 8.5px;
}

.mg-helper {
  display: flex;
  flex-direction: column;
  gap: 3px;
  padding: 4px 5px;
  border-left: 2px solid var(--color-accent);
  background: var(--color-surface-sunken);
}

.mg-actions {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}

.mg-btn,
.mg-mini {
  border: 1px solid var(--color-border-strong);
  background: var(--color-surface);
  color: var(--color-text-primary);
  cursor: pointer;
}

.mg-btn {
  min-height: 24px;
  padding: 3px 8px;
  font-size: 9.5px;
}

.mg-btn--primary {
  border-color: var(--color-accent);
}

.mg-btn:disabled,
.mg-mini:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.mg-mini {
  padding: 1px 5px;
  font-size: 8px;
}

.mg-action-list {
  list-style: none;
  margin: 0;
  padding: 0;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.mg-action-list li {
  display: flex;
  flex-direction: column;
  gap: 2px;
  padding: 4px 5px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
}

.mg-raw summary {
  font-size: 8px;
  color: var(--color-text-secondary);
  cursor: pointer;
}

.mg-raw pre {
  margin: 2px 0 0;
  max-height: 160px;
  overflow: auto;
  padding: 3px 5px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface);
  font-family: var(--font-mono);
  font-size: 7.5px;
  line-height: 1.45;
  color: var(--color-text-secondary);
  white-space: pre-wrap;
  overflow-wrap: anywhere;
}
details.mg-block { display: block; }
.mg-block summary { padding: 4px; cursor: pointer; color: var(--color-accent); }
.mg-block[open] summary { margin-bottom: 6px; border-bottom: 1px solid var(--color-border-subtle); }
.mg-candidates li { padding: 6px; }
.mg-candidates li:hover, .mg-candidates li:focus-within { background: var(--color-accent-subtle); }
.mg-candidates .mg-mini { margin-left: auto; color: var(--color-accent); border-color: var(--color-accent-border); }
</style>
