<script setup lang="ts">
import { computed, ref } from 'vue'
import type { TeachPoint } from '../domain/motionPlan'
import type { LocalReplacementMode, LocalReplacementPreview, LocalReplacementRequest } from '../domain/localReplacement'
import { useI18n } from '../i18n/messages'

const props = defineProps<{
  editorActive: boolean
  preview: LocalReplacementPreview | null
  error: string | null
  teachPoints: TeachPoint[]
  commandIds: string[]
}>()

const emit = defineEmits<{
  (event: 'preview', request: LocalReplacementRequest): void
  (event: 'confirm'): void
  (event: 'abandon'): void
}>()

const { t } = useI18n()
const commandsText = ref('')
const mode = ref<LocalReplacementMode>('direct')
const durationText = ref('')
const selectedTeachPointIds = ref<string[]>([])
const viaText = ref('')
const localError = ref<string | null>(null)

const jointTeachPoints = computed(() => props.teachPoints.filter((point) => point.joints))
const shownError = computed(() => localError.value ?? props.error)
const modes: LocalReplacementMode[] = ['direct', 'via-teach-points', 'replan-only']

function onPreview(): void {
  localError.value = null
  const commandIds = commandsText.value
    .split(/[\s,，;；]+/)
    .map((value) => value.trim())
    .filter(Boolean)
  if (commandIds.length === 0) {
    localError.value = t('local.invalidCommands')
    return
  }
  let duration: number | undefined
  const rawDuration = durationText.value === null || durationText.value === undefined ? '' : String(durationText.value).trim()
  if (rawDuration !== '') {
    const parsed = Number(rawDuration)
    if (!Number.isFinite(parsed) || parsed <= 0) {
      localError.value = t('local.invalidDuration')
      return
    }
    duration = parsed
  }
  let viaJoints: number[][] | undefined
  if (mode.value === 'replan-only') {
    try {
      const parsed = JSON.parse(viaText.value || '[]') as unknown
      if (!Array.isArray(parsed) || !parsed.every((row) => Array.isArray(row) && row.every((value) => typeof value === 'number' && Number.isFinite(value)))) {
        throw new Error('shape')
      }
      viaJoints = parsed as number[][]
    } catch {
      localError.value = t('local.invalidVia')
      return
    }
  }
  const request: LocalReplacementRequest = {
    commandIds,
    mode: mode.value,
    ...(mode.value === 'via-teach-points' ? { teachPointIds: [...selectedTeachPointIds.value] } : {}),
    ...(viaJoints !== undefined ? { viaJoints } : {}),
    ...(duration !== undefined ? { duration } : {}),
  }
  emit('preview', request)
}
</script>

<template>
  <section class="lr-panel data-panel" data-testid="local-replace-panel" aria-labelledby="local-replace-heading">
    <header class="lr-heading">
      <div>
        <span class="eyebrow">V2.0-5 · LOCAL REPLACEMENT</span>
        <h2 id="local-replace-heading">{{ t('local.heading') }}</h2>
      </div>
    </header>
    <p class="lr-note">{{ t('local.note') }}</p>
    <p v-if="commandIds.length" class="lr-hint" data-testid="local-replace-command-hint">
      {{ t('local.availableCommands') }}: {{ commandIds.join(' · ') }}
    </p>

    <div class="lr-grid">
      <label class="lr-field">
        <span>{{ t('local.commands') }}</span>
        <input
          v-model="commandsText"
          type="text"
          data-testid="local-replace-commands"
          :placeholder="commandIds.slice(0, 3).join(',')"
        />
      </label>
      <label class="lr-field">
        <span>{{ t('local.mode') }}</span>
        <select v-model="mode" data-testid="local-replace-mode">
          <option v-for="option in modes" :key="option" :value="option">{{ t(`local.mode.${option}`) }}</option>
        </select>
      </label>
      <label class="lr-field">
        <span>{{ t('local.duration') }}</span>
        <input v-model="durationText" type="number" step="0.1" data-testid="local-replace-duration" />
      </label>
    </div>

    <div v-if="mode === 'via-teach-points'" class="lr-teach" data-testid="local-replace-teach-list">
      <span class="lr-label">{{ t('local.teachPoints') }}</span>
      <label v-for="point in jointTeachPoints" :key="point.id" class="lr-check">
        <input
          v-model="selectedTeachPointIds"
          type="checkbox"
          :value="point.id"
          :data-testid="`local-replace-teach-${point.id}`"
        />
        <span>{{ point.id }} · {{ point.name }}</span>
      </label>
      <p v-if="jointTeachPoints.length === 0" class="lr-hint">{{ t('local.noJointPoints') }}</p>
    </div>

    <label v-if="mode === 'replan-only'" class="lr-field">
      <span>{{ t('local.viaJoints') }}</span>
      <textarea v-model="viaText" rows="2" data-testid="local-replace-via" />
    </label>

    <div class="lr-actions">
      <button type="button" class="lr-btn" data-testid="local-replace-preview" :disabled="!editorActive" @click="onPreview">
        {{ t('local.preview') }}
      </button>
      <button type="button" class="lr-btn lr-btn--primary" data-testid="local-replace-confirm" :disabled="!preview" @click="emit('confirm')">
        {{ t('local.confirm') }}
      </button>
      <button type="button" class="lr-btn" data-testid="local-replace-abandon" :disabled="!preview" @click="emit('abandon')">
        {{ t('local.abandon') }}
      </button>
    </div>
    <p v-if="shownError" class="lr-error" data-testid="local-replace-error">{{ shownError }}</p>

    <div v-if="preview" class="lr-preview" data-testid="local-replace-preview-block" :data-new-command-id="preview.newCommandId">
      <p class="lr-preview-title">{{ t('local.previewTitle') }}</p>
      <p class="lr-preview-line">{{ t('local.replaced') }}: {{ preview.replacedCommandIds.join(', ') }} → {{ preview.newCommandId }}（{{ t(`local.mode.${preview.mode}`) }}）</p>
      <p class="lr-preview-line">{{ t('local.boundary') }}: [{{ preview.boundaryStartJoints.map((v) => v.toFixed(3)).join(', ') }}] → [{{ preview.boundaryEndJoints.map((v) => v.toFixed(3)).join(', ') }}]</p>
      <p class="lr-preview-line">
        {{ t('local.timeShift') }}: {{ preview.durationBefore.toFixed(2) }} s → {{ preview.durationAfter.toFixed(2) }} s（Δ {{ preview.timeShiftSeconds.toFixed(2) }} s）
      </p>
      <p class="lr-preview-line">{{ t('local.later') }}: {{ preview.laterCommandIds.join(', ') || '—' }} · {{ t('local.waypoints') }} {{ preview.waypointCount }} · {{ t('local.addedPoints') }} {{ preview.addedTeachPointIds.join(', ') || '—' }}</p>
      <p class="lr-hint">{{ t('local.confirmNote') }}</p>
    </div>
  </section>
</template>

<style scoped>
.lr-panel {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 9px 10px 10px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
}

.lr-heading h2 {
  margin: 3px 0 0;
  font-size: 13px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.lr-note,
.lr-hint {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.lr-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 4px;
}

.lr-field {
  display: flex;
  flex-direction: column;
  gap: 2px;
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.lr-field input,
.lr-field select,
.lr-field textarea {
  width: 100%;
  min-width: 0;
  box-sizing: border-box;
  padding: 2px 4px;
  border: 1px solid var(--color-border-default);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-size: 9px;
  font-family: var(--font-mono);
}

.lr-teach {
  display: flex;
  flex-wrap: wrap;
  gap: 4px 8px;
  align-items: center;
  font-size: 8.5px;
  color: var(--color-text-secondary);
}

.lr-check {
  display: inline-flex;
  align-items: center;
  gap: 2px;
}

.lr-label {
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.lr-actions {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}

.lr-btn {
  min-height: 24px;
  padding: 3px 8px;
  border: 1px solid var(--color-border-strong);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-size: 9.5px;
  cursor: pointer;
}

.lr-btn:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.lr-btn--primary {
  border-color: var(--color-accent);
}

.lr-error {
  margin: 0;
  font-size: 8.5px;
  color: var(--color-danger);
}

.lr-preview {
  padding: 4px 5px;
  border-left: 2px solid var(--color-accent);
  background: var(--color-surface);
}

.lr-preview-title {
  margin: 0 0 2px;
  font-size: 9px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.lr-preview-line {
  margin: 1px 0 0;
  font-size: 8px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}
</style>
