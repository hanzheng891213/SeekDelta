<script setup lang="ts">
import { computed } from 'vue'
import type { WorkpieceRuntimeState } from '../domain/workpieceRuntime'
import { useI18n, type MessageKey } from '../i18n/messages'

const props = defineProps<{
  runtime: WorkpieceRuntimeState | null
  assetId: string | null
  isSettling: boolean
}>()

const emit = defineEmits<{
  (event: 'reevaluate'): void
}>()

const { t } = useI18n()

const recentHistory = computed(() => (props.runtime?.history ?? []).slice(-4))

const motionLabel = computed(() =>
  props.runtime ? t(`wp.motion.${props.runtime.motion}` as MessageKey) : '',
)
const postureLabel = computed(() =>
  props.runtime ? t(`wp.posture.${props.runtime.posture}` as MessageKey) : '',
)
const supportLabel = computed(() => {
  const support = props.runtime?.support
  if (!support) return ''
  return `${t(`wp.support.${support.kind}` as MessageKey)}${support.objectId ? ` · ${support.objectId}` : ''}`
})
const assessmentLabel = computed(() =>
  props.runtime ? t(`wp.assessment.${props.runtime.assessment.status}` as MessageKey) : '',
)

function eventLabel(kind: string): string {
  return t(`wp.event.${kind}` as MessageKey)
}
</script>

<template>
  <section class="workpiece-state-panel data-panel" data-testid="workpiece-state-panel" aria-labelledby="workpiece-state-heading">
    <header class="wp-heading">
      <div>
        <span class="eyebrow">V2.0 · WORKPIECE</span>
        <h2 id="workpiece-state-heading">{{ t('wp.heading') }}</h2>
      </div>
      <span v-if="runtime" class="wp-id" data-testid="workpiece-runtime-id">{{ assetId ?? '—' }}</span>
    </header>

    <p v-if="!runtime" class="wp-empty" data-testid="workpiece-runtime-empty">{{ t('wp.none') }}</p>

    <template v-else>
      <dl class="wp-grid">
        <div>
          <dt>{{ t('wp.motion') }}</dt>
          <dd data-testid="workpiece-motion" :data-value="runtime.motion">{{ motionLabel }}</dd>
        </div>
        <div>
          <dt>{{ t('wp.support') }}</dt>
          <dd data-testid="workpiece-support" :data-kind="runtime.support.kind">
            {{ supportLabel }}
          </dd>
        </div>
        <div>
          <dt>{{ t('wp.posture') }}</dt>
          <dd data-testid="workpiece-posture" :data-value="runtime.posture">{{ postureLabel }}</dd>
        </div>
        <div>
          <dt>{{ t('wp.assessment') }}</dt>
          <dd
            data-testid="workpiece-assessment"
            :data-status="runtime.assessment.status"
          >
            {{ assessmentLabel }}
          </dd>
        </div>
      </dl>
      <p class="wp-reason" data-testid="workpiece-assessment-reason">{{ runtime.assessment.reason }}</p>
      <p v-if="runtime.support.contactAreaM2 !== null" class="wp-meta" data-testid="workpiece-support-meta">
        {{
          t('wp.supportMeta', {
            face: runtime.support.contactFace ?? '—',
            area: runtime.support.contactAreaM2.toFixed(4),
            top: runtime.support.topY === null ? '—' : runtime.support.topY.toFixed(3),
          })
        }}
      </p>
      <p v-if="runtime.outOfBounds" class="wp-out-of-bounds" data-testid="workpiece-out-of-bounds">
        {{ t('wp.outOfBounds', { reason: runtime.outOfBounds.reason, time: runtime.outOfBounds.time.toFixed(2) }) }}
      </p>
      <p class="wp-meta" data-testid="workpiece-speed">
        {{
          t('wp.speed', {
            linear: runtime.lastLinearSpeed.toFixed(3),
            angular: runtime.lastAngularSpeed.toFixed(3),
            stable: runtime.stableSeconds.toFixed(2),
          })
        }}
      </p>
      <button
        type="button"
        class="wp-action"
        data-testid="reevaluate-workpiece"
        :disabled="isSettling"
        @click="emit('reevaluate')"
      >
        {{ t('wp.reevaluate') }}
      </button>

      <div class="wp-history" data-testid="workpiece-history">
        <h3>{{ t('wp.historyHeading', { count: runtime.history.length }) }}</h3>
        <ol v-if="recentHistory.length" class="wp-history-list" role="list">
          <li
            v-for="event in recentHistory"
            :key="event.id"
            :data-testid="`fall-event-${event.kind}`"
            :data-event-id="event.id"
          >
            <span class="wp-history-kind">{{ eventLabel(event.kind) }}</span>
            <span class="wp-history-meta">{{ event.id }} · t={{ event.time.toFixed(2) }} s</span>
            <span v-if="event.reason" class="wp-history-reason">{{ event.reason }}</span>
          </li>
        </ol>
        <p v-else class="wp-meta" data-testid="workpiece-history-empty">{{ t('wp.historyEmpty') }}</p>
      </div>
    </template>
  </section>
</template>

<style scoped>
.workpiece-state-panel {
  display: flex;
  flex-direction: column;
  gap: 5px;
  padding: 9px 10px 10px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
}

.wp-heading {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 8px;
}

.wp-heading h2 {
  margin: 3px 0 0;
  font-size: 13px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.wp-id {
  padding: 1px 5px;
  border: 1px solid var(--color-border-subtle);
  font-family: var(--font-mono);
  font-size: 9px;
  color: var(--color-text-secondary);
}

.wp-empty,
.wp-reason,
.wp-meta,
.wp-out-of-bounds {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-tertiary);
  overflow-wrap: anywhere;
}

.wp-reason {
  color: var(--color-text-secondary);
}

.wp-out-of-bounds {
  color: var(--color-danger);
}

.wp-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 3px 8px;
  margin: 0;
}

.wp-grid dt {
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.wp-grid dd {
  margin: 0;
  font-size: 9.5px;
  color: var(--color-text-primary);
  overflow-wrap: anywhere;
}

.wp-action {
  align-self: flex-start;
  min-height: 24px;
  padding: 3px 8px;
  border: 1px solid var(--color-border-strong);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-size: 9.5px;
  cursor: pointer;
}

.wp-action:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.wp-history {
  padding-top: 4px;
  border-top: 1px solid var(--color-border-subtle);
}

.wp-history h3 {
  margin: 0 0 3px;
  font-size: 9.5px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.wp-history-list {
  list-style: none;
  margin: 0;
  padding: 0;
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.wp-history-list li {
  display: flex;
  flex-wrap: wrap;
  gap: 2px 6px;
  font-size: 8.5px;
  line-height: 1.45;
  color: var(--color-text-secondary);
}

.wp-history-kind {
  color: var(--color-accent);
}

.wp-history-reason {
  flex-basis: 100%;
  color: var(--color-text-tertiary);
  overflow-wrap: anywhere;
}
</style>
