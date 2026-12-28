<script setup lang="ts">
import { computed } from 'vue'
import type { ContinuationAnchor, ContinuationAvailability } from '../domain/continuation'
import { useI18n } from '../i18n/messages'

const props = defineProps<{
  analysis: ContinuationAvailability
}>()

const emit = defineEmits<{
  (event: 'start'): void
}>()

const { t } = useI18n()

function anchorText(anchor: ContinuationAnchor): string {
  const where = anchor.commandId ?? (anchor.commandIndex === null ? '—' : `#${anchor.commandIndex}`)
  return `${anchor.kind === 'boundary' ? t('continuation.anchor.boundary') : t('continuation.anchor.sample')} · ${where} · #${anchor.sampleIndex ?? '—'} · ${anchor.workpiece} / ${anchor.phase}`
}

const preferredText = computed(() => (props.analysis.preferred ? anchorText(props.analysis.preferred) : null))
</script>

<template>
  <section class="cont-panel data-panel" data-testid="continuation-panel" aria-labelledby="continuation-heading">
    <header class="cont-heading">
      <div>
        <span class="eyebrow">V2.0-5 A · CONTINUATION</span>
        <h2 id="continuation-heading">{{ t('continuation.heading') }}</h2>
      </div>
    </header>
    <p class="cont-note">{{ t('continuation.note') }}</p>
    <p
      class="cont-status"
      data-testid="continuation-status"
      :data-available="analysis.available ? 'true' : 'false'"
    >
      {{ analysis.available ? t('continuation.available') : t('continuation.unavailable') }}
      <template v-if="preferredText"> · {{ t('continuation.preferred') }}: {{ preferredText }}</template>
    </p>
    <ul v-if="analysis.reasons.length" class="cont-list" data-testid="continuation-reasons">
      <li v-for="reason in analysis.reasons" :key="reason">{{ reason }}</li>
    </ul>
    <div v-if="analysis.missingState.length" class="cont-warn" data-testid="continuation-missing">
      <span>{{ t('continuation.missing') }}: </span>
      <span>{{ analysis.missingState.join('；') }}</span>
    </div>
    <ul v-if="analysis.anchors.length" class="cont-list" data-testid="continuation-anchors">
      <li
        v-for="anchor in analysis.anchors"
        :key="`${anchor.kind}-${anchor.sampleIndex}`"
        :data-kind="anchor.kind"
        :data-command-id="anchor.commandId ?? ''"
      >
        {{ anchorText(anchor) }}
      </li>
    </ul>
    <p v-if="analysis.fallbackReason" class="cont-warn" data-testid="continuation-fallback">{{ analysis.fallbackReason }}</p>
    <button
      type="button"
      class="cont-btn"
      data-testid="start-continuation"
      :disabled="!analysis.available"
      @click="emit('start')"
    >
      {{ t('continuation.start') }}
    </button>
    <p class="cont-note">{{ t('continuation.nextNote') }}</p>
  </section>
</template>

<style scoped>
.cont-panel {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 9px 10px 10px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
}

.cont-heading h2 {
  margin: 3px 0 0;
  font-size: 13px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.cont-note,
.cont-status {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.cont-status {
  color: var(--color-text-primary);
}

.cont-list {
  margin: 0;
  padding: 0 0 0 14px;
  font-size: 8px;
  line-height: 1.55;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.cont-warn {
  padding: 3px 5px;
  border-left: 2px solid var(--color-warning);
  background: var(--color-surface);
  font-size: 8px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.cont-btn {
  align-self: flex-start;
  min-height: 24px;
  padding: 3px 8px;
  border: 1px solid var(--color-accent);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-size: 9.5px;
  cursor: pointer;
}

.cont-btn:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}
</style>
