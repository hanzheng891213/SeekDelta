<script setup lang="ts">
import { computed } from 'vue'
import type { TeachPoint } from '../domain/motionPlan'
import { useI18n, type MessageKey } from '../i18n/messages'

const props = defineProps<{
  points: TeachPoint[]
  selectedId: string | null
  error: string | null
  editorActive: boolean
}>()

const emit = defineEmits<{
  (event: 'add-jog'): void
  (event: 'add-pose'): void
  (event: 'add-pause'): void
  (event: 'duplicate'): void
  (event: 'select', id: string | null): void
  (event: 'move', id: string, direction: 'up' | 'down'): void
  (event: 'remove', id: string): void
  (event: 'toggle-visibility', id: string): void
  (event: 'convert-waypoints'): void
  (event: 'convert-movel'): void
}>()

const { t } = useI18n()
const selected = computed<TeachPoint | null>(() => props.points.find((point) => point.id === props.selectedId) ?? null)

function sourceLabel(source: TeachPoint['source']): string {
  return t(`teach.source.${source}` as MessageKey)
}

function rawInputText(point: TeachPoint): string {
  const entries = Object.entries(point.rawInput)
  return entries.length ? entries.map(([key, value]) => `${key}=${String(value)}`).join(' · ') : '—'
}
</script>

<template>
  <section class="teach-panel data-panel" data-testid="teach-point-panel" aria-labelledby="teach-point-heading">
    <header class="teach-heading">
      <div>
        <span class="eyebrow">V2.0-4 · TEACH POINTS</span>
        <h2 id="teach-point-heading">{{ t('teach.heading') }}</h2>
      </div>
      <span class="teach-count" data-testid="teach-point-count">{{ points.length }}</span>
    </header>
    <p class="teach-note">{{ t('teach.note') }}</p>

    <div class="teach-actions">
      <button type="button" class="teach-btn" data-testid="teach-add-jog" :disabled="!editorActive" @click="emit('add-jog')">
        {{ t('teach.fromJog') }}
      </button>
      <button type="button" class="teach-btn" data-testid="teach-add-pose" :disabled="!editorActive" @click="emit('add-pose')">
        {{ t('teach.fromPose') }}
      </button>
      <button type="button" class="teach-btn" data-testid="teach-add-pause" :disabled="!editorActive" @click="emit('add-pause')">
        {{ t('teach.fromPause') }}
      </button>
      <button type="button" class="teach-btn" data-testid="teach-duplicate" :disabled="!editorActive || points.length === 0" @click="emit('duplicate')">
        {{ t('teach.duplicate') }}
      </button>
    </div>
    <p v-if="!editorActive" class="teach-note" data-testid="teach-needs-editor">{{ t('teach.needsEditor') }}</p>
    <p v-if="error" class="teach-error" data-testid="teach-point-error">{{ error }}</p>

    <ol v-if="points.length" class="teach-list" data-testid="teach-point-list">
      <li
        v-for="(point, index) in points"
        :key="point.id"
        class="teach-point"
        :class="{ 'is-selected': point.id === selectedId, 'is-hidden': !point.visible }"
        :data-testid="`teach-point-${point.id}`"
        :data-source="point.source"
        :data-frame="point.frame"
        :data-visible="point.visible"
      >
        <button type="button" class="teach-point-main" @click="emit('select', point.id)">
          <span class="teach-point-index">{{ String(index + 1).padStart(2, '0') }}</span>
          <span class="teach-point-name">{{ point.name }}</span>
          <span class="teach-point-id">{{ point.id }}</span>
        </button>
        <div class="teach-point-meta">
          <span>{{ sourceLabel(point.source) }}</span>
          <span>{{ point.frame }}</span>
          <span>{{ point.motion }}</span>
          <span>{{ point.phase }}</span>
          <span v-if="point.commandId">→ {{ point.commandId }}</span>
        </div>
        <div class="teach-point-buttons">
          <button type="button" class="teach-mini" :disabled="index === 0" :data-testid="`teach-up-${point.id}`" @click="emit('move', point.id, 'up')">↑</button>
          <button type="button" class="teach-mini" :disabled="index === points.length - 1" :data-testid="`teach-down-${point.id}`" @click="emit('move', point.id, 'down')">↓</button>
          <button type="button" class="teach-mini" :data-testid="`teach-visibility-${point.id}`" @click="emit('toggle-visibility', point.id)">
            {{ point.visible ? t('teach.hide') : t('teach.show') }}
          </button>
          <button type="button" class="teach-mini" :data-testid="`teach-delete-${point.id}`" @click="emit('remove', point.id)">
            {{ t('teach.delete') }}
          </button>
        </div>
      </li>
    </ol>
    <p v-else class="teach-note" data-testid="teach-point-empty">{{ t('teach.empty') }}</p>

    <div v-if="selected" class="teach-detail" data-testid="teach-point-detail">
      <p class="teach-detail-title">{{ selected.name }} · {{ selected.id }}</p>
      <div class="teach-actions teach-convert">
        <button type="button" class="teach-btn" data-testid="teach-convert-waypoints" @click="emit('convert-waypoints')">
          {{ t('teach.convertWaypoints') }}
        </button>
        <button type="button" class="teach-btn" data-testid="teach-convert-movel" @click="emit('convert-movel')">
          {{ t('teach.convertMoveL') }}
        </button>
      </div>
      <p class="teach-detail-line">{{ t('teach.rawInput') }}: {{ rawInputText(selected) }}</p>
      <p v-if="selected.joints" class="teach-detail-line">{{ t('teach.joints') }}: {{ selected.joints.map((v) => v.toFixed(4)).join(', ') }}</p>
      <p v-if="selected.pose" class="teach-detail-line">
        {{ t('teach.pose') }}: [{{ selected.pose.position.map((v) => v.toFixed(4)).join(', ') }}] / q [{{ selected.pose.quaternion.map((v) => v.toFixed(4)).join(', ') }}]
      </p>
      <p v-if="selected.solutionJoints" class="teach-detail-line">
        {{ t('teach.solution') }}: {{ selected.solutionJoints.map((v) => v.toFixed(4)).join(', ') }}
      </p>
    </div>
    <p class="teach-note">{{ t('teach.noPermission') }}</p>
  </section>
</template>

<style scoped>
.teach-panel {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 9px 10px 10px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
}

.teach-heading {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 6px;
}

.teach-heading h2 {
  margin: 3px 0 0;
  font-size: 13px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.teach-count {
  min-width: 18px;
  padding: 1px 5px;
  border: 1px solid var(--color-border-subtle);
  font-family: var(--font-mono);
  font-size: 9px;
  text-align: center;
  color: var(--color-text-secondary);
}

.teach-note {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.teach-actions,
.teach-point-buttons {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}

.teach-convert {
  margin-top: 3px;
}

.teach-btn,
.teach-mini {
  border: 1px solid var(--color-border-strong);
  background: var(--color-surface);
  color: var(--color-text-primary);
  cursor: pointer;
}

.teach-btn {
  min-height: 24px;
  padding: 3px 8px;
  font-size: 9.5px;
}

.teach-btn:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.teach-mini {
  padding: 1px 5px;
  font-size: 8px;
}

.teach-mini:disabled {
  opacity: 0.4;
  cursor: not-allowed;
}

.teach-error {
  margin: 0;
  font-size: 8.5px;
  color: var(--color-danger);
}

.teach-list {
  list-style: none;
  margin: 0;
  padding: 0;
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.teach-point {
  display: flex;
  flex-direction: column;
  gap: 2px;
  padding: 3px 4px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface);
}

.teach-point.is-selected {
  border-color: var(--color-accent);
}

.teach-point.is-hidden .teach-point-name {
  color: var(--color-text-tertiary);
  text-decoration: line-through;
}

.teach-point-main {
  display: flex;
  gap: 5px;
  align-items: baseline;
  padding: 0;
  border: 0;
  background: transparent;
  color: var(--color-text-primary);
  font-size: 9px;
  text-align: left;
  cursor: pointer;
}

.teach-point-index,
.teach-point-id {
  font-family: var(--font-mono);
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.teach-point-name {
  font-weight: 600;
}

.teach-point-meta {
  display: flex;
  flex-wrap: wrap;
  gap: 5px;
  font-size: 8px;
  color: var(--color-text-secondary);
}

.teach-detail {
  padding: 4px 5px;
  border-left: 2px solid var(--color-accent);
  background: var(--color-surface);
}

.teach-detail-title {
  margin: 0 0 2px;
  font-size: 9px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.teach-detail-line {
  margin: 1px 0 0;
  font-family: var(--font-mono);
  font-size: 8px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}
</style>
