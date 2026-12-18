<script setup lang="ts">
import { computed } from 'vue'
import type { SceneObjectId, SceneObjectMeta } from '../domain/cell'
import UiIcon from './UiIcon.vue'

const props = defineProps<{
  objects: SceneObjectMeta[]
  visibility: Record<SceneObjectId, boolean>
  visibleCount: number
}>()

const emit = defineEmits<{
  (event: 'toggle', id: SceneObjectId): void
}>()

const groups = computed(() => [
  { key: 'robot', label: '机器人系统', english: 'ROBOT SYSTEM', items: props.objects.filter((item) => item.category === 'robot') },
  { key: 'workcell', label: '作业单元', english: 'WORKCELL', items: props.objects.filter((item) => item.category === 'workcell') },
])
</script>

<template>
  <section class="panel-section object-panel" aria-labelledby="objects-heading">
    <header class="section-heading">
      <div>
        <span class="eyebrow">SCENE INVENTORY</span>
        <h2 id="objects-heading">场景对象</h2>
      </div>
      <span class="section-count" data-testid="visible-count">{{ String(visibleCount).padStart(2, '0') }}<i>/{{ String(objects.length).padStart(2, '0') }}</i></span>
    </header>

    <div v-for="group in groups" :key="group.key" class="object-group">
      <div class="object-group-title">
        <span>{{ group.label }}</span>
        <span class="object-group-en">{{ group.english }}</span>
      </div>
      <div class="object-list">
        <button
          v-for="item in group.items"
          :key="item.id"
          type="button"
          class="object-row"
          :class="{ 'is-hidden': !visibility[item.id] }"
          :aria-pressed="visibility[item.id]"
          :aria-label="`${visibility[item.id] ? '隐藏' : '显示'}${item.label}`"
          :title="`${item.code} · ${item.english}（点击切换显示）`"
          :data-testid="`toggle-${item.id}`"
          @click="emit('toggle', item.id)"
        >
          <span class="object-code">{{ item.code }}</span>
          <span class="object-label">{{ item.label }}</span>
          <UiIcon class="object-eye" :name="visibility[item.id] ? 'eye' : 'eyeOff'" :size="14" />
        </button>
      </div>
    </div>

    <p class="object-footnote">点击行切换 3D 图层显示。</p>
  </section>
</template>

<style scoped>
.object-panel {
  padding-top: 12px;
  padding-bottom: 6px;
}

.object-group {
  margin-top: 5px;
}

.object-group:first-of-type {
  margin-top: 0;
}

.object-group-title {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  padding: 0 4px 4px;
  color: var(--color-text-tertiary);
}

.object-group-title > span:first-child {
  font-size: 10.5px;
  font-weight: 500;
  letter-spacing: 0.06em;
}

.object-group-en {
  font-family: var(--font-mono);
  font-size: 8px;
  letter-spacing: 0.11em;
  opacity: 0.8;
}

.object-list {
  display: flex;
  flex-direction: column;
  gap: 1px;
}

.object-row {
  display: flex;
  align-items: center;
  gap: 8px;
  width: 100%;
  height: 26px;
  padding: 0 7px 0 8px;
  border: 1px solid transparent;
  border-radius: 1px;
  background: transparent;
  color: var(--color-text-secondary);
  font-family: inherit;
  text-align: left;
  cursor: pointer;
  transition: background 120ms ease, color 120ms ease, border-color 120ms ease;
}

.object-row:hover,
.object-row:focus-visible {
  background: var(--color-surface-hover);
  color: var(--color-text-primary);
  border-color: var(--color-border-subtle);
}

.object-row:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: -2px;
}

.object-row.is-hidden {
  color: var(--color-text-disabled);
}

.object-code {
  width: 34px;
  flex: none;
  font-family: var(--font-mono);
  font-size: 9.5px;
  letter-spacing: 0.03em;
  color: var(--color-accent);
}

.object-row.is-hidden .object-code {
  color: var(--color-text-disabled);
}

.object-label {
  flex: 1;
  min-width: 0;
  overflow: hidden;
  white-space: nowrap;
  text-overflow: ellipsis;
  font-size: 12px;
  letter-spacing: 0.01em;
}

.object-eye {
  opacity: 0.54;
  transition: opacity 120ms ease;
}

.object-row:hover .object-eye,
.object-row[aria-pressed='true'] .object-eye {
  opacity: 0.9;
}

.object-row.is-hidden .object-eye {
  opacity: 0.55;
}

.object-footnote {
  margin: 6px 0 0;
  padding: 0 4px;
  font-size: 10px;
  line-height: 1.5;
  color: var(--color-text-tertiary);
}
</style>
