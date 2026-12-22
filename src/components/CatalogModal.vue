<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, ref } from 'vue'
import AssetPreview from './AssetPreview.vue'
import UiIcon from './UiIcon.vue'
import {
  OBSTACLE_CATALOG,
  WORKPIECE_CATALOG,
  type AssetCategory,
  type AssetDefinition,
  type AssetKind,
} from '../domain/assets'
import { useI18n, type MessageKey } from '../i18n/messages'

const props = defineProps<{
  category: AssetCategory
  maxGripWidth: number
}>()

const emit = defineEmits<{
  (event: 'close'): void
  (event: 'add', kind: AssetKind): void
}>()

const { t } = useI18n()
const closeRef = ref<HTMLButtonElement | null>(null)

const definitions = computed<readonly AssetDefinition[]>(() =>
  props.category === 'workpiece' ? WORKPIECE_CATALOG : OBSTACLE_CATALOG,
)
const title = computed(() =>
  props.category === 'workpiece' ? t('catalog.workpieceTitle') : t('catalog.obstacleTitle'),
)
const variantName = computed(() =>
  props.category === 'workpiece' ? t('objects.workpiece') : t('objects.obstacle'),
)

function nameOf(definition: AssetDefinition): string {
  return t(`assets.${definition.category}.${definition.kind}.name` as MessageKey)
}

function descOf(definition: AssetDefinition): string {
  return t(`assets.${definition.category}.${definition.kind}.desc` as MessageKey)
}

function dimensionsOf(definition: AssetDefinition): string {
  const [w, h, d] = definition.dims.map((value) => Math.round(value * 1000))
  return t('catalog.dimensions', { w, h, d })
}

function gripFit(definition: AssetDefinition): string {
  return t('catalog.gripFit', {
    grip: Math.round(definition.gripWidth * 1000),
    max: Math.round(props.maxGripWidth * 1000),
  })
}

function onKeyDown(event: KeyboardEvent): void {
  if (event.key === 'Escape') {
    event.preventDefault()
    emit('close')
  }
}

onMounted(async () => {
  window.addEventListener('keydown', onKeyDown)
  await nextTick()
  closeRef.value?.focus()
})

onBeforeUnmount(() => window.removeEventListener('keydown', onKeyDown))
</script>

<template>
  <Teleport to="body">
    <div class="catalog-backdrop" data-testid="catalog-backdrop" @click.self="emit('close')">
      <section
        class="catalog-dialog"
        role="dialog"
        aria-modal="true"
        :aria-label="title"
        data-testid="catalog-modal"
        :data-catalog-category="category"
      >
        <header class="catalog-head">
          <div>
            <span class="eyebrow">ASSET LIBRARY / {{ definitions.length }} VOLUMES</span>
            <h2>{{ title }}</h2>
            <p>{{ t('catalog.subtitle', { name: variantName }) }}</p>
          </div>
          <div class="catalog-head-actions">
            <span class="catalog-count">{{ t('catalog.count', { count: definitions.length, variant: variantName }) }}</span>
            <button
              ref="closeRef"
              type="button"
              class="catalog-close"
              :aria-label="t('catalog.close')"
              :title="t('catalog.close')"
              data-testid="catalog-close"
              @click="emit('close')"
            >
              <span aria-hidden="true">×</span>
            </button>
          </div>
        </header>

        <div class="catalog-grid" role="list" :aria-label="t('catalog.aria', { variant: variantName })">
          <button
            v-for="definition in definitions"
            :key="definition.kind"
            type="button"
            role="listitem"
            class="catalog-card"
            :data-testid="`catalog-item-${definition.kind}`"
            :aria-label="`${t('catalog.add')} · ${nameOf(definition)}`"
            @click="emit('add', definition.kind)"
          >
            <AssetPreview :definition="definition" />
            <span class="catalog-card-copy">
              <strong class="catalog-card-name">{{ nameOf(definition) }}</strong>
              <span class="catalog-card-desc">{{ descOf(definition) }}</span>
              <span class="catalog-card-meta">
                <span>{{ dimensionsOf(definition) }}</span>
                <span>{{ t('catalog.mass', { mass: definition.mass }) }}</span>
              </span>
              <span v-if="definition.category === 'workpiece'" class="catalog-grip-fit">
                {{ gripFit(definition) }}
              </span>
            </span>
            <span class="catalog-add-line">
              <UiIcon name="plus" :size="13" />
              {{ t('catalog.add') }}
            </span>
          </button>
        </div>
      </section>
    </div>
  </Teleport>
</template>

<style scoped>
.catalog-backdrop {
  position: fixed;
  inset: 0;
  z-index: 100;
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 28px;
  background: var(--color-overlay);
}

.catalog-dialog {
  display: flex;
  flex-direction: column;
  width: min(1020px, 100%);
  max-height: min(88vh, 820px);
  overflow: hidden;
  border: 1px solid var(--color-border-strong);
  border-radius: 2px;
  background: var(--color-surface);
  color: var(--color-text-primary);
  box-shadow: var(--hud-shadow);
}

.catalog-head {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 18px;
  padding: 22px 24px 17px;
  border-bottom: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
}

.catalog-head h2 {
  margin: 5px 0 6px;
  font-size: 22px;
  font-weight: 600;
  letter-spacing: 0.04em;
}

.catalog-head p {
  max-width: 650px;
  margin: 0;
  color: var(--color-text-secondary);
  font-size: 12px;
  line-height: 1.65;
}

.catalog-head-actions {
  display: flex;
  align-items: center;
  gap: 12px;
  flex: none;
}

.catalog-count {
  color: var(--color-accent);
  font-family: var(--font-mono);
  font-size: 10px;
  letter-spacing: 0.05em;
  white-space: nowrap;
}

.catalog-close {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 34px;
  height: 34px;
  border: 1px solid var(--color-border-default);
  border-radius: 1px;
  background: transparent;
  color: var(--color-text-primary);
  font-family: var(--font-en);
  font-size: 25px;
  line-height: 1;
  cursor: pointer;
  transition:
    color var(--motion-fast) var(--ease-out),
    border-color var(--motion-fast) var(--ease-out),
    background-color var(--motion-fast) var(--ease-out);
}

.catalog-close:hover,
.catalog-close:focus-visible {
  border-color: var(--color-accent);
  background: var(--color-accent-subtle);
  color: var(--color-accent);
}

.catalog-close:active {
  background: var(--color-surface-active);
}

.catalog-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 14px;
  padding: 20px 24px 24px;
  overflow-y: auto;
}

.catalog-card {
  display: flex;
  flex-direction: column;
  min-width: 0;
  padding: 10px;
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  background: var(--color-surface-raised);
  color: var(--color-text-primary);
  font-family: inherit;
  text-align: left;
  cursor: pointer;
  transition:
    border-color var(--motion-fast) var(--ease-out),
    background-color var(--motion-fast) var(--ease-out),
    transform var(--motion-fast) var(--ease-out);
}

.catalog-card:hover,
.catalog-card:focus-visible {
  border-color: var(--color-accent);
  background: var(--color-surface-hover);
  transform: translateY(-1px);
}

.catalog-card:active {
  transform: translateY(0) scale(0.98);
  background: var(--color-surface-active);
}

.catalog-card:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
}

.catalog-card-copy {
  display: flex;
  flex-direction: column;
  gap: 5px;
  padding: 11px 2px 8px;
  flex: 1;
}

.catalog-card-name {
  font-size: 14px;
  font-weight: 600;
  letter-spacing: 0.025em;
}

.catalog-card-desc {
  min-height: 32px;
  color: var(--color-text-secondary);
  font-size: 11px;
  line-height: 1.5;
}

.catalog-card-meta {
  display: flex;
  flex-wrap: wrap;
  gap: 4px 10px;
  color: var(--color-text-tertiary);
  font-family: var(--font-numeric);
  font-size: 10px;
  font-variant-numeric: tabular-nums;
}

.catalog-grip-fit {
  padding-top: 2px;
  color: var(--color-success);
  font-family: var(--font-mono);
  font-size: 9px;
  letter-spacing: 0.015em;
}

.catalog-add-line {
  display: flex;
  align-items: center;
  justify-content: space-between;
  min-height: 30px;
  padding: 0 8px;
  border-top: 1px solid var(--color-border-subtle);
  color: var(--color-accent);
  font-size: 10.5px;
  font-weight: 500;
  letter-spacing: 0.025em;
}

@media (max-width: 760px) {
  .catalog-backdrop {
    align-items: flex-end;
    padding: 10px;
  }

  .catalog-dialog {
    max-height: 92svh;
  }

  .catalog-head {
    padding: 16px 14px 12px;
  }

  .catalog-head h2 {
    font-size: 18px;
  }

  .catalog-count {
    display: none;
  }

  .catalog-grid {
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 10px;
    padding: 12px;
  }
}

@media (max-width: 390px) {
  .catalog-grid {
    grid-template-columns: 1fr;
  }
}
</style>
