<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import type { AssetCategory, AssetInstance } from '../domain/assets'
import { MAX_WORKBENCH_WIDTH, MIN_WORKBENCH_WIDTH } from '../domain/assets'
import type { SceneObjectId, SceneObjectMeta } from '../domain/cell'
import { useMobileDisclosure } from '../composables/useMobileDisclosure'
import { useI18n, type MessageKey } from '../i18n/messages'
import UiIcon from './UiIcon.vue'

const props = defineProps<{
  objects: SceneObjectMeta[]
  workpieces: AssetInstance[]
  obstacles: AssetInstance[]
  visibility: Record<string, boolean>
  visibleCount: number
  selectedId: string | null
  activeWorkpieceId: string | null
  workbenchWidth: number
}>()

const emit = defineEmits<{
  (event: 'select', id: string | null): void
  (event: 'toggle', id: string): void
  (event: 'open-catalog', category: AssetCategory): void
  (event: 'remove-asset', id: string): void
  (event: 'update:workbenchWidth', value: number): void
}>()

const { t, locale } = useI18n()
const { isMobile, expanded, toggle } = useMobileDisclosure()
const panelLabel = computed(() => t('objects.heading'))
const toggleLabel = computed(() => t(expanded.value ? 'panel.collapse' : 'panel.expand', { label: panelLabel.value }))
const menu = ref<{ x: number; y: number; category: AssetCategory; targetId: string | null } | null>(null)
const menuRef = ref<HTMLDivElement | null>(null)

const fixedGroups = computed(() => [
  {
    key: 'robot',
    label: t('objects.robotGroup'),
    english: 'ROBOT SYSTEM',
    items: props.objects.filter((item) => item.category === 'robot'),
  },
  {
    key: 'workcell',
    label: t('objects.workcellGroup'),
    english: 'WORKCELL',
    items: props.objects.filter(
      (item) => item.category === 'workcell' && item.id !== 'workpiece' && item.id !== 'obstacle',
    ),
  },
])

function objectLabel(item: SceneObjectMeta): string {
  return t(`scene.${item.id}.label`)
}

function assetName(asset: AssetInstance): string {
  return t(`assets.${asset.category}.${asset.kind}.name` as MessageKey)
}

function isHidden(id: string): boolean {
  return props.visibility[id] === false
}

function visibilityLabel(id: string, name: string): string {
  return isHidden(id) ? t('objects.showAria', { name }) : t('objects.hideAria', { name })
}

function fixedTitle(item: SceneObjectMeta): string {
  return t('objects.rowTitle', { code: item.code, name: objectLabel(item) })
}

function categoryLabel(category: AssetCategory): string {
  return t(category === 'workpiece' ? 'objects.workpiece' : 'objects.obstacle')
}

function categoryAssets(category: AssetCategory): AssetInstance[] {
  return category === 'workpiece' ? props.workpieces : props.obstacles
}

function menuTargetCode(): string | null {
  if (!menu.value?.targetId) return null
  return categoryAssets(menu.value.category).find((asset) => asset.id === menu.value?.targetId)?.code ?? null
}

function openContext(event: MouseEvent, category: AssetCategory, assetId?: string): void {
  const items = categoryAssets(category)
  const fallback = items.some((asset) => asset.id === props.selectedId)
    ? props.selectedId
    : (items[items.length - 1]?.id ?? null)
  const targetId = assetId ?? fallback
  const width = 210
  const height = 116
  menu.value = {
    x: Math.max(8, Math.min(window.innerWidth - width - 8, event.clientX)),
    y: Math.max(8, Math.min(window.innerHeight - height - 8, event.clientY)),
    category,
    targetId,
  }
}

function closeMenu(): void {
  menu.value = null
}

function chooseAdd(): void {
  const category = menu.value?.category
  closeMenu()
  if (category) emit('open-catalog', category)
}

function chooseDelete(): void {
  const targetId = menu.value?.targetId
  closeMenu()
  if (targetId) emit('remove-asset', targetId)
}

function onWindowPointerDown(event: PointerEvent): void {
  if (!menu.value) return
  if (menuRef.value && event.target instanceof Node && menuRef.value.contains(event.target)) return
  closeMenu()
}

function onWindowKeyDown(event: KeyboardEvent): void {
  if (event.key === 'Escape') closeMenu()
}

function onWidthInput(event: Event): void {
  const value = Number((event.target as HTMLInputElement).value)
  if (Number.isFinite(value)) emit('update:workbenchWidth', value)
}

function selectFixed(id: SceneObjectId): void {
  emit('select', id)
}

onMounted(() => {
  window.addEventListener('pointerdown', onWindowPointerDown, true)
  window.addEventListener('keydown', onWindowKeyDown)
  window.addEventListener('blur', closeMenu)
})

onBeforeUnmount(() => {
  window.removeEventListener('pointerdown', onWindowPointerDown, true)
  window.removeEventListener('keydown', onWindowKeyDown)
  window.removeEventListener('blur', closeMenu)
})
</script>

<template>
  <section class="panel-section object-panel" aria-labelledby="objects-heading">
    <header class="section-heading">
      <div>
        <span class="eyebrow">SCENE INVENTORY</span>
        <h2 id="objects-heading">{{ t('objects.heading') }}</h2>
      </div>
      <div class="heading-tools">
        <span class="section-count" data-testid="visible-count">{{ String(visibleCount).padStart(2, '0') }}<i>/{{ String(visibility ? Object.keys(visibility).length : 0).padStart(2, '0') }}</i></span>
        <button
          type="button"
          class="panel-toggle"
          :aria-expanded="expanded"
          aria-controls="objects-collapse"
          :aria-label="toggleLabel"
          :title="toggleLabel"
          data-testid="objects-panel-toggle"
          @click="toggle"
        >
          <svg class="panel-toggle-chevron" viewBox="0 0 12 8" aria-hidden="true">
            <path d="M1 1.5 6 6.5l5-5" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="square" />
          </svg>
        </button>
      </div>
    </header>

    <div
      id="objects-collapse"
      class="mobile-collapse"
      :class="{ 'is-collapsed': isMobile && !expanded }"
      :inert="isMobile && !expanded ? true : undefined"
      :aria-hidden="isMobile && !expanded ? 'true' : undefined"
    >
      <div class="mobile-collapse-inner">
    <div v-for="group in fixedGroups" :key="group.key" class="object-group">
      <div class="object-group-title">
        <span>{{ group.label }}</span>
        <span v-if="locale === 'zh'" class="object-group-en">{{ group.english }}</span>
      </div>
      <div class="object-list">
        <div
          v-for="item in group.items"
          :key="item.id"
          class="object-row"
          :class="{ 'is-selected': selectedId === item.id }"
        >
          <button
            type="button"
            class="object-select"
            :aria-pressed="selectedId === item.id"
            :aria-label="t('objects.selectAria', { code: item.code, name: objectLabel(item) })"
            :title="fixedTitle(item)"
            :data-testid="`object-${item.id}`"
            @click="selectFixed(item.id)"
          >
            <span class="object-code">{{ item.code }}</span>
            <span class="object-label">{{ objectLabel(item) }}</span>
          </button>
          <button
            type="button"
            class="object-eye-button"
            :aria-pressed="!isHidden(item.id)"
            :aria-label="visibilityLabel(item.id, objectLabel(item))"
            :title="visibilityLabel(item.id, objectLabel(item))"
            :data-testid="`toggle-${item.id}`"
            @click.stop="emit('toggle', item.id)"
          >
            <UiIcon class="object-eye" :name="isHidden(item.id) ? 'eyeOff' : 'eye'" :size="14" />
          </button>
        </div>
      </div>
    </div>

    <div
      v-for="category in (['workpiece', 'obstacle'] as const)"
      :key="category"
      class="object-group asset-group"
    >
      <div class="asset-group-head">
        <button
          type="button"
          class="asset-group-button"
          :title="t('objects.rightClickHint')"
          :data-testid="`group-${category}`"
          @click="emit('open-catalog', category)"
          @contextmenu.prevent="openContext($event, category)"
        >
          <span class="asset-group-name">{{ categoryLabel(category) }}</span>
          <span class="asset-group-count">{{ categoryAssets(category).length }}</span>
          <span class="asset-group-hint">{{ t('objects.manageHint') }}</span>
        </button>
        <button
          type="button"
          class="asset-add-button"
          :aria-label="t('objects.contextAdd', { name: categoryLabel(category) })"
          :title="t('objects.contextAdd', { name: categoryLabel(category) })"
          :data-testid="`add-${category}`"
          @click="emit('open-catalog', category)"
        >
          <UiIcon name="plus" :size="13" />
        </button>
      </div>
      <div class="object-list">
        <p v-if="categoryAssets(category).length === 0" class="asset-empty">{{ t('objects.emptyCategory') }}</p>
        <div
          v-for="asset in categoryAssets(category)"
          :key="asset.id"
          class="object-row asset-row"
          :class="{
            'is-hidden': isHidden(asset.id),
            'is-selected': selectedId === asset.id,
            'is-active-task': asset.id === activeWorkpieceId,
          }"
          @contextmenu.prevent="openContext($event, category, asset.id)"
        >
          <button
            type="button"
            class="object-select"
            :aria-pressed="selectedId === asset.id"
            :aria-label="t('objects.selectAria', { code: asset.code, name: assetName(asset) })"
            :title="assetName(asset)"
            :data-testid="`object-${asset.id}`"
            @click="emit('select', asset.id)"
          >
            <span class="object-code">{{ asset.code }}</span>
            <span class="object-label">{{ assetName(asset) }}</span>
            <span v-if="asset.category === 'workpiece' && asset.id === activeWorkpieceId" class="active-tag">{{ t('objects.activeTag') }}</span>
          </button>
          <button
            type="button"
            class="object-eye-button"
            :aria-pressed="!isHidden(asset.id)"
            :aria-label="visibilityLabel(asset.id, assetName(asset))"
            :title="visibilityLabel(asset.id, assetName(asset))"
            :data-testid="`toggle-${asset.id}`"
            @click.stop="emit('toggle', asset.id)"
          >
            <UiIcon class="object-eye" :name="isHidden(asset.id) ? 'eyeOff' : 'eye'" :size="14" />
          </button>
        </div>
      </div>
    </div>

    <div class="workbench-width">
      <div class="width-heading">
        <label for="workbench-width">{{ t('objects.widthLabel') }}</label>
        <output for="workbench-width" data-testid="workbench-width-value">{{ workbenchWidth.toFixed(2) }} m</output>
      </div>
      <input
        id="workbench-width"
        class="range width-range"
        type="range"
        :min="MIN_WORKBENCH_WIDTH"
        :max="MAX_WORKBENCH_WIDTH"
        step="0.05"
        :value="workbenchWidth"
        :aria-label="t('objects.widthAria')"
        :style="{ '--pct': `${((workbenchWidth - MIN_WORKBENCH_WIDTH) / (MAX_WORKBENCH_WIDTH - MIN_WORKBENCH_WIDTH)) * 100}%` }"
        data-testid="workbench-width"
        @input="onWidthInput"
      />
      <p class="width-note">{{ t('objects.widthNote') }}</p>
    </div>

    <p class="object-footnote">{{ t('objects.footnote') }}</p>
      </div>
    </div>

    <Teleport to="body">
      <div
        v-if="menu"
        ref="menuRef"
        class="object-context-menu"
        role="menu"
        data-testid="object-context-menu"
        :style="{ left: `${menu.x}px`, top: `${menu.y}px` }"
        @contextmenu.prevent
      >
        <button type="button" role="menuitem" class="context-item" data-testid="context-add" @click="chooseAdd">
          <UiIcon name="plus" :size="13" />
          <span>{{ t('objects.contextAdd', { name: categoryLabel(menu.category) }) }}</span>
        </button>
        <button
          type="button"
          role="menuitem"
          class="context-item context-item--danger"
          :disabled="!menu.targetId"
          data-testid="context-delete"
          @click="chooseDelete"
        >
          <UiIcon name="trash" :size="13" />
          <span>{{ menuTargetCode() ? t('objects.contextDelete', { code: menuTargetCode() ?? '' }) : t('objects.contextDelete', { code: '—' }) }}</span>
        </button>
      </div>
    </Teleport>
  </section>
</template>

<style scoped>
.object-panel {
  padding-top: 12px;
  padding-bottom: 6px;
}

.heading-tools {
  display: flex;
  align-items: center;
  gap: 8px;
  flex: none;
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
  gap: 2px;
  min-height: 26px;
  border: 1px solid transparent;
  border-radius: 1px;
  color: var(--color-text-secondary);
  transition:
    background-color var(--motion-fast) ease,
    color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    opacity var(--motion-fast) ease;
}

.object-row:hover {
  background: var(--color-surface-hover);
  color: var(--color-text-primary);
  border-color: var(--color-border-subtle);
}

.object-row.is-selected {
  background: var(--color-accent-subtle);
  border-color: var(--color-accent-border);
  color: var(--color-text-primary);
}

.object-select {
  display: flex;
  align-items: center;
  gap: 8px;
  flex: 1;
  min-width: 0;
  height: 26px;
  padding: 0 4px 0 7px;
  border: 0;
  background: transparent;
  color: inherit;
  font-family: inherit;
  text-align: left;
  cursor: pointer;
  transition:
    padding-left var(--motion-base) var(--ease-out),
    color var(--motion-fast) ease;
}

.object-row:hover .object-select {
  padding-left: 10px;
}

.object-row:active {
  opacity: 0.78;
}

.object-select:focus-visible,
.object-eye-button:focus-visible,
.asset-group-button:focus-visible,
.asset-add-button:focus-visible,
.context-item:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: -2px;
}

.object-row.is-hidden .object-select {
  color: var(--color-text-disabled);
}

.object-row.is-hidden .object-code {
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

.object-label {
  flex: 1;
  min-width: 0;
  overflow: hidden;
  white-space: nowrap;
  text-overflow: ellipsis;
  font-size: 12px;
  letter-spacing: 0.01em;
}

.active-tag {
  flex: none;
  padding: 1px 4px;
  border: 1px solid var(--color-accent-border);
  color: var(--color-accent);
  font-family: var(--font-mono);
  font-size: 7.5px;
  line-height: 1.3;
  letter-spacing: 0.05em;
}

.object-eye-button {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex: none;
  width: 30px;
  height: 26px;
  border: 0;
  background: transparent;
  color: var(--color-text-tertiary);
  cursor: pointer;
  transition:
    color var(--motion-fast) ease,
    transform var(--motion-base) var(--ease-spring);
}

.object-eye-button:hover {
  color: var(--color-accent);
  transform: scale(1.12);
}

.object-eye {
  opacity: 0.62;
  transition:
    opacity var(--motion-fast) ease,
    transform var(--motion-base) var(--ease-spring);
}

.object-eye-button:hover .object-eye,
.object-eye-button[aria-pressed='true'] .object-eye {
  opacity: 0.95;
}

.object-row.is-hidden .object-eye {
  opacity: 0.55;
}

.asset-group {
  margin-top: 7px;
  padding-top: 5px;
  border-top: 1px solid var(--color-border-subtle);
}

.asset-group-head {
  display: flex;
  align-items: stretch;
  gap: 2px;
  margin-bottom: 2px;
}

.asset-group-button {
  display: flex;
  align-items: center;
  gap: 6px;
  flex: 1;
  min-width: 0;
  min-height: 27px;
  padding: 0 6px;
  border: 1px solid transparent;
  border-radius: 1px;
  background: transparent;
  color: var(--color-text-secondary);
  font-family: inherit;
  text-align: left;
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    color var(--motion-fast) ease,
    transform var(--motion-base) var(--ease-spring);
}

.asset-group-button:hover {
  border-color: var(--color-border-subtle);
  background: var(--color-surface-hover);
  color: var(--color-text-primary);
  transform: translateY(-1px);
}

.asset-group-name {
  font-size: 11.5px;
  font-weight: 600;
  letter-spacing: 0.06em;
  white-space: nowrap;
}

.asset-group-count {
  padding: 0 4px;
  border: 1px solid var(--color-border-default);
  color: var(--color-accent);
  font-family: var(--font-numeric);
  font-size: 9px;
  line-height: 15px;
  font-variant-numeric: tabular-nums;
}

.asset-group-hint {
  flex: 1;
  min-width: 0;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  color: var(--color-text-tertiary);
  font-size: 8.5px;
  text-align: right;
  letter-spacing: 0.02em;
}

.asset-add-button {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex: none;
  width: 27px;
  min-height: 27px;
  border: 1px solid var(--color-border-default);
  border-radius: 1px;
  background: transparent;
  color: var(--color-accent);
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    transform var(--motion-base) var(--ease-spring);
}

.asset-add-button .ui-icon {
  transition: transform var(--motion-base) var(--ease-spring);
}

.asset-add-button:hover {
  background: var(--color-accent-subtle);
  border-color: var(--color-accent-border);
  transform: translateY(-1px);
}

.asset-add-button:hover .ui-icon {
  transform: rotate(90deg);
}

.asset-add-button:active {
  transform: scale(0.92);
}

.asset-empty {
  margin: 2px 7px 5px;
  color: var(--color-text-tertiary);
  font-size: 10px;
}

.workbench-width {
  margin-top: 11px;
  padding: 9px 7px 7px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
}

.width-heading {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  gap: 8px;
  color: var(--color-text-secondary);
  font-size: 11px;
}

.width-heading output {
  color: var(--color-accent);
  font-family: var(--font-numeric);
  font-size: 10.5px;
  font-variant-numeric: tabular-nums;
}

.width-range {
  display: block;
  width: 100%;
  height: 18px;
  margin: 8px 0 2px;
  padding: 0;
  appearance: none;
  -webkit-appearance: none;
  background: transparent;
  cursor: pointer;
}

.width-range:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 3px;
}

.width-range::-webkit-slider-runnable-track {
  height: 3px;
  background: linear-gradient(
    to right,
    var(--color-accent) 0 var(--pct),
    var(--color-border-subtle) var(--pct) 100%
  );
}

.width-range::-webkit-slider-thumb {
  width: 10px;
  height: 10px;
  margin-top: -3.5px;
  -webkit-appearance: none;
  appearance: none;
  border: 1px solid var(--color-accent-border);
  border-radius: 0;
  background: var(--color-accent);
  box-shadow: 0 0 0 2px var(--color-surface-sunken);
  transform: rotate(45deg);
  transition:
    transform var(--motion-fast) var(--ease-spring),
    box-shadow var(--motion-fast) ease;
}

.width-range:hover::-webkit-slider-thumb {
  transform: rotate(45deg) scale(1.16);
}

.width-range::-moz-range-track {
  height: 3px;
  background: var(--color-border-subtle);
}

.width-range::-moz-range-progress {
  height: 3px;
  background: var(--color-accent);
}

.width-range::-moz-range-thumb {
  width: 10px;
  height: 10px;
  border: 1px solid var(--color-accent-border);
  border-radius: 0;
  background: var(--color-accent);
  transform: rotate(45deg);
}

.width-range:hover::-moz-range-thumb {
  transform: rotate(45deg) scale(1.16);
}

.width-note {
  margin: 0;
  color: var(--color-text-tertiary);
  font-size: 9.5px;
  line-height: 1.5;
}

.object-footnote {
  margin: 7px 0 0;
  padding: 0 4px;
  font-size: 10px;
  line-height: 1.5;
  color: var(--color-text-tertiary);
}

@media (max-width: 1024px) {
  .object-panel {
    padding-top: 12px;
    padding-bottom: 12px;
  }

  .object-select {
    height: 34px;
  }

  .object-eye-button {
    width: 38px;
    height: 34px;
  }

  .object-label {
    font-size: 13px;
  }

  .asset-group-button,
  .asset-add-button {
    min-height: 36px;
  }

  .asset-add-button {
    width: 36px;
  }
}
</style>

<style>
.object-context-menu {
  position: fixed;
  z-index: 80;
  display: flex;
  flex-direction: column;
  min-width: 196px;
  padding: 4px;
  border: 1px solid var(--color-border-strong);
  border-radius: 1px;
  background: var(--color-surface-raised);
  box-shadow: var(--hud-shadow);
  color: var(--color-text-primary);
}

.context-item {
  display: flex;
  align-items: center;
  gap: 8px;
  min-height: 31px;
  padding: 0 9px;
  border: 0;
  background: transparent;
  color: var(--color-text-primary);
  font-family: var(--font-ui);
  font-size: 11.5px;
  text-align: left;
  cursor: pointer;
}

.context-item:hover:not(:disabled),
.context-item:focus-visible {
  background: var(--color-surface-hover);
}

.context-item--danger {
  color: var(--color-danger);
}

.context-item:disabled {
  color: var(--color-text-disabled);
  cursor: not-allowed;
}
</style>
