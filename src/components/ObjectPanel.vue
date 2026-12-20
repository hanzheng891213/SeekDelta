<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, ref } from 'vue'
import type { AssetCategory, AssetInstance } from '../domain/assets'
import { MAX_WORKBENCH_WIDTH, MIN_WORKBENCH_WIDTH } from '../domain/assets'
import type { SceneObjectMeta } from '../domain/cell'
import { AXIS_6R, type RobotDefinition } from '../domain/robot'
import { useMobileDisclosure } from '../composables/useMobileDisclosure'
import { useI18n, type MessageKey } from '../i18n/messages'
import UiIcon from './UiIcon.vue'

type RobotWithCatalog = RobotDefinition & {
  shortName?: string
  dof?: number
  reachRadius?: number
  family?: string
}
type LockableId = 'conveyor' | 'bin'
type RobotOptionId = 'axis-3r' | 'axis-6r' | 'axis-6rw' | 'axis-7r'

const ROBOT_FALLBACKS: Array<{ id: RobotOptionId; name: string; dof: number; reach: number }> = [
  { id: 'axis-3r', name: 'AXIS-3R', dof: 3, reach: 0.98 },
  { id: 'axis-6r', name: 'AXIS-6R', dof: 6, reach: 1.08 },
  { id: 'axis-6rw', name: 'AXIS-6R WIDE', dof: 6, reach: 1.46 },
  { id: 'axis-7r', name: 'AXIS-7R', dof: 7, reach: 1.23 },
]

const props = withDefaults(
  defineProps<{
    objects: SceneObjectMeta[]
    workpieces: AssetInstance[]
    obstacles: AssetInstance[]
    visibility: Record<string, boolean>
    visibleCount: number
    selectedId: string | null
    activeWorkpieceId: string | null
    workbenchWidth: number
    robot?: RobotDefinition
    robots?: readonly RobotDefinition[]
    conveyorLocked?: boolean
    binLocked?: boolean
    containerCount?: number
  }>(),
  {
    robot: undefined,
    robots: () => [],
    conveyorLocked: false,
    binLocked: false,
    containerCount: 0,
  },
)

const emit = defineEmits<{
  (event: 'select', id: string | null): void
  (event: 'toggle', id: string): void
  (event: 'open-catalog', category: AssetCategory): void
  (event: 'remove-asset', id: string): void
  (event: 'rotate-asset', id: string): void
  (event: 'toggle-lock', id: LockableId): void
  (event: 'select-robot', id: string): void
  (event: 'update:workbenchWidth', value: number): void
}>()

type MenuBase =
  | { kind: 'group'; category: AssetCategory; targetId: string | null }
  | { kind: 'asset'; category: AssetCategory; targetId: string }
  | { kind: 'fixed'; targetId: LockableId }

type MenuState = MenuBase & { x: number; y: number }

const { t, locale } = useI18n()
const { isMobile, expanded, toggle } = useMobileDisclosure()
const panelLabel = computed(() => t('objects.heading'))
const toggleLabel = computed(() => t(expanded.value ? 'panel.collapse' : 'panel.expand', { label: panelLabel.value }))

const picker = ref<{ left: number; top: number; width: number; height: number } | null>(null)
const pickerRef = ref<HTMLDivElement | null>(null)
const robotRowRef = ref<HTMLElement | null>(null)
const menu = ref<MenuState | null>(null)
const menuRef = ref<HTMLDivElement | null>(null)

const currentRobot = computed<RobotWithCatalog>(() => (props.robot ?? AXIS_6R) as RobotWithCatalog)
const currentRobotName = computed(() => currentRobot.value.name || currentRobot.value.shortName || 'ROBOT')
const currentRobotId = computed(() => currentRobot.value.id ?? 'axis-6r')
const containerLabel = computed(() => pad2(props.containerCount))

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

const robotOptions = computed(() =>
  ROBOT_FALLBACKS.map((fallback) => {
    const definition = props.robots.find((item) => item.id === fallback.id) as RobotWithCatalog | undefined
    const dof = definition?.dof ?? (definition ? definition.joints.length : fallback.dof)
    const rawReach = definition?.reachRadius ?? fallback.reach
    const reach = Number.isFinite(rawReach) && rawReach > 0 ? rawReach : fallback.reach
    return {
      id: fallback.id,
      name: definition?.name || fallback.name,
      dof,
      reach,
      tagline: t(`robots.${fallback.id}.tagline` as MessageKey),
      current: currentRobotId.value === fallback.id,
    }
  }),
)

const menuCode = computed<string | null>(() => {
  const current = menu.value
  if (!current) return null
  if (current.kind === 'fixed') {
    return props.objects.find((item) => item.id === current.targetId)?.code ?? null
  }
  return categoryAssets(current.category).find((asset) => asset.id === current.targetId)?.code ?? null
})
const addLabel = computed(() => {
  const current = menu.value
  const category: AssetCategory = current && current.kind === 'group' ? current.category : 'workpiece'
  return t('objects.contextAdd', { name: categoryLabel(category) })
})
const deleteLabel = computed(() => t('objects.contextDelete', { code: menuCode.value ?? '—' }))
const rotateLabel = computed(() => t('objects.contextRotate', { code: menuCode.value ?? '—' }))
const fixedMenuLocked = computed(() => (menu.value?.kind === 'fixed' ? isLocked(menu.value.targetId) : false))
const lockMenuLabel = computed(() => {
  const current = menu.value
  if (!current || current.kind !== 'fixed') return t('objects.lock')
  const code = menuCode.value ?? current.targetId
  return isLocked(current.targetId)
    ? t('objects.contextUnlock', { code })
    : t('objects.contextLock', { code })
})

const widthPercent = computed(() => {
  const span = MAX_WORKBENCH_WIDTH - MIN_WORKBENCH_WIDTH
  if (span <= 0) return '50%'
  const pct = Math.max(0, Math.min(100, ((props.workbenchWidth - MIN_WORKBENCH_WIDTH) / span) * 100))
  return `${pct}%`
})

function pad2(value: number): string {
  return String(Math.max(0, Math.trunc(Number.isFinite(value) ? value : 0))).padStart(2, '0')
}

function objectLabel(item: SceneObjectMeta): string {
  return t(`scene.${item.id}.label` as MessageKey)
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

function isLockable(id: string): boolean {
  return id === 'conveyor' || id === 'bin'
}

function isLocked(id: string): boolean {
  if (id === 'conveyor') return props.conveyorLocked
  if (id === 'bin') return props.binLocked
  return false
}

function lockAria(item: SceneObjectMeta): string {
  const name = objectLabel(item)
  return isLocked(item.id) ? t('objects.unlockAria', { name }) : t('objects.lockAria', { name })
}

function fixedTitle(item: SceneObjectMeta): string {
  if (item.id === 'robot') return `${t('objects.switchRobot')} · ${currentRobotName.value}`
  if (isLockable(item.id)) return t('objects.lockRowTitle', { code: item.code, name: objectLabel(item) })
  return t('objects.rowTitle', { code: item.code, name: objectLabel(item) })
}

function assetRowTitle(asset: AssetInstance): string {
  return t('objects.assetRowTitle', { code: asset.code, name: assetName(asset) })
}

function categoryLabel(category: AssetCategory): string {
  return t(category === 'workpiece' ? 'objects.workpiece' : 'objects.obstacle')
}

function categoryAssets(category: AssetCategory): AssetInstance[] {
  return category === 'workpiece' ? props.workpieces : props.obstacles
}

function dofText(dof: number): string {
  return t('robots.dof', { dof })
}

function reachText(reach: number): string {
  return t('robots.reach', { reach: reach.toFixed(2) })
}

/* ------------------------------------------------------------ robot picker */

function setRobotRowRef(el: unknown): void {
  robotRowRef.value = el instanceof HTMLElement ? el : null
}

function clampPickerPosition(anchor: HTMLElement, width: number, height: number): { left: number; top: number } {
  const rect = anchor.getBoundingClientRect()
  let top = rect.bottom + 6
  if (top + height > window.innerHeight - 8) top = Math.max(8, rect.top - height - 6)
  const left = Math.max(8, Math.min(window.innerWidth - width - 8, rect.left))
  return { left, top }
}

function openRobotPicker(anchor: HTMLElement): void {
  closeMenu()
  const width = Math.min(304, Math.max(220, window.innerWidth - 16))
  const estimatedHeight = 288
  const position = clampPickerPosition(anchor, width, estimatedHeight)
  picker.value = { ...position, width, height: estimatedHeight }
  emit('select', 'robot')
  void nextTick(() => {
    const element = pickerRef.value
    if (!element || !picker.value) return
    const actualHeight = element.offsetHeight
    const anchorElement = robotRowRef.value
    const corrected = anchorElement
      ? clampPickerPosition(anchorElement, picker.value.width, actualHeight)
      : {
          left: picker.value.left,
          top: Math.max(8, Math.min(window.innerHeight - actualHeight - 8, picker.value.top)),
        }
    picker.value = { ...picker.value, ...corrected, height: actualHeight }
    const focusTarget =
      element.querySelector<HTMLElement>('[role="option"][aria-selected="true"]') ??
      element.querySelector<HTMLElement>('[role="option"]')
    focusTarget?.focus()
  })
}

/** 滚动时让选择器跟随 R-01 行；行滚出视口则关闭，避免浮层悬空。 */
function repositionPicker(): void {
  if (!picker.value || !robotRowRef.value) return
  const rect = robotRowRef.value.getBoundingClientRect()
  if (rect.bottom < 0 || rect.top > window.innerHeight) {
    closePicker()
    return
  }
  const position = clampPickerPosition(robotRowRef.value, picker.value.width, picker.value.height)
  picker.value = { ...picker.value, ...position }
}

function closePicker(restoreFocus = false): void {
  if (!picker.value) return
  picker.value = null
  if (restoreFocus) robotRowRef.value?.querySelector<HTMLButtonElement>('.object-select--robot')?.focus()
}

function toggleRobotPicker(event: MouseEvent): void {
  if (picker.value) {
    closePicker()
    return
  }
  const anchor = (event.currentTarget as HTMLElement | null) ?? robotRowRef.value
  if (anchor) openRobotPicker(anchor)
}

function chooseRobot(id: string): void {
  closePicker()
  emit('select-robot', id)
}

/* ------------------------------------------------------------ context menu */

function menuClamp(x: number, y: number, width: number, height: number): { x: number; y: number } {
  return {
    x: Math.max(8, Math.min(window.innerWidth - width - 8, x)),
    y: Math.max(8, Math.min(window.innerHeight - height - 8, y)),
  }
}

/** 先按条目数估算高度，挂载后再按真实尺寸校正，保证近底部右键时菜单完整可见。 */
function openMenu(base: MenuBase, event: MouseEvent, itemCount: number): void {
  closePicker()
  const position = menuClamp(event.clientX, event.clientY, 210, 10 + itemCount * 32)
  menu.value = { ...base, x: position.x, y: position.y } as MenuState
  void nextTick(() => {
    const element = menuRef.value
    if (!element || !menu.value) return
    const rect = element.getBoundingClientRect()
    const corrected = menuClamp(menu.value.x, menu.value.y, rect.width, rect.height)
    menu.value = { ...menu.value, x: corrected.x, y: corrected.y }
  })
}

function openGroupContext(event: MouseEvent, category: AssetCategory): void {
  const items = categoryAssets(category)
  const fallback = items.some((asset) => asset.id === props.selectedId)
    ? props.selectedId
    : (items[items.length - 1]?.id ?? null)
  openMenu({ kind: 'group', category, targetId: fallback }, event, 2)
}

function openAssetContext(event: MouseEvent, category: AssetCategory, assetId: string): void {
  openMenu({ kind: 'asset', category, targetId: assetId }, event, 2)
}

function openFixedContext(event: MouseEvent, id: string): void {
  if (id !== 'conveyor' && id !== 'bin') return
  openMenu({ kind: 'fixed', targetId: id }, event, 1)
}

function onFixedContextMenu(event: MouseEvent, id: string): void {
  if (!isLockable(id)) return
  event.preventDefault()
  openFixedContext(event, id)
}

function closeMenu(): void {
  menu.value = null
}

function closeOverlays(): void {
  closeMenu()
  closePicker()
}

function chooseAdd(): void {
  const current = menu.value
  if (!current || current.kind !== 'group') return
  const category = current.category
  closeMenu()
  emit('open-catalog', category)
}

function chooseRotate(): void {
  const current = menu.value
  if (!current || current.kind !== 'asset') return
  const targetId = current.targetId
  closeMenu()
  emit('rotate-asset', targetId)
}

function chooseDelete(): void {
  const current = menu.value
  if (!current || current.kind === 'fixed') return
  const targetId = current.targetId
  closeMenu()
  if (targetId) emit('remove-asset', targetId)
}

function chooseToggleLock(): void {
  const current = menu.value
  if (!current || current.kind !== 'fixed') return
  const id = current.targetId
  closeMenu()
  emit('toggle-lock', id)
}

function toggleLock(id: string): void {
  if (id === 'conveyor' || id === 'bin') emit('toggle-lock', id)
}

function onWindowPointerDown(event: PointerEvent): void {
  const target = event.target
  if (!(target instanceof Node)) return
  if (menu.value && !(menuRef.value && menuRef.value.contains(target))) closeMenu()
  if (
    picker.value &&
    !(pickerRef.value && pickerRef.value.contains(target)) &&
    !(robotRowRef.value && robotRowRef.value.contains(target))
  ) {
    closePicker()
  }
}

function onWindowKeyDown(event: KeyboardEvent): void {
  if (event.key !== 'Escape') return
  if (picker.value) {
    closePicker(true)
    return
  }
  if (menu.value) closeMenu()
}

function onWindowScroll(): void {
  // 右键菜单按指针位置固定，不随滚动关闭（避免滚动事件与右键竞态）；选择器则跟随锚点行。
  repositionPicker()
}

function onWindowResize(): void {
  closeMenu()
  if (picker.value) repositionPicker()
}

function onWidthInput(event: Event): void {
  const value = Number((event.target as HTMLInputElement).value)
  if (Number.isFinite(value)) emit('update:workbenchWidth', value)
}

function selectFixed(id: string): void {
  emit('select', id)
}

onMounted(() => {
  window.addEventListener('pointerdown', onWindowPointerDown, true)
  window.addEventListener('keydown', onWindowKeyDown)
  window.addEventListener('blur', closeOverlays)
  window.addEventListener('resize', onWindowResize)
  window.addEventListener('scroll', onWindowScroll, true)
})

onBeforeUnmount(() => {
  window.removeEventListener('pointerdown', onWindowPointerDown, true)
  window.removeEventListener('keydown', onWindowKeyDown)
  window.removeEventListener('blur', closeOverlays)
  window.removeEventListener('resize', onWindowResize)
  window.removeEventListener('scroll', onWindowScroll, true)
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
          <div class="object-list object-list--fixed">
            <div
              v-for="item in group.items"
              :key="item.id"
              :ref="item.id === 'robot' ? setRobotRowRef : undefined"
              class="object-row object-row--fixed"
              :class="{
                'is-selected': selectedId === item.id,
                'is-picker-open': item.id === 'robot' && Boolean(picker),
                'is-locked': isLockable(item.id) && isLocked(item.id),
              }"
              @contextmenu="onFixedContextMenu($event, item.id)"
            >
              <button
                v-if="item.id === 'robot'"
                type="button"
                class="object-select object-select--robot"
                :aria-pressed="selectedId === item.id"
                aria-haspopup="dialog"
                :aria-expanded="Boolean(picker)"
                :aria-label="t('objects.switchRobot')"
                :title="fixedTitle(item)"
                :data-testid="`object-${item.id}`"
                @click="toggleRobotPicker"
              >
                <span class="object-code">{{ item.code }}</span>
                <span class="object-label robot-current-name" data-testid="robot-current-name">{{ currentRobotName }}</span>
                <span class="robot-switch-hint" aria-hidden="true">{{ t('objects.switchShort') }}</span>
                <UiIcon class="robot-chevron" name="chevronDown" :size="10" />
              </button>
              <button
                v-else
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

              <span
                v-if="item.id === 'conveyor'"
                class="container-mirror"
                role="status"
                data-testid="container-count"
                :data-count="containerCount"
                :aria-label="t('objects.containerCountAria', { count: containerCount })"
                :title="t('objects.containerCountTitle', { count: containerCount })"
              >OUT {{ containerLabel }}</span>

              <button
                v-if="isLockable(item.id)"
                type="button"
                class="object-lock-button"
                :class="{ 'is-locked': isLocked(item.id) }"
                :aria-pressed="isLocked(item.id)"
                :aria-label="lockAria(item)"
                :title="lockAria(item)"
                :data-testid="`lock-${item.id}`"
                :data-locked="isLocked(item.id) ? 'true' : 'false'"
                @click.stop="toggleLock(item.id)"
              >
                <UiIcon :name="isLocked(item.id) ? 'lock' : 'unlock'" :size="12" />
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
              @contextmenu.prevent="openGroupContext($event, category)"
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
          <div class="object-list asset-grid">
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
              :data-active="asset.category === 'workpiece' && asset.id === activeWorkpieceId ? 'true' : undefined"
              @contextmenu.prevent="openAssetContext($event, category, asset.id)"
            >
              <button
                type="button"
                class="object-select"
                :aria-pressed="selectedId === asset.id"
                :aria-label="t('objects.selectAria', { code: asset.code, name: assetName(asset) })"
                :title="assetRowTitle(asset)"
                :data-testid="`object-${asset.id}`"
                @click="emit('select', asset.id)"
              >
                <span class="object-code">{{ asset.code }}</span>
                <span class="object-label">{{ assetName(asset) }}</span>
                <span
                  v-if="asset.category === 'workpiece' && asset.id === activeWorkpieceId"
                  class="active-dot"
                  role="img"
                  :aria-label="t('objects.activeTag')"
                  :title="t('objects.activeTag')"
                ></span>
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
            :style="{ '--pct': widthPercent }"
            data-testid="workbench-width"
            @input="onWidthInput"
          />
          <p class="width-note" data-testid="workbench-width-note">{{ t('objects.widthNote') }}</p>
        </div>

        <p class="object-footnote" :title="t('objects.footnote')">{{ t('objects.footnote') }}</p>
      </div>
    </div>

    <Teleport to="body">
      <div
        v-if="picker"
        ref="pickerRef"
        class="robot-picker"
        role="dialog"
        :aria-label="t('objects.robotPickerTitle')"
        data-testid="robot-picker"
        :style="{ left: `${picker.left}px`, top: `${picker.top}px`, width: `${picker.width}px` }"
        @contextmenu.prevent
      >
        <header class="robot-picker-head">
          <div class="robot-picker-title">
            <span class="robot-picker-eyebrow">ROBOT SELECT</span>
            <strong>{{ t('objects.robotPickerTitle') }}</strong>
          </div>
          <span class="robot-picker-current-tag">{{ t('objects.robotCurrent') }} · {{ currentRobotName }}</span>
        </header>
        <p class="robot-picker-note">{{ t('objects.robotPickerNote') }}</p>
        <div class="robot-option-list" role="listbox" :aria-label="t('objects.robotPickerTitle')">
          <button
            v-for="option in robotOptions"
            :key="option.id"
            type="button"
            role="option"
            class="robot-option"
            :class="{ 'is-current': option.current }"
            :aria-selected="option.current"
            :aria-label="t('robots.optionAria', { name: option.name, dof: option.dof, reach: option.reach.toFixed(2) })"
            :data-testid="`robot-option-${option.id}`"
            @click="chooseRobot(option.id)"
          >
            <span class="robot-option-main">
              <span class="robot-option-name">{{ option.name }}</span>
              <span class="robot-option-spec">{{ dofText(option.dof) }} · {{ reachText(option.reach) }}</span>
              <UiIcon v-if="option.current" class="robot-option-check" name="check" :size="13" />
            </span>
            <span class="robot-option-tagline">{{ option.tagline }}</span>
          </button>
        </div>
      </div>
    </Teleport>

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
        <template v-if="menu.kind === 'group'">
          <button type="button" role="menuitem" class="context-item" data-testid="context-add" @click="chooseAdd">
            <UiIcon name="plus" :size="13" />
            <span>{{ addLabel }}</span>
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
            <span>{{ deleteLabel }}</span>
          </button>
        </template>
        <template v-else-if="menu.kind === 'asset'">
          <button type="button" role="menuitem" class="context-item" data-testid="context-rotate" @click="chooseRotate">
            <UiIcon name="rotateLeft" :size="13" />
            <span>{{ rotateLabel }}</span>
          </button>
          <button
            type="button"
            role="menuitem"
            class="context-item context-item--danger"
            data-testid="context-delete"
            @click="chooseDelete"
          >
            <UiIcon name="trash" :size="13" />
            <span>{{ deleteLabel }}</span>
          </button>
        </template>
        <template v-else>
          <button type="button" role="menuitem" class="context-item" data-testid="context-toggle-lock" @click="chooseToggleLock">
            <UiIcon :name="fixedMenuLocked ? 'unlock' : 'lock'" :size="13" />
            <span>{{ lockMenuLabel }}</span>
          </button>
        </template>
      </div>
    </Teleport>
  </section>
</template>

<style scoped>
.object-panel {
  padding: 7px 14px 5px;
}

.object-panel .section-heading {
  align-items: center;
  gap: 6px;
  margin-bottom: 4px;
}

.object-panel .section-heading > div:first-child {
  display: flex;
  align-items: baseline;
  gap: 6px;
  min-width: 0;
}

.object-panel .section-heading h2 {
  margin: 0;
  font-size: 13.5px;
}

.heading-tools {
  display: flex;
  align-items: center;
  gap: 8px;
  flex: none;
}

.object-group {
  margin-top: 2px;
}

.object-group:first-of-type {
  margin-top: 0;
}

.object-group-title {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  padding: 0 4px 1px;
  color: var(--color-text-tertiary);
}

.object-group-title > span:first-child {
  font-size: 9.5px;
  font-weight: 500;
  letter-spacing: 0.06em;
}

.object-group-en {
  font-family: var(--font-mono);
  font-size: 7.5px;
  letter-spacing: 0.11em;
  opacity: 0.8;
}

.object-list {
  display: flex;
  flex-direction: column;
  gap: 1px;
}

.object-list--fixed {
  gap: 0;
}

.object-row {
  display: flex;
  align-items: center;
  gap: 1px;
  min-height: 24px;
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

.object-row.is-picker-open {
  background: var(--color-accent-subtle);
  border-color: var(--color-accent-border);
}

.object-row:active {
  opacity: 0.82;
}

.object-select {
  display: flex;
  align-items: center;
  gap: 6px;
  flex: 1;
  min-width: 0;
  height: 24px;
  padding: 0 2px 0 5px;
  border: 0;
  background: transparent;
  color: inherit;
  font-family: inherit;
  text-align: left;
  cursor: pointer;
}

.object-select:focus-visible,
.object-eye-button:focus-visible,
.object-lock-button:focus-visible,
.asset-group-button:focus-visible,
.asset-add-button:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: -2px;
}

.object-row.is-hidden .object-select,
.object-row.is-hidden .object-code {
  color: var(--color-text-disabled);
}

.object-code {
  width: 30px;
  flex: none;
  font-family: var(--font-mono);
  font-size: 9px;
  letter-spacing: 0.02em;
  color: var(--color-accent);
}

.object-label {
  flex: 1;
  min-width: 0;
  overflow: hidden;
  white-space: nowrap;
  text-overflow: ellipsis;
  font-size: 11px;
  letter-spacing: 0.01em;
}

.object-eye-button {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex: none;
  width: 24px;
  height: 24px;
  border: 0;
  background: transparent;
  color: var(--color-text-tertiary);
  cursor: pointer;
  transition: color var(--motion-fast) ease;
}

.object-eye-button:hover {
  color: var(--color-accent);
}

.object-eye {
  opacity: 0.62;
  transition: opacity var(--motion-fast) ease;
}

.object-eye-button:hover .object-eye,
.object-eye-button[aria-pressed='true'] .object-eye {
  opacity: 0.95;
}

.object-row.is-hidden .object-eye {
  opacity: 0.55;
}

/* 固定对象行：紧凑高度；R-01 显示当前机械臂并作为选择器入口。 */
.object-row--fixed {
  min-height: 24px;
}

.object-row--fixed .object-select {
  height: 24px;
}

.object-row--fixed .object-eye-button {
  width: 24px;
  height: 24px;
}

.object-select--robot {
  gap: 5px;
}

.robot-current-name {
  flex: 1;
  font-weight: 600;
  color: var(--color-text-primary);
  letter-spacing: 0.015em;
}

.robot-switch-hint {
  flex: none;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 7.5px;
  letter-spacing: 0.04em;
}

.robot-chevron {
  flex: none;
  color: var(--color-accent);
  transition: transform var(--motion-fast) ease;
}

.object-row.is-picker-open .robot-chevron {
  transform: rotate(180deg);
}

.object-lock-button {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex: none;
  width: 22px;
  height: 24px;
  padding: 0;
  border: 0;
  background: transparent;
  color: var(--color-text-tertiary);
  cursor: pointer;
  transition: color var(--motion-fast) ease;
}

.object-lock-button:hover {
  color: var(--color-accent);
}

.object-lock-button.is-locked {
  color: var(--color-warning);
}

.container-mirror {
  flex: none;
  padding: 0 3px;
  border: 1px solid var(--color-border-default);
  color: var(--color-accent);
  font-family: var(--font-mono);
  font-size: 7.5px;
  line-height: 1.35;
  letter-spacing: 0.04em;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}

.asset-group {
  margin-top: 3px;
  padding-top: 3px;
  border-top: 1px solid var(--color-border-subtle);
}

.asset-group-head {
  display: flex;
  align-items: stretch;
  gap: 2px;
  margin-bottom: 1px;
}

.asset-group-button {
  display: flex;
  align-items: center;
  gap: 6px;
  flex: 1;
  min-width: 0;
  min-height: 22px;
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
    color var(--motion-fast) ease;
}

.asset-group-button:hover {
  border-color: var(--color-border-subtle);
  background: var(--color-surface-hover);
  color: var(--color-text-primary);
}

.asset-group-name {
  font-size: 10.5px;
  font-weight: 600;
  letter-spacing: 0.06em;
  white-space: nowrap;
}

.asset-group-count {
  padding: 0 3px;
  border: 1px solid var(--color-border-default);
  color: var(--color-accent);
  font-family: var(--font-numeric);
  font-size: 8.5px;
  line-height: 13px;
  font-variant-numeric: tabular-nums;
}

.asset-group-hint {
  flex: 1;
  min-width: 0;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  color: var(--color-text-tertiary);
  font-size: 8px;
  text-align: right;
  letter-spacing: 0.02em;
}

.asset-add-button {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex: none;
  width: 22px;
  min-height: 22px;
  border: 1px solid var(--color-border-default);
  border-radius: 1px;
  background: transparent;
  color: var(--color-accent);
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease;
}

.asset-add-button:hover {
  background: var(--color-accent-subtle);
  border-color: var(--color-accent-border);
}

.asset-add-button:active {
  background: var(--color-surface-active);
}

/* 工件 / 障碍物：两列网格，编号 + 名称 + 眼睛；作业中用小圆点，不占用名称宽度。 */
.asset-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 2px 4px;
}

.asset-empty {
  grid-column: 1 / -1;
  margin: 2px 7px 5px;
  color: var(--color-text-tertiary);
  font-size: 10px;
}

.asset-row {
  min-height: 24px;
  padding: 0;
  gap: 0;
}

.asset-row .object-select {
  height: 24px;
  gap: 3px;
  padding: 0 0 0 4px;
}

.asset-row .object-code {
  width: 24px;
  font-size: 8px;
}

.asset-row .object-label {
  font-size: 10.5px;
}

.asset-row .object-eye-button {
  width: 20px;
  height: 24px;
}

.asset-row.is-active-task {
  color: var(--color-text-primary);
}

.active-dot {
  flex: none;
  width: 5px;
  height: 5px;
  border-radius: 50%;
  background: var(--color-accent);
  box-shadow: 0 0 0 2px color-mix(in srgb, var(--color-accent) 24%, transparent);
}

.workbench-width {
  margin-top: 5px;
  padding: 4px 6px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
}

.width-heading {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  gap: 8px;
  color: var(--color-text-secondary);
  font-size: 10px;
}

.width-heading output {
  color: var(--color-accent);
  font-family: var(--font-numeric);
  font-size: 10px;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}

.width-range {
  display: block;
  width: 100%;
  height: 14px;
  margin: 3px 0 0;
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
  font-size: 8.5px;
  line-height: 1.35;
}

.object-footnote {
  margin: 3px 0 0;
  padding: 0 2px;
  overflow: hidden;
  font-size: 8.5px;
  line-height: 1.35;
  color: var(--color-text-tertiary);
  text-overflow: ellipsis;
  white-space: nowrap;
}

@media (max-width: 1024px) {
  .object-panel {
    padding: 12px 14px;
  }

  .object-panel .section-heading {
    margin-bottom: 10px;
  }

  .object-row--fixed {
    min-height: 34px;
  }

  .object-row--fixed .object-select {
    height: 34px;
  }

  .object-row--fixed .object-eye-button {
    width: 36px;
    height: 34px;
  }

  .object-lock-button {
    width: 32px;
    height: 34px;
  }

  .object-label {
    font-size: 12.5px;
  }

  .asset-row {
    min-height: 34px;
  }

  .asset-row .object-select {
    height: 34px;
    gap: 5px;
    padding-left: 5px;
  }

  .asset-row .object-label {
    font-size: 12px;
  }

  .asset-row .object-eye-button {
    width: 30px;
    height: 34px;
  }

  .asset-group-button,
  .asset-add-button {
    min-height: 34px;
  }

  .asset-add-button {
    width: 34px;
  }

  .width-range {
    height: 24px;
  }

  .object-footnote {
    overflow: visible;
    font-size: 10px;
    white-space: normal;
  }
}

/* 1366×768 等紧凑桌面视口：压缩固定行、资产行与宽度块，让障碍物与宽度滑块尽量留在首屏。 */
@media (min-width: 1025px) and (max-width: 1380px), (min-width: 1025px) and (max-height: 820px) {
  .object-panel {
    padding: 4px 14px 2px;
  }

  .object-panel .section-heading {
    margin-bottom: 3px;
  }

  .object-group {
    margin-top: 1px;
  }

  .object-group-title {
    padding-bottom: 0;
  }

  .object-row--fixed {
    min-height: 22px;
  }

  .object-row--fixed .object-select {
    height: 22px;
  }

  .object-row--fixed .object-eye-button {
    height: 22px;
  }

  .object-lock-button {
    height: 22px;
  }

  .asset-group {
    margin-top: 2px;
    padding-top: 2px;
  }

  .asset-group-head {
    margin-bottom: 0;
  }

  .asset-group-button {
    min-height: 20px;
  }

  .asset-add-button {
    width: 20px;
    min-height: 20px;
  }

  .asset-row {
    min-height: 22px;
  }

  .asset-row .object-select {
    height: 22px;
  }

  .asset-row .object-eye-button {
    height: 22px;
  }

  .workbench-width {
    margin-top: 2px;
    padding: 2px 6px;
  }

  .width-range {
    height: 13px;
    margin-top: 1px;
  }

  .width-note {
    font-size: 8px;
  }

  .object-footnote {
    display: none;
  }
}
</style>

<style>
.object-context-menu {
  position: fixed;
  z-index: 80;
  display: flex;
  flex-direction: column;
  min-width: 204px;
  padding: 4px;
  border: 1px solid var(--color-border-strong);
  border-radius: 2px;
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

.context-item:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: -2px;
}

.context-item--danger {
  color: var(--color-danger);
}

.context-item:disabled {
  color: var(--color-text-disabled);
  cursor: not-allowed;
}

/* 机械臂选择器：Teleport 到 body 并锚定在 R-01 行附近。 */
.robot-picker {
  position: fixed;
  z-index: 90;
  display: flex;
  flex-direction: column;
  max-width: calc(100vw - 16px);
  padding: 8px;
  border: 1px solid var(--color-border-strong);
  border-radius: 2px;
  background: var(--color-surface-raised);
  box-shadow: var(--hud-shadow);
  color: var(--color-text-primary);
}

.robot-picker-head {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 5px;
}

.robot-picker-title {
  display: flex;
  flex-direction: column;
  gap: 2px;
  min-width: 0;
}

.robot-picker-eyebrow {
  color: var(--color-accent);
  font-family: var(--font-mono);
  font-size: 8px;
  letter-spacing: 0.12em;
}

.robot-picker-title strong {
  font-size: 12px;
  font-weight: 650;
  letter-spacing: 0.02em;
}

.robot-picker-current-tag {
  flex: none;
  padding: 2px 5px;
  border: 1px solid var(--color-accent-border);
  background: var(--color-accent-subtle);
  color: var(--color-accent);
  font-family: var(--font-mono);
  font-size: 8px;
  line-height: 1.3;
  letter-spacing: 0.03em;
  white-space: nowrap;
}

.robot-picker-note {
  margin: 0 0 6px;
  padding-bottom: 6px;
  border-bottom: 1px solid var(--color-border-subtle);
  color: var(--color-text-tertiary);
  font-size: 9.5px;
  line-height: 1.45;
}

.robot-option-list {
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.robot-option {
  display: flex;
  flex-direction: column;
  gap: 2px;
  padding: 6px 8px;
  border: 1px solid transparent;
  border-radius: 1px;
  background: transparent;
  color: var(--color-text-secondary);
  font-family: inherit;
  text-align: left;
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease;
}

.robot-option:hover {
  border-color: var(--color-border-subtle);
  background: var(--color-surface-hover);
}

.robot-option.is-current {
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
}

.robot-option:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: -2px;
}

.robot-option-main {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 0;
}

.robot-option-name {
  color: var(--color-text-primary);
  font-size: 11.5px;
  font-weight: 650;
  letter-spacing: 0.02em;
  white-space: nowrap;
}

.robot-option-spec {
  color: var(--color-accent);
  font-family: var(--font-mono);
  font-size: 8.5px;
  letter-spacing: 0.02em;
  white-space: nowrap;
}

.robot-option-check {
  margin-left: auto;
  color: var(--color-accent);
}

.robot-option-tagline {
  color: var(--color-text-tertiary);
  font-size: 9.5px;
  line-height: 1.4;
}

.robot-option.is-current .robot-option-tagline {
  color: var(--color-text-secondary);
}

@media (max-width: 1024px) {
  .robot-option {
    padding: 8px 9px;
  }

  .context-item {
    min-height: 36px;
  }
}
</style>
