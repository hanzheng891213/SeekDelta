<script lang="ts">
/** 舞台右键菜单所指向的可操作对象；x / y 为右键时的视口坐标（clientX / clientY）。 */
export interface StageContextMenuTarget {
  id: string
  code: string
  name: string
  kind: 'asset' | 'conveyor'
  x: number
  y: number
}
</script>

<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { useI18n } from '../i18n/messages'
import UiIcon from './UiIcon.vue'

const props = defineProps<{
  menu: StageContextMenuTarget | null
}>()

const emit = defineEmits<{
  (event: 'rotate', id: string): void
  (event: 'delete', id: string): void
  (event: 'close'): void
}>()

const { t } = useI18n()

/** 菜单与视口边缘的最小间距（px）。 */
const EDGE_GAP = 8
/** 挂载前用于首次夹取的估算值；挂载后按真实尺寸再次夹取。 */
const ESTIMATED_WIDTH = 224
const ESTIMATED_HEADER = 34
const ESTIMATED_ITEM = 34
const ESTIMATED_SEPARATOR = 9
const ESTIMATED_FOOTER = 26
const ESTIMATED_PADDING = 10

const menuRef = ref<HTMLDivElement | null>(null)
const position = ref({ left: 0, top: 0 })

/** 用于丢弃过期的异步夹取（菜单在 nextTick 之前已被关闭或重新打开）。 */
let syncToken = 0
let previousFocus: HTMLElement | null = null

const canDelete = computed(() => props.menu?.kind === 'asset')
const menuAria = computed(() => {
  const current = props.menu
  return current ? t('stage.contextMenuAria', { code: current.code, name: current.name }) : ''
})

function clampToViewport(x: number, y: number, width: number, height: number): { left: number; top: number } {
  const maxLeft = Math.max(EDGE_GAP, window.innerWidth - width - EDGE_GAP)
  const maxTop = Math.max(EDGE_GAP, window.innerHeight - height - EDGE_GAP)
  return {
    left: Math.max(EDGE_GAP, Math.min(maxLeft, x)),
    top: Math.max(EDGE_GAP, Math.min(maxTop, y)),
  }
}

function estimateHeight(kind: StageContextMenuTarget['kind']): number {
  const itemCount = kind === 'asset' ? 2 : 1
  const separator = kind === 'asset' ? ESTIMATED_SEPARATOR : 0
  return ESTIMATED_PADDING + ESTIMATED_HEADER + separator + itemCount * ESTIMATED_ITEM + ESTIMATED_FOOTER
}

function getItems(): HTMLButtonElement[] {
  const root = menuRef.value
  if (!root) return []
  return Array.from(root.querySelectorAll<HTMLButtonElement>('[role="menuitem"]:not(:disabled)'))
}

function focusItemAt(index: number): void {
  const items = getItems()
  if (items.length === 0) return
  const normalized = ((index % items.length) + items.length) % items.length
  items[normalized]?.focus({ preventScroll: true })
}

function moveFocus(step: number | 'first' | 'last'): void {
  const items = getItems()
  if (items.length === 0) return
  const active = document.activeElement
  const currentIndex = active instanceof HTMLButtonElement ? items.indexOf(active) : -1
  if (step === 'first') {
    focusItemAt(0)
    return
  }
  if (step === 'last') {
    focusItemAt(items.length - 1)
    return
  }
  if (currentIndex < 0) {
    focusItemAt(step > 0 ? 0 : items.length - 1)
    return
  }
  focusItemAt(currentIndex + step)
}

function restoreFocus(target: HTMLElement | null): void {
  if (!target || !target.isConnected || target === document.body) return
  void nextTick(() => {
    if (target.isConnected && !props.menu) target.focus({ preventScroll: true })
  })
}

/** 先按估算尺寸夹取并上屏，再按真实渲染尺寸校正；最后把焦点交给首个条目。 */
async function syncMenu(target: StageContextMenuTarget, token: number): Promise<void> {
  position.value = clampToViewport(target.x, target.y, ESTIMATED_WIDTH, estimateHeight(target.kind))
  await nextTick()
  if (token !== syncToken || props.menu !== target || !menuRef.value) return
  const rect = menuRef.value.getBoundingClientRect()
  position.value = clampToViewport(target.x, target.y, rect.width, rect.height)
  focusItemAt(0)
}

function close(restorePreviousFocus = false): void {
  if (!props.menu) return
  syncToken += 1
  const focusTarget = previousFocus
  previousFocus = null
  emit('close')
  if (restorePreviousFocus) restoreFocus(focusTarget)
}

/** 点击条目：先派发动作，再请求关闭；父组件可在动作处理器里直接执行旋转 / 删除。 */
function choose(action: 'rotate' | 'delete'): void {
  const current = props.menu
  if (!current) return
  if (action === 'delete' && current.kind !== 'asset') return
  syncToken += 1
  const focusTarget = previousFocus
  previousFocus = null
  if (action === 'rotate') emit('rotate', current.id)
  else emit('delete', current.id)
  emit('close')
  restoreFocus(focusTarget)
}

/* ------------------------------------------------------------ window listeners */

function onWindowPointerDown(event: PointerEvent): void {
  if (!props.menu) return
  const root = menuRef.value
  if (root && event.target instanceof Node && root.contains(event.target)) return
  close(false)
}

function onWindowKeyDown(event: KeyboardEvent): void {
  if (!props.menu || event.isComposing) return
  if (event.key === 'Escape') {
    event.preventDefault()
    event.stopPropagation()
    close(true)
    return
  }
  if (event.key === 'Tab') {
    // 菜单不参与 Tab 顺序：失焦即关闭，让默认 Tab 导航继续。
    close(false)
    return
  }
  if (event.key === 'ArrowDown' || event.key === 'ArrowUp') {
    event.preventDefault()
    event.stopPropagation()
    moveFocus(event.key === 'ArrowDown' ? 1 : -1)
    return
  }
  if (event.key === 'Home' || event.key === 'End') {
    event.preventDefault()
    event.stopPropagation()
    moveFocus(event.key === 'Home' ? 'first' : 'last')
    return
  }
  if (event.key === 'ArrowLeft' || event.key === 'ArrowRight') {
    // 菜单打开时不要让舞台的全局方向键旋转快捷键同时触发。
    event.preventDefault()
    event.stopPropagation()
  }
}

function onWindowScroll(): void {
  if (props.menu) close(false)
}

function onWindowResize(): void {
  if (props.menu) close(false)
}

function onWindowBlur(): void {
  if (props.menu) close(false)
}

watch(
  () => props.menu,
  (next, prev) => {
    const token = ++syncToken
    if (!next) {
      previousFocus = null
      return
    }
    if (!prev) {
      previousFocus = document.activeElement instanceof HTMLElement ? document.activeElement : null
    }
    void syncMenu(next, token)
  },
  { flush: 'post' },
)

onMounted(() => {
  window.addEventListener('pointerdown', onWindowPointerDown, true)
  window.addEventListener('keydown', onWindowKeyDown, true)
  window.addEventListener('scroll', onWindowScroll, true)
  window.addEventListener('resize', onWindowResize)
  window.addEventListener('blur', onWindowBlur)
  const initial = props.menu
  if (initial) {
    previousFocus = document.activeElement instanceof HTMLElement ? document.activeElement : null
    void syncMenu(initial, ++syncToken)
  }
})

onBeforeUnmount(() => {
  window.removeEventListener('pointerdown', onWindowPointerDown, true)
  window.removeEventListener('keydown', onWindowKeyDown, true)
  window.removeEventListener('scroll', onWindowScroll, true)
  window.removeEventListener('resize', onWindowResize)
  window.removeEventListener('blur', onWindowBlur)
})
</script>

<template>
  <Teleport to="body">
    <div
      v-if="menu"
      ref="menuRef"
      class="stage-context-menu"
      role="menu"
      aria-orientation="vertical"
      :aria-label="menuAria"
      :title="t('stage.contextCloseTitle')"
      :data-object-id="menu.id"
      :data-object-kind="menu.kind"
      data-testid="stage-context-menu"
      :style="{ left: `${position.left}px`, top: `${position.top}px` }"
      @contextmenu.prevent
    >
      <div class="stage-context-head" role="presentation">
        <span class="stage-context-code">{{ menu.code }}</span>
        <span class="stage-context-name">{{ menu.name }}</span>
      </div>
      <button
        type="button"
        role="menuitem"
        class="stage-context-item"
        data-testid="stage-context-rotate"
        :aria-label="t('stage.contextRotateAria', { name: menu.name })"
        :title="t('stage.contextRotateTitle')"
        @click="choose('rotate')"
      >
        <UiIcon name="rotateLeft" :size="13" />
        <span>{{ t('stage.contextRotate') }}</span>
      </button>
      <template v-if="canDelete">
        <div class="stage-context-separator" role="separator" aria-hidden="true"></div>
        <button
          type="button"
          role="menuitem"
          class="stage-context-item stage-context-item--danger"
          data-testid="stage-context-delete"
          :aria-label="t('stage.contextDeleteAria', { name: menu.name })"
          :title="t('stage.contextDeleteTitle')"
          @click="choose('delete')"
        >
          <UiIcon name="trash" :size="13" />
          <span>{{ t('stage.contextDelete') }}</span>
        </button>
      </template>
      <div class="stage-context-foot" role="presentation" aria-hidden="true">
        <span class="stage-context-hint">{{ t('stage.contextHint') }}</span>
      </div>
    </div>
  </Teleport>
</template>
