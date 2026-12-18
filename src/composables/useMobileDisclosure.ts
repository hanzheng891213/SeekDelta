import { onBeforeUnmount, onMounted, ref } from 'vue'

export const MOBILE_QUERY = '(max-width: 1024px)'

/**
 * 控制移动端面板的展开状态。
 * 宽屏始终展开；进入移动端断点时恢复为收起，避免横竖屏切换后留下意外展开的长面板。
 */
export function useMobileDisclosure() {
  const media = typeof window === 'undefined' ? null : window.matchMedia(MOBILE_QUERY)
  const isMobile = ref(media?.matches ?? false)
  const expanded = ref(!isMobile.value)

  function onChange(event: MediaQueryListEvent): void {
    isMobile.value = event.matches
    expanded.value = !event.matches
  }

  function toggle(): void {
    if (isMobile.value) expanded.value = !expanded.value
  }

  onMounted(() => {
    media?.addEventListener('change', onChange)
  })

  onBeforeUnmount(() => {
    media?.removeEventListener('change', onChange)
  })

  return { isMobile, expanded, toggle }
}
