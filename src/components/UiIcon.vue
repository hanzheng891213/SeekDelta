<script setup lang="ts">
import { computed } from 'vue'

type IconName =
  | 'play'
  | 'pause'
  | 'reset'
  | 'eye'
  | 'eyeOff'
  | 'moon'
  | 'sun'
  | 'target'
  | 'route'
  | 'axes'
  | 'check'
  | 'warn'
  | 'info'
  | 'plus'
  | 'trash'
  | 'rotateLeft'
  | 'rotateRight'
  | 'lock'
  | 'unlock'
  | 'chevronDown'
  | 'chevronRight'
  | 'log'
  | 'download'
  | 'close'

const props = withDefaults(defineProps<{ name: IconName; size?: number }>(), { size: 16 })

const ICONS: Record<IconName, { path: string; filled?: boolean }> = {
  play: { path: 'M8 5.3 19 12 8 18.7Z', filled: true },
  pause: { path: 'M7 5h3.4v14H7zM13.6 5H17v14h-3.4z', filled: true },
  reset: { path: 'M4 10a8 8 0 1 1 2.1 6.4M4 5v5h5' },
  eye: { path: 'M2.5 12s3.6-6.5 9.5-6.5S21.5 12 21.5 12s-3.6 6.5-9.5 6.5S2.5 12 2.5 12Z M12 9.2a2.8 2.8 0 1 0 0 5.6 2.8 2.8 0 0 0 0-5.6Z' },
  eyeOff: { path: 'M4 4l16 16 M9.6 6.1A9.7 9.7 0 0 1 12 5.5c5.9 0 9.5 6.5 9.5 6.5a17 17 0 0 1-2.4 3.4 M6.2 7.5A17 17 0 0 0 2.5 12s3.6 6.5 9.5 6.5c1.2 0 2.3-.2 3.3-.6 M10.1 10.1a2.8 2.8 0 0 0 3.8 3.8' },
  moon: { path: 'M20.5 14.3A8.6 8.6 0 0 1 9.7 3.5 8.6 8.6 0 1 0 20.5 14.3Z' },
  sun: { path: 'M12 8a4 4 0 1 0 0 8 4 4 0 0 0 0-8Z M12 2v2.5M12 19.5V22M4.9 4.9l1.8 1.8M17.3 17.3l1.8 1.8M2 12h2.5M19.5 12H22M4.9 19.1l1.8-1.8M17.3 6.7l1.8-1.8' },
  target: { path: 'M12 2v4M12 18v4M2 12h4M18 12h4 M12 7a5 5 0 1 0 0 10 5 5 0 0 0 0-10Z M12 10.5a1.5 1.5 0 1 0 0 3 1.5 1.5 0 0 0 0-3Z' },
  route: { path: 'M4 18.5c4.8 0 3.3-12 8.3-12 2.8 0 4.1 1.8 6.2 4.1 M3 18.5h2 M17 9h2 M12 19.5h5' },
  axes: { path: 'M5 19V4 M5 19h14 M5 19l-2.2 2.2 M5 4l-2 2 M5 4l2 2 M19 19l2 2 M19 19l2-2 M13 15l6-4' },
  check: { path: 'M4.5 12.5 9 17l10.5-11' },
  warn: { path: 'M12 3.5 22 20H2L12 3.5Z M12 9v5 M12 17h.01' },
  info: { path: 'M12 21a9 9 0 1 0 0-18 9 9 0 0 0 0 18Z M12 10.5V17 M12 7.2h.01' },
  plus: { path: 'M12 5v14M5 12h14' },
  trash: { path: 'M4.5 7h15 M9.2 7V4.5h5.6V7 M6.7 7l.8 12.2h9l.8-12.2 M10 10.5v5.5 M14 10.5v5.5' },
  rotateLeft: { path: 'M5 10a7.5 7.5 0 1 1 1.4 6.8 M5 5v5h5 M12 8.5l-3 3.5 3 3.5 M9 12h7' },
  rotateRight: { path: 'M19 10a7.5 7.5 0 1 0-1.4 6.8 M19 5v5h-5 M12 8.5l3 3.5-3 3.5 M15 12H8' },
  lock: { path: 'M7.5 10.5V8a4.5 4.5 0 0 1 9 0v2.5 M5.5 10.5h13v9.5h-13z M12 14.2v2.6' },
  unlock: { path: 'M7.5 10.5V8a4.5 4.5 0 0 1 8.6-2 M5.5 10.5h13v9.5h-13z M12 14.2v2.6' },
  chevronDown: { path: 'M6 9.5 12 15.5 18 9.5' },
  chevronRight: { path: 'M9 5.5 15.5 12 9 18.5' },
  log: { path: 'M6.5 4.5h11v15h-11z M9.5 8.5h5M9.5 12h5M9.5 15.5h3' },
  download: { path: 'M12 4v10.5 M7.5 10.5 12 15l4.5-4.5 M5 19.5h14' },
  close: { path: 'M6 6l12 12M18 6 6 18' },
}

const icon = computed(() => ICONS[props.name])
</script>

<template>
  <svg
    class="ui-icon"
    :width="size"
    :height="size"
    viewBox="0 0 24 24"
    aria-hidden="true"
    focusable="false"
    :fill="icon.filled ? 'currentColor' : 'none'"
    :stroke="icon.filled ? 'none' : 'currentColor'"
    stroke-width="1.7"
    stroke-linecap="round"
    stroke-linejoin="round"
  >
    <path :d="icon.path" />
  </svg>
</template>

<style scoped>
.ui-icon {
  display: block;
  flex: none;
}
</style>
