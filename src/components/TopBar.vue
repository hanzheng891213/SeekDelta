<script setup lang="ts">
import { computed } from 'vue'
import { AXIS_6R, type RobotDefinition } from '../domain/robot'
import { useI18n } from '../i18n/messages'
import type { ThemeName } from '../rendering/palette'
import UiIcon from './UiIcon.vue'

type RobotWithCatalog = RobotDefinition & { shortName?: string; dof?: number }

const props = withDefaults(
  defineProps<{
    theme: ThemeName
    cellId: string
    robot?: RobotDefinition
  }>(),
  { robot: undefined },
)

const emit = defineEmits<{
  (event: 'update:theme', theme: ThemeName): void
}>()

const { t, locale, setLocale } = useI18n()

const robot = computed<RobotWithCatalog>(() => (props.robot ?? AXIS_6R) as RobotWithCatalog)
const brandName = computed(() => robot.value.shortName?.trim() || robot.value.name || 'ROBOT')
const robotDof = computed(() => robot.value.dof ?? robot.value.joints.length)

/** 品牌名按短横线拆成两段，保留原始字符拼回后与 robot.shortName 完全一致。 */
const brandParts = computed(() => {
  const raw = brandName.value
  const index = raw.indexOf('-')
  if (index <= 0 || index === raw.length - 1) return { head: raw, separator: '', tail: '' }
  return { head: raw.slice(0, index), separator: raw.charAt(index), tail: raw.slice(index + 1) }
})

const nextTheme = computed<ThemeName>(() => (props.theme === 'paper' ? 'blueprint' : 'paper'))
const themeAction = computed(() => (nextTheme.value === 'paper' ? t('topbar.themeToPaper') : t('topbar.themeToBlueprint')))

function toggleTheme(): void {
  emit('update:theme', nextTheme.value)
}
</script>

<template>
  <header class="topbar">
    <div class="brand">
      <svg class="brand-mark" viewBox="0 0 34 34" aria-hidden="true">
        <path d="M17 2.5 29.6 9.7v14.6L17 31.5 4.4 24.3V9.7L17 2.5Z" fill="none" stroke="currentColor" stroke-width="1.3" />
        <path d="M17 9.2v15.6M17 24.8 9.3 18M17 24.8l7.7-6.8" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="square" />
        <rect x="15.7" y="8.2" width="2.6" height="2.6" fill="currentColor" />
        <rect x="8.1" y="17.6" width="2.4" height="2.4" fill="currentColor" />
        <rect x="23.5" y="17.6" width="2.4" height="2.4" fill="currentColor" />
      </svg>
      <div class="brand-copy">
        <div class="brand-name" data-testid="robot-brand">{{ brandParts.head }}<span v-if="brandParts.separator" class="brand-sep">{{ brandParts.separator }}</span>{{ brandParts.tail }}</div>
        <div class="brand-sub">KINEMATIC WORKBENCH</div>
      </div>
      <div class="topbar-rule" aria-hidden="true"></div>
      <div class="project-copy">
        <span class="project-title">{{ t('topbar.projectTitle') }}</span>
        <span class="project-version">REV 0.1.0 / FIRST LIGHT</span>
      </div>
    </div>

    <div class="topbar-meta">
      <div class="meta-cell">
        <span class="meta-label">SOLVER</span>
        <span class="meta-value">DLS · {{ robotDof }} DOF</span>
      </div>
      <div class="meta-cell meta-cell--wide">
        <span class="meta-label">CELL</span>
        <span class="meta-value">{{ cellId }} / PICK &amp; PLACE</span>
      </div>

      <div class="topbar-controls">
        <div class="lang-switch" role="group" :aria-label="t('topbar.language')">
          <button
            type="button"
            class="lang-button"
            :aria-pressed="locale === 'zh'"
            :title="t('topbar.langZhTitle')"
            lang="zh-CN"
            data-testid="lang-zh"
            @click="setLocale('zh')"
          >
            中
          </button>
          <button
            type="button"
            class="lang-button"
            :aria-pressed="locale === 'en'"
            :title="t('topbar.langEnTitle')"
            lang="en"
            data-testid="lang-en"
            @click="setLocale('en')"
          >
            EN
          </button>
        </div>

        <button
          type="button"
          class="theme-switch"
          :class="theme === 'paper' ? 'is-paper' : 'is-blueprint'"
          role="switch"
          :aria-checked="theme === 'paper'"
          :aria-label="themeAction"
          :title="themeAction"
          data-testid="theme-switch"
          @click="toggleTheme"
        >
          <UiIcon class="theme-switch-icon" :name="theme === 'paper' ? 'sun' : 'moon'" :size="16" />
        </button>
      </div>
    </div>
  </header>
</template>

<style scoped>
.topbar {
  position: relative;
  z-index: 5;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 18px;
  height: 54px;
  padding: 0 18px;
  background:
    repeating-radial-gradient(
      ellipse 130% 260% at 92% -60%,
      transparent 0 15px,
      color-mix(in srgb, var(--color-accent) 7%, transparent) 15px 16px,
      transparent 16px 29px
    ),
    var(--topbar-bg);
  color: var(--topbar-fg);
  border-bottom: 1px solid var(--color-border-subtle);
}

.topbar::after {
  content: '';
  position: absolute;
  left: 0;
  bottom: -1px;
  width: 76px;
  height: 1px;
  background: var(--color-accent);
  opacity: 0.8;
}

.brand {
  display: flex;
  align-items: center;
  min-width: 0;
}

.brand-mark {
  width: 29px;
  height: 29px;
  color: var(--color-accent);
  margin-right: 11px;
  flex: none;
}

.brand-copy {
  display: flex;
  flex-direction: column;
  gap: 2px;
  flex: none;
}

.brand-name {
  font-family: var(--font-mono);
  font-size: 15px;
  line-height: 1;
  font-weight: 700;
  letter-spacing: 0.1em;
  color: var(--color-text-primary);
  white-space: nowrap;
}

.brand-sep {
  color: var(--color-accent);
}

.brand-sub {
  font-family: var(--font-mono);
  font-size: 8px;
  line-height: 1;
  letter-spacing: 0.16em;
  color: var(--color-text-tertiary);
}

.topbar-rule {
  width: 1px;
  height: 25px;
  margin: 0 15px;
  background: var(--color-border-subtle);
  flex: none;
}

.project-copy {
  display: flex;
  flex-direction: column;
  gap: 2px;
  min-width: 0;
}

.project-title {
  font-size: 12px;
  line-height: 1.2;
  font-weight: 500;
  letter-spacing: 0.03em;
  color: var(--color-text-secondary);
  white-space: nowrap;
}

.project-version {
  font-family: var(--font-mono);
  font-size: 8.5px;
  line-height: 1;
  letter-spacing: 0.09em;
  color: var(--color-text-tertiary);
}

.topbar-meta {
  display: flex;
  align-items: center;
  gap: 16px;
  flex: none;
}

.meta-cell {
  display: flex;
  flex-direction: column;
  gap: 3px;
  padding-left: 12px;
  border-left: 1px solid var(--color-border-subtle);
}

.meta-label {
  font-family: var(--font-mono);
  font-size: 8px;
  line-height: 1;
  letter-spacing: 0.13em;
  color: var(--color-text-tertiary);
}

.meta-value {
  font-family: var(--font-mono);
  font-size: 10px;
  line-height: 1.15;
  letter-spacing: 0.02em;
  color: var(--color-text-secondary);
  white-space: nowrap;
}

.topbar-controls {
  display: flex;
  align-items: center;
  gap: 8px;
  flex: none;
}

/* 语言分段开关：极简两格，当前项用强调底与描边表示，不做滑动动画。 */
.lang-switch {
  display: grid;
  grid-template-columns: repeat(2, 29px);
  gap: 2px;
  height: 34px;
  padding: 2px;
  border: 1px solid var(--color-border-subtle);
  border-radius: 3px;
  background: var(--color-surface-sunken);
}

.lang-button {
  display: grid;
  place-items: center;
  width: 29px;
  height: 100%;
  padding: 0;
  border: 1px solid transparent;
  border-radius: 2px;
  background: transparent;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 600;
  letter-spacing: 0.04em;
  cursor: pointer;
  transition:
    color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    background-color var(--motion-fast) ease;
}

.lang-button:hover {
  color: var(--color-text-primary);
}

.lang-button[aria-pressed='true'] {
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
  color: var(--color-accent);
}

/* 极简主题按钮：34 px 方形，日 / 月图标 + 等高线径向纹理，禁用复杂拨块与回弹动画。 */
.theme-switch {
  position: relative;
  display: inline-grid;
  place-items: center;
  flex: none;
  width: 34px;
  height: 34px;
  padding: 0;
  overflow: hidden;
  border: 1px solid var(--color-border-default);
  border-radius: 3px;
  background: var(--color-surface-sunken);
  color: var(--color-accent);
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    color var(--motion-fast) ease;
}

.theme-switch::before {
  content: '';
  position: absolute;
  inset: 0;
  background:
    repeating-radial-gradient(
      circle at 82% 18%,
      transparent 0 4px,
      color-mix(in srgb, var(--color-accent) 26%, transparent) 4px 5px,
      transparent 5px 8px
    ),
    repeating-radial-gradient(
      circle at 14% 86%,
      transparent 0 5px,
      color-mix(in srgb, var(--color-accent) 18%, transparent) 5px 6px,
      transparent 6px 9px
    );
  pointer-events: none;
}

.theme-switch:hover {
  border-color: var(--color-accent-border);
  background: var(--color-surface-hover);
}

.theme-switch:active {
  background: var(--color-surface-active);
}

.theme-switch[aria-checked='true'] {
  border-color: var(--color-accent-border);
}

.theme-switch-icon {
  position: relative;
  z-index: 1;
}

.lang-button:focus-visible,
.theme-switch:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
}

@media (max-width: 1280px) {
  .meta-cell--wide,
  .project-version {
    display: none;
  }

  .project-copy {
    gap: 0;
  }

  .topbar-meta {
    gap: 12px;
  }
}

@media (max-width: 1060px) {
  .project-copy,
  .topbar-rule {
    display: none;
  }
}

@media (max-width: 1024px) {
  .topbar {
    flex-wrap: wrap;
    gap: 7px 10px;
    height: auto;
    min-height: 54px;
    padding: 8px 12px;
  }

  .brand {
    flex: 0 1 auto;
  }

  .brand-mark {
    width: 26px;
    height: 26px;
    margin-right: 8px;
  }

  .brand-sub {
    display: none;
  }

  .topbar-meta {
    flex: 1 1 auto;
    flex-wrap: wrap;
    justify-content: flex-end;
    gap: 6px 8px;
  }

  .meta-cell {
    display: none;
  }

  .topbar-controls {
    flex-wrap: wrap;
    justify-content: flex-end;
    gap: 6px;
  }
}

@media (max-width: 480px) {
  .brand-name {
    font-size: 13px;
    letter-spacing: 0.06em;
  }

  .lang-switch {
    grid-template-columns: repeat(2, 26px);
    height: 32px;
  }

  .lang-button {
    width: 26px;
  }
}
</style>
