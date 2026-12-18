<script setup lang="ts">
import { computed } from 'vue'
import { useI18n } from '../i18n/messages'
import type { ThemeName } from '../rendering/palette'
import UiIcon from './UiIcon.vue'

const props = defineProps<{
  theme: ThemeName
  cellId: string
}>()

const emit = defineEmits<{
  (event: 'update:theme', theme: ThemeName): void
}>()

const { t, locale, setLocale } = useI18n()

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
        <div class="brand-name">AXIS<span>·</span>6R</div>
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
        <span class="meta-value">DLS · 6 DOF</span>
      </div>
      <div class="meta-cell meta-cell--wide">
        <span class="meta-label">CELL</span>
        <span class="meta-value">{{ cellId }} / PICK &amp; PLACE</span>
      </div>

      <div class="topbar-controls">
        <div class="lang-switch" :class="locale === 'en' ? 'is-en' : 'is-zh'" role="group" :aria-label="t('topbar.language')">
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
          role="switch"
          :aria-checked="theme === 'paper'"
          :aria-label="themeAction"
          :title="themeAction"
          :class="theme === 'paper' ? 'is-paper' : 'is-blueprint'"
          data-testid="theme-switch"
          @click="toggleTheme"
        >
          <span class="theme-switch-track" aria-hidden="true">
            <span class="theme-switch-mode theme-switch-mode--blueprint">
              <UiIcon name="moon" :size="14" />
            </span>
            <span class="theme-switch-mode theme-switch-mode--paper">
              <UiIcon name="sun" :size="14" />
            </span>
            <span class="theme-switch-rail"></span>
            <span class="theme-switch-thumb">
              <span :key="theme" class="theme-switch-cap">
                <span class="theme-switch-ribs"></span>
                <span class="theme-switch-glyph">
                  <UiIcon :name="theme === 'paper' ? 'sun' : 'moon'" :size="14" />
                </span>
              </span>
            </span>
          </span>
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
  background: var(--topbar-bg);
  color: var(--topbar-fg);
  border-bottom: 1px solid var(--color-border-subtle);
}

.topbar::after {
  content: '';
  position: absolute;
  left: 0;
  right: 0;
  bottom: -1px;
  height: 1px;
  background: linear-gradient(90deg, var(--color-accent) 0, var(--color-accent) 76px, transparent 76px);
  opacity: 0.8;
  transform-origin: left center;
  animation: topbar-rule-in 520ms var(--ease-out) both;
}

@keyframes topbar-rule-in {
  from {
    opacity: 0;
    transform: scaleX(0.25);
  }
  to {
    opacity: 0.8;
    transform: scaleX(1);
  }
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
  transition: transform var(--motion-base) var(--ease-out);
}

.brand:hover .brand-mark {
  transform: rotate(8deg) scale(1.04);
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
  letter-spacing: 0.12em;
  color: var(--color-text-primary);
}

.brand-name span {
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
  gap: 10px;
  flex: none;
}

/* 语言分段开关：选中底板在两个字格之间平移，文字本身不位移。 */
.lang-switch {
  --lang-cell: 29px;
  position: relative;
  display: grid;
  grid-template-columns: repeat(2, var(--lang-cell));
  align-items: stretch;
  height: 34px;
  padding: 2px;
  overflow: hidden;
  border: 1px solid var(--color-border-subtle);
  border-radius: 2px;
  background: var(--color-surface-sunken);
  box-shadow: inset 0 1px 2px var(--color-surface-active);
}

.lang-switch::before {
  content: '';
  position: absolute;
  top: 2px;
  left: 2px;
  width: var(--lang-cell);
  height: calc(100% - 4px);
  border: 1px solid var(--color-accent-border);
  border-radius: 1px;
  background: var(--color-accent-subtle);
  transition:
    transform var(--motion-base) var(--ease-out),
    background-color var(--motion-base) ease;
}

.lang-switch.is-en::before {
  transform: translateX(var(--lang-cell));
}

.lang-button {
  position: relative;
  z-index: 1;
  display: grid;
  place-items: center;
  width: var(--lang-cell);
  height: 100%;
  padding: 0;
  border: 0;
  border-radius: 1px;
  background: transparent;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 600;
  letter-spacing: 0.04em;
  opacity: 0.78;
  cursor: pointer;
  transition:
    color var(--motion-fast) ease,
    opacity var(--motion-fast) ease,
    transform var(--motion-base) var(--ease-out);
}

.lang-button:hover {
  color: var(--color-text-primary);
  opacity: 1;
  transform: translateY(-1px);
}

.lang-button:active {
  transform: scale(0.94);
}

.lang-button[aria-pressed='true'] {
  color: var(--color-accent);
  opacity: 1;
}

.lang-button:focus-visible,
.theme-switch:focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
}

/* 单个方形机械滑块：拨块在两端之间滑动，方形拨块内部再做一次短促的止回回弹。 */
.theme-switch {
  --switch-thumb-width: 38px;
  --switch-travel: 54px;
  position: relative;
  flex: none;
  width: 100px;
  height: 38px;
  padding: 0;
  border: 1px solid var(--color-border-default);
  border-radius: 2px;
  background: linear-gradient(180deg, var(--color-surface-sunken), var(--color-surface));
  color: var(--color-text-tertiary);
  cursor: pointer;
  box-shadow:
    inset 0 1px 0 var(--color-border-subtle),
    inset 0 -2px 4px var(--color-surface-active),
    0 1px 0 var(--color-border-subtle);
  transition:
    transform var(--motion-base) var(--ease-out),
    border-color var(--motion-fast) ease,
    box-shadow var(--motion-base) ease,
    background-color var(--motion-base) ease;
}

.theme-switch:hover {
  border-color: var(--color-accent-border);
  background: var(--color-surface-hover);
  transform: translateY(-1px);
  box-shadow:
    inset 0 1px 0 var(--color-border-subtle),
    inset 0 -2px 4px var(--color-surface-active),
    0 5px 14px color-mix(in srgb, var(--color-accent) 18%, transparent);
}

.theme-switch:active {
  transform: translateY(0) scale(0.985);
}

.theme-switch-track {
  position: relative;
  display: flex;
  align-items: center;
  justify-content: space-between;
  width: 100%;
  height: 100%;
  padding: 0 9px;
  overflow: hidden;
  pointer-events: none;
}

.theme-switch-mode {
  position: relative;
  z-index: 0;
  opacity: 0.46;
  transition:
    opacity var(--motion-base) ease,
    transform var(--motion-base) var(--ease-out);
}

.theme-switch:hover .theme-switch-mode {
  opacity: 0.78;
}

.theme-switch:hover .theme-switch-mode--blueprint {
  transform: translateX(-1px);
}

.theme-switch:hover .theme-switch-mode--paper {
  transform: translateX(1px);
}

.theme-switch-rail {
  position: absolute;
  right: 10px;
  bottom: 5px;
  left: 10px;
  height: 2px;
  background: repeating-linear-gradient(
    90deg,
    var(--color-border-default) 0 1px,
    transparent 1px 5px
  );
  opacity: 0.62;
}

.theme-switch-thumb {
  position: absolute;
  top: 3px;
  left: 3px;
  z-index: 1;
  width: var(--switch-thumb-width);
  height: calc(100% - 6px);
  border: 1px solid var(--color-accent-border);
  border-radius: 1px;
  background: linear-gradient(180deg, var(--color-surface-raised) 0%, var(--color-surface-hover) 100%);
  color: var(--color-accent);
  box-shadow:
    inset 0 1px 0 color-mix(in srgb, var(--color-text-primary) 16%, transparent),
    inset 0 -2px 4px color-mix(in srgb, var(--color-on-accent) 32%, transparent),
    0 3px 8px color-mix(in srgb, var(--color-on-accent) 42%, transparent);
  transform: translateX(0);
  transition:
    transform 440ms cubic-bezier(0.22, 0.86, 0.24, 1.08),
    filter var(--motion-base) ease,
    box-shadow var(--motion-base) ease;
  will-change: transform;
}

.theme-switch:hover .theme-switch-thumb {
  filter: brightness(1.06) saturate(1.06);
  box-shadow:
    inset 0 1px 0 color-mix(in srgb, var(--color-text-primary) 18%, transparent),
    inset 0 -2px 4px color-mix(in srgb, var(--color-on-accent) 32%, transparent),
    0 5px 14px color-mix(in srgb, var(--color-accent) 32%, transparent);
}

.theme-switch.is-paper .theme-switch-thumb {
  transform: translateX(var(--switch-travel));
}

.theme-switch-cap {
  position: absolute;
  inset: 0;
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 0 7px 0 6px;
  animation: theme-detent 360ms var(--ease-spring) both;
}

.theme-switch-cap::after {
  content: '';
  position: absolute;
  right: 5px;
  bottom: 3px;
  left: 5px;
  height: 1px;
  background: var(--color-accent);
  opacity: 0.45;
}

@keyframes theme-detent {
  0% {
    opacity: 0.55;
    transform: scale(0.88) rotate(-2deg);
  }
  58% {
    opacity: 1;
    transform: scale(1.06) rotate(0.8deg);
  }
  100% {
    opacity: 1;
    transform: scale(1) rotate(0);
  }
}

.theme-switch-ribs {
  width: 10px;
  height: 14px;
  flex: none;
  background: repeating-linear-gradient(
    90deg,
    currentColor 0 1px,
    transparent 1px 3px
  );
  opacity: 0.6;
}

.theme-switch-glyph {
  display: grid;
  place-items: center;
  flex: none;
  margin-left: auto;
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

  .theme-switch {
    --switch-thumb-width: 34px;
    --switch-travel: 50px;
    width: 92px;
    height: 36px;
  }
}

@media (max-width: 480px) {
  .theme-switch {
    --switch-thumb-width: 32px;
    --switch-travel: 42px;
    width: 82px;
    height: 32px;
  }

  .lang-switch {
    --lang-cell: 26px;
    height: 32px;
  }
}
</style>
