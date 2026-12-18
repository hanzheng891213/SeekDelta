<script setup lang="ts">
import type { ThemeName } from '../rendering/palette'
import UiIcon from './UiIcon.vue'

defineProps<{
  theme: ThemeName
  cellId: string
}>()

const emit = defineEmits<{
  (event: 'update:theme', theme: ThemeName): void
}>()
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
        <span class="project-title">六自由度机械臂运动学仿真平台</span>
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
      <div class="theme-switch" role="group" aria-label="界面配色方案">
        <button
          type="button"
          class="theme-button"
          :aria-pressed="theme === 'blueprint'"
          title="深色蓝图主题"
          @click="emit('update:theme', 'blueprint')"
        >
          <UiIcon name="moon" :size="13" />
          <span>蓝图</span>
        </button>
        <button
          type="button"
          class="theme-button"
          :aria-pressed="theme === 'paper'"
          title="浅色实验纸主题"
          @click="emit('update:theme', 'paper')"
        >
          <UiIcon name="sun" :size="13" />
          <span>纸面</span>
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
  gap: 18px;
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

.theme-switch {
  display: flex;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
  padding: 2px;
  gap: 2px;
}

.theme-button {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 24px;
  padding: 0 8px;
  border: 1px solid transparent;
  background: transparent;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 10px;
  letter-spacing: 0.03em;
  cursor: pointer;
  transition: background 140ms ease, color 140ms ease, border-color 140ms ease;
}

.theme-button:hover {
  color: var(--color-text-primary);
  background: var(--color-surface-hover);
}

.theme-button[aria-pressed='true'] {
  color: var(--color-accent);
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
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
</style>
