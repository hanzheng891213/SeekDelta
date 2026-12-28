<script setup lang="ts">
import { ref } from 'vue'
import type { ProjectPackageIssue } from '../domain/projectPackage'
import { useI18n } from '../i18n/messages'

const props = defineProps<{
  issues: readonly ProjectPackageIssue[]
  draftAvailable: boolean
}>()

const emit = defineEmits<{
  (event: 'export'): void
  (event: 'import', text: string): void
  (event: 'save-draft'): void
  (event: 'restore-draft'): void
}>()

const { t } = useI18n()

const dialog = ref<HTMLDialogElement>()
const pendingImport = ref<string | null>(null)

function requestReplacement(text: string | null) {
  pendingImport.value = text
  dialog.value?.showModal()
}

function confirmReplacement() {
  if (pendingImport.value === null) emit('restore-draft')
  else emit('import', pendingImport.value)
  dialog.value?.close()
}

async function onFileChange(event: Event): Promise<void> {
  const input = event.target as HTMLInputElement
  const file = input.files?.[0]
  if (!file) return
  try {
    const text = await file.text()
    requestReplacement(text)
  } finally {
    input.value = ''
  }
}
</script>

<template>
  <section class="pkg-panel data-panel" data-testid="project-package-panel" aria-labelledby="project-package-heading">
    <dialog ref="dialog" class="pkg-dialog" aria-labelledby="replace-title" @close="pendingImport = null">
      <h2 id="replace-title">{{ t('pkg.replace') }}</h2>
      <p>{{ t('pkg.replaceHint') }}</p>
      <div class="pkg-actions">
        <button class="pkg-btn" type="button" autofocus @click="dialog?.close()">{{ t('pkg.cancel') }}</button>
        <button class="pkg-btn confirm" type="button" data-testid="confirm-replacement" @click="confirmReplacement">
          {{ t(pendingImport === null ? 'pkg.restoreDraft' : 'pkg.import') }}
        </button>
      </div>
    </dialog>
    <header class="pkg-heading">
      <div>
        <span class="eyebrow">V2.0-6 · PROJECT PACKAGE</span>
        <h2 id="project-package-heading">{{ t('pkg.heading') }}</h2>
      </div>
    </header>
    <p class="pkg-note">{{ t('pkg.note') }}</p>
    <div class="pkg-actions">
      <button type="button" class="pkg-btn" data-testid="project-export" @click="emit('export')">
        {{ t('pkg.export') }}
      </button>
      <label class="pkg-file">
        <span>{{ t('pkg.import') }}</span>
        <input type="file" accept=".json,application/json" data-testid="project-import-file" @change="onFileChange" />
      </label>
    </div>
    <div class="pkg-actions">
      <button type="button" class="pkg-btn" data-testid="project-save-draft" @click="emit('save-draft')">
        {{ t('pkg.saveDraft') }}
      </button>
      <button
        type="button"
        class="pkg-btn"
        data-testid="project-restore-draft"
        :disabled="!props.draftAvailable"
        @click="requestReplacement(null)"
      >
        {{ t('pkg.restoreDraft') }}
      </button>
      <span class="pkg-file" data-testid="project-draft-state">{{ props.draftAvailable ? t('pkg.draftAvailable') : t('pkg.draftEmpty') }}</span>
    </div>
    <ul v-if="issues.length" class="pkg-issues" data-testid="project-package-issues">
      <li v-for="(issue, index) in issues" :key="`${issue.path}-${index}`">
        <code>{{ issue.path }}</code> · {{ issue.message }}
      </li>
    </ul>
    <p class="pkg-note">{{ t('pkg.permissionNote') }}</p>
  </section>
</template>

<style scoped>
.pkg-panel {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 9px 10px 10px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
}

.pkg-heading h2 {
  margin: 3px 0 0;
  font-size: 13px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.pkg-note {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.pkg-actions {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 6px;
}

.pkg-btn {
  min-height: 24px;
  padding: 3px 8px;
  border: 1px solid var(--color-border-strong);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-size: 9.5px;
  cursor: pointer;
}

.pkg-btn:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.pkg-file {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  font-size: 8.5px;
  color: var(--color-text-secondary);
}

.pkg-file input {
  max-width: 160px;
  font-size: 8px;
  color: var(--color-text-secondary);
}

.pkg-issues {
  margin: 0;
  padding: 4px 5px 4px 18px;
  border-left: 2px solid var(--color-danger);
  background: var(--color-surface);
  font-size: 8px;
  line-height: 1.5;
  color: var(--color-danger);
  overflow-wrap: anywhere;
}

.pkg-issues code {
  font-family: var(--font-mono);
}
.pkg-dialog {
  width: min(380px, 88vw);
  margin: auto;
  padding: 20px;
  border: 1px solid var(--color-border-default);
  background: var(--color-surface-raised);
  color: var(--color-text-primary);
}
.pkg-dialog::backdrop { background: color-mix(in srgb, var(--color-canvas) 70%, transparent); }
.pkg-dialog p { line-height: 1.7; margin: 12px 0 18px; }
.pkg-dialog .pkg-actions { justify-content: flex-end; }
.pkg-dialog .pkg-btn { min-height: 32px; }
.pkg-dialog .confirm { color: var(--color-warning); border-color: var(--color-warning-border); }
</style>
