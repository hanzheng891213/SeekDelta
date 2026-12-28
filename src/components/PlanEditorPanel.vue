<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import type { MotionPlanCommand } from '../domain/motionPlan'
import type { PlanCommandPatch, PlanEdit, PlanEditorState } from '../domain/motionPlanEditor'
import { planConnectionWarnings } from '../domain/motionPlanEditor'
import { useI18n } from '../i18n/messages'
import UiIcon from './UiIcon.vue'

const props = defineProps<{
  editor: PlanEditorState | null
  selectedId: string | null
  error: string | null
  issues: string[]
  canBegin: boolean
}>()

const emit = defineEmits<{
  (event: 'begin'): void
  (event: 'undo'): void
  (event: 'redo'): void
  (event: 'select', id: string | null): void
  (event: 'edit', edit: PlanEdit): void
  (event: 'close'): void
}>()

const { t } = useI18n()
const draftJson = ref('')
const jsonError = ref<string | null>(null)

const commands = computed<MotionPlanCommand[]>(() => props.editor?.plan.commands ?? [])
const selectedCommand = computed<MotionPlanCommand | null>(
  () => commands.value.find((command) => command.id === props.selectedId) ?? null,
)
const canUndo = computed(() => (props.editor?.undoStack.length ?? 0) > 0)
const canRedo = computed(() => (props.editor?.redoStack.length ?? 0) > 0)
const warnings = computed(() => (props.editor ? planConnectionWarnings(props.editor.plan) : []))

watch(
  () => [props.selectedId, props.editor?.plan] as const,
  () => {
    jsonError.value = null
    draftJson.value = selectedCommand.value ? JSON.stringify(selectedCommand.value, null, 2) : ''
  },
  { immediate: true },
)

function emitMove(command: MotionPlanCommand, direction: 'up' | 'down'): void {
  emit('edit', { type: 'move-command', id: command.id, direction })
}

function emitDuplicate(command: MotionPlanCommand): void {
  emit('edit', { type: 'duplicate-command', id: command.id })
}

function emitDelete(command: MotionPlanCommand): void {
  emit('edit', { type: 'delete-command', id: command.id })
}

function emitInsert(kind: MotionPlanCommand['kind']): void {
  emit('edit', { type: 'insert-command', index: commands.value.length, kind })
}

function applyJson(): void {
  const command = selectedCommand.value
  if (!command) return
  let parsed: unknown
  try {
    parsed = JSON.parse(draftJson.value)
  } catch (error) {
    jsonError.value = t('editor.jsonInvalid', { message: String((error as Error).message) })
    return
  }
  if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
    jsonError.value = t('editor.jsonInvalid', { message: 'root' })
    return
  }
  const record = parsed as Record<string, unknown>
  if (record.id !== command.id || (record.kind !== undefined && record.kind !== command.kind)) {
    jsonError.value = t('editor.identityError')
    return
  }
  delete record.id
  delete record.kind
  jsonError.value = null
  emit('edit', { type: 'update-command', id: command.id, patch: record as unknown as PlanCommandPatch })
}
</script>

<template>
  <section class="plan-editor-panel data-panel" data-testid="plan-editor-panel" aria-labelledby="plan-editor-heading">
    <header class="pe-heading">
      <div>
        <span class="eyebrow">V2.0-3 · PLAN EDITOR</span>
        <h2 id="plan-editor-heading">{{ t('editor.heading') }}</h2>
      </div>
    </header>

    <template v-if="!editor">
      <p class="pe-note">{{ t('editor.intro') }}</p>
      <button
        type="button"
        class="pe-action pe-action--primary"
        data-testid="begin-plan-edit"
        :disabled="!canBegin"
        @click="emit('begin')"
      >
        <UiIcon name="route" :size="12" />
        <span>{{ t('editor.begin') }}</span>
      </button>
    </template>

    <template v-else>
      <p class="pe-meta" data-testid="plan-editor-id">
        {{ t('editor.draft', { id: editor.plan.id, name: editor.plan.name, count: commands.length }) }}
      </p>
      <div class="pe-actions">
        <button type="button" class="pe-action" data-testid="plan-editor-undo" :disabled="!canUndo" @click="emit('undo')">
          {{ t('editor.undo') }}
        </button>
        <button type="button" class="pe-action" data-testid="plan-editor-redo" :disabled="!canRedo" @click="emit('redo')">
          {{ t('editor.redo') }}
        </button>
        <button type="button" class="pe-action" data-testid="plan-editor-close" @click="emit('close')">
          {{ t('editor.close') }}
        </button>
      </div>
      <p v-if="error" class="pe-error" data-testid="plan-editor-error">{{ error }}</p>

      <ol v-if="commands.length" class="pe-commands" data-testid="plan-editor-commands" role="list">
        <li
          v-for="(command, index) in commands"
          :key="command.id"
          class="pe-command"
          :class="{ 'is-selected': command.id === selectedId }"
          :data-testid="`plan-editor-command-${command.id}`"
          :data-command-id="command.id"
        >
          <button type="button" class="pe-command-select" @click="emit('select', command.id)">
            <span class="pe-command-index">{{ String(index + 1).padStart(2, '0') }}</span>
            <span class="pe-command-kind">{{ command.kind }}</span>
            <span class="pe-command-id">{{ command.id }}</span>
            <span class="pe-command-meta">{{ command.phase }}{{ command.label ? ` · ${command.label}` : '' }}</span>
          </button>
          <div class="pe-command-buttons">
            <button type="button" class="pe-mini" :disabled="index === 0" :data-testid="`plan-editor-up-${command.id}`" @click="emitMove(command, 'up')">↑</button>
            <button type="button" class="pe-mini" :disabled="index === commands.length - 1" :data-testid="`plan-editor-down-${command.id}`" @click="emitMove(command, 'down')">↓</button>
            <button type="button" class="pe-mini" :data-testid="`plan-editor-duplicate-${command.id}`" @click="emitDuplicate(command)">{{ t('editor.duplicate') }}</button>
            <button type="button" class="pe-mini" :data-testid="`plan-editor-delete-${command.id}`" @click="emitDelete(command)">{{ t('editor.delete') }}</button>
          </div>
        </li>
      </ol>
      <p v-else class="pe-note" data-testid="plan-editor-empty">{{ t('editor.empty') }}</p>

      <div class="pe-insert">
        <span class="pe-label">{{ t('editor.insertHeading') }}</span>
        <button type="button" class="pe-action" data-testid="plan-editor-insert-MoveJ" @click="emitInsert('MoveJ')">+ MoveJ</button>
        <button type="button" class="pe-action" data-testid="plan-editor-insert-MoveL" @click="emitInsert('MoveL')">+ MoveL</button>
        <button type="button" class="pe-action" data-testid="plan-editor-insert-Gripper" @click="emitInsert('Gripper')">+ Gripper</button>
      </div>

      <div v-if="selectedCommand" class="pe-params">
        <label class="pe-label" for="plan-editor-command-json">{{ t('editor.paramsHeading', { id: selectedCommand.id }) }}</label>
        <textarea id="plan-editor-command-json" v-model="draftJson" class="pe-json" data-testid="plan-editor-command-json" spellcheck="false" />
        <p v-if="jsonError" class="pe-error" data-testid="plan-editor-json-error">{{ jsonError }}</p>
        <button type="button" class="pe-action" data-testid="plan-editor-apply-json" @click="applyJson">
          {{ t('editor.apply') }}
        </button>
      </div>

      <div v-if="warnings.length" class="pe-warnings" data-testid="plan-editor-warnings">
        <span class="pe-label">{{ t('editor.warningHeading') }}</span>
        <p v-for="warning in warnings" :key="warning">{{ warning }}</p>
      </div>
      <div v-if="issues.length" class="pe-warnings" data-testid="plan-editor-issues">
        <span class="pe-label">{{ t('editor.issuesHeading') }}</span>
        <p v-for="issue in issues" :key="issue">{{ issue }}</p>
      </div>
    </template>
  </section>
</template>

<style scoped>
.plan-editor-panel {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 9px 10px 10px;
  background: var(--color-surface-sunken);
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
}

.pe-heading h2 {
  margin: 3px 0 0;
  font-size: 13px;
  font-weight: 600;
  color: var(--color-text-primary);
}

.pe-note,
.pe-meta {
  margin: 0;
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-secondary);
  overflow-wrap: anywhere;
}

.pe-actions,
.pe-insert {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
  align-items: center;
}

.pe-label {
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.pe-action {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  min-height: 24px;
  padding: 3px 8px;
  border: 1px solid var(--color-border-strong);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-size: 9.5px;
  cursor: pointer;
}

.pe-action:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.pe-action--primary {
  border-color: var(--color-accent);
}

.pe-commands {
  list-style: none;
  margin: 0;
  padding: 0;
  display: flex;
  flex-direction: column;
  gap: 3px;
  max-height: 280px;
  overflow: auto;
}

.pe-command {
  display: flex;
  flex-direction: column;
  gap: 2px;
  padding: 3px 4px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface);
}

.pe-command.is-selected {
  border-color: var(--color-accent);
}

.pe-command-select {
  display: flex;
  gap: 5px;
  align-items: baseline;
  border: 0;
  padding: 0;
  background: transparent;
  color: var(--color-text-primary);
  font-size: 9px;
  text-align: left;
  cursor: pointer;
}

.pe-command-index,
.pe-command-id {
  font-family: var(--font-mono);
  font-size: 8px;
  color: var(--color-text-tertiary);
}

.pe-command-kind {
  font-weight: 600;
}

.pe-command-meta {
  font-size: 8px;
  color: var(--color-text-secondary);
}

.pe-command-buttons {
  display: flex;
  gap: 3px;
}

.pe-mini {
  padding: 1px 5px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
  color: var(--color-text-secondary);
  font-size: 8px;
  cursor: pointer;
}

.pe-mini:disabled {
  opacity: 0.4;
  cursor: not-allowed;
}

.pe-json {
  width: 100%;
  min-height: 120px;
  box-sizing: border-box;
  padding: 4px;
  border: 1px solid var(--color-border-default);
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  line-height: 1.45;
  resize: vertical;
}

.pe-error {
  margin: 0;
  font-size: 8.5px;
  color: var(--color-danger);
}

.pe-warnings {
  padding: 4px 5px;
  border-left: 2px solid var(--color-warning);
  background: var(--color-surface);
  font-size: 8.5px;
  line-height: 1.5;
  color: var(--color-text-secondary);
}

.pe-warnings p {
  margin: 1px 0 0;
}
</style>
