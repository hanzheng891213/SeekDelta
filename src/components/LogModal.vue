<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import {
  serializeExperiment,
  serializeFailureCase,
  type OperationEntry,
  type OperationKind,
  type SimulationEventKind,
  type SolveRun,
} from '../domain/experimentLog'
import { useI18n, type MessageKey } from '../i18n/messages'
import UiIcon from './UiIcon.vue'

type LogTab = 'operations' | 'solves'

const props = defineProps<{
  operations: readonly OperationEntry[]
  runs: readonly SolveRun[]
}>()

const emit = defineEmits<{
  (event: 'close'): void
}>()

const { t, locale } = useI18n()

const dialogRef = ref<HTMLElement | null>(null)
const tabOperationsRef = ref<HTMLButtonElement | null>(null)
const tabSolvesRef = ref<HTMLButtonElement | null>(null)

const activeTab = ref<LogTab>('operations')
const selectedRunId = ref<string | null>(null)
const expandedSnapshots = ref<Set<string>>(new Set())
const exportError = ref<string | null>(null)

/** 操作记录按时间倒序展示；时间相同或无效时保持数据源的新在前顺序。 */
const sortedOperations = computed<OperationEntry[]>(() =>
  props.operations
    .map((entry, index) => ({ entry, index }))
    .sort((a, b) => {
      const aTime = Date.parse(a.entry.timestamp)
      const bTime = Date.parse(b.entry.timestamp)
      if (Number.isFinite(aTime) && Number.isFinite(bTime) && aTime !== bTime) return bTime - aTime
      return a.index - b.index
    })
    .map(({ entry }) => entry),
)

const latestRunId = computed<string | null>(() => {
  let latest: SolveRun | null = null
  for (const run of props.runs) {
    if (!latest) {
      latest = run
      continue
    }
    const candidate = Date.parse(run.createdAt)
    const current = Date.parse(latest.createdAt)
    if (Number.isFinite(candidate) && Number.isFinite(current) && candidate > current) latest = run
  }
  return latest?.id ?? null
})

selectedRunId.value = latestRunId.value

const selectedRun = computed<SolveRun | null>(
  () => props.runs.find((run) => run.id === selectedRunId.value) ?? null,
)

const selectedFailure = computed(() => selectedRun.value?.failure ?? null)

const snapshotExpanded = computed<boolean>(() => {
  const id = selectedRun.value?.id
  return id ? expandedSnapshots.value.has(id) : false
})

const snapshotJson = computed<string>(() => {
  const run = selectedRun.value
  if (!run || !snapshotExpanded.value) return ''
  try {
    return serializeExperiment(run)
  } catch {
    return JSON.stringify(run.snapshot, null, 2)
  }
})

watch(
  () => props.runs.map((run) => run.id).join('\u0000'),
  () => {
    if (!props.runs.some((run) => run.id === selectedRunId.value)) {
      selectedRunId.value = latestRunId.value
    }
  },
)

watch(selectedRunId, () => {
  exportError.value = null
})

function setTab(tab: LogTab): void {
  if (activeTab.value === tab) return
  activeTab.value = tab
  exportError.value = null
}

function focusTab(tab: LogTab): void {
  const target = tab === 'operations' ? tabOperationsRef.value : tabSolvesRef.value
  target?.focus()
}

function onTabKeydown(event: KeyboardEvent, tab: LogTab): void {
  if (event.key !== 'ArrowLeft' && event.key !== 'ArrowRight' && event.key !== 'Home' && event.key !== 'End') return
  event.preventDefault()
  let next: LogTab
  if (event.key === 'Home') next = 'operations'
  else if (event.key === 'End') next = 'solves'
  else next = tab === 'operations' ? 'solves' : 'operations'
  setTab(next)
  void nextTick(() => focusTab(next))
}

function selectRun(run: SolveRun): void {
  selectedRunId.value = run.id
}

function toggleSnapshot(): void {
  const run = selectedRun.value
  if (!run) return
  const next = new Set(expandedSnapshots.value)
  if (next.has(run.id)) next.delete(run.id)
  else next.add(run.id)
  expandedSnapshots.value = next
}

function operationKindLabel(kind: OperationKind): string {
  return t(`logs.op.${kind}` as MessageKey)
}

function simulationEventKindLabel(kind: SimulationEventKind): string {
  return t(`logs.event.${kind}` as MessageKey)
}

function triggerLabel(trigger: SolveRun['trigger']): string {
  return t(`logs.trigger.${trigger}` as MessageKey)
}

function statusLabel(status: SolveRun['status']): string {
  return t(`logs.status.${status}` as MessageKey)
}

function formatTime(iso: string): string {
  const date = new Date(iso)
  if (Number.isNaN(date.getTime())) return '--:--:--'
  return date.toLocaleTimeString(locale.value === 'zh' ? 'zh-CN' : 'en-US', {
    hour: '2-digit',
    minute: '2-digit',
    second: '2-digit',
    hour12: false,
  })
}

function formatDateTime(iso: string): string {
  const date = new Date(iso)
  if (Number.isNaN(date.getTime())) return t('logs.notRecorded')
  return date.toLocaleString(locale.value === 'zh' ? 'zh-CN' : 'en-US', {
    year: 'numeric',
    month: '2-digit',
    day: '2-digit',
    hour: '2-digit',
    minute: '2-digit',
    second: '2-digit',
    hour12: false,
  })
}

function formatSeconds(seconds: number): string {
  return Number.isFinite(seconds) ? seconds.toFixed(2) : '—'
}

function isNotCollected(value: number | null | undefined): boolean {
  return value === null || value === undefined || !Number.isFinite(value)
}

function formatCount(value: number | null | undefined): string {
  return isNotCollected(value) ? t('logs.notCollected') : String(value)
}

function formatComputeMs(value: number): string {
  return Number.isFinite(value) ? value.toFixed(2) : t('logs.notCollected')
}

function activeWorkpieceLabel(run: SolveRun): string {
  const id = run.snapshot.task.activeWorkpieceId
  if (!id) return t('logs.activeWorkpieceNone')
  const asset = run.snapshot.workpieces.find((item) => item.id === id)
  return asset ? (asset.code === id ? id : `${asset.code} · ${id}`) : id
}

function safeFileToken(value: string): string {
  const token = value.replace(/[^A-Za-z0-9._-]+/g, '-').replace(/^-+|-+$/g, '')
  return token || 'run'
}

function errorMessage(error: unknown): string {
  return error instanceof Error ? error.message : String(error)
}

function downloadJson(content: string, filename: string): void {
  if (typeof URL === 'undefined' || typeof URL.createObjectURL !== 'function') {
    exportError.value = t('logs.exportUnavailable')
    return
  }
  let objectUrl: string | null = null
  try {
    const blob = new Blob([content], { type: 'application/json;charset=utf-8' })
    objectUrl = URL.createObjectURL(blob)
    const anchor = document.createElement('a')
    anchor.href = objectUrl
    anchor.download = filename
    anchor.rel = 'noopener'
    anchor.style.display = 'none'
    document.body.appendChild(anchor)
    anchor.click()
    anchor.remove()
    const urlToRevoke = objectUrl
    objectUrl = null
    window.setTimeout(() => URL.revokeObjectURL(urlToRevoke), 0)
  } catch (error) {
    if (objectUrl) URL.revokeObjectURL(objectUrl)
    exportError.value = t('logs.exportFailed', { reason: errorMessage(error) })
  }
}

function exportExperiment(): void {
  const run = selectedRun.value
  if (!run) return
  exportError.value = null
  let content: string
  try {
    content = serializeExperiment(run)
  } catch (error) {
    exportError.value = t('logs.exportFailed', { reason: errorMessage(error) })
    return
  }
  downloadJson(content, `seekdelta-experiment-${safeFileToken(run.runId)}.json`)
}

function exportFailureCase(): void {
  const run = selectedRun.value
  if (!run || run.status !== 'failure') return
  exportError.value = null
  let content: string
  try {
    content = serializeFailureCase(run)
  } catch (error) {
    exportError.value = t('logs.exportFailed', { reason: errorMessage(error) })
    return
  }
  downloadJson(content, `seekdelta-failure-case-${safeFileToken(run.runId)}.json`)
}

const FOCUSABLE_SELECTOR = [
  'a[href]',
  'button:not([disabled])',
  'input:not([disabled])',
  'select:not([disabled])',
  'textarea:not([disabled])',
  '[tabindex]:not([tabindex="-1"])',
].join(',')

function focusableElements(root: HTMLElement): HTMLElement[] {
  return Array.from(root.querySelectorAll<HTMLElement>(FOCUSABLE_SELECTOR)).filter((element) => {
    if (element.hasAttribute('hidden') || element.getAttribute('aria-hidden') === 'true') return false
    if (element.closest('[inert]')) return false
    return element.getClientRects().length > 0
  })
}

function onWindowKeyDown(event: KeyboardEvent): void {
  if (event.key === 'Escape') {
    event.preventDefault()
    event.stopImmediatePropagation()
    emit('close')
    return
  }
  if (event.key === 'Tab') {
    const root = dialogRef.value
    if (!root) return
    const items = focusableElements(root)
    if (items.length === 0) {
      event.preventDefault()
      root.focus()
      return
    }
    const first = items[0]
    const last = items[items.length - 1]
    const active = document.activeElement as HTMLElement | null
    const activeInside = Boolean(active && active !== root && root.contains(active))
    if (event.shiftKey) {
      if (!activeInside || active === first) {
        event.preventDefault()
        last.focus()
      }
    } else if (!activeInside || active === last) {
      event.preventDefault()
      first.focus()
    }
  }
}

let previousBodyOverflow: string | null = null
let previousFocus: HTMLElement | null = null

onMounted(async () => {
  previousFocus = document.activeElement instanceof HTMLElement ? document.activeElement : null
  previousBodyOverflow = document.body.style.overflow
  document.body.style.overflow = 'hidden'
  window.addEventListener('keydown', onWindowKeyDown)
  await nextTick()
  tabOperationsRef.value?.focus()
})

onBeforeUnmount(() => {
  window.removeEventListener('keydown', onWindowKeyDown)
  if (previousBodyOverflow !== null) document.body.style.overflow = previousBodyOverflow
  const target = previousFocus
  previousFocus = null
  if (target && target.isConnected) target.focus({ preventScroll: true })
})
</script>

<template>
  <Teleport to="body">
    <div class="log-backdrop" data-testid="log-backdrop" @click.self="emit('close')">
      <section
        ref="dialogRef"
        class="log-dialog"
        role="dialog"
        aria-modal="true"
        aria-labelledby="log-modal-title"
        aria-describedby="log-modal-description"
        tabindex="-1"
        data-testid="log-modal"
      >
        <header class="log-head">
          <div class="log-head-copy">
            <span class="log-eyebrow">{{ t('logs.eyebrow') }}</span>
            <h2 id="log-modal-title">{{ t('logs.title') }}</h2>
            <p id="log-modal-description">{{ t('logs.subtitle') }}</p>
          </div>
          <button
            type="button"
            class="log-close"
            :aria-label="t('logs.close')"
            :title="t('logs.close')"
            data-testid="close-logs"
            @click="emit('close')"
          >
            <UiIcon name="close" :size="16" />
          </button>
        </header>

        <div class="log-tabs" role="tablist" :aria-label="t('logs.tabsAria')">
          <button
            id="log-tab-operations"
            ref="tabOperationsRef"
            type="button"
            role="tab"
            class="log-tab"
            :class="{ 'is-active': activeTab === 'operations' }"
            :aria-selected="activeTab === 'operations'"
            aria-controls="log-panel-operations"
            :tabindex="activeTab === 'operations' ? 0 : -1"
            data-testid="log-tab-operations"
            @click="setTab('operations')"
            @keydown="onTabKeydown($event, 'operations')"
          >
            <span>{{ t('logs.tabOperations') }}</span>
            <span class="log-tab-count">{{ sortedOperations.length }}</span>
          </button>
          <button
            id="log-tab-solves"
            ref="tabSolvesRef"
            type="button"
            role="tab"
            class="log-tab"
            :class="{ 'is-active': activeTab === 'solves' }"
            :aria-selected="activeTab === 'solves'"
            aria-controls="log-panel-solves"
            :tabindex="activeTab === 'solves' ? 0 : -1"
            data-testid="log-tab-solves"
            @click="setTab('solves')"
            @keydown="onTabKeydown($event, 'solves')"
          >
            <span>{{ t('logs.tabSolves') }}</span>
            <span class="log-tab-count">{{ runs.length }}</span>
          </button>
        </div>

        <div class="log-body">
          <section
            v-if="activeTab === 'operations'"
            id="log-panel-operations"
            class="tab-panel operations-panel"
            role="tabpanel"
            aria-labelledby="log-tab-operations"
            tabindex="0"
          >
            <div class="panel-bar">
              <strong>{{ t('logs.operationsHeading') }}</strong>
              <span>{{ t('logs.operationsBoundary') }}</span>
            </div>

            <div v-if="sortedOperations.length === 0" class="empty-state" data-testid="operations-empty">
              <span class="empty-mark"><UiIcon name="log" :size="20" /></span>
              <strong>{{ t('logs.operationsEmptyTitle') }}</strong>
              <p>{{ t('logs.operationsEmptyDetail') }}</p>
            </div>

            <template v-else>
              <div class="op-table-head" aria-hidden="true">
                <span>{{ t('logs.operationTime') }}</span>
                <span>{{ t('logs.operationAction') }}</span>
                <span class="op-head-object">{{ t('logs.operationObject') }}</span>
              </div>
              <ol class="op-list" data-testid="operation-list" :aria-label="t('logs.operationsHeading')">
                <li
                  v-for="entry in sortedOperations"
                  :key="entry.id"
                  class="op-row"
                  data-testid="operation-entry"
                  :data-operation-kind="entry.kind"
                  :data-operation-id="entry.id"
                >
                  <time class="op-time" :datetime="entry.timestamp">{{ formatTime(entry.timestamp) }}</time>
                  <span class="op-action">{{ operationKindLabel(entry.kind) }}</span>
                  <span class="op-object">{{ entry.objectId || '—' }}</span>
                </li>
              </ol>
            </template>
          </section>

          <section
            v-else
            id="log-panel-solves"
            class="tab-panel solves-panel"
            role="tabpanel"
            aria-labelledby="log-tab-solves"
            tabindex="0"
          >
            <template v-if="runs.length > 0">
              <aside class="run-list">
                <div class="run-list-head">
                  <span>{{ t('logs.solvesListHeading') }}</span>
                  <span class="run-list-count">{{ runs.length }}</span>
                </div>
                <ul class="run-items" data-testid="run-list" :aria-label="t('logs.solvesListAria')">
                  <li v-for="run in runs" :key="run.id">
                    <button
                      type="button"
                      class="run-item"
                      :class="{ 'is-active': run.id === selectedRunId }"
                      :aria-current="run.id === selectedRunId ? 'true' : undefined"
                      data-testid="run-item"
                      :data-run-id="run.runId"
                      @click="selectRun(run)"
                    >
                      <span class="run-item-top">
                        <strong class="run-id">{{ run.runId }}</strong>
                        <span class="status-badge" :class="`is-${run.status}`">{{ statusLabel(run.status) }}</span>
                      </span>
                      <span class="run-item-meta">
                        <span>{{ formatTime(run.createdAt) }}</span>
                        <span>{{ triggerLabel(run.trigger) }}</span>
                      </span>
                    </button>
                  </li>
                </ul>
                <p class="run-list-note">{{ t('logs.solvesBoundary') }}</p>
              </aside>

              <div
                class="run-detail"
                data-testid="solve-detail"
                :data-run-id="selectedRun?.runId"
                :aria-label="t('logs.detailAria')"
              >
                <template v-if="selectedRun">
                  <header class="run-head">
                    <div class="run-head-main">
                      <span class="run-head-kicker">{{ t('logs.runId') }}</span>
                      <h3>{{ selectedRun.runId }}</h3>
                      <p class="run-head-meta">
                        <span>{{ formatDateTime(selectedRun.createdAt) }}</span>
                        <span aria-hidden="true">·</span>
                        <span>{{ triggerLabel(selectedRun.trigger) }}</span>
                      </p>
                    </div>
                    <span class="status-badge status-badge--lg" :class="`is-${selectedRun.status}`">
                      {{ statusLabel(selectedRun.status) }}
                    </span>
                  </header>

                  <section class="detail-section" aria-labelledby="log-summary-heading" data-testid="run-summary">
                    <header class="detail-heading">
                      <h4 id="log-summary-heading">{{ t('logs.summaryHeading') }}</h4>
                    </header>
                    <dl class="summary-grid">
                      <div class="summary-cell">
                        <dt>{{ t('logs.triggerLabel') }}</dt>
                        <dd>{{ triggerLabel(selectedRun.trigger) }}</dd>
                      </div>
                      <div class="summary-cell">
                        <dt>{{ t('logs.resultLabel') }}</dt>
                        <dd>{{ statusLabel(selectedRun.status) }}</dd>
                      </div>
                      <div class="summary-cell">
                        <dt>{{ t('logs.robotLabel') }}</dt>
                        <dd>
                          <span class="cell-value">{{ selectedRun.snapshot.robot.name }}</span>
                          <span class="cell-sub">
                            {{ selectedRun.snapshot.robot.id }} · {{ selectedRun.snapshot.robot.modelVersion }}
                          </span>
                        </dd>
                      </div>
                      <div class="summary-cell">
                        <dt>{{ t('logs.activeWorkpiece') }}</dt>
                        <dd>{{ activeWorkpieceLabel(selectedRun) }}</dd>
                      </div>
                    </dl>
                  </section>

                  <section class="detail-section" aria-labelledby="log-performance-heading">
                    <header class="detail-heading">
                      <h4 id="log-performance-heading">{{ t('logs.performanceHeading') }}</h4>
                    </header>
                    <dl class="perf-grid">
                      <div class="perf-cell">
                        <dt>{{ t('logs.computeMs') }}</dt>
                        <dd :class="{ 'is-uncollected': isNotCollected(selectedRun.performance.computeMs) }">
                          {{ formatComputeMs(selectedRun.performance.computeMs) }}
                          <span v-if="!isNotCollected(selectedRun.performance.computeMs)" class="perf-unit">
                            {{ t('logs.unitMs') }}
                          </span>
                        </dd>
                      </div>
                      <div class="perf-cell">
                        <dt>{{ t('logs.stepCount') }}</dt>
                        <dd :class="{ 'is-uncollected': isNotCollected(selectedRun.performance.stepCount) }">
                          {{ formatCount(selectedRun.performance.stepCount) }}
                        </dd>
                      </div>
                      <div class="perf-cell">
                        <dt>{{ t('logs.sampleCount') }}</dt>
                        <dd :class="{ 'is-uncollected': isNotCollected(selectedRun.performance.sampleCount) }">
                          {{ formatCount(selectedRun.performance.sampleCount) }}
                        </dd>
                      </div>
                      <div class="perf-cell">
                        <dt>{{ t('logs.validationSamples') }}</dt>
                        <dd :class="{ 'is-uncollected': isNotCollected(selectedRun.performance.validationSamples) }">
                          {{ formatCount(selectedRun.performance.validationSamples) }}
                        </dd>
                      </div>
                      <div class="perf-cell">
                        <dt>{{ t('logs.validationSubsteps') }}</dt>
                        <dd :class="{ 'is-uncollected': isNotCollected(selectedRun.performance.validationSubsteps) }">
                          {{ formatCount(selectedRun.performance.validationSubsteps) }}
                        </dd>
                      </div>
                      <div class="perf-cell">
                        <dt>{{ t('logs.searchIterations') }}</dt>
                        <dd :class="{ 'is-uncollected': isNotCollected(selectedRun.performance.searchIterations) }">
                          {{ formatCount(selectedRun.performance.searchIterations) }}
                        </dd>
                      </div>
                    </dl>
                  </section>

                  <section
                    v-if="selectedFailure"
                    class="detail-section failure-block"
                    aria-labelledby="log-failure-heading"
                  >
                    <header class="detail-heading">
                      <h4 id="log-failure-heading">{{ t('logs.failureSection') }}</h4>
                    </header>
                    <dl class="failure-grid">
                      <div>
                        <dt>{{ t('logs.failureCode') }}</dt>
                        <dd class="mono">{{ selectedFailure.code }}</dd>
                      </div>
                      <div>
                        <dt>{{ t('logs.failureStage') }}</dt>
                        <dd>{{ selectedFailure.stage || t('logs.notRecorded') }}</dd>
                      </div>
                      <div v-if="selectedFailure.objectId">
                        <dt>{{ t('logs.failureObject') }}</dt>
                        <dd class="mono">{{ selectedFailure.objectId }}</dd>
                      </div>
                    </dl>
                    <p class="failure-detail">
                      <span>{{ t('logs.failureDetail') }}</span>
                      {{ selectedFailure.detail }}
                    </p>
                  </section>

                  <section
                    class="detail-section"
                    aria-labelledby="log-events-heading"
                    data-testid="simulation-events"
                  >
                    <header class="detail-heading">
                      <h4 id="log-events-heading">{{ t('logs.eventsHeading') }}</h4>
                      <span v-if="selectedRun.simulationEvents.length" class="detail-count">
                        {{ selectedRun.simulationEvents.length }}
                      </span>
                    </header>
                    <div v-if="selectedRun.simulationEvents.length === 0" class="events-empty">
                      <UiIcon name="route" :size="16" />
                      <div>
                        <strong>{{ t('logs.eventsEmptyTitle') }}</strong>
                        <p>{{ t('logs.eventsEmptyDetail') }}</p>
                      </div>
                    </div>
                    <ol v-else class="event-list" :aria-label="t('logs.eventsAria')">
                      <li
                        v-for="event in selectedRun.simulationEvents"
                        :key="event.id"
                        class="event-row"
                        data-testid="simulation-event"
                        :data-event-kind="event.kind"
                      >
                        <span class="event-time">{{ formatSeconds(event.time) }}<i>{{ t('logs.unitSeconds') }}</i></span>
                        <span class="event-kind">{{ simulationEventKindLabel(event.kind) }}</span>
                        <span class="event-meta">
                          <span v-if="event.objectId">{{ event.objectId }}</span>
                          <span v-if="event.stepId">{{ event.stepId }}</span>
                        </span>
                      </li>
                    </ol>
                  </section>

                  <section class="detail-section" aria-labelledby="log-snapshot-heading">
                    <header class="detail-heading">
                      <h4 id="log-snapshot-heading">{{ t('logs.snapshotHeading') }}</h4>
                    </header>
                    <p class="snapshot-note">{{ t('logs.snapshotNote') }}</p>
                    <div class="snapshot-meta">
                      <span class="snapshot-time">
                        {{ t('logs.snapshotSummary', { time: formatDateTime(selectedRun.snapshot.capturedAt) }) }}
                      </span>
                      <code>{{ selectedRun.snapshot.formatVersion }}</code>
                    </div>
                    <button
                      type="button"
                      class="snapshot-toggle"
                      :aria-expanded="snapshotExpanded"
                      aria-controls="log-snapshot-content"
                      data-testid="snapshot-toggle"
                      @click="toggleSnapshot"
                    >
                      <UiIcon
                        name="chevronDown"
                        :size="14"
                        class="snapshot-chevron"
                        :class="{ 'is-open': snapshotExpanded }"
                      />
                      <span>{{ snapshotExpanded ? t('logs.snapshotHide') : t('logs.snapshotShow') }}</span>
                    </button>
                    <pre
                      v-if="snapshotExpanded"
                      id="log-snapshot-content"
                      class="snapshot-json"
                      tabindex="0"
                      :aria-label="t('logs.snapshotJsonAria')"
                      data-testid="snapshot-content"
                      v-text="snapshotJson"
                    ></pre>
                  </section>

                  <div class="export-actions">
                    <button
                      type="button"
                      class="action-button action-button--primary"
                      data-testid="export-experiment"
                      :title="t('logs.exportExperimentTitle', { runId: selectedRun.runId })"
                      @click="exportExperiment"
                    >
                      <UiIcon name="download" :size="14" />
                      <span>{{ t('logs.exportExperiment') }}</span>
                    </button>
                    <button
                      v-if="selectedRun.status === 'failure'"
                      type="button"
                      class="action-button"
                      data-testid="export-failure-case"
                      :title="t('logs.exportFailureCaseTitle', { runId: selectedRun.runId })"
                      @click="exportFailureCase"
                    >
                      <UiIcon name="download" :size="14" />
                      <span>{{ t('logs.exportFailureCase') }}</span>
                    </button>
                  </div>
                  <p v-if="exportError" class="export-error" role="alert" data-testid="export-error">
                    {{ exportError }}
                  </p>
                </template>

                <div v-else class="empty-state">
                  <span class="empty-mark"><UiIcon name="log" :size="20" /></span>
                  <strong>{{ t('logs.noSelection') }}</strong>
                </div>
              </div>
            </template>

            <div v-else class="empty-state solves-empty" data-testid="solves-empty">
              <span class="empty-mark"><UiIcon name="route" :size="20" /></span>
              <strong>{{ t('logs.solvesEmptyTitle') }}</strong>
              <p>{{ t('logs.solvesEmptyDetail') }}</p>
            </div>
          </section>
        </div>

        <footer class="log-foot">
          <span>{{ t('logs.footerHint') }}</span>
        </footer>
      </section>
    </div>
  </Teleport>
</template>

<style scoped>
.log-backdrop {
  position: fixed;
  inset: 0;
  z-index: 110;
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 24px;
  background: var(--color-overlay);
  animation: log-backdrop-in 180ms var(--ease-out) both;
}

.log-dialog {
  display: flex;
  flex-direction: column;
  width: min(1040px, calc(100vw - 48px));
  height: min(720px, calc(100vh - 64px));
  height: min(720px, calc(100dvh - 64px));
  max-height: calc(100vh - 32px);
  max-height: calc(100dvh - 32px);
  overflow: hidden;
  border: 1px solid var(--color-border-strong);
  border-radius: 2px;
  background: var(--color-surface);
  color: var(--color-text-primary);
  box-shadow: var(--hud-shadow);
  animation: log-dialog-in 180ms var(--ease-out) both;
}

.log-dialog:focus {
  outline: none;
}

.log-dialog :focus-visible {
  outline: 2px solid var(--color-focus-ring);
  outline-offset: 2px;
}

@keyframes log-backdrop-in {
  from {
    opacity: 0;
  }
  to {
    opacity: 1;
  }
}

@keyframes log-dialog-in {
  from {
    opacity: 0;
    transform: translateY(6px);
  }
  to {
    opacity: 1;
    transform: translateY(0);
  }
}

.log-head {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 18px;
  flex: none;
  padding: 18px 22px 14px;
  border-bottom: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
}

.log-head-copy {
  min-width: 0;
}

.log-eyebrow {
  display: block;
  color: var(--color-accent);
  font-family: var(--font-mono);
  font-size: 9px;
  letter-spacing: 0.08em;
  line-height: 1.4;
}

.log-head h2 {
  margin: 5px 0 4px;
  font-size: 20px;
  font-weight: 650;
  letter-spacing: 0.03em;
  line-height: 1.25;
}

.log-head p {
  max-width: 740px;
  margin: 0;
  color: var(--color-text-secondary);
  font-size: 11px;
  line-height: 1.55;
}

.log-close {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex: none;
  width: 32px;
  height: 32px;
  padding: 0;
  border: 1px solid var(--color-border-default);
  border-radius: 1px;
  background: transparent;
  color: var(--color-text-secondary);
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    color var(--motion-fast) ease;
}

.log-close:hover {
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
  color: var(--color-accent);
}

.log-close:active {
  transform: scale(0.98);
}

.log-tabs {
  display: flex;
  flex: none;
  padding: 0 12px;
  border-bottom: 1px solid var(--color-border-subtle);
  background: var( --color-surface-sunken);
}

.log-tab {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  height: 42px;
  padding: 0 14px;
  border: 0;
  border-bottom: 2px solid transparent;
  background: transparent;
  color: var(--color-text-tertiary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 600;
  letter-spacing: 0.03em;
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    color var(--motion-fast) ease;
}

.log-tab:hover {
  background: var(--color-surface-hover);
  color: var(--color-text-primary);
}

.log-tab.is-active {
  border-bottom-color: var(--color-accent);
  color: var(--color-accent);
}

.log-tab:focus-visible {
  outline-offset: -3px;
}

.log-tab-count {
  min-width: 18px;
  padding: 1px 5px;
  border: 1px solid var(--color-border-subtle);
  color: var(--color-text-tertiary);
  font-family: var(--font-numeric);
  font-size: 9.5px;
  font-weight: 550;
  font-variant-numeric: tabular-nums;
  line-height: 1.4;
  text-align: center;
}

.log-tab.is-active .log-tab-count {
  border-color: var(--color-accent-border);
  color: var(--color-accent);
}

.log-body {
  display: flex;
  flex: 1;
  min-height: 0;
  overflow: hidden;
  background: var(--color-surface);
}

.tab-panel {
  flex: 1;
  min-width: 0;
  min-height: 0;
}

.tab-panel:focus-visible {
  outline-offset: -2px;
}

.operations-panel {
  display: flex;
  flex-direction: column;
  padding: 14px 20px 18px;
  overflow-y: auto;
  overscroll-behavior: contain;
}

.panel-bar {
  display: flex;
  flex-wrap: wrap;
  align-items: baseline;
  justify-content: space-between;
  gap: 4px 12px;
  margin-bottom: 8px;
  padding-bottom: 8px;
  border-bottom: 1px solid var(--color-border-subtle);
}

.panel-bar strong {
  font-size: 12px;
  font-weight: 650;
  letter-spacing: 0.03em;
}

.panel-bar span {
  color: var(--color-text-tertiary);
  font-size: 9.5px;
  line-height: 1.4;
}

.empty-state {
  display: flex;
  flex: 1;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 6px;
  min-height: 220px;
  padding: 36px 20px;
  text-align: center;
}

.empty-mark {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 38px;
  height: 38px;
  margin-bottom: 2px;
  border: 1px solid var(--color-border-subtle);
  color: var(--color-text-tertiary);
}

.empty-state strong {
  font-size: 13px;
  font-weight: 650;
  letter-spacing: 0.02em;
}

.empty-state p {
  max-width: 380px;
  margin: 0;
  color: var(--color-text-tertiary);
  font-size: 10.5px;
  line-height: 1.6;
}

.op-table-head,
.op-row {
  display: grid;
  grid-template-columns: 72px minmax(0, 1fr) minmax(0, 150px);
  column-gap: 12px;
  align-items: baseline;
}

.op-table-head {
  padding: 0 8px 6px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  letter-spacing: 0.06em;
  line-height: 1.4;
}

.op-head-object {
  text-align: right;
}

.op-list {
  margin: 0;
  padding: 0;
  list-style: none;
  border-top: 1px solid var(--color-border-subtle);
}

.op-row {
  padding: 7px 8px;
  border-bottom: 1px solid var(--color-border-subtle);
}

.op-time {
  color: var(--color-text-secondary);
  font-family: var(--font-numeric);
  font-size: 11px;
  font-weight: 550;
  font-variant-numeric: tabular-nums;
  letter-spacing: 0.01em;
  line-height: 1.45;
  white-space: nowrap;
}

.op-action {
  color: var(--color-text-primary);
  font-size: 11.5px;
  line-height: 1.45;
  overflow-wrap: anywhere;
}

.op-object {
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 10px;
  line-height: 1.55;
  overflow-wrap: anywhere;
  text-align: right;
}

.solves-panel {
  display: grid;
  grid-template-columns: 252px minmax(0, 1fr);
  overflow: hidden;
}

.solves-empty {
  grid-column: 1 / -1;
}

.run-list {
  display: flex;
  flex-direction: column;
  min-width: 0;
  min-height: 0;
  overflow-y: auto;
  overscroll-behavior: contain;
  border-right: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
}

.run-list-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 12px 14px 8px;
  color: var(--color-text-secondary);
  font-family: var(--font-mono);
  font-size: 9px;
  letter-spacing: 0.07em;
  line-height: 1.4;
}

.run-list-count {
  color: var(--color-text-tertiary);
  font-family: var(--font-numeric);
  font-variant-numeric: tabular-nums;
}

.run-items {
  display: flex;
  flex-direction: column;
  gap: 4px;
  margin: 0;
  padding: 0 8px 8px;
  list-style: none;
}

.run-item {
  display: flex;
  flex-direction: column;
  gap: 4px;
  width: 100%;
  min-width: 0;
  padding: 8px 9px;
  border: 1px solid var(--color-border-subtle);
  border-left: 2px solid transparent;
  border-radius: 1px;
  background: var(--color-surface);
  color: var(--color-text-primary);
  font-family: inherit;
  text-align: left;
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease;
}

.run-item:hover {
  border-color: var(--color-border-default);
  border-left-color: var(--color-border-default);
  background: var(--color-surface-hover);
}

.run-item.is-active {
  border-color: var(--color-accent-border);
  border-left-color: var(--color-accent);
  background: var(--color-accent-subtle);
}

.run-item:active {
  transform: scale(0.99);
}

.run-item-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.run-id {
  font-family: var(--font-numeric);
  font-size: 11.5px;
  font-weight: 650;
  font-variant-numeric: tabular-nums;
  letter-spacing: 0.02em;
  line-height: 1.3;
}

.run-item-meta {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  color: var(--color-text-tertiary);
  font-family: var(--font-numeric);
  font-size: 9.5px;
  font-variant-numeric: tabular-nums;
  line-height: 1.4;
}

.status-badge {
  display: inline-flex;
  align-items: center;
  flex: none;
  padding: 1px 5px;
  border: 1px solid var(--color-border-default);
  border-radius: 0;
  background: transparent;
  font-family: var(--font-mono);
  font-size: 8.5px;
  font-weight: 600;
  letter-spacing: 0.05em;
  line-height: 1.4;
  white-space: nowrap;
}

.status-badge.is-success {
  border-color: var(--color-success-border);
  background: var(--color-success-surface);
  color: var(--color-success);
}

.status-badge.is-failure {
  border-color: var(--color-danger-border);
  background: var(--color-danger-surface);
  color: var(--color-danger);
}

.status-badge--lg {
  padding: 3px 8px;
  font-size: 10px;
}

.run-list-note {
  margin: 2px 8px 12px;
  padding-top: 8px;
  border-top: 1px solid var(--color-border-subtle);
  color: var(--color-text-tertiary);
  font-size: 9px;
  line-height: 1.5;
}

.run-detail {
  min-width: 0;
  min-height: 0;
  padding: 16px 20px 20px;
  overflow-y: auto;
  overscroll-behavior: contain;
}

.run-head {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 14px;
  padding-bottom: 12px;
  border-bottom: 1px solid var(--color-border-subtle);
}

.run-head-main {
  min-width: 0;
}

.run-head-kicker {
  display: block;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  letter-spacing: 0.08em;
  line-height: 1.4;
}

.run-head h3 {
  margin: 3px 0 4px;
  font-family: var(--font-numeric);
  font-size: 21px;
  font-weight: 600;
  font-variant-numeric: tabular-nums;
  letter-spacing: 0.01em;
  line-height: 1.15;
  overflow-wrap: anywhere;
}

.run-head-meta {
  display: flex;
  flex-wrap: wrap;
  gap: 4px 8px;
  margin: 0;
  color: var(--color-text-tertiary);
  font-family: var(--font-numeric);
  font-size: 10px;
  font-variant-numeric: tabular-nums;
  line-height: 1.5;
}

.detail-section {
  margin-top: 16px;
}

.detail-heading {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 8px;
}

.detail-heading h4 {
  margin: 0;
  font-size: 11.5px;
  font-weight: 650;
  letter-spacing: 0.04em;
  line-height: 1.4;
}

.detail-heading h4::before {
  content: '';
  display: inline-block;
  width: 14px;
  height: 1px;
  margin-right: 7px;
  vertical-align: middle;
  background: var(--color-accent);
}

.detail-count {
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9px;
  font-variant-numeric: tabular-nums;
}

.summary-grid,
.perf-grid {
  display: grid;
  gap: 1px;
  margin: 0;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-border-subtle);
}

.summary-grid {
  grid-template-columns: repeat(2, minmax(0, 1fr));
}

.perf-grid {
  grid-template-columns: repeat(3, minmax(0, 1fr));
}

.summary-cell,
.perf-cell {
  display: flex;
  flex-direction: column;
  gap: 3px;
  min-width: 0;
  padding: 8px 10px;
  background: var(--color-surface-sunken);
}

.summary-cell dt,
.perf-cell dt {
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  letter-spacing: 0.05em;
  line-height: 1.4;
}

.summary-cell dd,
.perf-cell dd {
  margin: 0;
  color: var(--color-text-primary);
  font-size: 11.5px;
  line-height: 1.45;
  overflow-wrap: anywhere;
}

.cell-value,
.cell-sub {
  display: block;
}

.cell-sub {
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9.5px;
}

.perf-cell dd {
  display: flex;
  align-items: baseline;
  flex-wrap: wrap;
  gap: 3px;
  font-family: var(--font-numeric);
  font-size: 14px;
  font-weight: 600;
  font-variant-numeric: tabular-nums;
  letter-spacing: -0.01em;
}

.perf-cell dd.is-uncollected {
  color: var(--color-text-tertiary);
  font-family: inherit;
  font-size: 11.5px;
  font-weight: 500;
  letter-spacing: 0;
}

.perf-unit {
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  font-weight: 500;
  letter-spacing: 0.04em;
}

.failure-block {
  padding: 10px 12px 12px;
  border: 1px solid var(--color-danger-border);
  border-left: 2px solid var(--color-danger-solid);
  background: var(--color-danger-surface);
}

.failure-block .detail-heading h4 {
  color: var(--color-danger);
}

.failure-block .detail-heading h4::before {
  background: var(--color-danger-solid);
}

.failure-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 6px 14px;
  margin: 0 0 8px;
}

.failure-grid div {
  min-width: 0;
}

.failure-grid dt {
  margin-bottom: 2px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  letter-spacing: 0.05em;
  line-height: 1.4;
}

.failure-grid dd {
  margin: 0;
  color: var(--color-text-primary);
  font-size: 11px;
  line-height: 1.45;
  overflow-wrap: anywhere;
}

.mono {
  font-family: var(--font-mono);
}

.failure-detail {
  margin: 0;
  color: var(--color-text-secondary);
  font-size: 11px;
  line-height: 1.55;
  overflow-wrap: anywhere;
}

.failure-detail > span {
  display: block;
  margin-bottom: 2px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  letter-spacing: 0.05em;
}

.events-empty {
  display: flex;
  align-items: flex-start;
  gap: 8px;
  padding: 10px 12px;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
  color: var(--color-text-tertiary);
}

.events-empty .ui-icon {
  margin-top: 2px;
  color: var(--color-text-tertiary);
}

.events-empty strong {
  display: block;
  color: var(--color-text-primary);
  font-size: 11.5px;
  font-weight: 650;
  line-height: 1.45;
}

.events-empty p {
  margin: 3px 0 0;
  color: var(--color-text-tertiary);
  font-size: 10px;
  line-height: 1.5;
}

.event-list {
  margin: 0;
  padding: 0;
  list-style: none;
  border: 1px solid var(--color-border-subtle);
}

.event-row {
  display: grid;
  grid-template-columns: 76px minmax(0, 1fr) minmax(0, auto);
  column-gap: 10px;
  align-items: baseline;
  padding: 6px 9px;
  border-top: 1px solid var(--color-border-subtle);
  font-size: 11px;
  line-height: 1.45;
}

.event-row:first-child {
  border-top: 0;
}

.event-time {
  color: var(--color-text-secondary);
  font-family: var(--font-numeric);
  font-size: 10.5px;
  font-weight: 550;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}

.event-time i {
  margin-left: 3px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  font-style: normal;
}

.event-kind {
  color: var(--color-text-primary);
  overflow-wrap: anywhere;
}

.event-meta {
  display: flex;
  flex-wrap: wrap;
  justify-content: flex-end;
  gap: 2px 8px;
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 9px;
  line-height: 1.55;
  overflow-wrap: anywhere;
  text-align: right;
}

.snapshot-note {
  margin: 0 0 6px;
  color: var(--color-text-tertiary);
  font-size: 10px;
  line-height: 1.5;
}

.snapshot-meta {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 4px 10px;
  margin-bottom: 6px;
}

.snapshot-time {
  color: var(--color-text-tertiary);
  font-family: var(--font-numeric);
  font-size: 9.5px;
  font-variant-numeric: tabular-nums;
  line-height: 1.45;
}

.snapshot-meta code {
  padding: 0 4px;
  border: 1px solid var(--color-border-subtle);
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  line-height: 1.5;
}

.snapshot-toggle {
  display: flex;
  align-items: center;
  gap: 8px;
  width: 100%;
  min-width: 0;
  padding: 8px 10px;
  border: 1px solid var(--color-border-subtle);
  border-radius: 1px;
  background: var(--color-surface-sunken);
  color: var(--color-text-primary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 600;
  text-align: left;
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    color var(--motion-fast) ease;
}

.snapshot-toggle:hover {
  border-color: var(--color-border-default);
  background: var(--color-surface-hover);
}

.snapshot-chevron {
  color: var(--color-text-tertiary);
  transition: transform var(--motion-fast) var(--ease-out);
}

.snapshot-chevron.is-open {
  transform: rotate(180deg);
}

.snapshot-json {
  max-height: 280px;
  margin: 8px 0 0;
  padding: 10px 12px;
  overflow: auto;
  overscroll-behavior: contain;
  border: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
  color: var(--color-text-secondary);
  font-family: var(--font-mono);
  font-size: 10px;
  line-height: 1.55;
  tab-size: 2;
  white-space: pre;
}

.snapshot-json:focus-visible {
  outline-offset: -2px;
}

.export-actions {
  display: flex;
  flex-wrap: wrap;
  gap: 8px;
  margin-top: 16px;
  padding-top: 14px;
  border-top: 1px solid var(--color-border-subtle);
}

.action-button {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  min-height: 32px;
  padding: 0 12px;
  border: 1px solid var(--color-border-default);
  border-radius: 1px;
  background: transparent;
  color: var(--color-text-primary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 600;
  letter-spacing: 0.02em;
  cursor: pointer;
  transition:
    background-color var(--motion-fast) ease,
    border-color var(--motion-fast) ease,
    color var(--motion-fast) ease;
}

.action-button:hover {
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
  color: var(--color-accent);
}

.action-button:active {
  transform: scale(0.98);
}

.action-button--primary {
  border-color: var(--color-accent-border);
  background: var(--color-accent-subtle);
  color: var(--color-accent);
}

.action-button--primary:hover {
  border-color: var(--color-accent);
  background: var(--color-surface-active);
}

.export-error {
  margin: 8px 0 0;
  padding: 6px 8px;
  border: 1px solid var(--color-danger-border);
  border-left: 2px solid var(--color-danger-solid);
  background: var(--color-danger-surface);
  color: var(--color-danger);
  font-size: 10.5px;
  line-height: 1.5;
  overflow-wrap: anywhere;
}

.log-foot {
  display: flex;
  justify-content: flex-end;
  flex: none;
  padding: 8px 20px;
  border-top: 1px solid var(--color-border-subtle);
  background: var(--color-surface-sunken);
  color: var(--color-text-tertiary);
  font-family: var(--font-mono);
  font-size: 8.5px;
  letter-spacing: 0.04em;
  line-height: 1.4;
}

@media (max-width: 860px) {
  .solves-panel {
    grid-template-columns: 220px minmax(0, 1fr);
  }

  .run-detail {
    padding: 14px 16px 18px;
  }
}

@media (max-width: 760px) {
  .log-backdrop {
    align-items: stretch;
    padding: 0;
  }

  .log-dialog {
    width: 100vw;
    max-width: 100vw;
    height: 100vh;
    height: 100dvh;
    max-height: 100vh;
    max-height: 100dvh;
    border: 0;
    border-radius: 0;
  }

  .log-head {
    padding: 14px 14px 11px;
  }

  .log-head h2 {
    font-size: 18px;
  }

  .log-head p {
    font-size: 10.5px;
  }

  .log-tabs {
    padding: 0 4px;
  }

  .log-tab {
    flex: 1;
    justify-content: center;
    height: 40px;
    padding: 0 12px;
  }

  .log-body {
    display: block;
    overflow-y: auto;
    overscroll-behavior: contain;
  }

  .tab-panel {
    min-height: 0;
  }

  .operations-panel {
    min-height: 100%;
    padding: 12px 12px 16px;
    overflow: visible;
  }

  .solves-panel {
    display: flex;
    flex-direction: column;
    overflow: visible;
  }

  .run-list {
    flex: none;
    max-height: 34vh;
    border-right: 0;
    border-bottom: 1px solid var(--color-border-subtle);
  }

  .run-detail {
    overflow: visible;
    padding: 14px 14px 18px;
  }

  .log-foot {
    padding: 7px 12px;
  }
}

@media (max-width: 560px) {
  .summary-grid {
    grid-template-columns: minmax(0, 1fr);
  }

  .perf-grid {
    grid-template-columns: repeat(2, minmax(0, 1fr));
  }

  .op-table-head,
  .op-row {
    grid-template-columns: 62px minmax(0, 1fr) minmax(0, 82px);
    column-gap: 8px;
  }

  .event-row {
    grid-template-columns: 64px minmax(0, 1fr);
  }

  .event-meta {
    grid-column: 2;
    justify-content: flex-start;
    text-align: left;
  }

  .failure-grid {
    grid-template-columns: minmax(0, 1fr);
  }

  .snapshot-json {
    max-height: 220px;
  }
}

@media (prefers-reduced-motion: reduce) {
  .log-backdrop,
  .log-dialog {
    animation: none;
  }

  .log-close,
  .log-tab,
  .run-item,
  .snapshot-toggle,
  .snapshot-chevron,
  .action-button {
    transition: none;
  }

  .log-close:active,
  .run-item:active,
  .action-button:active {
    transform: none;
  }
}
</style>
