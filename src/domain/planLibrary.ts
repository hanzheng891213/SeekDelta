import type { Quat, Vec3 } from './math'
import type { MotionPlan, MotionPlanSource } from './motionPlan'
import type { CandidateEvaluation } from '../simulation/resultContract'

/**
 * V2.0 方案库：基准方案 / 工作方案 / 候选 / 历史复核记录的最小持久字段。
 *
 * 语义边界（与 V2.0 计划书 §3 V2.0-0 一致）：
 * - 基准方案只由用户明确指定或替换；规划候选不会自动成为基准或工作方案。
 * - 工作方案承接编辑；本阶段尚无编辑命令，采用候选是唯一改变工作方案的入口。
 * - 复核记录按方案 ID 与场景版本保存；场景/方案/配置变化只标记 stale，不删除原记录。
 * - 这里只有普通可序列化数据与纯函数，不依赖 Vue / Three.js。
 */

export interface PlanTaskBinding {
  robotId: string
  activeWorkpieceId: string
  targetPosition: Vec3
  targetQuaternion: Quat
  workbenchWidth: number
  robotBase: Vec3
}

export interface TaskBindingDiff {
  match: boolean
  robotChanged: boolean
  targetMoved: boolean
  activeWorkpieceChanged: boolean
  layoutChanged: boolean
  targetDistanceM: number | null
  targetAngleDeg: number | null
  notes: string[]
}

export type PlanOrigin = 'auto-planner' | 'manual' | 'imported' | 'diagnostic' | 'unknown'

export interface PlanLibraryEntry {
  /** 方案 ID（与 plan.id 一致；同一方案不做隐式版本替换）。 */
  id: string
  plan: MotionPlan
  parentId: string | null
  origin: PlanOrigin
  note: string | null
  taskBinding: PlanTaskBinding | null
  createdSeq: number
  /** 最近一次四层评估是否允许正常执行（仅展示与选择参考，不是当前许可）。 */
  passed: boolean
  passedSeq: number | null
}

export interface PlanLibraryState {
  entries: PlanLibraryEntry[]
  baselineId: string | null
  workingId: string | null
  /** 「按当前场景复核」当前作用的方案。 */
  reviewId: string | null
}

export type ReviewTrigger = 'solve' | 'revalidate' | 'diagnostic-reference'

export interface PlanReviewRecord {
  id: string
  planId: string
  planLabel: string
  planSource: MotionPlanSource
  planFingerprint: string
  evaluation: CandidateEvaluation
  taskBinding: PlanTaskBinding | null
  mismatch: TaskBindingDiff | null
  sceneRevision: number
  trigger: ReviewTrigger
  stale: boolean
  staleReason: string | null
  computedAtSeq: number
  note: string | null
}

export function createPlanLibrary(): PlanLibraryState {
  return { entries: [], baselineId: null, workingId: null, reviewId: null }
}

export function findPlanEntry(library: PlanLibraryState, id: string | null): PlanLibraryEntry | null {
  if (!id) return null
  return library.entries.find((entry) => entry.id === id) ?? null
}

export function addPlanEntry(library: PlanLibraryState, entry: PlanLibraryEntry): PlanLibraryState {
  const existing = library.entries.findIndex((item) => item.id === entry.id)
  const entries = existing >= 0
    ? library.entries.map((item, index) => (index === existing ? entry : item))
    : [...library.entries, entry]
  return {
    ...library,
    entries,
    // 新候选不会自动成为基准或工作方案；只把复核对象指向它，便于用户直接查看。
    reviewId: library.reviewId ?? entry.id,
  }
}

export function setPlanReviewTarget(library: PlanLibraryState, id: string | null): PlanLibraryState {
  if (id !== null && !findPlanEntry(library, id)) return library
  return { ...library, reviewId: id }
}

export function setBaselinePlan(library: PlanLibraryState, id: string | null): PlanLibraryState {
  if (id !== null && !findPlanEntry(library, id)) return library
  return { ...library, baselineId: id }
}

export function setWorkingPlan(library: PlanLibraryState, id: string | null): PlanLibraryState {
  if (id !== null && !findPlanEntry(library, id)) return library
  return { ...library, workingId: id }
}

export function markPlanEntryPassed(library: PlanLibraryState, id: string, seq: number): PlanLibraryState {
  return {
    ...library,
    entries: library.entries.map((entry) =>
      entry.id === id ? { ...entry, passed: true, passedSeq: seq } : entry,
    ),
  }
}

export function selectPassedPlanCandidates(library: PlanLibraryState): PlanLibraryEntry[] {
  return library.entries.filter((entry) => entry.passed)
}

/** 场景变化：只把旧记录标为 stale，原评估与轨迹保留。 */
export function markReviewsStale(
  records: readonly PlanReviewRecord[],
  sceneRevision: number,
  reason: string,
): PlanReviewRecord[] {
  let changed = false
  const next = records.map((record) => {
    if (record.stale || record.sceneRevision >= sceneRevision) return record
    changed = true
    return { ...record, stale: true, staleReason: reason }
  })
  return changed ? next : [...records]
}

export function latestReviewForPlan(
  records: readonly PlanReviewRecord[],
  planId: string | null,
  includeStale = true,
): PlanReviewRecord | null {
  if (!planId) return null
  for (let index = records.length - 1; index >= 0; index -= 1) {
    const record = records[index]
    if (record.planId !== planId) continue
    if (!includeStale && record.stale) continue
    return record
  }
  return null
}

/** 当前可正常执行许可的唯一判定入口：复核结果本身 + 取放绑定一致 + 记录未过期。 */
export function reviewNormalExecution(record: PlanReviewRecord | null): boolean {
  if (!record || record.stale) return false
  if (record.mismatch && !record.mismatch.match) return false
  return record.evaluation.permit.normalExecution === true
}

export function planFingerprint(plan: MotionPlan): string {
  // 稳定、无依赖的轻量指纹：用 JSON 内容本身比较，避免循环引用（方案是纯数据）。
  let hash = 0xcbf29ce484222325n
  const text = JSON.stringify(plan)
  for (let index = 0; index < text.length; index += 1) {
    hash ^= BigInt(text.charCodeAt(index))
    hash = (hash * 0x100000001b3n) & 0xffffffffffffffffn
  }
  return hash.toString(16).padStart(16, '0')
}
