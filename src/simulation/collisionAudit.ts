/**
 * V0.1-4 几何碰撞与采样边界审计工具（无渲染、无浏览器依赖）。
 *
 * 本模块**不实现新的碰撞几何**：每个样本都逐点调用生产入口
 * `src/simulation/collision.ts` 的 `inspectArmCollisions`，完全沿用当前的精细碰撞模型
 * （与渲染同源的连杆凸包 + OBB SAT + GJK + 相邻铰接关节鼓包平面裁剪）。
 * 这里只做三件事：
 *   1. 把逐样本的真实命中按对象对聚合成可序列化的 `CollisionEvent`；
 *   2. 对关节空间线段做确定性的等时间/等参数采样并返回事件与耗时；
 *   3. 提供二分谓词边界的通用小工具，供固定算例定位真实翻转点。
 *
 * 事件语义：`firstSampleIndex/lastSampleIndex/firstTime/lastTime` 是**实际检测到命中的
 * 样本闭区间**（命中样本连续），不是连续时间穿透的精确起止。粗采样可能整段漏检，
 * 也可能只得到一个向命中区间内部收缩的估计；本模块只保留实际检测到的对象对，不做外推。
 */
import {
  buildStaticColliders,
  inspectArmCollisions,
  type ArmCollisionHit,
  type ArmCollisionOptions,
} from './collision'

export type CollisionTargetKind = ArmCollisionHit['targetKind']

/** 生产入口当前默认接触/穿透容差（m）。`obbOverlaps(a, b)` 的默认值即此常数。 */
export const COLLISION_CONTACT_TOLERANCE = 0.0008

/** 本次审计使用的生产碰撞模型标识（仅用于记录配置，不参与计算）。 */
export const COLLISION_MODEL =
  'fine convex hulls (rendering共享轮廓) + OBB SAT (obbOverlaps) + GJK convex-vs-OBB / convex-vs-convex + adjacent-hinge housing-plane clip'

/** 每个样本真实调用的碰撞入口。 */
export const COLLISION_ENTRY = 'inspectArmCollisions'

/** 事件区间语义标记：检测命中样本的闭区间。 */
export const COLLISION_EVENT_INTERVAL_KIND = 'detected-hit-samples'

/** `inspectArmCollisions` 的参数去掉 `joints`；调用方只需逐样本提供 `joints`。 */
export type CollisionQuery = Omit<ArmCollisionOptions, 'joints'>

export interface CollisionSample {
  joints: readonly number[]
  /** 秒；缺省时由 `detectCollisionEvents` 按 `timeStepSeconds`（默认 1）推导。 */
  time?: number
}

export interface CollisionEventBracket {
  /** 命中段之前紧邻的自由样本；段从序列首样本开始时为 null。 */
  beforeSampleIndex: number | null
  beforeTime: number | null
  /** 命中段之后紧邻的自由样本；段在序列末样本结束时为 null。 */
  afterSampleIndex: number | null
  afterTime: number | null
  /** 前后都有自由样本（即事件在采样序列内部闭合，不贴序列边界）。 */
  fullyBracketed: boolean
}

/**
 * 一个连续检测命中段的可序列化事件。
 * `hitSampleIndices` 为恰好命中该对象对的样本下标（由构造保证连续）。
 */
export interface CollisionEvent {
  /** 确定性 ID：`source×targetId:targetKind@firstSampleIndex-lastSampleIndex`。 */
  id: string
  source: string
  targetId: string
  targetKind: CollisionTargetKind
  firstSampleIndex: number
  lastSampleIndex: number
  firstTime: number
  lastTime: number
  /** `lastTime - firstTime`；单样本事件为 0。 */
  spanSeconds: number
  /** 命中该对象对的样本数（= hitSampleIndices.length = lastSampleIndex - firstSampleIndex + 1）。 */
  hitSamples: number
  hitSampleIndices: number[]
  /** 命中段之前有多少个样本（这些样本对该对象对自由）。 */
  freeSamplesBefore: number
  /** 命中段之后有多少个样本（这些样本对该对象对自由）。 */
  freeSamplesAfter: number
  /** 事件触碰采样序列首样本：真实命中可能延伸到 t=0 之前，不能当作精确起点。 */
  touchesSequenceStart: boolean
  /** 事件触碰采样序列末样本：真实命中可能延伸到末样本之后，不能当作精确终点。 */
  touchesSequenceEnd: boolean
  bracket: CollisionEventBracket
  /** 明确声明区间是“检测命中样本区间”，不是连续时间精确穿透起止。 */
  intervalKind: typeof COLLISION_EVENT_INTERVAL_KIND
}

export interface CollisionPairSummary {
  source: string
  targetId: string
  targetKind: CollisionTargetKind
  /** 命中该对象对的样本数（一个样本只计一次，即使生产入口返回重复记录）。 */
  hitSamples: number
  eventCount: number
}

export interface AggregatedCollisionResult {
  events: CollisionEvent[]
  sampleCount: number
  /** 至少命中一个对象对的样本数。 */
  hitSampleCount: number
  freeSampleCount: number
  /** 至少命中一个对象对的样本下标（升序）。 */
  hitSampleIndices: number[]
  /** 实际检测到的对象对汇总，按 source、targetId、targetKind 排序。 */
  pairs: CollisionPairSummary[]
  /** 便于直接比较的稳定标签列表：`source×targetId:targetKind`。 */
  distinctPairs: string[]
  /**
   * 说明字段：事件只来自逐样本真实检测结果；无外推字段、无插值起止。
   */
  semantics: 'observed-hit-samples-only'
}

/** 稳定标签：`source×targetId:targetKind`。 */
export function collisionPairLabel(
  hit: Pick<ArmCollisionHit, 'source' | 'targetId' | 'targetKind'>,
): string {
  return `${hit.source}×${hit.targetId}:${hit.targetKind}`
}

function pairKey(hit: Pick<ArmCollisionHit, 'source' | 'targetId' | 'targetKind'>): string {
  return `${hit.source}\u0000${hit.targetId}\u0000${hit.targetKind}`
}

interface OpenEvent {
  source: string
  targetId: string
  targetKind: CollisionTargetKind
  firstSampleIndex: number
  lastSampleIndex: number
  firstTime: number
  lastTime: number
  hitSampleIndices: number[]
  beforeIndex: number | null
}

interface ClosedEvent {
  source: string
  targetId: string
  targetKind: CollisionTargetKind
  firstSampleIndex: number
  lastSampleIndex: number
  firstTime: number
  lastTime: number
  hitSampleIndices: number[]
  beforeIndex: number | null
  afterIndex: number | null
}

function compareEvents(a: ClosedEvent, b: ClosedEvent): number {
  return (
    a.firstSampleIndex - b.firstSampleIndex ||
    (a.source < b.source ? -1 : a.source > b.source ? 1 : 0) ||
    (a.targetId < b.targetId ? -1 : a.targetId > b.targetId ? 1 : 0) ||
    (a.targetKind < b.targetKind ? -1 : a.targetKind > b.targetKind ? 1 : 0) ||
    a.lastSampleIndex - b.lastSampleIndex
  )
}

/**
 * 纯聚合函数：把逐样本的真实 `ArmCollisionHit[]` 序列按
 * `(source, targetId, targetKind)` 聚合为连续命中事件。
 *
 * - 同一对象对连续命中（相邻样本下标连续）合并为一个事件；
 * - 命中被一个自由样本打断，则拆成两个事件（`bracket` 记录打断的自由样本）；
 * - 只接受传入的真实检测结果，不生成任何未检测到的对象对；
 * - 输出按 `firstSampleIndex → source → targetId → targetKind → lastSampleIndex` 确定性排序。
 *
 * 事件里的首末时间取自 `times`；其含义是检测命中样本的边界，不是精确连续时间穿透边界。
 */
export function aggregateCollisionEvents(
  hitsPerSample: readonly (readonly ArmCollisionHit[])[],
  times: readonly number[],
): AggregatedCollisionResult {
  const sampleCount = hitsPerSample.length
  if (times.length !== sampleCount) {
    throw new Error(`aggregateCollisionEvents: times.length (${times.length}) !== hitsPerSample.length (${sampleCount})`)
  }
  for (let index = 0; index < times.length; index += 1) {
    if (!Number.isFinite(times[index])) throw new Error(`aggregateCollisionEvents: non-finite time at sample ${index}`)
  }

  const active = new Map<string, OpenEvent>()
  const closed: ClosedEvent[] = []
  const hitSampleIndices: number[] = []

  const close = (open: OpenEvent, afterIndex: number | null): void => {
    closed.push({
      source: open.source,
      targetId: open.targetId,
      targetKind: open.targetKind,
      firstSampleIndex: open.firstSampleIndex,
      lastSampleIndex: open.lastSampleIndex,
      firstTime: open.firstTime,
      lastTime: open.lastTime,
      hitSampleIndices: open.hitSampleIndices,
      beforeIndex: open.beforeIndex,
      afterIndex,
    })
  }

  for (let sampleIndex = 0; sampleIndex < sampleCount; sampleIndex += 1) {
    // 生产入口会按对象对去重；这里仍按对去重一次，避免任何重复记录把 hitSamples 计多。
    const current = new Map<string, ArmCollisionHit>()
    for (const hit of hitsPerSample[sampleIndex]) current.set(pairKey(hit), hit)
    const time = times[sampleIndex]
    if (current.size > 0) hitSampleIndices.push(sampleIndex)

    // 先关闭本样本未再命中的活动事件：本样本就是它们之后的紧邻自由样本。
    for (const [key, open] of [...active]) {
      if (!current.has(key)) {
        close(open, sampleIndex)
        active.delete(key)
      }
    }

    for (const [key, hit] of current) {
      const open = active.get(key)
      if (open) {
        open.lastSampleIndex = sampleIndex
        open.lastTime = time
        open.hitSampleIndices.push(sampleIndex)
      } else {
        // 事件起始样本 i>0 时，i-1 必然是该对象对的自由样本（否则仍在上一个活动事件中）。
        active.set(key, {
          source: hit.source,
          targetId: hit.targetId,
          targetKind: hit.targetKind,
          firstSampleIndex: sampleIndex,
          lastSampleIndex: sampleIndex,
          firstTime: time,
          lastTime: time,
          hitSampleIndices: [sampleIndex],
          beforeIndex: sampleIndex > 0 ? sampleIndex - 1 : null,
        })
      }
    }
  }

  // 序列结束时仍未闭合的事件：之后没有自由样本，属于未夹住（可能延续到采样范围之外）。
  for (const open of active.values()) close(open, null)

  closed.sort(compareEvents)

  const events: CollisionEvent[] = closed.map((item) => {
    const beforeSampleIndex = item.beforeIndex
    const afterSampleIndex = item.afterIndex
    return {
      id: `${item.source}×${item.targetId}:${item.targetKind}@${item.firstSampleIndex}-${item.lastSampleIndex}`,
      source: item.source,
      targetId: item.targetId,
      targetKind: item.targetKind,
      firstSampleIndex: item.firstSampleIndex,
      lastSampleIndex: item.lastSampleIndex,
      firstTime: item.firstTime,
      lastTime: item.lastTime,
      spanSeconds: item.lastTime - item.firstTime,
      hitSamples: item.hitSampleIndices.length,
      hitSampleIndices: item.hitSampleIndices,
      freeSamplesBefore: item.firstSampleIndex,
      freeSamplesAfter: sampleCount - 1 - item.lastSampleIndex,
      touchesSequenceStart: item.firstSampleIndex === 0,
      touchesSequenceEnd: item.lastSampleIndex === sampleCount - 1,
      bracket: {
        beforeSampleIndex,
        beforeTime: beforeSampleIndex === null ? null : times[beforeSampleIndex],
        afterSampleIndex,
        afterTime: afterSampleIndex === null ? null : times[afterSampleIndex],
        fullyBracketed: beforeSampleIndex !== null && afterSampleIndex !== null,
      },
      intervalKind: COLLISION_EVENT_INTERVAL_KIND,
    }
  })

  const pairMap = new Map<string, CollisionPairSummary>()
  for (const event of events) {
    const key = `${event.source}\u0000${event.targetId}\u0000${event.targetKind}`
    const existing = pairMap.get(key)
    if (existing) {
      existing.eventCount += 1
      existing.hitSamples += event.hitSamples
    } else {
      pairMap.set(key, {
        source: event.source,
        targetId: event.targetId,
        targetKind: event.targetKind,
        hitSamples: event.hitSamples,
        eventCount: 1,
      })
    }
  }
  const pairs = [...pairMap.values()].sort((a, b) => {
    if (a.source !== b.source) return a.source < b.source ? -1 : 1
    if (a.targetId !== b.targetId) return a.targetId < b.targetId ? -1 : 1
    return a.targetKind < b.targetKind ? -1 : a.targetKind > b.targetKind ? 1 : 0
  })

  return {
    events,
    sampleCount,
    hitSampleCount: hitSampleIndices.length,
    freeSampleCount: sampleCount - hitSampleIndices.length,
    hitSampleIndices,
    pairs,
    distinctPairs: pairs.map((pair) => `${pair.source}×${pair.targetId}:${pair.targetKind}`),
    semantics: 'observed-hit-samples-only',
  }
}

export interface DetectCollisionEventsInput {
  /** 逐样本关节角；可带 `time`（秒），也可省略并交给 `timeStepSeconds` 推导。 */
  samples: readonly CollisionSample[]
  /** `inspectArmCollisions` 的公共参数（robot/cell/aperture/assets/staticColliders/...），不含 joints。 */
  query: CollisionQuery
  /** 仅用于没有自带 `time` 的样本：time = index * timeStepSeconds。默认 1。 */
  timeStepSeconds?: number
}

export interface DetectCollisionEventsResult extends AggregatedCollisionResult {
  times: number[]
  /** 本函数内逐样本真实调用 `inspectArmCollisions` 与聚合的总耗时（ms）。 */
  elapsedMs: number
}

/**
 * 对采样序列逐样本调用真实 `inspectArmCollisions`（强制 `stopAtFirstHit=false`，
 * 以便一个样本同时记录的多个对象对都进入事件），再用 `aggregateCollisionEvents` 聚合。
 */
export function detectCollisionEvents(input: DetectCollisionEventsInput): DetectCollisionEventsResult {
  const started = performance.now()
  const fallbackStep = input.timeStepSeconds ?? 1
  const times = input.samples.map((sample, index) => sample.time ?? index * fallbackStep)
  const hitsPerSample = input.samples.map((sample) =>
    inspectArmCollisions({
      ...input.query,
      joints: sample.joints,
      stopAtFirstHit: false,
    }),
  )
  const aggregated = aggregateCollisionEvents(hitsPerSample, times)
  return { ...aggregated, times, elapsedMs: performance.now() - started }
}

export interface JointSweepSpec {
  /** 关节空间线段起点（rad，顺序同 robot.joints）。 */
  from: readonly number[]
  /** 关节空间线段终点（rad）。 */
  to: readonly number[]
  /** 整段时长（s，> 0）。 */
  durationSeconds: number
  /** 显式样本数（≥ 2，含两端点）；与 `timeStepSeconds` 二选一。 */
  sampleCount?: number
  /** 等时间步长（s）；若不能整除 duration，则末尾补一个 duration 样本（此时 uniformTimeStep=false）。 */
  timeStepSeconds?: number
}

export interface JointSweepSample extends CollisionSample {
  index: number
  time: number
  joints: number[]
}

export interface BuiltJointSweep {
  samples: JointSweepSample[]
  sampleCount: number
  /** 实际平均步长 duration/(sampleCount-1)；等间隔时等于请求步长。 */
  timeStepSeconds: number
  requestedTimeStepSeconds: number | null
  uniformTimeStep: boolean
}

function resolveSweepTimes(
  durationSeconds: number,
  sampleCount: number | undefined,
  requestedTimeStepSeconds: number | undefined,
): { times: number[]; uniformTimeStep: boolean } {
  if (!Number.isFinite(durationSeconds) || durationSeconds <= 0) {
    throw new Error(`buildJointSweepSamples: durationSeconds must be a finite positive number, got ${durationSeconds}`)
  }
  if (sampleCount !== undefined) {
    if (!Number.isInteger(sampleCount) || sampleCount < 2) {
      throw new Error(`buildJointSweepSamples: sampleCount must be an integer >= 2, got ${sampleCount}`)
    }
    const times = Array.from({ length: sampleCount }, (_, index) => (durationSeconds * index) / (sampleCount - 1))
    times[times.length - 1] = durationSeconds
    return { times, uniformTimeStep: true }
  }
  if (requestedTimeStepSeconds === undefined || !Number.isFinite(requestedTimeStepSeconds) || requestedTimeStepSeconds <= 0) {
    throw new Error('buildJointSweepSamples: provide sampleCount or a finite positive timeStepSeconds')
  }
  // 对可整除的情况吸收浮点误差（如 2 / 0.0005）；不足一个步长的尾部补上端点。
  const intervals = Math.max(1, Math.floor(durationSeconds / requestedTimeStepSeconds + 1e-9))
  const times = Array.from({ length: intervals + 1 }, (_, index) => Math.min(durationSeconds, index * requestedTimeStepSeconds))
  if (durationSeconds - times[times.length - 1] > 1e-9) times.push(durationSeconds)
  times[0] = 0
  times[times.length - 1] = durationSeconds
  const meanStep = durationSeconds / (times.length - 1)
  const uniformTimeStep = times.every((time, index) => index === 0 || Math.abs(time - times[index - 1] - meanStep) <= 1e-9)
  return { times, uniformTimeStep }
}

/**
 * 构造沿关节空间线段均匀参数（=等时间）的确定性样本，始终包含 `t=0` 与 `t=duration`。
 * 关节角用 `from + (to - from) * (time / duration)` 计算，避免逐样本累加误差。
 */
export function buildJointSweepSamples(spec: JointSweepSpec): BuiltJointSweep {
  if (spec.from.length !== spec.to.length) {
    throw new Error(`buildJointSweepSamples: from.length (${spec.from.length}) !== to.length (${spec.to.length})`)
  }
  for (const value of [...spec.from, ...spec.to]) {
    if (!Number.isFinite(value)) throw new Error('buildJointSweepSamples: joints must be finite numbers')
  }
  const { times, uniformTimeStep } = resolveSweepTimes(spec.durationSeconds, spec.sampleCount, spec.timeStepSeconds)
  const samples: JointSweepSample[] = times.map((time, index) => {
    const fraction = time / spec.durationSeconds
    return {
      index,
      time,
      joints: spec.from.map((value, jointIndex) => value + (spec.to[jointIndex] - value) * fraction),
    }
  })
  // 端点逐位取输入值，避免 fraction 舍入导致的末位漂移。
  samples[0].joints = [...spec.from]
  samples[samples.length - 1].joints = [...spec.to]
  return {
    samples,
    sampleCount: samples.length,
    timeStepSeconds: spec.durationSeconds / (samples.length - 1),
    requestedTimeStepSeconds: spec.timeStepSeconds ?? null,
    uniformTimeStep,
  }
}

export interface SweepJointSegmentInput extends JointSweepSpec, CollisionQuery {
  /** 计时重复次数（同一输入、同一循环）；默认 1。 */
  repeats?: number
  /** 计时前对同一输入执行的预热门数（不计入结果）；默认 0。 */
  warmupRuns?: number
}

export interface SweepTiming {
  repeats: number
  warmupRuns: number
  runsMs: number[]
  medianMs: number
  meanMs: number
  minMs: number
  maxMs: number
}

export interface JointSweepConfig {
  entry: typeof COLLISION_ENTRY
  collisionModel: string
  toleranceMeters: number
  robotId: string
  cellId: string
  from: number[]
  to: number[]
  durationSeconds: number
  sampleCount: number
  /** 实际平均步长 duration/(sampleCount-1)。 */
  timeStepSeconds: number
  requestedTimeStepSeconds: number | null
  uniformTimeStep: boolean
  aperture: number
  stopAtFirstHit: false
  assetIds: string[]
  staticColliderSource: 'explicit' | 'default-buildStaticColliders'
  staticColliderIds: string[]
  ignoreArmAssetIds: string[]
  ignoreGripperAssetIds: string[]
  ignoreStaticIds: string[]
  hasCarried: boolean
}

export interface JointSweepResult extends AggregatedCollisionResult {
  config: JointSweepConfig
  /** 实际送检的确定性样本（含两端点）。 */
  samples: JointSweepSample[]
  /** 计时中位数（ms）；repeats=1 时即唯一一次计时。 */
  elapsedMs: number
  timing: SweepTiming
}

/**
 * 对关节空间线段做确定性的等参数/等时间采样，逐样本调用真实 `inspectArmCollisions`，
 * 返回事件、样本、配置与计时。
 *
 * 计时口径：`samples` 只构造一次；每次 repeat 都对**同一批 samples** 执行相同循环
 * （逐样本调用生产入口 + 聚合成事件）。`warmupRuns` 次同输入循环不计入 `runsMs`。
 * `elapsedMs` 为各次计时的中位数。`stopAtFirstHit` 始终强制为 false（否则多对象对事件不全），
 * 并在 config 中明确记录。
 */
export function sweepJointSegment(input: SweepJointSegmentInput): JointSweepResult {
  const {
    from,
    to,
    durationSeconds,
    sampleCount: requestedSampleCount,
    timeStepSeconds: requestedTimeStepSeconds,
    repeats = 1,
    warmupRuns = 0,
    ...query
  } = input
  if (!Number.isInteger(repeats) || repeats < 1) {
    throw new Error(`sweepJointSegment: repeats must be an integer >= 1, got ${repeats}`)
  }
  if (!Number.isInteger(warmupRuns) || warmupRuns < 0) {
    throw new Error(`sweepJointSegment: warmupRuns must be an integer >= 0, got ${warmupRuns}`)
  }
  const built = buildJointSweepSamples({
    from,
    to,
    durationSeconds,
    sampleCount: requestedSampleCount,
    timeStepSeconds: requestedTimeStepSeconds,
  })
  const evaluationQuery: CollisionQuery = { ...query, stopAtFirstHit: false }

  for (let warmup = 0; warmup < warmupRuns; warmup += 1) {
    detectCollisionEvents({ samples: built.samples, query: evaluationQuery })
  }

  const runsMs: number[] = []
  let last: DetectCollisionEventsResult | null = null
  for (let repeat = 0; repeat < repeats; repeat += 1) {
    last = detectCollisionEvents({ samples: built.samples, query: evaluationQuery })
    runsMs.push(last.elapsedMs)
  }
  if (!last) throw new Error('sweepJointSegment: no measured run')
  const sorted = [...runsMs].sort((a, b) => a - b)
  const medianMs =
    sorted.length % 2 === 1
      ? sorted[(sorted.length - 1) / 2]
      : (sorted[sorted.length / 2 - 1] + sorted[sorted.length / 2]) / 2
  const meanMs = runsMs.reduce((sum, value) => sum + value, 0) / runsMs.length
  const timing: SweepTiming = {
    repeats,
    warmupRuns,
    runsMs,
    medianMs,
    meanMs,
    minMs: sorted[0],
    maxMs: sorted[sorted.length - 1],
  }
  const config: JointSweepConfig = {
    entry: COLLISION_ENTRY,
    collisionModel: COLLISION_MODEL,
    toleranceMeters: COLLISION_CONTACT_TOLERANCE,
    robotId: query.robot.id,
    cellId: query.cell.id,
    from: [...from],
    to: [...to],
    durationSeconds,
    sampleCount: built.sampleCount,
    timeStepSeconds: built.timeStepSeconds,
    requestedTimeStepSeconds: built.requestedTimeStepSeconds,
    uniformTimeStep: built.uniformTimeStep,
    aperture: query.aperture,
    stopAtFirstHit: false,
    assetIds: (query.assets ?? []).map((asset) => asset.id),
    staticColliderSource: query.staticColliders === undefined ? 'default-buildStaticColliders' : 'explicit',
    staticColliderIds: (query.staticColliders ?? buildStaticColliders(query.cell)).map((collider) => collider.id),
    ignoreArmAssetIds: [...(query.ignoreArmAssetIds ?? [])],
    ignoreGripperAssetIds: [...(query.ignoreGripperAssetIds ?? [])],
    ignoreStaticIds: [...(query.ignoreStaticIds ?? [])],
    hasCarried: Boolean(query.carried),
  }
  return {
    config,
    samples: built.samples,
    events: last.events,
    sampleCount: last.sampleCount,
    hitSampleCount: last.hitSampleCount,
    freeSampleCount: last.freeSampleCount,
    hitSampleIndices: last.hitSampleIndices,
    pairs: last.pairs,
    distinctPairs: last.distinctPairs,
    semantics: last.semantics,
    elapsedMs: medianMs,
    timing,
  }
}

export interface BoundaryBisectionResult {
  /** 与输入 `lo` 同侧（同谓词结果）的最终端点。 */
  lo: number
  /** 与输入 `hi` 同侧（同谓词结果）的最终端点。 */
  hi: number
  /** 最终二分中点，即翻转边界估计。 */
  mid: number
  loResult: boolean
  hiResult: boolean
  iterations: number
}

/**
 * 二分定位单调布尔谓词的翻转点：要求 `predicate(lo) !== predicate(hi)`。
 * 返回时 `lo`/`hi` 仍保持各自的布尔结果，`mid` 为两者中点。
 * 用于在**真实碰撞入口**的命中谓词上定位阈值（不是解析公式）。
 */
export function bisectPredicateBoundary(
  predicate: (value: number) => boolean,
  lo: number,
  hi: number,
  iterations = 60,
): BoundaryBisectionResult {
  if (!Number.isFinite(lo) || !Number.isFinite(hi) || lo === hi) {
    throw new Error(`bisectPredicateBoundary: invalid bracket [${lo}, ${hi}]`)
  }
  if (!Number.isInteger(iterations) || iterations < 1) {
    throw new Error(`bisectPredicateBoundary: iterations must be an integer >= 1, got ${iterations}`)
  }
  let left = lo
  let right = hi
  const leftResult = predicate(left)
  const rightResult = predicate(right)
  if (leftResult === rightResult) {
    throw new Error(`bisectPredicateBoundary: predicate(${lo}) === predicate(${hi}) === ${leftResult}; no boundary to bisect`)
  }
  for (let iteration = 0; iteration < iterations; iteration += 1) {
    const middle = (left + right) / 2
    if (middle === left || middle === right) break
    const result = predicate(middle)
    if (result === leftResult) left = middle
    else right = middle
  }
  return {
    lo: left,
    hi: right,
    mid: (left + right) / 2,
    loResult: leftResult,
    hiResult: rightResult,
    iterations,
  }
}
