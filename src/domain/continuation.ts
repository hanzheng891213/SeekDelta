import type { MotionPlan } from './motionPlan'
import type { CandidateEvaluation } from '../simulation/resultContract'

/**
 * V2.0-5 A「部分轨迹续教」的纯领域层。
 *
 * 原则：
 * - 只有存在真实末态且必要状态齐全时，才允许从“最后有效采样点”继续；
 * - 部分候选不保留完整序列的夹持变换（pickToolQuaternion / pickObjectQuaternion），
 *   夹持中的活动工件位姿也无从还原，因此默认回退到“最近的完整指令边界”；
 * - 没有样本时只允许从明确初态新建（不续教）；
 * - 中断在指令内部时显式切分可表示前段（新 ID + sourceCommandIds 保留来源），
 *   原指令保留为失败 / 剩余动作，不把最后采样点直接替换成原指令终点。
 */

export type ContinuationWorkpiece = 'bin' | 'gripped' | 'placed'

export interface ContinuationAnchor {
  kind: 'sample' | 'boundary'
  joints: number[]
  aperture: number
  workpiece: ContinuationWorkpiece
  phase: string
  commandId: string | null
  commandIndex: number | null
  stepIndex: number | null
  stepId: string | null
  /** 样本在部分候选 samples 中的下标（边界锚点同样指向该样本）。 */
  sampleIndex: number | null
  time: number | null
}

export interface ContinuationAvailability {
  available: boolean
  reasons: string[]
  missingState: string[]
  anchors: ContinuationAnchor[]
  preferred: ContinuationAnchor | null
  fallbackReason: string | null
}

function unavailable(reasons: string[], missingState: string[] = []): ContinuationAvailability {
  return { available: false, reasons, missingState, anchors: [], preferred: null, fallbackReason: null }
}

/**
 * 分析当前评估结果能否进入续教。`plan` 轮次可选：用于给边界锚点补 commandId。
 */
export function analyzeContinuation(
  evaluation: Pick<CandidateEvaluation, 'candidate'> | null,
  plan?: MotionPlan | null,
): ContinuationAvailability {
  if (!evaluation) return unavailable(['尚无评估结果，不能从此处继续示教。'])
  const candidate = evaluation.candidate
  if (candidate.generation === 'complete') {
    return unavailable(['当前候选生成完整，没有需要续教的中断。'])
  }
  if (candidate.generation === 'none' || !candidate.partial || candidate.partial.samples.length === 0) {
    return unavailable(['没有可用的已生成样本，只能从明确初态新建。'])
  }
  const partial = candidate.partial
  const missingState: string[] = []
  const last = partial.lastValidPose
  if (!last) {
    missingState.push('最后有效姿态')
  } else {
    if (!Array.isArray(last.joints) || last.joints.length === 0) missingState.push('关节角')
    if (typeof last.aperture !== 'number' || !Number.isFinite(last.aperture)) missingState.push('夹爪开度')
    if (!['bin', 'gripped', 'placed'].includes(last.workpiece)) missingState.push('工件状态')
    if (typeof last.phase !== 'string') missingState.push('阶段')
  }
  const sequence = candidate.sequence
  const attachmentKnown = Boolean(
    sequence && sequence.pickToolQuaternion && sequence.pickObjectQuaternion,
  )
  const gripping = last?.workpiece === 'gripped'
  if (gripping && !attachmentKnown) {
    missingState.push('夹持关系（工具-工件相对姿态 pickToolQuaternion / pickObjectQuaternion）')
    missingState.push('夹持中的活动工件位姿')
  }

  const interruption = candidate.interruption
  const maxStep = partial.samples.reduce((max, sample) => Math.max(max, sample.stepIndex), -1)
  const interruptIndex = interruption?.commandIndex ?? maxStep + 1
  const boundaryIndex = interruptIndex - 1
  let boundary: ContinuationAnchor | null = null
  if (boundaryIndex >= 0) {
    let chosenIndex = -1
    let chosenStep = -1
    for (let index = 0; index < partial.samples.length; index += 1) {
      const sample = partial.samples[index]
      if (sample.stepIndex <= boundaryIndex && sample.stepIndex >= chosenStep) {
        chosenStep = sample.stepIndex
        chosenIndex = index
      }
    }
    if (chosenIndex >= 0) {
      const sample = partial.samples[chosenIndex]
      boundary = {
        kind: 'boundary',
        joints: [...sample.joints],
        aperture: sample.aperture,
        workpiece: sample.workpiece,
        phase: sample.phase,
        commandId: plan?.commands[boundaryIndex]?.id ?? null,
        commandIndex: boundaryIndex,
        stepIndex: sample.stepIndex,
        stepId: plan?.commands[boundaryIndex]?.id ?? null,
        sampleIndex: chosenIndex,
        time: sample.time,
      }
    }
  }

  let sampleAnchor: ContinuationAnchor | null = null
  if (missingState.length === 0 && last) {
    sampleAnchor = {
      kind: 'sample',
      joints: [...last.joints],
      aperture: last.aperture,
      workpiece: last.workpiece,
      phase: last.phase,
      commandId: last.stepId,
      commandIndex: typeof last.stepIndex === 'number' ? last.stepIndex : null,
      stepIndex: last.stepIndex,
      stepId: last.stepId,
      sampleIndex: last.sampleIndex,
      time: last.time,
    }
  }

  const anchors = [boundary, sampleAnchor].filter((anchor): anchor is ContinuationAnchor => anchor !== null)
  if (anchors.length === 0) {
    return {
      available: false,
      reasons: [
        `缺少可续教的锚点状态：${missingState.join('、') || '无样本锚点'}；且没有更早的完整指令边界可回退。`,
      ],
      missingState,
      anchors: [],
      preferred: null,
      fallbackReason: null,
    }
  }
  const preferred = sampleAnchor ?? boundary
  const fallbackReason =
    sampleAnchor === null && boundary !== null
      ? `中断帧缺少必要状态：${missingState.join('、')}；只能回退到最近的完整指令边界 ${boundary.commandId ?? `#${boundary.commandIndex}`}（样本 ${boundary.sampleIndex}）。`
      : null
  return {
    available: true,
    reasons: [],
    missingState,
    anchors,
    preferred,
    fallbackReason,
  }
}

export interface ContinuationWorkingCopy {
  plan: MotionPlan
  mode: 'boundary' | 'split-prefix'
  anchor: ContinuationAnchor
  prefixCommandIds: string[]
  splitCommandId: string | null
  /** 边界之后保留的指令（含失败指令与未完成目标）；续教从锚点替换或连接它们。 */
  retainedCommandIds: string[]
  notes: string[]
}

export interface ContinuationCopyResult {
  ok: boolean
  error: string | null
  copy: ContinuationWorkingCopy | null
}

function clone<T>(value: T): T {
  return JSON.parse(JSON.stringify(value)) as T
}

function uniqueId(plan: MotionPlan, base: string): string {
  const existing = new Set(plan.commands.map((command) => command.id))
  let candidate = base
  let index = 1
  while (existing.has(candidate)) {
    index += 1
    candidate = `${base}-${index}`
  }
  return candidate
}

/**
 * 从原失败运行复制工作副本：
 * - boundary 锚点：原方案指令全部保留（原 ID 不变），仅换新方案 ID 与续教关联；
 * - sample 锚点（指标称关节 / 夹持状态齐全、且中断在 MoveJ 内部）：显式切分可表示前段，
 *   新前缀指令带 sourceCommandIds；原失败指令保留在后；MoveL / Gripper 内部不可切分，
 *   要求改选最近的完整指令边界。
 */
export function createContinuationWorkingCopy(
  plan: MotionPlan,
  anchor: ContinuationAnchor,
  options: { newPlanId: string },
): ContinuationCopyResult {
  if (!options.newPlanId || options.newPlanId === plan.id) {
    return { ok: false, error: '续教工作副本需要新的方案 ID（不能覆盖原方案）。', copy: null }
  }
  const copy = clone(plan)
  copy.id = options.newPlanId
  copy.name = `${plan.name} · 续教副本`

  if (anchor.kind === 'boundary') {
    if (anchor.commandIndex === null || anchor.commandIndex < 0 || anchor.commandIndex >= plan.commands.length) {
      return { ok: false, error: '边界锚点没有可定位的指令下标。', copy: null }
    }
    copy.continuationOf = {
      planId: plan.id,
      mode: 'boundary',
      anchorCommandId: anchor.commandId,
      anchorSampleIndex: anchor.sampleIndex,
    }
    return {
      ok: true,
      error: null,
      copy: {
        plan: copy,
        mode: 'boundary',
        anchor: clone(anchor),
        prefixCommandIds: plan.commands.slice(0, anchor.commandIndex + 1).map((command) => command.id),
        splitCommandId: null,
        retainedCommandIds: plan.commands.slice(anchor.commandIndex + 1).map((command) => command.id),
        notes: [
          `沿用最近的完整指令边界（${anchor.commandId ?? `#${anchor.commandIndex}`}）；原失败指令与剩余动作保持不变，等待从锚点插教 / 替换 / 连接。`,
        ],
      },
    }
  }

  // sample 锚点：只有 MoveJ 指令内部可以显式切分可表示前段。
  if (anchor.commandIndex === null || anchor.commandIndex < 0 || anchor.commandIndex >= plan.commands.length) {
    return { ok: false, error: '采样锚点没有可定位的指令下标，无法切分前段。', copy: null }
  }
  const command = plan.commands[anchor.commandIndex]
  if (command.kind !== 'MoveJ') {
    return {
      ok: false,
      error: `中断帧位于 ${command.kind}（${command.id}）内部，无法在不改变工艺的前提下显式切分；请改选最近的完整指令边界。`,
      copy: null,
    }
  }
  if (anchor.joints.some((value) => !Number.isFinite(value)) || anchor.joints.length !== command.targetJoints.length) {
    return { ok: false, error: '中断帧关节角维数或数值非法，无法切分前段。', copy: null }
  }
  const splitId = uniqueId(plan, `${command.id}-prefix`)
  const split = {
    id: splitId,
    kind: 'MoveJ' as const,
    phase: command.phase,
    label: `${command.label ?? command.id} · 中断前段`,
    targetJoints: [...anchor.joints],
    sourceCommandIds: [command.id],
  }
  copy.commands = [...copy.commands.slice(0, anchor.commandIndex), split, ...copy.commands.slice(anchor.commandIndex)]
  copy.continuationOf = {
    planId: plan.id,
    mode: 'split-prefix',
    anchorCommandId: anchor.commandId ?? command.id,
    anchorSampleIndex: anchor.sampleIndex,
  }
  return {
    ok: true,
    error: null,
    copy: {
      plan: copy,
      mode: 'split-prefix',
      anchor: clone(anchor),
      prefixCommandIds: [...plan.commands.slice(0, anchor.commandIndex).map((item) => item.id), splitId],
      splitCommandId: splitId,
      retainedCommandIds: plan.commands.slice(anchor.commandIndex).map((item) => item.id),
      notes: [
        `中断在 ${command.id} 内部：已显式切分前缀 ${splitId}（sourceCommandIds 指向 ${command.id}），原指令 ${command.id} 完整保留为失败 / 剩余动作。`,
        '切分前缀的时长未继承原指令的名义时长，需在重新编译时按实际采样重算。',
      ],
    },
  }
}
