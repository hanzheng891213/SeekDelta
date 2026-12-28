import type { OBB } from '../simulation/collision'
import { obbAxes } from '../simulation/collision'
import type { Vec3 } from './math'
import type { SupportSurface } from '../simulation/support'

/**
 * V2.0-2B / G09 支撑接触规则的纯判定层（测量值 + 允许间隙 / 穿透容差 + 判定依据）。
 *
 * 只豁免“合法支撑接触”：物体底面与一个水平支撑面（台面 / 传送带 / 料箱底 / 其他工件顶面）
 * 有正接触面积投影、且底面与支撑顶面的间隙在 [-contactToleranceM, allowedGapM] 内。
 * 过量穿透（gap < -contactToleranceM）判 violation；脱离后再接触（hadDetached）一律 violation；
 * 悬空 / 无支撑不算接触（separate 观察，不授予支撑接触豁免）。
 *
 * 本模块不做规划 / 验证接线；接入时规划与验证必须使用同一组常量与判定函数。
 */
export const SUPPORT_CONTACT_RULE_VERSION = 'seekdelta.support-contact/1' as const

export interface SupportContactRuleConfig {
  version: typeof SUPPORT_CONTACT_RULE_VERSION
  /** 穿透容差（m）：沿用验证器既有 0.8 mm 接触容差。 */
  contactToleranceM: number
  /** 允许间隙（m）：刚好接触 / 容差内扰动。 */
  allowedGapM: number
  /** 最小接触投影面积（m²）；不足视为无接触支撑。 */
  minOverlapAreaM2: number
  /** 底面四角高度差上限（m）；倾斜超过时不算稳定支撑。 */
  maxTiltSpanM: number
  basis: string
}

export const SUPPORT_CONTACT_RULES: SupportContactRuleConfig = {
  version: SUPPORT_CONTACT_RULE_VERSION,
  contactToleranceM: 0.0008,
  allowedGapM: 0.002,
  minOverlapAreaM2: 0.0002,
  maxTiltSpanM: 0.004,
  basis:
    '合法支撑接触：物体底面与同一水平支撑面的投影接触面积 ≥ 0.0002 m²、底面四角高度差 ≤ 4 mm，间隙 ∈ [-0.8 mm, +2 mm]；过量穿透（< -0.8 mm）或脱离后再接触均为违反。',
}

export type SupportContactDecision =
  | 'allowed-support'
  | 'within-gap'
  | 'no-contact'
  | 'excessive-penetration'
  | 'unsupported'
  | 'post-detach-interference'

export interface SupportContactEvaluation {
  decision: SupportContactDecision
  /** 接触本身是否属于被规则允许的合法支撑接触。 */
  allowed: boolean
  /** 是否应记为 violation（过量穿透 / 脱离后再干涉 / 倾斜失稳）。 */
  violation: boolean
  supportId: string | null
  supportKind: string | null
  /** 底面到支撑顶面的有符号间隙（m）：正值 = 间隙，负值 = 穿透；无支撑时为 null。 */
  gapM: number | null
  penetrationM: number
  contactAreaM2: number
  normal: [number, number, number]
  tiltSpanM: number
  ruleVersion: string
  toleranceM: number
  allowedGapM: number
  basis: string
  measuredAt: 'object-bottom-corners'
}

export interface SupportContactInput {
  obb: OBB
  surfaces: readonly SupportSurface[]
  config?: SupportContactRuleConfig
  /** 物体曾脱离支撑（例如被抬升）后再次进入接触 → 不允许再豁免。 */
  hadDetached?: boolean
}

export function evaluateSupportContact(input: SupportContactInput): SupportContactEvaluation {
  const config = input.config ?? SUPPORT_CONTACT_RULES
  const { obb } = input
  const axes = obbAxes(obb)
  const inset = 0.92
  const corners: Vec3[] = []
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const local: Vec3 = [sx * obb.halfExtents[0] * inset, -obb.halfExtents[1], sz * obb.halfExtents[2] * inset]
      const world: Vec3 = [0, 0, 0]
      for (let axis = 0; axis < 3; axis += 1) {
        world[axis] =
          obb.center[axis] + axes[0][axis] * local[0] + axes[1][axis] * local[1] + axes[2][axis] * local[2]
      }
      corners.push(world)
    }
  }
  const bottomY = Math.min(...corners.map((corner) => corner[1]))
  const topY = Math.max(...corners.map((corner) => corner[1]))
  const tiltSpanM = topY - bottomY
  const minX = Math.min(...corners.map((corner) => corner[0]))
  const maxX = Math.max(...corners.map((corner) => corner[0]))
  const minZ = Math.min(...corners.map((corner) => corner[2]))
  const maxZ = Math.max(...corners.map((corner) => corner[2]))

  const base = {
    normal: [0, 1, 0] as [number, number, number],
    tiltSpanM,
    ruleVersion: config.version,
    toleranceM: config.contactToleranceM,
    allowedGapM: config.allowedGapM,
    basis: config.basis,
    measuredAt: 'object-bottom-corners' as const,
  }
  const unsupported = (): SupportContactEvaluation => ({
    ...base,
    decision: 'unsupported',
    allowed: false,
    violation: false,
    supportId: null,
    supportKind: null,
    gapM: null,
    penetrationM: 0,
    contactAreaM2: 0,
  })

  let best: { surface: SupportSurface; overlapAreaM2: number } | null = null
  for (const surface of input.surfaces) {
    const overlapX = Math.max(0, Math.min(maxX, surface.maxX) - Math.max(minX, surface.minX))
    const overlapZ = Math.max(0, Math.min(maxZ, surface.maxZ) - Math.max(minZ, surface.minZ))
    const area = overlapX * overlapZ
    if (area < config.minOverlapAreaM2) continue
    if (!best || surface.topY > best.surface.topY) best = { surface, overlapAreaM2: area }
  }
  if (!best) return unsupported()

  const gapM = bottomY - best.surface.topY
  const penetrationM = Math.max(0, -gapM)
  const common = {
    ...base,
    supportId: best.surface.id,
    supportKind: best.surface.kind,
    gapM,
    penetrationM,
    contactAreaM2: best.overlapAreaM2,
  }

  if (tiltSpanM > config.maxTiltSpanM) {
    return { ...common, decision: 'unsupported', allowed: false, violation: false }
  }
  if (gapM < -config.contactToleranceM) {
    return { ...common, decision: 'excessive-penetration', allowed: false, violation: true }
  }
  if (gapM > config.allowedGapM) {
    return { ...common, decision: 'no-contact', allowed: false, violation: false }
  }
  if (input.hadDetached) {
    return { ...common, decision: 'post-detach-interference', allowed: false, violation: true }
  }
  return {
    ...common,
    decision: gapM <= 0 ? 'allowed-support' : 'within-gap',
    allowed: true,
    violation: false,
  }
}

/** 汇总多帧接触判定：合法接触与违反分开（G09 的“合法支撑 / 过量穿透 / 脱离后干涉”三类）。 */
export function summarizeSupportContacts(evaluations: readonly SupportContactEvaluation[]): {
  allowedCount: number
  violationCount: number
  decisions: Partial<Record<SupportContactDecision, number>>
  maxPenetrationM: number
  allowedBySupport: Record<string, number>
  violations: Array<{ decision: SupportContactDecision; supportId: string | null; gapM: number | null }>
} {
  const decisions: Partial<Record<SupportContactDecision, number>> = {}
  const allowedBySupport: Record<string, number> = {}
  const violations: Array<{ decision: SupportContactDecision; supportId: string | null; gapM: number | null }> = []
  let allowedCount = 0
  let violationCount = 0
  let maxPenetrationM = 0
  for (const evaluation of evaluations) {
    decisions[evaluation.decision] = (decisions[evaluation.decision] ?? 0) + 1
    maxPenetrationM = Math.max(maxPenetrationM, evaluation.penetrationM)
    if (evaluation.allowed) {
      allowedCount += 1
      if (evaluation.supportId) allowedBySupport[evaluation.supportId] = (allowedBySupport[evaluation.supportId] ?? 0) + 1
    }
    if (evaluation.violation) {
      violationCount += 1
      violations.push({ decision: evaluation.decision, supportId: evaluation.supportId, gapM: evaluation.gapM })
    }
  }
  return { allowedCount, violationCount, decisions, maxPenetrationM, allowedBySupport, violations }
}
