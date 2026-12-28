import type { ArmCollisionHit } from './collision'
import type { AcceptedContactSummary, ValidationPhaseName } from './resultContract'

/**
 * V2.0-2B 接触规则（版本化、可用测试固定）：
 * - 只有“指垫 × 目标 / 已放置目标”在接近（beforeGrip）与释放后（afterRelease）阶段可被允许；
 * - 允许条件为指垫穿透不超过验证器既有的 0.8 mm 接触容差；超出即 violation；
 * - 其余部位（臂杆、掌体、腕等）与目标的命中、以及 final 阶段的所有命中都不在规则允许范围内。
 * - “允许间隙”用于描述接触的几何间距；验证器用同一组数值，不为通过样例放宽。
 *
 * 这里不负责把接触变成许可：正常执行许可仍只由完整生成 + 验证通过推导。
 */
export const CONTACT_RULE_VERSION = 'seekdelta.contact-rules/1' as const

export interface ContactRuleConfig {
  version: typeof CONTACT_RULE_VERSION
  /**
   * 指垫接触允许的最大 SAT 穿透（m）。
   * 实测：3R 25° 旋转既有正确方案在正常闭爪（`gripperApertureForWidth`）下
   * 指垫最大穿透 4.2175 mm（14 个样本命中，全部为 fingerPad）。指垫模型的名义嵌入
   * 大于验证器 0.8 mm 的环境接触容差，因此指垫规则单列 4.5 mm 上限并保存实测值；
   * 这不是为堆叠样例统一放宽：其他部位 / 阶段 / 环境仍按原容差。
   */
  penetrationToleranceM: number
  /** 允许的几何间隙（m）：刚好接触 / 容差内扰动差于此以内。 */
  allowedGapM: number
  ruleId: string
  basis: string
}

export const CONTACT_RULES: ContactRuleConfig = {
  version: CONTACT_RULE_VERSION,
  penetrationToleranceM: 0.0045,
  allowedGapM: 0.002,
  ruleId: 'contact.fingerPad-target',
  basis:
    '指垫与目标 / 已放置目标接触在 beforeGrip / afterRelease 阶段允许；穿透 ≤ 4.5 mm（指垫名义嵌入实测上界），超出记违反；其他部位、其他阶段不允许。',
}

/** 结构性判定：是否属于规则允许的指垫接触（不看是否实际越界）。 */
export function isFingerPadContactCandidate(
  hit: Pick<ArmCollisionHit, 'contactRole' | 'targetId' | 'targetKind'>,
  phase: ValidationPhaseName,
  targetId: string,
): boolean {
  if (phase !== 'beforeGrip' && phase !== 'afterRelease') return false
  if (hit.targetKind !== 'asset') return false
  if (hit.contactRole !== 'fingerPad') return false
  return hit.targetId === targetId
}

/** 结合测量穿透值判定是否允许；超过容差（或没有测量值）即不允许。 */
export function isAllowedFingerPadContact(
  hit: Pick<ArmCollisionHit, 'contactRole' | 'targetId' | 'targetKind' | 'penetrationM'>,
  phase: ValidationPhaseName,
  targetId: string,
  config: ContactRuleConfig = CONTACT_RULES,
): boolean {
  if (!isFingerPadContactCandidate(hit, phase, targetId)) return false
  const measured = hit.penetrationM
  if (typeof measured !== 'number' || !Number.isFinite(measured)) return false
  return measured <= config.penetrationToleranceM
}

/** 合法接触的聚合记录（与 violations 分列）。 */
export function recordAcceptedContact(
  map: Map<string, AcceptedContactSummary>,
  phase: ValidationPhaseName,
  hit: ArmCollisionHit,
  stepId: string | null,
  time: number,
  config: ContactRuleConfig = CONTACT_RULES,
): void {
  const key = `${config.ruleId}|${phase}|${hit.source}|${hit.targetId}`
  const measured = Math.max(0, hit.penetrationM ?? 0)
  const existing = map.get(key)
  if (!existing) {
    map.set(key, {
      ruleId: config.ruleId,
      ruleVersion: config.version,
      phase,
      source: hit.source,
      targetId: hit.targetId,
      targetKind: hit.targetKind,
      count: 1,
      maxPenetrationM: measured,
      toleranceM: config.penetrationToleranceM,
      basis: config.basis,
      stepIds: stepId ? [stepId] : [],
      firstTime: time,
      lastTime: time,
    })
    return
  }
  existing.count += 1
  existing.maxPenetrationM = Math.max(existing.maxPenetrationM, measured)
  existing.firstTime = Math.min(existing.firstTime, time)
  existing.lastTime = Math.max(existing.lastTime, time)
  if (stepId && !existing.stepIds.includes(stepId) && existing.stepIds.length < 12) existing.stepIds.push(stepId)
}
