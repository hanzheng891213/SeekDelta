import { describe, expect, it } from 'vitest'
import { makeOBB } from '../src/simulation/collision'
import type { SupportSurface } from '../src/simulation/support'
import type { Vec3 } from '../src/domain/math'
import {
  SUPPORT_CONTACT_RULES,
  SUPPORT_CONTACT_RULE_VERSION,
  evaluateSupportContact,
  summarizeSupportContacts,
} from '../src/domain/supportContactRules'

const cubeDims: Vec3 = [0.052, 0.052, 0.052]
const table: SupportSurface = { id: 'table', kind: 'table', topY: 0.78, minX: -1, maxX: 1, minZ: -1, maxZ: 1 }
const tableTopCenterY = table.topY + cubeDims[1] / 2
const identity: [number, number, number, number] = [0, 0, 0, 1]

function evalAt(centerY: number, surfaces: SupportSurface[] = [table], hadDetached = false) {
  return evaluateSupportContact({
    obb: makeOBB([0.2, centerY, 0.1], cubeDims, identity),
    surfaces,
    hadDetached,
  })
}

describe('V2.0-2B / G09 支撑接触规则：合法支撑、容差、过量穿透、脱离后干涉', () => {
  it('规则版本 / 容差 / 依据显式且不随意放宽', () => {
    expect(SUPPORT_CONTACT_RULES.version).toBe(SUPPORT_CONTACT_RULE_VERSION)
    expect(SUPPORT_CONTACT_RULES.contactToleranceM).toBe(0.0008)
    expect(SUPPORT_CONTACT_RULES.allowedGapM).toBe(0.002)
    expect(SUPPORT_CONTACT_RULES.basis).toContain('-0.8 mm')
    expect(SUPPORT_CONTACT_RULES.basis).toContain('+2 mm')
  })

  it('正常支撑（间隙 0）被允许；容差内间隙 / 微穿透仍为合法接触并记录测量值', () => {
    const normal = evalAt(tableTopCenterY)
    expect(normal.decision).toBe('allowed-support')
    expect(normal.allowed).toBe(true)
    expect(normal.violation).toBe(false)
    expect(normal.supportId).toBe('table')
    expect(normal.supportKind).toBe('table')
    expect(normal.gapM).toBeCloseTo(0, 9)
    expect(normal.penetrationM).toBe(0)
    expect(normal.contactAreaM2).toBeGreaterThan(0.001)
    expect(normal.normal).toEqual([0, 1, 0])
    expect(normal.toleranceM).toBe(0.0008)

    const withinGap = evalAt(tableTopCenterY + 0.0015)
    expect(withinGap.decision).toBe('within-gap')
    expect(withinGap.allowed).toBe(true)
    expect(withinGap.violation).toBe(false)
    expect(withinGap.gapM).toBeCloseTo(0.0015, 6)

    const microPenetration = evalAt(tableTopCenterY - 0.0005)
    expect(microPenetration.decision).toBe('allowed-support')
    expect(microPenetration.allowed).toBe(true)
    expect(microPenetration.penetrationM).toBeCloseTo(0.0005, 6)
  })

  it('超过容差穿透被检出（violation），间隙过大只是无接触不是违反', () => {
    const penetration = evalAt(tableTopCenterY - 0.006)
    expect(penetration.decision).toBe('excessive-penetration')
    expect(penetration.allowed).toBe(false)
    expect(penetration.violation).toBe(true)
    expect(penetration.penetrationM).toBeCloseTo(0.006, 6)
    expect(penetration.gapM).toBeCloseTo(-0.006, 6)

    const gap = evalAt(tableTopCenterY + 0.01)
    expect(gap.decision).toBe('no-contact')
    expect(gap.allowed).toBe(false)
    expect(gap.violation).toBe(false)
    expect(gap.gapM).toBeCloseTo(0.01, 6)
  })

  it('脱离后再接触：即使间隙在容差内也判违反，不再豁免', () => {
    const detachedContact = evalAt(tableTopCenterY, [table], true)
    expect(detachedContact.decision).toBe('post-detach-interference')
    expect(detachedContact.allowed).toBe(false)
    expect(detachedContact.violation).toBe(true)
    expect(detachedContact.supportId).toBe('table')

    const detachedPenetration = evalAt(tableTopCenterY - 0.005, [table], true)
    expect(detachedPenetration.decision).toBe('excessive-penetration')
    expect(detachedPenetration.violation).toBe(true)
  })

  it('支撑对象可为其他工件顶面（叠放）；无支撑 / 投影面积不足 / 倾斜不算合法支撑', () => {
    const lowerTop: SupportSurface = { id: 'P-01', kind: 'asset', topY: 0.832, minX: 0.16, maxX: 0.24, minZ: 0.06, maxZ: 0.14 }
    const onCube = evalAt(0.832 + cubeDims[1] / 2, [table, lowerTop])
    expect(onCube.decision).toBe('allowed-support')
    expect(onCube.supportId).toBe('P-01')
    expect(onCube.supportKind).toBe('asset')

    // 物体在空中（下方有支撑面但间隙过大）= 无接触，不是违反。
    expect(evalAt(1.2).decision).toBe('no-contact')
    expect(evalAt(1.2).violation).toBe(false)
    // 完全不在任何支撑面投影内 = 无支撑。
    const noSurface = evaluateSupportContact({
      obb: makeOBB([3, 1.2, 0.1], cubeDims, identity),
      surfaces: [table],
    })
    expect(noSurface.decision).toBe('unsupported')
    expect(noSurface.violation).toBe(false)
    const empty = evaluateSupportContact({ obb: makeOBB([0, tableTopCenterY, 0], cubeDims, identity), surfaces: [] })
    expect(empty.decision).toBe('unsupported')

    // 只压到台面边缘一点点（< 最小接触面积）→ 不算支撑接触。
    const edge = evaluateSupportContact({
      obb: makeOBB([1.022, tableTopCenterY, 0.1], cubeDims, identity),
      surfaces: [table],
    })
    expect(edge.decision).toBe('unsupported')
    expect(edge.contactAreaM2).toBeLessThan(SUPPORT_CONTACT_RULES.minOverlapAreaM2)

    // 倾斜超过底面高度差阈值 → 不算稳定支撑（也不能因此记“合法支撑豁免”）。
    const tilted = evaluateSupportContact({
      obb: makeOBB([0.2, tableTopCenterY + 0.01, 0.1], cubeDims, [Math.SQRT1_2, 0, 0, Math.SQRT1_2]),
      surfaces: [table],
    })
    expect(tilted.allowed).toBe(false)
    expect(tilted.decision).toBe('unsupported')
  })

  it('汇总把合法接触与违反分开，并保留最大穿透 / 支撑来源统计', () => {
    const evaluations = [
      evalAt(tableTopCenterY),
      evalAt(tableTopCenterY + 0.001),
      evalAt(tableTopCenterY - 0.005),
      evalAt(tableTopCenterY, [table], true),
    ]
    const summary = summarizeSupportContacts(evaluations)
    expect(summary.allowedCount).toBe(2)
    expect(summary.violationCount).toBe(2)
    expect(summary.maxPenetrationM).toBeCloseTo(0.005, 6)
    expect(summary.allowedBySupport.table).toBe(2)
    expect(summary.decisions['excessive-penetration']).toBe(1)
    expect(summary.decisions['post-detach-interference']).toBe(1)
    expect(summary.violations.map((item) => item.decision)).toEqual(['excessive-penetration', 'post-detach-interference'])
  })
})
