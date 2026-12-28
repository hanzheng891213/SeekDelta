import { describe, expect, it } from 'vitest'
import {
  CONTACT_RULES,
  CONTACT_RULE_VERSION,
  isAllowedFingerPadContact,
  isFingerPadContactCandidate,
  recordAcceptedContact,
} from '../src/simulation/contactRules'
import type { AcceptedContactSummary } from '../src/simulation/resultContract'
import { createInitialWorkcellState, getCellForState, yawQuaternion } from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import { AXIS_3R } from '../src/domain/robot'
import { planWorkcellMotion, resolveTaskOrientations } from '../src/simulation/planner'
import { simulate } from '../src/simulation/simulate'

const padHit = (penetrationM: number | null, overrides: Record<string, unknown> = {}) => ({
  source: 'gripper',
  targetId: 'P-01',
  targetKind: 'asset' as const,
  contactRole: 'fingerPad' as const,
  penetrationM,
  ...overrides,
})

describe('V2.0-2B 接触规则接入验证器（真实验证器，非夹具）', () => {
  it('3R 25° 旋转的既有通过方案仍通过；合法指垫接触与 violations 分开聚合，含测量 / 容差 / 规则版本', () => {
    const state = createInitialWorkcellState(WORKCELL)
    state.workpieces[0].quaternion = yawQuaternion(degToRad(25))
    const cell = getCellForState(WORKCELL, state)
    const position = getWorkpieceRestPose(cell).placed
    const orientations = resolveTaskOrientations(AXIS_3R, cell, state.workpieces[0], position, degToRad(-100))
    const target = { position, quaternion: yawQuaternion(orientations.targetObjectYaw) as [number, number, number, number] }
    const result = planWorkcellMotion({
      robot: AXIS_3R,
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: 'P-01',
      target,
      startJoints: AXIS_3R.homeJointsDeg.map(degToRad),
      homeJoints: AXIS_3R.homeJointsDeg.map(degToRad),
    })
    expect(result.ok).toBe(true)
    if (!result.ok) return
    const evaluation = simulate(result.sequence, AXIS_3R, {
      cell,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      activeWorkpieceId: 'P-01',
      target,
    }, { source: 'auto-planner' })
    expect(evaluation.validation.status).toBe('passed')
    expect(evaluation.permit.normalExecution).toBe(true)
    expect(evaluation.validation.violations).toEqual([])
    expect(evaluation.validation.checks?.contactRulesVersion).toBe(CONTACT_RULE_VERSION)
    const accepted = evaluation.validation.acceptedContacts ?? []
    expect(accepted.length).toBeGreaterThan(0)
    expect(accepted.every((entry) => entry.ruleVersion === CONTACT_RULE_VERSION)).toBe(true)
    expect(accepted.every((entry) => entry.maxPenetrationM <= CONTACT_RULES.penetrationToleranceM)).toBe(true)
    expect(Math.max(...accepted.map((entry) => entry.maxPenetrationM))).toBeGreaterThan(0.004)
    expect(accepted.every((entry) => entry.toleranceM === CONTACT_RULES.penetrationToleranceM)).toBe(true)
    expect(accepted.every((entry) => entry.basis.includes('4.5 mm'))).toBe(true)
    expect(accepted.some((entry) => entry.phase === 'beforeGrip')).toBe(true)
  }, 120000)
})

describe('V2.0-2B 接触规则：仅指垫 × 目标、仅 beforeGrip / afterRelease、仅容差内', () => {
  it('规则版本、容差显式；0.8 mm 与验证器既有一致，不为通过样例放宽', () => {
    expect(CONTACT_RULES.version).toBe(CONTACT_RULE_VERSION)
    expect(CONTACT_RULES.penetrationToleranceM).toBe(0.0045)
    expect(CONTACT_RULES.allowedGapM).toBe(0.002)
    expect(CONTACT_RULES.basis).toContain('指垫')
    expect(CONTACT_RULES.ruleId).toBe('contact.fingerPad-target')
  })

  it('刚接触 / 容差内扰动允许，超过容差穿透拒绝，无测量值不默许', () => {
    expect(isAllowedFingerPadContact(padHit(0), 'beforeGrip', 'P-01')).toBe(true)
    expect(isAllowedFingerPadContact(padHit(0.0005), 'beforeGrip', 'P-01')).toBe(true)
    expect(isAllowedFingerPadContact(padHit(0.0045), 'beforeGrip', 'P-01')).toBe(true)
    expect(isAllowedFingerPadContact(padHit(0.00451), 'beforeGrip', 'P-01')).toBe(false)
    expect(isAllowedFingerPadContact(padHit(0.005), 'beforeGrip', 'P-01')).toBe(false)
    expect(isAllowedFingerPadContact(padHit(null), 'beforeGrip', 'P-01')).toBe(false)
  })

  it('非指垫、其他目标、final 阶段与其他对象类型都不在允许范围（无整对免检）', () => {
    expect(isAllowedFingerPadContact(padHit(0.0001, { contactRole: null }), 'beforeGrip', 'P-01')).toBe(false)
    expect(isAllowedFingerPadContact(padHit(0.0001, { targetId: 'O-01' }), 'beforeGrip', 'P-01')).toBe(false)
    expect(isAllowedFingerPadContact(padHit(0.0001), 'final', 'P-01')).toBe(false)
    expect(isAllowedFingerPadContact(padHit(0.0001), 'carry', 'P-01')).toBe(false)
    expect(isAllowedFingerPadContact(padHit(0.0001, { targetKind: 'environment' }), 'beforeGrip', 'P-01')).toBe(false)
    expect(isFingerPadContactCandidate(padHit(0.0001), 'afterRelease', 'P-01')).toBe(true)
    expect(isAllowedFingerPadContact(padHit(0.0001), 'afterRelease', 'P-01')).toBe(true)
  })

  it('合法接触与违反分列：聚合记录 count / 最大实测穿透 / 容差 / 依据 / 指令', () => {
    const map = new Map<string, AcceptedContactSummary>()
    recordAcceptedContact(map, 'beforeGrip', padHit(0.0002), 'step-02', 1.0)
    recordAcceptedContact(map, 'beforeGrip', padHit(0.0005), 'step-02', 1.1)
    recordAcceptedContact(map, 'beforeGrip', padHit(0.0003), 'step-04', 2.5)
    const list = [...map.values()]
    expect(list).toHaveLength(1)
    const entry = list[0]
    expect(entry.count).toBe(3)
    expect(entry.maxPenetrationM).toBe(0.0005)
    expect(entry.toleranceM).toBe(0.0045)
    expect(entry.ruleVersion).toBe(CONTACT_RULE_VERSION)
    expect(entry.stepIds).toEqual(['step-02', 'step-04'])
    expect(entry.firstTime).toBe(1.0)
    expect(entry.lastTime).toBe(2.5)
    expect(entry.basis).toContain('4.5 mm')
  })
})
