import { describe, expect, it } from 'vitest'
import { createInitialWorkcellState, getCellForState, yawQuaternion } from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import { AXIS_6R, toolDownQuaternion } from '../src/domain/robot'
import { planWorkcellMotionPlan } from '../src/simulation/planner'
import { searchBoxGraspCandidates } from '../src/simulation/graspStrategies'
import { buildTaskBinding, reviewPlanAgainstScenario } from '../src/simulation/planReview'
import {
  deriveManualGraspToolQuaternion,
  validateManualGraspTeaching,
  type ManualGraspTeaching,
} from '../src/domain/manualGraspTeaching'
import { useWorkcell } from '../src/composables/useWorkcell'

const SIDE: [number, number, number, number] = [Math.SQRT1_2, 0, 0, Math.SQRT1_2]

function sideSetup() {
  const state = createInitialWorkcellState(WORKCELL)
  const cell = getCellForState(WORKCELL, state)
  const rest = getWorkpieceRestPose(cell).placed
  const cube = state.workpieces[0]
  cube.position = [...rest]
  cube.quaternion = [...SIDE]
  const target = { position: [...rest] as [number, number, number], quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) }
  const home = AXIS_6R.homeJointsDeg.map(degToRad)
  const request = {
    robot: AXIS_6R,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: 'P-01',
    target,
    startJoints: home,
    homeJoints: home,
    assetStates: { 'P-01': { motion: 'resting' as const, outOfBounds: null } },
  }
  const candidate = searchBoxGraspCandidates({ robot: AXIS_6R, active: cube }).candidates[0]
  return { state, cell, rest, target, request, candidate }
}

function expectVectorClose(
  actual: readonly number[] | undefined | null,
  expected: readonly number[],
  digits = 9,
): void {
  expect(actual).toBeTruthy()
  expect(actual).toHaveLength(expected.length)
  expected.forEach((value, index) => expect(actual![index]).toBeCloseTo(value, digits))
}

function numberTexts(values: readonly number[]): string[] {
  return values.map((value) => String(Number(value.toFixed(12))))
}

describe('V2.0 G04 手动抓取示教 · 输入校验（错误开度 / 接近方向）', () => {
  it('正确开度通过；过小开度 → aperture-mismatch；超宽 → aperture-width-range；坏四元数 / 零方向被拒', () => {
    const { candidate } = sideSetup()
    const good: ManualGraspTeaching = {
      id: 'manual-grasp-1',
      width: candidate.width,
      aperture: candidate.aperture,
      toolQuaternion: candidate.toolQuaternion,
      approachDir: candidate.approachDir,
    }
    const ok = validateManualGraspTeaching(AXIS_6R, good)
    expect(ok.ok).toBe(true)
    expect(ok.expectedAperture).toBeCloseTo(candidate.aperture, 12)

    const tooSmall = validateManualGraspTeaching(AXIS_6R, { ...good, aperture: candidate.aperture * 0.4 })
    expect(tooSmall.ok).toBe(false)
    expect(tooSmall.issues.map((item) => item.code)).toContain('aperture-mismatch')

    const tooWide = validateManualGraspTeaching(AXIS_6R, { ...good, width: 2 })
    expect(tooWide.ok).toBe(false)
    expect(tooWide.issues.map((item) => item.code)).toContain('aperture-width-range')

    const badQuat = validateManualGraspTeaching(AXIS_6R, { ...good, toolQuaternion: [0, 0, 0, 0] })
    expect(badQuat.issues.map((item) => item.code)).toContain('quaternion-invalid')
    const badDir = validateManualGraspTeaching(AXIS_6R, { ...good, approachDir: [0, 0, 0] })
    expect(badDir.issues.map((item) => item.code)).toContain('direction-invalid')
  })

  it('放置工具姿态反推公式：qToolPick = qObjectPick × targetQ⁻¹ × qToolPlace，代回规划器公式精确还原 qToolPlace', () => {
    const qObjectPick: [number, number, number, number] = [...SIDE]
    const targetQ = yawQuaternion(degToRad(-19.8))
    const qToolPlace = toolDownQuaternion(degToRad(-19.8))
    const qToolPick = deriveManualGraspToolQuaternion(qObjectPick, targetQ, qToolPlace)
    const norm = Math.hypot(...qToolPick)
    expect(norm).toBeCloseTo(1, 9)
    // 规划器公式：(targetQ × qObjectPick⁻¹) × qToolPick
    const mul = (a: number[], b: number[]) => [
      a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
      a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
      a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
      a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]
    const invObj = [-qObjectPick[0], -qObjectPick[1], -qObjectPick[2], qObjectPick[3]]
    const recovered = mul(mul([...targetQ], invObj), qToolPick)
    for (let index = 0; index < 4; index += 1) expect(recovered[index]).toBeCloseTo(qToolPlace[index], 9)
  })
})

describe('V2.0 G04 手动抓取示教 · 手工示教通过 / 改变接近方向失败对照', () => {
  it('侧放立方体：标准策略 / 自动有限候选 place-unreachable；人工示教（保留原候选值 + 新放置工具姿态）→ 整体规划通过 + review passed；改接近方向 → no-safe-approach', () => {
    const { cell, rest, target, request, candidate } = sideSetup()
    const home = AXIS_6R.homeJointsDeg.map(degToRad)

    // 自动标准策略拒绝（侧放 → 有限候选）；pick 可过但 place 独立失败。
    const auto = planWorkcellMotionPlan(request)
    expect(auto.ok).toBe(false)
    if (!auto.ok) expect(auto.error.code).toBe('place-unreachable')

    // 保存为手动抓取动作：保留原值（candidate 的 toolQuaternion / approachDir / width / aperture）与 ID；
    // 新值 = 人工指定的放置工具姿态（恢复默认 toolDown，人工负责让放置可达）。
    const qPlace = toolDownQuaternion(degToRad(cell.target.yawDeg))
    const original = {
      candidateId: candidate.id,
      toolQuaternion: [...candidate.toolQuaternion],
      approachDir: [...candidate.approachDir],
      width: candidate.width,
      aperture: candidate.aperture,
    }
    const manual: ManualGraspTeaching = {
      id: 'manual-grasp-1',
      label: '人工示教 · 侧放绕行',
      width: candidate.width,
      aperture: candidate.aperture,
      toolQuaternion: candidate.toolQuaternion,
      graspPosition: candidate.graspPosition,
      approachDir: candidate.approachDir,
      placeToolQuaternion: qPlace,
    }
    expect(validateManualGraspTeaching(AXIS_6R, manual).ok).toBe(true)
    // 原值未被修改（保留原值、新值、ID）。
    expect(candidate.toolQuaternion).toEqual(original.toolQuaternion)
    expect(candidate.approachDir).toEqual(original.approachDir)
    expect(manual.id).toBe('manual-grasp-1')
    expect(manual.placeToolQuaternion).not.toEqual(original.toolQuaternion)

    const viaManual = planWorkcellMotionPlan({ ...request, manualGrasp: manual, manualGraspOnly: true })
    expect(viaManual.ok).toBe(true)
    if (!viaManual.ok) return
    expect(viaManual.plan.commands.map((command) => command.id)).toEqual([
      'step-01', 'step-02', 'step-03', 'step-04', 'step-05', 'step-06', 'step-07', 'step-08', 'step-09', 'step-10',
    ])
    // 整体复核：完整候选 + 验证通过 + 正常许可（手动示教不绕过验证）。
    const scenario = {
      cell,
      workpieces: request.workpieces,
      obstacles: request.obstacles,
      activeWorkpieceId: 'P-01',
      target,
    }
    const binding = buildTaskBinding(AXIS_6R, scenario)
    const review = reviewPlanAgainstScenario({ plan: viaManual.plan, robot: AXIS_6R, scenario, binding })
    expect(review.evaluation.candidate.generation).toBe('complete')
    expect(review.evaluation.validation.status).toBe('passed')
    expect(review.evaluation.permit.normalExecution).toBe(true)
    expect(review.evaluation.validation.violations).toEqual([])

    // 失败对照：改变接近方向（从 -X 侧水平接近，不再自上而下）→ 接近段碰撞，no-safe-approach。
    const badApproach: ManualGraspTeaching = { ...manual, id: 'manual-grasp-2', approachDir: [-1, 0, 0] }
    const rejected = planWorkcellMotionPlan({ ...request, manualGrasp: badApproach, manualGraspOnly: true })
    expect(rejected.ok).toBe(false)
    if (!rejected.ok) {
      expect(rejected.error.code).toBe('no-safe-approach')
      expect(rejected.error.detail).toContain('取件接近段')
      expect(rejected.error.detail).toContain('碰撞')
    }
    expect(home).toEqual(AXIS_6R.homeJointsDeg.map(degToRad))
    expect(rest).toEqual(getWorkpieceRestPose(cell).placed)
  }, 240000)
})

describe('V2.0-4 G04 手动抓取示教 · UI 状态 / 参数接线（useWorkcell）', () => {
  it('候选原值 → 标准朝下辅助 → 静态校验 → 错误开度/未保存/草稿未保存被拒 → 保存稳定 ID 与原始参数 → manualGraspOnly 真实求解通过 → 改草稿过期 → 回选/停用', () => {
    const workcell = useWorkcell()
    const cell = getCellForState(WORKCELL, workcell.state)
    const rest = getWorkpieceRestPose(cell).placed
    const cube = workcell.state.workpieces[0]
    cube.position = [...rest]
    cube.quaternion = [...SIDE]

    // 自动候选：搜索说明 / 候选 / 原值；未保存任何手动动作时请求不带 manualGrasp。
    const search = workcell.manualGraspAutoSearch.value
    expect(search?.strategy).toBe('finite-box')
    expect(search?.candidates.length).toBeGreaterThan(0)
    expect(search?.notes.length).toBeGreaterThan(0)
    expect(workcell.manualGraspDraftMatchesActive.value).toBe(false)
    expect(workcell.manualGraspRequestFields.value).toEqual({})
    expect(workcell.manualGraspActions.value).toHaveLength(0)
    expect(workcell.manualGraspWorkpiece.value?.id).toBe('P-01')
    expect(workcell.manualGraspWorkpiece.value?.posture).toBeDefined()
    const candidate = search!.candidates[0]

    // 采用首个自动候选原值：只回填，不产生动作、不求解、不授予许可。
    expect(workcell.seedManualGraspFromCandidate()).toBe(true)
    expect(workcell.manualGraspSeed.value?.candidateId).toBe(candidate.id)
    expectVectorClose(workcell.manualGraspSeed.value?.original.toolQuaternion, candidate.toolQuaternion)
    expectVectorClose(workcell.manualGraspSeed.value?.original.graspPosition, candidate.graspPosition)
    expectVectorClose(workcell.manualGraspSeed.value?.original.approachDir, candidate.approachDir)
    expect(workcell.manualGraspDraft.width).toBe(numberTexts([candidate.width])[0])
    expect(workcell.manualGraspDraft.aperture).toBe(numberTexts([candidate.aperture])[0])
    expect(workcell.manualGraspDraft.toolQuaternion).toEqual(numberTexts(candidate.toolQuaternion))
    expect(workcell.manualGraspDraft.graspPosition).toEqual(numberTexts(candidate.graspPosition))
    expect(workcell.manualGraspDraft.approachDir).toEqual(numberTexts(candidate.approachDir))
    expect(workcell.manualGraspDraft.clearance).toBe('')
    expect(workcell.manualGraspDraft.placeToolQuaternion).toEqual(['', '', '', ''])
    expect(workcell.manualGraspExpectedAperture.value).toBeCloseTo(candidate.aperture, 9)
    expect(workcell.manualGraspResult.value).toBeNull()
    expect(workcell.solveRuns.value).toHaveLength(0)
    const draftApertureText = workcell.manualGraspDraft.aperture

    // 标准朝下放置姿态辅助：原值 = 未设置；新值 = toolDown(目标偏航)；透明记录在 helper 中。
    const standardPlace = toolDownQuaternion(degToRad(cell.target.yawDeg))
    expect(workcell.manualGraspStandardPlace.value.quaternion).toEqual(standardPlace)
    expect(workcell.manualGraspPlaceHelper.value).toBeNull()
    workcell.applyManualGraspStandardPlacePose()
    expect(workcell.manualGraspPlaceHelper.value?.previous).toBeNull()
    expect(workcell.manualGraspPlaceHelper.value?.applied).toEqual(standardPlace)
    expect(workcell.manualGraspDraft.placeToolQuaternion).toEqual(numberTexts(standardPlace))
    expect(workcell.manualGraspDerivedPlace.value).not.toBeNull()
    expect(workcell.manualGraspMessage.value).toContain('标准朝下')

    // 绑定参数：q_tool⁻¹ × q_object 以当前活动工件姿态与抓取工具姿态计算。
    expect(workcell.manualGraspBinding.value?.workpieceId).toBe('P-01')
    expect(workcell.manualGraspBinding.value?.source).toBe('draft')
    expect(workcell.manualGraspBinding.value?.relativeQuaternion).not.toBeNull()
    expectVectorClose(workcell.manualGraspBinding.value?.objectQuaternion, SIDE)

    // 静态校验通过：只验证输入，不运行规划，不授予许可。
    const revisionBefore = workcell.planRevision.value
    const valid = workcell.validateManualGraspDraft()
    expect(valid.ok).toBe(true)
    expect(valid.expectedAperture).toBeCloseTo(candidate.aperture, 9)
    expect(workcell.manualGraspResult.value).toMatchObject({
      state: 'static-ok',
      phase: 'static',
      generation: 'none',
      validation: 'not-validated',
      permit: false,
    })
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.planRevision.value).toBe(revisionBefore)
    expect(workcell.solveRuns.value).toHaveLength(0)

    // 未保存就验证接近与脱离：明确拒绝，不启动求解。
    workcell.verifyManualGrasp()
    expect(workcell.planRevision.value).toBe(revisionBefore)
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.manualGraspResult.value).toMatchObject({
      state: 'rejected',
      phase: 'static',
      code: 'no-saved-action',
      permit: false,
    })
    expect(workcell.manualGraspActions.value).toHaveLength(0)

    // 错误开度（×0.4）：静态校验明确失败；不能保存、不能进入求解、无许可。
    workcell.setManualGraspField('aperture', String(Number(draftApertureText) * 0.4))
    expect(workcell.validateManualGraspDraft().ok).toBe(false)
    const badValidation = workcell.manualGraspValidation.value
    expect(badValidation?.ok).toBe(false)
    expect(badValidation?.issues.map((issue) => issue.code)).toContain('aperture-mismatch')
    expect(badValidation?.issues.find((issue) => issue.code === 'aperture-mismatch')?.field).toBe('aperture')
    expect(workcell.manualGraspResult.value).toMatchObject({
      state: 'rejected',
      code: 'aperture-mismatch',
      permit: false,
    })
    expect(workcell.saveManualGraspAction()).toBeNull()
    expect(workcell.manualGraspActions.value).toHaveLength(0)
    workcell.verifyManualGrasp()
    expect(workcell.planRevision.value).toBe(revisionBefore)
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.manualGraspResult.value).toMatchObject({
      state: 'rejected',
      code: 'aperture-mismatch',
      permit: false,
    })
    expect(workcell.manualGraspRequestFields.value).toEqual({})

    // 恢复正确开度并保存：稳定 ID + 冻结原始参数；保存本身不授予许可。
    workcell.setManualGraspField('aperture', draftApertureText)
    expect(workcell.validateManualGraspDraft().ok).toBe(true)
    const record = workcell.saveManualGraspAction()
    expect(record?.id).toBe('manual-grasp-1')
    expect(workcell.manualGraspActiveActionId.value).toBe('manual-grasp-1')
    expect(workcell.manualGraspActions.value).toHaveLength(1)
    expect(record?.permitOnSave).toBe(false)
    expect(record?.robotId).toBe('axis-6r')
    expect(record?.workpieceId).toBe('P-01')
    expect(record?.savedSeq).toBe(1)
    expect(record?.teaching.id).toBe('manual-grasp-1')
    expect(record?.teaching.width).toBeCloseTo(candidate.width, 9)
    expect(record?.teaching.aperture).toBeCloseTo(candidate.aperture, 9)
    expectVectorClose(record?.teaching.toolQuaternion, candidate.toolQuaternion)
    expectVectorClose(record?.teaching.graspPosition, candidate.graspPosition)
    expectVectorClose(record?.teaching.approachDir, candidate.approachDir)
    expectVectorClose(record?.teaching.placeToolQuaternion, standardPlace)
    expect(record?.teaching.clearance).toBeUndefined()
    expect(record?.seed?.candidateId).toBe(candidate.id)
    expectVectorClose(record?.seed?.original.approachDir, candidate.approachDir)
    expect(record?.placeOrigin).toBe('standard-down')
    expect(record?.placeHelper?.previous).toBeNull()
    expectVectorClose(record?.placeHelper?.applied, standardPlace)
    expect(record?.commandIds).toEqual([])
    expect(record?.lastOutcome).toBeNull()
    expect(workcell.manualGraspDraftMatchesActive.value).toBe(true)
    expect(workcell.manualGraspRequestFields.value).toMatchObject({
      manualGraspOnly: true,
      manualGrasp: { id: 'manual-grasp-1', label: record?.label },
    })
    expectVectorClose(
      workcell.manualGraspRequestFields.value.manualGrasp?.placeToolQuaternion,
      standardPlace,
    )
    expectVectorClose(workcell.manualGraspRequestFields.value.manualGrasp?.toolQuaternion, candidate.toolQuaternion)
    // 原记录被冻结：后续草稿编辑不会改写已保存参数。
    const frozenJson = JSON.stringify(record?.teaching)
    // 保存使旧自动评估过期，但当前没有手动许可。
    expect(workcell.planState.value).toBe('stale')
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.manualGraspResult.value).toBeNull()

    // 重复保存相同参数不会产生新 ID。
    expect(workcell.saveManualGraspAction()?.id).toBe('manual-grasp-1')
    expect(workcell.manualGraspActions.value).toHaveLength(1)

    // 真实 Worker 求解 / 复核（Node 中 Worker 不可用时走同一个 runMotionJob 同步入口）。
    workcell.verifyManualGrasp()
    const evaluation = workcell.evaluation.value
    expect(workcell.planState.value).toBe('ready')
    expect(evaluation?.candidate.generation).toBe('complete')
    expect(evaluation?.validation.status).toBe('passed')
    expect(evaluation?.permit.normalExecution).toBe(true)
    expect(evaluation?.validation.violations).toEqual([])
    expect(workcell.manualGraspResult.value).toMatchObject({
      actionId: 'manual-grasp-1',
      state: 'passed',
      phase: 'solve',
      generation: 'complete',
      validation: 'passed',
      permit: true,
      code: null,
      violations: 0,
    })
    const stepIds = [
      'step-01', 'step-02', 'step-03', 'step-04', 'step-05', 'step-06', 'step-07', 'step-08', 'step-09', 'step-10',
    ]
    expect(workcell.manualGraspResult.value?.commandIds).toEqual(stepIds)
    expect(workcell.taskPlan.value?.commands.map((command) => command.id)).toEqual(stepIds)
    expect(workcell.manualGraspResult.value?.planId).toBe(workcell.taskPlan.value?.id)
    expect(workcell.manualGraspResult.value?.reviewRecordId).toMatch(/^RV-/)
    const solved = workcell.manualGraspActions.value.find((item) => item.id === 'manual-grasp-1')
    expect(solved?.commandIds).toEqual(stepIds)
    expect(solved?.planId).toBe(workcell.taskPlan.value?.id)
    expect(solved?.lastOutcome).toEqual({ state: 'passed', code: null })
    expect(solved?.permitOnSave).toBe(false)
    expect(solved?.teaching.placeToolQuaternion).toEqual(record?.teaching.placeToolQuaternion)

    // 改草稿（即使仍静态有效）：旧评估 / 旧许可立即过期，请求不再带手动动作；
    // 未重新保存的草稿被 verify 明确拒绝，且不会改写已保存的原始参数。
    workcell.setManualGraspField('clearance', '0.03')
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.planState.value).toBe('stale')
    expect(workcell.manualGraspResult.value).toBeNull()
    expect(workcell.manualGraspDraftMatchesActive.value).toBe(false)
    expect(workcell.manualGraspRequestFields.value).toEqual({})
    expect(JSON.stringify(workcell.manualGraspActions.value[0].teaching)).toBe(frozenJson)
    const revisionAfterEdit = workcell.planRevision.value
    workcell.verifyManualGrasp()
    expect(workcell.planRevision.value).toBe(revisionAfterEdit)
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.manualGraspResult.value).toMatchObject({
      state: 'rejected',
      code: 'draft-unsaved',
      permit: false,
    })

    // 回选已保存动作：恢复冻结原始参数并重新生效，但不沿用旧许可。
    expect(workcell.selectManualGraspAction('manual-grasp-1')).toBe(true)
    expect(workcell.manualGraspDraft.clearance).toBe('')
    expect(workcell.manualGraspDraft.aperture).toBe(draftApertureText)
    expect(workcell.manualGraspDraftMatchesActive.value).toBe(true)
    expect(workcell.manualGraspRequestFields.value.manualGraspOnly).toBe(true)
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.planState.value).toBe('stale')
    expect(workcell.manualGraspResult.value).toBeNull()

    // 停用：请求回到自动策略；已保存动作仍保留可追溯。
    workcell.deactivateManualGraspAction()
    expect(workcell.manualGraspActiveActionId.value).toBeNull()
    expect(workcell.manualGraspDraftMatchesActive.value).toBe(false)
    expect(workcell.manualGraspRequestFields.value).toEqual({})
    expect(workcell.manualGraspActions.value).toHaveLength(1)
    expect(workcell.manualGraspActions.value[0].id).toBe('manual-grasp-1')
    expect(workcell.manualGraspActions.value[0].teaching.id).toBe('manual-grasp-1')
    expect(workcell.manualGraspMessage.value).toContain('停用')
    expect(workcell.evaluation.value).toBeNull()
  }, 180000)

  it('无候选 / 无工件时不伪造保存或通过：未选择工件时拒绝', () => {
    const workcell = useWorkcell()
    const previousActive = workcell.state.activeWorkpieceId
    workcell.state.activeWorkpieceId = null
    expect(workcell.manualGraspWorkpiece.value).toBeNull()
    expect(workcell.manualGraspAutoSearch.value).toBeNull()
    expect(workcell.seedManualGraspFromCandidate()).toBe(false)
    expect(workcell.manualGraspMessage.value).toContain('没有活动工件')
    expect(workcell.saveManualGraspAction()).toBeNull()
    expect(workcell.manualGraspActions.value).toHaveLength(0)
    workcell.verifyManualGrasp()
    expect(workcell.manualGraspResult.value).toMatchObject({
      state: 'rejected',
      code: 'no-active-workpiece',
      permit: false,
    })
    expect(workcell.evaluation.value).toBeNull()
    workcell.state.activeWorkpieceId = previousActive
  })
})
