/**
 * V2.0-4 · G04 手动抓取示教 UI 垂直切片 · 真实 Edge / WebGL2 生产预览走查。
 *
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round36.mjs
 *
 * 场景（受控输入，布局 / 物理 / 求解 / 验证全部真实）：
 *   1. 通过只读目标位姿把 P-01 标准立方体侧放到默认目标落点（传送带带面上、侧放 uprightCosine=0 不会被输送）；
 *   2. 标准 / 自动有限候选求解 → 放置阶段不可达（planner 旧粗码 place-unreachable；真实评估细化为
 *      geometric-unreachable + shoulder-to-wrist-center-upper-bound-exceeded，notes 记录抓取阶段通过、放置阶段未通过；无许可）；
 *   3. 在 ManualGraspPanel 采用首个自动候选原值 → 用“标准朝下放置姿态”辅助填放置工具四元数 →
 *      “验证抓取姿态”（仅静态）→ 未保存直接“验证接近与脱离并复核”被拒 → “保存为抓取动作”
 *      （稳定 ID manual-grasp-1 + 冻结原始参数 / 原值 → 新值）→ “验证接近与脱离并复核”
 *      触发真实 Worker manualGraspOnly 规划 + 统一 simulate → complete / passed / permit=true；
 *   4. 改小开度（×0.4）→ 旧评估立即过期、静态校验 aperture-mismatch、保存被拒、验证被拒、无许可；
 *   5. 恢复开度后改错误接近方向 [-1,0,0] → 保存为 manual-grasp-2 → 真实求解在 pick-approach 碰撞拒绝
 *      （planner 旧粗码 no-safe-approach；真实评估细化为 approach-or-retract-segment-collision）、无许可；
 *      两个动作的原始参数 / ID 与历史结果均可追溯；回选 manual-grasp-1 原始参数恢复但不沿用旧许可。
 *
 * 断言来源：面板 data-testid / data-* 属性 + VerificationPanel 真实四层评估 + 只读测试上下文
 * window.__SEEKDELTA_V20__.readManualGraspContext()（不触发任何求解，不替代 planner / validator）。
 */
import path from 'node:path'
import { mkdir, writeFile } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, saveCapture, loc, sleep,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R36_OUT || 'test-results/v20-round36')
const jsonPath = path.join(outDir, 'browser-v20-round36.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round36', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push(
  'V2.0-4 G04 手动抓取示教：侧放立方体自动 place-unreachable → 面板采用候选原值 + 标准朝下放置辅助 → 保存稳定 ID/原始参数 → manualGraspOnly 真实求解 complete/passed/permit=true；错误开度与错误接近方向被明确拒绝且无许可。',
)
report.notes.push('WebGL2 真实渲染；状态、参数与许可均从页面 DOM / 只读测试上下文读取，不伪造 planner / validator 结果。')
report.notes.push(
  '失败码口径：planner 旧粗码（place-unreachable / no-safe-approach）由 tests/v20-manual-grasp.test.ts 直接断言 PlanResult.error.code；浏览器读取的是统一 evaluate 后的细化原因（geometric-unreachable / shoulder-to-wrist-center-upper-bound-exceeded；pick-approach / approach-or-retract-segment-collision），并断言阶段、措辞与“抓取阶段通过、放置阶段未通过”的 notes，不把细化原因改写成粗码。',
)

const SIDE = [Math.SQRT1_2, 0, 0, Math.SQRT1_2]
const evidence = { capturedAt: new Date().toISOString(), url }

let browser
let page

const sleepMs = (ms) => new Promise((resolve) => setTimeout(resolve, ms))

function closeNumber(actual, expected, tolerance = 1e-6) {
  return typeof actual === 'number' && Number.isFinite(actual) && Math.abs(actual - expected) <= tolerance
}

function closeVector(actual, expected, tolerance = 1e-6) {
  return (
    Array.isArray(actual) &&
    Array.isArray(expected) &&
    actual.length === expected.length &&
    expected.every((value, index) => closeNumber(actual[index], value, tolerance))
  )
}

async function readContext() {
  return page.evaluate(() => window.__SEEKDELTA_V20__.readManualGraspContext())
}

async function readState() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const text = (id) => (get(id)?.textContent || '').replace(/\s+/g, ' ').trim()
    const data = (id, name) => get(id)?.getAttribute(name) ?? ''
    const json = (id, name) => {
      const raw = data(id, name)
      if (!raw) return null
      try {
        return JSON.parse(raw)
      } catch {
        return raw
      }
    }
    const status = get('plan-status')
    const draft = {
      label: get('manual-grasp-label')?.value ?? '',
      width: get('manual-grasp-width')?.value ?? '',
      aperture: get('manual-grasp-aperture')?.value ?? '',
      clearance: get('manual-grasp-clearance')?.value ?? '',
      toolQuaternion: ['x', 'y', 'z', 'w'].map((axis) => get(`manual-grasp-tool-${axis}`)?.value ?? ''),
      graspPosition: ['x', 'y', 'z'].map((axis) => get(`manual-grasp-pos-${axis}`)?.value ?? ''),
      approachDir: ['x', 'y', 'z'].map((axis) => get(`manual-grasp-approach-${axis}`)?.value ?? ''),
      placeToolQuaternion: ['x', 'y', 'z', 'w'].map((axis) => get(`manual-grasp-place-${axis}`)?.value ?? ''),
    }
    const actions = [...document.querySelectorAll('[data-testid^="manual-grasp-action-manual-grasp-"]')]
      .filter((node) => node.hasAttribute('data-action-id'))
      .map((node) => {
        const id = node.getAttribute('data-action-id')
        const paramsNode = get(`manual-grasp-action-params-${id}`)
        let params = null
        try {
          params = paramsNode ? JSON.parse(paramsNode.textContent || '') : null
        } catch {
          params = null
        }
        const seedNode = get(`manual-grasp-action-seed-${id}`)
        let seedOriginal = null
        try {
          seedOriginal = seedNode ? JSON.parse(seedNode.getAttribute('data-original') || 'null') : null
        } catch {
          seedOriginal = null
        }
        const helperNode = get(`manual-grasp-action-place-trace-${id}`)
        let placePrevious = null
        let placeApplied = null
        if (helperNode) {
          try {
            placePrevious = JSON.parse(helperNode.getAttribute('data-original') || 'null')
          } catch {
            placePrevious = null
          }
          try {
            placeApplied = JSON.parse(helperNode.getAttribute('data-applied') || 'null')
          } catch {
            placeApplied = null
          }
        }
        return {
          id,
          permit: node.getAttribute('data-permit'),
          active: node.getAttribute('data-active'),
          outcome: node.getAttribute('data-outcome'),
          outcomeCode: node.getAttribute('data-outcome-code'),
          params,
          seedCandidateId: seedNode?.getAttribute('data-candidate-id') ?? '',
          seedOriginal,
          placePrevious,
          placeApplied,
          commandsText: text(`manual-grasp-action-commands-${id}`),
          outcomeText: text(`manual-grasp-action-outcome-${id}`),
        }
      })
    return {
      plan: {
        state: status?.getAttribute('data-state') ?? '',
        revision: Number(status?.getAttribute('data-plan-revision') ?? 0),
      },
      generation: get('result-generation')?.getAttribute('data-value') ?? null,
      validation: get('result-validation')?.getAttribute('data-value') ?? null,
      permit: get('result-permit')?.getAttribute('data-value') ?? null,
      verifyText: text('verification-panel'),
      failureText: text('verify-failure'),
      workpiece: {
        id: data('manual-grasp-workpiece', 'data-workpiece-id'),
        posture: data('manual-grasp-workpiece', 'data-posture'),
        support: data('manual-grasp-workpiece', 'data-support'),
        motion: data('manual-grasp-workpiece', 'data-motion'),
        position: json('manual-grasp-workpiece', 'data-position'),
        quaternion: json('manual-grasp-workpiece', 'data-quaternion'),
      },
      auto: {
        strategy: data('manual-grasp-auto', 'data-strategy'),
        candidateCount: Number(data('manual-grasp-auto', 'data-candidate-count') || 0),
        rejectionCount: Number(data('manual-grasp-auto', 'data-rejection-count') || 0),
        notes: [...document.querySelectorAll('[data-testid="manual-grasp-auto-notes"] li')].map((node) =>
          (node.textContent || '').replace(/\s+/g, ' ').trim(),
        ),
        candidates: [...document.querySelectorAll('[data-testid^="manual-grasp-candidate-"]')].map((node) =>
          node.getAttribute('data-candidate-id'),
        ),
        failureCode: data('manual-grasp-auto-failure', 'data-code'),
        failureCategory: data('manual-grasp-auto-failure', 'data-category'),
        failurePhase: data('manual-grasp-auto-failure', 'data-phase'),
        failureStage: data('manual-grasp-auto-failure', 'data-stage'),
        failureText: text('manual-grasp-auto-failure'),
        failureNone: text('manual-grasp-auto-failure-none'),
      },
      draft,
      expectedAperture: get('manual-grasp-expected-aperture')?.getAttribute('data-value') ?? '',
      seed: {
        candidateId: data('manual-grasp-seed', 'data-candidate-id'),
        original: json('manual-grasp-seed', 'data-original'),
        text: text('manual-grasp-seed'),
        none: text('manual-grasp-seed-none'),
      },
      placeDiff: {
        original: json('manual-grasp-place-diff', 'data-original'),
        applied: json('manual-grasp-place-diff', 'data-applied'),
        text: text('manual-grasp-place-diff'),
      },
      standardPlace: {
        quaternion: json('manual-grasp-standard-place', 'data-quaternion'),
        yaw: data('manual-grasp-standard-place', 'data-yaw'),
      },
      derivedPlace: json('manual-grasp-derived-place', 'data-quaternion'),
      helperText: text('manual-grasp-place-helper'),
      binding: {
        relative: json('manual-grasp-binding', 'data-relative-quaternion'),
        object: json('manual-grasp-binding', 'data-object-quaternion'),
        tool: json('manual-grasp-binding', 'data-tool-quaternion'),
        width: data('manual-grasp-binding', 'data-width'),
        aperture: data('manual-grasp-binding', 'data-aperture'),
        source: text('manual-grasp-binding-source'),
        relativeText: text('manual-grasp-binding-relative'),
        note: text('manual-grasp-binding-note'),
      },
      manualValidation: {
        ok: data('manual-grasp-validation', 'data-ok'),
        ruleVersion: data('manual-grasp-validation', 'data-rule-version'),
        statusText: text('manual-grasp-validation-status'),
        issues: [...document.querySelectorAll('[data-testid="manual-grasp-issues"] li')].map((node) => ({
          code: node.getAttribute('data-code'),
          field: node.getAttribute('data-field'),
          text: (node.textContent || '').replace(/\s+/g, ' ').trim(),
        })),
        notRun: text('manual-grasp-validation-notrun'),
      },
      result: {
        state: data('manual-grasp-result', 'data-state'),
        phase: data('manual-grasp-result', 'data-phase'),
        generation: data('manual-grasp-result', 'data-generation'),
        validation: data('manual-grasp-result', 'data-validation'),
        permit: data('manual-grasp-result', 'data-permit'),
        code: data('manual-grasp-result', 'data-code'),
        actionId: data('manual-grasp-result', 'data-action-id'),
        planId: data('manual-grasp-result', 'data-plan-id'),
        reviewId: data('manual-grasp-result', 'data-review-id'),
        text: text('manual-grasp-result'),
        none: text('manual-grasp-result-none'),
        commandsText: text('manual-grasp-result-commands'),
        idsText: text('manual-grasp-result-ids'),
      },
      effective: {
        effective: data('manual-grasp-effective', 'data-effective'),
        actionId: data('manual-grasp-effective', 'data-action-id'),
        text: text('manual-grasp-effective'),
      },
      message: text('manual-grasp-message'),
      actions,
      actionCount: actions.length,
      saveDisabled: get('manual-grasp-save')?.disabled ?? null,
      verifyDisabled: get('manual-grasp-verify')?.disabled ?? null,
    }
  })
}

async function waitRevisionAfter(previousRevision, timeout = 300000) {
  await page.waitForFunction(
    (rev) => {
      const badge = document.querySelector('[data-testid="plan-status"]')
      if (!badge) return false
      const state = badge.getAttribute('data-state')
      return (state === 'ready' || state === 'error') && Number(badge.getAttribute('data-plan-revision') ?? 0) > rev
    },
    previousRevision,
    { timeout },
  )
  await sleepMs(250)
  return readState()
}

async function capturePanel(name, note) {
  const buffer = await loc(page, 'manual-grasp-panel').screenshot({ timeout: 120000 })
  await saveCapture(report, name, buffer, note)
}

async function captureElement(testId, name, note) {
  if (testId === 'verification-panel') await loc(page, 'page-solve').click()
  const buffer = await loc(page, testId).screenshot({ timeout: 120000 })
  await saveCapture(report, name, buffer, note)
  if (testId === 'verification-panel') await loc(page, 'page-teach').click()
}

const STEP_IDS = [
  'step-01', 'step-02', 'step-03', 'step-04', 'step-05', 'step-06', 'step-07', 'step-08', 'step-09', 'step-10',
]

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await loc(page, 'page-teach').click()
  await loc(page, 'tool-grasp').click()
  await page.waitForSelector('[data-testid="manual-grasp-panel"]', { timeout: 60000 })
  await page.waitForSelector('canvas.simulation-canvas', { timeout: 60000 })
  await sleepMs(700)

  await runStep(report, 'V20R36-01 · 初始面板、WebGL2 与活动工件；将 P-01 侧放到目标落点后保持静止（不被皮带输送）', async () => {
    const gl = await page.evaluate(() => {
      const canvas = document.querySelector('canvas.simulation-canvas')
      const context = canvas?.getContext('webgl2')
      return { hasCanvas: Boolean(canvas), webgl2: Boolean(context), version: context?.getParameter(context.VERSION) ?? '' }
    })
    assert(gl.hasCanvas, '主舞台 canvas 存在', gl)
    assert(gl.webgl2, '使用真实 WebGL2 上下文', gl)
    const initial = await readState()
    assert(initial.workpiece.id === 'P-01', '面板显示当前活动工件 P-01', initial.workpiece)
    assert(initial.auto.strategy === 'finite-box', '自动有限候选策略 finite-box', initial.auto.strategy)
    assert(initial.auto.candidateCount === 18, '侧放立方体枚举 18 个自动候选', initial.auto.candidateCount)
    assert(initial.auto.notes.length > 0, '展示自动候选搜索说明 notes', initial.auto.notes)
    assert(initial.actionCount === 0, '初始没有已保存手动动作', initial.actionCount)
    assert(initial.effective.effective === 'false', '初始无生效手动动作', initial.effective)
    assert(initial.saveDisabled === false && initial.verifyDisabled === false, '初始动作按钮可用')
    assert(initial.result.state === 'none', '初始无手动结果', initial.result.state)

    const context = await readContext()
    assert(Array.isArray(context.targetWorldPosition) && context.targetWorldPosition.length === 3, '只读上下文给出目标世界位姿', context)
    assert(context.request && Object.keys(context.request).length === 0, '未保存时请求不带 manualGrasp 字段', context.request)
    evidence.targetWorldPosition = context.targetWorldPosition
    evidence.initial = { workpiece: initial.workpiece, auto: initial.auto, binding: initial.binding }

    const placed = await page.evaluate(
      ({ position, quaternion }) => window.__SEEKDELTA_V20__.placeAssetForTest('P-01', position, quaternion),
      { position: context.targetWorldPosition, quaternion: SIDE },
    )
    assert(placed === true, 'placeAssetForTest 接受侧放受控输入', placed)
    await page.waitForFunction(
      () => {
        const workpiece = document.querySelector('[data-testid="manual-grasp-workpiece"]')
        const status = document.querySelector('[data-testid="plan-status"]')
        return (
          workpiece?.getAttribute('data-posture') === 'side' &&
          status?.getAttribute('data-state') === 'stale'
        )
      },
      null,
      { timeout: 30000 },
    )
    await sleepMs(300)
    const settled = await readState()
    assert(settled.workpiece.posture === 'side', '沉降后工件姿态 = 侧放 side', settled.workpiece)
    assert(settled.workpiece.motion === 'resting', '沉降后工件静止 resting', settled.workpiece.motion)
    assert(closeVector(settled.workpiece.quaternion, SIDE, 1e-3), '工件四元数保持 [√½,0,0,√½]（侧放）', settled.workpiece.quaternion)
    assert(
      closeVector(settled.workpiece.position, context.targetWorldPosition, 0.01),
      '侧放工件停留在目标落点附近（误差 ≤ 1 cm）',
      { settled: settled.workpiece.position, target: context.targetWorldPosition },
    )
    evidence.settledWorkpiece = settled.workpiece
    await screenshot(page, report, '01-manual-grasp-panel-side-cube.png', { note: '初始 ManualGraspPanel：活动工件 P-01 侧放静止，展示自动候选与参数区' })
  })

  await runStep(report, 'V20R36-02 · 标准 / 自动有限候选求解失败：place-unreachable，无许可；面板显示真实自动失败原因', async () => {
    const before = await readState()
    await loc(page, 'solve-plan').click()
    const after = await waitRevisionAfter(before.plan.revision)
    assert(after.plan.state === 'error', '自动求解后 plan-status=error', after.plan)
    assert(after.generation === 'none', '自动候选未生成完整方案 generation=none', after.generation)
    assert(after.validation === 'not-validated', '未验证 validation=not-validated', after.validation)
    assert(String(after.permit) === 'false', '无正常执行许可 permit=false', after.permit)
    // planner 旧粗码 place-unreachable 在真实评估中被细化为 geometric-unreachable +
    // shoulder-to-wrist-center-upper-bound-exceeded；失败阶段（放置上方）与 notes
    //（抓取阶段通过、放置阶段未通过）共同证明这是“放置阶段不可达”。
    assert(
      after.auto.failureCategory === 'geometric-unreachable',
      '自动失败分类 = geometric-unreachable（放置目标几何不可达）',
      after.auto,
    )
    assert(
      after.auto.failureCode === 'shoulder-to-wrist-center-upper-bound-exceeded',
      '自动失败细化原因 = shoulder-to-wrist-center-upper-bound-exceeded（解析腕心臂展上界）',
      after.auto.failureCode,
    )
    assert(after.auto.failureStage.includes('放置'), '自动失败阶段位于放置（放置上方 / 放置位）', after.auto.failureStage)
    assert(
      after.auto.failureText.includes('放置目标位姿'),
      '面板失败文案明确是放置目标位姿不可达',
      after.auto.failureText.slice(0, 400),
    )
    assert(
      after.auto.failureText.includes('抓取阶段通过') && after.auto.failureText.includes('放置阶段未通过'),
      '自动有限候选 notes 记录：抓取阶段通过、放置阶段未通过（旧粗码 place-unreachable 的真实语义）',
      after.auto.notes,
    )
    assert(
      after.failureText.includes('shoulder-to-wrist-center-upper-bound-exceeded'),
      'VerificationPanel 展示真实细化原因',
      after.failureText.slice(0, 500),
    )
    assert(after.failureText.includes('放置目标位姿'), 'VerificationPanel 失败文案为放置目标位姿几何不可达', after.failureText.slice(0, 500))
    assert(after.auto.candidateCount === 18, '失败后自动候选列表仍为 18 个（位姿假设，不是通过）', after.auto.candidateCount)
    assert(after.auto.notes.length > 0, '失败后仍展示候选搜索 notes', after.auto.notes)
    assert(after.result.state === 'none', '尚无手动示教结果', after.result.state)
    evidence.autoFailure = {
      plan: after.plan,
      generation: after.generation,
      validation: after.validation,
      permit: after.permit,
      failureCode: after.auto.failureCode,
      failureCategory: after.auto.failureCategory,
      failureStage: after.auto.failureStage,
      failureText: after.auto.failureText,
      verifyFailureText: after.failureText,
      notes: after.auto.notes,
      candidates: after.auto.candidates,
    }
    await captureElement('verification-panel', '02-auto-place-unreachable-verification.png', '自动有限候选真实失败：generation=none / permit=false / place-unreachable')
    await loc(page, 'manual-grasp-auto').locator(':scope > summary').click()
    await capturePanel('03-auto-candidates-and-failure.png', 'ManualGraspPanel：展示自动候选 18 个、搜索说明与真实失败原因 place-unreachable')
  })

  await runStep(report, 'V20R36-03 · 采用首个自动候选原值 + 标准朝下放置辅助 + 静态“验证抓取姿态”；未保存直接验证被拒', async () => {
    await loc(page, 'manual-grasp-use-first-candidate').click()
    await sleepMs(300)
    let state = await readState()
    const candidateId = state.auto.candidates[0]
    assert(state.seed.candidateId === candidateId, '采用首个自动候选，记录来源候选 ID', state.seed)
    assert(state.seed.original !== null, '记录候选原值（width/aperture/toolQuaternion/graspPosition/approachDir）', state.seed.original)
    assert(Number(state.draft.width) === 0.052, '回填宽度 width=0.052 m（52 mm 立方体对面）', state.draft.width)
    assert(Number(state.draft.aperture) > 0 && Number(state.draft.aperture) <= 1, '回填目标开度在 (0,1]', state.draft.aperture)
    assert(
      closeVector(state.draft.toolQuaternion.map(Number), state.seed.original.toolQuaternion, 1e-9),
      '回填抓取工具四元数 = 候选原值', { draft: state.draft.toolQuaternion, original: state.seed.original.toolQuaternion },
    )
    assert(
      closeVector(state.draft.graspPosition.map(Number), state.workpiece.position, 1e-6),
      '候选抓取中心 = 侧放工件实际沉降位置（首候选深度偏移 0）',
      { draft: state.draft.graspPosition, workpiece: state.workpiece.position },
    )
    assert(closeVector(state.draft.approachDir.map(Number), [0, 1, 0], 1e-9), '候选接近方向 = +Y 上方接近', state.draft.approachDir)
    assert(closeVector(state.seed.original.approachDir, [0, 1, 0], 1e-9), '候选原值接近方向 = +Y', state.seed.original.approachDir)
    assert(
      Math.abs(Number(state.expectedAperture) - Number(state.draft.aperture)) < 1e-9,
      '按宽度推导的期望开度 = 候选开度',
      { expected: state.expectedAperture, aperture: state.draft.aperture },
    )
    assert(state.result.state === 'none', '仅采用候选值不产生求解结果', state.result.state)
    assert(state.effective.effective === 'false', '采用候选值不等于保存生效', state.effective)
    assert(state.actionCount === 0, '采用候选值不创建动作', state.actionCount)

    // 标准朝下放置姿态辅助：原值 = 未设置（由公式推导），新值 = toolDown(目标偏航)。
    assert(state.standardPlace.quaternion && state.standardPlace.quaternion.length === 4, '面板展示标准朝下放置姿态四元数', state.standardPlace)
    assert(Number(state.standardPlace.yaw) === -19.8, '标准朝下姿态使用当前目标偏航 -19.8°', state.standardPlace.yaw)
    assert(state.derivedPlace && state.derivedPlace.length === 4, '面板展示未覆盖时规划器默认推导值', state.derivedPlace)
    assert(state.placeDiff.original === null && state.placeDiff.applied === null, '使用辅助前无“原值 → 新值”记录', state.placeDiff)
    await loc(page, 'manual-grasp-use-standard-place').click()
    await sleepMs(250)
    state = await readState()
    const standard = state.standardPlace.quaternion
    assert(state.placeDiff.original === null, '辅助记录原值 = 未设置（null）', state.placeDiff)
    assert(closeVector(state.placeDiff.applied, standard, 1e-12), '辅助记录新值 = 标准朝下四元数', state.placeDiff.applied)
    assert(closeVector(state.draft.placeToolQuaternion.map(Number), standard, 1e-9), '放置工具四元数字段被标准朝下姿态填充', { draft: state.draft.placeToolQuaternion, standard })
    assert(state.placeDiff.text.includes('未设置'), '“原值 → 新值”文本透明显示原值未设置', state.placeDiff.text)
    assert(state.helperText.includes('toolDown'), '辅助区显示标准值 / 推导值 / 说明', state.helperText.slice(0, 240))

    // 绑定说明：q_tool⁻¹ × q_object 由当前工件姿态与抓取工具姿态给出。
    assert(state.binding.relative && state.binding.relative.length === 4, '绑定区展示 q_tool⁻¹ × q_object', state.binding.relative)
    assert(closeVector(state.binding.object, SIDE, 1e-3), '绑定区工件姿态 = 侧放四元数', state.binding.object)
    assert(closeVector(state.binding.tool, state.seed.original.toolQuaternion, 1e-9), '绑定区工具姿态 = 候选原值工具姿态', state.binding.tool)
    assert(state.binding.note.includes('不做自动吸附'), '绑定说明明确“不做自动吸附 / 不承诺夹持力”', state.binding.note)

    // 静态“验证抓取姿态”：只做输入有效性校验，不运行规划 / 不授予许可。
    const revisionBefore = state.plan.revision
    await loc(page, 'manual-grasp-validate').click()
    await sleepMs(250)
    state = await readState()
    assert(state.manualValidation.ok === 'true', '静态校验通过 validation data-ok=true', state.manualValidation)
    assert(state.manualValidation.issues.length === 0, '静态校验无问题项', state.manualValidation.issues)
    assert(state.result.state === 'static-ok', '结果区标为 static-ok（仅静态）', state.result)
    assert(state.result.phase === 'static', 'phase=static（未求解）', state.result.phase)
    assert(state.result.permit === 'false', '静态校验 permit=false', state.result.permit)
    assert(state.result.generation === 'none' && state.result.validation === 'not-validated', '静态校验不伪造 generation / validation', state.result)
    assert(state.plan.revision === revisionBefore, '静态校验不触发规划（plan revision 不变）', state.plan)
    assert(state.plan.state === 'error' && String(state.permit) === 'false', '旧自动失败仍在，未产生许可', { plan: state.plan, permit: state.permit })
    assert(state.message.includes('不授予许可'), '面板文案明确静态校验不授予许可', state.message)

    // 未保存直接“验证接近与脱离并复核”：明确拒绝，不启动求解。
    await loc(page, 'manual-grasp-verify').click()
    await sleepMs(500)
    state = await readState()
    assert(state.result.state === 'rejected', '未保存直接验证 → rejected', state.result)
    assert(state.result.code === 'no-saved-action', '拒绝码 no-saved-action', state.result.code)
    assert(state.result.permit === 'false', '未保存验证不授予许可', state.result.permit)
    assert(state.plan.revision === revisionBefore, '未保存验证不启动真实求解（revision 不变）', state.plan)
    assert(state.actionCount === 0, '未保存不创建动作', state.actionCount)
    evidence.seededDraft = state.draft
    evidence.seed = state.seed
    evidence.standardPlace = { ...state.standardPlace, applied: state.placeDiff.applied }
    evidence.binding = state.binding
    await capturePanel('04-seeded-standard-down-validated.png', '采用候选原值 + 标准朝下放置姿态后的草稿：原值/新值、绑定说明与静态校验通过（无许可）')
  })

  await runStep(report, 'V20R36-04 · 保存为抓取动作 manual-grasp-1：稳定 ID + 冻结原始参数；保存不授予许可；请求进入 manualGraspOnly', async () => {
    const beforeSave = await readState()
    assert(beforeSave.actionCount === 0, '保存前无动作')
    await loc(page, 'manual-grasp-saved').locator(':scope > summary').click()
    await loc(page, 'manual-grasp-save').click()
    await page.waitForSelector('[data-testid="manual-grasp-action-manual-grasp-1"]', { timeout: 15000 })
    await sleepMs(300)
    const saved = await readState()
    assert(saved.actionCount === 1, '动作库新增 1 条', saved.actionCount)
    const action = saved.actions[0]
    assert(action.id === 'manual-grasp-1', '稳定 ID = manual-grasp-1', action.id)
    assert(action.permit === 'false', '动作记录 data-permit=false（保存不授予许可）', action.permit)
    assert(action.active === 'true', '新保存动作被标为 active', action.active)
    assert(action.outcome === 'none', '保存后尚未求解 outcome=none', action.outcome)
    assert(action.params && action.params.id === 'manual-grasp-1', '原始参数 JSON 保留 id', action.params)
    assert(action.params.width === 0.052, '原始参数 width=0.052', action.params.width)
    assert(closeNumber(action.params.aperture, Number(saved.draft.aperture), 1e-12), '原始参数 aperture 冻结为保存时的值', action.params.aperture)
    assert(
      closeVector(action.params.toolQuaternion, action.seedOriginal.toolQuaternion, 1e-9),
      '原始参数 toolQuaternion = 候选原值（12 位内）',
      action.params.toolQuaternion,
    )
    assert(closeVector(action.params.graspPosition, saved.workpiece.position, 1e-6), '原始参数 graspPosition = 沉降后的工件位置', action.params.graspPosition)
    assert(closeVector(action.params.approachDir, [0, 1, 0], 1e-12), '原始参数 approachDir = [0,1,0]', action.params.approachDir)
    assert(action.params.clearance === undefined, '原始参数 clearance 未填（沿用规划器默认多档）')
    assert(
      closeVector(action.params.placeToolQuaternion, saved.standardPlace.quaternion, 1e-9),
      '原始参数 placeToolQuaternion = 标准朝下放置姿态（新值冻结）',
      action.params.placeToolQuaternion,
    )
    assert(action.seedCandidateId === saved.seed.candidateId, '动作记录来源候选 ID', { action: action.seedCandidateId, seed: saved.seed.candidateId })
    assert(action.placePrevious === null, '动作记录放置姿态原值 = null（未设置）', action.placePrevious)
    assert(closeVector(action.placeApplied, saved.standardPlace.quaternion, 1e-12), '动作记录放置姿态新值 = 标准朝下四元数', action.placeApplied)
    assert(action.commandsText.includes('尚无'), '保存动作尚无对应指令（未求解）', action.commandsText)

    assert(saved.effective.effective === 'true', '保存后动作与草稿一致并生效', saved.effective)
    assert(saved.effective.actionId === 'manual-grasp-1', '生效动作 ID = manual-grasp-1', saved.effective)
    assert(saved.plan.state === 'stale', '保存使旧自动评估过期 plan-state=stale', saved.plan)
    assert(saved.result.state === 'none', '保存后无求解结果', saved.result.state)
    assert(saved.permit !== 'true', '保存后没有任何正常执行许可', saved.permit)
    assert(saved.message.includes('manual-grasp-1') && saved.message.includes('不授予许可'), '保存消息含稳定 ID 与不授予许可声明', saved.message)

    const context = await readContext()
    assert(context.effectiveId === 'manual-grasp-1', '只读上下文 effectiveId=manual-grasp-1', context.effectiveId)
    assert(context.request.manualGraspOnly === true, '保存后请求字段 manualGraspOnly=true', context.request)
    assert(context.request.manualGrasp?.id === 'manual-grasp-1', '请求 manualGrasp.id = manual-grasp-1', context.request.manualGrasp)
    assert(closeVector(context.request.manualGrasp.approachDir, [0, 1, 0], 1e-12), '请求 manualGrasp.approachDir=[0,1,0]', context.request.manualGrasp.approachDir)
    assert(
      closeVector(context.request.manualGrasp.placeToolQuaternion, saved.standardPlace.quaternion, 1e-9),
      '请求 manualGrasp.placeToolQuaternion = 标准朝下姿态',
      context.request.manualGrasp.placeToolQuaternion,
    )
    evidence.savedAction1 = { action, contextRequest: context.request }

    // 展开原始参数 JSON 以便截图证据可见；保留 DOM 文本供追溯。
    await page.locator('[data-testid="manual-grasp-action-manual-grasp-1"] summary').first().click()
    await sleepMs(200)
    await captureElement('manual-grasp-saved', '05-action-manual-grasp-1-frozen-params.png', '保存为抓取动作 manual-grasp-1：冻结原始参数 JSON（ID / width / aperture / toolQuaternion / graspPosition / approachDir / 标准朝下 placeToolQuaternion）')
  })

  await runStep(report, 'V20R36-05 · 真实 Worker manualGraspOnly 求解 + 统一复核通过：complete / passed / permit=true，指令 step-01..step-10', async () => {
    const before = await readState()
    await loc(page, 'manual-grasp-verify').click()
    const passed = await waitRevisionAfter(before.plan.revision)
    assert(passed.plan.state === 'ready', '手动示教求解 plan-state=ready', passed.plan)
    assert(passed.generation === 'complete', '完整生成 generation=complete', passed.generation)
    assert(passed.validation === 'passed', '统一验证通过 validation=passed', passed.validation)
    assert(String(passed.permit) === 'true', '正常执行许可 permit=true', passed.permit)
    assert(passed.failureText === '', '无 verify-failure 失败卡', passed.failureText)
    assert(passed.result.state === 'passed', '手动结果 state=passed', passed.result)
    assert(passed.result.phase === 'solve', '手动结果 phase=solve（真实规划）', passed.result.phase)
    assert(passed.result.generation === 'complete', '手动结果 generation=complete', passed.result.generation)
    assert(passed.result.validation === 'passed', '手动结果 validation=passed', passed.result.validation)
    assert(passed.result.permit === 'true', '手动结果 permit=true', passed.result.permit)
    assert(passed.result.actionId === 'manual-grasp-1', '手动结果归因 actionId=manual-grasp-1', passed.result.actionId)
    assert(passed.result.code === '', '通过时无失败码', passed.result.code)
    assert(passed.result.planId && passed.result.reviewId.startsWith('RV-'), '记录方案 ID 与复核记录 RV-*', { planId: passed.result.planId, reviewId: passed.result.reviewId })
    for (const stepId of STEP_IDS) {
      assert(passed.result.commandsText.includes(stepId), `结果区列出对应指令 ${stepId}`, passed.result.commandsText)
    }
    const action = passed.actions.find((item) => item.id === 'manual-grasp-1')
    assert(action.outcome === 'passed', '动作记录最近结果 = passed', action.outcome)
    assert(action.outcomeCode === '', '通过时动作记录无失败码', action.outcomeCode)
    assert(action.permit === 'false', '动作记录 permit 标记仍为保存时的 false（许可只来自当前评估）', action.permit)
    for (const stepId of STEP_IDS) {
      assert(action.commandsText.includes(stepId), `动作记录对应指令含 ${stepId}`, action.commandsText)
    }
    assert(passed.message.includes('manual-grasp-1') && passed.message.includes('通过'), '通过消息归因 manual-grasp-1', passed.message)
    const context = await readContext()
    assert(context.request.manualGraspOnly === true && context.request.manualGrasp?.id === 'manual-grasp-1', '通过后请求仍是 manualGraspOnly + manual-grasp-1', context.request)
    evidence.passResult = {
      plan: passed.plan,
      generation: passed.generation,
      validation: passed.validation,
      permit: passed.permit,
      result: passed.result,
      action,
      message: passed.message,
      verifyText: passed.verifyText,
    }
    await screenshot(page, report, '06-manual-grasp-passed-page.png', { note: '手动抓取示教真实通过：结果区 complete / passed / permit=true，指令 step-01..step-10（页面总览）' })
    await captureElement('verification-panel', '07-manual-grasp-passed-verification.png', 'VerificationPanel：手动示教真实求解后 result complete / passed / permit=true')
  })

  await runStep(report, 'V20R36-06 · 改小开度（×0.4）→ 旧许可立即过期；静态校验 aperture-mismatch；保存与验证均被明确拒绝、无许可', async () => {
    const passed = await readState()
    const originalApertureText = passed.draft.aperture
    const badAperture = String(Number(originalApertureText) * 0.4)
    await loc(page, 'manual-grasp-aperture').fill(badAperture)
    await page.waitForFunction(
      () =>
        document.querySelector('[data-testid="manual-grasp-effective"]')?.getAttribute('data-effective') === 'false' &&
        document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') === 'stale',
      null,
      { timeout: 15000 },
    )
    await sleepMs(200)
    let state = await readState()
    assert(state.plan.state === 'stale', '修改开度后旧评估过期 stale', state.plan)
    assert(state.permit !== 'true', '修改开度后旧 permit=true 不再显示', state.permit)
    assert(state.result.state === 'none', '修改开度后旧手动结果清空', state.result.state)
    assert(state.effective.effective === 'false', '草稿与已保存原始参数不一致 → 手动动作暂不生效', state.effective)
    assert(state.actionCount === 1, '改草稿不新增 / 不改写已保存动作', state.actionCount)
    const editedContext = await readContext()
    assert(Object.keys(editedContext.request).length === 0, '草稿修改后请求不再携带 manualGrasp（未保存修改不生效）', editedContext.request)

    await loc(page, 'manual-grasp-validate').click()
    await sleepMs(250)
    state = await readState()
    assert(state.manualValidation.ok === 'false', '静态校验 data-ok=false', state.manualValidation)
    const mismatch = state.manualValidation.issues.find((issue) => issue.code === 'aperture-mismatch')
    assert(Boolean(mismatch), '出现 aperture-mismatch 问题项', state.manualValidation.issues)
    assert(mismatch.field === 'aperture', '问题定位到 aperture 字段', mismatch.field)
    assert(state.result.state === 'rejected', '静态校验失败 → 结果 rejected', state.result)
    assert(state.result.code === 'aperture-mismatch', '结果拒绝码 aperture-mismatch', state.result.code)
    assert(state.result.permit === 'false' && state.result.phase === 'static', '错误开度不授予许可且 phase=static', state.result)
    assert(state.result.generation === 'none' && state.result.validation === 'not-validated', '未进入求解，不伪造规划结果', state.result)

    const revisionBeforeSave = state.plan.revision
    await loc(page, 'manual-grasp-save').click()
    await sleepMs(300)
    state = await readState()
    assert(state.actionCount === 1, '错误开度不能保存：动作库仍只有 manual-grasp-1', state.actionCount)
    assert(state.result.state === 'rejected' && state.result.code === 'aperture-mismatch', '保存被拒后结果仍为 aperture-mismatch rejected', state.result)
    assert(state.message.includes('未保存'), '保存消息明确“未保存”', state.message)

    await loc(page, 'manual-grasp-verify').click()
    await sleepMs(700)
    state = await readState()
    assert(state.plan.revision === revisionBeforeSave, '错误开度不启动真实求解（revision 不变）', state.plan)
    assert(state.result.state === 'rejected', '验证请求被拒 rejected', state.result)
    assert(state.result.code === 'aperture-mismatch', '验证拒绝码 aperture-mismatch', state.result.code)
    assert(state.result.generation === 'none' && state.result.validation === 'not-validated', '错误开度不生成 / 不验证', state.result)
    assert(state.result.permit === 'false' && state.permit !== 'true', '错误开度无许可', { resultPermit: state.result.permit, panelPermit: state.permit })
    assert(state.message.includes('未通过'), '验证消息明确静态校验未通过', state.message)
    evidence.wrongAperture = {
      badAperture,
      validationOk: state.manualValidation.ok,
      issues: state.manualValidation.issues,
      result: state.result,
      plan: state.plan,
      message: state.message,
    }
    await capturePanel('08-wrong-aperture-rejected.png', '错误开度 ×0.4：旧许可过期；静态校验 aperture-mismatch；保存 / 验证明确拒绝、无许可')

    // 恢复正确开度：草稿重新与 manual-grasp-1 一致，但不自动恢复许可。
    await loc(page, 'manual-grasp-aperture').fill(originalApertureText)
    await page.waitForFunction(
      () =>
        document.querySelector('[data-testid="manual-grasp-effective"]')?.getAttribute('data-effective') === 'true',
      null,
      { timeout: 15000 },
    )
    await sleepMs(200)
    state = await readState()
    assert(state.effective.effective === 'true', '恢复开度后 manual-grasp-1 重新生效', state.effective)
    assert(state.plan.state === 'stale' && state.result.state === 'none', '恢复开度不自动求解 / 不沿用旧许可', { plan: state.plan, result: state.result })
    assert(state.permit !== 'true', '恢复开度后仍无许可', state.permit)
    evidence.restoredApertureText = originalApertureText
  })

  await runStep(report, 'V20R36-07 · 错误接近方向 [-1,0,0]：保存 manual-grasp-2；真实求解在 pick-approach 碰撞拒绝（旧粗码 no-safe-approach → 评估细化 approach-or-retract-segment-collision）、无许可；原 manual-grasp-1 保留', async () => {
    await loc(page, 'manual-grasp-approach-x').fill('-1')
    await loc(page, 'manual-grasp-approach-y').fill('0')
    await loc(page, 'manual-grasp-approach-z').fill('0')
    await sleepMs(250)
    let state = await readState()
    assert(closeVector(state.draft.approachDir.map(Number), [-1, 0, 0], 1e-12), '草稿接近方向改为 [-1,0,0]', state.draft.approachDir)
    assert(state.effective.effective === 'false', '接近方向改动后旧动作暂不生效', state.effective)
    assert(state.result.state === 'none', '草稿改动不沿用旧结果', state.result.state)

    await loc(page, 'manual-grasp-save').click()
    await page.waitForSelector('[data-testid="manual-grasp-action-manual-grasp-2"]', { timeout: 15000 })
    await sleepMs(300)
    state = await readState()
    assert(state.actionCount === 2, '动作库新增 manual-grasp-2（共 2 条）', state.actionCount)
    const a2 = state.actions.find((item) => item.id === 'manual-grasp-2')
    const a1 = state.actions.find((item) => item.id === 'manual-grasp-1')
    assert(Boolean(a2) && Boolean(a1), '同时保留 manual-grasp-1 与 manual-grasp-2', state.actions.map((item) => item.id))
    assert(a2.params.id === 'manual-grasp-2' && a2.permit === 'false', 'manual-grasp-2 原始参数 ID 与 permit=false', a2)
    assert(closeVector(a2.params.approachDir, [-1, 0, 0], 1e-12), 'manual-grasp-2 冻结原始参数 approachDir=[-1,0,0]', a2.params.approachDir)
    assert(a2.outcome === 'none', 'manual-grasp-2 保存后尚未求解', a2.outcome)
    assert(a1.active === 'false' && a2.active === 'true', '当前生效动作切到 manual-grasp-2', { a1: a1.active, a2: a2.active })
    assert(closeVector(a1.params.approachDir, [0, 1, 0], 1e-12), 'manual-grasp-1 原始参数未被改写（approachDir 仍 [0,1,0]）', a1.params.approachDir)
    assert(a1.outcome === 'passed', 'manual-grasp-1 历史结果保留 passed（仅供查阅）', a1.outcome)
    assert(state.plan.state === 'stale' && state.result.state === 'none', '保存 manual-grasp-2 后旧结果过期', { plan: state.plan, result: state.result })
    const context = await readContext()
    assert(context.request.manualGraspOnly === true && context.request.manualGrasp?.id === 'manual-grasp-2', '请求切换为 manual-grasp-2 + manualGraspOnly', context.request)
    assert(closeVector(context.request.manualGrasp.approachDir, [-1, 0, 0], 1e-12), '请求 manualGrasp.approachDir=[-1,0,0]', context.request.manualGrasp.approachDir)
    evidence.savedAction2 = { action: a2, retainedAction1: a1, contextRequest: context.request }

    const beforeFail = await readState()
    await loc(page, 'manual-grasp-verify').click()
    const failed = await waitRevisionAfter(beforeFail.plan.revision)
    assert(failed.plan.state === 'error', '错误接近方向求解 plan-state=error', failed.plan)
    assert(failed.generation === 'none', '未生成候选 generation=none', failed.generation)
    assert(failed.validation === 'not-validated', '未进入验证 validation=not-validated', failed.validation)
    assert(String(failed.permit) === 'false', '无正常执行许可 permit=false', failed.permit)
    assert(failed.result.state === 'failed', '手动结果 state=failed', failed.result)
    assert(failed.result.phase === 'solve', '手动结果来自真实求解 phase=solve', failed.result.phase)
    assert(failed.result.permit === 'false', '失败结果 permit=false', failed.result.permit)
    // planner 旧粗码 no-safe-approach 在真实评估中细化为 approach-or-retract-segment-collision，
    // 阶段 pick-approach、措辞“取件接近段”与 category=other 共同证明这是接近段碰撞拒绝。
    assert(
      failed.result.code === 'approach-or-retract-segment-collision',
      '真实失败细化原因 = approach-or-retract-segment-collision',
      failed.result.code,
    )
    assert(failed.result.actionId === 'manual-grasp-2', '失败归因 manual-grasp-2', failed.result.actionId)
    assert(failed.result.generation === 'none' && failed.result.validation === 'not-validated', '失败不伪造 generation / validation', failed.result)
    assert(
      failed.failureText.includes('approach-or-retract-segment-collision'),
      'VerificationPanel 显示细化原因 approach-or-retract-segment-collision',
      failed.failureText.slice(0, 500),
    )
    assert(failed.failureText.includes('pick-approach'), '失败阶段 = pick-approach（取件接近段）', failed.failureText.slice(0, 500))
    assert(failed.failureText.includes('取件接近段'), '失败措辞指出取件接近段未找到无碰撞路径', failed.failureText.slice(0, 600))
    const a2After = failed.actions.find((item) => item.id === 'manual-grasp-2')
    const a1After = failed.actions.find((item) => item.id === 'manual-grasp-1')
    assert(
      a2After.outcome === 'failed' && a2After.outcomeCode === 'approach-or-retract-segment-collision',
      'manual-grasp-2 历史结果记录 failed / approach-or-retract-segment-collision',
      a2After,
    )
    assert(a2After.permit === 'false', '失败动作 data-permit=false', a2After.permit)
    assert(!a2After.commandsText.includes('step-01'), '失败动作无对应指令（不伪造）', a2After.commandsText)
    assert(a1After.outcome === 'passed', 'manual-grasp-1 历史结果仍保留', a1After.outcome)
    assert(closeVector(a1After.params.placeToolQuaternion, state.standardPlace.quaternion, 1e-9), 'manual-grasp-1 的放置工具四元数原值仍可追溯', a1After.params.placeToolQuaternion)
    evidence.wrongApproach = {
      action2: a2After,
      retainedAction1: a1After,
      plan: failed.plan,
      generation: failed.generation,
      validation: failed.validation,
      permit: failed.permit,
      result: failed.result,
      failureText: failed.failureText,
      message: failed.message,
    }
    await screenshot(page, report, '09-wrong-approach-rejected-page.png', { note: '错误接近方向 [-1,0,0]：真实求解在 pick-approach 碰撞拒绝（旧粗码 no-safe-approach → 细化 approach-or-retract-segment-collision）/ generation=none / permit=false（页面总览）' })
    await captureElement('verification-panel', '10-wrong-approach-rejected-verification.png', 'VerificationPanel：错误接近方向被真实规划拒绝（pick-approach / approach-or-retract-segment-collision，取件接近段未找到无碰撞路径），无许可')
    await captureElement('manual-grasp-saved', '11-two-actions-traceable.png', '动作库可追溯：manual-grasp-1（曾通过，原始参数冻结）与 manual-grasp-2（曾失败 approach-or-retract-segment-collision）并存')
  })

  await runStep(report, 'V20R36-08 · 回选 manual-grasp-1：加载冻结原始参数并重新生效，但不沿用旧许可；原值 / 新值仍可追溯', async () => {
    const failed = await readState()
    await loc(page, 'manual-grasp-select-manual-grasp-1').click()
    await sleepMs(350)
    const state = await readState()
    assert(closeVector(state.draft.approachDir.map(Number), [0, 1, 0], 1e-12), '回选后草稿 approachDir 恢复 [0,1,0]', state.draft.approachDir)
    assert(closeVector(state.draft.placeToolQuaternion.map(Number), state.standardPlace.quaternion, 1e-9), '回选后草稿放置工具四元数恢复标准朝下值', state.draft.placeToolQuaternion)
    assert(state.effective.effective === 'true' && state.effective.actionId === 'manual-grasp-1', 'manual-grasp-1 重新生效', state.effective)
    assert(state.result.state === 'none', '回选不沿用旧结果', state.result.state)
    assert(state.plan.state === 'stale' && state.permit !== 'true', '回选后无当前许可，需重新验证', { plan: state.plan, permit: state.permit })
    assert(state.actionCount === 2, '动作库仍有 2 条可追溯记录', state.actionCount)
    const context = await readContext()
    assert(context.request.manualGraspOnly === true && context.request.manualGrasp?.id === 'manual-grasp-1', '回选后请求切回 manual-grasp-1 + manualGraspOnly', context.request)
    assert(closeVector(context.request.manualGrasp.approachDir, [0, 1, 0], 1e-12), '回选后请求 approachDir=[0,1,0]', context.request.manualGrasp.approachDir)
    assert(closeVector(context.request.manualGrasp.placeToolQuaternion, state.standardPlace.quaternion, 1e-9), '回选后请求 placeToolQuaternion 原值可用', context.request.manualGrasp.placeToolQuaternion)
    evidence.restoredContext = { request: context.request, effective: state.effective, plan: state.plan, result: state.result }
    await capturePanel('12-restored-original-params-no-permit.png', '回选 manual-grasp-1：原始参数恢复并生效，但旧许可已被清除（stale / 无结果 / 无许可）')
  })

  await runStep(report, 'V20R36-09 · 无 pageerror / 应用 console.error / HTTP 失败；只读辅助未替代 planner / validator', async () => {
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP / 资源失败应为 0', report.httpErrors)
    const final = await readState()
    assert(final.actionCount === 2, '最终动作库：manual-grasp-1 / manual-grasp-2 均可追溯', final.actionCount)
    evidence.final = {
      plan: final.plan,
      effective: final.effective,
      actions: final.actions.map((item) => ({ id: item.id, outcome: item.outcome, outcomeCode: item.outcomeCode, params: item.params })),
    }
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round36.png', {
        fullPage: false,
        note: String(error?.message || error).slice(0, 300),
      })
    } catch {
      // keep original error
    }
  }
  throw error
} finally {
  await writeFile(path.join(outDir, 'evidence.json'), JSON.stringify({ ...evidence, reportSummary: { steps: report.steps.length, assertions: report.assertions.length, screenshots: report.screenshots.length } }, null, 2))
  await saveReport(report)
  await browser?.close()
}

console.log(
  `V2.0-4 G04 手动抓取示教 UI 走查完成：steps=${report.steps.filter((step) => step.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
