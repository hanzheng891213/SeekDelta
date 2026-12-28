import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0-5 A 续教成功 / 失败反例 · 真实 Edge / WebGL2 走查（G12 专项）。
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round20.mjs
 *
 * 流程：90 样本部分轨迹复核（中断于 v20-movel）→ 从此处继续示教（v2 工作副本，切分前缀）→
 * 原样复核仍为空/部分（强制不可达目标不得通过，无许可）→ 在编辑器删除失败指令并追加可达 MoveJ →
 * 复核 → 完整生成 + 验证通过 + 正常执行许可；前缀指令保持原样；原部分轨迹仍可重新选回复核失败。
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, loc, sleep,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R20_OUT || 'test-results/v20-round20')
const jsonPath = path.join(outDir, 'browser-v20-round20.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round20', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push('G12 / V2.0-5 A：部分轨迹续教 —— 原样复核仍 partial 无许可；修复后完整通过获许可；前缀保持；原失败运行可恢复重选。')

const deg = (v) => (v * Math.PI) / 180
const partialPlan = {
  format: 'seekdelta.motion-plan/1',
  id: 'v20-partial-90',
  name: '受控部分轨迹 · 90 样本',
  description: 'MoveJ 1.78 s (90 样本) 后接不可达 MoveL',
  source: 'manual',
  robotId: 'axis-6r',
  initialJoints: [6, -20, 40, 0, -45, 0].map(deg),
  homeJoints: [6, -20, 40, 0, -45, 0].map(deg),
  sampleInterval: 0.02,
  commands: [
    {
      id: 'v20-movej', label: 'MoveJ 90 样本', kind: 'MoveJ', phase: 'approach', duration: 1.78,
      targetJoints: [10, -25, 40, 5, -50, 15].map(deg),
    },
    {
      id: 'v20-movel', label: '不可达 MoveL', kind: 'MoveL', phase: 'approach',
      targetPose: { position: [5, 1.2, 0], quaternion: [0, 0, 0, 1] },
    },
  ],
}

let browser
let page

async function readState() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const text = (id) => (get(id)?.textContent || '').replace(/\s+/g, ' ').trim()
    const status = get('plan-status')
    const summary = get('review-target-summary')
    return {
      state: status?.getAttribute('data-state') ?? '',
      revision: Number(status?.getAttribute('data-plan-revision') ?? 0),
      generation: get('result-generation')?.getAttribute('data-value') ?? '',
      validation: get('result-validation')?.getAttribute('data-value') ?? '',
      permit: get('result-permit')?.getAttribute('data-value') ?? '',
      reviewId: summary?.getAttribute('data-plan-id') ?? '',
      commandIds: [...document.querySelectorAll('[data-testid="plan-editor-commands"] [data-command-id]')].map((row) =>
        row.getAttribute('data-command-id'),
      ),
      json: get('plan-editor-command-json')?.value ?? '',
      interruptionCommand: text('interruption-command'),
      continuationMessage: text('continuation-message'),
      continuationStatus: get('continuation-status')?.getAttribute('data-available') ?? '',
      draftText: text('plan-editor-id'),
    }
  })
}

async function waitRevisionAfter(previousRevision, expectedStates = ['ready', 'error'], timeout = 180000) {
  await page.waitForFunction(
    ({ rev, states }) => {
      const status = document.querySelector('[data-testid="plan-status"]')
      if (!status) return false
      const state = status.getAttribute('data-state')
      return states.includes(state) && Number(status.getAttribute('data-plan-revision') ?? 0) > rev
    },
    { rev: previousRevision, states: expectedStates },
    { timeout },
  )
  await sleep(250)
  return readState()
}

async function revalidate() {
  const before = await readState()
  assert(before.state !== 'planning', '等待前不是 planning 状态', before.state)
  await openWorkspaceTool(page, 'verify')
  await loc(page, 'revalidate-retained').click()
  return waitRevisionAfter(before.revision)
}

async function selectPlanRow(id) {
  await openWorkspaceTool(page, 'editor')
  await page.locator(`[data-testid="plan-editor-command-${id}"] .pe-command-select`).click()
  await sleep(180)
  return readState()
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await openWorkspaceTool(page, 'continue')
  await page.waitForSelector('[data-testid="continuation-panel"]', { timeout: 60000 })
  await sleep(400)

  await runStep(report, 'V20R20-01 · 受控 90 样本部分轨迹复核：generation=partial、validation=incomplete、无许可', async () => {
    await page.evaluate((plan) => window.__SEEKDELTA_V20__.registerExternalPlan(plan), partialPlan)
    await sleep(200)
    const done = await revalidate()
    assert(done.state === 'error', '部分候选 status=error', done.state)
    assert(done.generation === 'partial', 'generation=partial', done.generation)
    assert(done.validation === 'incomplete', 'validation=incomplete', done.validation)
    assert(String(done.permit) === 'false', 'permit=false', done.permit)
    assert(done.interruptionCommand.includes('v20-movel'), '中断指令为 v20-movel', done.interruptionCommand)
    assert(done.continuationStatus === 'true', '续教可用', done.continuationStatus)
  })

  await runStep(report, 'V20R20-02 · 从此处继续示教 → v2 工作副本；原样复核仍 partial（强制不可达目标反例不得通过）', async () => {
    await openWorkspaceTool(page, 'continue')
    await loc(page, 'start-continuation').click()
    await page.waitForFunction(
      () => (document.querySelector('[data-testid="continuation-message"]')?.textContent || '').includes('续教工作副本'),
      null,
      { timeout: 10000 },
    )
    await sleep(200)
    let state = await readState()
    assert(state.draftText.includes('v20-partial-90-v2'), '工作副本 ID v20-partial-90-v2', state.draftText)
    assert(state.commandIds.join(',') === 'v20-movej-prefix,v20-movej,v20-movel', '工作副本含切分前缀 + 原失败指令', state.commandIds)
    const prefixBefore = JSON.parse(state.json)
    assert(prefixBefore.sourceCommandIds?.[0] === 'v20-movej', '切分前缀来源 = v20-movej', prefixBefore.sourceCommandIds)
    assert(prefixBefore.targetJoints?.[0] === (10 * Math.PI) / 180, '切分前缀终点 = 最后有效样本关节 10°', prefixBefore.targetJoints?.[0])

    const asIs = await revalidate()
    assert(asIs.state === 'error', '原样复核仍 error（部分）', asIs.state)
    assert(asIs.generation === 'partial', '原样复核 generation=partial', asIs.generation)
    assert(asIs.validation === 'incomplete', '原样复核 validation=incomplete', asIs.validation)
    assert(String(asIs.permit) === 'false', '原样复核无正常执行许可', asIs.permit)
    assert(asIs.interruptionCommand.includes('v20-movel'), '仍中断在 v20-movel', asIs.interruptionCommand)
    assert(asIs.reviewId === 'v20-partial-90-v2', '复核对象仍是续教副本', asIs.reviewId)
    await screenshot(page, report, '01-continuation-still-fails.png', { note: '续教副本原样复核：不可达目标仍使部分候选不通过、无许可' })
  })

  await runStep(report, 'V20R20-03 · 编辑续教副本：删除不可达 MoveL + 追加可达 MoveJ → 完整生成 + 验证通过 + 正常执行许可；前缀不变', async () => {
    const prefixBefore = await selectPlanRow('v20-movej-prefix')
    const prefixJsonBefore = prefixBefore.json

    await openWorkspaceTool(page, 'editor')
    await loc(page, 'plan-editor-delete-v20-movel').click()
    await sleep(200)
    await loc(page, 'plan-editor-insert-MoveJ').click()
    await sleep(250)
    let state = await readState()
    assert(state.commandIds.length === 3, '编辑后 3 条指令', state.commandIds)
    assert(state.commandIds[0] === 'v20-movej-prefix' && state.commandIds[1] === 'v20-movej', '前段指令保留原 ID', state.commandIds)
    assert(!state.commandIds.includes('v20-movel'), '不可达 MoveL 已删除')

    const passed = await revalidate()
    assert(passed.state === 'ready', '修复后 plan-status=ready', passed.state)
    assert(passed.generation === 'complete', '修复后 generation=complete', passed.generation)
    assert(passed.validation === 'passed', '修复后 validation=passed', passed.validation)
    assert(String(passed.permit) === 'true', '修复后 permit=true（正常执行许可）', passed.permit)
    assert(passed.reviewId === 'v20-partial-90-v2', '复核对象仍是续教副本 v2', passed.reviewId)
    assert(passed.continuationStatus === 'false', '已获评估后 continuation-status 回到不可用（无旧评估可续）', passed.continuationStatus)

    // 前段指令对象与参数逐位不变（按编辑前读到的 JSON 对比）。
    const prefixAfter = await selectPlanRow('v20-movej-prefix')
    assert(prefixAfter.json === prefixJsonBefore, '前段指令 v20-movej-prefix 参数逐位未变', { before: prefixJsonBefore.slice(0, 120), after: prefixAfter.json.slice(0, 120) })
    await screenshot(page, report, '02-continuation-repaired-passed.png', { note: '续教修复后：完整生成 + 验证通过 + normalExecution 许可' })
  })

  await runStep(report, 'V20R20-04 · 原失败运行仍可恢复重选：选回 v20-partial-90 复核仍 partial、无许可', async () => {
    await openWorkspaceTool(page, 'verify')
    await loc(page, 'review-plan-select').selectOption('v20-partial-90')
    await sleep(350)
    const reloaded = await revalidate()
    assert(reloaded.reviewId === 'v20-partial-90', '重新选回原部分方案', reloaded.reviewId)
    assert(reloaded.generation === 'partial', '原失败运行复核仍 partial', reloaded.generation)
    assert(reloaded.validation === 'incomplete', '原失败运行 validation=incomplete', reloaded.validation)
    assert(String(reloaded.permit) === 'false', '原失败运行无许可', reloaded.permit)
    assert(reloaded.interruptionCommand.includes('v20-movel'), '仍中断在 v20-movel', reloaded.interruptionCommand)
    await screenshot(page, report, '03-original-failure-recovered.png', { note: '原失败运行仍可重新选回并复核（partial / 无许可）' })
  })

  await runStep(report, 'V20R20-05 · 无页面异常 / console.error / HTTP 失败', async () => {
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round20.png', { fullPage: true, note: String(error?.message || error) })
    } catch {
      // keep original error
    }
  }
  throw error
} finally {
  await saveReport(report)
  await browser?.close()
}
console.log(
  `V2.0-5 A 续教成功/失败反例走查完成：steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
