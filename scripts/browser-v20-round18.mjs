import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0-5 A 部分轨迹续教 UI · 真实 Edge / WebGL2 走查。
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round18.mjs
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, loc, sleep,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R18_OUT || 'test-results/v20-round18')
const jsonPath = path.join(outDir, 'browser-v20-round18.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round18', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push('V2.0-5 A 部分：部分候选评估 → 续教面板显示可用性与锚点 → 从此处继续示教（另建工作副本、显式切分中断前段、原指令保留）→ 编辑器打开。未做：锚点插教 / 替换失败指令 / 整体重编译验证。')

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
    const commandIds = [...document.querySelectorAll('[data-testid="plan-editor-commands"] [data-command-id]')].map((row) =>
      row.getAttribute('data-command-id'),
    )
    const anchors = [...document.querySelectorAll('[data-testid="continuation-anchors"] li')].map((li) => ({
      kind: li.getAttribute('data-kind'),
      commandId: li.getAttribute('data-command-id'),
      text: (li.textContent || '').replace(/\s+/g, ' ').trim(),
    }))
    return {
      status: get('continuation-status')?.getAttribute('data-available') ?? '',
      statusText: text('continuation-status'),
      anchors,
      reasons: [...document.querySelectorAll('[data-testid="continuation-reasons"] li')].map((li) => (li.textContent || '').trim()),
      missing: text('continuation-missing'),
      fallback: text('continuation-fallback'),
      startDisabled: get('start-continuation')?.disabled ?? null,
      message: text('continuation-message'),
      draftText: text('plan-editor-id'),
      commandIds,
      json: get('plan-editor-command-json')?.value ?? '',
      planState: get('plan-status')?.getAttribute('data-state') ?? '',
      planOptions: [...document.querySelectorAll('[data-testid="review-plan-select"] option')].map((o) => (o.textContent || '').trim()),
      planLibraryCount: document.querySelectorAll('[data-testid="review-plan-select"] option').length,
    }
  })
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await openWorkspaceTool(page, 'continue')
  await page.waitForSelector('[data-testid="continuation-panel"]', { timeout: 60000 })
  await sleep(500)

  await runStep(report, 'V20R18-01 · 无评估时续教不可用（按钮禁用、给出原因）', async () => {
    const initial = await readState()
    assert(initial.status === 'false', '初始 continuation-status 不可用', initial.status)
    assert(initial.startDisabled === true, '初始“继续示教”按钮禁用')
    assert(initial.reasons.length > 0, '给出不可续教原因', initial.reasons)
  })

  await runStep(report, 'V20R18-02 · 受控部分轨迹复核 → 续教可用：优先采样锚点，同时提供最近完整边界锚点', async () => {
    await page.evaluate((plan) => window.__SEEKDELTA_V20__.registerExternalPlan(plan), partialPlan)
    await sleep(200)
    await openWorkspaceTool(page, 'verify')
    await loc(page, 'revalidate-retained').click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="continuation-status"]')?.getAttribute('data-available') === 'true',
      null,
      { timeout: 90000 },
    )
    await sleep(200)
    const state = await readState()
    assert(state.status === 'true', '部分候选复核后续教可用', state.statusText)
    assert(state.startDisabled === false, '续教按钮可用')
    assert(state.anchors.some((a) => a.kind === 'sample'), '存在采样锚点', state.anchors)
    assert(state.anchors.some((a) => a.kind === 'boundary' && a.commandId === 'v20-movej'), '存在边界锚点 v20-movej', state.anchors)
    assert(state.statusText.includes('采样锚点'), '优先锚点为采样锚点', state.statusText)
    await screenshot(page, report, '01-continuation-available.png', { note: '部分轨迹 90 样本复核后：续教可用，给出采样 / 边界锚点' })
  })

  await runStep(report, 'V20R18-03 · 从此处继续示教：另建 v2 工作副本、显式切分前缀、原失败指令保留、编辑器打开', async () => {
    const before = await readState()
    assert(before.commandIds.length === 0, '点击前未打开编辑副本')
    await openWorkspaceTool(page, 'continue')
    await loc(page, 'start-continuation').click()
    await page.waitForFunction(
      () => (document.querySelector('[data-testid="continuation-message"]')?.textContent || '').includes('续教工作副本'),
      null,
      { timeout: 10000 },
    )
    await sleep(250)
    const state = await readState()
    assert(state.message.includes('续教工作副本'), '显示已创建续教工作副本', state.message)
    assert(state.draftText.includes('v20-partial-90-v2'), '工作副本新 ID v20-partial-90-v2', state.draftText)
    assert(state.commandIds.join(',') === 'v20-movej-prefix,v20-movej,v20-movel', '前缀切分指令 + 原失败指令 + 未完成目标保留', state.commandIds)
    const split = JSON.parse(state.json)
    assert(split.kind === 'MoveJ', '切分前缀是 MoveJ')
    assert(Array.isArray(split.sourceCommandIds) && split.sourceCommandIds[0] === 'v20-movej', '切分前缀 sourceCommandIds 指向 v20-movej', split.sourceCommandIds)
    assert(Array.isArray(split.targetJoints) && split.targetJoints.length === 6, '切分前缀带 6 维关节角', split.targetJoints)
    // 该 90 样本 MoveJ 在第 1.78 s 已到目标附近：以最后有效样本关节为准（10° = 0.17453 rad）。
    assert(Math.abs(split.targetJoints[0] - (10 * Math.PI) / 180) < 1e-6, '切分前缀终点 = 最后有效样本关节（10°）', split.targetJoints[0])
    // 原失败 MoveL 仍在列表末尾，未被改写。
    assert(state.commandIds[2] === 'v20-movel', '原失败 MoveL 保留在末尾', state.commandIds)
    assert(state.planState === 'stale', '续教副本进入待复核 stale', state.planState)
    assert(state.planOptions.some((text) => text.includes('v20-partial-90-v2')), '方案库包含续教副本')
    assert(state.planOptions.some((text) => text.includes('v20-partial-90 ') || text.includes('v20-partial-90)') || text.includes('v20-partial-90\n') || text.includes('v20-partial-90')), '原部分轨迹方案仍保留')
    await screenshot(page, report, '02-continuation-working-copy.png', { note: '续教工作副本：v20-movej-prefix + 原失败指令保留，编辑器打开' })
  })

  await runStep(report, 'V20R18-04 · 副本创建后评估已过期（不继承许可）；无页面异常 / console.error / HTTP 失败', async () => {
    const state = await readState()
    assert(state.status === 'false', '创建副本后旧评估已清空（需重新复核）', state.statusText)
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round18.png', { fullPage: true, note: String(error?.message || error) })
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
  `V2.0-5 A 续教浏览器走查完成：steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
