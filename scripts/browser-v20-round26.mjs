import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0-6 浏览器草稿保存 / 刷新后恢复 · 真实 Edge / WebGL2 走查。
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round26.mjs
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, loc, sleep,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R26_OUT || 'test-results/v20-round26')
const jsonPath = path.join(outDir, 'browser-v20-round26.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round26', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push('V2.0-6 部分：浏览器草稿（localStorage）保存 → 刷新页面 → 恢复草稿还原方案库 / 场景；坏草稿被拒且不污染。自动恢复 / 新建复制另存 / runRecords 未做。')

const joints = [0, -0.2, 0.4, 0, -0.5, 0]
const plan = {
  format: 'seekdelta.motion-plan/1',
  id: 'plan-draft-a',
  name: '草稿样例方案',
  description: 'draft browser fixture',
  source: 'manual',
  robotId: 'axis-6r',
  initialJoints: joints,
  homeJoints: joints,
  sampleInterval: 0.02,
  commands: [
    { id: 'plan-draft-a-cmd-1', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: joints },
    { id: 'plan-draft-a-cmd-2', kind: 'Gripper', phase: 'grasp', duration: 0.4, targetAperture: 0.3, endWorkpieceState: 'gripped' },
    { id: 'plan-draft-a-cmd-3', kind: 'Gripper', phase: 'place', duration: 0.4, targetAperture: 1, endWorkpieceState: 'placed' },
  ],
}
const DRAFT_KEY = 'seekdelta.project.draft/1'

let browser
let page

async function readState() {
  return page.evaluate((key) => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const text = (id) => (get(id)?.textContent || '').replace(/\s+/g, ' ').trim()
    return {
      message: text('project-package-message'),
      issues: [...document.querySelectorAll('[data-testid="project-package-issues"] li')].map((li) =>
        (li.textContent || '').replace(/\s+/g, ' ').trim(),
      ),
      draftState: text('project-draft-state'),
      restoreDisabled: get('project-restore-draft')?.disabled ?? null,
      planOptions: [...document.querySelectorAll('[data-testid="review-plan-select"] option')].map((o) => (o.textContent || '').trim()),
      reviewId: get('review-target-summary')?.getAttribute('data-plan-id') ?? '',
      planState: get('plan-status')?.getAttribute('data-state') ?? '',
      storedDraftLength: (() => {
        try { return (localStorage.getItem(key) || '').length } catch { return -1 }
      })(),
    }
  }, DRAFT_KEY)
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await openWorkspaceTool(page, 'project')
  await page.waitForSelector('[data-testid="project-package-panel"]', { timeout: 60000 })
  await sleep(500)

  await runStep(report, 'V20R26-01 · 初始无草稿（恢复按钮禁用）；登记方案并保存浏览器草稿', async () => {
    const initial = await readState()
    assert(initial.draftState.includes('暂无草稿') || initial.draftState === '', '初始无草稿', initial.draftState)
    assert(initial.restoreDisabled === true, '初始“恢复草稿”禁用')
    await page.evaluate((p) => window.__SEEKDELTA_V20__.registerExternalPlan(p), plan)
    await sleep(200)
    await loc(page, 'project-save-draft').click()
    await sleep(250)
    const saved = await readState()
    assert(saved.message.includes('已保存浏览器草稿'), '显示已保存浏览器草稿', saved.message)
    assert(saved.storedDraftLength > 100, 'localStorage 中存在草稿内容', saved.storedDraftLength)
    assert(saved.draftState.includes('已有草稿'), '草稿状态显示已有草稿', saved.draftState)
    assert(saved.restoreDisabled === false, '“恢复草稿”可用')
    await screenshot(page, report, '01-draft-saved.png', { note: '保存浏览器草稿到 localStorage' })
  })

  await runStep(report, 'V20R26-02 · 刷新页面 → 工作区回到初始（非自动恢复）→ 点“恢复草稿”还原方案库', async () => {
    await page.reload({ waitUntil: 'domcontentloaded', timeout: 180000 })
    await openWorkspaceTool(page, 'project')
    await page.waitForSelector('[data-testid="project-package-panel"]', { timeout: 60000 })
    await sleep(500)
    const afterReload = await readState()
    assert(afterReload.planOptions.length === 0 || afterReload.reviewId === '', '刷新后未自动恢复草案（工作区初始）', afterReload.planOptions)
    assert(afterReload.storedDraftLength > 100, '刷新后 localStorage 草稿仍在', afterReload.storedDraftLength)
    assert(afterReload.draftState.includes('已有草稿'), '刷新后草稿状态仍显示已有草稿', afterReload.draftState)
    assert(afterReload.restoreDisabled === false, '刷新后“恢复草稿”可用')

    await loc(page, 'project-restore-draft').click()
    await page.getByTestId('confirm-replacement').click()
    await page.waitForFunction(
      () => (document.querySelector('[data-testid="project-package-message"]')?.textContent || '').includes('已从浏览器草稿恢复工作区'),
      null,
      { timeout: 10000 },
    )
    await sleep(250)
    const restored = await readState()
    assert(restored.message.includes('已从浏览器草稿恢复工作区'), '提示已从草稿恢复', restored.message)
    assert(restored.planOptions.some((text) => text.includes('plan-draft-a')), '恢复后方案库含 plan-draft-a', restored.planOptions)
    assert(restored.reviewId === 'plan-draft-a', '恢复后复核对象为 plan-draft-a', restored.reviewId)
    assert(restored.planState === 'stale', '恢复后进入待复核 stale（历史许可不继承）', restored.planState)
    await screenshot(page, report, '02-draft-restored.png', { note: '刷新页面后点“恢复草稿”：方案库 / 场景还原，回到待复核' })
  })

  await runStep(report, 'V20R26-03 · 坏草稿（非法格式）恢复被拒：字段定位 issues，当前工作区不被污染', async () => {
    const before = await readState()
    await page.evaluate((key) => {
      const draft = JSON.parse(localStorage.getItem(key))
      draft.format = 'seekdelta.project/999'
      localStorage.setItem(key, JSON.stringify(draft))
    }, DRAFT_KEY)
    await loc(page, 'project-restore-draft').click()
    await page.getByTestId('confirm-replacement').click()
    await page.waitForFunction(
      () => (document.querySelector('[data-testid="project-package-message"]')?.textContent || '').includes('导入失败'),
      null,
      { timeout: 10000 },
    )
    await sleep(200)
    const bad = await readState()
    assert(bad.message.includes('导入失败'), '坏草稿显示导入失败', bad.message)
    assert(bad.issues.some((issue) => issue.includes('format')), 'issues 定位到 format 字段', bad.issues)
    assert(bad.planOptions.join(',') === before.planOptions.join(','), '坏草稿不污染现有方案库', bad.planOptions)
    assert(bad.reviewId === before.reviewId, '坏草稿不改变当前复核对象')
    await screenshot(page, report, '03-draft-invalid.png', { note: '坏草稿被拒：字段定位 issues，工作区不污染' })
  })

  await runStep(report, 'V20R26-04 · 无页面异常 / console.error / HTTP 失败', async () => {
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round26.png', { fullPage: true, note: String(error?.message || error) })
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
  `V2.0-6 草稿保存 / 刷新恢复浏览器走查完成：steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
