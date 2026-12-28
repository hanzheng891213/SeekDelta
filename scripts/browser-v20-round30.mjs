import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0-2C 三维姿态预览 · 真实 Edge / WebGL2 走查。
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round30.mjs
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, loc, sleep,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R30_OUT || 'test-results/v20-round30')
const jsonPath = path.join(outDir, 'browser-v20-round30.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round30', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push('V2.0-2C：黄色目标坐标轴随位姿输入（位置 / 姿态）；求解后可切换半透明候选姿态（青色）；修改输入后候选清除；预览不移动机器人本体。')

let browser
let page

async function readState() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const panel = get('pose-solve-panel')
    return {
      candidate: panel?.getAttribute('data-candidate') ?? '',
      candidateVisible: panel?.getAttribute('data-candidate-visible') ?? '',
      toggleChecked: get('pose-candidate-toggle')?.checked ?? null,
      toggleDisabled: get('pose-candidate-toggle')?.disabled ?? null,
      candidateState: (get('pose-candidate-state')?.textContent || '').replace(/\s+/g, ' ').trim(),
      status: get('pose-solve-status')?.getAttribute('data-status') ?? '',
      x: get('pose-x')?.value ?? '',
      z: get('pose-z')?.value ?? '',
    }
  })
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await openWorkspaceTool(page, 'pose')
  await page.waitForSelector('[data-testid="pose-solve-panel"]', { timeout: 60000 })
  await sleep(500)

  await runStep(report, 'V20R30-01 · 未求解：无候选姿态，候选切换禁用；黄目标坐标轴随输入（待求解）', async () => {
    const initial = await readState()
    assert(initial.candidate === 'false', '未求解 data-candidate=false', initial.candidate)
    assert(initial.toggleDisabled === true, '无候选时切换禁用', initial.toggleDisabled)
    assert(initial.candidateState.includes('尚无候选姿态'), '候选状态文字：尚无候选姿态', initial.candidateState)
  })

  await runStep(report, 'V20R30-02 · 使用当前末端 → 求解：候选可用（半透明青色），默认显示，可切换隐藏 / 显示', async () => {
    await loc(page, 'pose-sync-current').click()
    await sleep(120)
    let state = await readState()
    assert(state.status === 'idle', '求解前状态 idle', state.status)
    await loc(page, 'solve-pose').click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="pose-solve-status"]')?.getAttribute('data-status') === 'solved',
      null,
      { timeout: 15000 },
    )
    state = await readState()
    assert(state.candidate === 'true', '求解后候选可用 data-candidate=true', state.candidate)
    assert(state.candidateVisible === 'true', '默认显示候选', state.candidateVisible)
    assert(state.toggleDisabled === false, '求解后可切换')
    assert(state.toggleChecked === true, '切换复选框为选中')
    assert(state.candidateState.includes('候选可用'), '候选状态文字：候选可用', state.candidateState)
    await screenshot(page, report, '01-pose-preview-candidate.png', { note: '位姿求解后：黄色目标坐标轴 + 半透明青色候选姿态（同一 TCP）' })

    await loc(page, 'pose-candidate-toggle').click()
    await sleep(200)
    state = await readState()
    assert(state.candidateVisible === 'false', '切换后隐藏候选', state.candidateVisible)
    assert(state.toggleChecked === false, '复选框未选中')
    assert(state.candidate === 'true', '隐藏候选不撤销求解结果')
    await loc(page, 'pose-candidate-toggle').click()
    await sleep(200)
    state = await readState()
    assert(state.candidateVisible === 'true', '再次切换显示候选', state.candidateVisible)
  })

  await runStep(report, 'V20R30-03 · 修改位姿输入 → 旧解与候选清除（黄目标实时移动）；不产生评估 / 许可', async () => {
    const before = await readState()
    const z = loc(page, 'pose-z')
    await z.fill(String((Number(before.z) + 0.02).toFixed(4)))
    await z.press('Tab')
    await sleep(200)
    const state = await readState()
    assert(state.status === 'idle', '修改输入后旧解撤销', state.status)
    assert(state.candidate === 'false', '修改输入后候选清除', state.candidate)
    assert(state.toggleDisabled === true, '无候选时切换禁用')
    assert(state.candidateState.includes('尚无候选姿态'), '候选状态回到尚无候选', state.candidateState)
    const planState = await page.evaluate(() => document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') ?? '')
    assert(planState !== 'planning', '预览 / 求解不触发任务规划', planState)
    await screenshot(page, report, '02-pose-preview-invalidated.png', { note: '修改输入后旧解 / 候选清除；目标坐标轴实时移动' })
  })

  await runStep(report, 'V20R30-04 · 无页面异常 / console.error / HTTP 失败', async () => {
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round30.png', { fullPage: true, note: String(error?.message || error) })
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
  `V2.0-2C 三维姿态预览浏览器走查完成：steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
