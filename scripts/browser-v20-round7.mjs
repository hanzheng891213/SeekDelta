import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0 2C（部分）位姿求解与四判断 · 真实 Edge / WebGL2 走查。
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round7.mjs
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, loc, sleep,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R7_OUT || 'test-results/v20-round7')
const jsonPath = path.join(outDir, 'browser-v20-round7.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round7', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push('V2.0-2C（部分）：位姿面板六个滑块 + 精确输入；求解后显示四个独立判断；修改输入撤销旧解；无解不伪造关节。')
let browser
let page

async function readPose() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const attr = (id, name) => get(id)?.getAttribute(name) ?? null
    const value = (id) => get(id)?.value ?? ''
    return {
      status: attr('pose-solve-status', 'data-status'),
      reachable: attr('pose-judgement-reachable', 'data-ok'),
      posture: attr('pose-judgement-posture', 'data-ok'),
      direct: attr('pose-judgement-direct', 'data-ok'),
      path: attr('pose-judgement-path', 'data-ok'),
      judgements: Boolean(get('pose-judgements')),
      x: value('pose-x'),
      z: value('pose-z'),
      sliderX: value('pose-slider-x'),
      sliderCount: document.querySelectorAll('[data-testid^="pose-slider-"]').length,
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
  await sleep(400)

  await runStep(report, 'V20R7-01 · 位姿面板有六个滑块和精确输入；初始无旧解/无判断', async () => {
    const initial = await readPose()
    assert(initial.status === 'idle', '初始位姿求解 status=idle', initial.status)
    assert(initial.sliderCount === 6, '六个位姿滑块存在', initial.sliderCount)
    assert(initial.judgements === false, '未求解时不显示四判断')
  })

  await runStep(report, 'V20R7-02 · 使用当前末端 → 求解：四判断 = 有解 / 姿态安全 / 直达安全 / 路径可连接', async () => {
    await loc(page, 'pose-sync-current').click()
    await sleep(120)
    await loc(page, 'solve-pose').click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="pose-solve-status"]')?.getAttribute('data-status') === 'solved',
      null,
      { timeout: 15000 },
    )
    const solved = await readPose()
    assert(solved.judgements === true, '求解后显示四判断')
    assert(solved.reachable === 'ok', '目标有解=true', solved.reachable)
    assert(solved.posture === 'ok', '目标姿态安全=true', solved.posture)
    assert(solved.direct === 'ok', '当前位置直达安全=true', solved.direct)
    assert(solved.path === 'ok', '相邻路径可连接=true', solved.path)
    await screenshot(page, report, '01-pose-four-judgements.png', { note: '位姿求解：四判断独立显示，均为 ok' })
  })

  await runStep(report, 'V20R7-03 · 修改精确输入 / 拖动滑块 → 旧解立即撤销（status=idle）', async () => {
    const before = await readPose()
    const z = loc(page, 'pose-z')
    await z.fill(String((Number(before.z) + 0.02).toFixed(4)))
    await z.press('Tab')
    await sleep(150)
    const changed = await readPose()
    assert(changed.status === 'idle', '修改精确输入后旧解失效（idle）', changed.status)
    assert(changed.judgements === false, '旧判断不再显示')

    // 用滑块输入修改 x：设置 range 值并派发 input 事件（与用户拖动同一路径）。
    await page.evaluate(() => {
      const input = document.querySelector('[data-testid="pose-slider-x"]')
      input.value = '0.35'
      input.dispatchEvent(new Event('input', { bubbles: true }))
    })
    await sleep(150)
    const slided = await readPose()
    assert(Math.abs(Number(slided.x) - 0.35) < 1e-6, '滑块修改写回精确输入 x=0.35', slided.x)
    assert(slided.status === 'idle', '滑块修改同样撤销旧解', slided.status)
    await screenshot(page, report, '02-pose-input-invalidated.png', { note: '修改输入/滑块：旧解与四判断立即撤销' })
  })

  await runStep(report, 'V20R7-04 · 无页面异常 / 应用 console.error / HTTP 失败', async () => {
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP 资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round7.png', { fullPage: true, note: String(error?.message || error) })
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
  `V2.0 2C（部分）浏览器走查完成：steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
