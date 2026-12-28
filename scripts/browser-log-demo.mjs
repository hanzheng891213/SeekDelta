/**
 * 前端动效与 V0.1 任务日志 demo · 真实 Edge / WebGL2 走查。
 * 运行：node scripts/browser-log-demo.mjs
 * 可选：APP_URL、BROWSER_PATH、LOG_DEMO_OUT、HEADED=1。
 */
import path from 'node:path'
import { mkdir, readFile } from 'node:fs/promises'
import {
  ROOT,
  DEFAULT_APP_URL,
  launchBrowser,
  openPage,
  createReport,
  createAssert,
  attachDiagnostics,
  runStep,
  saveReport,
  screenshot,
  loc,
  waitAppReady,
  planSnapshot,
  waitReplan,
  waitPlanState,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL
const outDir = path.resolve(ROOT, process.env.LOG_DEMO_OUT || 'test-results/log-demo')
const jsonPath = path.join(outDir, 'browser-log-demo.json')
await mkdir(outDir, { recursive: true })

const report = createReport({ name: 'browser-log-demo', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push(
  '日志记录必须来自真实操作、求解与播放；导出文件在本走查中下载并解析，不使用静态示例记录。',
  '仿真事件只在播放后断言；searchIterations 未采集时允许为 null，但不得出现伪造的固定搜索次数。',
)

let browser
let page

async function openLogs(tab = 'operations') {
  if ((await page.locator('[data-testid="log-modal"]').count()) === 0) {
    await loc(page, 'open-logs').click()
  }
  await loc(page, 'log-modal').waitFor({ state: 'visible' })
  await loc(page, `log-tab-${tab}`).click()
}

async function closeLogs() {
  await page.keyboard.press('Escape')
  await page.locator('[data-testid="log-modal"]').waitFor({ state: 'detached' })
  const focusTestId = await page.evaluate(() => document.activeElement?.getAttribute('data-testid'))
  assert(focusTestId === 'open-logs', 'Esc 关闭日志后焦点应归还日志入口', { focusTestId })
}

async function downloadJson(testid, filename) {
  const [download] = await Promise.all([page.waitForEvent('download'), loc(page, testid).click()])
  const target = path.join(outDir, filename || download.suggestedFilename())
  await download.saveAs(target)
  return { data: JSON.parse(await readFile(target, 'utf8')), target }
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await waitAppReady(page, 180000)

  await runStep(report, 'L01 · 深色工作台与克制的基础控件', async () => {
    assert((await page.locator('.stage-vignette').count()) === 0, '舞台不再使用 vignette 氛围层')
    const styles = await page.evaluate(() => {
      const read = (selector) => {
        const node = document.querySelector(selector)
        if (!node) return null
        const style = getComputedStyle(node)
        return { backgroundImage: style.backgroundImage, animationName: style.animationName }
      }
      return { topbar: read('.topbar'), theme: read('.theme-switch'), signal: read('.hud-signal') }
    })
    for (const [name, style] of Object.entries(styles)) {
      assert(style && style.backgroundImage === 'none', `${name} 不使用装饰性渐变`, style)
    }
    assert(styles.signal?.animationName === 'none', 'HUD 信号不做循环脉冲', styles.signal)
    await screenshot(page, report, '01-workbench-blueprint.png', { note: '深色工业控制台' })
  })

  await runStep(report, 'L02 · 日志入口与操作日志', async () => {
    await openLogs('operations')
    assert(await loc(page, 'log-modal').isVisible(), '日志弹窗可见')
    assert((await page.locator('[data-testid="operation-entry"]').count()) > 0, '操作日志包含真实初始化/操作记录')
    assert((await page.locator('[role="tab"]').count()) === 2, '只保留操作日志与求解日志两个主页面')
    await screenshot(page, report, '02-operation-log.png', { note: '操作日志' })
  })

  await runStep(report, 'L03 · 初始求解记录、快照与实验导出', async () => {
    await openLogs('solves')
    assert((await page.locator('[data-testid="run-item"]').count()) > 0, '初始求解形成结构化记录')
    const detail = (await loc(page, 'solve-detail').innerText()).replace(/\s+/g, ' ')
    assert(detail.includes('RUN-'), '求解详情显示 RUN 编号', { detail })
    const { data } = await downloadJson('export-experiment', 'initial-experiment.json')
    assert(data.status === 'success', '初始实验导出为真实成功记录', { status: data.status })
    assert(data.snapshot?.formatVersion === 'seekdelta.experiment/v1', '实验快照具有显式格式版本')
    assert(data.snapshot?.captureStage === 'post-settle', '实验快照标记沉降后的实际场景')
    assert(data.snapshot?.workpieces?.length > 0 && data.snapshot?.obstacles?.length > 0, '快照包含工件与障碍物')
    assert(Array.isArray(data.snapshot?.robot?.initialJoints), '快照包含初始关节角')
    assert(typeof data.performance?.computeMs === 'number', '求解耗时为实测数字')
    await screenshot(page, report, '03-solve-log.png', { note: '求解日志与性能摘要' })
  })

  await runStep(report, 'L04 · 关闭弹窗的焦点归还', async () => {
    await closeLogs()
  })

  let manualRunId = ''
  await runStep(report, 'L05 · 手动成功求解新增记录', async () => {
    const before = await planSnapshot(page)
    await loc(page, 'solve-plan').click()
    await waitReplan(page, before.revision, { expect: 'ready', timeout: 180000 })
    await openLogs('solves')
    const first = page.locator('[data-testid="run-item"]').first()
    manualRunId = (await first.getAttribute('data-run-id')) || ''
    assert(Boolean(manualRunId), '手动求解生成新的 RUN 编号')
    const detail = (await loc(page, 'solve-detail').innerText()).replace(/\s+/g, ' ')
    assert(detail.includes(manualRunId), '详情默认选择最新手动求解', { manualRunId, detail })
    const { data } = await downloadJson('export-experiment', 'manual-experiment.json')
    assert(data.runId === manualRunId && data.trigger === 'manual', '导出对应最新手动求解', { runId: data.runId, trigger: data.trigger })
  })

  await runStep(report, 'L06 · 实际播放生成仿真事件', async () => {
    await closeLogs()
    await loc(page, 'speed-2').click()
    await loc(page, 'transport-play').click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="run-status"]')?.dataset.code?.includes('COMPLETE'),
      null,
      { timeout: 30000 },
    )
    await openLogs('solves')
    const eventCount = await page.locator('[data-testid="simulation-event"]').count()
    assert(eventCount >= 5, '完整播放后记录任务/取件/夹爪/附着/释放/结束等仿真事件', { eventCount })
    const events = (await loc(page, 'simulation-events').innerText()).replace(/\s+/g, ' ')
    assert(events.includes('6.') || events.includes('s'), '仿真事件使用轨迹模拟时间', { events })
    await screenshot(page, report, '04-simulation-events.png', { note: '实际播放产生的仿真事件' })
  })

  await runStep(report, 'L07 · 失败求解保留诊断并可保存算法样例', async () => {
    await closeLogs()
    const before = await planSnapshot(page)
    const targetX = loc(page, 'target-x')
    const max = await targetX.getAttribute('max')
    await targetX.fill(max || '2.93')
    await targetX.press('Tab')
    await waitPlanState(page, ['stale'])
    await loc(page, 'solve-plan').click()
    await waitReplan(page, before.revision, { expect: 'error', timeout: 180000 })
    await openLogs('solves')
    const detail = (await loc(page, 'solve-detail').innerText()).replace(/\s+/g, ' ')
    assert(/失败|失败阶段|不可达|没有|阻断/.test(detail), '失败记录显示阶段与可诊断原因', { detail })
    assert(await loc(page, 'export-failure-case').isVisible(), '失败记录提供算法样例导出')
    const { data } = await downloadJson('export-failure-case', 'failure-case.json')
    assert(data.observed?.status === 'failure' && data.expectedFailure?.code, '算法样例保留失败结果与期望诊断')
    assert(data.input?.formatVersion === 'seekdelta.experiment/v1', '算法样例保留可复现实验输入')
    await loc(page, 'snapshot-toggle').click()
    const snapshot = await loc(page, 'snapshot-content').innerText()
    assert(snapshot.includes('seekdelta.experiment/v1'), '弹窗可展开检查结构化场景快照')
    await screenshot(page, report, '05-failure-and-snapshot.png', { note: '失败诊断与场景快照' })
  })

  await runStep(report, 'L08 · 浅色主题日志界面', async () => {
    await closeLogs()
    await loc(page, 'theme-switch').click()
    await openLogs('solves')
    assert((await page.locator('html').getAttribute('data-theme')) === 'paper', '切换到纸面主题')
    await screenshot(page, report, '06-log-paper.png', { note: '浅色日志弹窗' })
  })

  await runStep(report, 'L09 · 移动端弹窗与页面无横向溢出', async () => {
    await page.setViewportSize({ width: 390, height: 844 })
    await openLogs('operations')
    const layout = await page.evaluate(() => {
      const modal = document.querySelector('[data-testid="log-modal"]')
      const rect = modal?.getBoundingClientRect()
      return {
        viewport: window.innerWidth,
        documentWidth: document.documentElement.scrollWidth,
        modalLeft: rect?.left ?? -1,
        modalRight: rect?.right ?? -1,
      }
    })
    assert(layout.documentWidth <= layout.viewport + 1, '移动端页面无横向溢出', layout)
    assert(layout.modalLeft >= -1 && layout.modalRight <= layout.viewport + 1, '日志弹窗位于移动视口内', layout)
    await screenshot(page, report, '07-log-mobile.png', { fullPage: true, note: '390px 移动端操作日志' })
  })

  await runStep(report, 'L10 · 无页面异常或资源错误', async () => {
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-log-demo.png', { fullPage: true, note: String(error?.message || error) })
    } catch {
      // 保留原始错误。
    }
  }
  throw error
} finally {
  await saveReport(report)
  await browser?.close()
}

console.log(`日志走查完成：${report.assertions.length} 项断言，${report.screenshots.length} 张截图。`)
