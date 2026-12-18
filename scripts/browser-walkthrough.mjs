import { chromium } from 'playwright-core'
import { mkdir, writeFile } from 'node:fs/promises'
import path from 'node:path'

const url = process.env.APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(process.env.EVIDENCE_DIR || 'test-results/visual')
const browserPath = process.env.BROWSER_PATH || 'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe'
await mkdir(outDir, { recursive: true })

const results = { url, startedAt: new Date().toISOString(), steps: [], assertions: [], console: [], screenshots: [], failures: [] }
let browser
let failed = false

function assert(condition, message, details) {
  if (!condition) {
    const error = new Error(message)
    error.details = details
    throw error
  }
  results.assertions.push({ message, passed: true })
}

async function runStep(name, fn) {
  const started = Date.now()
  try {
    await fn()
    results.steps.push({ name, ok: true, ms: Date.now() - started })
    console.log(`PASS  ${name} (${Date.now() - started} ms)`)
  } catch (error) {
    failed = true
    results.steps.push({ name, ok: false, ms: Date.now() - started, error: String(error?.stack || error) })
    results.failures.push({ step: name, message: String(error?.message || error), details: error?.details ?? null })
    console.error(`FAIL  ${name}: ${error?.message || error}`)
    throw error
  }
}

const byTestId = (page, id) => page.locator(`[data-testid="${id}"]`)
const textOf = async (page, id) => ((await byTestId(page, id).innerText()) || '').replace(/\s+/g, ' ').trim()
const numberFrom = async (page, id) => Number.parseFloat(await textOf(page, id))
const timelineSeconds = async (page) => Number.parseFloat(await textOf(page, 'timeline-time'))
const num = (value) => Math.round(value * 1000) / 1000

async function fillNumber(locator, value) {
  await locator.fill(String(value))
  await locator.press('Tab')
}

async function clickTimelineAt(page, ratio) {
  const box = await byTestId(page, 'timeline-track').boundingBox()
  if (!box) throw new Error('timeline track is not visible')
  await page.mouse.click(box.x + box.width * ratio, box.y + box.height / 2)
}

try {
  browser = await chromium.launch({
    executablePath: browserPath,
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-webgl', '--ignore-gpu-blocklist', '--enable-unsafe-swiftshader'],
  })
  const context = await browser.newContext({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 1, locale: 'zh-CN' })
  const page = await context.newPage()
  const pageErrors = []
  page.on('pageerror', (error) => { pageErrors.push(error.message); results.console.push(`[pageerror] ${error.message}`) })
  page.on('console', (message) => {
    if (message.type() === 'error') results.console.push(`[console.error] ${message.text()}`)
  })

  await runStep('01 初始加载与 WebGL 可用性', async () => {
    await page.goto(url, { waitUntil: 'networkidle' })
    await page.waitForSelector('canvas.simulation-canvas', { timeout: 15000 })
    await page.waitForTimeout(1200)
    assert((await page.title()).includes('AXIS-6R'), '页面标题应包含 AXIS-6R')
    assert((await page.locator('html').getAttribute('data-theme')) === 'blueprint', '默认主题应为 blueprint')
    assert((await textOf(page, 'run-status')).includes('READY'), '初始运行状态应为 READY')
    assert((await textOf(page, 'now-playing')).includes('01 / 10'), '初始步骤应为 01 / 10')
    assert((await textOf(page, 'timeline-time')).startsWith('00.00'), '初始时间应为 00.00')
    assert((await textOf(page, 'visible-count')) === '09/09', '默认应显示 9 个对象')
    const metrics = await page.evaluate(() => {
      const canvas = document.querySelector('canvas.simulation-canvas')
      const gl = canvas.getContext('webgl2')
      const rect = canvas.getBoundingClientRect()
      return {
        glVersion: gl ? gl.getParameter(gl.VERSION) : null,
        canvas: { width: canvas.width, height: canvas.height, cssW: rect.width, cssH: rect.height },
        bodyW: document.body.scrollWidth,
        innerW: innerWidth,
        leftClientH: document.querySelector('.left-rail')?.clientHeight,
        leftScrollH: document.querySelector('.left-rail')?.scrollHeight,
        inspectorClientH: document.querySelector('.inspector')?.clientHeight,
        inspectorScrollH: document.querySelector('.inspector')?.scrollHeight,
        theme: document.documentElement.dataset.theme,
      }
    })
    results.initialMetrics = metrics
    console.log('INITIAL METRICS', JSON.stringify(metrics))
    assert(metrics.glVersion?.startsWith('WebGL 2.0'), '应获得 WebGL 2 上下文')
    assert(metrics.canvas.cssW > 500 && metrics.canvas.cssH > 500, '3D 画布应占据主舞台')
    assert(metrics.bodyW === metrics.innerW, '1440 宽度下不应出现横向页面溢出')
    await page.screenshot({ path: path.join(outDir, '01-blueprint-initial.png') })
    results.screenshots.push('01-blueprint-initial.png')
  })

  await runStep('02 对象图层显隐', async () => {
    await byTestId(page, 'toggle-obstacle').click()
    assert((await byTestId(page, 'toggle-obstacle').getAttribute('aria-pressed')) === 'false', '障碍物开关应变为关闭')
    assert((await textOf(page, 'visible-count')).startsWith('08/09'), '隐藏障碍物后计数应为 08/09')
    await page.waitForTimeout(150)
    await page.screenshot({ path: path.join(outDir, '02-blueprint-obstacle-hidden.png') })
    results.screenshots.push('02-blueprint-obstacle-hidden.png')
    await byTestId(page, 'toggle-obstacle').click()
    assert((await byTestId(page, 'toggle-obstacle').getAttribute('aria-pressed')) === 'true', '障碍物开关应恢复')
    assert((await textOf(page, 'visible-count')) === '09/09', '恢复后计数应为 09/09')
  })

  await runStep('03 自动序列播放、暂停、倍速与完成', async () => {
    await byTestId(page, 'transport-play').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="run-status"]')?.textContent?.includes('RUNNING'), null, { timeout: 3000 })
    await page.waitForTimeout(1500)
    const runningTime = await timelineSeconds(page)
    assert(runningTime > 0.6 && runningTime < 3, `播放 1.5s 后时间应前进，实际 ${runningTime}`)
    await page.screenshot({ path: path.join(outDir, '03-blueprint-running.png') })
    results.screenshots.push('03-blueprint-running.png')

    await byTestId(page, 'transport-play').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="run-status"]')?.textContent?.includes('HOLD'), null, { timeout: 3000 })
    const pausedAt = await timelineSeconds(page)
    await page.waitForTimeout(450)
    const pausedLater = await timelineSeconds(page)
    assert(Math.abs(pausedLater - pausedAt) < 0.06, `暂停后时间应保持稳定，实际 ${pausedAt} -> ${pausedLater}`)

    await byTestId(page, 'speed-2').click()
    assert((await byTestId(page, 'speed-2').getAttribute('aria-pressed')) === 'true', '2× 倍速应处于选中状态')
    await byTestId(page, 'transport-play').click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="run-status"]')?.textContent?.includes('COMPLETE'),
      null,
      { timeout: 15000 },
    )
    await page.waitForTimeout(250)
    const finalTime = await textOf(page, 'timeline-time')
    assert(finalTime.startsWith('10.10'), `完成时应停在 10.10 s，实际 ${finalTime}`)
    assert((await textOf(page, 'now-playing')).includes('任务完成'), '完成文案应显示任务完成')
    assert((await page.locator('.now-meta').innerText()).includes('传送带已放置'), '完成后工件状态应为传送带已放置')
    assert((await textOf(page, 'run-status')).includes('COMPLETE'), '完成后状态徽标应为 COMPLETE')
    const finalTcp = [await numberFrom(page, 'tcp-x'), await numberFrom(page, 'tcp-y'), await numberFrom(page, 'tcp-z')]
    results.finalTcp = finalTcp
    assert(Math.abs(finalTcp[0] - 0.646) < 0.002 && Math.abs(finalTcp[1] - 0.445) < 0.002 && Math.abs(finalTcp[2] + 0.068) < 0.002, `完成后 TCP 应回到安全位，实际 ${finalTcp}`)
    await page.screenshot({ path: path.join(outDir, '04-blueprint-completed.png') })
    results.screenshots.push('04-blueprint-completed.png')

    await byTestId(page, 'transport-reset').click()
    assert((await textOf(page, 'run-status')).includes('READY'), '复位后应为 READY')
    assert((await textOf(page, 'now-playing')).includes('01 / 10'), '复位后应从第 01 步开始')
    assert((await textOf(page, 'timeline-time')).startsWith('00.00'), '复位后时间应为 00.00')
    assert((await page.locator('.now-meta').innerText()).includes('物料箱待取'), '复位后工件应回到物料箱')
  })

  await runStep('04 时间轴定位、拖拽/键盘与中途回放视图', async () => {
    await clickTimelineAt(page, 0.52)
    await page.waitForTimeout(200)
    const seekTime = await timelineSeconds(page)
    assert(Math.abs(seekTime - 5.25) < 0.25, `点击 52% 时间轴应到约 5.25 s，实际 ${seekTime}`)
    assert((await textOf(page, 'run-status')).includes('HOLD'), '时间轴定位后应处于暂停状态')
    assert((await textOf(page, 'now-playing')).includes('回转对准目标'), '5.2 s 应处于回转对准目标段')
    assert((await page.locator('.now-meta').innerText()).includes('夹爪夹持'), '该段工件应处于夹爪夹持状态')
    await page.screenshot({ path: path.join(outDir, '05-blueprint-carry-transfer.png') })
    results.screenshots.push('05-blueprint-carry-transfer.png')

    await byTestId(page, 'timeline-track').focus()
    await page.keyboard.press('End')
    await page.waitForTimeout(150)
    assert((await timelineSeconds(page)).toFixed(2) === '10.10', 'End 键应定位到终点')
    assert((await textOf(page, 'run-status')).includes('COMPLETE'), 'End 键定位终点后应为 COMPLETE')
    await page.keyboard.press('Home')
    await page.waitForTimeout(150)
    assert((await timelineSeconds(page)).toFixed(2) === '0.00', 'Home 键应定位到起点')
    assert((await textOf(page, 'run-status')).includes('READY'), 'Home 键定位后应为 READY')
  })

  await runStep('05 手动关节输入与安全位', async () => {
    const before = [await numberFrom(page, 'tcp-x'), await numberFrom(page, 'tcp-y'), await numberFrom(page, 'tcp-z')]
    await fillNumber(byTestId(page, 'joint-J1-number'), 30)
    await page.waitForTimeout(200)
    assert((await textOf(page, 'run-status')).includes('MANUAL'), '手动修改关节后应进入 MANUAL')
    assert((await textOf(page, 'now-playing')).includes('手动示教'), '手动模式标题应更新')
    const after = [await numberFrom(page, 'tcp-x'), await numberFrom(page, 'tcp-y'), await numberFrom(page, 'tcp-z')]
    results.manualJ1Tcp = { before, after }
    assert(Math.hypot(after[0] - before[0], after[1] - before[1], after[2] - before[2]) > 0.1, `手动转 J1 后 TCP 应明显变化，实际 ${JSON.stringify({ before, after })}`)
    assert((await byTestId(page, 'ik-status').getAttribute('data-tone')) === 'idle', '手动改关节后 IK 反馈应回到待求解')
    await page.screenshot({ path: path.join(outDir, '06-blueprint-manual-jog.png') })
    results.screenshots.push('06-blueprint-manual-jog.png')

    await byTestId(page, 'joints-home').click()
    await page.waitForTimeout(200)
    const home = [await numberFrom(page, 'tcp-x'), await numberFrom(page, 'tcp-y'), await numberFrom(page, 'tcp-z')]
    assert(Math.abs(home[0] - before[0]) < 0.005 && Math.abs(home[1] - before[1]) < 0.005 && Math.abs(home[2] - before[2]) < 0.005, '安全位应恢复初始 TCP')
    assert((await byTestId(page, 'joint-J1-number').inputValue()) === '6.0', '安全位应恢复 J1=6.0°')
  })

  await runStep('06 逆解：预设取件位与放置位', async () => {
    await byTestId(page, 'preset-pick').click()
    await page.waitForTimeout(950)
    assert((await byTestId(page, 'ik-status').getAttribute('data-tone')) === 'success', '取件位逆解应成功')
    const pickTcp = [await numberFrom(page, 'tcp-x'), await numberFrom(page, 'tcp-y'), await numberFrom(page, 'tcp-z')]
    const pickTarget = [Number(await byTestId(page, 'target-x').inputValue()), Number(await byTestId(page, 'target-y').inputValue()), Number(await byTestId(page, 'target-z').inputValue())]
    results.pickIK = { pickTcp, pickTarget, feedback: await textOf(page, 'ik-status') }
    assert(Math.hypot(pickTcp[0] - pickTarget[0], pickTcp[1] - pickTarget[1], pickTcp[2] - pickTarget[2]) < 0.006, `取件位 TCP 应回代到目标，误差过大 ${JSON.stringify({ pickTcp, pickTarget })}`)
    await page.screenshot({ path: path.join(outDir, '07-blueprint-ik-pick.png') })
    results.screenshots.push('07-blueprint-ik-pick.png')

    await byTestId(page, 'preset-place').click()
    await page.waitForTimeout(950)
    assert((await byTestId(page, 'ik-status').getAttribute('data-tone')) === 'success', '放置位逆解应成功')
    const placeTcp = [await numberFrom(page, 'tcp-x'), await numberFrom(page, 'tcp-y'), await numberFrom(page, 'tcp-z')]
    const placeTarget = [Number(await byTestId(page, 'target-x').inputValue()), Number(await byTestId(page, 'target-y').inputValue()), Number(await byTestId(page, 'target-z').inputValue())]
    results.placeIK = { placeTcp, placeTarget, feedback: await textOf(page, 'ik-status') }
    assert(Math.hypot(placeTcp[0] - placeTarget[0], placeTcp[1] - placeTarget[1], placeTcp[2] - placeTarget[2]) < 0.006, `放置位 TCP 应回代到目标，误差过大 ${JSON.stringify({ placeTcp, placeTarget })}`)
    assert((await textOf(page, 'ik-status')).includes('求解成功'), '成功反馈应含求解成功')
    await page.screenshot({ path: path.join(outDir, '08-blueprint-ik-place.png') })
    results.screenshots.push('08-blueprint-ik-place.png')
  })

  await runStep('07 逆解：几何超界诊断且不改变当前姿态', async () => {
    const before = [await numberFrom(page, 'tcp-x'), await numberFrom(page, 'tcp-y'), await numberFrom(page, 'tcp-z')]
    await fillNumber(byTestId(page, 'target-x'), 0.95)
    await fillNumber(byTestId(page, 'target-y'), 0.42)
    await fillNumber(byTestId(page, 'target-z'), 0.55)
    await fillNumber(byTestId(page, 'target-yawDeg'), 0)
    await byTestId(page, 'solve-ik').click()
    await page.waitForTimeout(350)
    const tone = await byTestId(page, 'ik-status').getAttribute('data-tone')
    const feedback = await textOf(page, 'ik-status')
    const after = [await numberFrom(page, 'tcp-x'), await numberFrom(page, 'tcp-y'), await numberFrom(page, 'tcp-z')]
    results.unreachableIK = { tone, feedback, before, after }
    assert(tone === 'danger', `明显超界目标应显示 danger，实际 ${tone}`)
    assert(feedback.includes('几何不可达'), `应显示几何不可达，实际 ${feedback}`)
    assert(Math.hypot(after[0] - before[0], after[1] - before[1], after[2] - before[2]) < 0.004, '求解失败时不得改变当前 TCP')
    await page.screenshot({ path: path.join(outDir, '09-blueprint-ik-unreachable.png') })
    results.screenshots.push('09-blueprint-ik-unreachable.png')

    await byTestId(page, 'preset-place').click()
    await page.waitForTimeout(950)
    assert((await byTestId(page, 'ik-status').getAttribute('data-tone')) === 'success', '恢复放置位逆解应再次成功')
  })

  await runStep('08 视角、叠加层与轨迹显示', async () => {
    await byTestId(page, 'toggle-axes').click()
    assert((await byTestId(page, 'toggle-axes').getAttribute('aria-pressed')) === 'false', '坐标轴开关应关闭')
    await byTestId(page, 'toggle-axes').click()
    assert((await byTestId(page, 'toggle-axes').getAttribute('aria-pressed')) === 'true', '坐标轴开关应恢复')
    await byTestId(page, 'toggle-trajectory').click()
    assert((await byTestId(page, 'toggle-trajectory').getAttribute('aria-pressed')) === 'true', 'TCP 轨迹开关应开启')
    await clickTimelineAt(page, 0.3)
    await page.waitForTimeout(300)
    await page.screenshot({ path: path.join(outDir, '10-blueprint-trajectory.png') })
    results.screenshots.push('10-blueprint-trajectory.png')
    await byTestId(page, 'toggle-trajectory').click()
    assert((await byTestId(page, 'toggle-trajectory').getAttribute('aria-pressed')) === 'false', 'TCP 轨迹开关应关闭')

    await byTestId(page, 'view-top').click()
    await page.waitForTimeout(750)
    assert((await byTestId(page, 'view-top').getAttribute('aria-pressed')) === 'true', 'TOP 视角按钮应为当前选中')
    await page.screenshot({ path: path.join(outDir, '11-blueprint-top-view.png') })
    results.screenshots.push('11-blueprint-top-view.png')
    await byTestId(page, 'view-front').click()
    await page.waitForTimeout(750)
    await page.screenshot({ path: path.join(outDir, '12-blueprint-front-view.png') })
    results.screenshots.push('12-blueprint-front-view.png')
    await byTestId(page, 'view-iso').click()
    await page.waitForTimeout(750)
  })

  await runStep('09 纸面配色切换', async () => {
    await byTestId(page, 'transport-reset').click()
    await page.waitForTimeout(200)
    assert((await textOf(page, 'run-status')).includes('READY'), '切换主题前应复位到待机就绪')
    await page.locator('button[title="浅色实验纸主题"]').click()
    await page.waitForTimeout(550)
    assert((await page.locator('html').getAttribute('data-theme')) === 'paper', '切换后 data-theme 应为 paper')
    assert((await page.locator('button[title="浅色实验纸主题"]').getAttribute('aria-pressed')) === 'true', '纸面主题按钮应选中')
    assert((await page.locator('body').evaluate((element) => getComputedStyle(element).backgroundColor)) !== 'rgb(7, 13, 22)', '纸面主题应切换界面 token')
    await page.screenshot({ path: path.join(outDir, '13-paper-initial.png') })
    results.screenshots.push('13-paper-initial.png')

    await byTestId(page, 'preset-pick').click()
    await page.waitForTimeout(950)
    assert((await byTestId(page, 'ik-status').getAttribute('data-tone')) === 'success', '纸面主题下逆解反馈仍应可见且成功')
    await page.screenshot({ path: path.join(outDir, '14-paper-ik-pick.png') })
    results.screenshots.push('14-paper-ik-pick.png')
    await page.locator('button[title="深色蓝图主题"]').click()
    await page.waitForTimeout(400)
    assert((await page.locator('html').getAttribute('data-theme')) === 'blueprint', '应切回 blueprint')
  })

  await runStep('10 控制台无应用错误', async () => {
    assert(pageErrors.length === 0, `页面不应抛出未捕获异常，实际 ${JSON.stringify(pageErrors)}`)
    const consoleErrors = results.console.filter((line) => line.startsWith('[console.error]'))
    assert(consoleErrors.length === 0, `控制台不应有应用错误，实际 ${JSON.stringify(consoleErrors)}`)
  })

  await context.close()

  for (const viewport of [{ width: 1366, height: 768 }, { width: 1920, height: 1080 }]) {
    await runStep(`11 响应式布局 ${viewport.width}×${viewport.height}`, async () => {
      const p = await browser.newPage({ viewport, deviceScaleFactor: 1 })
      await p.goto(url, { waitUntil: 'networkidle' })
      await p.waitForSelector('canvas.simulation-canvas')
      await p.waitForTimeout(900)
      const metrics = await p.evaluate(() => ({
        bodyW: document.body.scrollWidth,
        innerW: innerWidth,
        bodyH: document.body.scrollHeight,
        innerH: innerHeight,
        canvas: (() => { const r = document.querySelector('canvas.simulation-canvas').getBoundingClientRect(); return { w: Math.round(r.width), h: Math.round(r.height) } })(),
        stageOverflow: (() => { const el = document.querySelector('.stage'); return { w: el.clientWidth, scrollW: el.scrollWidth, h: el.clientHeight, scrollH: el.scrollHeight } })(),
      }))
      results[`layout-${viewport.width}`] = metrics
      assert(metrics.bodyW === metrics.innerW, `${viewport.width} 宽度下不应横向溢出`)
      assert(metrics.canvas.w > 450 && metrics.canvas.h > 450, '该视口下画布应有足够尺寸')
      assert(metrics.stageOverflow.scrollW <= metrics.stageOverflow.w && metrics.stageOverflow.scrollH <= metrics.stageOverflow.h, '舞台叠加层不应造成溢出')
      await p.screenshot({ path: path.join(outDir, `15-blueprint-${viewport.width}x${viewport.height}.png`) })
      results.screenshots.push(`15-blueprint-${viewport.width}x${viewport.height}.png`)
      await p.close()
    })
  }
} catch (error) {
  failed = true
  if (!results.failures.length) results.failures.push({ step: 'unexpected', message: String(error?.message || error) })
  console.error('WALKTHROUGH ERROR:', error)
  try {
    const pages = browser?.contexts().flatMap((ctx) => ctx.pages()) ?? []
    if (pages[0]) await pages[0].screenshot({ path: path.join(outDir, 'failure.png') })
  } catch {}
} finally {
  if (browser) await browser.close().catch(() => {})
}

results.finishedAt = new Date().toISOString()
results.ok = !failed
await writeFile(path.resolve('test-results/browser-walkthrough.json'), JSON.stringify(results, null, 2), 'utf8')
console.log(`\nRESULT ${results.ok ? 'PASS' : 'FAIL'} · ${results.steps.length} steps · ${results.assertions.length} assertions · ${results.screenshots.length} screenshots`)
if (failed) process.exitCode = 1
