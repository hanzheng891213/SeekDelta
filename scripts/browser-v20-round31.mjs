import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0-2C 受控案例：目标可达且姿态安全、但从当前位置直达受阻 · 真实 Edge / WebGL2 走查。
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round31.mjs
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, loc, sleep, readJoints,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R31_OUT || 'test-results/v20-round31')
const jsonPath = path.join(outDir, 'browser-v20-round31.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round31', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push('V2.0-2C 受控案例：目标可达 + 姿态安全，但当前位置直达受阻（wristRoll×wristLink 扫掠）。应用被拦截不改关节；候选仍可选取并交给示教编辑器（从位姿候选建示教点）。')

// 搜索得到的受控位姿（基座系；Euler XYZ 度）：solveIK 解存在且目标位姿自碰撞安全，
// 但从当前 home 直达的扫掠被 wristRoll×wristLink 阻挡。
const BLOCKED_POSE = {
  x: '0.9026680875632148',
  y: '0.27599755625140027',
  z: '0.19461533743137',
  rx: '0',
  ry: '6',
  rz: '65',
}

const joints = [0, -0.2, 0.4, 0, -0.5, 0]
const plan = {
  format: 'seekdelta.motion-plan/1',
  id: 'plan-posecase-a',
  name: '位姿受控案例方案',
  description: '',
  source: 'manual',
  robotId: 'axis-6r',
  initialJoints: joints,
  homeJoints: joints,
  sampleInterval: 0.02,
  commands: [{ id: 'plan-posecase-a-cmd-1', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: joints }],
}

let browser
let page

async function readState() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const text = (id) => (get(id)?.textContent || '').replace(/\s+/g, ' ').trim()
    const panel = get('pose-solve-panel')
    return {
      status: get('pose-solve-status')?.getAttribute('data-status') ?? '',
      statusText: text('pose-solve-status'),
      reachable: get('pose-judgement-reachable')?.getAttribute('data-ok') ?? '',
      posture: get('pose-judgement-posture')?.getAttribute('data-ok') ?? '',
      direct: get('pose-judgement-direct')?.getAttribute('data-ok') ?? '',
      path: get('pose-judgement-path')?.getAttribute('data-ok') ?? '',
      blocker: text('pose-direct-blocker'),
      applyDisabled: get('pose-apply')?.disabled ?? null,
      candidate: panel?.getAttribute('data-candidate') ?? '',
      candidateState: text('pose-candidate-state'),
      teachCount: text('teach-point-count'),
      teachDetail: text('teach-point-detail'),
      planState: get('plan-status')?.getAttribute('data-state') ?? '',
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

  await runStep(report, 'V20R31-01 · 准备：登记方案并另建编辑副本（让位姿候选可交给示教编辑器），填入直达受阻位姿', async () => {
    await page.evaluate((p) => window.__SEEKDELTA_V20__.registerExternalPlan(p), plan)
    await sleep(150)
    await openWorkspaceTool(page, 'editor')
    await loc(page, 'begin-plan-edit').click()
    await openWorkspaceTool(page, 'pose')
    await sleep(250)
    for (const [key, value] of Object.entries(BLOCKED_POSE)) {
      const input = loc(page, `pose-${key}`)
      await input.fill(value)
      await input.press('Tab')
    }
    await sleep(200)
    const state = await readState()
    assert(state.status === 'idle', '修改输入后处于待求解', state.status)
    assert(state.candidate === 'false', '待求解时无候选', state.candidate)
  })

  await runStep(report, 'V20R31-02 · 求解：目标有解且姿态安全（green），直达不安全（red），路径也不可连接；给出真实阻挡对象对', async () => {
    await loc(page, 'solve-pose').click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="pose-solve-status"]')?.getAttribute('data-status') === 'solved',
      null,
      { timeout: 15000 },
    )
    await sleep(200)
    const state = await readState()
    assert(state.status === 'solved', '求解状态 solved（目标有解且姿态安全）', state.status)
    assert(state.reachable === 'ok', '目标有解 = ok', state.reachable)
    assert(state.posture === 'ok', '目标姿态安全 = ok', state.posture)
    assert(state.direct === 'bad', '当前位置直达安全 = bad', state.direct)
    assert(state.path === 'bad', '相邻路径可连接 = bad（此例路径也被阻断）', state.path)
    assert(state.blocker.includes('wristRoll×wristLink'), '阻挡对象对 wristRoll×wristLink', state.blocker)
    assert(state.applyDisabled === false, '候选存在时应用按钮可点（将由应用逻辑拦截）', state.applyDisabled)
    assert(state.candidate === 'true', '候选仍可用', state.candidate)
    await screenshot(page, report, '01-pose-direct-blocked.png', { note: '目标可达且姿态安全，但当前位置直达受阻（四判断 red / green）' })
  })

  await runStep(report, 'V20R31-03 · 点击“应用到关节”被拦截：关节不变；候选仍可选取并交给示教编辑器（从位姿候选建示教点）', async () => {
    const before = await readJoints(page)
    await loc(page, 'pose-apply').click()
    await sleep(300)
    const after = await readJoints(page)
    assert(JSON.stringify(before) === JSON.stringify(after), '应用被拦截：关节角未变化', { before: before.map((j) => j.value), after: after.map((j) => j.value) })

    const blocked = await readState()
    assert(blocked.status === 'collision-blocked', '应用被拦截后结果标为 collision-blocked', blocked.status)
    assert(blocked.statusText.includes('wristRoll×wristLink'), '状态区显示真实阻挡对象对', blocked.statusText)
    assert(blocked.candidate === 'true', '候选仍保留（可选取）', blocked.candidate)
    assert(blocked.applyDisabled === true, '被拦截后应用按钮禁用')

    // 候选交给示教编辑器：无须先应用，从位姿候选创建示教点 tp-001。
    await openWorkspaceTool(page, 'points')
    await loc(page, 'teach-add-pose').click()
    await sleep(250)
    const taught = await readState()
    assert(taught.teachCount === '1', '已从位姿候选创建 1 个示教点', taught.teachCount)
    assert(taught.teachDetail.includes('目标位姿') && taught.teachDetail.includes('选定逆解'), '示教点保留目标位姿与选定逆解', taught.teachDetail.slice(0, 200))
    assert(taught.planState === 'stale', '记录示教点只让旧评估过期，不授予许可', taught.planState)
    await screenshot(page, report, '02-pose-candidate-to-teach.png', { note: '应用被拦截不改关节；候选仍可选取并创建示教点 tp-001' })
  })

  await runStep(report, 'V20R31-04 · 无页面异常 / console.error / HTTP 失败', async () => {
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round31.png', { fullPage: true, note: String(error?.message || error) })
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
  `V2.0-2C 直达受阻受控案例走查完成：steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
