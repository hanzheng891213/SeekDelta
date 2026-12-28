import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0-6 项目包导出 / 导入 UI 与工作区还原 · 真实 Edge / WebGL2 走查。
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round14.mjs
 */
import path from 'node:path'
import { mkdir, readFile } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, loc, sleep,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R14_OUT || 'test-results/v20-round14')
const jsonPath = path.join(outDir, 'browser-v20-round14.json')
const exportPath = path.join(outDir, 'seekdelta-project.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round14', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push('V2.0-6 部分：项目包导出（文件下载）→ 修改工作区 → 导入文件还原方案库；非法格式 / 非法 JSON 被拒且字段定位、工作区不污染。刷新持久化 / 新建复制另存未做。')

const joints = [0, -0.2, 0.4, 0, -0.5, 0]
function plan(id, name) {
  return {
    format: 'seekdelta.motion-plan/1',
    id,
    name,
    description: 'project package browser fixture',
    source: 'manual',
    robotId: 'axis-6r',
    initialJoints: joints,
    homeJoints: joints,
    sampleInterval: 0.02,
    commands: [
      { id: `${id}-cmd-1`, kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: joints },
      { id: `${id}-cmd-2`, kind: 'Gripper', phase: 'grasp', duration: 0.4, targetAperture: 0.3, endWorkpieceState: 'gripped' },
      { id: `${id}-cmd-3`, kind: 'Gripper', phase: 'place', duration: 0.4, targetAperture: 1, endWorkpieceState: 'placed' },
    ],
  }
}

let browser
let page
let context

async function readPkg() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const options = [...document.querySelectorAll('[data-testid="review-plan-select"] option')].map((o) =>
      (o.textContent || '').replace(/\s+/g, ' ').trim(),
    )
    return {
      message: (get('project-package-message')?.textContent || '').replace(/\s+/g, ' ').trim(),
      issues: [...document.querySelectorAll('[data-testid="project-package-issues"] li')].map((li) =>
        (li.textContent || '').replace(/\s+/g, ' ').trim(),
      ),
      planOptions: options,
      planState: get('plan-status')?.getAttribute('data-state') ?? '',
    }
  })
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  context = opened.context
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await openWorkspaceTool(page, 'project')
  await page.waitForSelector('[data-testid="project-package-panel"]', { timeout: 60000 })
  await sleep(400)

  await runStep(report, 'V20R14-01 · 登记方案 → 导出项目包下载：JSON 含方案库 / 场景 / 配置', async () => {
    await page.evaluate((p) => window.__SEEKDELTA_V20__.registerExternalPlan(p), plan('plan-pkg-a', '方案 A'))
    await sleep(200)
    const [download] = await Promise.all([
      page.waitForEvent('download', { timeout: 20000 }),
      loc(page, 'project-export').click(),
    ])
    assert(download.suggestedFilename() === 'seekdelta-project.json', '下载文件名 seekdelta-project.json', download.suggestedFilename())
    await download.saveAs(exportPath)
    const text = await readFile(exportPath, 'utf8')
    const pkg = JSON.parse(text)
    assert(pkg.format === 'seekdelta.project/1', '导出包 format=seekdelta.project/1', pkg.format)
    assert(Array.isArray(pkg.plans) && pkg.plans.some((p) => p.id === 'plan-pkg-a'), 'plans 含 plan-pkg-a')
    assert(pkg.index.entries.some((e) => e.id === 'plan-pkg-a'), 'index.entries 含 plan-pkg-a')
    assert(pkg.scene.state.workpieces.length >= 1, 'scene 含可还原工件')
    assert(pkg.config.contactRules.version === 'seekdelta.contact-rules/1', 'config 记录接触规则版本')
    assert(pkg.runRecords.length === 0, '本轮无运行记录（摘要空数组，未伪造）')
    const state = await readPkg()
    assert(state.message.includes('已生成项目包'), '面板显示已生成项目包', state.message)
    await screenshot(page, report, '01-project-exported.png', { note: '导出项目包：下载 JSON 并显示指纹信息' })
  })

  await runStep(report, 'V20R14-02 · 修改工作区（另加方案 B）→ 导入刚才的项目包：方案库还原为仅 A，回到待复核', async () => {
    await page.evaluate((p) => window.__SEEKDELTA_V20__.registerExternalPlan(p), plan('plan-pkg-b', '方案 B'))
    await sleep(200)
    let state = await readPkg()
    assert(state.planOptions.some((text) => text.includes('plan-pkg-b')), '修改后方案库有方案 B', state.planOptions)

    await loc(page, 'project-import-file').setInputFiles(exportPath)
    await page.getByTestId('confirm-replacement').click()
    await page.waitForFunction(
      () => (document.querySelector('[data-testid="project-package-message"]')?.textContent || '').includes('已导入项目包'),
      null,
      { timeout: 10000 },
    )
    state = await readPkg()
    assert(state.issues.length === 0, '合法导入无 issues')
    assert(state.message.includes('已导入项目包'), '面板显示已导入', state.message)
    assert(state.message.includes('历史通过记录仅供查阅'), '提示历史记录不构成当前许可')
    assert(!state.planOptions.some((text) => text.includes('plan-pkg-b')), '导入后方案 B 被移除（还原为导出时）', state.planOptions)
    assert(state.planOptions.some((text) => text.includes('plan-pkg-a')), '导入后方案 A 还在', state.planOptions)
    assert(state.planState === 'stale', '导入后回到待复核 stale，不继承许可', state.planState)
    await screenshot(page, report, '02-project-imported.png', { note: '导入项目包：方案库回到导出时状态，需重新复核' })
  })

  await runStep(report, 'V20R14-03 · 非法 JSON / 不支持格式：拒绝导入、字段定位 issues、工作区不被污染', async () => {
    const before = await readPkg()
    await loc(page, 'project-import-file').setInputFiles({
      name: 'bad-syntax.json',
      mimeType: 'application/json',
      buffer: Buffer.from('{ not json', 'utf8'),
    })
    await page.getByTestId('confirm-replacement').click()
    await page.waitForFunction(
      () => (document.querySelector('[data-testid="project-package-message"]')?.textContent || '').includes('导入失败'),
      null,
      { timeout: 10000 },
    )
    let state = await readPkg()
    assert(state.message.includes('导入失败'), '语法错误显示导入失败')
    assert(state.issues.length > 0 && state.issues[0].includes('$'), '语法错误定位到 $', state.issues)
    assert(state.planOptions.join(',') === before.planOptions.join(','), '语法错误不污染方案库')

    const bad = JSON.parse(await readFile(exportPath, 'utf8'))
    bad.format = 'seekdelta.project/999'
    await loc(page, 'project-import-file').setInputFiles({
      name: 'bad-format.json',
      mimeType: 'application/json',
      buffer: Buffer.from(JSON.stringify(bad), 'utf8'),
    })
    await page.getByTestId('confirm-replacement').click()
    await page.waitForFunction(
      () => [...document.querySelectorAll('[data-testid="project-package-issues"] li')].some((li) =>
        (li.textContent || '').includes('format'),
      ),
      null,
      { timeout: 10000 },
    )
    state = await readPkg()
    assert(state.issues.some((issue) => issue.includes('format')), '格式错误 issues 含 format 字段定位', state.issues)
    assert(state.planOptions.join(',') === before.planOptions.join(','), '格式错误不污染方案库')
    assert(state.planState === 'stale', '仍保持导入后的 stale')
    await screenshot(page, report, '03-project-import-invalid.png', { note: '非法 JSON / 不支持格式：字段定位，工作区不污染' })
  })

  await runStep(report, 'V20R14-04 · 无页面异常 / console.error / HTTP 失败', async () => {
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round14.png', { fullPage: true, note: String(error?.message || error) })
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
  `V2.0-6 项目包导出导入浏览器走查完成：steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
