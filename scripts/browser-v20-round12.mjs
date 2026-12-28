import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0-4 示教点显式转换（MoveJ 路点 / MoveL 指令）UI · 真实 Edge / WebGL2 走查。
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round12.mjs
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, loc, sleep,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R12_OUT || 'test-results/v20-round12')
const jsonPath = path.join(outDir, 'browser-v20-round12.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round12', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push('V2.0-4：示教点显式转换 —— MoveJ 路点（稳定 waypointIds，插入终点前）与 MoveL 指令（sourceTeachPointId），可撤销；缺位姿拒绝。')

const joints = [0, -0.2, 0.4, 0, -0.5, 0]
const plan = {
  format: 'seekdelta.motion-plan/1',
  id: 'plan-convert-a',
  name: '转换测试方案',
  description: 'fixture',
  source: 'manual',
  robotId: 'axis-6r',
  initialJoints: joints,
  homeJoints: joints,
  sampleInterval: 0.02,
  commands: [
    { id: 'cmd-1', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: joints },
    { id: 'cmd-2', kind: 'Gripper', phase: 'grasp', duration: 0.4, targetAperture: 0.3, endWorkpieceState: 'gripped' },
    { id: 'cmd-3', kind: 'Gripper', phase: 'place', duration: 0.4, targetAperture: 1, endWorkpieceState: 'placed' },
  ],
}

let browser
let page

async function readState() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const rows = [...document.querySelectorAll('[data-testid="plan-editor-commands"] [data-command-id]')]
    const teachRows = [...document.querySelectorAll('[data-testid="teach-point-list"] > li')]
    return {
      commandIds: rows.map((row) => row.getAttribute('data-command-id')),
      commandTexts: rows.map((row) => (row.textContent || '').replace(/\s+/g, ' ').trim()),
      teachIds: teachRows.map((row) => (row.getAttribute('data-testid') || '').replace('teach-point-', '')),
      teachMeta: teachRows.map((row) => (row.querySelector('.teach-point-meta')?.textContent || '').replace(/\s+/g, ' ').trim()),
      json: get('plan-editor-command-json')?.value ?? '',
      error: (get('teach-point-error')?.textContent || '').trim(),
      planState: get('plan-status')?.getAttribute('data-state') ?? '',
    }
  })
}

async function selectTeach(id) {
  await openWorkspaceTool(page, 'points')
  await page.locator(`[data-testid="teach-point-${id}"] .teach-point-main`).click()
  await sleep(100)
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await openWorkspaceTool(page, 'editor')
  await page.waitForSelector('[data-testid="plan-editor-panel"]', { timeout: 60000 })
  await sleep(400)

  await runStep(report, 'V20R12-01 · 准备：另建副本，建关节点 tp-001 与位姿点 tp-002，选中 tp-001', async () => {
    await page.evaluate((p) => window.__SEEKDELTA_V20__.registerExternalPlan(p), plan)
    await sleep(150)
    await loc(page, 'begin-plan-edit').click()
    await sleep(200)
    await openWorkspaceTool(page, 'points')
    await loc(page, 'teach-add-jog').click()
    await sleep(200)
    await openWorkspaceTool(page, 'pose')
    await loc(page, 'pose-sync-current').click()
    await sleep(100)
    await loc(page, 'solve-pose').click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="pose-solve-status"]')?.getAttribute('data-status') === 'solved',
      null,
      { timeout: 15000 },
    )
    await openWorkspaceTool(page, 'points')
    await loc(page, 'teach-add-pose').click()
    await sleep(200)
    const state = await readState()
    assert(state.teachIds.join(',') === 'tp-001,tp-002', '两个示教点已创建', state.teachIds)
    await selectTeach('tp-001')
    assert((await loc(page, 'teach-convert-waypoints').isVisible()) === true, '选中示教点后显示转换按钮')
  })

  await runStep(report, 'V20R12-02 · 显式转换为 MoveJ 路点：waypoints 与 waypointIds 同步、插入终点前、点在指令上绑定', async () => {
    await loc(page, 'teach-convert-waypoints').click()
    await sleep(300)
    let state = await readState()
    assert(state.error === '', '转换为 MoveJ 路点没有错误', state.error)
    assert(state.teachMeta[0].includes('cmd-1'), 'tp-001 行显示所属指令 cmd-1', state.teachMeta[0])

    await openWorkspaceTool(page, 'editor')
    await page.locator('[data-testid="plan-editor-command-cmd-1"] .pe-command-select').click()
    await sleep(200)
    state = await readState()
    const cmd = JSON.parse(state.json)
    assert(cmd.kind === 'MoveJ', 'cmd-1 仍是 MoveJ')
    assert(Array.isArray(cmd.waypoints) && Array.isArray(cmd.waypointIds), 'cmd-1 有 waypoints 与 waypointIds')
    assert(cmd.waypoints.length === 3 && cmd.waypointIds.length === 3, 'waypoints 与 waypointIds 等长（3）', {
      waypoints: cmd.waypoints?.length,
      ids: cmd.waypointIds?.length,
    })
    assert(cmd.waypointIds.includes('tp-001'), 'waypointIds 包含 tp-001', cmd.waypointIds)
    assert(cmd.waypointIds[cmd.waypointIds.length - 1] !== 'tp-001', '插入点在终点之前（终点仍是原终点）', cmd.waypointIds)
    assert(JSON.stringify(cmd.waypoints[cmd.waypoints.length - 1]) === JSON.stringify(cmd.targetJoints), 'waypoints 最后一个仍是原 targetJoints')
    assert(cmd.waypoints.length === 3 && cmd.waypointIds.filter((id) => id.startsWith('cmd-1-wp-')).length === 2, '起点 / 终点获得稳定 wp ID')
    assert(state.planState === 'stale', '转换后旧评估过期', state.planState)
    await screenshot(page, report, '01-teach-movej-waypoints.png', { note: '示教点 → MoveJ 路点：waypoints 与 waypointIds 同步' })
  })

  await runStep(report, 'V20R12-03 · 显式转换为 MoveL 指令：新增 cmd-teach-1、保留 sourceTeachPointId 与目标；可撤销', async () => {
    await openWorkspaceTool(page, 'points')
    await selectTeach('tp-002')
    await loc(page, 'teach-convert-movel').click()
    await sleep(300)
    let state = await readState()
    assert(state.error === '', '转换为 MoveL 没有错误', state.error)
    assert(state.commandIds.includes('cmd-teach-1'), '新增 cmd-teach-1', state.commandIds)
    assert(state.commandIds.indexOf('cmd-teach-1') === 0, 'MoveL 指令插入在原所属指令之前', state.commandIds)
    assert(state.teachMeta[1].includes('cmd-teach-1'), 'tp-002 行显示所属指令 cmd-teach-1', state.teachMeta[1])

    await openWorkspaceTool(page, 'editor')
    await page.locator('[data-testid="plan-editor-command-cmd-teach-1"] .pe-command-select').click()
    await sleep(200)
    state = await readState()
    const moveL = JSON.parse(state.json)
    assert(moveL.kind === 'MoveL', 'cmd-teach-1 是 MoveL')
    assert(moveL.sourceTeachPointId === 'tp-002', 'MoveL 保留 sourceTeachPointId=tp-002')
    assert(Array.isArray(moveL.targetPose?.position) && moveL.targetPose.position.length === 3, 'MoveL 有明确 targetPose')
    await screenshot(page, report, '02-teach-movel-command.png', { note: '示教点 → MoveL 指令：sourceTeachPointId 与 targetPose 保留' })

    await loc(page, 'plan-editor-undo').click()
    await sleep(250)
    state = await readState()
    assert(!state.commandIds.includes('cmd-teach-1'), '撤销移除转换出的 cmd-teach-1', state.commandIds)
    assert(state.commandIds.length === 3, '撤销后指令数回到 3')

    // 关节点无目标位姿 → 转为 MoveL 明确拒绝。
    await openWorkspaceTool(page, 'points')
    await selectTeach('tp-001')
    await loc(page, 'teach-convert-movel').click()
    await sleep(200)
    state = await readState()
    assert(state.error.includes('没有目标位姿'), '关节点转 MoveL 明确说明缺少目标位姿', state.error)
  })

  await runStep(report, 'V20R12-04 · 无页面异常 / console.error / HTTP 失败', async () => {
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round12.png', { fullPage: true, note: String(error?.message || error) })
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
  `V2.0-4 示教点转换浏览器走查完成：steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
