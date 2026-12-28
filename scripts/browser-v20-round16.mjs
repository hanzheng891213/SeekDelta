import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0-5 B 局部替换 UI · 真实 Edge / WebGL2 走查。
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round16.mjs
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, loc, sleep,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R16_OUT || 'test-results/v20-round16')
const jsonPath = path.join(outDir, 'browser-v20-round16.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round16', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push('V2.0-5 B 部分：局部替换面板 —— 跨夹爪区间被拒；直接连接 / 经示教点 / 仅重规划 三种方式预览→确认→撤销；放弃不改方案。未做：时间轴选界、事件绑定、整体重新验证、续教。')

const j = (x) => [x, 0, 0, 0, 0, 0]
const plan = {
  format: 'seekdelta.motion-plan/1',
  id: 'plan-local-a',
  name: '局部替换浏览器样例',
  description: 'fixture',
  source: 'manual',
  robotId: 'axis-6r',
  initialJoints: j(0),
  homeJoints: j(0),
  sampleInterval: 0.02,
  commands: [
    { id: 'cmd-0', kind: 'MoveJ', phase: 'approach', duration: 1, targetJoints: j(0) },
    { id: 'cmd-1', kind: 'Gripper', phase: 'grasp', duration: 0.4, targetAperture: 0.3, endWorkpieceState: 'gripped' },
    { id: 'cmd-2', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: j(0.1) },
    { id: 'cmd-3', kind: 'MoveJ', phase: 'transport', duration: 1.2, targetJoints: j(0.2) },
    { id: 'cmd-4', kind: 'MoveJ', phase: 'transport', duration: 0.8, targetJoints: j(0.3) },
    { id: 'cmd-5', kind: 'MoveJ', phase: 'place', duration: 1, targetJoints: j(0.4) },
    { id: 'cmd-6', kind: 'Gripper', phase: 'place', duration: 0.4, targetAperture: 1, endWorkpieceState: 'placed' },
  ],
}

let browser
let page

async function readState() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const ids = [...document.querySelectorAll('[data-testid="plan-editor-commands"] [data-command-id]')].map((row) =>
      row.getAttribute('data-command-id'),
    )
    const preview = get('local-replace-preview-block')
    return {
      commandIds: ids,
      previewText: preview ? (preview.textContent || '').replace(/\s+/g, ' ').trim() : '',
      newCommandId: preview?.getAttribute('data-new-command-id') ?? null,
      error: (get('local-replace-error')?.textContent || '').trim(),
      confirmDisabled: get('local-replace-confirm')?.disabled ?? null,
      abandonDisabled: get('local-replace-abandon')?.disabled ?? null,
      json: get('plan-editor-command-json')?.value ?? '',
      planState: get('plan-status')?.getAttribute('data-state') ?? '',
      teachCount: (get('teach-point-count')?.textContent || '').trim(),
    }
  })
}

async function fillCommands(text) {
  const input = loc(page, 'local-replace-commands')
  await input.fill(text)
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await openWorkspaceTool(page, 'replace')
  await page.waitForSelector('[data-testid="local-replace-panel"]', { timeout: 60000 })
  await sleep(400)

  await runStep(report, 'V20R16-01 · 另建副本；跨夹爪区间预览被拒（说明原因、confirm 禁用）', async () => {
    await page.evaluate((p) => window.__SEEKDELTA_V20__.registerExternalPlan(p), plan)
    await sleep(150)
    await openWorkspaceTool(page, 'editor')
    await loc(page, 'begin-plan-edit').click()
    await sleep(250)
    let state = await readState()
    assert(state.commandIds.join(',') === 'cmd-0,cmd-1,cmd-2,cmd-3,cmd-4,cmd-5,cmd-6', '初始草案 7 条指令', state.commandIds)
    assert(state.confirmDisabled === true && state.abandonDisabled === true, '无预览时确认 / 放弃禁用')
    await openWorkspaceTool(page, 'replace')
    await fillCommands('cmd-1,cmd-2')
    await loc(page, 'local-replace-preview').click()
    await sleep(250)
    state = await readState()
    assert(state.error.length > 0, '跨夹爪区间预览给出错误', state.error)
    assert(state.error.includes('夹爪动作'), '错误明确说明夹爪动作', state.error)
    assert(state.previewText === '', '被拒时不显示预览')
    assert(state.confirmDisabled === true, '被拒时 confirm 禁用')
    assert(state.commandIds.length === 7, '被拒时草案不变')
  })

  await runStep(report, 'V20R16-02 · 直接连接：预览显示边界 / 时长变化 / 后续指令 → 确认 → 撤销恢复原 ID', async () => {
    await fillCommands('cmd-2,cmd-3')
    await loc(page, 'local-replace-mode').selectOption('direct')
    await loc(page, 'local-replace-duration').fill('2.5')
    await loc(page, 'local-replace-preview').click()
    await sleep(250)
    let state = await readState()
    assert(state.error === '', '直接连接预览无错误', state.error)
    assert(state.newCommandId === 'cmd-repl-1', '预览新指令 cmd-repl-1', state.newCommandId)
    assert(state.previewText.includes('cmd-2, cmd-3') || state.previewText.includes('cmd-2,cmd-3'), '预览列出被替换指令', state.previewText)
    assert(state.previewText.includes('cmd-4, cmd-5, cmd-6') || state.previewText.includes('cmd-4,cmd-5,cmd-6'), '预览列出后续指令', state.previewText)
    assert(state.previewText.includes('0.30 s'), '预览记录时长差 0.30 s', state.previewText)
    assert(state.commandIds.length === 7, '预览不改草案')
    await screenshot(page, report, '01-local-replace-preview.png', { note: '局部替换预览：边界、时长变化、后续指令' })

    await loc(page, 'local-replace-confirm').click()
    await sleep(300)
    state = await readState()
    assert(state.previewText === '', '确认后预览清除')
    assert(state.commandIds.join(',') === 'cmd-0,cmd-1,cmd-repl-1,cmd-4,cmd-5,cmd-6', '确认后 6 条指令（区间替换为 cmd-repl-1）', state.commandIds)
    assert(state.planState === 'stale', '确认后旧评估过期', state.planState)

    await openWorkspaceTool(page, 'editor')
    await loc(page, 'plan-editor-undo').click()
    await sleep(250)
    state = await readState()
    assert(state.commandIds.join(',') === 'cmd-0,cmd-1,cmd-2,cmd-3,cmd-4,cmd-5,cmd-6', '撤销恢复原区间与原 ID', state.commandIds)
    await screenshot(page, report, '02-local-replace-confirmed-undo.png', { note: '确认写入后可整次撤销，原区间与 ID 恢复' })
  })

  await runStep(report, 'V20R16-03 · 经示教点分段：预览列新增示教点 → 确认后新指令 waypoints / waypointIds 含 tp-001', async () => {
    await openWorkspaceTool(page, 'points')
    await loc(page, 'teach-add-jog').click()
    await sleep(250)
    let state = await readState()
    assert(state.teachCount === '1', '先建一个关节点 tp-001', state.teachCount)
    await openWorkspaceTool(page, 'replace')
    await fillCommands('cmd-2,cmd-3')
    await loc(page, 'local-replace-mode').selectOption('via-teach-points')
    await loc(page, 'local-replace-duration').fill('3')
    await loc(page, 'local-replace-teach-tp-001').check()
    await loc(page, 'local-replace-preview').click()
    await sleep(250)
    state = await readState()
    assert(state.error === '', '经示教点预览无错误', state.error)
    assert(state.previewText.includes('tp-001'), '预览列入新增示教点 tp-001', state.previewText)
    const newId = state.newCommandId
    assert(Boolean(newId), '预览给出新指令 ID', newId)
    await loc(page, 'local-replace-confirm').click()
    await sleep(300)
    state = await readState()
    assert(state.commandIds.includes(newId), '确认后草案含新指令', { ids: state.commandIds, newId })
    // 选中新指令查看 JSON：waypoints 与 waypointIds 含 tp-001，原终点保持。
    await openWorkspaceTool(page, 'editor')
    await page.locator(`[data-testid="plan-editor-command-${newId}"] .pe-command-select`).click()
    await sleep(200)
    state = await readState()
    const cmd = JSON.parse(state.json)
    assert(cmd.kind === 'MoveJ', '替换指令是 MoveJ')
    assert(Array.isArray(cmd.waypoints) && cmd.waypoints.length === 3, 'waypoints = 起点 + tp-001 + 终点（3）', cmd.waypoints?.length)
    assert(cmd.waypointIds?.[1] === 'tp-001', 'waypointIds 第 2 个为 tp-001', cmd.waypointIds)
    assert(cmd.sourceCommandIds?.join(',') === 'cmd-2,cmd-3', '保留来源指令映射 sourceCommandIds', cmd.sourceCommandIds)
    await screenshot(page, report, '03-local-replace-teach-points.png', { note: '经示教点分段：waypoints / waypointIds 与来源映射' })
    await loc(page, 'plan-editor-undo').click()
    await sleep(250)
    state = await readState()
    assert(state.commandIds.join(',') === 'cmd-0,cmd-1,cmd-2,cmd-3,cmd-4,cmd-5,cmd-6', '撤销经示教点替换恢复原指令', state.commandIds)
  })

  await runStep(report, 'V20R16-04 · 仅重规划区间（viaJoints）与放弃：预览后放弃不改方案', async () => {
    await openWorkspaceTool(page, 'replace')
    await fillCommands('cmd-2,cmd-3')
    await loc(page, 'local-replace-mode').selectOption('replan-only')
    await loc(page, 'local-replace-via').fill('[[0.15,0,0,0,0,0],[0.18,0,0,0,0,0]]')
    await loc(page, 'local-replace-duration').fill('2')
    await loc(page, 'local-replace-preview').click()
    await sleep(250)
    let state = await readState()
    assert(state.error === '', '仅重规划预览无错误', state.error)
    assert(state.previewText.includes('路点数 4') || state.previewText.includes('4'), '预览显示 4 个路点', state.previewText)
    assert(state.newCommandId !== null, '给出新指令 ID')
    const newId = state.newCommandId
    await loc(page, 'local-replace-confirm').click()
    await sleep(300)
    state = await readState()
    assert(state.commandIds.includes(newId), '确认后草案含重规划新指令', state.commandIds)
    await openWorkspaceTool(page, 'editor')
    await loc(page, 'plan-editor-undo').click()
    await sleep(250)

    // 放弃：cmd-4 单指令 transport 区间可替换；预览后放弃不改方案。
    const before = await readState()
    await openWorkspaceTool(page, 'replace')
    await fillCommands('cmd-4')
    await loc(page, 'local-replace-mode').selectOption('direct')
    await loc(page, 'local-replace-duration').fill('2')
    await loc(page, 'local-replace-preview').click()
    await sleep(250)
    state = await readState()
    assert(state.newCommandId !== null, 'cmd-4 预览成功')
    await loc(page, 'local-replace-abandon').click()
    await sleep(200)
    state = await readState()
    assert(state.previewText === '', '放弃后预览消失')
    assert(state.commandIds.join(',') === before.commandIds.join(','), '放弃不改草案', state.commandIds)
    await screenshot(page, report, '04-local-replace-abandon.png', { note: '仅重规划确认→撤销；预览后放弃不改方案' })
  })

  await runStep(report, 'V20R16-05 · 无页面异常 / console.error / HTTP 失败', async () => {
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round16.png', { fullPage: true, note: String(error?.message || error) })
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
  `V2.0-5 局部替换面板浏览器走查完成：steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
