import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0-3 方案编辑器 UI · 真实 Edge / WebGL2 走查。
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round9.mjs
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, loc, sleep, textOf,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R9_OUT || 'test-results/v20-round9')
const jsonPath = path.join(outDir, 'browser-v20-round9.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round9', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push('V2.0-3 部分：方案编辑器列表、参数 JSON 修改、撤销重做、复制新 ID、删除后插入新 ID（序号不复用）、连接提示、结构错误提示。')

const joints = [0, -0.2, 0.4, 0, -0.5, 0]
const plan = {
  format: 'seekdelta.motion-plan/1',
  id: 'plan-edit-a',
  name: '方案 A',
  description: 'fixture',
  source: 'manual',
  robotId: 'axis-6r',
  initialJoints: joints,
  homeJoints: joints,
  sampleInterval: 0.02,
  commands: [
    { id: 'cmd-1', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: joints },
    { id: 'cmd-2', kind: 'Gripper', phase: 'grasp', duration: 0.4, targetAperture: 0.3, endWorkpieceState: 'gripped' },
    { id: 'cmd-3', kind: 'MoveL', phase: 'place', duration: 1.5, targetPose: { position: [0.4, 0.4, 0], quaternion: [0, 0, 0, 1] } },
    { id: 'cmd-4', kind: 'Gripper', phase: 'place', duration: 0.4, targetAperture: 1, endWorkpieceState: 'placed' },
  ],
}

let browser
let page

async function readEditor() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const ids = [...document.querySelectorAll('[data-testid="plan-editor-commands"] [data-command-id]')].map((li) =>
      li.getAttribute('data-command-id'),
    )
    return {
      editorPresent: Boolean(get('plan-editor-panel')),
      draftText: (get('plan-editor-id')?.textContent || '').replace(/\s+/g, ' ').trim(),
      ids,
      json: get('plan-editor-command-json')?.value ?? '',
      undoDisabled: get('plan-editor-undo')?.disabled ?? null,
      redoDisabled: get('plan-editor-redo')?.disabled ?? null,
      error: (get('plan-editor-error')?.textContent || '').trim(),
      jsonError: (get('plan-editor-json-error')?.textContent || '').trim(),
      warnings: (get('plan-editor-warnings')?.textContent || '').replace(/\s+/g, ' ').trim(),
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
  await openWorkspaceTool(page, 'editor')
  await page.waitForSelector('[data-testid="plan-editor-panel"]', { timeout: 60000 })
  await sleep(400)

  await runStep(report, 'V20R9-01 · 登记受控方案 → 另建编辑副本（新 ID，原方案保留，未改指令 ID 不变）', async () => {
    await page.evaluate((p) => window.__SEEKDELTA_V20__.registerExternalPlan(p), plan)
    await sleep(200)
    const before = await readEditor()
    assert(before.editorPresent === true, '方案编辑器面板存在')
    assert(before.draftText === '', '未开始编辑时没有草案')
    const begin = loc(page, 'begin-plan-edit')
    assert((await begin.isDisabled()) === false, '“另建编辑副本”按钮可用')
    await begin.click()
    await page.waitForSelector('[data-testid="plan-editor-id"]', { timeout: 5000 })
    const editing = await readEditor()
    assert(editing.draftText.includes('plan-edit-a-v2'), '编辑副本使用新方案 ID plan-edit-a-v2', editing.draftText)
    assert(editing.ids.join(',') === 'cmd-1,cmd-2,cmd-3,cmd-4', '未改指令 ID 原样保留', editing.ids)
    assert(editing.undoDisabled === true && editing.redoDisabled === true, '初始撤销 / 重做禁用')
    assert(editing.planState === 'stale', '另建编辑副本后旧评估过期（stale）', editing.planState)
    await screenshot(page, report, '01-editor-created.png', { note: '方案编辑器：另建副本 v2，指令 ID 保留' })
  })

  await runStep(report, 'V20R9-02 · 参数 JSON 修改 → 撤销恢复 → 重做复现；旧解随编辑过期', async () => {
    const initial = await readEditor()
    assert(initial.json.includes('"cmd-1"') && initial.json.includes('"duration": 1'), '默认选中第一条并显示 JSON', initial.json.slice(0, 120))
    const parsed = JSON.parse(initial.json)
    parsed.duration = 2.5
    await loc(page, 'plan-editor-command-json').fill(JSON.stringify(parsed, null, 2))
    await loc(page, 'plan-editor-apply-json').click()
    await sleep(200)
    const applied = await readEditor()
    assert(applied.json.includes('"duration": 2.5'), '应用后参数写入草案（duration 2.5）', applied.json.slice(0, 200))
    assert(applied.undoDisabled === false, '未改参数可撤销')
    await loc(page, 'plan-editor-undo').click()
    await sleep(200)
    const undone = await readEditor()
    assert(undone.json.includes('"duration": 1'), '撤销恢复旧值 duration=1', undone.json.slice(0, 200))
    assert(undone.redoDisabled === false, '重做可用')
    await loc(page, 'plan-editor-redo').click()
    await sleep(200)
    const redone = await readEditor()
    assert(redone.json.includes('"duration": 2.5'), '重做复现 duration=2.5')
    assert(redone.planState === 'stale', '编辑后任务评估保持过期', redone.planState)
    await screenshot(page, report, '02-editor-undo-redo.png', { note: '参数修改 → 撤销 → 重做（旧评估过期）' })
  })

  await runStep(report, 'V20R9-03 · 复制产生新 ID；删除后重新插入不等同恢复旧身份；上移保留 ID', async () => {
    const before = await readEditor()
    await loc(page, 'plan-editor-duplicate-cmd-1').click()
    await sleep(200)
    const dup = await readEditor()
    assert(dup.ids.length === before.ids.length + 1, '复制后指令数 +1')
    const newId = dup.ids.find((id) => !before.ids.includes(id))
    assert(Boolean(newId), '复制出新 ID', newId)
    assert(dup.ids.filter((id) => id === 'cmd-1').length === 1, '原 cmd-1 仍唯一')

    await loc(page, `plan-editor-delete-${newId}`).click()
    await sleep(200)
    await loc(page, 'plan-editor-insert-MoveJ').click()
    await sleep(200)
    const inserted = await readEditor()
    assert(inserted.ids.length === before.ids.length + 1, '删除后插入 → 指令数恢复')
    const appended = inserted.ids[inserted.ids.length - 1]
    assert(appended !== newId, '删除后重新插入得到新 ID（不复用旧身份）', { newId, appended })
    assert(inserted.ids.includes('cmd-1'), '原 cmd-1 保持')

    await loc(page, 'plan-editor-up-cmd-2').click()
    await sleep(200)
    const moved = await readEditor()
    assert(moved.ids[0] === 'cmd-2' && moved.ids[1] === 'cmd-1', '上移后 cmd-2 到第 1 位，ID 不变', moved.ids)
    await screenshot(page, report, '03-editor-identity.png', { note: '复制新 ID；删除后插入新 ID；重排保留 ID' })
  })

  await runStep(report, 'V20R9-04 · 删除夹爪动作 → 上下游连接提示；非法 JSON 与结构错误被拒且不给草案', async () => {
    await loc(page, 'plan-editor-delete-cmd-2').click()
    await sleep(200)
    const warn = await readEditor()
    assert(warn.ids.includes('cmd-4'), '删除 cmd-2 后 cmd-4 仍在')
    assert(warn.warnings.length > 0, '删除夹持动作后出现连接提示', warn.warnings)
    assert(warn.warnings.includes('释放') || warn.warnings.includes('未夹持'), '提示未夹持就释放 / 连接问题', warn.warnings)

    // 选中 cmd-3，先写非法 JSON，再写结构非法的 JSON。
    await page.locator('[data-testid="plan-editor-command-cmd-3"] .pe-command-select').click()
    await sleep(100)
    const validCmd3Json = await loc(page, 'plan-editor-command-json').inputValue()
    await loc(page, 'plan-editor-command-json').fill('{ bad json')
    await loc(page, 'plan-editor-apply-json').click()
    await sleep(150)
    const parseError = await readEditor()
    assert(parseError.jsonError.length > 0, 'JSON 解析失败显示错误', parseError.jsonError)
    assert(parseError.ids.includes('cmd-3'), '非法 JSON 不改草案')

    const draft = JSON.parse(validCmd3Json)
    draft.targetPose.position = [0.4, 0.4]
    await loc(page, 'plan-editor-command-json').fill(JSON.stringify(draft, null, 2))
    await loc(page, 'plan-editor-apply-json').click()
    await sleep(150)
    const structureError = await readEditor()
    assert(structureError.error.length > 0, '结构错误显示错误', structureError.error)
    assert(structureError.error.includes('targetPose') || structureError.error.includes('dimension'), '错误定位到字段 / 维度', structureError.error)
    await screenshot(page, report, '04-editor-validation.png', { note: '连接提示；非法 JSON / 结构错误被拒' })
  })

  await runStep(report, 'V20R9-05 · 关闭编辑器保留草案方案；无页面异常', async () => {
    await loc(page, 'plan-editor-close').click()
    await sleep(150)
    const closed = await readEditor()
    assert(closed.draftText === '', '关闭后编辑器回到未开始状态')
    assert((await loc(page, 'begin-plan-edit').isDisabled()) === false, '可再次另建编辑副本')
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round9.png', { fullPage: true, note: String(error?.message || error) })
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
  `V2.0-3 编辑器浏览器走查完成：steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
