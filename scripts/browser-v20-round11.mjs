import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0-4 示教点面板 UI · 真实 Edge / WebGL2 走查。
 * 运行：npm run build + 5691 预览，APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round11.mjs
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
import {
  ROOT, DEFAULT_APP_URL, launchBrowser, openPage, createReport, createAssert, attachDiagnostics,
  runStep, saveReport, screenshot, loc, sleep,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R11_OUT || 'test-results/v20-round11')
const jsonPath = path.join(outDir, 'browser-v20-round11.json')
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-v20-round11', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push('V2.0-4 部分：示教点面板 —— 关节点动 / 位姿候选 / 副本三来源浏览器创建，重排、显隐、删除、撤销恢复；暂停帧沿用 Vitest 级证据。')

const joints = [0, -0.2, 0.4, 0, -0.5, 0]
const plan = {
  format: 'seekdelta.motion-plan/1',
  id: 'plan-teach-a',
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
    { id: 'cmd-3', kind: 'Gripper', phase: 'place', duration: 0.4, targetAperture: 1, endWorkpieceState: 'placed' },
  ],
}

let browser
let page

async function readTeach() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const rows = [...document.querySelectorAll('[data-testid="teach-point-list"] > li')]
    return {
      count: Number((get('teach-point-count')?.textContent || '0').trim()),
      ids: rows.map((row) => (row.getAttribute('data-testid') || '').replace('teach-point-', '')),
      sources: rows.map((row) => row.getAttribute('data-source') || ''),
      frames: rows.map((row) => row.getAttribute('data-frame') || ''),
      visible: rows.map((row) => row.getAttribute('data-visible') || ''),
      error: (get('teach-point-error')?.textContent || '').trim(),
      detail: (get('teach-point-detail')?.textContent || '').replace(/\s+/g, ' ').trim(),
      empty: Boolean(get('teach-point-empty')),
      jogDisabled: get('teach-add-jog')?.disabled ?? null,
    }
  })
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await openWorkspaceTool(page, 'points')
  await page.waitForSelector('[data-testid="teach-point-panel"]', { timeout: 60000 })
  await sleep(400)

  await runStep(report, 'V20R11-01 · 未另建编辑副本：示教点按钮禁用；另建副本后可创建，未求解时位姿来源给出原因', async () => {
    const before = await readTeach()
    assert(before.jogDisabled === true, '未进入编辑时“从当前关节创建”禁用')
    assert(before.empty === true || before.count === 0, '初始没有示教点')
    await page.evaluate((p) => window.__SEEKDELTA_V20__.registerExternalPlan(p), plan)
    await sleep(150)
    await openWorkspaceTool(page, 'editor')
    await loc(page, 'begin-plan-edit').click()
    await sleep(200)
    const edit = await readTeach()
    assert(edit.jogDisabled === false, '另建副本后示教点按钮可用')
    await openWorkspaceTool(page, 'points')
    await loc(page, 'teach-add-pose').click()
    await sleep(150)
    const noPose = await readTeach()
    assert(noPose.error.length > 0, '无位姿候选时点击“从位姿候选创建”给出原因', noPose.error)
    assert(noPose.count === 0, '未求解时不创建点')
  })

  await runStep(report, 'V20R11-02 · 关节点动创建 tp-001；位姿候选创建 tp-002；副本创建 tp-003（新 ID、copiedFrom）', async () => {
    await loc(page, 'teach-add-jog').click()
    await sleep(200)
    const jog = await readTeach()
    assert(jog.count === 1 && jog.ids[0] === 'tp-001', '关节点动创建 tp-001', jog.ids)
    assert(jog.sources[0] === 'jog' && jog.frames[0] === 'joint', 'tp-001 source=jog frame=joint', jog)
    assert(jog.detail.includes('原始输入') && jog.detail.includes('关节角'), '详情显示原始输入与关节角', jog.detail.slice(0, 120))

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
    const pose = await readTeach()
    assert(pose.count === 2 && pose.ids[1] === 'tp-002', '位姿候选创建 tp-002', pose.ids)
    assert(pose.sources[1] === 'pose' && pose.frames[1] === 'base', 'tp-002 source=pose frame=base', pose.sources)
    assert(pose.detail.includes('目标位姿') && pose.detail.includes('选定逆解'), '位姿点详情保留目标与选定逆解', pose.detail.slice(0, 160))

    await page.locator('[data-testid="teach-point-tp-001"] .teach-point-main').click()
    await sleep(100)
    await loc(page, 'teach-duplicate').click()
    await sleep(200)
    const copy = await readTeach()
    assert(copy.count === 3 && copy.ids[2] === 'tp-003', '副本创建 tp-003', copy.ids)
    assert(copy.sources[2] === 'copy', 'tp-003 source=copy')
    assert(copy.detail.includes('copiedFrom=tp-001'), '副本原始输入记录 copiedFrom=tp-001', copy.detail.slice(0, 200))
    await screenshot(page, report, '01-teach-three-sources.png', { note: '示教点点表：jog / pose / copy 三种来源与详情' })
  })

  await runStep(report, 'V20R11-03 · 重排 / 显隐 / 删除 / 撤销恢复：ID 与来源不变；暂停帧无样本时给出原因', async () => {
    const before = await readTeach()
    const sourceById = Object.fromEntries(before.ids.map((id, index) => [id, before.sources[index]]))
    await loc(page, 'teach-up-tp-003').click()
    await sleep(200)
    const moved = await readTeach()
    assert(moved.ids.join(',') === 'tp-001,tp-003,tp-002', '上移 tp-003 后顺序 tp-001,tp-003,tp-002', moved.ids)
    assert(moved.ids.every((id, index) => sourceById[id] === moved.sources[index]), '重排不改变各点的来源（按 ID 对应）', {
      sources: moved.sources,
      sourceById,
    })

    await loc(page, 'teach-visibility-tp-001').click()
    await sleep(200)
    const hidden = await readTeach()
    assert(hidden.visible[0] === 'false', 'tp-001 显隐切换为隐藏', hidden.visible)
    assert(hidden.ids[0] === 'tp-001', '显隐不改 ID')

    await loc(page, 'teach-delete-tp-002').click()
    await sleep(200)
    const deleted = await readTeach()
    assert(deleted.count === 2 && !deleted.ids.includes('tp-002'), '删除 tp-002', deleted.ids)
    await openWorkspaceTool(page, 'editor')
    await loc(page, 'plan-editor-undo').click()
    await sleep(200)
    const undone = await readTeach()
    assert(undone.count === 3 && undone.ids.includes('tp-002'), '撤销恢复 tp-002（原 ID）', undone.ids)

    await openWorkspaceTool(page, 'points')
    await loc(page, 'teach-add-pause').click()
    await sleep(200)
    const paused = await readTeach()
    assert(paused.error.length > 0, '无可用暂停帧时显示原因', paused.error)
    await screenshot(page, report, '02-teach-reorder-visibility.png', { note: '示教点重排 / 显隐 / 删除后撤销恢复' })
  })

  await runStep(report, 'V20R11-04 · 编辑后旧评估过期；无页面异常 / console.error / HTTP 失败', async () => {
    const state = await page.evaluate(() => document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') ?? '')
    assert(state === 'stale', '添加示教点后旧评估过期（stale）', state)
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round11.png', { fullPage: true, note: String(error?.message || error) })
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
  `V2.0-4 示教点面板浏览器走查完成：steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
