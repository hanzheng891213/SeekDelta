import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0 第二轮（V2.0-2A 跌落、静止与重新评估）真实 Edge / WebGL2 走查。
 *
 * 运行：npm run build + 5691 生产预览，然后
 *   APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20-round2.mjs
 *
 * 受控输入通过页面显式接口 window.__SEEKDELTA_V20__.placeAssetForTest(id, position, quaternion?)
 * 给出初始位置与朝向；之后的运动、碰撞、落地、静止与越界都来自真实刚体物理与 runtime 判定。
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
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
  sleep,
  textOf,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_R2_OUT || 'test-results/v20-round2')
const jsonPath = path.join(outDir, 'browser-v20-round2.json')
await mkdir(outDir, { recursive: true })

const report = createReport({ name: 'browser-v20-round2', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push(
  'V2.0-2A：离开台面不再删除工件；有限世界地面接住它，ID、支撑、姿态与历史事件连续保留。',
  '受控样例通过 placeAssetForTest 设置初始位置（台面 / 台外 / 高空 / 世界边界外），物理与判定均真实运行。',
)

let browser
let page

async function readR2() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const text = (id) => (get(id)?.textContent || '').replace(/\s+/g, ' ').trim()
    const status = get('plan-status')
    return {
      state: status?.getAttribute('data-state') ?? '',
      revision: Number(status?.getAttribute('data-plan-revision') ?? 0),
      generation: get('result-generation')?.getAttribute('data-value') ?? null,
      validation: get('result-validation')?.getAttribute('data-value') ?? null,
      permit: get('result-permit')?.getAttribute('data-value') ?? null,
      motion: get('workpiece-motion')?.getAttribute('data-value') ?? '',
      motionText: text('workpiece-motion'),
      support: get('workpiece-support')?.getAttribute('data-kind') ?? '',
      supportText: text('workpiece-support'),
      posture: get('workpiece-posture')?.getAttribute('data-value') ?? '',
      assessment: get('workpiece-assessment')?.getAttribute('data-status') ?? '',
      assessmentText: text('workpiece-assessment'),
      assessmentReason: text('workpiece-assessment-reason'),
      runtimeId: text('workpiece-runtime-id'),
      outOfBounds: text('workpiece-out-of-bounds'),
      historyText: text('workpiece-history'),
      eventKinds: [...document.querySelectorAll('[data-testid^="fall-event-"]')].map((node) =>
        (node.getAttribute('data-testid') || '').replace('fall-event-', ''),
      ),
      verifyText: text('verification-panel'),
      solveDisabled: get('solve-plan')?.disabled ?? null,
      reevaluateDisabled: get('reevaluate-workpiece')?.disabled ?? null,
      visibleCount: text('visible-count'),
    }
  })
}

async function waitSettledAfterPlace(timeout = 30000) {
  await page.waitForFunction(
    () => document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') === 'stale',
    null,
    { timeout },
  )
  await sleep(250)
  return readR2()
}

async function waitSolveDone(revBefore, timeout = 180000) {
  await page.waitForFunction(
    (rev) => {
      const badge = document.querySelector('[data-testid="plan-status"]')
      if (!badge) return false
      const state = badge.getAttribute('data-state')
      return (state === 'ready' || state === 'error') && Number(badge.getAttribute('data-plan-revision') ?? 0) > rev
    },
    revBefore,
    { timeout },
  )
  await sleep(200)
  return readR2()
}

async function place(position, quaternion) {
  return page.evaluate(
    ({ pos, quat }) => window.__SEEKDELTA_V20__.placeAssetForTest('P-01', pos, quat),
    { pos: position, quat: quaternion ?? null },
  )
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await page.waitForSelector('canvas.simulation-canvas', { timeout: 60000 })
  await openWorkspaceTool(page, 'runtime')
  await page.waitForSelector('[data-testid="workpiece-state-panel"]', { timeout: 60000 })
  await sleep(500)

  await runStep(report, 'V20R2-01 · 初始：活动工件运行状态面板与空历史', async () => {
    const initial = await readR2()
    assert(initial.runtimeId === 'P-01', '活动工件 ID 为 P-01', initial.runtimeId)
    assert(initial.state === 'stale', '初始 stale', initial.state)
    assert(initial.motion === 'resting', '初始运动=resting', initial.motion)
    assert(initial.support === 'equipment', '初始支撑=设备（料箱内底）', initial.support)
    assert(initial.posture === 'upright', '初始姿态=正放', initial.posture)
    assert(initial.assessment === 'not-evaluated', '初始抓取评估=未评估', initial.assessment)
    assert(initial.eventKinds.length === 0, '初始没有跌落历史事件')
    assert(initial.reevaluateDisabled === false, '初始可点击重新评估')
    await screenshot(page, report, '01-initial-runtime.png', { note: '初始工件运行状态：静止/设备支撑/正放/未评估' })
  })

  await runStep(report, 'V20R2-02 · 工件放到台面 → 支撑=台面；再放到台外高处 → 保 ID、离台、落地、静止', async () => {
    await place([0.5, 0.81, 0])
    const table = await waitSettledAfterPlace()
    assert(table.motion === 'resting', '台面放置后静止', table.motion)
    assert(table.support === 'table', '台面放置后支撑=台面', table.support)
    assert(table.runtimeId === 'P-01', '仍为同一工件 ID', table.runtimeId)

    await place([0.5, 0.9, 1.0], [0, 0, 0, 1])
    const during = await readR2()
    assert(during.state === 'settling', '离台后进入沉降（settling）', during.state)
    assert(during.solveDisabled === true, '沉降中“求解轨迹”禁用（不启动静态抓取）', during.solveDisabled)
    const after = await waitSettledAfterPlace()
    assert(after.runtimeId === 'P-01', '跌落后仍是同一工件 ID（不删除）', after.runtimeId)
    assert(after.motion === 'resting', '落地后恢复静止', after.motion)
    assert(after.support === 'ground', '落地后支撑=地面', after.support)
    assert(after.supportText.includes('ground'), '支撑文本包含地面对象', after.supportText)
    assert(after.eventKinds.includes('leave-table'), '记录离台事件', after.eventKinds)
    assert(after.eventKinds.includes('landed'), '记录落地事件', after.eventKinds)
    assert(after.eventKinds.includes('stabilized'), '记录稳定事件', after.eventKinds)
    assert(after.outOfBounds === '', '未越界', after.outOfBounds)
    assert(after.visibleCount.length > 0, '场景仍保留该对象（可见计数可读）', after.visibleCount)
    await screenshot(page, report, '02-fall-to-ground-events.png', { note: '跌落到地面：ID P-01 保留；离台 → 落地 → 稳定事件；支撑=ground' })
  })

  await runStep(report, 'V20R2-03 · 下落未稳：显示等待稳定、求解禁用；稳定后不永久禁用', async () => {
    await place([0.5, 2.4, 1.0], [0, 0, 0, 1])
    await page.waitForFunction(
      () => {
        const motion = document.querySelector('[data-testid="workpiece-motion"]')?.getAttribute('data-value')
        return motion && motion !== 'resting'
      },
      null,
      { timeout: 8000 },
    )
    const moving = await readR2()
    assert(moving.state === 'settling', '下落过程中仍在沉降', moving.state)
    assert(moving.motion !== 'resting', '运动状态为下落/滑动/翻滚而非静止', moving.motion)
    assert(moving.assessment === 'waiting-stable', '运动中抓取评估=等待稳定', moving.assessment)
    assert(moving.solveDisabled === true, '运动中求解轨迹禁用')
    assert(moving.assessmentReason.includes('不是永久拒绝'), '等待稳定说明不是永久禁用', moving.assessmentReason)
    await screenshot(page, report, '03-waiting-stable.png', { note: '下落未稳：等待稳定，求解禁用，非永久拒绝' })

    const settled = await waitSettledAfterPlace()
    assert(settled.motion === 'resting', '最终恢复静止', settled.motion)
    assert(settled.assessment !== 'waiting-stable', '静止后不再显示等待稳定', settled.assessment)
    assert(settled.solveDisabled === false, '静止后求解轨迹恢复可用（未永久禁用）', settled.solveDisabled)
    assert(settled.reevaluateDisabled === false, '静止后可重新评估', settled.reevaluateDisabled)
  })

  await runStep(report, 'V20R2-04 · 越界：停止积分、保留 ID/最后状态与越界原因；求解被明确拒绝', async () => {
    await place([7.8, 1.0, 0], [0, 0, 0, 1])
    const out = await waitSettledAfterPlace()
    assert(out.motion === 'out-of-bounds', '运动状态=out-of-bounds', out.motion)
    assert(out.outOfBounds.length > 0, '显示越界原因与时间', out.outOfBounds)
    assert(out.outOfBounds.includes('世界边界'), '越界原因指出世界边界', out.outOfBounds)
    assert(out.assessmentReason.includes('越界'), '评估说明越界，不作为正常抓取目标', out.assessmentReason)
    assert(out.runtimeId === 'P-01', '越界后仍保留工件 ID', out.runtimeId)
    await screenshot(page, report, '04-out-of-bounds-frozen.png', { note: '越界：冻结 body 并保留 ID、最后状态与原因' })

    const before = await readR2()
    await loc(page, 'solve-plan').click()
    const solved = await waitSolveDone(before.revision)
    assert(solved.state === 'error', '越界工件求解 → error', solved.state)
    assert(solved.generation === 'none', '越界工件不生成候选（none）', solved.generation)
    assert(solved.permit === 'false', '无正常执行许可', solved.permit)
    assert(solved.verifyText.includes('越界'), '失败诊断明确写越界原因', solved.verifyText.slice(0, 240))
    await screenshot(page, report, '05-out-of-bounds-solve-rejected.png', { note: '越界工件不启动静态抓取，进入求解也被越界前置拒绝' })
  })

  await runStep(report, 'V20R2-05 · 落地但超出臂展：保留工件并给出可达范围证据，区别于高度策略/预算', async () => {
    await place([4.0, 0.4, 0], [0, 0, 0, 1])
    const landed = await waitSettledAfterPlace()
    assert(landed.motion === 'resting', '落地稳定', landed.motion)
    assert(landed.support === 'ground', '支撑=地面', landed.support)
    assert(landed.assessment !== 'waiting-stable', '不再等待稳定', landed.assessment)
    assert(landed.assessment === 'strategy-unsupported', '地面高度提示标准策略未覆盖', landed.assessment)
    assert(landed.assessmentReason.includes('未覆盖地面高度'), '明确说明高度策略限制，不冒充运动学不可达', landed.assessmentReason)

    const before = await readR2()
    await loc(page, 'solve-plan').click()
    const solved = await waitSolveDone(before.revision)
    assert(solved.state === 'error', '远位置落点求解 → error', solved.state)
    assert(solved.generation === 'none', '不产生完整候选', solved.generation)
    assert(
      solved.verifyText.includes('geometric-unreachable') || solved.verifyText.includes('几何不可达'),
      '失败分类是几何不可达（不是策略不支持或预算耗尽）',
      solved.verifyText.slice(0, 300),
    )
    assert(/臂展|maxReachM|解析臂展/.test(solved.verifyText), '给出解析臂展上界证据', solved.verifyText.slice(0, 400))
    assert(solved.assessment === 'posture-unreachable', '抓取评估映射为姿态无解', solved.assessment)
    assert(!solved.verifyText.includes('search-budget-exhausted'), '不是预算耗尽')
    await screenshot(page, report, '06-ground-out-of-reach-evidence.png', { note: '落地可静止但超出解析臂展：给出 reach 上界证据' })
  })

  await runStep(report, 'V20R2-06 · 重新评估：把求解评估重置为未评估；无页面异常', async () => {
    await loc(page, 'reevaluate-workpiece').click()
    await sleep(200)
    const reevaluated = await readR2()
    assert(reevaluated.assessment === 'strategy-unsupported', '地面工件重新评估：策略不支持（地面高度）', reevaluated.assessment)
    assert(reevaluated.assessmentReason.includes('未覆盖地面高度'), '重新评估说明高度策略限制', reevaluated.assessmentReason)
    await screenshot(page, report, '07-reevaluated.png', { note: '重新评估：地面工件的策略限制提示（不冒充运动学不可达）' })
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20-round2.png', { fullPage: true, note: String(error?.message || error) })
    } catch {
      // 保留原始错误。
    }
  }
  throw error
} finally {
  await saveReport(report)
  await browser?.close()
}

console.log(
  `V2.0 第二轮（2A）浏览器走查完成：steps=${report.steps.filter((step) => step.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
