import { openWorkspaceTool } from './lib/walkthrough-kit.mjs'
/**
 * V2.0 第一轮（V2.0-0 / V2.0-1）真实 Edge / WebGL2 走查。
 *
 * 运行：先 npm run build，起生产预览 5691，然后
 *   APP_URL=http://127.0.0.1:5691/ node scripts/browser-v20.mjs
 * 可选：V20_OUT（默认 test-results/v20-browser）、HEADED=1。
 *
 * 覆盖：初始复核入口常驻但禁用；任务求解后候选独立入方案库、基准/工作方案仅用户显式指定；
 * 场景改变后重新规划失败仍保留 A；显式选择 A 并按当前场景复核得到完整碰撞失败；
 * 手动点动后复核仍从 A 的显式初态开始且方案指纹不变；切模型时禁用并说明原因；
 * 计算中改场景使迟到结果不落地且旧结果标 stale；失败/部分候选的中断信息与 90 样本受控样例；
 * 部分轨迹中性时间轴与未判定区间；诊断验证的隔离副本、首碰暂停、续看、下载与退出恢复；
 * 诊断参考轨迹入口和真实失败记录。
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
  sleep,
  textOf,
  addAssetViaCatalog,
  resetViewIso,
  mouseDrag,
  readCanvasRect,
  makeProjector,
  readJoints,
  parseNumbers,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(ROOT, process.env.V20_OUT || 'test-results/v20-browser')
const jsonPath = path.join(outDir, 'browser-v20-round1.json')
await mkdir(outDir, { recursive: true })

const report = createReport({ name: 'browser-v20-round1', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push(
  'V2.0 第一轮：复核入口常驻（禁用时给出原因），候选入方案库但不自动成为基准/工作方案。',
  '受控部分轨迹样例由页面显式登记接口（window.__SEEKDELTA_V20__.registerExternalPlan）载入真实面板，未跳过验证。',
  '诊断验证退出恢复进入前工作状态；诊断样本固定 permit=false，不授予正常执行许可。',
)
let browser
let page

async function readV20() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const text = (id) => (get(id)?.textContent || '').replace(/\s+/g, ' ').trim()
    const status = get('plan-status')
    const summary = get('review-target-summary')
    return {
      state: status?.getAttribute('data-state') ?? '',
      revision: Number(status?.getAttribute('data-plan-revision') ?? 0),
      generation: get('result-generation')?.getAttribute('data-value') ?? null,
      validation: get('result-validation')?.getAttribute('data-value') ?? null,
      permit: get('result-permit')?.getAttribute('data-value') ?? null,
      replay: get('result-replay')?.getAttribute('data-value') ?? null,
      events: document.querySelectorAll('[data-testid^="validation-event-"]').length,
      verifyText: text('verification-panel'),
      reviewId: summary?.getAttribute('data-plan-id') ?? '',
      fingerprint: summary?.getAttribute('data-plan-fingerprint') ?? '',
      initialJoints: summary?.getAttribute('data-plan-initial-joints') ?? '',
      blocked: text('review-blocked-reason'),
      revalidateDisabled: get('revalidate-retained')?.disabled ?? null,
      options: [...document.querySelectorAll('[data-testid="review-plan-select"] option')]
        .map((option) => option.value)
        .filter(Boolean),
      baseline: text('baseline-plan'),
      working: text('working-plan'),
      staleVisible: Boolean(get('stale-review-record')),
      interruptionCommand: text('interruption-command'),
      interruptionFrame: text('interruption-frame'),
      interruptionLastSample: text('interruption-last-sample'),
      interruptionNextMissing: text('interruption-next-missing'),
      interruptionMeta: text('interruption-sample-meta'),
      interruptionTargetKind: text('interruption-target-kind'),
      diagnosticBadge: Boolean(get('diagnostic-badge')),
      diagnosticPaused: Boolean(get('diagnostic-paused')),
      diagnosticPausedDetail: text('diagnostic-paused-detail'),
      diagnosticRecord: text('diagnostic-last-record'),
      timelinePartial: Boolean(get('timeline-partial-segment')),
      timelineNote: text('timeline-partial-note'),
      timelineTime: text('timeline-time'),
      runStatus: get('run-status')?.dataset.code ?? '',
      verifyEmpty: Boolean(get('verify-empty')),
      playLabel: get('transport-play')?.getAttribute('aria-label') ?? '',
      playDisabled: get('transport-play')?.disabled ?? null,
      diagnosticReplayText: text('diagnostic-replay'),
      references: [...document.querySelectorAll('[data-testid^="diagnostic-reference-"]')].map((node) => ({
        id: node.getAttribute('data-testid'),
        status: node.getAttribute('data-status'),
        text: (node.textContent || '').replace(/\s+/g, ' ').trim(),
      })),
    }
  })
}

async function waitSettled(timeout = 25000) {
  await page.waitForFunction(
    () => document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') === 'stale',
    null,
    { timeout },
  )
  await sleep(150)
  return readV20()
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
  return readV20()
}

async function jointDegrees() {
  return (await readJoints(page)).map((joint) => joint.value)
}

const partialPlan = {
  format: 'seekdelta.motion-plan/1',
  id: 'v20-partial-90',
  name: '受控部分轨迹 · 90 样本',
  description: 'MoveJ 1.78 s (90 样本) 后接不可达 MoveL',
  source: 'manual',
  robotId: 'axis-6r',
  initialJoints: [6, -20, 40, 0, -45, 0].map((value) => (value * Math.PI) / 180),
  homeJoints: [6, -20, 40, 0, -45, 0].map((value) => (value * Math.PI) / 180),
  sampleInterval: 0.02,
  commands: [
    {
      id: 'v20-movej',
      label: 'MoveJ 90 样本',
      kind: 'MoveJ',
      phase: 'approach',
      duration: 1.78,
      targetJoints: [10, -25, 40, 5, -50, 15].map((value) => (value * Math.PI) / 180),
    },
    {
      id: 'v20-movel',
      label: '不可达 MoveL',
      kind: 'MoveL',
      phase: 'approach',
      targetPose: { position: [5, 1.2, 0], quaternion: [0, 0, 0, 1] },
    },
  ],
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await page.waitForSelector('canvas.simulation-canvas', { timeout: 60000 })
  await openWorkspaceTool(page, 'verify')
  await page.waitForSelector('[data-testid="verification-panel"]', { timeout: 60000 })
  await page.waitForSelector('[data-testid="diagnostic-panel"]', { state: 'attached', timeout: 60000 })
  await sleep(500)

  let planA = null

  await runStep(report, 'V20-01 · 初始：复核入口常驻但禁用并说明原因；方案库为空', async () => {
    const initial = await readV20()
    assert(initial.state === 'stale', '初始 plan-status=stale', initial.state)
    assert(initial.verifyEmpty === true, '初始没有四层评估')
    assert(initial.reviewId === '', '初始没有复核对象')
    assert(initial.revalidateDisabled === true, '无方案时复核按钮禁用')
    assert(initial.blocked.length > 0, '禁用时说明原因', initial.blocked)
    assert(initial.options.length === 0, '方案库初始为空')
    assert(/未指定|未设置/.test(initial.baseline) || /not designated|not set/i.test(initial.baseline), '基准未指定', initial.baseline)
    assert((await loc(page, 'diagnostic-panel').count()) === 1, '诊断验证面板存在')
    assert((await loc(page, 'enter-diagnostic').count()) === 1, '诊断验证入口存在')
    await screenshot(page, report, '01-initial-plan-library.png', { note: '初始：复核入口常驻但禁用；方案库为空' })
  })

  await runStep(report, 'V20-02 · 任务求解：候选独立入方案库，基准/工作方案只在用户点击后设置', async () => {
    const before = await readV20()
    await loc(page, 'solve-plan').click()
    const solved = await waitSolveDone(before.revision)
    assert(solved.state === 'ready', '任务求解完成 ready', solved.state)
    assert(solved.generation === 'complete' && solved.validation === 'passed' && solved.permit === 'true', '四层结果完整通过', solved)
    assert(solved.reviewId.length > 0, '新候选被设为复核对象', solved.reviewId)
    assert(solved.fingerprint.length === 16, '方案指纹可取（16 位）', solved.fingerprint)
    assert(solved.initialJoints.length > 0, '方案显式初态可读')
    assert(solved.options.includes(solved.reviewId), '方案库包含该候选')
    assert(!/基准：/.test(solved.baseline) || /未指定/.test(solved.baseline), '候选不会自动成为基准', solved.baseline)
    assert(/未指定|未设置/.test(solved.working) || /not designated|not set/i.test(solved.working), '候选不会自动成为工作方案', solved.working)

    planA = { id: solved.reviewId, fingerprint: solved.fingerprint, initialJoints: solved.initialJoints }
    await loc(page, 'set-baseline').click()
    await sleep(120)
    const baseline = await readV20()
    assert(!/未指定/.test(baseline.baseline), '显式点击“设为基准”后设置基准', baseline.baseline)
    await loc(page, 'adopt-working').click()
    await sleep(120)
    const working = await readV20()
    assert(!/未设置/.test(working.working), '显式点击“采用为工作方案”后设置工作方案', working.working)
    assert(working.fingerprint === planA.fingerprint, '设置基准/工作方案不改写方案内容')
    await screenshot(page, report, '02-solved-baseline-working.png', { note: '任务求解通过：候选入方案库；用户显式指定基准与工作方案' })
  })

  await runStep(report, 'V20-03 · 手动点动后重新复核：仍从 A 的显式初态开始，指令与参数未变', async () => {
    const jointsBefore = await jointDegrees()
    const expectedInitial = JSON.parse(planA.initialJoints).map((value) => (value * 180) / Math.PI)
    assert(
      jointsBefore.length === expectedInitial.length &&
        jointsBefore.every((value, index) => Math.abs(value - expectedInitial[index]) < 1e-6),
      '求解后机械臂位于 A 的显式初态',
      { jointsBefore, expectedInitial },
    )
    const j1 = loc(page, 'joint-J1-number')
    await j1.fill('5')
    await j1.press('Tab')
    // 点动检查在 Web Worker 中完成；等待它真正提交或拦截。
    await page.waitForFunction(
      () => document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') === 'stale',
      null,
      { timeout: 30000 },
    )
    await sleep(150)
    const afterJog = await readV20()
    assert(afterJog.state === 'stale', '手动点动后旧复核结果 stale', {
      state: afterJog.state,
      safety: await textOf(page, 'safety-status'),
    })
    assert(afterJog.generation === null, '点动后四层评估清空（旧结果保留为 stale 记录）')
    assert(afterJog.fingerprint === planA.fingerprint, '点动不改写方案 A', afterJog.fingerprint)
    assert(afterJog.initialJoints === planA.initialJoints, '点动不改写 A 的显式初态')
    assert(afterJog.staleVisible === true, '旧结果已过期但保留')

    const before = await readV20()
    await loc(page, 'revalidate-retained').click()
    const out = await waitSolveDone(before.revision)
    assert(out.validation === 'passed', '干净场景下点动后复核 A 仍通过', out.validation)
    assert(out.permit === 'true', '复核通过 → permit=true', out.permit)
    const jointsAfter = await jointDegrees()
    assert(
      jointsAfter.every((value, index) => Math.abs(value - expectedInitial[index]) < 1e-6),
      '复核从 A 的显式初态开始（不沿用点动后的关节）',
      { jointsAfter, expectedInitial },
    )
    assert(out.fingerprint === planA.fingerprint, '复核后 A 的指纹仍然不变')
    await screenshot(page, report, '03-jog-revalidate-A-unchanged.png', { note: '点动后复核：从 A 显式初态开始，方案指纹与参数未变' })
  })

  await runStep(report, 'V20-04 · A 通过 → 加高塔并移到轨迹路径 → 重新规划失败 → 仍保留 A', async () => {
    await openWorkspaceTool(page, 'scene')
    await addAssetViaCatalog(page, 'obstacle', 'tower')
    const afterAdd = await waitSettled()
    assert(afterAdd.state === 'stale', '新增障碍后 stale', afterAdd.state)
    const numbers = parseNumbers(await textOf(page, 'selection-position'))
    assert(numbers.length >= 3, '新障碍被选中并显示位置')
    const spawn = [numbers[0], numbers[1], numbers[2]]
    await resetViewIso(page, 900)
    const rect = await readCanvasRect(page)
    const project = makeProjector(rect)
    await mouseDrag(page, project(spawn), project([0.15, 0.78, -0.1]), { steps: 20, holdMs: 300, settleMs: 300 })
    await waitSettled(25000)

    // 把放置目标移到 6R 解析臂展之外 → 真实 planner 几何不可达（重新规划失败，不产生方案）。
    const targetX = loc(page, 'target-x')
    await targetX.fill('2.08')
    await targetX.press('Tab')
    await sleep(150)
    const targetZ = loc(page, 'target-z')
    await targetZ.fill('-0.08')
    await targetZ.press('Tab')
    await sleep(200)
    await waitSettled()

    const before = await readV20()
    await loc(page, 'solve-plan').click()
    const failed = await waitSolveDone(before.revision)
    assert(failed.state === 'error', '重新规划失败后 plan-status=error', failed.state)
    assert(failed.generation === 'none', '重新规划失败无完整候选（none）', failed.generation)
    assert(failed.validation === 'not-validated', '无候选 → not-validated', failed.validation)
    assert(failed.permit === 'false', '无候选 → 无执行许可', failed.permit)
    assert(failed.options.includes(planA.id), '规划失败后 A 仍在方案库中', failed.options)
    assert(failed.reviewId === planA.id, '规划失败不改变当前复核对象 A', failed.reviewId)
    assert(failed.fingerprint === planA.fingerprint, '规划失败不改写 A 的方案内容', failed.fingerprint)
    assert(failed.initialJoints === planA.initialJoints, 'A 的显式初态保持不变')
    assert(failed.staleVisible === true, '前一次通过记录标为过期但保留', failed.staleVisible)
    await screenshot(page, report, '04-replan-failed-A-retained.png', { note: '加高塔 + 远目标 → 重新规划失败；A 与旧记录仍保留' })
  })

  await runStep(report, 'V20-05 · 直接选择 A 按当前场景复核 → 完整碰撞失败、事件可定位', async () => {
    await openWorkspaceTool(page, 'verify')
    await page.selectOption('[data-testid="review-plan-select"]', planA.id)
    await sleep(100)
    const before = await readV20()
    await loc(page, 'revalidate-retained').click()
    const out = await waitSolveDone(before.revision)
    assert(out.state === 'ready', '复核 A 有完整候选 → ready', out.state)
    assert(out.generation === 'complete', '复核后仍为完整候选', out.generation)
    assert(out.validation === 'failed', '复核 A 在当前场景验证失败', out.validation)
    assert(out.permit === 'false', '验证失败 → permit=false', out.permit)
    assert(out.replay === 'full-candidate', '完整失败候选允许 full-candidate 诊断回放', out.replay)
    assert(out.events > 0, '产生结构化碰撞事件', out.events)
    assert(out.fingerprint === planA.fingerprint, '复核不改写 A 的方案指纹')
    assert(out.initialJoints === planA.initialJoints, '复核保留 A 的显式初态')
    assert(out.verifyText.includes('任务绑定不一致') || out.verifyText.includes('取放目标'), '取放目标不一致被标明', out.verifyText.slice(0, 200))
    await screenshot(page, report, '05-revalidate-A-collision.png', { note: '选择 A 在当前场景复核：complete + failed + 结构化碰撞事件' })
  })

  await runStep(report, 'V20-06 · 切换模型：复核禁用并说明 model-mismatch；切回后恢复可用', async () => {
    await openWorkspaceTool(page, 'scene')
    await loc(page, 'objects-panel-toggle').click()
    await loc(page, 'object-robot').click()
    await page.waitForSelector('[data-testid="robot-picker"]', { timeout: 5000 })
    await loc(page, 'robot-option-axis-3r').click()
    await sleep(350)
    const threeR = await readV20()
    assert(threeR.revalidateDisabled === true, '模型不匹配时复核按钮禁用', threeR.revalidateDisabled)
    assert(/模型|model/i.test(threeR.blocked), '给出模型不匹配原因', threeR.blocked)
    assert(threeR.options.includes(planA.id), '切换模型后方案 A 仍在方案库')
    await screenshot(page, report, '06-model-mismatch-blocked.png', { note: '切到 3R：复核禁用并说明模型不匹配；A 仍保留' })

    await loc(page, 'object-robot').click()
    await page.waitForSelector('[data-testid="robot-picker"]', { timeout: 5000 })
    await loc(page, 'robot-option-axis-6r').click()
    await sleep(350)
    const sixR = await readV20()
    assert(sixR.revalidateDisabled === false, '切回 6R 后同一模型复核恢复可用', sixR.revalidateDisabled)
    assert(sixR.blocked === '', '模型匹配后不再有禁用原因', sixR.blocked)
  })

  await runStep(report, 'V20-07 · 计算中修改场景：迟到结果不落地，旧记录标 stale', async () => {
    const before = await readV20()
    await openWorkspaceTool(page, 'verify')
    await loc(page, 'revalidate-retained').click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') === 'planning',
      null,
      { timeout: 8000 },
    )
    const targetX = loc(page, 'target-x')
    const current = Number(await targetX.inputValue())
    await targetX.fill(String(Math.round((current + 0.03) * 1000) / 1000))
    await targetX.press('Tab')
    await waitSettled()
    await sleep(1800)
    const after = await readV20()
    assert(after.state === 'stale', '计算中改场景后保持 stale', after.state)
    assert(after.generation === null, '迟到结果没有覆盖新选择（无四层结果）', after.generation)
    assert(after.revision === before.revision, '被取消的复核没有提交新的 revision', after.revision)
    assert(after.staleVisible === true, '旧记录保留并标 stale')
    assert(after.options.includes(planA.id), '方案库不受影响')
    await screenshot(page, report, '07-late-result-isolated.png', { note: '计算中改场景：复核被取消，迟到结果未覆盖，旧记录标 stale' })
  })

  await runStep(report, 'V20-08 · 受控部分轨迹：90 样本、末态、未生成区间与中断信息进入真实面板', async () => {
    await page.evaluate((plan) => window.__SEEKDELTA_V20__.registerExternalPlan(plan), partialPlan)
    await sleep(200)
    const loaded = await readV20()
    assert(loaded.reviewId === 'v20-partial-90', '受控部分方案登记为复核对象', loaded.reviewId)
    assert(loaded.fingerprint.length === 16, '外部方案也有稳定指纹')

    const before = await readV20()
    await loc(page, 'revalidate-retained').click()
    const partial = await waitSolveDone(before.revision)
    assert(partial.state === 'error', '部分候选没有完整 sequence → plan-status=error', partial.state)
    assert(partial.generation === 'partial', 'generation=partial', partial.generation)
    assert(partial.validation === 'incomplete', 'validation=incomplete', partial.validation)
    assert(partial.permit === 'false', '未验证段不授予许可')
    assert(partial.replay === 'partial-samples', '仅允许 partial-samples 诊断回放', partial.replay)
    assert(partial.interruptionCommand === 'v20-movel', '中断指令为 v20-movel', partial.interruptionCommand)
    assert(partial.interruptionFrame === '0 / 0', '帧序号来自结构化 interruption，不猜测', partial.interruptionFrame)
    assert(partial.interruptionLastSample === '#89 · 1.780 s', '最后有效样本 #89 / 1.780 s', partial.interruptionLastSample)
    assert(partial.interruptionNextMissing === '1.780 s', '首个缺失时间 1.780 s', partial.interruptionNextMissing)
    assert(partial.interruptionMeta.includes('90'), '样本数 90 与“未判定”说明可见', partial.interruptionMeta)
    assert(partial.interruptionMeta.includes('未判定'), '未生成区间标为未判定', partial.interruptionMeta)
    assert(partial.timelinePartial === true, '时间轴存在部分轨迹段（中性色）')
    assert(partial.timelineNote.includes('未判定'), '时间轴说明未生成区间未判定', partial.timelineNote)
    assert(partial.timelineNote.includes('90'), '时间轴说明生成样本数 90', partial.timelineNote)
    assert(partial.timelineTime.includes('1.78'), '时间轴总时长只到最后一个真实样本 1.78 s', partial.timelineTime)
    assert(partial.interruptionTargetKind.length > 0, '失败目标按指令终点标明（不冒充失败帧位姿）', partial.interruptionTargetKind)
    assert(partial.diagnosticReplayText.includes('播放已有轨迹'), '诊断回放按钮对部分候选显示“播放已有轨迹”', partial.diagnosticReplayText)
    await screenshot(page, report, '08-partial-interruption-panel.png', { note: '部分轨迹：90 样本 / 最后 #89 / 首个缺失 1.780 s / 未生成区间未判定' })
  })

  await runStep(report, 'V20-09 · 部分轨迹诊断回放：只播到末态，定位中断点停在最后有效样本', async () => {
    await loc(page, 'diagnostic-replay').click()
    await sleep(900)
    const playing = await readV20()
    assert(playing.runStatus.includes('RUNNING'), '部分轨迹处于诊断回放运行中', playing.runStatus)
    const time = parseNumbers(playing.timelineTime)[0] ?? 0
    assert(time > 0 && time <= 1.781, '回放时间不超过最后一个真实样本 1.78 s', time)
    await loc(page, 'transport-play').click()
    await sleep(200)
    await loc(page, 'partial-locate-end').click()
    await sleep(200)
    const located = await readV20()
    const ended = parseNumbers(located.timelineTime)[0] ?? 0
    assert(Math.abs(ended - 1.78) < 0.011, '定位中断点停在最后有效样本 1.78 s', located.timelineTime)
    assert(located.permit === 'false', '诊断回放不改变无正常许可')
    await screenshot(page, report, '09-partial-diagnostic-replay.png', { note: '部分轨迹诊断回放：仅播到 1.78 s 末态，未生成区间不补画' })
  })

  let diagnosticJointsBefore = null
  await runStep(report, 'V20-10 · 诊断验证：隔离副本、首碰暂停、继续查看、保存、退出恢复', async () => {
    diagnosticJointsBefore = await jointDegrees()
    await openWorkspaceTool(page, 'diagnostic')
    await loc(page, 'enter-diagnostic').click()
    await page.waitForSelector('[data-testid="diagnostic-badge"]', { timeout: 5000 })
    const entered = await readV20()
    assert(entered.diagnosticBadge === true, '进入后持续显示诊断标识')
    assert(entered.permit === 'false', '诊断中仍无正常执行许可')

    await page.selectOption('[data-testid="diagnostic-joint-select"]', '2')
    const target = loc(page, 'diagnostic-jog-target')
    await target.fill('130')
    await loc(page, 'diagnostic-jog').click()
    await page.waitForSelector('[data-testid="diagnostic-paused"]', { timeout: 20000 })
    const paused = await readV20()
    assert(paused.diagnosticPaused === true, '首碰后默认暂停', paused.diagnosticPausedDetail)
    assert(paused.diagnosticPausedDetail.includes('×'), '暂停说明给出真实对象对', paused.diagnosticPausedDetail)
    assert(paused.diagnosticPausedDetail.includes('DIAG-OP-'), '暂停说明包含操作 ID', paused.diagnosticPausedDetail)
    const pausedJoints = await jointDegrees()
    assert(
      diagnosticJointsBefore.some((value, index) => Math.abs(value - pausedJoints[index]) > 1e-6),
      '诊断点动真实改变了关节（隔离副本内）',
    )
    await screenshot(page, report, '10-diagnostic-first-hit-paused.png', { note: '诊断验证：首碰暂停，显示对象对、关节区间与操作 ID' })

    await loc(page, 'diagnostic-continue').click()
    await sleep(200)
    const continued = await readV20()
    assert(continued.diagnosticPaused === false, '继续查看后暂停提示消失')
    assert(continued.diagnosticRecord.includes('DIAG-JOG-'), '最近诊断操作记录存在')
    assert(!continued.diagnosticRecord.includes('无碰撞'), '继续查看保留了碰撞对象对', continued.diagnosticRecord)
    const continuedJoints = await jointDegrees()
    assert(Math.abs(continuedJoints[2] - 130) < 0.01, '继续查看到达请求的 130°（隔离副本内）', continuedJoints)

    const [download] = await Promise.all([
      page.waitForEvent('download', { timeout: 8000 }),
      loc(page, 'diagnostic-save').click(),
    ])
    const samplePath = path.join(outDir, 'diagnostic-sample.json')
    await download.saveAs(samplePath)
    const sample = JSON.parse(await readFile(samplePath, 'utf8'))
    assert(sample.format === 'seekdelta.diagnostic-sample/1', '诊断样本格式版本', sample.format)
    assert(sample.permit?.normalExecution === false, '诊断样本固定 permit=false')
    assert(sample.records?.length >= 1, '诊断样本包含诊断操作记录', sample.records?.length)
    assert(sample.records[0].hit && sample.records[0].hit.source, '诊断样本含真实对象对')
    assert(sample.records[0].continued === true, '诊断样本记录已继续查看')
    assert(typeof sample.records[0].operationId === 'string', '诊断样本含操作 ID')
    await screenshot(page, report, '11-diagnostic-continued.png', { note: '诊断验证：继续查看后可保存独立失败样例（无正常许可）' })

    await loc(page, 'exit-diagnostic').click()
    await sleep(250)
    const exited = await readV20()
    assert(exited.diagnosticBadge === false, '退出后诊断标识消失')
    const restoredJoints = await jointDegrees()
    assert(
      restoredJoints.every((value, index) => Math.abs(value - diagnosticJointsBefore[index]) < 1e-6),
      '退出恢复进入前关节（诊断姿态不写回）',
      { restoredJoints, diagnosticJointsBefore },
    )
    assert(exited.generation === 'partial', '退出恢复进入前的部分候选评估', exited.generation)
    assert(exited.permit === 'false', '退出后仍无正常许可')
    await screenshot(page, report, '12-diagnostic-exited-restored.png', { note: '退出诊断验证：恢复进入前工作状态与评估，无许可' })
  })

  await runStep(report, 'V20-11 · 诊断参考轨迹入口：显式触发、隔离忽略外部障碍、原场景复核且固定诊断专用', async () => {
    await loc(page, 'enter-diagnostic').click()
    await page.waitForSelector('[data-testid="diagnostic-badge"]', { timeout: 5000 })
    await page.waitForSelector('[data-testid="generate-diagnostic-reference"]', { timeout: 5000 })
    const ignores = await page.locator('[data-testid^="reference-ignore-"]').count()
    assert(ignores > 0, '参考轨迹界面列出可忽略的外部障碍物', ignores)
    await loc(page, 'generate-diagnostic-reference').click()
    await page.waitForFunction(
      () => {
        const items = [...document.querySelectorAll('[data-testid^="diagnostic-reference-"]')]
        return items.length > 0 && items.every((node) => node.getAttribute('data-status') !== 'running')
      },
      null,
      { timeout: 120000 },
    )
    await sleep(200)
    const out = await readV20()
    assert(out.references.length >= 1, '诊断参考轨迹记录出现')
    const reference = out.references[0]
    assert(reference.status === 'failed' || reference.status === 'complete', '参考轨迹有确定的退出状态', reference.status)
    assert(/忽略/.test(reference.text), '参考轨迹记录忽略对象', reference.text.slice(0, 200))
    assert(/预算|种子|sampling|采样/.test(reference.text), '参考轨迹记录预算/种子/采样等信息', reference.text.slice(0, 300))
    if (reference.status === 'complete') {
      assert(reference.text.includes('正常执行禁止'), '参考轨迹固定诊断专用、无正常许可', reference.text)
    } else {
      assert(/未生成|not generated/.test(reference.text), '未生成时保留真实失败信息')
    }
    await screenshot(page, report, '13-diagnostic-reference.png', { note: '诊断参考轨迹：显式触发、忽略外部障碍、原完整场景复核、固定诊断专用' })
    await loc(page, 'exit-diagnostic').click()
    await sleep(200)
  })

  await runStep(report, 'V20-12 · 全流程无页面异常 / 应用 console.error / HTTP 失败；1440 与 390 无横向溢出', async () => {
    const wide = await page.evaluate(() => ({
      viewport: window.innerWidth,
      documentWidth: document.documentElement.scrollWidth,
    }))
    assert(wide.documentWidth <= wide.viewport + 1, '1440 视口无横向溢出', wide)
    await page.setViewportSize({ width: 390, height: 844 })
    await sleep(500)
    const narrow = await page.evaluate(() => ({
      viewport: window.innerWidth,
      documentWidth: document.documentElement.scrollWidth,
    }))
    assert(narrow.documentWidth <= narrow.viewport + 1, '390 视口无横向溢出', narrow)
    await screenshot(page, report, '14-mobile-390.png', { fullPage: true, note: '390px 移动端：方案库、诊断与验证面板' })
    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v20.png', { fullPage: true, note: String(error?.message || error) })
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
  `V2.0 第一轮浏览器走查完成：steps=${report.steps.filter((step) => step.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
