/**
 * V1.0 基础仿真 · 真实 Edge / WebGL2 走查。
 *
 * 运行：APP_URL=http://127.0.0.1:5691/ node scripts/browser-v10.mjs
 * 可选：V10_OUT（默认 test-results/v10-browser）、HEADED=1。
 *
 * 覆盖：初始不自动求解、任务求解四层结果、结构化方案、日志导出、按当前场景复核导致
 * 完整候选验证失败、结构化事件定位与诊断回放、无完整候选（none）、位姿求解与任务求解分离、
 * 固定种子工作空间点云、自动求解开关（默认关闭）与移动端布局。
 * 受控碰撞输入由真实界面完成：新增 O-02 高塔后拖到已求解轨迹经过的合法落点，再点“按当前场景复核上次方案”。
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
  attrOf,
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
const outDir = path.resolve(ROOT, process.env.V10_OUT || 'test-results/v10-browser')
const jsonPath = path.join(outDir, 'browser-v10.json')
await mkdir(outDir, { recursive: true })

const report = createReport({ name: 'browser-v10', url, outDir, jsonPath })
const assert = createAssert(report)
report.notes.push(
  'V1.0：初始加载不自动求解，自动任务求解开关默认关闭；四层结果来自 simulate 的 CandidateEvaluation。',
  '碰撞失败样例不是硬编码伪造：先真实任务求解通过，再新增 O-02 高塔并拖到轨迹经过的位置，显式“按当前场景复核上次方案”得到 complete + failed。',
  '诊断回放只读取同一批样本，不代表正常执行许可；无完整候选场景与验证失败场景分别核对 four-layer 字段。',
)

let browser
let page

async function readV10() {
  return page.evaluate(() => {
    const get = (id) => document.querySelector(`[data-testid="${id}"]`)
    const text = (id) => (get(id)?.textContent || '').replace(/\s+/g, ' ').trim()
    const value = (id) => get(id)?.getAttribute('data-value') ?? null
    const status = get('plan-status')
    return {
      state: status?.getAttribute('data-state') ?? '',
      revision: Number(status?.getAttribute('data-plan-revision') ?? 0),
      generation: value('result-generation'),
      validation: value('result-validation'),
      permit: value('result-permit'),
      replay: value('result-replay'),
      events: document.querySelectorAll('[data-testid^="validation-event-"]').length,
      verifyText: text('verification-panel'),
      verifyEmpty: Boolean(get('verify-empty')),
      canRevalidate: Boolean(get('revalidate-retained')),
      playDisabled: get('transport-play')?.disabled ?? null,
      timelineTime: text('timeline-time'),
      runStatus: get('run-status')?.dataset.code ?? '',
      poseStatus: get('pose-solve-status')?.getAttribute('data-status') ?? 'idle',
      poseText: text('pose-solve-status'),
      workspaceVisible: get('toggle-workspace')?.getAttribute('aria-pressed') === 'true',
      workspaceText: text('workspace-info'),
      autoSolve: get('auto-solve-toggle')?.checked ?? null,
      selectedEvent: Boolean(get('selected-event-summary')),
      diagnosticReplayPressed: get('diagnostic-replay')?.getAttribute('aria-pressed') ?? null,
      validationBadge: get('plan-validation')?.getAttribute('data-validated') ?? null,
    }
  })
}

async function waitSettled(timeout = 20000) {
  await page.waitForFunction(
    () => document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') === 'stale',
    null,
    { timeout },
  )
  await sleep(150)
  return readV10()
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
  return readV10()
}

async function readRunIdFromFirstRow() {
  const first = page.locator('[data-testid="run-item"]').first()
  return (await first.getAttribute('data-run-id')) || ''
}

async function closeLogs() {
  await page.keyboard.press('Escape')
  await page.locator('[data-testid="log-modal"]').waitFor({ state: 'detached', timeout: 5000 })
  await sleep(100)
}

try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 } })
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 180000 })
  await page.waitForSelector('canvas.simulation-canvas', { timeout: 60000 })
  await loc(page, 'page-solve').click()
  await page.waitForSelector('[data-testid="verification-panel"]', { timeout: 60000 })
  await sleep(500)

  await runStep(report, 'V10-01 · 初始 stale、四层空状态、自动求解默认关闭、位姿/任务求解分离', async () => {
    const initial = await readV10()
    assert(initial.state === 'stale', '初始 plan-status 必须为 stale（V1.0 不再自动求解）', initial)
    assert(initial.verifyEmpty === true, '初始验证面板为空状态')
    assert(initial.generation === null && initial.validation === null, '初始没有四层结果卡片')
    assert(initial.autoSolve === false, '自动任务求解开关默认未勾选', initial.autoSolve)
    assert(initial.workspaceVisible === false, '工作空间点云默认关闭')
    assert((await textOf(page, 'solve-plan')).includes('任务求解'), '舞台按钮为“任务求解”')
    assert(await loc(page, 'solve-ik').count() === 0, '任务求解只保留舞台入口')
    assert((await textOf(page, 'solve-pose')).includes('位姿求解'), '独立“位姿求解”按钮存在')
    assert((await loc(page, 'pose-solve-panel').count()) === 1, '独立位姿求解面板存在')
    assert((await loc(page, 'pose-solve-status').getAttribute('data-status')) === 'idle', '位姿求解初始为 idle')

    // 等待 1.1 秒：不应出现初始自动求解。
    await sleep(1100)
    const later = await readV10()
    assert(later.state === 'stale', '初始等待后仍为 stale（无静默自动规划）', later)
    assert(later.revision === 0, '未发生任何求解 revision', later.revision)

    // 中英切换：新 V1.0 文案在英文界面同样存在。
    await loc(page, 'lang-en').click()
    await sleep(150)
    assert((await textOf(page, 'solve-plan')).includes('Task solve'), '英文下任务求解按钮文案正确')
    assert((await textOf(page, 'verification-panel')).includes('Verification results'), '英文下验证结果标题正确')
    await loc(page, 'lang-zh').click()
    await sleep(150)
    await screenshot(page, report, '01-initial-stale.png', { note: '初始 stale：空验证面板与默认关闭的自动求解开关' })
  })

  await runStep(report, 'V10-02 · 显式任务求解 → complete / passed / permit=true / full-candidate；日志导出含结构化方案', async () => {
    const before = await readV10()
    await loc(page, 'solve-plan').click()
    const solved = await waitSolveDone(before.revision)
    assert(solved.state === 'ready', '显式任务求解完成后 ready', solved)
    assert(solved.generation === 'complete', '生成=complete', solved.generation)
    assert(solved.validation === 'passed', '验证=passed', solved.validation)
    assert(solved.permit === 'true', '正常执行许可=true', solved.permit)
    assert(solved.replay === 'full-candidate', '诊断回放=full-candidate', solved.replay)
    assert(solved.validationBadge === 'true', 'plan-validation data-validated=true')
    assert(solved.events === 0, '通过评估没有结构化事件', solved.events)
    assert(solved.playDisabled === false, '通过后正常回放可用')
    assert(/431 样本/.test(solved.verifyText), '面板显示扫描样本数 431', solved.verifyText)
    assert(/10 条指令/.test(solved.verifyText), '面板显示 10 条结构化指令', solved.verifyText)
    assert(/MoveJ 4 · MoveL 4 · Gripper 2/.test(solved.verifyText), '结构化方案指令分类计数正确', solved.verifyText)
    assert(solved.verifyText.includes('没有结构化违反事件'), '通过评估不显示任何违反事件')
    await screenshot(page, report, '02-task-solve-passed.png', { note: '任务求解通过：四层卡片 complete/passed/permit/full-candidate' })

    // 通过日志导出核对结构化方案与四层评估已写入实验记录。
    await loc(page, 'open-logs').click()
    await loc(page, 'log-modal').waitFor({ state: 'visible', timeout: 6000 })
    await loc(page, 'log-tab-solves').click()
    const runId = await readRunIdFromFirstRow()
    const [download] = await Promise.all([page.waitForEvent('download'), loc(page, 'export-experiment').click()])
    const target = path.join(outDir, 'v10-passed-experiment.json')
    await download.saveAs(target)
    const data = JSON.parse(await readFile(target, 'utf8'))
    assert(typeof runId === 'string' && runId.startsWith('RUN-'), '求解日志出现新 RUN 记录', runId)
    assert(data.status === 'success' && data.trigger === 'manual', '导出记录 status=success / trigger=manual', { status: data.status, trigger: data.trigger })
    assert(data.evaluation?.candidate?.generation === 'complete', '导出 evaluation.candidate.generation=complete')
    assert(data.evaluation?.validation?.status === 'passed', '导出 evaluation.validation.status=passed')
    assert(data.evaluation?.permit?.normalExecution === true, '导出 evaluation.permit.normalExecution=true')
    assert(data.evaluation?.replay?.eligibility === 'full-candidate', '导出 evaluation.replay.eligibility=full-candidate')
    assert(data.evaluation?.validation?.checks?.samplesChecked === data.evaluation?.validation?.samples, '验证检查配置覆盖全部样本')
    assert(data.motionPlan?.format === 'seekdelta.motion-plan/1', '实验记录包含结构化 MotionPlan 格式版本')
    assert(data.motionPlan?.commands?.length === 10, '实验记录包含 10 条有序指令')
    assert(data.motionPlan?.commands?.[0]?.kind === 'MoveJ' && data.motionPlan?.commands?.[1]?.kind === 'MoveL', '结构化方案保留 MoveJ / MoveL 次序')
    await closeLogs()
  })

  await runStep(report, 'V10-03 · 场景编辑后复核上次方案 → complete + failed + permit=false + 结构化事件', async () => {
    await loc(page, 'page-scene').click()
    await addAssetViaCatalog(page, 'obstacle', 'tower')
    const afterAdd = await waitSettled()
    assert(afterAdd.state === 'stale', '新增障碍物后进入 stale（不自动重解）', afterAdd.state)
    assert(afterAdd.canRevalidate === true, 'stale 时提供“按当前场景复核上次方案”按钮')
    assert((await loc(page, 'revalidate-retained').count()) === 1, '复核上次方案按钮可见')
    const selText = await textOf(page, 'selection-position')
    const numbers = parseNumbers(selText)
    assert(numbers.length >= 3, '新障碍物被选中并显示位置', selText)
    const spawn = [numbers[0], numbers[1], numbers[2]]
    await resetViewIso(page, 900)
    const rect = await readCanvasRect(page)
    const project = makeProjector(rect)
    const from = project(spawn)
    const to = project([0.15, 0.78, -0.1])
    await mouseDrag(page, from, to, { steps: 20, holdMs: 300, settleMs: 300 })
    const afterDrag = await waitSettled(25000)
    assert(afterDrag.state === 'stale', '拖拽高塔后仍为 stale（未自动重解）', afterDrag.state)
    const movedText = await textOf(page, 'selection-position')
    const moved = parseNumbers(movedText)
    assert(Math.abs(moved[0] - 0.15) < 0.03 && Math.abs(moved[2] + 0.1) < 0.03, '高塔已拖到轨迹经过的合法落点（约 0.15, -0.10）', movedText)
    await screenshot(page, report, '03-edited-scene-stale.png', { note: '已解场景新增并拖动高塔 → stale，出现复核上次方案入口' })

    const before = await readV10()
    await loc(page, 'page-solve').click()
    await loc(page, 'revalidate-retained').click()
    const failed = await waitSolveDone(before.revision)
    assert(failed.state === 'ready', '复核有完整候选时状态 ready（与无候选不同）', failed.state)
    assert(failed.generation === 'complete', '复核结果仍有完整候选（未被改写）', failed.generation)
    assert(failed.validation === 'failed', '复核结果 validation=failed', failed.validation)
    assert(failed.permit === 'false', '验证失败 → 正常执行许可 false', failed.permit)
    assert(failed.replay === 'full-candidate', '完整但验证失败 → 仍可 full-candidate 诊断回放', failed.replay)
    assert(failed.validationBadge === 'false', 'plan-validation data-validated=false')
    assert(failed.events > 0, '聚合出结构化碰撞事件', failed.events)
    assert(failed.playDisabled === true, '验证失败的正常播放按钮必须禁用')
    assert(failed.verifyText.includes('碰撞'), '事件标签含碰撞对象对', failed.verifyText.slice(0, 300))
    assert(failed.verifyText.includes('指令 step-'), '事件包含指令定位信息')
    assert(failed.verifyText.includes('样本 '), '事件包含样本区间')
    assert(failed.verifyText.includes('子步 0'), '样本级失败时未伪造子步数')
    await screenshot(page, report, '04-validation-failed.png', { note: '复核上次方案：complete / failed / permit=false / full-candidate，53 个结构化事件' })
  })

  await runStep(report, 'V10-04 · 事件跳转 + 诊断回放：同一批样本，仅查看不授予许可', async () => {
    const eventText = (await loc(page, 'validation-event-EV-01').innerText()).replace(/\s+/g, ' ').trim()
    assert(/gripper × O-02/.test(eventText), 'EV-01 为 gripper × O-02 碰撞事件', eventText)
    await loc(page, 'validation-event-EV-01').click()
    await sleep(350)
    const located = await readV10()
    assert(located.selectedEvent === true, '点击事件后显示已定位事件摘要')
    assert(located.diagnosticReplayPressed === 'true', '事件定位进入诊断回放模式（aria-pressed=true）')
    const time = parseNumbers(located.timelineTime)[0]
    assert(time > 4 && time < 4.4, '时间轴跳到事件首样本时刻（≈4.207 s）', located.timelineTime)
    assert(located.playDisabled === false, '诊断模式下时间轴按钮可用（仅查看）')
    const summary = await textOf(page, 'selected-event-summary')
    assert(summary.includes('EV-01') && summary.includes('gripper × O-02'), '已定位摘要包含事件 ID 与对象对', summary)
    await screenshot(page, report, '05-event-located.png', { note: '点击结构化事件：时间跳到 4.21 s，gripper 与 O-02 高亮，诊断回放模式' })

    await loc(page, 'diagnostic-replay').click()
    await page.waitForFunction(
      () => (document.querySelector('[data-testid="run-status"]')?.dataset.code || '').includes('RUNNING'),
      null,
      { timeout: 5000 },
    )
    await sleep(900)
    const running = await readV10()
    assert(running.runStatus.includes('RUNNING'), '诊断回放正在运行', running.runStatus)
    assert(running.validation === 'failed' && running.permit === 'false', '诊断回放不改变验证失败与禁止执行状态')
    await screenshot(page, report, '06-diagnostic-replay-running.png', { note: '诊断回放运行中：仍显示 failed / permit=false' })

    await loc(page, 'transport-play').click()
    await sleep(250)
    await loc(page, 'open-logs').click()
    await loc(page, 'log-modal').waitFor({ state: 'visible', timeout: 6000 })
    await loc(page, 'log-tab-operations').click()
    const opText = (await loc(page, 'operation-list').innerText()).replace(/\s+/g, ' ')
    assert(opText.includes('诊断回放'), '操作日志记录诊断回放', opText.slice(0, 300))
    await closeLogs()
  })

  await runStep(report, 'V10-05 · 无完整候选（none）与验证失败是两种不同结果', async () => {
    // 受控输入：把放置目标移到台面远右端（世界 ≈ [1.5, 0.806, 0]，基座系 = x 2.08 / z -0.08）。
    // 该位置仍在台面支撑上，但超出 6R 解析臂展 → 真实 planner 返回几何不可达（不是碰撞验证失败）。
    const targetX = loc(page, 'target-x')
    await targetX.fill('2.08')
    await targetX.press('Tab')
    await sleep(150)
    const targetZ = loc(page, 'target-z')
    await targetZ.fill('-0.08')
    await targetZ.press('Tab')
    await sleep(200)
    await waitSettled()
    const before = await readV10()
    await loc(page, 'solve-plan').click()
    const none = await waitSolveDone(before.revision)
    assert(none.state === 'error', '无完整候选任务求解后 plan-status=error', none.state)
    assert(none.generation === 'none', 'generation=none')
    assert(none.validation === 'not-validated', '未生成候选时 validation=not-validated（不是 failed）', none.validation)
    assert(none.permit === 'false', '无完整候选 → 无正常执行许可')
    assert(none.replay === 'none', '无完整候选 → 无诊断回放资格', none.replay)
    assert(none.events === 0, '无完整候选不伪造结构化事件')
    assert((await loc(page, 'diagnostic-replay').count()) === 0, '无完整候选不显示诊断回放按钮')
    assert((await loc(page, 'verify-failure').count()) === 1, '显示生成失败诊断区块')
    const failureText = await textOf(page, 'verify-failure')
    assert(failureText.includes('geometric-unreachable') || failureText.includes('不可达'), '失败诊断保留分类与措辞', failureText.slice(0, 300))
    assert(none.playDisabled === true, '无完整候选时正常播放按钮禁用')
    await screenshot(page, report, '07-no-complete-candidate.png', { note: '无完整候选：generation=none / validation=not-validated / replay=none' })
  })

  await runStep(report, 'V10-06 · 位姿求解独立于任务求解：可达/不可达、失败保留姿态、应用后旧任务评估失效', async () => {
    await loc(page, 'tool-pose').click()
    const generationBefore = await page.getAttribute('[data-testid="result-generation"]', 'data-value')
    await loc(page, 'pose-sync-current').click()
    await sleep(100)
    await loc(page, 'solve-pose').click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="pose-solve-status"]')?.getAttribute('data-status') === 'solved',
      null,
      { timeout: 15000 },
    )
    const solvedPose = await readV10()
    assert(solvedPose.poseStatus === 'solved', '位姿求解可达 → solved', solvedPose.poseStatus)
    assert(/残差/.test(solvedPose.poseText), '显示回代残差', solvedPose.poseText)
    assert(solvedPose.generation === generationBefore, '位姿求解不改变任务求解四层评估（仍为 none）')
    await screenshot(page, report, '08-pose-solve-solved.png', { note: '位姿求解成功（独立结果，不改变 none 任务评估）' })

    const jointsBefore = await readJoints(page)
    await loc(page, 'pose-x').fill('9')
    await loc(page, 'pose-x').press('Tab')
    await sleep(100)
    await loc(page, 'solve-pose').click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="pose-solve-status"]')?.getAttribute('data-status') === 'unreachable',
      null,
      { timeout: 15000 },
    )
    const unreachable = await readV10()
    assert(unreachable.poseStatus === 'unreachable', '远距离目标 → 几何不可达', unreachable.poseStatus)
    assert(unreachable.poseText.includes('几何不可达'), '几何不可达有独立提示')
    const jointsAfter = await readJoints(page)
    assert(JSON.stringify(jointsBefore) === JSON.stringify(jointsAfter), '位姿求解失败保留当前机械臂关节状态', { jointsBefore, jointsAfter })
    await screenshot(page, report, '09-pose-solve-unreachable.png', { note: '位姿求解不可达：明确提示且关节保持原样' })

    await loc(page, 'pose-sync-current').click()
    await sleep(100)
    await loc(page, 'solve-pose').click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="pose-solve-status"]')?.getAttribute('data-status') === 'solved',
      null,
      { timeout: 15000 },
    )
    await loc(page, 'pose-apply').click()
    await sleep(300)
    const applied = await readV10()
    assert(applied.runStatus.includes('MANUAL') || applied.runStatus.includes('手动'), '应用位姿解进入手动模式', applied.runStatus)
    assert(applied.state === 'stale', '应用位姿解使旧任务评估失效（stale）', applied.state)
    assert(applied.generation === null && applied.verifyEmpty === true, '应用后四层评估清空，不能显示为任务求解成功')
    assert((await page.locator('[data-testid="result-generation"]').count()) === 0, '应用后不存在任务结果卡片')
    await screenshot(page, report, '10-pose-applied-manual-stale.png', { note: '位姿解应用后进入 MANUAL / stale，旧任务评估失效' })
  })

  await runStep(report, 'V10-07 · 工作空间固定种子点云：可开关、采样数与几何含义标示', async () => {
    await loc(page, 'toggle-workspace').click()
    await loc(page, 'workspace-info').waitFor({ state: 'visible', timeout: 15000 })
    const info = await textOf(page, 'workspace-info')
    assert(info.includes('8192'), '点云标示采样数 8192', info)
    assert(info.includes('0x5eed6a1b'), '点云标示固定种子 0x5eed6a1b', info)
    assert(info.includes('joint-space-uniform'), '点云标示 joint-space-uniform 分布', info)
    assert(info.includes('不检查碰撞'), '点云标明不检查碰撞/任务可达性、不是边界', info)
    assert((await attrOf(page, 'toggle-workspace', 'aria-pressed')) === 'true', '工作空间按钮 aria-pressed=true')
    await screenshot(page, report, '11-workspace-cloud.png', { note: '固定种子工作空间点云（8192 点）及几何含义提示' })
    await loc(page, 'toggle-workspace').click()
    await sleep(200)
    assert((await page.locator('[data-testid="workspace-info"]').count()) === 0, '关闭后工作空间信息与点云消失')
    await loc(page, 'toggle-workspace').click()
    await sleep(200)
    assert((await textOf(page, 'workspace-info')) === info, '再次打开显示同样的采样配置（同种子同点数）')
  })

  await runStep(report, 'V10-08 · 自动求解开关：默认关；打开后触发并逐次记录；关闭后编辑不自动求解', async () => {
    await page.reload({ waitUntil: 'domcontentloaded', timeout: 120000 })
    await loc(page, 'page-solve').click()
    await page.waitForSelector('[data-testid="verification-panel"]', { timeout: 60000 })
    await sleep(600)
    const initial = await readV10()
    assert(initial.state === 'stale' && initial.autoSolve === false, '重载后仍为 stale，自动开关默认关闭')

    await loc(page, 'auto-solve-toggle').check()
    await page.waitForFunction(
      () => {
        const badge = document.querySelector('[data-testid="plan-status"]')
        return badge?.getAttribute('data-state') === 'ready' && Number(badge.getAttribute('data-plan-revision') ?? 0) > 0
      },
      null,
      { timeout: 180000 },
    )
    await sleep(200)
    const autoSolved = await readV10()
    assert(autoSolved.generation === 'complete' && autoSolved.validation === 'passed', '打开自动开关后真实触发任务求解并通过', autoSolved)
    assert(autoSolved.autoSolve === true, '自动开关保持勾选')

    await loc(page, 'open-logs').click()
    await loc(page, 'log-modal').waitFor({ state: 'visible', timeout: 6000 })
    await loc(page, 'log-tab-operations').click()
    const opText = (await loc(page, 'operation-list').innerText()).replace(/\s+/g, ' ')
    assert(opText.includes('自动任务求解'), '自动触发写入操作日志（task.autoSolve）', opText.slice(0, 120))
    await closeLogs()

    await loc(page, 'auto-solve-toggle').uncheck()
    const targetX = loc(page, 'target-x')
    const previousX = Number(await targetX.inputValue())
    const changedX = Number.isFinite(previousX) ? Math.round((previousX - 0.02) * 1000) / 1000 : 0.18
    await targetX.fill(String(changedX))
    await targetX.press('Tab')
    await sleep(250)
    await waitSettled()
    const revAfterEdit = (await readV10()).revision
    await sleep(900)
    const afterOff = await readV10()
    assert(afterOff.state === 'stale', '关闭自动开关后编辑场景仍为 stale，不自动求解', afterOff.state)
    assert(afterOff.revision === revAfterEdit, '关闭自动开关后不产生新的求解 revision')

    await loc(page, 'auto-solve-toggle').check()
    await page.waitForFunction(
      (rev) => {
        const badge = document.querySelector('[data-testid="plan-status"]')
        const state = badge?.getAttribute('data-state')
        return (state === 'ready' || state === 'error') && Number(badge?.getAttribute('data-plan-revision') ?? 0) > rev
      },
      revAfterEdit,
      { timeout: 180000 },
    )
    await sleep(200)
    const afterOn = await readV10()
    assert(afterOn.revision > revAfterEdit, '打开自动开关后，stale 场景自动求解并 revision+1', afterOn)
    await screenshot(page, report, '12-auto-solve-enabled.png', { note: '自动求解开关：默认关；显式打开后触发并记录来源' })
  })

  await runStep(report, 'V10-09 · 1440 与 390 视口无横向溢出；无页面异常/资源错误', async () => {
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
      panel: Boolean(document.querySelector('[data-testid="verification-panel"]')),
    }))
    assert(narrow.documentWidth <= narrow.viewport + 1, '390 视口无横向溢出', narrow)
    assert(narrow.panel === true, '移动端验证面板仍存在')
    await screenshot(page, report, '13-mobile-390.png', { fullPage: true, note: '390px 移动端 V1.0 验证面板与位姿求解' })

    assert(report.pageErrors.length === 0, 'pageerror 应为 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error 应为 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源失败应为 0', report.httpErrors)
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-browser-v10.png', { fullPage: true, note: String(error?.message || error) })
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
  `V1.0 浏览器走查完成：steps=${report.steps.filter((step) => step.ok).length}/${report.steps.length}，assertions=${report.assertions.length}，screenshots=${report.screenshots.length}`,
)
