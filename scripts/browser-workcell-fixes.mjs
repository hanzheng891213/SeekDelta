/**
 * SeekDelta 工作台反馈增量 · 真实 Edge / WebGL2 浏览器走查
 *
 * 运行：npm run test:browser（或 npm run test:feedback）
 * 环境变量：APP_URL（默认 http://127.0.0.1:5690/）、FEEDBACK_OUT、FEEDBACK_RESULT
 * 输出：test-results/feedback-fixes/browser-workcell-fixes.json + 同目录截图
 *
 * 覆盖：
 *  1) 初始 ready / 10 步 / 已校验，两处求解按钮同义且右侧反馈显示完整轨迹结果；
 *  2) 修改目标后分别点击右侧与舞台按钮，均生成新的完整轨迹（plan 状态 ready、revision+1、validated）；
 *  3) 目标 X 范围覆盖整个台面并在两侧留冗余，数值和滑块都可到达扩展后的最大值；
 *  4) 工件 / 障碍物拖出台面出现删除提示，移回台面提示消失；松手删除，计数不变；刷新后恢复；
 *  5) 首次送达计数=1；引入新工件并点击求解不会清零；第二次送达计数=2；求解后改目标不求解，刷新回到上次点击求解时的目标/投放点/机械臂关节并清零计数；
 *  6) 四套机械臂（3R / 6R / 6R WIDE / 7R）各自安全位下重新求解刷新后的求解快照场景，均 ready 且碰撞校验通过。
 */
import path from 'node:path'
import { readFileSync } from 'node:fs'
import { mkdir } from 'node:fs/promises'
import { PerspectiveCamera, Vector3 } from 'three'
import {
  ROOT,
  DEFAULT_APP_URL,
  launchBrowser,
  openPage,
  createReport,
  attachDiagnostics,
  saveReport,
  sleep,
  loc,
  waitAppReady,
} from './lib/walkthrough-kit.mjs'

const url = process.env.APP_URL || DEFAULT_APP_URL
const outDir = path.resolve(ROOT, process.env.FEEDBACK_OUT || 'test-results/feedback-fixes')
const jsonPath = path.resolve(ROOT, process.env.FEEDBACK_RESULT || 'test-results/feedback-fixes/browser-workcell-fixes.json')
await mkdir(outDir, { recursive: true })

const report = createReport({ name: 'browser-workcell-fixes', url, outDir, jsonPath })
report.notes.push(
  '真实 Edge 无头 + Chromium WebGL2 (SwiftShader)，视口 1440×900，DPR=1。',
  '默认场景初始工件 P-01 世界中心 [-0.08, 0.82, -0.34]，初始障碍物 O-01 世界中心 [0.36, 0.865, 0.035]；拖拽位置由 ISO 相机投影计算并在屏幕坐标附近探测命中。',
  '求解耗时以真实 planRevision 变化为准；计数器以舞台读数与容器牌两处 DOM 同时核对。',
)
const results = {}
report.results = results

function assert(condition, message, details) {
  report.assertions.push({ message, passed: Boolean(condition), ...(details !== undefined ? { details } : {}) })
  if (!condition) {
    const error = new Error(message)
    error.details = details ?? null
    throw error
  }
}

function clean(value) {
  return String(value || '').replace(/\s+/g, ' ').trim()
}

let stepNo = 0
let currentPage = null

async function saveShot(page, name, note) {
  await page.screenshot({ path: path.join(outDir, name) })
  report.screenshots.push({ name, note })
}

async function step(name, fn) {
  stepNo += 1
  const started = Date.now()
  try {
    await fn()
    report.steps.push({ name, ok: true, ms: Date.now() - started })
    console.log(`PASS  ${name} (${Date.now() - started} ms)`)
  } catch (error) {
    const message = String(error?.message || error)
    report.steps.push({ name, ok: false, ms: Date.now() - started, error: String(error?.stack || error) })
    report.failures.push({ step: name, message, details: error?.details ?? null })
    console.error(`FAIL  ${name}: ${message}`)
    if (currentPage && !currentPage.isClosed()) {
      try {
        await saveShot(currentPage, `FAIL-${String(stepNo).padStart(2, '0')}.png`, `失败现场：${name}`)
      } catch {
        /* 失败截图失败不覆盖原始错误 */
      }
    }
    throw error
  }
}

function assertClean(tag) {
  assert(report.pageErrors.length === 0, `${tag}：不应有未捕获 pageerror，实际 ${JSON.stringify(report.pageErrors)}`)
  assert(report.console.length === 0, `${tag}：应用 console.error 应为 0，实际 ${JSON.stringify(report.console)}`)
  assert(report.httpErrors.length === 0, `${tag}：HTTP/资源失败应为 0，实际 ${JSON.stringify(report.httpErrors)}`)
}

/* -------------------------------------------------------------- 相机投影 */
function loadProjectionConfig() {
  const source = readFileSync(path.join(ROOT, 'src', 'rendering', 'WorkcellScene.ts'), 'utf8')
  const num = (re, fallback) => {
    const match = re.exec(source)
    return match ? Number(match[1]) : fallback
  }
  const triple = (re, fallback) => {
    const match = re.exec(source)
    return match ? match[1].split(',').map((value) => Number(value.trim())) : fallback
  }
  return {
    fov: num(/export const CAMERA_FOV = ([\d.]+)/, 35),
    isoBase: num(/const isoDistance = ([\d.]+)/, 4.76),
    iso: {
      target: triple(/const ISO_TARGET: Vec3 = \[([^\]]+)\]/, [0.1, 1.0, 0.04]),
      direction: triple(/const ISO_DIRECTION: Vec3 = normalizeDirection\(\[([^\]]+)\]\)/, [1.85, 1.22, 4.21]),
    },
  }
}

const PROJECTION = loadProjectionConfig()

function isoProjector(rect, workbenchWidth = 1.5) {
  const aspect = rect.width / rect.height
  const directionRaw = PROJECTION.iso.direction
  const directionLength = Math.hypot(...directionRaw) || 1
  const direction = directionRaw.map((value) => value / directionLength)
  const extraWidth = Math.max(0, workbenchWidth - 1.5)
  const narrow = Math.max(0, 1.2 - aspect)
  const distance = PROJECTION.isoBase + extraWidth * 0.78 + narrow * extraWidth * 1.6
  const eye = PROJECTION.iso.target.map((value, index) => value + direction[index] * distance)
  const camera = new PerspectiveCamera(PROJECTION.fov, aspect, 0.05, 60)
  camera.position.set(...eye)
  camera.lookAt(...PROJECTION.iso.target)
  camera.updateMatrixWorld()
  camera.updateProjectionMatrix()
  return (world) => {
    const projected = new Vector3(world[0], world[1], world[2]).project(camera)
    return [
      Math.round(rect.x + ((projected.x + 1) * rect.width) / 2),
      Math.round(rect.y + ((1 - projected.y) * rect.height) / 2),
    ]
  }
}

/* -------------------------------------------------------------- DOM 读数 */
async function readPlan(page) {
  return page.evaluate(() => {
    const clean = (value) => String(value || '').replace(/\s+/g, ' ').trim()
    const pick = (id) => document.querySelector(`[data-testid="${id}"]`)
    const badge = pick('plan-status')
    const validation = pick('plan-validation')
    const motionLabel = clean(document.querySelector('.timeline-dock .timeline-label')?.textContent)
    const stepsMatch = /(\d+)\s*(?:STEPS|步)/i.exec(motionLabel || badge?.textContent || '')
    return {
      state: badge?.getAttribute('data-state') ?? '',
      revision: Number(badge?.getAttribute('data-plan-revision') ?? NaN),
      text: clean(badge?.textContent),
      title: badge?.getAttribute('title') ?? '',
      validated: validation?.getAttribute('data-validated') === 'true',
      validationText: clean(validation?.textContent),
      steps: stepsMatch ? Number(stepsMatch[1]) : 0,
      motionLabel,
      stageSolveText: clean(pick('solve-plan')?.textContent),
      stageSolveDisabled: Boolean(pick('solve-plan')?.disabled),
      inspectorSolveText: clean(pick('solve-ik')?.textContent),
      inspectorSolveDisabled: Boolean(pick('solve-ik')?.disabled),
      feedbackTone: pick('ik-status')?.getAttribute('data-tone') ?? '',
      feedbackText: clean(pick('ik-status')?.textContent),
      runStatus: clean(pick('run-status')?.textContent),
      playDisabled: Boolean(pick('transport-play')?.disabled),
      timelineTime: clean(pick('timeline-time')?.textContent),
    }
  })
}

async function readCounters(page) {
  return page.evaluate(() => {
    const readout = document.querySelector('[data-testid="container-readout-value"]')?.textContent?.trim() ?? ''
    const mirror = document.querySelector('[data-testid="container-count"]')?.textContent?.replace(/\s+/g, ' ').trim() ?? ''
    return {
      readout,
      readoutNumber: Number.parseInt(readout, 10),
      mirror,
      mirrorNumber: Number.parseInt(mirror.replace(/\D+/g, ''), 10),
    }
  })
}

async function readTargetX(page) {
  return page.evaluate(() => {
    const number = document.querySelector('[data-testid="target-x"]')
    const range = document.querySelector('[data-testid="target-x-range"]')
    return {
      value: Number(number?.value),
      raw: number?.value ?? '',
      min: Number(number?.getAttribute('min')),
      max: Number(number?.getAttribute('max')),
      rangeValue: Number(range?.value),
      rangeMin: Number(range?.getAttribute('min')),
      rangeMax: Number(range?.getAttribute('max')),
    }
  })
}

async function readJoints(page) {
  return page.evaluate(() =>
    [...document.querySelectorAll('[data-testid^="joint-"][data-testid$="-number"]')].map((input) => Number(input.value)),
  )
}

async function readSafety(page) {
  return page.evaluate(() => {
    const el = document.querySelector('[data-testid="safety-status"]')
    return {
      kind: el?.getAttribute('data-kind') ?? '',
      text: String(el?.textContent || '').replace(/\s+/g, ' ').trim(),
    }
  })
}

async function readSelectionPosition(page) {
  return page.evaluate(() => {
    const text = document.querySelector('[data-testid="selection-position"]')?.textContent || ''
    const values = [...text.matchAll(/-?\d+(?:\.\d+)?/g)].map((match) => Number(match[0]))
    return values.length >= 3 ? values.slice(0, 3) : null
  })
}

async function readRobot(page) {
  return page.evaluate(() => ({
    rowName: document.querySelector('[data-testid="robot-current-name"]')?.textContent?.trim() ?? '',
    brand: document.querySelector('[data-testid="robot-brand"]')?.textContent?.replace(/\s+/g, ' ').trim() ?? '',
  }))
}

async function waitState(page, state, timeout = 40000) {
  await page.waitForFunction(
    (expected) => document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') === expected,
    state,
    { timeout },
  )
}

async function waitNewReady(page, previousRevision, timeout = 60000) {
  await page.waitForFunction(
    (previous) => {
      const badge = document.querySelector('[data-testid="plan-status"]')
      return (
        badge?.getAttribute('data-state') === 'ready' &&
        Number(badge.getAttribute('data-plan-revision')) > previous
      )
    },
    previousRevision,
    { timeout },
  )
  await sleep(180)
}

async function waitCount(page, expected, timeout = 30000) {
  const started = Date.now()
  while (Date.now() - started < timeout) {
    const counters = await readCounters(page)
    if (counters.readoutNumber === expected && counters.mirrorNumber === expected) return counters
    await sleep(150)
  }
  throw new Error(`等待容器计数 ${expected} 超时；当前 ${JSON.stringify(await readCounters(page))}`)
}

async function waitComplete(page, timeout = 120000) {
  await page.waitForFunction(
    () => /COMPLETE/i.test(document.querySelector('[data-testid="run-status"]')?.textContent || ''),
    null,
    { timeout },
  )
  await sleep(180)
}

/** 在投影点附近用真实鼠标点击探测可命中的对象，避免透明标签 / 箱壁挡住极小工件。 */
async function findObjectPoint(page, projected, expectedName) {
  const offsets = [
    [0, 0], [0, -3], [-2, -2], [2, 2], [-4, -1], [3, -3], [-3, 3], [0, -6], [4, 0], [-5, 1], [1, -5],
  ]
  for (const [dx, dy] of offsets) {
    const point = [projected[0] + dx, projected[1] + dy]
    await page.mouse.click(point[0], point[1])
    await sleep(110)
    const name = await loc(page, 'selection-name').innerText().catch(() => '')
    if (clean(name) === expectedName) return point
  }
  throw new Error(`在 ${projected.join(',')} 附近未能选中「${expectedName}」`)
}

/** 从物体中心真实拖到台面外的世界点；可选中途状态并决定是否松手。 */
async function dragOutside(page, from, to, options) {
  const { release = true, roundTrip = false, probe } = options
  await page.mouse.move(from[0], from[1])
  await page.mouse.down()
  await page.mouse.move(from[0] - 20, from[1] + 2, { steps: 6 })
  await sleep(160)
  await page.mouse.move(to[0], to[1], { steps: 14 })
  await sleep(260)
  if (roundTrip) {
    const indicator = await loc(page, 'drag-delete-indicator').count()
    assert(indicator === 1, '拖出台面后应显示“松开删除”提示')
    // 回到工件原始区域（不跨出边界），提示应消失且对象仍存在。
    await page.mouse.move(from[0], from[1], { steps: 12 })
    await sleep(240)
    assert((await loc(page, 'drag-delete-indicator').count()) === 0, '拖回台面后删除提示应消失')
    await page.mouse.move(to[0], to[1], { steps: 14 })
    await sleep(260)
  }
  if (probe) await probe()
  if (release) {
    await page.mouse.up()
    await sleep(120)
  }
}

/* -------------------------------------------------------------- 走查主体 */
const browser = await launchBrowser()
const { context, page } = await openPage(browser, { viewport: { width: 1440, height: 900 }, deviceScaleFactor: 1 })
currentPage = page
attachDiagnostics(page, report)

try {
  await step('F01 初始场景 ready、两处求解按钮同义、右侧反馈显示轨迹结果', async () => {
    await page.goto(url, { waitUntil: 'networkidle' })
    await waitAppReady(page)
    await sleep(500)

    const plan = await readPlan(page)
    const joints = await readJoints(page)
    const viewport = await page.evaluate(() => ({
      overflow: document.documentElement.scrollWidth - window.innerWidth,
      webgl2: Boolean(document.querySelector('canvas.simulation-canvas')?.getContext('webgl2')),
    }))
    results.initial = { plan, joints, viewport }
    assert(viewport.webgl2, '页面应使用 WebGL2 画布')
    assert(viewport.overflow <= 1, `1440×900 不应有横向溢出，实际 ${viewport.overflow}px`)
    assert(plan.state === 'ready', `初始轨迹状态应为 ready，实际 ${plan.state} · ${plan.title}`)
    assert(plan.validated, '初始轨迹应带生产碰撞校验通过标记')
    assert(plan.steps === 10, `初始轨迹应为 10 步，实际 ${plan.steps}`)
    assert(joints.join(',') === '6,-20,40,0,-45,0', `6R 安全位应为无自交的 [6,-20,40,0,-45,0]，实际 [${joints.join(',')}]`)
    assert(plan.stageSolveText === '求解轨迹', `舞台按钮文字应为“求解轨迹”，实际「${plan.stageSolveText}」`)
    assert(
      plan.inspectorSolveText.includes('求解轨迹') && !/求解位姿|求解并应用|SOLVE IK/i.test(plan.inspectorSolveText),
      `右侧按钮应同义为“求解轨迹”且不再显示手动 IK 文案，实际「${plan.inspectorSolveText}」`,
    )
    assert(!plan.stageSolveDisabled && !plan.inspectorSolveDisabled, 'ready 时两处求解按钮应同时可用')
    assert(plan.feedbackTone === 'success', `右侧反馈 tone 应为 success，实际 ${plan.feedbackTone}`)
    assert(plan.feedbackText.includes('轨迹已求解') && plan.feedbackText.includes('10 步'), `右侧反馈应描述完整轨迹，实际「${plan.feedbackText}」`)
    await saveShot(page, '01-initial-ready-unified-solve.png', '初始 ready：两处按钮均为“求解轨迹”，右侧反馈显示 10 步轨迹与碰撞校验通过')
    assertClean('F01 初始加载')
  })

  await step('F02 修改目标后，右侧按钮与舞台按钮都生成新的 10 步可行轨迹', async () => {
    const field = loc(page, 'target-x')
    await field.fill('0.700')
    await field.press('Tab')
    await sleep(220)
    let plan = await readPlan(page)
    assert(plan.state === 'stale', `修改目标 X 后应进入 stale，实际 ${plan.state}`)
    const staleRevision = plan.revision
    assert(plan.playDisabled, 'stale 时不应允许播放旧轨迹')

    await loc(page, 'solve-ik').click()
    await waitNewReady(page, staleRevision)
    plan = await readPlan(page)
    const targetAfterInspector = await readTargetX(page)
    assert(plan.revision === staleRevision + 1, `点击右侧按钮应只把 revision 增加 1（${staleRevision}→${plan.revision}）`)
    assert(plan.state === 'ready' && plan.validated && plan.steps === 10, `右侧按钮应生成 10 步已校验轨迹，实际 ${plan.state}/${plan.validated}/${plan.steps}`)
    assert(!/手动|MANUAL/i.test(plan.runStatus), `右侧按钮不应切到手动示教，实际运行状态「${plan.runStatus}」`)
    assert(Math.abs(targetAfterInspector.value - 0.7) <= 0.002, `求解后目标 X 应保持 0.700，实际 ${targetAfterInspector.value}`)
    assert(plan.feedbackTone === 'success' && plan.feedbackText.includes('轨迹已求解'), `右侧反馈应更新为轨迹求解成功，实际「${plan.feedbackText}」`)
    results.inspectorSolve = { staleRevision, plan, targetX: targetAfterInspector.value }
    await saveShot(page, '02-inspector-button-solves-trajectory.png', '修改目标 X=0.700 后点击右侧“求解轨迹”：ready/validated/rev+1，完整 10 步轨迹')

    await loc(page, 'solve-plan').click()
    await waitNewReady(page, plan.revision)
    const stagePlan = await readPlan(page)
    assert(stagePlan.revision === plan.revision + 1, '点击舞台按钮应再生成一次轨迹并增加 revision')
    assert(stagePlan.state === 'ready' && stagePlan.validated && stagePlan.steps === 10, '舞台按钮同样应生成 10 步已校验轨迹')
    assert(stagePlan.feedbackTone === 'success', '舞台按钮求解后右侧反馈也应一致显示成功')
    results.stageSolve = { revisionBefore: plan.revision, plan: stagePlan }
    await saveShot(page, '03-stage-button-solves-trajectory.png', '再次点击舞台“求解轨迹”：同一状态机生成新的 ready/validated 轨迹')
    assertClean('F02 统一求解后')
  })

  await step('F03 目标 X 活动范围扩至 [-1.29, 2.93] m，数值输入与滑块都可到达两端冗余区', async () => {
    const range = await readTargetX(page)
    results.xRange = range
    assert(range.min <= -1.2 && range.max >= 2.9, `目标 X 范围应至少覆盖 [-1.2, 2.9]，实际 [${range.min}, ${range.max}]`)
    assert(range.max - range.min >= 4.1, `目标 X 行程应明显扩大（>=4.1 m），实际 ${(range.max - range.min).toFixed(2)} m`)
    assert(range.rangeMin === range.min && range.rangeMax === range.max, '滑块与数值输入的 min/max 必须一致')

    // 用数值输入直接填最大冗余值。
    const field = loc(page, 'target-x')
    await field.fill(String(range.max))
    await field.press('Tab')
    await sleep(220)
    let now = await readTargetX(page)
    assert(Math.abs(now.value - range.max) <= 0.006, `目标 X 应可填到扩展后的最大值 ${range.max}，实际 ${now.value}`)
    let plan = await readPlan(page)
    assert(plan.state === 'stale', '改动目标后应等待手动求解（stale）')
    const staleRevision = plan.revision
    // 用键盘把范围滑块推回最小值，确认 range 控件本身也开放扩展范围。
    await loc(page, 'target-x-range').focus()
    await page.keyboard.press('Home')
    await sleep(220)
    now = await readTargetX(page)
    assert(Math.abs(now.value - range.min) <= 0.006, `滑块应可移动到扩展后的最小值 ${range.min}，实际 ${now.value}`)
    assert(Math.abs(now.rangeValue - range.min) <= 0.006, '滑块自身读数应同步到最小值')
    await saveShot(page, '04-target-x-extended-min.png', `目标 X 扩展范围 [${range.min}, ${range.max}] m；滑块可移到最小值`)

    // 刷新恢复上次求解时的位置状态（F02 最后一次求解时目标 X=0.700），而不是硬编码默认 0.780。
    await loc(page, 'transport-reset').click()
    await waitNewReady(page, staleRevision)
    const after = await readTargetX(page)
    const resetPlan = await readPlan(page)
    assert(Math.abs(after.value - 0.7) <= 0.006, `刷新后目标 X 应回上次求解时的 0.700，而不是默认 0.780，实际 ${after.value}`)
    assert(resetPlan.validated && resetPlan.steps === 10, '刷新后应针对上次求解快照重新生成 10 步已校验轨迹')
    results.xRange.afterReset = { targetX: after.value, plan: resetPlan }
    assertClean('F03 X 范围/刷新后')
  })

  await step('F04 工件与障碍物拖出台面显示删除态，移回取消；松手删除且计数不变，刷新恢复', async () => {
    const rect = await page.locator('canvas.simulation-canvas').boundingBox()
    assert(rect && rect.width > 600 && rect.height > 500, '应取得舞台画布的有效矩形')
    const project = isoProjector(rect)
    const outsideWorld = [-1.6, 0.78, -0.1]
    const outsidePoint = project(outsideWorld)
    assert(outsidePoint[0] > rect.x + 20 && outsidePoint[0] < rect.x + rect.width - 20, '拖拽终点的屏幕位置应位于舞台内')

    // --- 工件 P-01 ---
    const cubePoint = await findObjectPoint(page, project([-0.08, 0.82, -0.34]), '标准立方体')
    let before = await readPlan(page)
    let countersBefore = await readCounters(page)
    await dragOutside(page, cubePoint, outsidePoint, {
      roundTrip: true,
      release: true,
      probe: async () => {
        assert((await loc(page, 'drag-delete-indicator').count()) === 1, '松手前应仍显示删除提示')
        const plan = await readPlan(page)
        assert(plan.state === 'stale', `拖拽中的旧轨迹应清除为 stale，实际 ${plan.state}`)
        assert(plan.revision === before.revision, '拖拽/删除物体不应自动规划或改变 revision')
        assert((await loc(page, 'object-P-01').count()) === 1, '尚未松手时工件应仍在场景中')
        await saveShot(page, '05-drag-workpiece-outside-delete-armed.png', '拖动工件 P-01 越过台面边界且尚未松手：红色“松开鼠标删除该物体”提示可见，旧轨迹 stale')
      },
    })
    await page.waitForFunction(() => !document.querySelector('[data-testid="object-P-01"]'), null, { timeout: 6000 })
    await waitState(page, 'stale', 15000)
    assert((await readCounters(page)).readoutNumber === countersBefore.readoutNumber, '删除工件不应改变容器计数')
    await saveShot(page, '06-workpiece-drag-deleted-stale.png', '松手后 P-01 从场景对象列表消失，轨迹进入 stale 且计数保持不变')
    const afterDeleteRevision = (await readPlan(page)).revision
    assert(afterDeleteRevision === before.revision, '拖出台面松手删除不应隐式求解')
    await loc(page, 'transport-reset').click()
    await waitNewReady(page, afterDeleteRevision)
    assert((await loc(page, 'object-P-01').count()) === 1, '刷新后 P-01 应恢复原位')
    let resetPlan = await readPlan(page)
    assert(resetPlan.validated && resetPlan.steps === 10, '刷新后恢复 10 步已校验轨迹')

    // --- 障碍物 O-01 ---
    const obstaclePoint = await findObjectPoint(page, project([0.36, 0.865, 0.035]), '基准墩')
    before = await readPlan(page)
    countersBefore = await readCounters(page)
    await dragOutside(page, obstaclePoint, outsidePoint, {
      roundTrip: false,
      release: true,
      probe: async () => {
        assert((await loc(page, 'drag-delete-indicator').count()) === 1, '拖动障碍物离开台面同样应显示删除提示')
      },
    })
    await page.waitForFunction(() => !document.querySelector('[data-testid="object-O-01"]'), null, { timeout: 6000 })
    await waitState(page, 'stale', 15000)
    assert((await readCounters(page)).readoutNumber === countersBefore.readoutNumber, '删除障碍物不应改变容器计数')
    await saveShot(page, '07-obstacle-drag-deleted-stale.png', '障碍物 O-01 同样可拖出台面松手删除：对象行消失、stale、计数不变')
    const obstacleDeleteRevision = (await readPlan(page)).revision
    assert(obstacleDeleteRevision === before.revision, '拖出删除障碍物也不应自动规划')
    await loc(page, 'transport-reset').click()
    await waitNewReady(page, obstacleDeleteRevision)
    assert((await loc(page, 'object-O-01').count()) === 1, '刷新后 O-01 应恢复原位')
    assert((await loc(page, 'object-P-01').count()) === 1, '刷新应同时恢复默认工件')
    results.dragDelete = {
      cubePickPoint: cubePoint,
      obstaclePickPoint: obstaclePoint,
      outsideWorld,
      outsidePoint,
      revisionAfterBoth: (await readPlan(page)).revision,
    }
    assertClean('F04 拖出删除/刷新后')
  })

  await step('F05 送达计数累计 1→新增工件求解保持 1→再次送达为 2→刷新回上次求解状态并归零', async () => {
    const homeJoints = await readJoints(page)
    let plan = await readPlan(page)
    assert(plan.state === 'ready' && plan.validated, '计数流程开始前应为 ready/validated')
    await loc(page, 'speed-2').click()
    await sleep(80)
    await loc(page, 'transport-play').click()
    await waitComplete(page)
    const completePlan = await readPlan(page)
    assert(/COMPLETE/i.test(completePlan.runStatus), `2× 首次播放应到 COMPLETE，实际「${completePlan.runStatus}」`)
    const firstCount = await waitCount(page, 1)
    assert((await loc(page, 'object-P-01').count()) === 0, '工件进入容器后应从场景对象列表移除')
    await saveShot(page, '08-first-delivery-count1.png', '首次送达：容器读数与容器牌均为 01，P-01 已送入容器')

    // 引入新工件：等待沉降结束进入 stale。
    await loc(page, 'add-workpiece').click()
    await loc(page, 'catalog-modal').waitFor({ state: 'visible', timeout: 4000 })
    await loc(page, 'catalog-item-cube').click()
    await page.waitForFunction(
      () =>
        document.querySelectorAll('[data-testid^="object-P-"]').length === 1 &&
        document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') === 'stale',
      null,
      { timeout: 40000 },
    )
    await sleep(220)
    const afterAddCount = await readCounters(page)
    const newPiecePosition = await readSelectionPosition(page)
    plan = await readPlan(page)
    assert(afterAddCount.readoutNumber === 1 && afterAddCount.mirrorNumber === 1, `引入新工件后计数应保持 01，实际 ${JSON.stringify(afterAddCount)}`)
    assert((await page.locator('[data-testid^="object-P-"]').count()) === 1, '新增工件应出现在场景对象列表')
    assert(Boolean(newPiecePosition), '新增工件应自动选中并显示世界坐标，供快照比对')
    await saveShot(page, '09-new-workpiece-count-stays1-stale.png', '送入 P-01 后新增工件：沉降结束为 stale，容器计数保持 01')

    // 点击右侧按钮求解新工件：计数保持 1；本次求解会记录新的位置快照（新工件投放点、目标 X=0.700）。
    const addRevision = plan.revision
    await loc(page, 'solve-ik').click()
    await waitNewReady(page, addRevision)
    const solvedAfterAdd = await readPlan(page)
    const countAfterAddSolve = await readCounters(page)
    assert(countAfterAddSolve.readoutNumber === 1 && countAfterAddSolve.mirrorNumber === 1, `点击求解轨迹不得清零计数，实际 ${JSON.stringify(countAfterAddSolve)}`)
    assert(solvedAfterAdd.state === 'ready' && solvedAfterAdd.validated && solvedAfterAdd.steps === 10, '新工件应求解出 10 步已校验轨迹')
    await saveShot(page, '10-new-workpiece-solved-count-stays1.png', '引入新工件后点击“求解轨迹”：ready/validated/10 步，容器计数仍为 01')

    // 再次 2× 播放并等送达：计数为 2。
    await loc(page, 'transport-play').click()
    await waitComplete(page)
    const secondCount = await waitCount(page, 2)
    assert((await page.locator('[data-testid^="object-P-"]').count()) === 0, '新工件送达后应从场景对象列表移除')
    await saveShot(page, '11-second-delivery-count2.png', '新工件送达：容器计数累计为 02，而不是覆盖或清零')

    // 第二次求解之后再做一次未求解的目标修改：刷新必须丢弃它，回到“上次点击求解”时的 0.700。
    const targetFieldForStale = loc(page, 'target-x')
    await targetFieldForStale.fill('0.740')
    await targetFieldForStale.press('Tab')
    await sleep(240)
    const preRefreshPlan = await readPlan(page)
    const preRefreshTarget = await readTargetX(page)
    assert(preRefreshPlan.state === 'stale', `第二次求解后修改目标应进入 stale，实际 ${preRefreshPlan.state}`)
    assert(Math.abs(preRefreshTarget.value - 0.74) <= 0.006, `未求解修改后的目标 X 应为 0.740，实际 ${preRefreshTarget.value}`)

    // 刷新：计数清零，工件/机械臂/目标回“上次点击求解轨迹时”的位置状态（不是默认初始场景）。
    const beforeRefresh = await readPlan(page)
    await loc(page, 'transport-reset').click()
    await sleep(120)
    const immediateCount = await readCounters(page)
    assert(immediateCount.readoutNumber === 0 && immediateCount.mirrorNumber === 0, `点击刷新后容器计数应立即清零，实际 ${JSON.stringify(immediateCount)}`)
    await waitNewReady(page, beforeRefresh.revision)
    const refreshedPlan = await readPlan(page)
    const refreshedCount = await readCounters(page)
    const refreshedJoints = await readJoints(page)
    const restoredTarget = await readTargetX(page)
    await loc(page, 'object-P-01').click()
    await sleep(160)
    const restoredPiecePosition = await readSelectionPosition(page)
    assert(refreshedCount.readoutNumber === 0 && refreshedCount.mirrorNumber === 0, '刷新完成后容器计数应保持 00')
    assert((await page.locator('[data-testid^="object-P-"]').count()) === 1, '刷新应恢复上次求解快照中的工件（送达后重新出现）')
    assert((await loc(page, 'object-P-01').count()) === 1, '刷新后上次求解时存在的工件应恢复')
    assert((await loc(page, 'object-O-01').count()) === 1, '刷新后原始障碍物 O-01 应恢复')
    assert(refreshedJoints.join(',') === homeJoints.join(','), `刷新后机械臂关节应回上次求解时的关节角 [${homeJoints.join(',')}]，实际 [${refreshedJoints.join(',')}]`)
    assert(Math.abs(restoredTarget.value - 0.7) <= 0.006, `刷新后目标 X 应回上次求解时的 0.700，而不是默认 0.780 或未求解的 0.740，实际 ${restoredTarget.value}`)
    assert(
      restoredPiecePosition &&
        newPiecePosition &&
        restoredPiecePosition.every((value, index) => Math.abs(value - newPiecePosition[index]) <= 0.002),
      `刷新后工件应回上次求解时的投放点 [${newPiecePosition?.join(', ')}]，而不是默认料箱 [-0.080, 0.806, -0.340]；实际 [${restoredPiecePosition?.join(', ')}]`,
    )
    assert(
      restoredPiecePosition !== null && Math.abs(restoredPiecePosition[0] - -0.08) > 0.01,
      '刷新后的工件位置不应是硬编码默认料箱位置，应来自上次求解快照',
    )
    assert(refreshedPlan.state === 'ready' && refreshedPlan.validated && refreshedPlan.steps === 10, '刷新后应重新 ready、10 步、碰撞校验通过')
    assert(refreshedPlan.revision > beforeRefresh.revision, '刷新应重新生成轨迹并增加 revision')
    await saveShot(page, '12-refresh-last-solve-state-count0-ready.png', '刷新：计数 00，P-01 回上次求解时的投放点、目标回 0.700（丢弃未求解的 0.740）、机械臂回求解时关节角，轨迹重新 ready')
    results.counting = {
      firstCount,
      countAfterAdd: afterAddCount,
      countAfterAddSolve: countAfterAddSolve,
      secondCount,
      newPiecePosition,
      preRefreshTarget: preRefreshTarget.value,
      preRefreshState: preRefreshPlan.state,
      refreshedCount,
      homeJoints,
      refreshedJoints,
      restoredPiecePosition,
      restoredTargetX: restoredTarget.value,
      plan: refreshedPlan,
    }
    assertClean('F05 计数/刷新后')
  })

  await step('F06 四套机械臂在各自安全位求解刷新后的求解快照场景，均生成 10 步且碰撞校验通过', async () => {
    const robotIds = ['axis-3r', 'axis-6r', 'axis-6rw', 'axis-7r']
    const expectedJointCounts = { 'axis-3r': 3, 'axis-6r': 6, 'axis-6rw': 6, 'axis-7r': 7 }
    const expectedHome = {
      'axis-3r': [0, -15, 20],
      'axis-6r': [6, -20, 40, 0, -45, 0],
      'axis-6rw': [6, -20, 40, 0, -45, 0],
      'axis-7r': [6, -20, 45, 10, 0, -45, 0],
    }
    results.robots = {}
    for (const id of robotIds) {
      await loc(page, 'object-robot').click()
      await loc(page, 'robot-picker').waitFor({ state: 'visible', timeout: 4000 })
      await loc(page, `robot-option-${id}`).click()
      await loc(page, 'robot-picker').waitFor({ state: 'hidden', timeout: 4000 })
      await waitState(page, 'stale', 15000)
      const joints = await readJoints(page)
      const targetRobot = await readRobot(page)
      assert(joints.length === expectedJointCounts[id], `${id} 应显示 ${expectedJointCounts[id]} 个主动关节，实际 ${joints.length}`)
      assert(joints.join(',') === expectedHome[id].join(','), `${id} 切换后应在无自交安全位 [${expectedHome[id].join(',')}]，实际 [${joints.join(',')}]`)
      const stalePlan = await readPlan(page)
      const before = stalePlan.revision
      await loc(page, 'solve-plan').click()
      await waitNewReady(page, before)
      const solved = await readPlan(page)
      const robotNow = await readRobot(page)
      assert(solved.state === 'ready' && solved.validated, `${id} 求解快照场景应求解 ready/validated，实际 ${solved.state}/${solved.validated} · ${solved.title}`)
      assert(solved.steps === 10, `${id} 应生成 10 步抓取—放置轨迹，实际 ${solved.steps}`)
      assert(solved.feedbackTone === 'success', `${id} 求解后右侧反馈应为成功`)
      results.robots[id] = { joints, robot: robotNow, plan: solved }
      await saveShot(page, `13-robot-${id}-solved.png`, `${robotNow.rowName} 在其无自交安全位下求解刷新后的求解快照场景：10 步 ready，生产碰撞校验通过`)
    }
    assertClean('F06 四臂切换/求解后')
  })

  await step('F07 手动点动相邻连杆自碰撞：6R 肘部 130° 被阻断且角度回写，105° 边界内可动；3R 小臂折向夹爪被阻断', async () => {
    const checked = loc(page, 'safety-status').and(page.locator('[data-checking="false"]'))
    // --- 6R：J3 40°(安全) → 130°(超过相邻连杆折叠上限) 应被防护阻断 ---
    await loc(page, 'object-robot').click()
    await loc(page, 'robot-picker').waitFor({ state: 'visible', timeout: 4000 })
    await loc(page, 'robot-option-axis-6r').click()
    await loc(page, 'robot-picker').waitFor({ state: 'hidden', timeout: 4000 })
    await waitState(page, 'stale', 15000)
    let joints = await readJoints(page)
    assert(joints.join(',') === '6,-20,40,0,-45,0', `切换到 6R 应在其安全位 [6,-20,40,0,-45,0]，实际 [${joints.join(',')}]`)
    const j3Six = loc(page, 'joint-J3-number')
    await j3Six.fill('130')
    await j3Six.blur()
    await checked.waitFor({ timeout: 45000 })
    let safety = await readSafety(page)
    assert(safety.kind === 'blocked', `6R J3=130° 应进入防护阻断，实际 ${JSON.stringify(safety)}`)
    assert(safety.text.includes('forearm'), `阻断提示应定位到小臂（upperArm×forearm），实际「${safety.text}」`)
    joints = await readJoints(page)
    assert(joints[2] === 40, `被阻断后 J3 应回写为 40°，实际 ${joints[2]}°`)
    assert((await readPlan(page)).state === 'stale', '手点动被阻断后不应隐式求解')
    await saveShot(page, '14-manual-jog-blocked-6r-elbow-130.png', '手动把 6R 的 J3 输入为 130°：上臂×小臂自碰撞被阻断，关节角回写 40°，防护徽标显示 forearm')

    await j3Six.fill('105')
    await j3Six.blur()
    await checked.waitFor({ timeout: 45000 })
    joints = await readJoints(page)
    assert(joints[2] === 105, `J3=105° 在相邻折叠边界内应被接受，实际 ${joints[2]}°`)
    safety = await readSafety(page)
    assert(safety.kind === 'normal', `边界内点动后防护状态应恢复正常，实际 ${JSON.stringify(safety)}`)
    await saveShot(page, '15-manual-jog-accepted-6r-elbow-105.png', '手动把 6R 的 J3 调到 105°：处于安全折叠范围内，点动被接受且防护恢复正常')

    // --- 3R：J3 20°(安全) → 60° 时小臂进入夹爪包络，应被阻断 ---
    await loc(page, 'object-robot').click()
    await loc(page, 'robot-picker').waitFor({ state: 'visible', timeout: 4000 })
    await loc(page, 'robot-option-axis-3r').click()
    await loc(page, 'robot-picker').waitFor({ state: 'hidden', timeout: 4000 })
    await waitState(page, 'stale', 15000)
    joints = await readJoints(page)
    assert(joints.join(',') === '0,-15,20', `切换到 3R 应在其无自交安全位 [0,-15,20]，实际 [${joints.join(',')}]`)
    const j3Three = loc(page, 'joint-J3-number')
    await j3Three.fill('60')
    await j3Three.blur()
    await checked.waitFor({ timeout: 45000 })
    safety = await readSafety(page)
    assert(safety.kind === 'blocked', `3R J3=60° 应因小臂折向夹爪进入防护阻断，实际 ${JSON.stringify(safety)}`)
    assert(safety.text.includes('gripper'), `3R 阻断提示应定位到夹爪（forearm×gripper），实际「${safety.text}」`)
    joints = await readJoints(page)
    assert(joints[2] === 20, `3R 被阻断后 J3 应回写为 20°，实际 ${joints[2]}°`)
    results.manualSelfCollision = { sixAxis: { blockedAt: 130, acceptedAt: 105 }, threeAxis: { blockedAt: 60 } }
    await saveShot(page, '16-manual-jog-blocked-3r-forearm-gripper.png', '3R 手动把 J3 输入为 60°：小臂折向夹爪包络的自碰撞被阻断，J3 回写 20°')
    assertClean('F07 手动点动自碰撞防护')
  })
} catch {
  // 失败明细已记录在 report.failures，继续到 finally 落盘并返回非零。
} finally {
  await context.close().catch(() => {})
  await browser.close().catch(() => {})
  await saveReport(report, jsonPath)
  console.log(`\n${report.ok ? 'PASS' : 'FAIL'}  steps=${report.steps.filter((s) => s.ok).length}/${report.steps.length} assertions=${report.assertions.filter((a) => a.passed).length}/${report.assertions.length} screenshots=${report.screenshots.length}`)
  console.log(`report: ${jsonPath}`)
  if (!report.ok) {
    for (const failure of report.failures) console.error(`- ${failure.step}: ${failure.message}`)
    if (report.pageErrors.length || report.console.length || report.httpErrors.length) {
      console.error('diagnostics:', JSON.stringify({ pageErrors: report.pageErrors, console: report.console, httpErrors: report.httpErrors }))
    }
  }
}

process.exitCode = report.ok ? 0 : 1
