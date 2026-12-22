/**
 * SeekDelta 本轮反馈增量 · 真实 Edge 无头 WebGL2 浏览器走查
 *
 * 运行：npm run test:feedback   （或 node scripts/browser-feedback.mjs）
 * 环境变量：APP_URL（默认 http://127.0.0.1:5690/）、FEEDBACK_OUT、FEEDBACK_RESULT
 * 输出：test-results/feedback/browser-feedback.json + 同目录截图
 *
 * 覆盖 docs/本轮增量设计与分工.md 第 1/4 节 R1–R7：
 *   - 初始加载 ready、WebGL2、无横向溢出、桌面 1440×900 截图、无 pageerror/console.error/HTTP 失败
 *   - 坐标轴移除（toggle-axes 不存在、舞台/场景无 BASE FRAME、源码无 buildAxes/axisLabels、截图）
 *   - 目标两主题按明暗分别取金色（blueprint #F7DD4E/#DFBB57、paper #FFC853/#CEBD73）+ 金色菱形/细杆/环像素校验
 *   - 阴影：ISO 静态连续帧稳定、真实拖动传送带（期间多帧 + 前后无拖影）、TOP 视旧阴影带清除/跟随 + 静态稳定
 *   - 舞台左键选中（不改 plan）、右键菜单（旋转/删除、Esc、外部点击、空白回退、右键拖拽平移不弹菜单）
 *   - 工件/障碍物：滚轮绕 Y 15°、←/→ 绕 Z 90°、↑/↓ 绕 X 90°；每次变更 stale（rev 不变）→ solve-plan ready（rev+1, validated）
 *   - 传送带：↑ 忽略、←×4 四向循环回原朝向、→/←、滚轮 90°、每次 stale → solve；舞台右键菜单仅旋转、无删除
 *   - 手动求解：目标字段修改后 >1s 仍 stale，播放/复位不隐式求解；solve-plan → ready/validated/rev+1；2x 播放到 COMPLETE
 *   - 右键菜单旋转/删除：对象行消失、stale、再求解
 *   - 主题/双语切换、移动端 390×844（无溢出、舞台/求解按钮可见可用）
 *
 * 说明：
 * - 业务断言全部基于真实 DOM 读数 / 真实指针键盘 / 真实 running 状态；像素探针只用于阴影/目标造型等视觉断言，
 *   区域集中在文件顶部常量，由相机投影 + 实际截图校准（不放宽业务断言）。
 * - 复用 scripts/lib/walkthrough-kit.mjs 的启动/页面/截图/像素工具，不修改该文件与任何业务源码。
 * - 相机投影按 src/rendering/WorkcellScene.ts 的 CAMERA_PRESETS 公式复算（只读源码常量），与真实渲染一致。
 */
import path from 'node:path'
import { readFileSync } from 'node:fs'
import { mkdir } from 'node:fs/promises'
import { PerspectiveCamera, Vector3 } from 'three'
import {
  ROOT,
  DEFAULT_APP_URL,
  VIEWPORT,
  launchBrowser,
  openPage,
  createReport,
  attachDiagnostics,
  saveReport,
  sleep,
  loc,
  exists,
  waitAppReady,
  readTargetFields,
  targetFieldTestId,
  capturePng,
  saveCapture,
  imageColorStats,
  cropToFile,
  readCanvasRect,
  readSelection,
} from './lib/walkthrough-kit.mjs'

const url = DEFAULT_APP_URL
const outDir = path.resolve(ROOT, process.env.FEEDBACK_OUT || 'test-results/feedback')
const jsonPath = path.resolve(ROOT, process.env.FEEDBACK_RESULT || 'test-results/feedback/browser-feedback.json')
await mkdir(outDir, { recursive: true })

const report = createReport({ name: 'browser-feedback', url, outDir, jsonPath })
report.environment.appUrl = url
report.notes.push(
  '像素探针区域为 1440×900 / DPR=1（移动端 390×844）截图坐标；由相机投影与实测截图校准。',
  '目标像素统计使用各主题 --scene-target（blueprint #F7DD4E、paper #FFC853）与 --scene-target-dim（#DFBB57 / #CEBD73）实际计算色；区域避开 O-01 黄黑警示条。',
  '阴影探针：ISO 拖动传送带（+Z 约 0.16 m，经拖动阈值后按读数为准）静态帧差与前后/期间区域差；TOP 视检测旧阴影带变亮与静态稳定。',
  'Inspector 末端位姿面板的 BASE FRAME 是坐标系徽标（DOM 文案），非 3D 坐标轴；坐标轴移除断言以舞台 DOM/源码/截图为准。',
)

// ---------------------------------------------------------------------------
// 断言 / 步骤 / 读数工具
// ---------------------------------------------------------------------------
const results = {}

function assert(condition, message, details) {
  report.assertions.push({ message, passed: Boolean(condition), ...(details !== undefined ? { details } : {}) })
  if (!condition) {
    const error = new Error(message)
    error.details = details ?? null
    throw error
  }
}

function near(actual, expected, tolerance, label) {
  assert(
    Number.isFinite(actual) && Math.abs(actual - expected) <= tolerance,
    `${label}：期望 ${expected} ±${tolerance}，实际 ${actual}`,
  )
}

function angleDelta(next, previous) {
  return ((((next - previous + 180) % 360) + 360) % 360) - 180
}

function mod360(value) {
  return ((value % 360) + 360) % 360
}

let currentPage = null
let stepSeq = 0

async function step(name, fn, options = {}) {
  stepSeq += 1
  const started = Date.now()
  try {
    await fn()
    report.steps.push({ name, ok: true, ms: Date.now() - started })
    console.log(`PASS  ${name} (${Date.now() - started} ms)`)
    return true
  } catch (error) {
    const message = String(error?.message || error)
    report.steps.push({ name, ok: false, ms: Date.now() - started, error: String(error?.stack || error) })
    report.failures.push({ step: name, message, details: error?.details ?? null })
    console.error(`FAIL  ${name}: ${message}`)
    try {
      const page = options.page || currentPage
      if (page && !page.isClosed()) {
        const png = await capturePng(page)
        await saveCapture(report, `FAIL-${String(stepSeq).padStart(2, '0')}.png`, png, `失败现场：${name}`)
      }
    } catch {
      /* 失败截图自身失败不覆盖原始失败 */
    }
    return false
  }
}

function diag() {
  return { pageErrors: [...report.pageErrors], consoleErrors: [...report.console], httpErrors: [...report.httpErrors] }
}

function assertClean(tag) {
  assert(report.pageErrors.length === 0, `${tag}：不应有未捕获 pageerror，实际 ${JSON.stringify(report.pageErrors)}`)
  assert(report.console.length === 0, `${tag}：应用 console.error 应为 0，实际 ${JSON.stringify(report.console)}`)
  assert(report.httpErrors.length === 0, `${tag}：不应有 HTTP/资源失败，实际 ${JSON.stringify(report.httpErrors)}`)
}

// ---------------------------------------------------------------------------
// 相机投影（只读 WorkcellScene.ts 常量复算 CAMERA_PRESETS，不修改业务源码）
// ---------------------------------------------------------------------------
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
    frontBase: num(/const frontDistance = ([\d.]+)/, 4.7),
    topBase: num(/const topBase = width <= 2 \? ([\d.]+)/, 4.5),
    iso: {
      target: triple(/const ISO_TARGET: Vec3 = \[([^\]]+)\]/, [0.1, 1.0, 0.04]),
      direction: triple(/const ISO_DIRECTION: Vec3 = normalizeDirection\(\[([^\]]+)\]\)/, [1.85, 1.22, 4.21]),
    },
    top: {
      target: triple(/const TOP_TARGET: Vec3 = \[([^\]]+)\]/, [0.22, 0.82, 0]),
      direction: triple(/const TOP_DIRECTION: Vec3 = normalizeDirection\(\[([^\]]+)\]\)/, [0, 0.9917, 0.1289]),
    },
  }
}

const PROJECTION = loadProjectionConfig()

function cameraFor(view, aspect, workbenchWidth = 1.5) {
  const cfg = view === 'top' ? PROJECTION.top : PROJECTION.iso
  const raw = cfg.direction
  const length = Math.hypot(...raw) || 1
  const direction = raw.map((value) => value / length)
  const width = Math.min(4, Math.max(1.5, workbenchWidth))
  const extraWidth = Math.max(0, width - 1.5)
  const narrow = Math.max(0, 1.2 - aspect)
  let distance
  if (view === 'top') {
    distance = PROJECTION.topBase + Math.max(0, 1.08 - aspect) * 3
  } else {
    distance = PROJECTION.isoBase + extraWidth * 0.78 + narrow * extraWidth * 1.6
  }
  return {
    fov: PROJECTION.fov,
    target: cfg.target,
    position: cfg.target.map((value, index) => value + direction[index] * distance),
  }
}

function makeProjector(rect, view = 'iso', workbenchWidth = 1.5) {
  const aspect = rect.width / rect.height
  const config = cameraFor(view, aspect, workbenchWidth)
  const camera = new PerspectiveCamera(config.fov, aspect, 0.05, 60)
  camera.position.set(...config.position)
  camera.lookAt(...config.target)
  if (view === 'top') camera.up.set(0, 0, -1)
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

// ---------------------------------------------------------------------------
// Plan 读数 / 监视器 / stale / solve
// ---------------------------------------------------------------------------
async function readPlan(page) {
  return page.evaluate(() => {
    const clean = (value) => String(value || '').replace(/\s+/g, ' ').trim()
    const pick = (id) => document.querySelector(`[data-testid="${id}"]`)
    const badge = pick('plan-status')
    const validation = pick('plan-validation')
    const solve = pick('solve-plan')
    const trajectory = pick('toggle-trajectory')
    const solveRect = solve?.getBoundingClientRect()
    return {
      state: badge?.getAttribute('data-state') ?? '',
      revision: Number(badge?.getAttribute('data-plan-revision') ?? NaN),
      revisionAttr: badge?.getAttribute('data-plan-revision') ?? null,
      text: clean(badge?.textContent),
      title: badge?.getAttribute('title') ?? '',
      validated: validation ? validation.getAttribute('data-validated') === 'true' : null,
      validationRaw: validation?.getAttribute('data-validated') ?? null,
      validationText: clean(validation?.textContent),
      solve: solve
        ? {
            disabled: Boolean(solve.disabled),
            visible: Boolean(solveRect && solveRect.width > 0 && solveRect.height > 0),
            text: clean(solve.textContent),
            rect: solveRect
              ? { x: Math.round(solveRect.x), y: Math.round(solveRect.y), w: Math.round(solveRect.width), h: Math.round(solveRect.height) }
              : null,
          }
        : null,
      hudStep: clean(pick('hud-step')?.textContent),
      nowPlaying: clean(pick('now-playing')?.textContent),
      timelineTime: clean(pick('timeline-time')?.textContent),
      motionLabel: clean(document.querySelector('.timeline-dock .timeline-label')?.textContent),
      runStatus: clean(pick('run-status')?.textContent),
      playDisabled: pick('transport-play') ? Boolean(pick('transport-play').disabled) : null,
      trajectoryPressed: trajectory?.getAttribute('aria-pressed') ?? null,
      selectionName: clean(pick('selection-name')?.textContent),
    }
  })
}

function staleEvidence(snapshot) {
  const fallbackNow = /等待有效轨迹|Awaiting a valid plan/i.test(snapshot.nowPlaying)
  const zeroSteps = /\/\s*0\s+STEPS|0\s+steps/i.test(snapshot.motionLabel) || /0 STEPS/i.test(snapshot.motionLabel)
  const zeroTime = /00:00\.00\s*\/\s*00:00\.00/.test(snapshot.timelineTime)
  const staleHeading = /尚无有效轨迹|NO TRAJECTORY/i.test(snapshot.hudStep)
  return { fallbackNow, zeroSteps, zeroTime, staleHeading }
}

async function waitStaleStable(page, label, options = {}) {
  const { stableMs = 650, timeout = 25000 } = options
  const started = Date.now()
  let staleSince = null
  let last = null
  while (Date.now() - started < timeout) {
    last = await readPlan(page)
    if (last.state === 'stale') {
      if (staleSince === null) staleSince = Date.now()
      if (Date.now() - staleSince >= stableMs) return last
    } else {
      staleSince = null
      if (last.state === 'planning') {
        throw new Error(`${label}：场景变更后不应自动进入 planning（发生自动规划）；实际 ${last.state} · ${last.text}`)
      }
      if (last.state === 'ready') {
        throw new Error(`${label}：场景变更后不应自动回到 ready（发生自动规划）；实际 ready · ${last.text}`)
      }
      if (last.state === 'error') {
        throw new Error(`${label}：场景变更后不应进入 error；实际 ${last.title || last.text}`)
      }
    }
    await sleep(60)
  }
  throw new Error(`${label}：等待 stale 稳定超时 ${timeout}ms，最后状态 ${JSON.stringify(last)}`)
}

async function planMonitorStart(page) {
  await page.evaluate(() => {
    const clean = (value) => String(value || '').replace(/\s+/g, ' ').trim()
    const snapshot = () => {
      const badge = document.querySelector('[data-testid="plan-status"]')
      const validation = document.querySelector('[data-testid="plan-validation"]')
      return {
        state: badge?.getAttribute('data-state') ?? '',
        revision: Number(badge?.getAttribute('data-plan-revision') ?? NaN),
        validated: validation?.getAttribute('data-validated') ?? null,
        text: clean(badge?.textContent),
        t: Math.round(performance.now()),
      }
    }
    const log = []
    const record = () => {
      const snap = snapshot()
      const last = log[log.length - 1]
      if (!last || last.state !== snap.state || last.revision !== snap.revision || last.validated !== snap.validated) log.push(snap)
    }
    record()
    window.__fbPlanLog = log
    window.__fbPlanObs?.disconnect()
    const badge = document.querySelector('[data-testid="plan-status"]')
    const observer = new MutationObserver(record)
    if (badge) {
      observer.observe(badge, {
        attributes: true,
        attributeFilter: ['data-state', 'data-plan-revision'],
        childList: true,
        subtree: true,
        characterData: true,
      })
      if (badge.parentElement) observer.observe(badge.parentElement, { childList: true })
    }
    window.__fbPlanObs = observer
  })
}

async function planMonitorStop(page) {
  return page.evaluate(() => {
    window.__fbPlanObs?.disconnect()
    window.__fbPlanObs = null
    return window.__fbPlanLog ?? []
  })
}

function assertNoAutoReplan(log, revisionBefore, label, options = {}) {
  const { expectSettling = false } = options
  const states = log.map((entry) => entry.state)
  assert(
    !states.includes('planning'),
    `${label}：场景变更后不应自动进入 planning；状态序列 ${states.join('→') || '(空)'}`,
    log,
  )
  assert(
    log.every((entry) => entry.revision === revisionBefore),
    `${label}：场景变更后 planRevision 不应变化（期望 ${revisionBefore}）；状态/版本序列 ${log.map((e) => `${e.state}@${e.revision}`).join('→')}`,
    log,
  )
  assert(states.includes('stale'), `${label}：变更后应观察到 stale；状态序列 ${states.join('→') || '(空)'}`, log)
  if (expectSettling) {
    assert(states.includes('settling'), `${label}：旋转后应进入 settling 物理沉降；状态序列 ${states.join('→') || '(空)'}`, log)
  }
}

/** 点击 stage「求解轨迹」并等待 ready；要求 revision 恰好 +1 且 validated=true。 */
async function solveAndWait(page, revisionBefore, label, options = {}) {
  const { timeout = 90000 } = options
  const before = await readPlan(page)
  assert(before.state === 'stale', `${label}：点击 solve-plan 前应处于 stale，实际 ${before.state} · ${before.text}`)
  assert(before.revision === revisionBefore, `${label}：点击 solve-plan 前 revision 应保持 ${revisionBefore}，实际 ${before.revision}`)
  const button = loc(page, 'solve-plan')
  await button.waitFor({ state: 'visible', timeout: 4000 })
  assert(!(await button.isDisabled()), `${label}：stale 时 solve-plan 应可点击（disabled=false）`)
  await button.click()
  const started = Date.now()
  let last = before
  let sawPlanning = false
  while (Date.now() - started < timeout) {
    last = await readPlan(page)
    if (last.state === 'planning') sawPlanning = true
    if (last.state === 'ready' && last.revision === revisionBefore + 1) break
    if ((last.state === 'error' || last.state === 'stale') && last.revision > revisionBefore) break
    await sleep(70)
  }
  assert(
    last.state === 'ready',
    `${label}：点击 solve-plan 后应 ready，实际 ${last.state}（${last.title || last.text || '无详情'}）`,
    last,
  )
  assert(
    last.revision === revisionBefore + 1,
    `${label}：solve-plan 成功后 planRevision 应 +1（${revisionBefore} → ${revisionBefore + 1}），实际 ${last.revision}`,
    last,
  )
  assert(last.validated === true, `${label}：ready 时 plan-validation[data-validated] 应为 true，实际 ${JSON.stringify(last.validationRaw)}`, last)
  assert(last.solve?.disabled === false, `${label}：ready 后 solve-plan 应恢复可点击`, last)
  assert(!/尚无有效轨迹|NO TRAJECTORY/i.test(last.hudStep), `${label}：ready 后 hud-step 不应仍是“尚无有效轨迹”，实际「${last.hudStep}」`, last)
  results.solveTimings = { ...(results.solveTimings || {}), [label]: { ms: Date.now() - started, sawPlanning, revision: last.revision } }
  return last
}

// ---------------------------------------------------------------------------
// 朝向读数 / 单次旋转采样（120 ms 防抖窗口）
// ---------------------------------------------------------------------------
async function readOrientation(page) {
  return page.evaluate(() => {
    const node = document.querySelector('[data-testid="selection-orientation"]')
    if (!node) return null
    const text = (node.textContent || '').replace(/\s+/g, ' ')
    const pick = (key) => {
      const match = new RegExp(`${key}\\s*(-?\\d+(?:\\.\\d+)?)`).exec(text)
      return match ? Number(match[1]) : null
    }
    return {
      text,
      rx: pick('RX'),
      ry: pick('RY'),
      rz: pick('RZ'),
      dataRy: node.getAttribute('data-ry'),
      dataConveyorYaw: node.getAttribute('data-conveyor-yaw'),
      target: node.getAttribute('data-target'),
    }
  })
}

async function pressKeyQuick(page, key, options = {}) {
  const { holdMs = 28, modifiers = [] } = options
  for (const modifier of modifiers) await page.keyboard.down(modifier)
  await page.keyboard.down(key)
  await sleep(holdMs)
  await page.keyboard.up(key)
  for (const modifier of modifiers.slice().reverse()) await page.keyboard.up(modifier)
}

/**
 * 验证“一次点按 = 90° / 滚轮一步 = 15°（或传送带 90°）”。
 *
 * 不依赖 wall-clock 120 ms 窗口：SwiftShader 下鼠标滚轮/键盘事件往返 + Vue 刷新 + 渲染可能 >
 * 118 ms（run-01 实测），因此改为 8 ms 间隔采样「plan-status 状态 + selection-orientation」，
 * 取“plan 首次离开 ready”的采样点作为指令生效时刻（与旋转同一 Vue flush 更新，
 * 早于 120 ms 防抖后的物理沉降），断言该时刻朝向恰为 ±90° / ±15°。
 */
async function sampleOrientationChange(page, action, options) {
  const { axis, expectedAbs, expectedSign = null, tolerance = 1.0, label } = options
  const baseline = await readOrientation(page)
  assert(baseline && Number.isFinite(baseline[axis]), `${label}：应显示选中对象 RX/RY/RZ 朝向读数，实际 ${JSON.stringify(baseline)}`)
  await page.evaluate(() => {
    const samples = []
    window.__fbOrientationSamples = samples
    const read = () => {
      const node = document.querySelector('[data-testid="selection-orientation"]')
      const badge = document.querySelector('[data-testid="plan-status"]')
      if (!node) return null
      const text = (node.textContent || '').replace(/\s+/g, ' ')
      const pick = (key) => {
        const match = new RegExp(`${key}\\s*(-?\\d+(?:\\.\\d+)?)`).exec(text)
        return match ? Number(match[1]) : null
      }
      return { rx: pick('RX'), ry: pick('RY'), rz: pick('RZ'), dataRy: node.getAttribute('data-ry'), yawData: node.getAttribute('data-conveyor-yaw'), state: badge?.getAttribute('data-state') ?? '' }
    }
    window.__fbOrientationTimer = setInterval(() => {
      const sample = read()
      if (sample) samples.push({ t: performance.now(), ...sample })
    }, 8)
  })
  await sleep(72)
  const t0 = await page.evaluate(() => performance.now())
  await action()
  await page
    .waitForFunction(() => (window.__fbOrientationSamples || []).some((sample) => sample.state && sample.state !== 'ready'), null, { timeout: 4000 })
    .catch(() => {})
  await sleep(90)
  const samples = await page.evaluate(() => {
    clearInterval(window.__fbOrientationTimer)
    return window.__fbOrientationSamples ?? []
  })
  const beforeT0 = samples.filter((sample) => sample.t < t0 && Number.isFinite(sample[axis]))
  const baseSample = beforeT0[beforeT0.length - 1] ?? samples[0] ?? null
  const baseValue = baseSample && Number.isFinite(baseSample[axis]) ? baseSample[axis] : baseline[axis]
  const afterSamples = samples.filter((sample) => sample.t >= t0)
  const nonReady = afterSamples.filter((sample) => sample.state && sample.state !== 'ready')
  let firstChanged = nonReady[0] ?? null
  if (!firstChanged) {
    firstChanged = afterSamples.find((sample) => Math.abs(angleDelta(sample[axis], baseValue)) >= Math.min(6, expectedAbs * 0.5)) ?? null
  }
  assert(
    firstChanged,
    `${label}：动作后未观察到 plan 离开 ready / ${axis.toUpperCase()} 朝向变化；采样 ${samples.length} 个（after=${afterSamples.length}），baseline ${JSON.stringify(baseline)}`,
    { baseline, samples: samples.slice(0, 40) },
  )
  const delta = angleDelta(firstChanged[axis], baseValue)
  const latency = Math.round(firstChanged.t - t0)
  assert(
    Math.abs(Math.abs(delta) - expectedAbs) <= tolerance,
    `${label}：指令生效时（首个非 ready 采样，${latency} ms）应旋转 ${expectedAbs}°，实际 ${delta.toFixed(2)}°（容差 ±${tolerance}°）`,
    { baseline, baseSample, firstChanged, latency, samples: samples.slice(0, 40) },
  )
  if (expectedSign !== null) {
    assert(
      Math.sign(delta) === expectedSign,
      `${label}：旋转方向应为 ${expectedSign > 0 ? '+' : '-'}${expectedAbs}°，实际 ${delta.toFixed(2)}°`,
      { firstChanged },
    )
  }
  return { baseline, baseSample, delta: Number(delta.toFixed(2)), latency, firstState: firstChanged.state, sampleCount: samples.length, firstChanged }
}

/** 旋转按键：采样即时应答 → 等待 stale 稳定 → 结束 plan 监视并断言无自动规划。 */
async function rotateWithKey(page, key, options) {
  const { axis, expectedDelta, label, settleStableMs = 650 } = options
  const before = await readPlan(page)
  assert(before.state === 'ready', `${label}：按键前应 ready，实际 ${before.state}`)
  await planMonitorStart(page)
  const immediate = await sampleOrientationChange(page, () => pressKeyQuick(page, key), {
    axis,
    expectedAbs: Math.abs(expectedDelta),
    expectedSign: Math.sign(expectedDelta),
    tolerance: 1.0,
    label,
  })
  const stale = await waitStaleStable(page, label, { stableMs: settleStableMs, timeout: 30000 })
  const log = await planMonitorStop(page)
  assertNoAutoReplan(log, before.revision, label, { expectSettling: true })
  const evidence = staleEvidence(stale)
  assert(
    stale.state === 'stale' && stale.revision === before.revision,
    `${label}：沉降后应 stale 且 revision 不变，实际 ${stale.state}@${stale.revision}`,
    stale,
  )
  assert(evidence.fallbackNow, `${label}：stale 时旧轨迹应清除（now-playing 应显示等待有效轨迹），实际「${stale.nowPlaying}」`, stale)
  assert(evidence.zeroSteps, `${label}：stale 时时间轴应为 0 步（旧轨迹清除），实际「${stale.motionLabel}」`, stale)
  assert(evidence.staleHeading, `${label}：stale 时 hud-step 应显示尚无有效轨迹，实际「${stale.hudStep}」`, stale)
  const settled = await readOrientation(page)
  results.rotations = results.rotations || {}
  results.rotations[label] = {
    before: before.revision,
    axis,
    immediateDelta: immediate.delta,
    latencyMs: immediate.latency,
    firstState: immediate.firstState,
    sampleCount: immediate.sampleCount,
    settled,
    states: log.map((entry) => entry.state),
  }
  return { before, stale, log, settled, immediate, evidence }
}

function assertSettledAxis(settled, axis, expected, tolerance, label) {
  assert(settled && Number.isFinite(settled[axis]), `${label}：应能读取沉降后的 ${axis.toUpperCase()} 读数，实际 ${JSON.stringify(settled)}`)
  const delta = angleDelta(settled[axis], expected)
  assert(
    Math.abs(delta) <= tolerance,
    `${label}：沉降后 ${axis.toUpperCase()} 应≈${expected}°（残差 ±${tolerance}°），实际 ${settled[axis]}°`,
    settled,
  )
}

// ---------------------------------------------------------------------------
// 像素分析（单次 PNG 解码；区域/网格）
// ---------------------------------------------------------------------------
async function analyzePair(page, pngA, pngB, regions) {
  const out = await page.evaluate(
    async ({ a, b, regions }) => {
      const load = async (base64) => {
        const image = new Image()
        image.src = `data:image/png;base64,${base64}`
        await image.decode()
        const canvas = document.createElement('canvas')
        canvas.width = image.width
        canvas.height = image.height
        const context = canvas.getContext('2d', { willReadFrequently: true })
        context.drawImage(image, 0, 0)
        return { width: image.width, height: image.height, data: context.getImageData(0, 0, image.width, image.height).data }
      }
      const A = await load(a)
      const B = await load(b)
      const result = {}
      for (const region of regions) {
        let sum = 0
        let changed = 0
        let count = 0
        let sumA = 0
        let sumB = 0
        let darker = 0
        let brighter = 0
        for (let y = region.y; y < region.y + region.h; y += 1) {
          for (let x = region.x; x < region.x + region.w; x += 1) {
            const i = (y * A.width + x) * 4
            const la = (A.data[i] + A.data[i + 1] + A.data[i + 2]) / 3
            const lb = (B.data[i] + B.data[i + 1] + B.data[i + 2]) / 3
            const diff = (Math.abs(A.data[i] - B.data[i]) + Math.abs(A.data[i + 1] - B.data[i + 1]) + Math.abs(A.data[i + 2] - B.data[i + 2])) / 3
            sum += diff
            if (diff > 16) changed += 1
            count += 1
            sumA += la
            sumB += lb
            if (lb < la - 4) darker += 1
            if (lb > la + 4) brighter += 1
          }
        }
        result[region.name] = {
          pixels: count,
          meanAbsDiff: count ? Number((sum / count).toFixed(3)) : 0,
          changedRatio: count ? Number((changed / count).toFixed(4)) : 0,
          changedPixels: changed,
          meanLumaA: count ? Number((sumA / count).toFixed(2)) : 0,
          meanLumaB: count ? Number((sumB / count).toFixed(2)) : 0,
          darkerRatio: count ? Number((darker / count).toFixed(4)) : 0,
          brighterRatio: count ? Number((brighter / count).toFixed(4)) : 0,
        }
      }
      return result
    },
    { a: pngA.toString('base64'), b: pngB.toString('base64'), regions },
  )
  return out
}

async function saveShot(page, name, note) {
  const png = await capturePng(page)
  await saveCapture(report, name, png, note)
  return png
}

async function noteCrop(page, png, region, name, note, scale = 3) {
  await cropToFile(page, png, region, path.join(outDir, name), scale)
  report.screenshots.push({ name, note })
}

// ---------------------------------------------------------------------------
// 启动
// ---------------------------------------------------------------------------
console.log(`browser-feedback · ${url} · evidence ${outDir}`)
let browser = null
let mainContext = null
let extraContexts = []
let lastGotoFailure = null

try {
  browser = await launchBrowser()

  // =========================================================================
  // 主页面（桌面 1440×900）
  // =========================================================================
  const opened = await openPage(browser, { viewport: VIEWPORT, locale: 'zh-CN' })
  mainContext = opened.context
  const page = opened.page
  currentPage = page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 60000 })
  await waitAppReady(page, 90000)
  const rect = await readCanvasRect(page)
  results.canvasRect = rect
  const projectIso = makeProjector(rect, 'iso')

  // =========================================================================
  // FB01 初始加载
  // =========================================================================
  await step('FB01 初始加载：WebGL2、ready、无横向溢出、1440×900 截图', async () => {
    assert((await page.title()).includes('AXIS-6R'), `页面标题应包含 AXIS-6R，实际「${await page.title()}」`)
    const initial = await readPlan(page)
    results.initial = initial
    assert(initial.state === 'ready', `初始 plan-status 应为 ready，实际 ${initial.state}`)
    assert(initial.revision >= 1, `初始 planRevision 应 ≥1，实际 ${initial.revision}`)
    assert(initial.validated === true, `初始 ready 应碰撞校验通过（data-validated=true），实际 ${initial.validationRaw}`)
    assert(initial.solve?.visible === true && initial.solve.disabled === false, `初始 solve-plan 应可见且可点击，实际 ${JSON.stringify(initial.solve)}`)
    const webgl = await page.evaluate(() => {
      const canvas = document.querySelector('canvas.simulation-canvas')
      const gl = canvas?.getContext('webgl2')
      const box = canvas?.getBoundingClientRect()
      return {
        hasCanvas: Boolean(canvas),
        engine: canvas?.getAttribute('data-engine') ?? '',
        webgl2: Boolean(gl),
        renderer: gl ? gl.getParameter(gl.RENDERER) : '',
        canvas: box ? { x: Math.round(box.x), y: Math.round(box.y), w: Math.round(box.width), h: Math.round(box.height) } : null,
        theme: document.documentElement.dataset.theme,
        htmlLang: document.documentElement.lang,
      }
    })
    results.webgl = webgl
    assert(webgl.hasCanvas && webgl.canvas && webgl.canvas.w > 500 && webgl.canvas.h > 500, `舞台 canvas 应可见且足够大，实际 ${JSON.stringify(webgl.canvas)}`)
    assert(webgl.webgl2, '应使用真实 WebGL2 上下文（SwiftShader/Edge 无头）')
    assert(/three\.js/i.test(webgl.engine), `canvas 应标记 three.js 引擎，实际「${webgl.engine}」`)
    assert(webgl.theme === 'blueprint', `默认主题应为 blueprint，实际 ${webgl.theme}`)
    const layout = await page.evaluate(() => ({
      innerWidth: window.innerWidth,
      innerHeight: window.innerHeight,
      scrollWidth: document.documentElement.scrollWidth,
      bodyScrollWidth: document.body.scrollWidth,
      scrollHeight: document.documentElement.scrollHeight,
    }))
    results.desktopLayout = layout
    assert(layout.innerWidth === 1440 && layout.innerHeight === 900, `桌面视口应为 1440×900，实际 ${layout.innerWidth}×${layout.innerHeight}`)
    assert(layout.scrollWidth <= layout.innerWidth + 1, `桌面不应有横向溢出：scrollWidth=${layout.scrollWidth} vs innerWidth=${layout.innerWidth}`)
    assert(layout.bodyScrollWidth <= layout.innerWidth + 1, `桌面 body 不应有横向溢出：${layout.bodyScrollWidth} vs ${layout.innerWidth}`)
    const controls = await page.evaluate(() => {
      const ids = ['theme-switch', 'lang-zh', 'lang-en', 'view-iso', 'view-front', 'view-top', 'toggle-trajectory', 'solve-plan']
      return Object.fromEntries(ids.map((id) => {
        const node = document.querySelector(`[data-testid="${id}"]`)
        if (!node) return [id, null]
        const box = node.getBoundingClientRect()
        return [id, { w: Math.round(box.width), h: Math.round(box.height), visible: box.width > 0 && box.height > 0 }]
      }))
    })
    results.desktopControls = controls
    for (const id of ['theme-switch', 'lang-zh', 'lang-en', 'view-iso', 'view-front', 'view-top', 'toggle-trajectory', 'solve-plan']) {
      assert(controls[id]?.visible === true, `桌面控件 ${id} 应可见，实际 ${JSON.stringify(controls[id])}`)
    }
    assertClean('初始加载后')
    await saveShot(page, '01-desktop-blueprint-1440x900.png', '桌面 1440×900 初始加载（blueprint，ready）：无坐标轴、金色菱形目标、求解轨迹按钮可见')
  })

  // =========================================================================
  // FB02 坐标轴移除
  // =========================================================================
  await step('FB02 坐标轴移除：toggle-axes 不存在、舞台无 BASE FRAME、源码无 buildAxes/axisLabels、ISO/TOP 截图', async () => {
    assert(!(await exists(page, 'toggle-axes')), '舞台工具栏不应再有 toggle-axes 按钮')
    assert((await page.locator('[data-testid="toggle-axes"]').count()) === 0, 'DOM 中 toggle-axes 计数应为 0')
    const stageInfo = await page.evaluate(() => {
      const stage = document.querySelector('.stage')
      const stageText = stage?.innerText ?? ''
      const buttons = [...document.querySelectorAll('.stage-toolbar button')].map((node) => (node.textContent || '').replace(/\s+/g, ' ').trim())
      const canvasLabel = document.querySelector('canvas.simulation-canvas')?.getAttribute('aria-label') ?? ''
      return { stageText, buttons, canvasLabel, toolbarTools: [...document.querySelectorAll('.stage-toolbar--tools button')].map((n) => n.getAttribute('data-testid')) }
    })
    results.axesDom = stageInfo
    assert(!/BASE FRAME|坐标轴|AXIS\s*[XYZ]/i.test(stageInfo.stageText), `舞台 DOM 不应出现 BASE FRAME / 坐标轴文案，实际 ${JSON.stringify(stageInfo.stageText.slice(0, 300))}`)
    assert(!stageInfo.buttons.some((text) => /坐标轴|axes/i.test(text)), `舞台工具栏按钮不应包含坐标轴项，实际 ${JSON.stringify(stageInfo.buttons)}`)
    const sceneSource = readFileSync(path.join(ROOT, 'src', 'rendering', 'WorkcellScene.ts'), 'utf8')
    assert(!/buildAxes|axisLabels|setAxesVisible|axesGroup/.test(sceneSource), 'WorkcellScene.ts 源码不应再残留 buildAxes/axisLabels/setAxesVisible/axesGroup')
    assert(!/axesVisible|toggleAxes|toggle-axes/.test(readFileSync(path.join(ROOT, 'src', 'App.vue'), 'utf8')), 'App.vue 源码不应再残留 axesVisible/toggleAxes/toggle-axes')
    // TOP 截图（旧坐标轴在 TOP 视最显眼）
    await loc(page, 'view-top').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="view-top"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 5000 })
    await sleep(1500)
    await saveShot(page, '02-top-view-no-axes.png', 'TOP 俯视：桌面坐标轴与 BASE FRAME 标签均不再出现（人工可核）')
    await loc(page, 'view-iso').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="view-iso"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 5000 })
    await sleep(1400)
    assertClean('坐标轴检查/视图切换后')
  })

  // =========================================================================
  // FB03 目标 token 与造型（两主题）
  // =========================================================================
  await step('FB03 目标：两主题按明暗各自取金色（blueprint #F7DD4E/#DFBB57、paper #FFC853/#CEBD73）+ 菱形/细杆/分段环像素校验 + 两主题截图', async () => {
    const readTokens = () =>
      page.evaluate(() => {
        const toRgb = (raw) => {
          const probe = document.createElement('span')
          probe.style.color = raw
          document.body.appendChild(probe)
          const computed = getComputedStyle(probe).color
          probe.remove()
          const match = /rgba?\(\s*([\d.]+)[,\s]+([\d.]+)[,\s]+([\d.]+)/.exec(computed)
          return match ? [Number(match[1]), Number(match[2]), Number(match[3])] : null
        }
        const root = getComputedStyle(document.documentElement)
        const targetRaw = root.getPropertyValue('--scene-target').trim()
        const dimRaw = root.getPropertyValue('--scene-target-dim').trim()
        return { theme: document.documentElement.dataset.theme, targetRaw, dimRaw, targetRgb: toRgb(targetRaw), dimRgb: toRgb(dimRaw) }
      })
    const fields = await readTargetFields(page)
    assert(Number.isFinite(fields.x) && Number.isFinite(fields.z) && Number.isFinite(fields.yaw), `应能读取目标字段，实际 ${JSON.stringify(fields)}`)
    results.targetFieldsInitial = fields
    const base = { x: -0.58, y: 0.96, z: 0.08 }
    const targetWorld = [base.x + fields.x, base.y + fields.y, base.z + fields.z]
    const supportHalf = 0.026
    const ringWorld = [targetWorld[0], targetWorld[1] - supportHalf + 0.004, targetWorld[2]]
    // 本轮目标信标中心抬升 TARGET_ARROW_CLEARANCE 0.2 → 0.18（菱形 + 杆整体缩小约 10%）。
    const arrowWorld = [targetWorld[0], targetWorld[1] + supportHalf + 0.18, targetWorld[2]]
    const ringPoint = projectIso(ringWorld)
    const arrowPoint = projectIso(arrowWorld)
    results.targetProbeGeometry = { targetWorld, ringPoint, arrowPoint, supportHalf }
    // 只框住目标自身的横向 ±27 px：ringPoint.x=692 时 x=665..718，环/刻度实测最远到 x=711，
    // 而右侧 O-01 警示条从 x≈726 开始。旧 80 px 窗口在蓝图高亮金色下把警示条高光也计入目标色，
    // 把包围盒右缘拉到 x=731、并挤占「最佳帧」选择（详情见本轮验收记录 FB03 失败）。这里收窄到目标本体，
    // 仍保留左右各 7 px 余量；判定颜色容差与几何阈值不变。
    const region = { x: ringPoint[0] - 27, y: arrowPoint[1] - 18, w: 54, h: ringPoint[1] - arrowPoint[1] + 42 }
    results.targetProbeRegion = region
    assert(region.x >= rect.x && region.x + region.w <= rect.x + rect.width, `目标探针区域应在画布内，实际 ${JSON.stringify(region)}`)

    const themeStats = {}
    const captureTargetStats = async (theme, desiredRgb, dimRgb) => {
      let best = null
      let maxRing = 0
      let maxRingDim = 0
      const ringBandTotal = (stats) => {
        let total = 0
        for (let y = Math.round(ringPoint[1] - 9); y <= Math.round(ringPoint[1] + 9); y += 1) total += stats.rows[y - region.y] ?? 0
        return total
      }
      // 圆环呼吸（scale ±3.5%，角速度 2.4 rad/s → 周期 ≈2.62 s）会让 1 px 细环在像素网格上移动，
      // 抗锯齿后金色像素数随相位明显起伏。20 × 140 ms 覆盖一个完整周期再取最大计数，避免把相位运气当几何变化。
      for (let attempt = 0; attempt < 20; attempt += 1) {
        const png = await capturePng(page)
        const stats = await imageColorStats(page, png, region, desiredRgb, 70)
        maxRing = Math.max(maxRing, ringBandTotal(stats))
        if (!best || stats.count > best.stats.count) best = { png, stats }
        await sleep(140)
      }
      let dimBest = null
      for (let attempt = 0; attempt < 10; attempt += 1) {
        const png = await capturePng(page)
        const stats = await imageColorStats(page, png, region, dimRgb, 52)
        maxRingDim = Math.max(maxRingDim, ringBandTotal(stats))
        if (!dimBest || stats.count > dimBest.count) dimBest = stats
        await sleep(130)
      }
      // 旧脚本只统计 target 主色的 ring.total；2026-12-21 外部配色改为更亮的金色后，
      // 蓝图主题的 1 px 内环与深底混合后常常落在主色容差之外，必须记录整个周期里的峰值，
      // 并把 --scene-target-dim 的外环 / 刻度像素也计入“环是否可见”的几何探针。
      return { ...best, dim: dimBest, maxRing, maxRingDim }
    }

    // --- blueprint ---
    const bpTokens = await readTokens()
    results.targetTokens = { blueprint: bpTokens }
    assert(bpTokens.theme === 'blueprint', `目标采样时主题应为 blueprint，实际 ${bpTokens.theme}`)
    assert(bpTokens.targetRaw.toLowerCase() === '#f7dd4e', `blueprint --scene-target 应为 #F7DD4E，实际 ${bpTokens.targetRaw}`)
    assert(bpTokens.dimRaw.toLowerCase() === '#dfbb57', `blueprint --scene-target-dim 应为 #DFBB57，实际 ${bpTokens.dimRaw}`)
    assert(JSON.stringify(bpTokens.targetRgb) === JSON.stringify([247, 221, 78]), `blueprint --scene-target 计算色应为 rgb(247,221,78)，实际 ${JSON.stringify(bpTokens.targetRgb)}`)
    assert(JSON.stringify(bpTokens.dimRgb) === JSON.stringify([223, 187, 87]), `blueprint --scene-target-dim 计算色应为 rgb(223,187,87)，实际 ${JSON.stringify(bpTokens.dimRgb)}`)
    const bp = await captureTargetStats('blueprint', bpTokens.targetRgb, bpTokens.dimRgb)
    const bpBlue = await saveShot(page, '03-target-blueprint-iso.png', 'blueprint 主题：目标为金色菱形 + 细竖杆 + 分段圆环/刻度')
    await noteCrop(page, bpBlue, { x: region.x - 20, y: region.y - 10, w: region.w + 40, h: region.h + 20 }, '05-target-blueprint-closeup.png', 'blueprint 目标特写（4×）', 4)
    await loc(page, 'theme-switch').click()
    await page.waitForFunction(() => document.documentElement.dataset.theme === 'paper', null, { timeout: 5000 })
    await sleep(1100)
    // --- paper ---
    const paperTokens = await readTokens()
    results.targetTokens.paper = paperTokens
    assert(paperTokens.theme === 'paper', `切换到纸面主题失败，实际 ${paperTokens.theme}`)
    assert(paperTokens.targetRaw.toLowerCase() === '#ffc853', `paper --scene-target 应为 #FFC853，实际 ${paperTokens.targetRaw}`)
    assert(paperTokens.dimRaw.toLowerCase() === '#cebd73', `paper --scene-target-dim 应为 #CEBD73，实际 ${paperTokens.dimRaw}`)
    assert(JSON.stringify(paperTokens.targetRgb) === JSON.stringify([255, 200, 83]), `paper --scene-target 计算色应为 rgb(255,200,83)，实际 ${JSON.stringify(paperTokens.targetRgb)}`)
    assert(JSON.stringify(paperTokens.dimRgb) === JSON.stringify([206, 189, 115]), `paper --scene-target-dim 计算色应为 rgb(206,189,115)，实际 ${JSON.stringify(paperTokens.dimRgb)}`)
    // 2026-12-21 外部配色更新后两主题各自取不同的金色，不再要求 RGB 相同。
    assert(
      JSON.stringify(paperTokens.targetRgb) !== JSON.stringify(bpTokens.targetRgb),
      `两主题 --scene-target 应分别为明暗背景挑选不同金色，实际 blueprint=${JSON.stringify(bpTokens.targetRgb)} paper=${JSON.stringify(paperTokens.targetRgb)}`,
    )
    const paper = await captureTargetStats('paper', paperTokens.targetRgb, paperTokens.dimRgb)
    const paperPng = await saveShot(page, '04-target-paper-iso.png', 'paper 主题：目标为纸面主题暖金（#FFC853 / #CEBD73）')
    await noteCrop(page, paperPng, { x: region.x - 20, y: region.y - 10, w: region.w + 40, h: region.h + 20 }, '06-target-paper-closeup.png', 'paper 目标特写（4×）', 4)

    const summarize = (entry, tokens) => {
      const stats = entry.stats
      const rows = stats.rows
      const rowAt = (y) => rows[y - region.y] ?? 0
      const bandSum = (y0, y1) => {
        let total = 0
        let peak = 0
        for (let y = Math.round(y0); y <= Math.round(y1); y += 1) {
          const count = rowAt(y)
          total += count
          if (count > peak) peak = count
        }
        return { total, peak }
      }
      const diamond = bandSum(arrowPoint[1] - 13, arrowPoint[1] + 13)
      const stem = bandSum(arrowPoint[1] + 18, ringPoint[1] - 10)
      let stemRows = 0
      for (let y = Math.round(arrowPoint[1] + 18); y <= Math.round(ringPoint[1] - 10); y += 1) if (rowAt(y) >= 1 && rowAt(y) <= 5) stemRows += 1
      const ring = bandSum(ringPoint[1] - 9, ringPoint[1] + 9)
      return {
        theme: tokens.theme,
        count: stats.count,
        dimCount: entry.dim?.count ?? 0,
        centroid: stats.centroid,
        bbox: stats.bbox,
        diamond,
        stem,
        stemRows,
        ring,
        ringTargetPeak: entry.maxRing,
        ringDimPeak: entry.maxRingDim,
        ringPeak: Math.max(entry.maxRing, entry.maxRingDim),
        diamondBand: [Math.round(arrowPoint[1] - 13), Math.round(arrowPoint[1] + 13)],
        stemBand: [Math.round(arrowPoint[1] + 18), Math.round(ringPoint[1] - 10)],
        ringBand: [Math.round(ringPoint[1] - 9), Math.round(ringPoint[1] + 9)],
      }
    }
    const bpSum = summarize(bp, bpTokens)
    const paperSum = summarize(paper, paperTokens)
    results.targetStats = { blueprint: bpSum, paper: paperSum, ringPoint, arrowPoint }
    for (const sum of [bpSum, paperSum]) {
      const tag = sum.theme
      assert(sum.count >= 150, `${tag}：目标区域应检测到足量目标金色像素（>=150），实际 ${sum.count}`)
      assert(sum.centroid && Math.abs(sum.centroid[0] - ringPoint[0]) <= 8, `${tag}：目标金色像素质心 X 应对齐圆环中心 X=${ringPoint[0]} ±8，实际 ${JSON.stringify(sum.centroid)}`)
      assert(sum.bbox && Math.abs((sum.bbox[0] + sum.bbox[2]) / 2 - ringPoint[0]) <= 9, `${tag}：目标金色像素包围盒水平中心应≈${ringPoint[0]}，实际 ${JSON.stringify(sum.bbox)}`)
      assert(sum.diamond.total >= 80 && sum.diamond.peak >= 10, `${tag}：菱形信标应可见（金色像素带总和>=80 且峰值>=10），实际 ${JSON.stringify(sum.diamond)}`)
      assert(sum.diamond.peak <= 24, `${tag}：目标上方应为菱形（峰值宽度<=24px），不应是粗大倒锥箭头，实际峰值 ${sum.diamond.peak}`)
      assert(sum.stem.peak <= 5 && sum.stemRows >= 22, `${tag}：菱形到圆环之间应为细竖杆（每行金色像素<=5，细杆行>=22），实际 ${JSON.stringify(sum.stem)} stemRows=${sum.stemRows}`)
      assert(sum.stem.total <= 130, `${tag}：细杆区域金色像素总量应较小（<=130，无粗大箭头），实际 ${sum.stem.total}`)
      // 删除了落地轴座后只剩 1 px 细环 + 刻度；圆环呼吸周期内分主色（内环 / 刻度）和暗金（分段外环 / 轨道）采样，
      // 不再把「最佳总像素帧」那一刻的主色 ring.total 当唯一证据。实测主色峰值 blueprint ≥6 / paper ≥19，
      // 暗金峰值 blueprint ≥25 / paper ≥76；阈值取主色峰值≥3、暗金峰值≥12，仍由菱形 / 细杆 / 环带联合约束。
      assert(sum.ringTargetPeak >= 3, `${tag}：圆环/刻度区域在整个呼吸周期内应检测到目标主色像素（峰值>=3），实际 ${sum.ringTargetPeak}（最佳帧 ring=${JSON.stringify(sum.ring)}）`)
      assert(sum.ringDimPeak >= 12, `${tag}：圆环/刻度区域在整个周期内应检测到暗金外环 / 轨道像素（峰值>=12），实际 ${sum.ringDimPeak}`)
      assert(sum.bbox && sum.bbox[1] <= arrowPoint[1] + 4 && sum.bbox[3] >= ringPoint[1] - 8, `${tag}：目标标记应贯穿菱形→竖杆→圆环（包围盒 ${JSON.stringify(sum.bbox)}，ringY=${ringPoint[1]}）`)
      assert(sum.dimCount >= 10, `${tag}：--scene-target-dim 暗金环应可检测（>=10 像素），实际 ${sum.dimCount}`)
    }
    const countGap = Math.abs(bpSum.count - paperSum.count) / Math.max(bpSum.count, paperSum.count)
    assert(countGap <= 0.35, `两主题目标金色像素数量应接近（差异<=35%），blueprint=${bpSum.count} paper=${paperSum.count} gap=${(countGap * 100).toFixed(1)}%`)
    assert(bpSum.centroid && paperSum.centroid && Math.abs(bpSum.centroid[0] - paperSum.centroid[0]) <= 6, `两主题目标金色质心 X 应一致（±6px）：blueprint=${JSON.stringify(bpSum.centroid)} paper=${JSON.stringify(paperSum.centroid)}`)

    // 回到 blueprint 继续后续步骤
    await loc(page, 'theme-switch').click()
    await page.waitForFunction(() => document.documentElement.dataset.theme === 'blueprint', null, { timeout: 5000 })
    await sleep(1000)
    assertClean('目标两主题采样/主题切换后')
  })

  // =========================================================================
  // FB04 阴影（ISO） + 旧轨迹清除（拖动 = 真实场景变更）
  // =========================================================================
  await step('FB04 阴影（ISO）：静态连续帧稳定、真实拖动传送带期间多帧跟随、拖动后稳定无残影；旧轨迹清除', async () => {
    // 目标轨迹点区域（避开闪烁目标箭头）：ready 时打开轨迹应可见；stale 时无轨迹。
    const trajRegion = { x: 690, y: 292, w: 70, h: 96 }
    const shadowRegions = [
      { name: 'containerZone', x: 940, y: 420, w: 170, h: 160 },
      { name: 'tableFront', x: 620, y: 515, w: 520, h: 80 },
      { name: 'obstacleZone', x: 700, y: 360, w: 130, h: 110 },
      { name: 'robot', x: 470, y: 260, w: 200, h: 140 },
    ]
    const readyOff = await capturePng(page)
    await loc(page, 'toggle-trajectory').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="toggle-trajectory"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 4000 })
    await sleep(600)
    const readyOn = await capturePng(page)
    const readyTraj = await analyzePair(page, readyOff, readyOn, [{ name: 'traj', ...trajRegion }])
    results.trajectory = { readyOnOff: readyTraj.traj }
    assert(
      readyTraj.traj.meanAbsDiff >= 0.8 && readyTraj.traj.changedRatio >= 0.02,
      `ready 时打开轨迹开关应在轨迹区域产生可见轨迹线（meanAbsDiff>=0.8, changedRatio>=2%），实际 ${JSON.stringify(readyTraj.traj)}`,
    )
    await loc(page, 'toggle-trajectory').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="toggle-trajectory"]')?.getAttribute('aria-pressed') === 'false', null, { timeout: 4000 })
    await sleep(500)

    // 拖动前静态帧稳定（3 帧，间隔 320ms）
    const beforeFrames = []
    for (let index = 0; index < 3; index += 1) {
      beforeFrames.push(await capturePng(page))
      if (index < 2) await sleep(320)
    }
    const beforeStable = {}
    for (let index = 0; index < 2; index += 1) {
      const diff = await analyzePair(page, beforeFrames[index], beforeFrames[index + 1], shadowRegions)
      beforeStable[`f${index + 1}`] = Object.fromEntries(Object.entries(diff).map(([name, value]) => [name, value.meanAbsDiff]))
    }
    results.shadow = { beforeStatic: beforeStable }
    for (const [pair, values] of Object.entries(beforeStable)) {
      for (const name of ['containerZone', 'tableFront', 'obstacleZone', 'robot']) {
        assert(values[name] <= 1.0, `拖动前静态帧 ${pair} ${name} 应稳定无闪烁（meanAbsDiff<=1.0），实际 ${values[name]}`)
      }
    }
    await saveCapture(report, '07-shadow-before-iso.png', beforeFrames[0], '拖动前 ISO 静态帧（阴影稳定）')

    // 真实拖动传送带：沿 +Z 约 0.20m（超过拖动阈值后实际约 +0.16m，按 selection 读数记录）
    // 先经对象行选中传送带（单击选中不改变 plan；上一阶段静态帧是在未选中状态下采集，前后图像可直接比较）。
    // 注意：上一阶段未选中任何对象，不能直接 readSelection。
    const before = await readPlan(page)
    assert(before.state === 'ready', `拖动前应 ready，实际 ${before.state}`)
    await loc(page, 'object-conveyor').click()
    await sleep(240)
    const afterRowClick = await readPlan(page)
    assert(
      afterRowClick.state === 'ready' && afterRowClick.revision === before.revision,
      `行点击选中传送带不应改变 plan 状态/版本，实际 ${afterRowClick.state}@${afterRowClick.revision}`,
    )
    const beltStart = await readSelection(page)
    assert(beltStart.selected && beltStart.name.includes('传送带'), `行点击后应选中传送带并读到初始位置，实际「${beltStart.name}」`)
    await planMonitorStart(page)
    const dragFrom = projectIso([0.9, 0.86, 0.36])
    const dragTo = projectIso([0.9, 0.86, 0.56])
    await page.mouse.move(dragFrom[0], dragFrom[1], { steps: 4 })
    await sleep(110)
    await page.mouse.down()
    await sleep(90)
    let midPng = null
    let midSelection = null
    let endSelection = null
    let endPng = null
    for (let index = 1; index <= 20; index += 1) {
      const u = index / 20
      await page.mouse.move(dragFrom[0] + (dragTo[0] - dragFrom[0]) * u, dragFrom[1] + (dragTo[1] - dragFrom[1]) * u)
      await sleep(16)
      if (index === 10) {
        await sleep(300)
        midSelection = await readSelection(page)
        midPng = await capturePng(page)
      }
    }
    await sleep(300)
    endSelection = await readSelection(page)
    endPng = await capturePng(page)
    await saveCapture(report, '08-shadow-during-mid-iso.png', midPng, '拖动传送带中段（鼠标未松开）：传送带/容器及其投影同步移动')
    await saveCapture(report, '09-shadow-during-end-iso.png', endPng, '拖动传送带末段（鼠标未松开）：阴影随位置更新')
    assert(midSelection && midSelection.name.includes('传送带') && endSelection && endSelection.name.includes('传送带'), `拖动中应保持选中传送带，实际 mid=${midSelection?.name} end=${endSelection?.name}`)
    const z0 = beltStart.position[2]
    const zMid = midSelection.position[2]
    const zEnd = endSelection.position[2]
    results.shadow.drag = { z0, zMid, zEnd, midBadge: midSelection.badge, endBadge: endSelection.badge }
    assert(zEnd - z0 >= 0.10, `真实拖动后传送带应沿 +Z 移动 ≥0.10 m（记录阴影跟随位移），实际 ${z0} → ${zEnd}`)
    assert(zMid > z0 + 0.015 && zMid < zEnd - 0.015, `拖动中段/末段位置应递增（连续跟随），实际 ${z0} / ${zMid} / ${zEnd}`)
    assert(!midSelection.badge.includes('位置不合法') && !endSelection.badge.includes('位置不合法'), `拖动应保持合法（无红色非法遮罩），实际 mid=${midSelection.badge} end=${endSelection.badge}`)
    await page.mouse.up()
    await sleep(350)
    const stale = await waitStaleStable(page, '传送带拖动后', { stableMs: 800, timeout: 30000 })
    const log = await planMonitorStop(page)
    assertNoAutoReplan(log, before.revision, '传送带拖动后', { expectSettling: true })
    const evidence = staleEvidence(stale)
    assert(evidence.fallbackNow && evidence.zeroSteps && evidence.staleHeading, `传送带拖动后 stale 应清除旧轨迹，实际 ${JSON.stringify({ now: stale.nowPlaying, motion: stale.motionLabel, hud: stale.hudStep })}`, stale)
    results.shadow.afterDragState = { state: stale.state, revision: stale.revision, nowPlaying: stale.nowPlaying, motionLabel: stale.motionLabel, hudStep: stale.hudStep }

    // Esc 取消选中后再做前后图像对比（选中高亮会改变对象/容器着色，必须同为未选中）
    await page.keyboard.press('Escape')
    await sleep(450)
    assert((await readSelection(page)).selected === false, 'Esc 应清除选择（用于未选中前后对比）')
    assert((await readPlan(page)).state === 'stale', '取消选择不应改变 stale 状态')

    // 旧轨迹清除：stale 下打开轨迹开关不应画出旧轨迹线
    const staleOff = await capturePng(page)
    await loc(page, 'toggle-trajectory').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="toggle-trajectory"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 4000 })
    await sleep(600)
    const staleOn = await capturePng(page)
    const staleTraj = await analyzePair(page, staleOff, staleOn, [{ name: 'traj', ...trajRegion }])
    results.trajectory.staleOnOff = staleTraj.traj
    assert(
      staleTraj.traj.meanAbsDiff <= 0.3 && staleTraj.traj.changedRatio <= 0.01,
      `stale 后旧轨迹应已清除（打开轨迹开关不再出现轨迹线：meanAbsDiff<=0.3, changedRatio<=1%），实际 ${JSON.stringify(staleTraj.traj)}`,
    )
    await loc(page, 'toggle-trajectory').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="toggle-trajectory"]')?.getAttribute('aria-pressed') === 'false', null, { timeout: 4000 })
    await sleep(450)

    // 拖动后静态连续帧稳定（3 帧，间隔 320ms）
    const afterFrames = []
    for (let index = 0; index < 3; index += 1) {
      afterFrames.push(await capturePng(page))
      if (index < 2) await sleep(320)
    }
    const afterStable = {}
    for (let index = 0; index < 2; index += 1) {
      const diff = await analyzePair(page, afterFrames[index], afterFrames[index + 1], shadowRegions)
      afterStable[`f${index + 1}`] = Object.fromEntries(Object.entries(diff).map(([name, value]) => [name, value.meanAbsDiff]))
    }
    results.shadow.afterStatic = afterStable
    for (const [pair, values] of Object.entries(afterStable)) {
      for (const name of ['containerZone', 'tableFront', 'obstacleZone', 'robot']) {
        assert(values[name] <= 1.0, `拖动沉降后静态帧 ${pair} ${name} 应稳定无闪烁/残影抖动（meanAbsDiff<=1.0），实际 ${values[name]}`)
      }
    }
    await saveCapture(report, '10-shadow-after-settle-iso.png', afterFrames[0], '拖动沉降后 ISO（未选中）：容器/传送带落位，旧位置无残影、连续帧稳定')

    // 前后对比：阴影所在区域应随传送带位移发生明显变化（旧位置不再保持旧阴影/旧遮挡）
    const moved = await analyzePair(page, beforeFrames[0], afterFrames[0], shadowRegions)
    results.shadow.beforeAfter = Object.fromEntries(Object.entries(moved).map(([name, value]) => [name, { meanAbsDiff: value.meanAbsDiff, changedRatio: value.changedRatio, meanLumaA: value.meanLumaA, meanLumaB: value.meanLumaB, darkerRatio: value.darkerRatio, brighterRatio: value.brighterRatio }]))
    assert(moved.containerZone.meanAbsDiff >= 8, `拖动前后 containerZone 应有明显变化（阴影/容器位置随之更新，meanAbsDiff>=8），实际 ${moved.containerZone.meanAbsDiff}`)
    assert(moved.containerZone.changedRatio >= 0.2, `拖动前后 containerZone 变化像素占比应>=20%，实际 ${moved.containerZone.changedRatio}`)
    assert(moved.tableFront.meanAbsDiff >= 5, `拖动前后 tableFront（传送带前缘/阴影带）应明显变化（meanAbsDiff>=5），实际 ${moved.tableFront.meanAbsDiff}`)
    assert(moved.containerZone.brighterRatio >= 0.15 && moved.containerZone.darkerRatio >= 0.15, `拖动前后 containerZone 应同时出现变亮（原位置/旧阴影清除）与变暗（新位置/新阴影），实际 brighter=${moved.containerZone.brighterRatio} darker=${moved.containerZone.darkerRatio}`)
    await noteCrop(page, beforeFrames[0], { x: 600, y: 350, w: 510, h: 300 }, '07a-shadow-before-zoom.png', '拖动前阴影探针区域特写（≥2.4×）', 2.4)
    await noteCrop(page, afterFrames[0], { x: 600, y: 350, w: 510, h: 300 }, '10a-shadow-after-zoom.png', '拖动后阴影探针区域特写（≥2.4×，未选中）', 2.4)

    // 求解回到 ready（也是“实际拖拽导致 stale → solve-plan”的验证）
    const solved = await solveAndWait(page, before.revision, '拖动传送带后 solve-plan')
    results.shadow.solved = { state: solved.state, revision: solved.revision, validated: solved.validated }
    await sleep(200)
    assertClean('阴影拖动/求解后')
  })

  // =========================================================================
  // FB05 舞台点选 + 右键菜单语义
  // =========================================================================
  let o01Point = null
  await step('FB05 舞台左键选中（不改 plan）、右键菜单、Esc/外部点击关闭、右键空白回退、右键拖拽平移不弹菜单', async () => {
    await loc(page, 'view-iso').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="view-iso"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 5000 })
    await sleep(1300)
    const current = await readPlan(page)
    assert(current.state === 'ready', `右键菜单测试前应 ready，实际 ${current.state}`)
    o01Point = projectIso([0.36, 0.88, 0.035])
    results.o01Point = o01Point
    // 左键单击 O-01 可见中心（仅选中，不应 stale）
    await planMonitorStart(page)
    await page.mouse.click(o01Point[0], o01Point[1])
    await sleep(500)
    const afterClick = await readPlan(page)
    const clickLog = await planMonitorStop(page)
    const selectedAfterClick = await readSelection(page)
    results.stageClick = { selection: selectedAfterClick.name, position: selectedAfterClick.position, plan: { state: afterClick.state, revision: afterClick.revision }, log: clickLog }
    assert(selectedAfterClick.selected && selectedAfterClick.name.includes('基准墩'), `左键点击舞台 O-01 应选中基准墩，实际「${selectedAfterClick.name}」`)
    assert(afterClick.state === 'ready', `左键单击仅选中不应 stale，实际 ${afterClick.state} @rev ${afterClick.revision}`)
    assert(afterClick.revision === current.revision, `左键单击不应改变 planRevision（${current.revision}），实际 ${afterClick.revision}`)
    assert(!clickLog.some((entry) => entry.state === 'stale' || entry.state === 'settling' || entry.state === 'planning'), `左键单击选中不应产生任何 plan 状态变化，实际 ${clickLog.map((e) => e.state).join('→')}`, clickLog)

    // 右键 O-01 → 舞台菜单（含 旋转 90° / 删除；plan 不变）
    await page.mouse.click(o01Point[0], o01Point[1], { button: 'right' })
    await loc(page, 'stage-context-menu').waitFor({ state: 'visible', timeout: 4000 })
    await sleep(180)
    const menuText = (await loc(page, 'stage-context-menu').innerText()).replace(/\s+/g, ' ').trim()
    const menuState = await readPlan(page)
    results.stageMenu = { text: menuText, plan: { state: menuState.state, revision: menuState.revision } }
    assert(menuText.includes('O-01') && menuText.includes('基准墩'), `舞台右键菜单应显示对象 O-01/基准墩，实际「${menuText}」`)
    assert(/旋转\s*90°|Rotate\s*90°/.test(menuText), `舞台菜单应包含“旋转 90°”，实际「${menuText}」`)
    assert((await exists(page, 'stage-context-rotate')) && (await exists(page, 'stage-context-delete')), '资产舞台菜单应同时提供 stage-context-rotate / stage-context-delete')
    assert(menuState.state === 'ready' && menuState.revision === current.revision, `打开右键菜单不应改变 plan 状态/版本，实际 ${menuState.state}@${menuState.revision}`)
    assert((await readSelection(page)).name.includes('基准墩'), '右键菜单应作用于 O-01（保持选中）')
    await saveShot(page, '11-stage-context-menu-asset.png', '舞台左键选中 O-01 后右键菜单：旋转 90° / 删除（plan 仍 ready）')

    // Esc 关闭
    await page.keyboard.press('Escape')
    await loc(page, 'stage-context-menu').waitFor({ state: 'hidden', timeout: 3000 })
    assert(!(await loc(page, 'stage-context-menu').isVisible().catch(() => false)), 'Esc 后舞台右键菜单应关闭')
    assert((await readPlan(page)).state === 'ready', 'Esc 关闭菜单不应改变 ready')

    // 再次右键 → 外部点击关闭
    await page.mouse.click(o01Point[0], o01Point[1], { button: 'right' })
    await loc(page, 'stage-context-menu').waitFor({ state: 'visible', timeout: 4000 })
    await sleep(150)
    await page.mouse.click(1230, 90)
    await loc(page, 'stage-context-menu').waitFor({ state: 'hidden', timeout: 3000 })
    assert(!(await loc(page, 'stage-context-menu').isVisible().catch(() => false)), '外部点击后舞台右键菜单应关闭')
    assert((await readPlan(page)).state === 'ready', '外部点击关闭菜单不应改变 ready')

    // 右键空白处（已有可操作选中 O-01）→ 回退作用于当前选中
    const emptyPoint = projectIso([-0.55, 0.78, 0.55])
    await page.mouse.click(emptyPoint[0], emptyPoint[1], { button: 'right' })
    await loc(page, 'stage-context-menu').waitFor({ state: 'visible', timeout: 4000 })
    await sleep(150)
    const fallbackText = (await loc(page, 'stage-context-menu').innerText()).replace(/\s+/g, ' ').trim()
    assert(fallbackText.includes('O-01') && /旋转\s*90°|Rotate\s*90°/.test(fallbackText), `右键空白且已有选中资产时应回退作用于 O-01，实际「${fallbackText}」`)
    await page.keyboard.press('Escape')
    await loc(page, 'stage-context-menu').waitFor({ state: 'hidden', timeout: 3000 })

    // 右键拖拽平移：不弹菜单、相机移动（画面变化）、仍 ready
    const beforePan = await capturePng(page)
    const panStart = [rect.x + Math.round(rect.width * 0.86), rect.y + Math.round(rect.height * 0.22)]
    await page.mouse.move(panStart[0], panStart[1], { steps: 3 })
    await page.mouse.down({ button: 'right' })
    for (let index = 1; index <= 12; index += 1) {
      await page.mouse.move(panStart[0] - index * 7, panStart[1] + index * 4)
      await sleep(12)
    }
    await sleep(200)
    await page.mouse.up({ button: 'right' })
    await sleep(500)
    const menuAfterPan = await loc(page, 'stage-context-menu').isVisible().catch(() => false)
    const afterPan = await capturePng(page)
    const panDiff = await analyzePair(page, beforePan, afterPan, [{ name: 'canvas', x: rect.x, y: rect.y, w: rect.width, h: rect.height }])
    results.rightDragPan = { menuVisible: menuAfterPan, diff: panDiff.canvas }
    assert(menuAfterPan === false, '右键拖拽平移相机后不应弹出舞台右键菜单')
    assert(panDiff.canvas.meanAbsDiff >= 1.5 || panDiff.canvas.changedRatio >= 0.05, `右键拖拽应移动相机（画面变化 meanAbsDiff>=1.5 或 changed>=5%），实际 ${JSON.stringify(panDiff.canvas)}`)
    await saveShot(page, '12-right-drag-pan.png', '右键拖拽平移相机后画面（未弹菜单）')
    assert((await readPlan(page)).state === 'ready', '右键拖拽平移不应改变 ready 状态')

    // 恢复 ISO
    await loc(page, 'view-iso').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="view-iso"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 5000 })
    await sleep(1400)
    assertClean('舞台选择/右键菜单/平移测试后')
  }, { page })

  // =========================================================================
  // FB06 工件/障碍物旋转：滚轮 Y 15°、←/→ Z 90°、↑/↓ X 90°
  // =========================================================================
  await step('FB06 其他物体旋转：滚轮绕 Y 15°、←/→ 绕 Z 90°、↑/↓ 绕 X 90°；每次 stale(rev 不变) → solve-plan ready(rev+1, validated)', async () => {
    // 此时 O-01 应仍选中（右键空白回退后 Esc 会清除选择！）→ 重新左键点选 O-01（单击只选中）
    const o01 = projectIso([0.36, 0.88, 0.035])
    await page.mouse.click(o01[0], o01[1])
    await sleep(450)
    let sel = await readSelection(page)
    assert(sel.selected && sel.name.includes('基准墩'), `应选中 O-01 基准墩，实际「${sel.name}」`)
    const base = await readOrientation(page)
    results.assetInitialOrientation = base
    assert(base && Math.abs(angleDelta(base.rx, 0)) <= 2 && Math.abs(angleDelta(base.ry, 0)) <= 2 && Math.abs(angleDelta(base.rz, 0)) <= 2, `O-01 初始朝向应≈(0,0,0)，实际 ${JSON.stringify(base)}`)
    let rev = (await readPlan(page)).revision
    const wheelState = { start: base }

    // 1) 滚轮上滚：RY +15°（记录符号，不预设立场）
    let up = await readPlan(page)
    await page.mouse.move(o01[0], o01[1], { steps: 2 })
    await sleep(80)
    await planMonitorStart(page)
    const wheelUp = await sampleOrientationChange(page, () => page.mouse.wheel(0, -120), { axis: 'ry', expectedAbs: 15, tolerance: 0.8, label: 'O-01 滚轮上滚' })
    let stale = await waitStaleStable(page, 'O-01 滚轮上滚', { stableMs: 650, timeout: 30000 })
    let log = await planMonitorStop(page)
    assertNoAutoReplan(log, up.revision, 'O-01 滚轮上滚', { expectSettling: true })
    assert(stale.state === 'stale' && stale.revision === up.revision, `滚轮旋转后应 stale 且 rev 不变，实际 ${stale.state}@${stale.revision}`)
    let settled = await readOrientation(page)
    const wheelSign = Math.sign(wheelUp.delta)
    assertSettledAxis(settled, 'ry', mod360(base.ry + wheelSign * 15), 2.5, 'O-01 滚轮上滚沉降后 RY')
    wheelState.up = { delta: wheelUp.delta, sign: wheelSign, settled }
    rev = await solveAndWait(page, up.revision, 'O-01 滚轮上滚后 solve-plan')
    await saveShot(page, '13-asset-yaw-wheel-15.png', 'O-01 滚轮绕 Y 15° 并求解后（选中朝向 RY）')
    // 2) 滚轮下滚：回退 15°
    const beforeDown = await readPlan(page)
    await page.mouse.move(o01[0], o01[1], { steps: 2 })
    await sleep(80)
    await planMonitorStart(page)
    const wheelDown = await sampleOrientationChange(page, () => page.mouse.wheel(0, 120), { axis: 'ry', expectedAbs: 15, expectedSign: -wheelSign, tolerance: 0.8, label: 'O-01 滚轮下滚' })
    stale = await waitStaleStable(page, 'O-01 滚轮下滚', { stableMs: 650, timeout: 30000 })
    log = await planMonitorStop(page)
    assertNoAutoReplan(log, beforeDown.revision, 'O-01 滚轮下滚', { expectSettling: true })
    assert(stale.revision === beforeDown.revision, '滚轮下滚后 rev 不应变化')
    settled = await readOrientation(page)
    assertSettledAxis(settled, 'ry', base.ry, 3.0, 'O-01 滚轮下滚沉降后 RY 回基线')
    wheelState.down = { delta: wheelDown.delta, settled }
    rev = await solveAndWait(page, beforeDown.revision, 'O-01 滚轮下滚后 solve-plan')
    results.assetWheel = wheelState

    // 3) ← 绕 Z +90°
    const rollLeft = await rotateWithKey(page, 'ArrowLeft', { axis: 'rz', expectedDelta: 90, label: 'O-01 ← 绕 Z +90°' })
    assertSettledAxis(rollLeft.settled, 'rz', mod360(base.rz + 90), 12, 'O-01 ← 沉降后 RZ')
    rev = await solveAndWait(page, rollLeft.before.revision, 'O-01 ← 绕 Z 后 solve-plan')
    await saveShot(page, '14-asset-roll-z90.png', 'O-01 ← 绕 Z 90° 并求解后（基准墩侧翻）')
    // 4) → 绕 Z -90° 回正
    const rollRight = await rotateWithKey(page, 'ArrowRight', { axis: 'rz', expectedDelta: -90, label: 'O-01 → 绕 Z -90°' })
    assertSettledAxis(rollRight.settled, 'rz', base.rz, 12, 'O-01 → 沉降后 RZ 回基线')
    rev = await solveAndWait(page, rollRight.before.revision, 'O-01 → 绕 Z 后 solve-plan')
    // 5) ↑ 绕 X +90°
    const pitchUp = await rotateWithKey(page, 'ArrowUp', { axis: 'rx', expectedDelta: 90, label: 'O-01 ↑ 绕 X +90°' })
    assertSettledAxis(pitchUp.settled, 'rx', mod360(base.rx + 90), 14, 'O-01 ↑ 沉降后 RX')
    rev = await solveAndWait(page, pitchUp.before.revision, 'O-01 ↑ 绕 X 后 solve-plan')
    await saveShot(page, '15-asset-pitch-x90.png', 'O-01 ↑ 绕 X 90° 并求解后（基准墩前翻）')
    // 6) ↓ 绕 X -90° 回正
    const pitchDown = await rotateWithKey(page, 'ArrowDown', { axis: 'rx', expectedDelta: -90, label: 'O-01 ↓ 绕 X -90°' })
    assertSettledAxis(pitchDown.settled, 'rx', base.rx, 14, 'O-01 ↓ 沉降后 RX 回基线')
    rev = await solveAndWait(page, pitchDown.before.revision, 'O-01 ↓ 绕 X 后 solve-plan')
    results.assetRotations = { initial: base, rollLeft: rollLeft.settled, rollRight: rollRight.settled, pitchUp: pitchUp.settled, pitchDown: pitchDown.settled, revisionAfter: rev.revision }
    assertClean('O-01 旋转/求解后')
  }, { page })

  // =========================================================================
  // FB07 右键菜单“旋转 90°”与“删除”
  // =========================================================================
  await step('FB07 舞台右键菜单：旋转 90°（RY +90→stale→solve）与删除（对象行消失→stale→solve）', async () => {
    const o01 = projectIso([0.36, 0.88, 0.035])
    // 确保 O-01 被选中（上一阶段末应仍选中；不依赖之）
    const selNow = await readSelection(page)
    if (!(selNow.selected && selNow.name.includes('基准墩'))) {
      await page.mouse.click(o01[0], o01[1])
      await sleep(450)
    }
    let before = await readPlan(page)
    assert(before.state === 'ready', `右键旋转前应 ready，实际 ${before.state}`)
    const beforeOrient = await readOrientation(page)
    assert(beforeOrient && beforeOrient.ry !== null, '应能读取 O-01 旋转前朝向')
    await page.mouse.click(o01[0], o01[1], { button: 'right' })
    await loc(page, 'stage-context-menu').waitFor({ state: 'visible', timeout: 4000 })
    await sleep(150)
    await planMonitorStart(page)
    // 菜单旋转为立即 +90° yaw（RY）；用采样器在“首个非 ready 采样”捕获指令生效值
    const menuRotate = await sampleOrientationChange(page, () => loc(page, 'stage-context-rotate').click(), {
      axis: 'ry',
      expectedAbs: 90,
      expectedSign: 1,
      tolerance: 1.5,
      label: '菜单旋转 90°（O-01）',
    })
    const immediateOrient = menuRotate.firstChanged
    const immediateDelta = menuRotate.delta
    assert(Math.abs(immediateDelta - 90) <= 1.5, `菜单“旋转 90°”应立即绕 Y +90°（RY 变化≈+90），实际 ${immediateDelta.toFixed(2)}°`)
    await loc(page, 'stage-context-menu').waitFor({ state: 'hidden', timeout: 3000 })
    const stale = await waitStaleStable(page, '菜单旋转 O-01', { stableMs: 700, timeout: 30000 })
    const log = await planMonitorStop(page)
    assertNoAutoReplan(log, before.revision, '菜单旋转 O-01', { expectSettling: true })
    assert(stale.state === 'stale' && stale.revision === before.revision, `菜单旋转后应 stale 且 rev 不变，实际 ${stale.state}@${stale.revision}`)
    const settledRotate = await readOrientation(page)
    assertSettledAxis(settledRotate, 'ry', mod360(beforeOrient.ry + 90), 6, '菜单旋转 90° 沉降后 RY')
    results.menuRotate = { before: beforeOrient, immediate: immediateOrient, settled: settledRotate, stale: { state: stale.state, revision: stale.revision } }
    const solvedRotate = await solveAndWait(page, before.revision, '菜单旋转 90° 后 solve-plan')
    await saveShot(page, '16-stage-menu-rotate-yaw90.png', '舞台右键菜单“旋转 90°”后求解：O-01 RY +90°')

    // 删除 O-01
    const beforeDelete = await readPlan(page)
    assert(beforeDelete.state === 'ready', `右键删除前应 ready，实际 ${beforeDelete.state}`)
    const selBeforeDelete = await readSelection(page)
    assert(selBeforeDelete.name.includes('基准墩'), `删除前应选中 O-01，实际「${selBeforeDelete.name}」`)
    await page.mouse.click(o01[0], o01[1], { button: 'right' })
    await loc(page, 'stage-context-menu').waitFor({ state: 'visible', timeout: 4000 })
    await sleep(150)
    const deleteMenuText = (await loc(page, 'stage-context-menu').innerText()).replace(/\s+/g, ' ').trim()
    assert(/删除|Delete/i.test(deleteMenuText), `O-01 菜单应包含删除项，实际「${deleteMenuText}」`)
    await planMonitorStart(page)
    await loc(page, 'stage-context-delete').click()
    await page.waitForFunction(() => !document.querySelector('[data-testid="object-O-01"]'), null, { timeout: 6000 })
    await sleep(200)
    const staleDelete = await waitStaleStable(page, '右键删除 O-01', { stableMs: 750, timeout: 15000 })
    const logDelete = await planMonitorStop(page)
    const ev = staleEvidence(staleDelete)
    assert(!(await exists(page, 'object-O-01')), '右键删除后对象行 object-O-01 应消失')
    assert(staleDelete.state === 'stale' && staleDelete.revision === beforeDelete.revision, `删除后应 stale 且 rev 不变，实际 ${staleDelete.state}@${staleDelete.revision}`)
    assert(!logDelete.some((entry) => entry.state === 'planning'), `删除后不应自动 planning，实际 ${logDelete.map((e) => e.state).join('→')}`)
    assert(ev.fallbackNow && ev.zeroSteps && ev.staleHeading, `删除后旧轨迹应清除，实际 ${JSON.stringify({ now: staleDelete.nowPlaying, motion: staleDelete.motionLabel, hud: staleDelete.hudStep })}`)
    assert((await readSelection(page)).selected === false, '删除被选中对象后选择面板应清空')
    results.menuDelete = { beforeRevision: beforeDelete.revision, stale: { state: staleDelete.state, revision: staleDelete.revision }, states: logDelete.map((e) => e.state) }
    await saveShot(page, '17-asset-deleted-stale.png', '舞台右键菜单删除 O-01：对象行消失、旧轨迹清除、stale、rev 不变')
    const solvedDelete = await solveAndWait(page, beforeDelete.revision, '删除 O-01 后 solve-plan')
    results.menuDelete.solved = { state: solvedDelete.state, revision: solvedDelete.revision, validated: solvedDelete.validated }
    await saveShot(page, '18-asset-deleted-solved.png', '删除 O-01 后点击“求解轨迹”：ready、rev+1、碰撞校验通过')
    assertClean('菜单旋转/删除/求解后')
  }, { page })

  // =========================================================================
  // FB08 手动求解：目标字段修改 → stale（>1s）→ solve → ready/validated/rev+1 → 2x 播放 COMPLETE
  // =========================================================================
  await step('FB08 手动求解：目标字段修改后 >1s 仍 stale、播放/复位不隐式求解；solve-plan→ready/validated/rev+1；2x 播放到 COMPLETE', async () => {
    const before = await readPlan(page)
    assert(before.state === 'ready', `目标修改前应 ready，实际 ${before.state}`)
    const fieldsBefore = await readTargetFields(page)
    results.manualSolve = { fieldsBefore, revisionBefore: before.revision }
    const xInput = loc(page, await targetFieldTestId(page, 'x'))
    const nextX = Number((fieldsBefore.x - 0.08).toFixed(3))
    await planMonitorStart(page)
    await xInput.fill(String(nextX))
    await xInput.press('Tab')
    await sleep(120)
    const fieldsAfter = await readTargetFields(page)
    assert(Math.abs(fieldsAfter.x - nextX) <= 0.002, `目标 X 字段应更新为 ${nextX}，实际 ${fieldsAfter.x}`)
    // 等待 >1s（覆盖旧自动规划延迟）：仍须 stale，rev 不变，不出现 planning/ready
    await sleep(1000)
    const after1s = await readPlan(page)
    const ev = staleEvidence(after1s)
    assert(after1s.state === 'stale', `目标字段修改 1s 后仍应 stale（不自动规划），实际 ${after1s.state} · ${after1s.title || after1s.text}`)
    assert(after1s.revision === before.revision, `目标修改后 planRevision 应保持不变（${before.revision}），实际 ${after1s.revision}`)
    assert(after1s.playDisabled === true, `stale 时 transport-play 应禁用（不能隐式求解/播放），实际 disabled=${after1s.playDisabled}`)
    assert(ev.fallbackNow && ev.zeroSteps && ev.staleHeading, `目标修改后旧轨迹应清除，实际 ${JSON.stringify({ now: after1s.nowPlaying, motion: after1s.motionLabel, hud: after1s.hudStep })}`)
    await saveShot(page, '19-manual-target-stale.png', '修改目标 X 字段 1s 后：仍 stale、旧轨迹清除、求解按钮高亮可点（未自动规划）')
    // 播放 / 复位 / 时间轴交互均不应隐式求解
    await page.evaluate(() => document.querySelector('[data-testid="transport-play"]')?.click())
    await sleep(350)
    let probeAfterPlay = await readPlan(page)
    assert(probeAfterPlay.state === 'stale', `stale 时点击播放不应启动/求解，实际 ${probeAfterPlay.state}`)
    await loc(page, 'transport-reset').click()
    await sleep(350)
    probeAfterPlay = await readPlan(page)
    assert(probeAfterPlay.state === 'stale' && probeAfterPlay.revision === before.revision, `stale 时点击复位不应隐式求解，实际 ${probeAfterPlay.state}@${probeAfterPlay.revision}`)
    const track = await loc(page, 'timeline-track').boundingBox()
    if (track) {
      await page.mouse.click(track.x + track.width * 0.4, track.y + track.height / 2)
      await sleep(300)
    }
    const afterProbes = await readPlan(page)
    assert(afterProbes.state === 'stale' && afterProbes.revision === before.revision, `stale 时点击时间轴不应隐式求解，实际 ${afterProbes.state}@${afterProbes.revision}`)
    const log = await planMonitorStop(page)
    assertNoAutoReplan(log, before.revision, '目标字段修改后（含播放/复位/时间轴交互）', { expectSettling: false })
    await sleep(500)
    const afterLong = await readPlan(page)
    assert(afterLong.state === 'stale' && afterLong.revision === before.revision, `等待超过自动规划延迟后仍应 stale 且 rev 不变，实际 ${afterLong.state}@${afterLong.revision}`)
    results.manualSolve.staleWait = { state: afterLong.state, revision: afterLong.revision, nowPlaying: afterLong.nowPlaying, motionLabel: afterLong.motionLabel, playDisabled: afterLong.playDisabled }

    // 点击求解
    const solved = await solveAndWait(page, before.revision, '目标修改后 solve-plan')
    results.manualSolve.solved = { state: solved.state, revision: solved.revision, validated: solved.validated, revisionBefore: before.revision }
    const fieldsSolved = await readTargetFields(page)
    assert(Math.abs(fieldsSolved.x - nextX) <= 0.002, `求解后目标 X 应保持 ${nextX}，实际 ${fieldsSolved.x}`)
    await sleep(300)
    await saveShot(page, '20-manual-target-solved.png', '点击“求解轨迹”成功：ready、碰撞校验通过、planRevision +1，目标为新位置')

    // 2x 播放到结束
    await loc(page, 'speed-2').click()
    await sleep(80)
    await loc(page, 'transport-play').click()
    await page.waitForFunction(() => /RUNNING/i.test(document.querySelector('[data-testid="run-status"]')?.textContent || ''), null, { timeout: 10000 })
    const duringRun = await readPlan(page)
    assert(duringRun.state === 'ready', `播放中 plan 状态应保持 ready，实际 ${duringRun.state}`)
    await page.waitForFunction(() => /COMPLETE/i.test(document.querySelector('[data-testid="run-status"]')?.textContent || ''), null, { timeout: 120000 })
    const complete = await readPlan(page)
    const fieldsComplete = await readTargetFields(page)
    results.manualSolve.playback = { during: duringRun.runStatus, complete: complete.runStatus, time: complete.timelineTime, state: complete.state, revision: complete.revision }
    assert(/COMPLETE/i.test(complete.runStatus), `2x 播放应到达 COMPLETE，实际「${complete.runStatus}」`)
    assert(complete.state === 'ready', `播放到结束时应保持 ready（新目标轨迹可用），实际 ${complete.state} · ${complete.title || complete.text}`)
    assert(complete.revision === solved.revision, `播放不应改变 planRevision（${solved.revision}），实际 ${complete.revision}`)
    assert(Math.abs(fieldsComplete.x - nextX) <= 0.002, `播放完成后目标 X 应仍为 ${nextX}，实际 ${fieldsComplete.x}`)
    assert(!/00:00\.00\s*\/\s*00:00\.00/.test(complete.timelineTime), `播放完成后时间轴应有有效总时长，实际「${complete.timelineTime}」`)
    await saveShot(page, '21-manual-playback-complete.png', '新目标轨迹 2x 播放到 COMPLETE：新目标可用')
    assertClean('手动求解/播放后')
  }, { page })

  // =========================================================================
  // FB09 主题切换与双语切换
  // =========================================================================
  await step('FB09 主题切换（blueprint↔paper）与双语切换（zh↔en）至少各一次无异常', async () => {
    const errorsBefore = diag()
    const themeNow = await page.evaluate(() => document.documentElement.dataset.theme)
    assert(themeNow === 'blueprint', `主题切换测试前应为 blueprint，实际 ${themeNow}`)
    await loc(page, 'theme-switch').click()
    await page.waitForFunction(() => document.documentElement.dataset.theme === 'paper', null, { timeout: 5000 })
    await sleep(1100)
    const paperTheme = await page.evaluate(() => {
      const style = getComputedStyle(document.documentElement)
      return {
        theme: document.documentElement.dataset.theme,
        target: style.getPropertyValue('--scene-target').trim(),
        trajectory: style.getPropertyValue('--scene-trajectory').trim(),
        trajectoryHalo: style.getPropertyValue('--scene-trajectory-halo').trim(),
      }
    })
    assert(paperTheme.theme === 'paper', '点击主题按钮应切到 paper')
    assert(paperTheme.target.toLowerCase() === '#ffc853', `paper 主题 --scene-target 应为 #FFC853，实际 ${paperTheme.target}`)
    assert(paperTheme.trajectory.toLowerCase() === '#7a0c47', `paper 主题 --scene-trajectory 应为深洋红 #7A0C47，实际 ${paperTheme.trajectory}`)
    assert(paperTheme.trajectoryHalo.toLowerCase() === '#fffdf0', `paper 主题 --scene-trajectory-halo 应为亮色 #FFFDF0，实际 ${paperTheme.trajectoryHalo}`)
    await saveShot(page, '22-theme-paper.png', '主题切换：paper（纸面）主题全页渲染无异常')
    await loc(page, 'theme-switch').click()
    await page.waitForFunction(() => document.documentElement.dataset.theme === 'blueprint', null, { timeout: 5000 })
    await sleep(900)
    const backTheme = await page.evaluate(() => {
      const style = getComputedStyle(document.documentElement)
      return {
        theme: document.documentElement.dataset.theme,
        trajectory: style.getPropertyValue('--scene-trajectory').trim(),
        trajectoryHalo: style.getPropertyValue('--scene-trajectory-halo').trim(),
      }
    })
    assert(backTheme.theme === 'blueprint', '再次点击主题按钮应切回 blueprint')
    assert(backTheme.trajectory.toLowerCase() === '#ff5fd2', `blueprint 主题 --scene-trajectory 应为亮洋红 #FF5FD2，实际 ${backTheme.trajectory}`)
    assert(backTheme.trajectoryHalo.toLowerCase() === '#10171b', `blueprint 主题 --scene-trajectory-halo 应为深色 #10171B，实际 ${backTheme.trajectoryHalo}`)

    await loc(page, 'lang-en').click()
    await sleep(700)
    const english = await page.evaluate(() => ({
      plan: document.querySelector('[data-testid="plan-status"]')?.textContent?.replace(/\s+/g, ' ').trim() ?? '',
      solve: document.querySelector('[data-testid="solve-plan"]')?.textContent?.replace(/\s+/g, ' ').trim() ?? '',
      langPressed: document.querySelector('[data-testid="lang-en"]')?.getAttribute('aria-pressed'),
      body: document.body.innerText,
    }))
    assert(english.langPressed === 'true', `点击 EN 后 lang-en 应 aria-pressed=true，实际 ${english.langPressed}`)
    assert(/Solve plan/i.test(english.solve), `英文模式下 solve-plan 文案应为 “Solve plan”，实际「${english.solve}」`)
    assert(!/[\u4e00-\u9fff]/.test(english.solve), `英文模式下 solve-plan 不应残留中文，实际「${english.solve}」`)
    assert(!/\b(app|plan|timeline|selection)\.[A-Za-z]+/.test(english.body), '英文模式不应显示未翻译的 message key（如 app.xxx）')
    await saveShot(page, '23-lang-en.png', '双语切换：EN 英文模式（Solve plan 等文案）无异常')
    await loc(page, 'lang-zh').click()
    await sleep(700)
    const chinese = await page.evaluate(() => ({
      solve: document.querySelector('[data-testid="solve-plan"]')?.textContent?.replace(/\s+/g, ' ').trim() ?? '',
      langPressed: document.querySelector('[data-testid="lang-zh"]')?.getAttribute('aria-pressed'),
    }))
    assert(chinese.langPressed === 'true', '点击中文后 lang-zh 应 aria-pressed=true')
    assert(/求解轨迹/.test(chinese.solve), `中文模式下 solve-plan 文案应为 “求解轨迹”，实际「${chinese.solve}」`)
    results.themeLang = { paperTheme, backTheme, english: { plan: english.plan, solve: english.solve }, chinese }
    assert(diag().pageErrors.length === errorsBefore.pageErrors.length, `主题/双语切换不应新增 pageerror，实际 ${JSON.stringify(diag().pageErrors)}`)
    assert(diag().consoleErrors.length === errorsBefore.consoleErrors.length, `主题/双语切换不应新增 console.error，实际 ${JSON.stringify(diag().consoleErrors)}`)
    assertClean('主题/双语切换后')
  }, { page })

  // 释放主页面 WebGL 上下文后再开新页面（SwiftShader 下多页面常驻会拖慢加载）
  if (mainContext) {
    await mainContext.close().catch(() => {})
    mainContext = null
    currentPage = null
  }

  // =========================================================================
  // 新页面 B（1440×900）：TOP 阴影探针 + 传送带四向旋转 + 菜单
  // =========================================================================
  const openedB = await openPage(browser, { viewport: VIEWPORT, locale: 'zh-CN' })
  extraContexts.push(openedB.context)
  const pageB = openedB.page
  currentPage = pageB
  attachDiagnostics(pageB, report)
  await pageB.goto(url, { waitUntil: 'domcontentloaded', timeout: 60000 })
  await waitAppReady(pageB, 90000)
  const rectB = await readCanvasRect(pageB)
  results.canvasRectB = rectB
  const projectTopB = makeProjector(rectB, 'top')
  const projectIsoB = makeProjector(rectB, 'iso')

  // =========================================================================
  // FB10 TOP 视阴影跟随（旧阴影带清除 + 静态稳定）
  // =========================================================================
  await step('FB10 阴影（TOP）：拖动传送带前后旧阴影带清除/随动、拖动中多帧、沉降后静态连续帧稳定', async () => {
    const before = await readPlan(pageB)
    assert(before.state === 'ready', `TOP 阴影测试前应 ready，实际 ${before.state}`)
    await loc(pageB, 'view-top').click()
    await pageB.waitForFunction(() => document.querySelector('[data-testid="view-top"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 5000 })
    await sleep(1600)
    const topShadowOld = { name: 'topShadowOld', x: 700, y: 446, w: 240, h: 10 }
    const topContainer = { name: 'topContainer', x: 990, y: 430, w: 135, h: 130 }
    const topLeftTable = { name: 'topLeftTable', x: 380, y: 440, w: 140, h: 120 }
    const beforeFrames = []
    for (let index = 0; index < 3; index += 1) {
      beforeFrames.push(await capturePng(pageB))
      if (index < 2) await sleep(330)
    }
    const beforeStable = {
      f1: await analyzePair(pageB, beforeFrames[0], beforeFrames[1], [topShadowOld, topContainer, topLeftTable]),
      f2: await analyzePair(pageB, beforeFrames[1], beforeFrames[2], [topShadowOld, topContainer, topLeftTable]),
    }
    results.topShadow = { beforeStatic: { f1: beforeStable.f1.topShadowOld.meanAbsDiff, f2: beforeStable.f2.topShadowOld.meanAbsDiff, containerF1: beforeStable.f1.topContainer.meanAbsDiff, containerF2: beforeStable.f2.topContainer.meanAbsDiff } }
    assert(beforeStable.f1.topShadowOld.meanAbsDiff <= 1.2 && beforeStable.f2.topShadowOld.meanAbsDiff <= 1.2, `TOP 视拖动前阴影带静态帧应稳定（<=1.2），实际 ${beforeStable.f1.topShadowOld.meanAbsDiff} / ${beforeStable.f2.topShadowOld.meanAbsDiff}`)
    assert(beforeStable.f1.topContainer.meanAbsDiff <= 1.2 && beforeStable.f2.topContainer.meanAbsDiff <= 1.2, `TOP 视拖动前容器区静态帧应稳定（<=1.2），实际 ${beforeStable.f1.topContainer.meanAbsDiff} / ${beforeStable.f2.topContainer.meanAbsDiff}`)
    await saveCapture(report, '24-shadow-top-before.png', beforeFrames[0], 'TOP 视拖动前：传送带上方阴影带 + 容器阴影（静态）')

    const beforeSel = await readSelection(pageB)
    const beforeZ = beforeSel.position?.[2] ?? 0.36
    const start = projectTopB([0.9, 0.86, beforeZ])
    const end = projectTopB([0.9, 0.86, beforeZ + 0.16])
    await planMonitorStart(pageB)
    await pageB.mouse.move(start[0], start[1], { steps: 4 })
    await sleep(110)
    await pageB.mouse.down()
    await sleep(90)
    let midPng = null
    let midSelection = null
    let endSelection = null
    let endPng = null
    for (let index = 1; index <= 20; index += 1) {
      const u = index / 20
      await pageB.mouse.move(start[0] + (end[0] - start[0]) * u, start[1] + (end[1] - start[1]) * u)
      await sleep(16)
      if (index === 10) {
        await sleep(300)
        midSelection = await readSelection(pageB)
        midPng = await capturePng(pageB)
      }
    }
    await sleep(300)
    endSelection = await readSelection(pageB)
    endPng = await capturePng(pageB)
    await saveCapture(report, '25-shadow-top-during-mid.png', midPng, 'TOP 视拖动传送带中段（鼠标未松开）：阴影随带体/容器移动')
    await saveCapture(report, '26-shadow-top-during-end.png', endPng, 'TOP 视拖动传送带末段（鼠标未松开）')
    assert(midSelection && midSelection.name.includes('传送带') && endSelection && endSelection.name.includes('传送带'), `TOP 拖动中应保持选中传送带，实际 mid=${midSelection?.name} end=${endSelection?.name}`)
    const zMid = midSelection.position[2]
    const zEnd = endSelection.position[2]
    results.topShadow.drag = { beforeZ, zMid, zEnd }
    assert(zEnd - beforeZ >= 0.08, `TOP 拖动应使传送带沿 +Z 移动 ≥0.08 m，实际 ${beforeZ} → ${zEnd}`)
    assert(zMid > beforeZ + 0.01 && zMid < zEnd - 0.01, `TOP 拖动中段位置应递增，实际 ${beforeZ} / ${zMid} / ${zEnd}`)
    await pageB.mouse.up()
    await sleep(350)
    const stale = await waitStaleStable(pageB, 'TOP 拖动传送带后', { stableMs: 800, timeout: 30000 })
    const log = await planMonitorStop(pageB)
    assertNoAutoReplan(log, before.revision, 'TOP 拖动传送带后', { expectSettling: true })
    assert(stale.state === 'stale' && stale.revision === before.revision, `TOP 拖动后应 stale 且 rev 不变，实际 ${stale.state}@${stale.revision}`)
    await pageB.keyboard.press('Escape')
    await sleep(500)
    assert((await readSelection(pageB)).selected === false, 'TOP 拖动后 Esc 应清除选择')
    const afterFrames = []
    for (let index = 0; index < 3; index += 1) {
      afterFrames.push(await capturePng(pageB))
      if (index < 2) await sleep(330)
    }
    const afterStable = {
      f1: await analyzePair(pageB, afterFrames[0], afterFrames[1], [topShadowOld, topContainer, topLeftTable]),
      f2: await analyzePair(pageB, afterFrames[1], afterFrames[2], [topShadowOld, topContainer, topLeftTable]),
    }
    results.topShadow.afterStatic = { f1: afterStable.f1.topShadowOld.meanAbsDiff, f2: afterStable.f2.topShadowOld.meanAbsDiff, containerF1: afterStable.f1.topContainer.meanAbsDiff, containerF2: afterStable.f2.topContainer.meanAbsDiff }
    assert(afterStable.f1.topShadowOld.meanAbsDiff <= 1.2 && afterStable.f2.topShadowOld.meanAbsDiff <= 1.2, `TOP 视沉降后阴影带静态帧应稳定无闪烁（<=1.2），实际 ${afterStable.f1.topShadowOld.meanAbsDiff} / ${afterStable.f2.topShadowOld.meanAbsDiff}`)
    assert(afterStable.f1.topContainer.meanAbsDiff <= 1.2 && afterStable.f2.topContainer.meanAbsDiff <= 1.2, `TOP 视沉降后容器区静态帧应稳定无闪烁（<=1.2），实际 ${afterStable.f1.topContainer.meanAbsDiff} / ${afterStable.f2.topContainer.meanAbsDiff}`)
    await saveCapture(report, '27-shadow-top-after.png', afterFrames[0], 'TOP 视拖动沉降后（未选中）：传送带/容器与阴影已随动，旧阴影带清除，连续帧稳定')

    // 阴影跟随/旧阴影残影探测：旧阴影带（belt 后方台面）应随带体前移而变亮为台面；容器区前后与拖动中段应逐步变化
    const bandDiff = await analyzePair(pageB, beforeFrames[0], afterFrames[0], [topShadowOld, topContainer, topLeftTable])
    const midDiff = await analyzePair(pageB, beforeFrames[0], midPng, [topContainer])
    const midToAfter = await analyzePair(pageB, midPng, afterFrames[0], [topContainer])
    results.topShadow.band = bandDiff.topShadowOld
    results.topShadow.container = bandDiff.topContainer
    results.topShadow.midContainer = midDiff.topContainer
    results.topShadow.midToAfter = midToAfter.topContainer
    assert(
      bandDiff.topShadowOld.meanLumaB - bandDiff.topShadowOld.meanLumaA >= 8,
      `TOP 视拖动后旧阴影带应明显变亮（旧阴影随带体移走、无残影；亮度提升>=8），实际 ${bandDiff.topShadowOld.meanLumaA} → ${bandDiff.topShadowOld.meanLumaB}`,
      bandDiff.topShadowOld,
    )
    assert(bandDiff.topShadowOld.meanAbsDiff >= 6 && bandDiff.topShadowOld.changedRatio >= 0.5, `旧阴影带像素应明显变化（meanAbsDiff>=6, changed>=50%），实际 ${JSON.stringify(bandDiff.topShadowOld)}`)
    assert(bandDiff.topContainer.meanAbsDiff >= 8 && bandDiff.topContainer.changedRatio >= 0.2, `容器/阴影区拖动前后应明显变化（meanAbsDiff>=8, changed>=20%），实际 ${JSON.stringify(bandDiff.topContainer)}`)
    assert(midDiff.topContainer.meanAbsDiff >= 2 && midToAfter.topContainer.meanAbsDiff >= 2, `拖动中段帧应既不同于起点也不同于终点（阴影连续跟随），实际 before→mid=${midDiff.topContainer.meanAbsDiff} mid→after=${midToAfter.topContainer.meanAbsDiff}`)
    assert(bandDiff.topLeftTable.meanAbsDiff <= 0.8, `远离传送带的台面区域不应有阴影闪动/污染（meanAbsDiff<=0.8），实际 ${bandDiff.topLeftTable.meanAbsDiff}`)
    await noteCrop(pageB, beforeFrames[0], { x: 620, y: 340, w: 500, h: 290 }, '24a-shadow-top-before-zoom.png', 'TOP 阴影探针特写（拖动前，≥2.4×）', 2.4)
    await noteCrop(pageB, afterFrames[0], { x: 620, y: 340, w: 500, h: 290 }, '27a-shadow-top-after-zoom.png', 'TOP 阴影探针特写（拖动后，≥2.4×）', 2.4)

    const solved = await solveAndWait(pageB, before.revision, 'TOP 拖动后 solve-plan')
    results.topShadow.solved = { state: solved.state, revision: solved.revision, validated: solved.validated }
    // 回到 ISO 继续传送带旋转
    await loc(pageB, 'view-iso').click()
    await pageB.waitForFunction(() => document.querySelector('[data-testid="view-iso"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 5000 })
    await sleep(1400)
    assertClean('TOP 阴影探针后')
  }, { page: pageB })

  // =========================================================================
  // FB11 传送带四向旋转
  // =========================================================================
  await step('FB11 传送带：↑/↓ 忽略、←×4 四向循环回原朝向、→/← 反向、滚轮一步 90°；每次 stale(rev 不变)→solve ready(rev+1, validated)', async () => {
    // 先经对象行读取传送带当前位置（行点击仅选中，不改 plan），再 Esc 清空选择，
    // 之后验证“舞台左键点击带面选中传送带”（单击仅选中，不应 stale）。
    await loc(pageB, 'object-conveyor').click()
    await sleep(240)
    const rowSel = await readSelection(pageB)
    assert(rowSel.selected && rowSel.name.includes('传送带'), `行点击应选中传送带并读到位置，实际「${rowSel.name}」`)
    const zNow = rowSel.position[2]
    await pageB.keyboard.press('Escape')
    await sleep(280)
    assert((await readSelection(pageB)).selected === false, 'Esc 应清除选择（为舞台点选测试准备未选中状态）')
    // 点带面中部（x=0.85；避开 x=0.2 的目标圆环/菱形与标签）
    const beltPoint = projectIsoB([0.85, 0.86, zNow])
    const beforeClick = await readPlan(pageB)
    assert(beforeClick.state === 'ready', `传送带选中前应 ready，实际 ${beforeClick.state}`)
    await planMonitorStart(pageB)
    await pageB.mouse.click(beltPoint[0], beltPoint[1])
    await sleep(550)
    const clickLog = await planMonitorStop(pageB)
    let sel = await readSelection(pageB)
    assert(sel.selected && sel.name.includes('传送带'), `舞台左键点击带面应选中传送带，实际「${sel.name}」`)
    assert(clickLog.every((entry) => entry.revision === beforeClick.revision) && !clickLog.some((entry) => entry.state !== 'ready'), `舞台左键单击选中传送带不应改变 plan 状态/版本，实际 ${clickLog.map((e) => `${e.state}@${e.revision}`).join('→')}`, clickLog)
    let orient = await readOrientation(pageB)
    results.conveyor = { clickPoint: beltPoint, positionAfterSelect: sel.position, initial: orient }
    assert(orient && orient.ry !== null, `选中传送带应显示 RX/RY/RZ 朝向读数，实际 ${JSON.stringify(orient)}`)
    assert(orient.dataConveyorYaw !== null && orient.dataConveyorYaw !== undefined, `传送带 selection-orientation 应带 data-conveyor-yaw，实际 ${JSON.stringify(orient)}`)
    assert(Math.abs(angleDelta(orient.ry, 0)) <= 1.5, `传送带初始朝向 RY 应≈0°，实际 ${orient.ry}`)
    assert(Math.abs(Number(orient.dataConveyorYaw)) <= 1.5, `传送带初始 data-conveyor-yaw 应≈0，实际 ${orient.dataConveyorYaw}`)
    assert(Math.abs(Number(orient.dataRy) - orient.ry) <= 0.11, `data-ry(${orient.dataRy}) 应与 RY 文本读数(${orient.ry})一致`)
    results.conveyor.initialPosition = sel.position

    // ↑ 应被忽略：不改变 RY、不进入 stale/settling、rev 不变
    const beforeUp = await readPlan(pageB)
    await planMonitorStart(pageB)
    await pressKeyQuick(pageB, 'ArrowUp')
    await sleep(650)
    const logUp = await planMonitorStop(pageB)
    const orientUp = await readOrientation(pageB)
    const planUp = await readPlan(pageB)
    results.conveyor.arrowUp = { before: orient.ry, after: orientUp.ry, plan: { state: planUp.state, revision: planUp.revision }, states: logUp.map((e) => e.state) }
    assert(Math.abs(angleDelta(orientUp.ry, orient.ry)) <= 0.2, `传送带选中时 ↑ 应被忽略（RY 不变），实际 ${orient.ry} → ${orientUp.ry}`)
    assert(planUp.state === 'ready' && planUp.revision === beforeUp.revision, `↑ 被忽略时不应 stale/重规划，实际 ${planUp.state}@${planUp.revision}`)
    assert(!logUp.some((entry) => entry.state === 'stale' || entry.state === 'settling' || entry.state === 'planning'), `↑ 被忽略时不应有状态变化，实际 ${logUp.map((e) => e.state).join('→')}`, logUp)
    // 也验证 ↓ 忽略（仅记录，避免误触发滚动）
    await planMonitorStart(pageB)
    await pressKeyQuick(pageB, 'ArrowDown')
    await sleep(500)
    const logDown = await planMonitorStop(pageB)
    const orientDown = await readOrientation(pageB)
    const planDown = await readPlan(pageB)
    results.conveyor.arrowDown = { before: orient.ry, after: orientDown.ry, plan: { state: planDown.state, revision: planDown.revision }, states: logDown.map((e) => e.state) }
    assert(Math.abs(angleDelta(orientDown.ry, orient.ry)) <= 0.2 && planDown.state === 'ready', `传送带选中时 ↓ 应被忽略且不改变 plan，实际 RY ${orient.ry}→${orientDown.ry}, ${planDown.state}`)

    // ← ×4：四向循环（每次 +90°，最后一次回到初始朝向）
    const cycle = []
    let yaw = orient.ry
    let revision = (await readPlan(pageB)).revision
    for (let index = 1; index <= 4; index += 1) {
      const result = await rotateWithKey(pageB, 'ArrowLeft', { axis: 'ry', expectedDelta: 90, label: `传送带 ← 第${index}次（→${mod360(yaw + 90)}°）` })
      const expectedYaw = mod360(yaw + 90)
      assert(Math.abs(angleDelta(result.settled.ry, expectedYaw)) <= 2.0, `传送带 ← 第${index}次沉降后 RY 应≈${expectedYaw}°，实际 ${result.settled.ry}°`, result.settled)
      assert(result.settled.dataConveyorYaw !== null && Math.abs(angleDelta(Number(result.settled.dataConveyorYaw), expectedYaw)) <= 0.6, `传送带 ← 第${index}次 data-conveyor-yaw 应≈${expectedYaw}，实际 ${result.settled.dataConveyorYaw}`, result.settled)
      yaw = result.settled.ry
      cycle.push({ press: index, delta: result.immediate.delta, ry: result.settled.ry, yawData: result.settled.dataConveyorYaw, position: (await readSelection(pageB)).position })
      if (index === 1) await saveShot(pageB, '28-conveyor-yaw-90.png', '传送带 ← 一次：RY 90°，带体/容器/轨道整体旋转 90°（stale 待求解）')
      if (index === 2) await saveShot(pageB, '29-conveyor-yaw-180.png', '传送带 ← 二次：RY 180°（容器移到另一端）')
      if (index === 3) await saveShot(pageB, '30-conveyor-yaw-270.png', '传送带 ← 三次：RY 270°')
      const solved = await solveAndWait(pageB, result.before.revision, `传送带 ← 第${index}次后 solve-plan`)
      revision = solved.revision
      assert(Math.abs(angleDelta((await readOrientation(pageB)).ry, expectedYaw)) <= 2.0, `传送带 ← 第${index}次求解后 RY 应保持≈${expectedYaw}°`)
    }
    results.conveyor.cycle = cycle
    assert(Math.abs(angleDelta(yaw, orient.ry)) <= 2.0, `传送带 ←×4 后 RY 应回到原朝向 ${orient.ry}°（四向循环），实际 ${yaw}°`)

    // → 一次：反向 -90°（从 0 → 270/或 90 取决 mod）；再 ← 一次回 0
    const rightResult = await rotateWithKey(pageB, 'ArrowRight', { axis: 'ry', expectedDelta: -90, label: '传送带 → 一次（反向 -90°）' })
    const expectedAfterRight = mod360(orient.ry - 90)
    assert(Math.abs(angleDelta(rightResult.settled.ry, expectedAfterRight)) <= 2.0, `传送带 → 后 RY 应≈${expectedAfterRight}°，实际 ${rightResult.settled.ry}°`, rightResult.settled)
    let solved = await solveAndWait(pageB, rightResult.before.revision, '传送带 → 后 solve-plan')
    const leftResult = await rotateWithKey(pageB, 'ArrowLeft', { axis: 'ry', expectedDelta: 90, label: '传送带 ← 一次（回正向）' })
    assert(Math.abs(angleDelta(leftResult.settled.ry, orient.ry)) <= 2.0, `传送带 ← 后 RY 应回 ${orient.ry}°，实际 ${leftResult.settled.ry}°`, leftResult.settled)
    solved = await solveAndWait(pageB, leftResult.before.revision, '传送带 ← 回正后 solve-plan')
    results.conveyor.directionPair = { right: rightResult.settled, left: leftResult.settled }

    // 滚轮：传送带选中时一步 = 90°（不是 15°）
    const beforeWheel = await readPlan(pageB)
    const midCanvas = [rectB.x + Math.round(rectB.width * 0.78), rectB.y + Math.round(rectB.height * 0.62)]
    await pageB.mouse.move(midCanvas[0], midCanvas[1], { steps: 3 })
    await sleep(100)
    await planMonitorStart(pageB)
    const wheel1 = await sampleOrientationChange(pageB, () => pageB.mouse.wheel(0, -120), { axis: 'ry', expectedAbs: 90, tolerance: 1.0, label: '传送带滚轮上滚（应为 90°）' })
    let staleW = await waitStaleStable(pageB, '传送带滚轮上滚', { stableMs: 650, timeout: 30000 })
    let logW = await planMonitorStop(pageB)
    assertNoAutoReplan(logW, beforeWheel.revision, '传送带滚轮上滚', { expectSettling: true })
    let settledW = await readOrientation(pageB)
    const wheelSign = Math.sign(wheel1.delta)
    assert(Math.abs(angleDelta(settledW.ry, mod360(orient.ry + wheelSign * 90))) <= 2.0, `传送带滚轮一步后 RY 应≈${mod360(orient.ry + wheelSign * 90)}°，实际 ${settledW.ry}°`, settledW)
    const solvedW = await solveAndWait(pageB, beforeWheel.revision, '传送带滚轮上滚后 solve-plan')
    results.conveyor.wheel = { delta: wheel1.delta, sign: wheelSign, settled: settledW, revision: solvedW.revision }
    assertClean('传送带旋转/求解后')
  }, { page: pageB })

  // =========================================================================
  // FB12 传送带舞台右键菜单（仅旋转、无删除）
  // =========================================================================
  await step('FB12 传送带舞台右键菜单：仅“旋转 90°”、无删除；旋转后 stale→solve', async () => {
    const sel = await readSelection(pageB)
    const yawNow = (await readOrientation(pageB)).ry
    const pos = sel.position
    // 点击/右键带体中心（pivot）以命中传送带；若当前 yaw=0 可直接点 pivot 投影
    const beltCenter = projectIsoB([pos[0], 0.86, pos[2]])
    const before = await readPlan(pageB)
    assert(before.state === 'ready', `传送带菜单测试前应 ready，实际 ${before.state}`)
    // 右键带体中心（若未命中会落到已选中的传送带回退，同样打开菜单）
    await pageB.mouse.click(beltCenter[0], beltCenter[1], { button: 'right' })
    await loc(pageB, 'stage-context-menu').waitFor({ state: 'visible', timeout: 4000 })
    await sleep(180)
    const menuText = (await loc(pageB, 'stage-context-menu').innerText()).replace(/\s+/g, ' ').trim()
    const hasRotate = await exists(pageB, 'stage-context-rotate')
    const hasDelete = await exists(pageB, 'stage-context-delete')
    results.conveyor.menu = { text: menuText, hasRotate, hasDelete, beltCenter, selection: await readSelection(pageB) }
    assert(hasRotate, `传送带舞台菜单应提供 stage-context-rotate，实际 ${menuText}`)
    assert(!hasDelete, '传送带舞台菜单不应提供删除（stage-context-delete 不存在）')
    assert(/C-01|传送带/.test(menuText) && /旋转\s*90°|Rotate\s*90°/.test(menuText), `传送带舞台菜单应显示 C-01/传送带 与“旋转 90°”，实际「${menuText}」`)
    assert((await readSelection(pageB)).name.includes('传送带'), `菜单应作用于传送带，实际选中「${(await readSelection(pageB)).name}」`)
    assert((await readPlan(pageB)).state === 'ready', '打开传送带右键菜单不应改变 ready')
    await saveShot(pageB, '31-conveyor-stage-menu.png', '传送带舞台右键菜单：仅“旋转 90°”，无删除项')
    await planMonitorStart(pageB)
    const menuRotate = await sampleOrientationChange(pageB, () => loc(pageB, 'stage-context-rotate').click(), {
      axis: 'ry',
      expectedAbs: 90,
      expectedSign: 1,
      tolerance: 1.5,
      label: '传送带菜单旋转 90°',
    })
    const immediate = menuRotate.firstChanged
    assert(Math.abs(menuRotate.delta - 90) <= 1.5, `传送带菜单“旋转 90°”应立即 RY +90°，实际 ${menuRotate.delta.toFixed(2)}°`)
    await loc(pageB, 'stage-context-menu').waitFor({ state: 'hidden', timeout: 3000 })
    const stale = await waitStaleStable(pageB, '传送带菜单旋转', { stableMs: 700, timeout: 30000 })
    const log = await planMonitorStop(pageB)
    assertNoAutoReplan(log, before.revision, '传送带菜单旋转', { expectSettling: true })
    assert(stale.state === 'stale' && stale.revision === before.revision, `传送带菜单旋转后应 stale 且 rev 不变，实际 ${stale.state}@${stale.revision}`)
    const settled = await readOrientation(pageB)
    assert(Math.abs(angleDelta(settled.ry, mod360(yawNow + 90))) <= 2.0, `传送带菜单旋转沉降后 RY 应≈${mod360(yawNow + 90)}°，实际 ${settled.ry}°`)
    results.conveyor.menu.rotated = { immediate: immediate.ry, settled: settled.ry }
    const solved = await solveAndWait(pageB, before.revision, '传送带菜单旋转后 solve-plan')
    results.conveyor.menu.solved = { state: solved.state, revision: solved.revision, validated: solved.validated }
    assertClean('传送带菜单旋转/求解后')
  }, { page: pageB })

  // 释放页面 B 的 WebGL 上下文后再开移动端页面
  await openedB.context.close().catch(() => {})
  currentPage = null

  // =========================================================================
  // FB13 移动端 390×844
  // =========================================================================
  const openedC = await openPage(browser, { viewport: { width: 390, height: 844 }, deviceScaleFactor: 1, locale: 'zh-CN' })
  extraContexts.push(openedC.context)
  const pageC = openedC.page
  currentPage = pageC
  attachDiagnostics(pageC, report)
  await pageC.goto(url, { waitUntil: 'domcontentloaded', timeout: 60000 })
  await waitAppReady(pageC, 90000)
  const rectC = await readCanvasRect(pageC)
  results.mobile = { canvasRect: rectC }
  const projectIsoC = makeProjector(rectC, 'iso')

  await step('FB13 移动端 390×844：无横向溢出、舞台与求解按钮可见可用、stale→solve-plan→ready', async () => {
    const initial = await readPlan(pageC)
    assert(initial.state === 'ready', `移动端初始应 ready，实际 ${initial.state}`)
    const layout = await pageC.evaluate(() => {
      const rect = (id) => {
        const node = document.querySelector(`[data-testid="${id}"]`)
        if (!node) return null
        const box = node.getBoundingClientRect()
        return { x: Math.round(box.x), y: Math.round(box.y), w: Math.round(box.width), h: Math.round(box.height), inViewport: box.x >= -1 && box.y >= -1 && box.right <= window.innerWidth + 1 && box.bottom <= window.innerHeight + 1 }
      }
      const canvas = document.querySelector('canvas.simulation-canvas')?.getBoundingClientRect()
      return {
        innerWidth: window.innerWidth,
        innerHeight: window.innerHeight,
        scrollWidth: document.documentElement.scrollWidth,
        bodyScrollWidth: document.body.scrollWidth,
        canvas: canvas ? { x: Math.round(canvas.x), y: Math.round(canvas.y), w: Math.round(canvas.width), h: Math.round(canvas.height) } : null,
        solve: rect('solve-plan'),
        planStatus: rect('plan-status'),
        transportPlay: rect('transport-play'),
      }
    })
    results.mobile.layout = layout
    assert(layout.innerWidth === 390 && layout.innerHeight === 844, `移动端视口应为 390×844，实际 ${layout.innerWidth}×${layout.innerHeight}`)
    assert(layout.scrollWidth <= layout.innerWidth + 1, `移动端不应横向溢出：scrollWidth=${layout.scrollWidth} vs innerWidth=${layout.innerWidth}`)
    assert(layout.bodyScrollWidth <= layout.innerWidth + 1, `移动端 body 不应横向溢出：${layout.bodyScrollWidth} vs ${layout.innerWidth}`)
    assert(layout.canvas && layout.canvas.w >= 300 && layout.canvas.h >= 300, `移动端舞台 canvas 应可见且足够大，实际 ${JSON.stringify(layout.canvas)}`)
    assert(layout.solve && layout.solve.w > 0 && layout.solve.h > 0 && layout.solve.inViewport, `移动端求解按钮应可见且在视口内，实际 ${JSON.stringify(layout.solve)}`)
    assert(initial.solve?.disabled === false, `移动端 ready 时求解按钮应可点击，实际 disabled=${initial.solve?.disabled}`)
    await saveShot(pageC, '32-mobile-390x844-ready.png', '移动端 390×844 初始 ready：舞台与“求解轨迹”按钮可见可用，无横向溢出')

    // 真实点选传送带（舞台带面）→ → 一次（-90°）→ stale → solve-plan 可用 → ready
    const beltPoint = projectIsoC([0.9, 0.86, 0.36])
    await pageC.mouse.click(beltPoint[0], beltPoint[1])
    await sleep(550)
    let sel = await readSelection(pageC)
    results.mobile.beltClick = { point: beltPoint, selection: sel.name }
    assert(sel.selected && sel.name.includes('传送带'), `移动端舞台点击带面应选中传送带（点 ${beltPoint.join(',')}），实际「${sel.name}」`)
    const before = await readPlan(pageC)
    assert(before.state === 'ready', `移动端点选传送带后应仍 ready，实际 ${before.state}`)
    await planMonitorStart(pageC)
    await pressKeyQuick(pageC, 'ArrowRight')
    await sleep(220)
    const stale = await waitStaleStable(pageC, '移动端传送带 → 旋转', { stableMs: 750, timeout: 30000 })
    const log = await planMonitorStop(pageC)
    assertNoAutoReplan(log, before.revision, '移动端传送带 → 旋转', { expectSettling: true })
    const yawAfter = (await readOrientation(pageC)).ry
    assert(Math.abs(angleDelta(yawAfter, 0 - 90)) <= 2.0, `移动端传送带 → 旋转后 RY 应≈270°，实际 ${yawAfter}°`)
    const stalePlan = await readPlan(pageC)
    assert(stalePlan.state === 'stale' && stalePlan.revision === before.revision, `移动端旋转后应 stale 且 rev 不变，实际 ${stalePlan.state}@${stalePlan.revision}`)
    assert(stalePlan.solve?.disabled === false && stalePlan.solve?.visible === true, `移动端 stale 时求解按钮应可见且可点击，实际 ${JSON.stringify(stalePlan.solve)}`)
    const staleSolveInViewport = await pageC.evaluate(() => {
      const box = document.querySelector('[data-testid="solve-plan"]')?.getBoundingClientRect()
      return box ? box.x >= 0 && box.y >= 0 && box.right <= innerWidth + 1 && box.bottom <= innerHeight + 1 : false
    })
    assert(staleSolveInViewport, '移动端 stale 时求解按钮应在视口内')
    await saveShot(pageC, '33-mobile-390x844-stale.png', '移动端旋转传送带后 stale：求解按钮可见可点，无横向溢出')
    const solved = await solveAndWait(pageC, before.revision, '移动端 stale 后 solve-plan')
    const layoutAfter = await pageC.evaluate(() => ({ scrollWidth: document.documentElement.scrollWidth, innerWidth: window.innerWidth }))
    assert(layoutAfter.scrollWidth <= layoutAfter.innerWidth + 1, `移动端求解后仍不应横向溢出：${layoutAfter.scrollWidth} vs ${layoutAfter.innerWidth}`)
    results.mobile.solve = { state: solved.state, revision: solved.revision, validated: solved.validated, yaw: yawAfter }
    await sleep(300)
    await saveShot(pageC, '34-mobile-390x844-solved.png', '移动端点击“求解轨迹”后 ready、碰撞校验通过（rev+1）')
    assertClean('移动端走查后')
  }, { page: pageC })

  // =========================================================================
  // FB14 全流程诊断
  // =========================================================================
  await step('FB14 全流程诊断：0 pageerror、0 应用 console.error、0 HTTP/资源失败', async () => {
    assertClean('全流程结束')
    results.diagnostics = diag()
    results.consoleIgnored = [...report.consoleIgnored]
  })
} catch (error) {
  lastGotoFailure = error
  report.failures.push({ step: 'FATAL', message: String(error?.message || error), details: String(error?.stack || error) })
  report.steps.push({ name: 'FATAL（脚本/环境异常）', ok: false, ms: 0, error: String(error?.stack || error) })
  console.error('FATAL', error)
} finally {
  try {
    if (currentPage && !currentPage.isClosed() && report.failures.length > 0) {
      const png = await capturePng(currentPage)
      await saveCapture(report, 'FAIL-final-state.png', png, '脚本结束时的页面现场')
    }
  } catch {
    /* ignore */
  }
  for (const context of extraContexts) await context.close().catch(() => {})
  if (mainContext) await mainContext.close().catch(() => {})
  if (browser) await browser.close().catch(() => {})
  const failedSteps = report.steps.filter((item) => !item.ok).map((item) => item.name)
  const passedSteps = report.steps.filter((item) => item.ok).length
  report.summary = {
    steps: report.steps.length,
    passed: passedSteps,
    failed: report.steps.length - passedSteps,
    failedSteps,
    assertions: report.assertions.length,
    passedAssertions: report.assertions.filter((item) => item.passed).length,
    failedAssertions: report.assertions.filter((item) => !item.passed).length,
    screenshots: report.screenshots.length,
    failures: report.failures.length,
    diagnostics: diag(),
  }
  if (failedSteps.length === 0 && report.failures.length === 0) report.notes.push('全部走查步骤通过。')
  // 关键读数/探针数据（供验收记录引用，不参与 pass/fail 判定）
  report.results = results
  await saveReport(report, jsonPath)
  console.log('\n================ browser-feedback summary ================')
  console.log(JSON.stringify(report.summary, null, 2))
  if (report.failures.length > 0) {
    for (const failure of report.failures) console.log(`FAILED: ${failure.step} :: ${failure.message}`)
  }
  console.log(`report: ${jsonPath}`)
  console.log(`screenshots: ${outDir}`)
  process.exitCode = report.ok ? 0 : 1
  if (lastGotoFailure && report.failures.length === 0) process.exitCode = 1
}
