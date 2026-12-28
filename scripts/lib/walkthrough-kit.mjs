/**
 * SeekDelta 浏览器走查 / CUA 走查共用的测试工具。
 *
 * 约束：
 * - 不修改业务源码；只读取 DOM、Canvas 截图和渲染源中的相机常量用于投影。
 * - 所有断言基于真实运行结果；不得为通过而放宽业务断言。
 * - 截图目录、JSON 结果由调用脚本决定。
 */
import { chromium } from 'playwright-core'
import { existsSync, readFileSync } from 'node:fs'
import { mkdir, writeFile } from 'node:fs/promises'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import { PerspectiveCamera, Vector3 } from 'three'

export const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..', '..')
export const DEFAULT_APP_URL = process.env.APP_URL || 'http://127.0.0.1:5690/'
export const DEFAULT_BROWSER_PATH =
  process.env.BROWSER_PATH || 'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe'
export const VIEWPORT = { width: 1440, height: 900 }
export const LAUNCH_ARGS = [
  '--use-angle=swiftshader',
  '--enable-webgl',
  '--ignore-gpu-blocklist',
  '--enable-unsafe-swiftshader',
]

export const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms))
export const pad2 = (value) => String(value).padStart(2, '0')

/** 启动真实 Edge 无头浏览器（WebGL2 via SwiftShader）。 */
export async function launchBrowser() {
  return chromium.launch({
    executablePath: DEFAULT_BROWSER_PATH,
    headless: process.env.HEADED !== '1',
    args: LAUNCH_ARGS,
  })
}

export async function openPage(browser, options = {}) {
  const context = await browser.newContext({
    viewport: options.viewport ?? VIEWPORT,
    deviceScaleFactor: options.deviceScaleFactor ?? 1,
    locale: options.locale ?? 'zh-CN',
    colorScheme: 'dark',
  })
  const page = await context.newPage()
  return { context, page }
}

export function createReport({ name, url = DEFAULT_APP_URL, outDir, jsonPath }) {
  return {
    name,
    url,
    outDir,
    jsonPath,
    startedAt: new Date().toISOString(),
    environment: {
      node: process.version,
      platform: `${process.platform}-${process.arch}`,
      browser: DEFAULT_BROWSER_PATH,
      headless: process.env.HEADED !== '1',
      viewport: { ...VIEWPORT },
    },
    steps: [],
    assertions: [],
    console: [],
    consoleIgnored: [],
    httpErrors: [],
    pageErrors: [],
    screenshots: [],
    failures: [],
    notes: [],
  }
}

export function createAssert(report) {
  return function assert(condition, message, details) {
    if (!condition) {
      const error = new Error(message)
      error.details = details
      throw error
    }
    report.assertions.push({ message, passed: true })
  }
}

export async function runStep(report, name, fn) {
  const started = Date.now()
  try {
    await fn()
    report.steps.push({ name, ok: true, ms: Date.now() - started })
    console.log(`PASS  ${name} (${Date.now() - started} ms)`)
  } catch (error) {
    report.steps.push({ name, ok: false, ms: Date.now() - started, error: String(error?.stack || error) })
    report.failures.push({ step: name, message: String(error?.message || error), details: error?.details ?? null })
    console.error(`FAIL  ${name}: ${error?.message || error}`)
    throw error
  }
}

/** 监听 pageerror / console.error / HTTP 4xx-5xx；仅把 favicon.ico 404 归入环境噪声并单独记录。 */
export function attachDiagnostics(page, report) {
  page.on('pageerror', (error) => {
    report.pageErrors.push(error.message)
    report.console.push(`[pageerror] ${error.message}`)
  })
  page.on('console', (message) => {
    if (message.type() !== 'error') return
    const text = message.text()
    const location = message.location?.() ?? {}
    const locationUrl = location.url || ''
    if (/favicon\.ico/.test(locationUrl) || /favicon\.ico/.test(text)) {
      report.consoleIgnored.push(`[favicon] ${text} (${locationUrl})`)
      return
    }
    report.console.push(`[console.error] ${text}${locationUrl ? ` @ ${locationUrl}` : ''}`)
  })
  page.on('response', (response) => {
    if (response.status() >= 400) {
      const url = response.url()
      if (/favicon\.ico/.test(url)) {
        report.consoleIgnored.push(`[http ${response.status()}] ${url}`)
        return
      }
      report.httpErrors.push({ url, status: response.status() })
    }
  })
  page.on('requestfailed', (request) => {
    const url = request.url()
    if (/favicon\.ico/.test(url)) return
    report.httpErrors.push({ url, status: 'requestfailed', error: request.failure()?.errorText ?? '' })
  })
}

export async function saveReport(report, jsonPath = report.jsonPath) {
  report.finishedAt = new Date().toISOString()
  report.ok =
    report.failures.length === 0 &&
    report.pageErrors.length === 0 &&
    report.console.length === 0 &&
    report.httpErrors.length === 0
  if (jsonPath) {
    await mkdir(path.dirname(jsonPath), { recursive: true })
    await writeFile(jsonPath, JSON.stringify(report, null, 2), 'utf8')
  }
  return report
}

// ---------------------------------------------------------------------------
// DOM 读取
// ---------------------------------------------------------------------------

export const tid = (id) => `[data-testid="${id}"]`
export const loc = (page, id) => page.locator(tid(id)).first()
export const locAll = (page, id) => page.locator(tid(id))

export async function exists(page, id) {
  return (await locAll(page, id).count()) > 0
}

export async function textOf(page, id, timeout = 8000) {
  const target = loc(page, id)
  await target.waitFor({ state: 'attached', timeout })
  return ((await target.innerText()) || '').replace(/\s+/g, ' ').trim()
}

export async function attrOf(page, id, name, timeout = 8000) {
  const target = loc(page, id)
  await target.waitFor({ state: 'attached', timeout })
  return target.getAttribute(name)
}

export async function allTextOf(page, id) {
  const texts = await locAll(page, id).allInnerTexts()
  return texts.map((text) => String(text || '').replace(/\s+/g, ' ').trim())
}

export async function countOf(page, selector) {
  return page.locator(selector).count()
}

export function parseNumbers(text) {
  return [...String(text || '').matchAll(/-?\d+(?:\.\d+)?/g)].map((match) => Number(match[0]))
}

export async function screenshot(page, report, name, options = {}) {
  const outDir = report.outDir
  await mkdir(outDir, { recursive: true })
  const file = path.join(outDir, name)
  await page.screenshot({ path: file, ...options })
  const entry = { name, note: options.note ?? '' }
  delete entry.note
  report.screenshots.push(options.note ? { name, note: options.note } : { name })
  return file
}

/** 把已捕获的 PNG buffer 落盘为证据并登记到 report.screenshots（避免为留证重复截图）。 */
export async function saveCapture(report, name, buffer, note = '') {
  await mkdir(report.outDir, { recursive: true })
  await writeFile(path.join(report.outDir, name), buffer)
  report.screenshots.push(note ? { name, note } : { name })
  return name
}

// ---------------------------------------------------------------------------
// 等待与状态读取
// ---------------------------------------------------------------------------

export async function waitAppReady(page, timeout = 40000) {
  await page.waitForSelector('canvas.simulation-canvas', { timeout })
  await page.waitForFunction(
    () => {
      const state = document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state')
      return state === 'ready' || state === 'error'
    },
    null,
    { timeout },
  )
  await sleep(700)
}

export async function planSnapshot(page) {
  return page.evaluate(() => {
    const clean = (node) => (node?.textContent || '').replace(/\s+/g, ' ').trim()
    const badge = document.querySelector('[data-testid="plan-status"]')
    const validationNode = document.querySelector('[data-testid="plan-validation"]')
    const title = badge?.getAttribute('title') || ''
    return {
      state: badge?.getAttribute('data-state') ?? '',
      revision: Number(badge?.getAttribute('data-plan-revision') ?? 0),
      title,
      text: clean(badge),
      validation: validationNode
        ? {
            validated: validationNode.getAttribute('data-validated') === 'true',
            raw: validationNode.getAttribute('data-validated'),
            text: clean(validationNode),
          }
        : null,
      planError: title,
    }
  })
}

export async function waitPlanState(page, states, timeout = 40000) {
  await page.waitForFunction(
    (expected) => expected.includes(document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') || ''),
    states,
    { timeout },
  )
  return planSnapshot(page)
}

/**
 * 等待一次新的求解完成（revision 增加且到达 ready/error）。
 * 场景修改/旋转/拖拽/换臂/宽度变化都会触发 settle 或 planning，再递增 revision。
 */
export async function waitReplan(page, revBefore, options = {}) {
  const { timeout = 60000, expect = 'ready' } = options
  await page.waitForFunction(
    (rev) => {
      const badge = document.querySelector('[data-testid="plan-status"]')
      if (!badge) return false
      const state = badge.getAttribute('data-state')
      const revision = Number(badge.getAttribute('data-plan-revision') || 0)
      return (state === 'ready' || state === 'error') && revision > rev
    },
    revBefore,
    { timeout },
  )
  const snap = await planSnapshot(page)
  if (expect === 'ready') {
    if (snap.state !== 'ready') {
      const error = new Error(
        `动态规划应成功，实际 ${snap.state} · ${snap.title || snap.text || '无错误详情'}`,
      )
      error.details = snap
      throw error
    }
  } else if (expect === 'error' && snap.state !== 'error') {
    const error = new Error(`期望规划失败，实际 ${snap.state} · ${snap.title || snap.text}`)
    error.details = snap
    throw error
  }
  return snap
}

export async function waitFor(page, fn, options = {}) {
  const { timeout = 30000, arg = null } = options
  await page.waitForFunction(fn, arg, { timeout })
}

export async function readSelection(page) {
  const raw = await page.evaluate(() => {
    const clean = (node) => (node?.textContent || '').replace(/\s+/g, ' ').trim()
    const pick = (id) => document.querySelector(`[data-testid="${id}"]`)
    const nameNode = pick('selection-name')
    if (!nameNode) return { selected: false }
    const posNode = pick('selection-position')
    const oriNode = pick('selection-orientation')
    const lockNode = pick('selection-lock-state')
    const countNode = pick('selection-container-count')
    const panel = pick('selection-panel')
    const numbers = (text) => [...String(text || '').matchAll(/-?\d+(?:\.\d+)?/g)].map((match) => Number(match[0]))
    return {
      selected: true,
      name: clean(nameNode),
      badge: clean(pick('selection-badge')),
      positionText: clean(posNode),
      position: posNode ? numbers(clean(posNode)) : null,
      orientationText: clean(oriNode),
      orientation: oriNode ? numbers(clean(oriNode)) : null,
      hint: clean(pick('selection-hint')),
      lockState: lockNode ? lockNode.getAttribute('data-locked') : null,
      lockText: clean(lockNode),
      containerCount: countNode
        ? countNode.getAttribute('data-count') !== null
          ? Number(countNode.getAttribute('data-count'))
          : numbers(clean(countNode))[0] ?? null
        : null,
      containerText: clean(countNode),
      rotationMode: panel ? panel.getAttribute('data-rotating') === 'true' : false,
    }
  })
  if (!raw.selected) {
    return {
      selected: false,
      name: '',
      badge: '',
      position: null,
      orientation: null,
      hint: '',
      lockState: null,
      lockText: '',
      containerCount: null,
      rotationMode: false,
    }
  }
  return raw
}

/**
 * 目标字段 testid 兼容：契约写作 `target-yaw`，当前 UI 实际渲染 `target-yawDeg`。
 * 两者任一存在即可读取（已把该契约偏差单独记录并回报 lead/ui）。
 */
export async function targetFieldTestId(page, field, suffix = '') {
  const candidates = field === 'yaw' ? ['target-yaw', 'target-yawDeg'] : [`target-${field}`]
  const found = await page.evaluate(
    ({ candidates, suffix }) => candidates.find((candidate) => document.querySelector(`[data-testid="${candidate}${suffix}"]`)) ?? null,
    { candidates, suffix },
  )
  return `${found ?? candidates[0]}${suffix}`
}

export async function readTargetFields(page) {
  return page.evaluate(() => {
    const read = (id) => {
      const node = document.querySelector(`[data-testid="${id}"]`)
      return node ? Number(node.value) : Number.NaN
    }
    const yaw = document.querySelector('[data-testid="target-yaw"]') ?? document.querySelector('[data-testid="target-yawDeg"]')
    return {
      x: read('target-x'),
      y: read('target-y'),
      z: read('target-z'),
      yaw: yaw ? Number(yaw.value) : Number.NaN,
    }
  })
}

export async function readJoints(page) {
  return page.evaluate(() => {
    const inputs = [...document.querySelectorAll('[data-testid^="joint-"][data-testid$="-number"]')]
    return inputs
      .map((input) => {
        const match = /^joint-(.+)-number$/.exec(input.getAttribute('data-testid') || '')
        return { id: match?.[1] ?? '', value: Number(input.value) }
      })
      .filter((item) => Number.isFinite(item.value))
  })
}

export async function readRobotChrome(page) {
  return page.evaluate(() => {
    const text = (selector) => (document.querySelector(selector)?.textContent || '').replace(/\s+/g, ' ').trim()
    return {
      title: document.title,
      brand: text('[data-testid="robot-brand"]') || text('.brand-name'),
      brandName: text('.brand-name'),
      solver: [...document.querySelectorAll('.meta-cell')].map((el) => el.textContent.replace(/\s+/g, ' ').trim()).join(' | '),
      hud: text('.hud-kicker'),
      robotCurrentName: text('[data-testid="robot-current-name"]'),
      theme: document.documentElement.dataset.theme || '',
    }
  })
}

/** 舞台 DOM 可观测状态：标签可见性与当前机械臂 id（SimulationStage 暴露的 data 属性）。 */
export async function readStageFlags(page) {
  return page.evaluate(() => {
    const stage = document.querySelector('.simulation-stage')
    return {
      labelsVisible: stage?.getAttribute('data-labels-visible') ?? null,
      robotId: stage?.getAttribute('data-robot-id') ?? null,
      canvas: (() => {
        const rect = document.querySelector('canvas.simulation-canvas')?.getBoundingClientRect()
        return rect ? { x: rect.x, y: rect.y, width: rect.width, height: rect.height } : null
      })(),
    }
  })
}

export async function readContainerCounts(page) {
  const all = await allTextOf(page, 'container-count')
  return { texts: all, numbers: all.map((text) => parseNumbers(text)[0] ?? null) }
}

/** 传送带行内 OUT 计数与舞台读数的综合读数（data-count 与文本都要一致）。 */
export async function readContainerState(page) {
  return page.evaluate(() => {
    const nodes = [...document.querySelectorAll('[data-testid="container-count"]')]
    return nodes.map((node) => ({
      text: (node.textContent || '').replace(/\s+/g, ' ').trim(),
      dataCount: node.getAttribute('data-count'),
      inRow: Boolean(node.closest('.object-row')),
    }))
  })
}

export async function readBox(page, selector) {
  return page.evaluate((sel) => {
    const element = document.querySelector(sel)
    if (!element) return null
    const rect = element.getBoundingClientRect()
    return {
      x: Math.round(rect.x),
      y: Math.round(rect.y),
      width: Math.round(rect.width),
      height: Math.round(rect.height),
      top: Math.round(rect.top),
      bottom: Math.round(rect.bottom),
      left: Math.round(rect.left),
      right: Math.round(rect.right),
    }
  }, selector)
}

export async function readTargetRanges(page) {
  return page.evaluate(() => {
    const fields = ['x', 'y', 'z', 'yaw']
    const ranges = {}
    for (const field of fields) {
      const candidates = field === 'yaw' ? ['target-yaw-range', 'target-yawDeg-range'] : [`target-${field}-range`]
      const node = candidates.map((id) => document.querySelector(`[data-testid="${id}"]`)).find(Boolean)
      if (!node) continue
      ranges[field] = { min: Number(node.getAttribute('min')), max: Number(node.getAttribute('max')), step: Number(node.getAttribute('step')) }
    }
    return ranges
  })
}

export async function readCanvasRect(page) {
  return page.evaluate(() => {
    const rect = document.querySelector('canvas.simulation-canvas').getBoundingClientRect()
    return { x: rect.x, y: rect.y, width: rect.width, height: rect.height }
  })
}

// ---------------------------------------------------------------------------
// 相机投影（仅用于真实鼠标拖拽/像素区域定位；不改业务代码）
// ---------------------------------------------------------------------------

function parseTriple(text) {
  return text.split(',').map((value) => Number(value.trim()))
}

/**
 * 读取默认 iso 相机。优先读取渲染源中的 CAMERA_PRESETS / fov，允许环境变量覆盖：
 * CUA_CAMERA_ISO="px,py,pz,tx,ty,tz,fov"
 * 注意：宽台面会改变相机距离；需要投影的拖拽步骤应保持默认台面并先 resetViewIso。
 */
export function loadCamera() {
  let camera = { fov: 35, position: [1.95, 2.22, 4.25], target: [0.1, 1.0, 0.04] }
  const file = path.join(ROOT, 'src', 'rendering', 'WorkcellScene.ts')
  if (existsSync(file)) {
    const source = readFileSync(file, 'utf8')
    const fovMatch = /new PerspectiveCamera\(\s*([\d.]+)/.exec(source)
    if (fovMatch) camera.fov = Number(fovMatch[1])
    const isoMatch = /iso:\s*\{\s*position:\s*\[([^\]]+)\],\s*target:\s*\[([^\]]+)\]\s*\}/.exec(source)
    if (isoMatch) {
      const position = parseTriple(isoMatch[1])
      const target = parseTriple(isoMatch[2])
      if (position.every(Number.isFinite) && target.every(Number.isFinite)) {
        camera = { ...camera, position, target }
      }
    }
  }
  const override = process.env.CUA_CAMERA_ISO
  if (override) {
    const values = override.split(',').map((value) => Number(value.trim()))
    if (values.length >= 7 && values.every(Number.isFinite)) {
      camera = { position: values.slice(0, 3), target: values.slice(3, 6), fov: values[6] }
    }
  }
  return camera
}

export function makeProjector(rect, camera = loadCamera()) {
  const cam = new PerspectiveCamera(camera.fov, rect.width / rect.height, 0.05, 60)
  cam.position.set(...camera.position)
  cam.lookAt(...camera.target)
  cam.updateMatrixWorld()
  cam.updateProjectionMatrix()
  return function project(world) {
    const projected = new Vector3(world[0], world[1], world[2]).project(cam)
    return [
      Math.round(rect.x + ((projected.x + 1) * rect.width) / 2),
      Math.round(rect.y + ((1 - projected.y) * rect.height) / 2),
    ]
  }
}

/**
 * 固定设备拖拽的指针起点/终点推算：点击点落在设备表面，但固定设备拖拽把指针射线映射到
 * 水平面 planeY（传送带 = beltTopY，料箱 = 台面 + 箱高）。给定「点击的世界点」求射线与
 * planeY 的交点，再用该交点推算最终偏移，避免把表面点误当作平面映射点。
 */
export function planeHitThroughWorld(worldPoint, planeY, camera = loadCamera()) {
  const [cx, cy, cz] = camera.position
  const [wx, wy, wz] = worldPoint
  if (Math.abs(wy - cy) < 1e-9) return null
  const t = (planeY - cy) / (wy - cy)
  if (t <= 0) return null
  return [cx + (wx - cx) * t, planeY, cz + (wz - cz) * t]
}

/** 点击 ISO 视角并等待相机补间/阻尼稳定，用于消除锁定拖拽触发 OrbitControls 旋转后的偏差。 */
export async function resetViewIso(page, waitMs = 1200) {
  const button = loc(page, 'view-iso')
  if (await button.count()) {
    await button.click()
    await page.waitForFunction(
      () => document.querySelector('[data-testid="view-iso"]')?.getAttribute('aria-pressed') === 'true',
      null,
      { timeout: 4000 },
    )
  }
  await sleep(waitMs)
}

// ---------------------------------------------------------------------------
// 真实指针 / 键盘 / 滚轮交互
// ---------------------------------------------------------------------------

export async function mouseDrag(page, from, to, options = {}) {
  const { steps = 16, modifiers = [], holdMs = 220, settleMs = 160, moveMs = 0 } = options
  await page.mouse.move(from[0], from[1], { steps: 4 })
  await sleep(60)
  for (const modifier of modifiers) await page.keyboard.down(modifier)
  await page.mouse.down()
  for (let index = 1; index <= steps; index += 1) {
    const u = index / steps
    await page.mouse.move(from[0] + (to[0] - from[0]) * u, from[1] + (to[1] - from[1]) * u)
    if (moveMs > 0) await sleep(moveMs)
  }
  await sleep(holdMs)
  await page.mouse.up()
  for (const modifier of modifiers.slice().reverse()) await page.keyboard.up(modifier)
  await sleep(settleMs)
}

export async function pressKey(page, key, options = {}) {
  const { modifiers = [], holdMs = 40, afterMs = 100 } = options
  for (const modifier of modifiers) await page.keyboard.down(modifier)
  await page.keyboard.down(key)
  await sleep(holdMs)
  await page.keyboard.up(key)
  for (const modifier of modifiers.slice().reverse()) await page.keyboard.up(modifier)
  await sleep(afterMs)
}

/** 右键打开资产/固定实体行菜单（优先行按钮，事件冒泡到行）。 */
export async function openRowContextMenu(page, testId) {
  await loc(page, testId).click({ button: 'right' })
  await sleep(160)
  await loc(page, 'object-context-menu').waitFor({ state: 'visible', timeout: 4000 })
}

export async function chooseContextItem(page, testId) {
  await loc(page, testId).click()
  await sleep(120)
}

export async function openRobotPicker(page) {
  await loc(page, 'object-robot').click()
  await loc(page, 'robot-picker').waitFor({ state: 'visible', timeout: 4000 })
  await sleep(120)
}

export async function selectRobotOption(page, robotId) {
  if (!(await loc(page, 'robot-picker').isVisible().catch(() => false))) {
    await openRobotPicker(page)
  }
  await loc(page, `robot-option-${robotId}`).click()
  await sleep(160)
}

export async function addAssetViaCatalog(page, category, kind) {
  const group = loc(page, `group-${category}`)
  await group.click({ button: 'right' })
  await loc(page, 'object-context-menu').waitFor({ state: 'visible', timeout: 4000 })
  await loc(page, 'context-add').click()
  await loc(page, 'catalog-modal').waitFor({ state: 'visible', timeout: 4000 })
  await loc(page, `catalog-item-${kind}`).click()
  await loc(page, 'catalog-modal').waitFor({ state: 'detached', timeout: 4000 }).catch(() => {})
  await sleep(120)
}

// ---------------------------------------------------------------------------
// 截图与像素分析（在浏览器里用 2D Canvas 解码 PNG，避免新增依赖）
// ---------------------------------------------------------------------------

export async function capturePng(page, options = {}) {
  return page.screenshot({ type: 'png', ...options })
}

async function loadPixelsInPage(page, png) {
  return page.evaluate(async (base64) => {
    const image = new Image()
    image.src = `data:image/png;base64,${base64}`
    await image.decode()
    const canvas = document.createElement('canvas')
    canvas.width = image.width
    canvas.height = image.height
    const context = canvas.getContext('2d', { willReadFrequently: true })
    context.drawImage(image, 0, 0)
    window.__walkthroughPixels = window.__walkthroughPixels || {}
    const key = `img${Date.now()}_${Math.random().toString(36).slice(2)}`
    const data = context.getImageData(0, 0, image.width, image.height).data
    window.__walkthroughPixels[key] = { width: image.width, height: image.height, data: Array.from(data) }
    return { key, width: image.width, height: image.height }
  }, png.toString('base64'))
}

/** 计算两张截图的区域差异（region 为图像像素坐标 {x,y,w,h}）。 */
export async function imageDiff(page, pngA, pngB, region) {
  const payload = {
    a: pngA.toString('base64'),
    b: pngB.toString('base64'),
    region,
  }
  return page.evaluate(async ({ a, b, region }) => {
    const load = async (base64) => {
      const image = new Image()
      image.src = `data:image/png;base64,${base64}`
      await image.decode()
      const canvas = document.createElement('canvas')
      canvas.width = image.width
      canvas.height = image.height
      const context = canvas.getContext('2d', { willReadFrequently: true })
      context.drawImage(image, 0, 0)
      const area = region ?? { x: 0, y: 0, w: image.width, h: image.height }
      return {
        width: image.width,
        height: image.height,
        data: context.getImageData(area.x, area.y, area.w, area.h).data,
      }
    }
    const A = await load(a)
    const B = await load(b)
    const length = Math.min(A.data.length, B.data.length)
    let sum = 0
    let changed = 0
    let count = 0
    let sumA = 0
    let sumB = 0
    for (let i = 0; i + 3 < length; i += 4) {
      const dr = Math.abs(A.data[i] - B.data[i])
      const dg = Math.abs(A.data[i + 1] - B.data[i + 1])
      const db = Math.abs(A.data[i + 2] - B.data[i + 2])
      const diff = (dr + dg + db) / 3
      sum += diff
      if (diff > 16) changed += 1
      count += 1
      sumA += (A.data[i] + A.data[i + 1] + A.data[i + 2]) / 3
      sumB += (B.data[i] + B.data[i + 1] + B.data[i + 2]) / 3
    }
    return {
      width: A.width,
      height: A.height,
      pixels: count,
      meanAbsDiff: count ? Number((sum / count).toFixed(3)) : 0,
      changedRatio: count ? Number((changed / count).toFixed(4)) : 0,
      meanLumaA: count ? Number((sumA / count).toFixed(2)) : 0,
      meanLumaB: count ? Number((sumB / count).toFixed(2)) : 0,
    }
  }, payload)
}

/** 读取当前主题的 3D 目标色（--scene-target）并转成 rgb 数字。 */
export async function readTargetColor(page) {
  return page.evaluate(() => {
    const raw = getComputedStyle(document.documentElement).getPropertyValue('--scene-target').trim()
    const probe = document.createElement('span')
    probe.style.color = raw
    document.body.appendChild(probe)
    const computed = getComputedStyle(probe).color
    probe.remove()
    const match = /rgba?\(\s*([\d.]+)[,\s]+([\d.]+)[,\s]+([\d.]+)/.exec(computed)
    return {
      raw,
      rgb: match ? [Number(match[1]), Number(match[2]), Number(match[3])] : null,
    }
  })
}

/**
 * 统计截图区域内接近指定颜色的像素：数量、占比、质心（图像像素坐标）、包围盒、平均亮度。
 * 用于目标箭头闪烁/居中、标签可见性等视觉断言。
 */
export async function imageColorStats(page, png, region, rgb, tolerance = 60) {
  return page.evaluate(
    async ({ base64, region, rgb, tolerance }) => {
      const image = new Image()
      image.src = `data:image/png;base64,${base64}`
      await image.decode()
      const canvas = document.createElement('canvas')
      canvas.width = image.width
      canvas.height = image.height
      const context = canvas.getContext('2d', { willReadFrequently: true })
      context.drawImage(image, 0, 0)
      const data = context.getImageData(region.x, region.y, region.w, region.h).data
      let count = 0
      let sumX = 0
      let sumY = 0
      let sumLuma = 0
      let minX = Infinity
      let maxX = -Infinity
      let minY = Infinity
      let maxY = -Infinity
      const rows = []
      for (let y = 0; y < region.h; y += 1) {
        let rowCount = 0
        for (let x = 0; x < region.w; x += 1) {
          const i = (y * region.w + x) * 4
          const dr = data[i] - rgb[0]
          const dg = data[i + 1] - rgb[1]
          const db = data[i + 2] - rgb[2]
          const distance = Math.sqrt(dr * dr + dg * dg + db * db)
          if (distance <= tolerance) {
            count += 1
            rowCount += 1
            sumX += x
            sumY += y
            sumLuma += (data[i] + data[i + 1] + data[i + 2]) / 3
            if (x < minX) minX = x
            if (x > maxX) maxX = x
            if (y < minY) minY = y
            if (y > maxY) maxY = y
          }
        }
        rows.push(rowCount)
      }
      const total = region.w * region.h
      return {
        count,
        ratio: total ? Number((count / total).toFixed(4)) : 0,
        centroid: count ? [Number((sumX / count + region.x).toFixed(1)), Number((sumY / count + region.y).toFixed(1))] : null,
        bbox: count ? [minX + region.x, minY + region.y, maxX + region.x, maxY + region.y] : null,
        meanLuma: count ? Number((sumLuma / count).toFixed(2)) : 0,
        rows,
      }
    },
    { base64: png.toString('base64'), region, rgb, tolerance },
  )
}

/** 截图区域原始统计（不做颜色过滤）：平均/最小/最大亮度，用于箭头闪烁等亮度时序判定。 */
export async function imageRegionStats(page, png, region) {
  return page.evaluate(
    async ({ base64, region }) => {
      const image = new Image()
      image.src = `data:image/png;base64,${base64}`
      await image.decode()
      const canvas = document.createElement('canvas')
      canvas.width = image.width
      canvas.height = image.height
      const context = canvas.getContext('2d', { willReadFrequently: true })
      context.drawImage(image, 0, 0)
      const data = context.getImageData(region.x, region.y, region.w, region.h).data
      let sum = 0
      let count = 0
      let minLuma = 255
      let maxLuma = 0
      for (let i = 0; i + 3 < data.length; i += 4) {
        const luma = (data[i] + data[i + 1] + data[i + 2]) / 3
        sum += luma
        count += 1
        if (luma < minLuma) minLuma = luma
        if (luma > maxLuma) maxLuma = luma
      }
      return {
        pixels: count,
        meanLuma: count ? Number((sum / count).toFixed(2)) : 0,
        minLuma: Number(minLuma.toFixed(1)),
        maxLuma: Number(maxLuma.toFixed(1)),
      }
    },
    { base64: png.toString('base64'), region },
  )
}

/** 把截图裁剪/缩放保存为证据（用浏览器里 Canvas 生成 PNG，避免新增图像依赖）。 */
export async function cropToFile(page, png, region, filePath, scale = 2) {
  const base64 = await page.evaluate(
    async ({ source, region, scale }) => {
      const image = new Image()
      image.src = `data:image/png;base64,${source}`
      await image.decode()
      const canvas = document.createElement('canvas')
      canvas.width = Math.round(region.w * scale)
      canvas.height = Math.round(region.h * scale)
      const context = canvas.getContext('2d')
      context.imageSmoothingEnabled = true
      context.drawImage(image, region.x, region.y, region.w, region.h, 0, 0, canvas.width, canvas.height)
      return canvas.toDataURL('image/png').split(',')[1]
    },
    { source: png.toString('base64'), region, scale },
  )
  await mkdir(path.dirname(filePath), { recursive: true })
  await writeFile(filePath, Buffer.from(base64, 'base64'), 'base64')
}

export { loadPixelsInPage }

/** 通过工作区导航打开工具，保留同一场景和草稿。 */
export async function openWorkspaceTool(page, tool) {
  const section = {
    scene: 'scene', verify: 'solve', pose: 'solve', points: 'teach', grasp: 'teach', continue: 'teach',
    editor: 'edit', replace: 'edit', diagnostic: 'inspect', runtime: 'inspect', project: 'project',
  }[tool]
  if (!section) throw new Error('Unknown workspace tool ' + tool)
  await page.getByTestId('page-' + section).click()
  if (section !== tool) await page.getByTestId('tool-' + tool).click()
}
