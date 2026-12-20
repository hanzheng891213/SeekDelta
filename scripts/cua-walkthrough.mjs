/**
 * SeekDelta 本轮增量 · CUA 风格走查（真实鼠标移动/按下/抬起、滚轮、键盘、拖拽、右键、截图）
 *
 * 运行：node scripts/cua-walkthrough.mjs
 * 环境变量：APP_URL（默认 http://127.0.0.1:5690/）、CUA_EVIDENCE_DIR（默认 test-results/cua）
 * 输出：test-results/cua-walkthrough.json + test-results/cua/ 截图与特写
 *
 * 覆盖（按 lead 分工）：
 *  初始布局/阴影区域/标签；四套机械臂选择与默认规划；选中工作台/机械臂无遮罩；
 *  右键锁定→拖动无效→解锁→拖动有效（含非法拖拽红色遮罩）；播放中标签隐藏（除 target）与目标箭头居中闪烁（多帧）；
 *  右键旋转/删除、滚轮/方向键旋转与选中朝向读数、Shift 拖出工作台掉落删除；
 *  皮带输送工件→容器计数增加→下次求解清零；目标拖到台面后规划；工作台宽度变宽（截图对比、读数值）；
 *  极简主题按钮与纸面/蓝图切换；右栏顺序/压缩；移动端视口。
 *
 * 每个交互都走真实指针/键盘事件；关键 DOM 读数、像素探针与截图清单写入 JSON。视觉结论需人工用图像工具复核截图。
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
import {
  DEFAULT_APP_URL,
  VIEWPORT,
  launchBrowser,
  openPage,
  createReport,
  createAssert,
  runStep,
  attachDiagnostics,
  saveReport,
  screenshot,
  exists,
  textOf,
  attrOf,
  loc,
  waitAppReady,
  planSnapshot,
  waitReplan,
  readSelection,
  readTargetFields,
  targetFieldTestId,
  readJoints,
  readRobotChrome,
  readStageFlags,
  readContainerState,
  readBox,
  readTargetRanges,
  readCanvasRect,
  loadCamera,
  makeProjector,
  planeHitThroughWorld,
  resetViewIso,
  pressKey,
  openRowContextMenu,
  chooseContextItem,
  addAssetViaCatalog,
  sleep,
  capturePng,
  imageDiff,
  readTargetColor,
  imageColorStats,
  imageRegionStats,
  saveCapture,
  cropToFile,
} from './lib/walkthrough-kit.mjs'
import { SCENE, VISUAL } from './lib/visual-config.mjs'

const url = DEFAULT_APP_URL
const outDir = path.resolve(process.env.CUA_EVIDENCE_DIR || 'test-results/cua')
const jsonPath = path.resolve(process.env.CUA_RESULT || 'test-results/cua-walkthrough.json')
await mkdir(outDir, { recursive: true })

const report = createReport({ name: 'cua-walkthrough', url, outDir, jsonPath })
const assert = createAssert(report)
const readouts = {}
const actions = { mouseMove: 0, mouseDown: 0, mouseUp: 0, wheel: 0, keyPress: 0, drags: 0, rightClicks: 0 }
report.interactions = actions

const { BASE, TABLE_TOP, CUBE_HALF, RING_RADIUS, RING_OFFSET_Y, WHEEL_UP_YAW_SIGN, WHEEL_UP_ROLL_SIGN } = SCENE

function targetWorld(fields) {
  return [BASE.x + fields.x, BASE.y + fields.y, BASE.z + fields.z]
}
function angleDelta(next, previous) {
  return ((((next - previous + 180) % 360) + 360) % 360) - 180
}
function near(actual, expected, tolerance, label) {
  assert(Math.abs(actual - expected) <= tolerance, `${label}：期望 ${expected} ±${tolerance}，实际 ${actual}`)
}

// ---- CUA 真实输入封装（记录交互计数） ----
async function cuaMove(page, x, y, options = {}) {
  actions.mouseMove += 1
  await page.mouse.move(x, y, options)
}
async function cuaDown(page) {
  actions.mouseDown += 1
  await page.mouse.down()
}
async function cuaUp(page) {
  actions.mouseUp += 1
  await page.mouse.up()
}
async function cuaWheel(page, deltaY) {
  actions.wheel += 1
  await page.mouse.wheel(0, deltaY)
}
async function cuaKey(page, key, options = {}) {
  actions.keyPress += 1
  return pressKey(page, key, options)
}
async function cuaRightClick(page, selector) {
  actions.rightClicks += 1
  await loc(page, selector).click({ button: 'right' })
  await sleep(160)
}
/** 真实按住—移动—停留—松开；可带修饰键，返回松开后读取。 */
async function cuaDrag(page, from, to, options = {}) {
  const { steps = 16, modifiers = [], holdMs = 240, settleMs = 140 } = options
  actions.drags += 1
  actions.mouseMove += steps + 2
  actions.mouseDown += 1
  actions.mouseUp += 1
  await page.mouse.move(from[0], from[1], { steps: 4 })
  await sleep(60)
  for (const modifier of modifiers) await page.keyboard.down(modifier)
  await page.mouse.down()
  for (let index = 1; index <= steps; index += 1) {
    const u = index / steps
    await page.mouse.move(from[0] + (to[0] - from[0]) * u, from[1] + (to[1] - from[1]) * u)
  }
  await sleep(holdMs)
  await page.mouse.up()
  for (const modifier of modifiers.slice().reverse()) await page.keyboard.up(modifier)
  await sleep(settleMs)
}

async function isVisible(page, id) {
  return (await loc(page, id).count()) > 0 && loc(page, id).isVisible()
}
async function replanReady(page, revBefore, label, options = {}) {
  const snap = await waitReplan(page, revBefore, { timeout: options.timeout ?? 90000, expect: 'ready' })
  assert(
    snap.validation?.validated === true,
    `${label}：ready 时应通过解后碰撞校验（data-validated=true），实际 ${JSON.stringify(snap.validation)}`,
  )
  return snap
}
async function selectRow(page, testId) {
  await loc(page, testId).click()
  await sleep(140)
}
async function readAssetOrientation(page) {
  const selection = await readSelection(page)
  assert(
    selection.selected && selection.orientation && selection.orientation.length >= 3,
    `应选中资产并显示 RX/RY/RZ 朝向读数，实际 ${JSON.stringify(selection)}`,
  )
  return selection.orientation
}
async function pollAssetOrientation(page, before, axisIndex, expectedDelta, timeout = 1200, tolerance = 1.5) {
  const started = Date.now()
  let last = null
  while (Date.now() - started < timeout) {
    const selection = await readSelection(page)
    if (selection.selected && selection.orientation && selection.orientation.length >= 3) {
      last = selection.orientation
      const delta = angleDelta(selection.orientation[axisIndex], before[axisIndex])
      if (Math.abs(delta - expectedDelta) <= tolerance) return { ok: true, orientation: selection.orientation, delta }
    }
    await sleep(16)
  }
  return { ok: false, orientation: last, delta: last ? angleDelta(last[axisIndex], before[axisIndex]) : null }
}
async function wheelOnCanvas(page, deltaY, options = {}) {
  const rect = await readCanvasRect(page)
  await cuaMove(page, rect.x + rect.width / 2, rect.y + rect.height / 2, { steps: 4 })
  await sleep(70)
  if (options.shift) await page.keyboard.down('Shift')
  await cuaWheel(page, deltaY)
  await sleep(120)
  if (options.shift) await page.keyboard.up('Shift')
}
async function fillTargetField(page, field, value) {
  const input = loc(page, await targetFieldTestId(page, field))
  await input.fill(String(value))
  await input.press('Tab')
  await sleep(60)
}
async function pressTargetRing(page, project, world, halfHeight = CUBE_HALF) {
  // 圆环网格平面 = 目标中心 - 支撑半高 + 0.004（marker）+ 0.002（环面）。
  const ringY = world[1] - halfHeight + 0.006
  const radii = [RING_RADIUS, 0.065, 0.078, 0.058]
  const angles = [0, 45, 90, 135, 180, 225, 270, 315]
  for (const radius of radii) {
    for (const angle of angles) {
      const rad = (angle * Math.PI) / 180
      const point = project([world[0] + Math.cos(rad) * radius, ringY, world[2] + Math.sin(rad) * radius])
      await cuaMove(page, point[0], point[1], { steps: 3 })
      await sleep(50)
      await cuaDown(page)
      await sleep(150)
      const selection = await readSelection(page)
      if (selection.selected && selection.name.includes('放置目标')) return { point, selection }
      await cuaUp(page)
      await sleep(160)
      await page
        .waitForFunction(
          () => {
            const state = document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state')
            return state === 'ready' || state === 'error'
          },
          null,
          { timeout: 20000 },
        )
        .catch(() => {})
      await sleep(120)
    }
  }
  throw new Error(`未能命中目标圆环：目标世界坐标 ${JSON.stringify(world)}`)
}

console.log(`cua-walkthrough · ${url} · evidence ${outDir}`)

let browser
let mainContext
let failed = false
try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: VIEWPORT, locale: 'zh-CN' })
  mainContext = opened.context
  const page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'networkidle' })
  await waitAppReady(page)

  const camera = loadCamera()
  const rect = await readCanvasRect(page)
  const project = makeProjector(rect, camera)
  readouts.camera = { ...camera, canvas: rect }

  // =========================================================================
  // C01 初始布局、右栏顺序/压缩、阴影区域、标签与目标箭头多帧
  // =========================================================================
  await runStep(report, 'C01 初始布局/右栏顺序压缩、料箱阴影、标签基线与目标箭头多帧', async () => {
    const layout = await page.evaluate(() => {
      const box = (selector) => {
        const el = document.querySelector(selector)
        if (!el) return null
        const r = el.getBoundingClientRect()
        return { x: Math.round(r.x), y: Math.round(r.y), w: Math.round(r.width), h: Math.round(r.height), top: Math.round(r.top), bottom: Math.round(r.bottom) }
      }
      const themeButton = document.querySelector('[data-testid="theme-switch"]')
      const slider = document.querySelector('[data-testid="workbench-width"]')
      const assetGrid = document.querySelector('.asset-grid')
      return {
        bodyW: document.body.scrollWidth,
        innerW: innerWidth,
        canvas: box('canvas.simulation-canvas'),
        targetPanel: box('[data-testid="target-panel"]'),
        selectionPanel: box('[data-testid="selection-panel"]'),
        posePanel: box('[data-testid="pose-panel"]'),
        jointsPanel: box('[data-testid="joints-panel"]'),
        objectPanel: box('.object-panel'),
        jointsPosition: getComputedStyle(document.querySelector('[data-testid="joints-panel"]')).position,
        tcp: ['tcp-x', 'tcp-y', 'tcp-z', 'tcp-rx', 'tcp-ry', 'tcp-rz'].map((id) => {
          const r = document.querySelector(`[data-testid="${id}"]`).getBoundingClientRect()
          return { id, top: Math.round(r.top), left: Math.round(r.left) }
        }),
        rotateButtons: document.querySelectorAll('[data-testid="rotate-selected-left"], [data-testid="rotate-selected-right"]').length,
        theme: themeButton
          ? {
              role: themeButton.getAttribute('role'),
              checked: themeButton.getAttribute('aria-checked'),
              width: Math.round(themeButton.getBoundingClientRect().width),
              height: Math.round(themeButton.getBoundingClientRect().height),
              before: getComputedStyle(themeButton, '::before').backgroundImage,
              topbar: getComputedStyle(document.querySelector('.topbar')).backgroundImage,
            }
          : null,
        slider: slider ? { min: slider.min, max: slider.max, value: slider.value } : null,
        assetGrid: assetGrid ? getComputedStyle(assetGrid).gridTemplateColumns : null,
      }
    })
    readouts.layout = layout
    assert(layout.bodyW === layout.innerW, `1440 宽度下不应横向溢出（body ${layout.bodyW} / inner ${layout.innerW}）`)
    assert(layout.canvas.w > 500 && layout.canvas.h > 450, `3D 画布应占据主舞台，实际 ${layout.canvas.w}×${layout.canvas.h}`)
    assert(layout.jointsPanel.top < layout.objectPanel.top, '左栏关节点动应在场景对象之前')
    assert(layout.jointsPosition === 'sticky', `桌面端关节点动应为 sticky，实际 ${layout.jointsPosition}`)
    assert(layout.assetGrid.split(' ').length === 2, `工件/障碍物应为双列网格，实际 ${layout.assetGrid}`)
    assert(layout.targetPanel.top < layout.selectionPanel.top && layout.selectionPanel.top < layout.posePanel.top, '右栏顺序应为 目标位姿→选中对象→末端位姿')
    const [tx, ty, tz, rx, ry, rz] = layout.tcp
    assert(Math.abs(tx.top - ty.top) <= 1 && Math.abs(ty.top - tz.top) <= 1, 'TCP 位置 X/Y/Z 应同一行')
    assert(Math.abs(rx.top - ry.top) <= 1 && Math.abs(ry.top - rz.top) <= 1, 'TCP 姿态 RX/RY/RZ 应同一行')
    assert(tx.top !== rx.top && rx.left > tx.left, '末端位姿应为位置行 + 姿态行两行内联')
    assert(layout.posePanel.h <= 190, `末端位姿面板应压缩（≤190 px），实际 ${layout.posePanel.h}`)
    assert(layout.rotateButtons === 0, '旧的左旋/右旋按钮应已移除')
    assert(layout.theme.role === 'switch' && layout.theme.checked === 'false', '主题按钮应保留 role=switch 且默认未选中纸面')
    assert(layout.theme.width === 34 && layout.theme.height === 34, `主题按钮应为 34×34，实际 ${layout.theme.width}×${layout.theme.height}`)
    assert(layout.theme.before.includes('radial-gradient') && layout.theme.topbar.includes('radial-gradient'), '主题按钮与顶栏应有等高线径向纹理')
    assert(layout.slider.min === '1.5' && layout.slider.max === '4' && Number(layout.slider.value) === 1.5, `宽度滑块默认 1.5/范围 1.5–4，实际 ${JSON.stringify(layout.slider)}`)
    assert((await textOf(page, 'workbench-width-note')).includes('长度保持 2.80'), '宽度提示应说明 X 长度保持 2.80 m')
    const plan = await planSnapshot(page)
    assert(plan.state === 'ready' && plan.validation?.validated === true, '初始场景应规划成功并通过解后碰撞校验')

    await screenshot(page, report, '01-initial-iso.png', { note: '初始布局：左栏关节置顶/双列、右栏目标→选中→末端位姿、极简主题按钮、目标在传送带' })

    // 标签基线（供播放中隐藏对比）
    const idle = await capturePng(page)
    await cropToFile(page, idle, VISUAL.workAreaLabelRegion, path.join(outDir, '01-label-workarea-idle.png'), 2)
    await cropToFile(page, idle, VISUAL.targetLabelRegion, path.join(outDir, '01-label-target-idle.png'), 3)
    await cropToFile(page, idle, VISUAL.obstacleLabelRegion, path.join(outDir, '01-label-obstacle-idle.png'), 2)

    // 目标箭头：ISO 下 6 帧（间隔错开 1.05 s 闪烁周期），检查持续闪烁与水平居中。
    // 闪烁 = 箭头本体区域原始平均亮度变化；居中 = 目标色像素质心 X 对齐圆环中心 X。
    const targetColor = await readTargetColor(page)
    readouts.targetColor = targetColor
    const arrowFrames = []
    const arrowGaps = [260, 420, 180, 520, 300]
    for (let index = 0; index < 6; index += 1) {
      arrowFrames.push(await capturePng(page))
      if (index < arrowGaps.length) await sleep(arrowGaps[index])
    }
    const arrowStats = []
    const arrowCore = []
    for (const frame of arrowFrames) {
      arrowStats.push(await imageColorStats(page, frame, VISUAL.targetArrowRegion, targetColor.rgb, 62))
      arrowCore.push(await imageRegionStats(page, frame, VISUAL.targetArrowCoreRegion))
    }
    readouts.arrowIdle = arrowStats.map((item) => ({ count: item.count, meanLuma: item.meanLuma, centroid: item.centroid }))
    readouts.arrowIdleCoreLuma = arrowCore.map((item) => item.meanLuma)
    const counts = arrowStats.map((item) => item.count)
    const coreLumaRange = Math.max(...arrowCore.map((item) => item.meanLuma)) - Math.min(...arrowCore.map((item) => item.meanLuma))
    assert(Math.max(...counts) > 10, `目标箭头应以主题目标色可见，实际像素数 ${counts.join(',')}`)
    assert(
      coreLumaRange > 5,
      `目标箭头应在多帧中持续闪烁（6 帧平均亮度变化 >5）：${readouts.arrowIdleCoreLuma.join(',')} range=${coreLumaRange.toFixed(2)}`,
    )
    const fields = await readTargetFields(page)
    const targetWorldPos = targetWorld(fields)
    const ringCenter = project([targetWorldPos[0], targetWorldPos[1] + RING_OFFSET_Y, targetWorldPos[2]])
    const best = arrowStats.reduce((a, b) => (b.count > a.count ? b : a))
    readouts.arrowCenter = { ringCenterX: ringCenter[0], arrowCentroidX: best.centroid?.[0] ?? null, expectedWorld: targetWorldPos }
    assert(best.centroid, '应能在目标箭头区域检测到目标色像素')
    assert(Math.abs(best.centroid[0] - ringCenter[0]) <= 5, `目标箭头应水平居中于圆环：箭头 X=${best.centroid[0]} vs 圆环中心 X=${ringCenter[0]}`)
    const lowIndex = arrowCore.reduce((acc, item, index) => (item.meanLuma < arrowCore[acc].meanLuma ? index : acc), 0)
    const highIndex = arrowCore.reduce((acc, item, index) => (item.meanLuma > arrowCore[acc].meanLuma ? index : acc), 0)
    await cropToFile(page, arrowFrames[lowIndex], VISUAL.targetArrowRegion, path.join(outDir, '01-target-arrow-low.png'), 4)
    await cropToFile(page, arrowFrames[highIndex], VISUAL.targetArrowRegion, path.join(outDir, '01-target-arrow-high.png'), 4)

    // TOP 视：料箱内底/底板共面阴影稳定（3 帧）+ 特写
    await loc(page, 'view-top').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="view-top"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 4000 })
    await sleep(1200)
    await screenshot(page, report, '02-top-initial.png', { note: 'TOP 俯视：工作台/料箱/传送带/目标布局' })
    const binFrames = []
    for (let index = 0; index < 3; index += 1) {
      binFrames.push(await capturePng(page))
      if (index < 2) await sleep(380)
    }
    const binDiff01 = await imageDiff(page, binFrames[0], binFrames[1], VISUAL.binTopViewRegion)
    const binDiff12 = await imageDiff(page, binFrames[1], binFrames[2], VISUAL.binTopViewRegion)
    readouts.binShadow = { diff01: binDiff01, diff12: binDiff12 }
    assert(
      binDiff01.meanAbsDiff < 1.6 && binDiff12.meanAbsDiff < 1.6,
      `料箱内底区域静止时应稳定无闪烁：帧差 ${binDiff01.meanAbsDiff} / ${binDiff12.meanAbsDiff}（阈值 1.6）`,
    )
    await cropToFile(page, binFrames[0], VISUAL.binTopViewRegion, path.join(outDir, '02-bin-closeup-top.png'), 3)
    await loc(page, 'view-iso').click()
    await sleep(1200)
  })

  // =========================================================================
  // C02 四套机械臂选择与默认规划（真实点击）
  // =========================================================================
  await runStep(report, 'C02 四套机械臂选择与默认规划', async () => {
    const robots = [
      { id: 'axis-3r', name: 'AXIS-3R', shortName: 'AXIS-3R', dof: 3, reach: 0.98 },
      { id: 'axis-6rw', name: 'AXIS-6R WIDE', shortName: 'AXIS-6RW', dof: 6, reach: 1.46 },
      { id: 'axis-7r', name: 'AXIS-7R', shortName: 'AXIS-7R', dof: 7, reach: 1.23 },
      { id: 'axis-6r', name: 'AXIS-6R', shortName: 'AXIS-6R', dof: 6, reach: 1.08 },
    ]
    await loc(page, 'object-robot').click()
    await loc(page, 'robot-picker').waitFor({ state: 'visible', timeout: 4000 })
    await sleep(160)
    const optionIds = await page.locator('[data-testid^="robot-option-"]').evaluateAll((nodes) => nodes.map((node) => node.getAttribute('data-testid')))
    assert(
      ['robot-option-axis-3r', 'robot-option-axis-6r', 'robot-option-axis-6rw', 'robot-option-axis-7r'].every((id) => optionIds.includes(id)),
      `选择器应提供四个候选，实际 ${JSON.stringify(optionIds)}`,
    )
    await screenshot(page, report, '03-robot-picker.png', { note: 'R-01 左键弹出四机械臂选择器' })
    readouts.robots = []
    for (const robot of robots) {
      const before = await planSnapshot(page)
      if (!(await isVisible(page, 'robot-picker'))) {
        await loc(page, 'object-robot').click()
        await loc(page, 'robot-picker').waitFor({ state: 'visible', timeout: 4000 })
        await sleep(120)
      }
      await loc(page, `robot-option-${robot.id}`).click()
      await sleep(160)
      const snap = await replanReady(page, before.revision, `切换 ${robot.name}`)
      const chrome = await readRobotChrome(page)
      const joints = await readJoints(page)
      const ranges = await readTargetRanges(page)
      readouts.robots.push({
        id: robot.id,
        title: chrome.title,
        brand: chrome.brand,
        solver: chrome.solver,
        hud: chrome.hud,
        joints: joints.map((joint) => joint.id),
        plan: { state: snap.state, steps: snap.title, validated: snap.validation?.validated },
        targetXMax: ranges.x?.max ?? null,
      })
      assert(chrome.title.includes(robot.name), `标题应同步 ${robot.name}，实际「${chrome.title}」`)
      // 契约：品牌显示 robot.shortName；6RW 的 shortName 实现为 AXIS-6R WIDE（全名），缩写 AXIS-6RW 亦接受。
      assert(
        [robot.name, robot.shortName].some((candidate) => chrome.brand.includes(candidate)),
        `品牌应显示 ${robot.name}（或 shortName ${robot.shortName}），实际「${chrome.brand}」`,
      )
      assert(chrome.solver.includes(`${robot.dof} DOF`), `SOLVER 应显示 ${robot.dof} DOF，实际「${chrome.solver}」`)
      assert(chrome.hud.includes(`${robot.dof}R WORKCELL`), `HUD 应显示 ${robot.dof}R WORKCELL，实际「${chrome.hud}」`)
      assert((await readStageFlags(page)).robotId === robot.id, `舞台 data-robot-id 应同步为 ${robot.id}，实际 ${(await readStageFlags(page)).robotId}`)
      assert(joints.length === robot.dof, `${robot.name} 应显示 ${robot.dof} 个主动关节，实际 ${joints.length}`)
      assert(await exists(page, `joint-J${robot.dof}-number`), `${robot.name} 应显示 J${robot.dof}`)
      if (robot.id === 'axis-3r') {
        assert(!(await exists(page, 'joint-J4-number')), '3R 不应显示 J4 主动关节')
        assert((await attrOf(page, 'target-panel', 'data-auto-yaw')) === 'true' && (await isVisible(page, 'target-auto-yaw')), '3R 应显示目标偏航自动对齐')
      }
      const expectedXMax = Math.min(2.17, robot.reach - 0.04)
      near(ranges.x.max, expectedXMax, 0.02, `${robot.name} 目标 X 上限应体现臂展`)
      await screenshot(page, report, `04-robot-${robot.id}.png`, { note: `${robot.name} 默认规划：${snap.text}` })
    }
    assert((await readJoints(page)).length === 6 && (await page.title()).includes('AXIS-6R'), '选择流程结束应回到默认 6R')
  })

  // =========================================================================
  // C03 选中工作台/机械臂无遮罩（截图 + 像素对比）
  // =========================================================================
  await runStep(report, 'C03 选中工作台/机械臂无遮罩', async () => {
    await resetViewIso(page)
    await cuaKey(page, 'Escape', { afterMs: 140 })
    assert(!(await readSelection(page)).selected, 'Escape 应清除选择')
    assert((await readStageFlags(page)).labelsVisible === 'true', '静止状态舞台 data-labels-visible 应为 true')
    const baseline = await capturePng(page)

    await selectRow(page, 'object-workbench')
    const wbSel = await readSelection(page)
    assert(wbSel.name.includes('工作台') && wbSel.badge.includes('固定'), `应选中固定工作台，实际「${wbSel.name}」/「${wbSel.badge}」`)
    await sleep(240)
    const withWorkbench = await capturePng(page)
    await screenshot(page, report, '05-select-workbench.png', { note: '选中工作台：3D 工作台不应出现选中遮罩' })
    const wbDiff = await imageDiff(page, baseline, withWorkbench, VISUAL.workbenchMaskRegion)
    readouts.workbenchMask = wbDiff
    assert(wbDiff.meanAbsDiff < 2.0 && wbDiff.changedRatio < 0.03, `选中工作台不应改变工作台区域像素（无遮罩）：${JSON.stringify(wbDiff)}`)
    await cuaKey(page, 'Escape', { afterMs: 160 })
    assert(!(await readSelection(page)).selected, 'Escape 应清除工作台选择')

    // 点 R-01 打开选择器（同时选中机械臂），再点一次收起选择器保留选中态
    const baselineRobot = await capturePng(page)
    await loc(page, 'object-robot').click()
    await loc(page, 'robot-picker').waitFor({ state: 'visible', timeout: 4000 })
    await loc(page, 'object-robot').click()
    await loc(page, 'robot-picker').waitFor({ state: 'detached', timeout: 4000 })
    await sleep(220)
    const robotSel = await readSelection(page)
    assert(robotSel.name.includes('AXIS-6R') && robotSel.badge.includes('固定'), `应选中固定机械臂 AXIS-6R，实际「${robotSel.name}」/「${robotSel.badge}」`)
    const withRobot = await capturePng(page)
    await screenshot(page, report, '05-select-robot.png', { note: '选中机械臂：机械臂本体不应出现选中遮罩' })
    const robotDiff = await imageDiff(page, baselineRobot, withRobot, VISUAL.robotMaskRegion)
    readouts.robotMask = robotDiff
    assert(robotDiff.meanAbsDiff < 2.0 && robotDiff.changedRatio < 0.03, `选中机械臂不应改变机械臂区域像素（无遮罩）：${JSON.stringify(robotDiff)}`)
    await cuaKey(page, 'Escape', { afterMs: 160 })
    assert(!(await readSelection(page)).selected, 'Escape 应清除机械臂选择')
  })

  // =========================================================================
  // C04 右键锁定→拖动无效→解锁→拖动有效；料箱同理；非法拖拽红色遮罩
  // =========================================================================
  await runStep(report, 'C04 锁定/解锁与传送带、料箱真实拖拽，非法拖拽红色遮罩', async () => {
    const beltTopY = 0.86
    await selectRow(page, 'object-conveyor')
    let conveyor = await readSelection(page)
    assert(conveyor.name.includes('传送带') && conveyor.lockState === 'false', '传送带应可选中且默认未锁定')
    const beltZ = conveyor.position[2]
    const beltStart = project([0.75, beltTopY, beltZ])
    const beltEnd = project([0.75, beltTopY, beltZ + 0.08])

    await cuaRightClick(page, 'object-conveyor')
    await screenshot(page, report, '06-conveyor-context.png', { note: '右键传送带行：锁定菜单' })
    assert((await textOf(page, 'object-context-menu')).includes('锁定'), '右键传送带应弹出锁定菜单')
    await chooseContextItem(page, 'context-toggle-lock')
    assert((await attrOf(page, 'lock-conveyor', 'data-locked')) === 'true', '锁定后行内锁定指示应为 true')
    assert((await attrOf(page, 'selection-lock-state', 'data-locked')) === 'true', '选中面板应显示已锁定')
    await screenshot(page, report, '06-conveyor-locked.png', { note: '传送带已锁定：行内锁图标、选中面板锁定状态' })
    const beforeLocked = (await readSelection(page)).position
    await resetViewIso(page)
    await cuaDrag(page, beltStart, beltEnd, { steps: 10, holdMs: 200 })
    await sleep(240)
    const afterLocked = (await readSelection(page)).position
    readouts.conveyorLockedDrag = { before: beforeLocked, after: afterLocked }
    for (let index = 0; index < 3; index += 1) near(afterLocked[index], beforeLocked[index], 0.003, `锁定下拖动传送带坐标[${index}]不变`)

    await resetViewIso(page)
    await cuaRightClick(page, 'object-conveyor')
    await chooseContextItem(page, 'context-toggle-lock')
    assert((await attrOf(page, 'lock-conveyor', 'data-locked')) === 'false', '再次右键应解锁传送带')
    const revBefore = (await planSnapshot(page)).revision
    await cuaDrag(page, beltStart, beltEnd, { steps: 16, holdMs: 240 })
    await replanReady(page, revBefore, '解锁后拖动传送带重规划')
    conveyor = await readSelection(page)
    readouts.conveyorDragged = conveyor.position
    near(conveyor.position[0], 0.7, 0.02, '传送带拖动后中心 X 保持 0.70')
    near(conveyor.position[2], beltZ + 0.08, 0.02, '解锁后拖动传送带应沿 +Z 移动约 0.08 m')
    await screenshot(page, report, '06-conveyor-dragged.png', { note: '解锁后拖动传送带 +Z 0.08 m（容器随行）' })

    // 料箱：锁定→拖动无效→解锁→拖动有效（-Z 0.10，P-01 随箱）
    await selectRow(page, 'object-bin')
    let bin = await readSelection(page)
    assert(bin.name.includes('物料箱') && bin.lockState === 'false', '料箱应可选中且默认未锁定')
    const binTopY = TABLE_TOP + 0.084
    const binClick = [-0.2, 0.84, -0.17]
    const binPlaneStart = planeHitThroughWorld(binClick, binTopY, camera)
    const binStart = project(binClick)
    const binEnd = project([binPlaneStart[0], binTopY, binPlaneStart[2] - 0.1])
    await cuaRightClick(page, 'object-bin')
    await chooseContextItem(page, 'context-toggle-lock')
    assert((await attrOf(page, 'lock-bin', 'data-locked')) === 'true', '料箱锁定后行内指示应为 true')
    await screenshot(page, report, '06-bin-locked.png', { note: '料箱已锁定（行内锁图标）' })
    const binBefore = (await readSelection(page)).position
    await resetViewIso(page)
    await cuaDrag(page, binStart, binEnd, { steps: 10, holdMs: 200 })
    await sleep(240)
    const binAfter = (await readSelection(page)).position
    readouts.binLockedDrag = { before: binBefore, after: binAfter }
    for (let index = 0; index < 3; index += 1) near(binAfter[index], binBefore[index], 0.003, `锁定下拖动料箱坐标[${index}]不变`)
    await resetViewIso(page)
    await cuaRightClick(page, 'object-bin')
    await chooseContextItem(page, 'context-toggle-lock')
    assert((await attrOf(page, 'lock-bin', 'data-locked')) === 'false', '再次右键应解锁料箱')
    const revBin = (await planSnapshot(page)).revision
    await cuaDrag(page, binStart, binEnd, { steps: 16, holdMs: 240 })
    await replanReady(page, revBin, '解锁后拖动料箱重规划')
    bin = await readSelection(page)
    readouts.binDragged = bin.position
    near(bin.position[0], -0.08, 0.02, '料箱拖动后 X 保持 -0.08')
    near(bin.position[2], -0.34 - 0.1, 0.02, '解锁后拖动料箱应沿 -Z 移动约 0.10 m')
    await screenshot(page, report, '06-bin-dragged.png', { note: '解锁后拖动料箱 -Z 0.10 m，P-01 随箱' })
    await selectRow(page, 'object-P-01')
    const cube = await readSelection(page)
    near(cube.position[2], -0.44, 0.03, '箱内 P-01 应随料箱平移（Z≈-0.44）')
    readouts.cubeAfterBinDrag = cube.position
    await cuaKey(page, 'Escape', { afterMs: 140 })

    // 非法拖拽：传送带向 -Z 撞障碍物。拖动经过的合法候选实时生效；重叠后红色遮罩并停在「最后一个合法位置」，
    // 松开后保持该位置（不是回到拖拽起点）。
    await resetViewIso(page)
    await selectRow(page, 'object-conveyor')
    const conveyorNow = (await readSelection(page)).position
    const invalidPlane = planeHitThroughWorld([0.75, beltTopY, conveyorNow[2]], beltTopY, camera)
    const invalidStart = project([0.75, beltTopY, conveyorNow[2]])
    const invalidEnd = project([invalidPlane[0], beltTopY, invalidPlane[2] - 0.3])
    const revInvalid = (await planSnapshot(page)).revision
    actions.drags += 1
    await cuaMove(page, invalidStart[0], invalidStart[1], { steps: 4 })
    await sleep(60)
    await cuaDown(page)
    for (let index = 1; index <= 12; index += 1) {
      const u = index / 12
      await cuaMove(page, invalidStart[0] + (invalidEnd[0] - invalidStart[0]) * u, invalidStart[1] + (invalidEnd[1] - invalidStart[1]) * u)
    }
    await sleep(260)
    const invalidSel = await readSelection(page)
    readouts.invalidDrag = { badge: invalidSel.badge, position: invalidSel.position, start: conveyorNow, targetZ: conveyorNow[2] - 0.3 }
    assert(invalidSel.badge.includes('位置不合法'), `非法拖拽应显示红色非法提示，实际「${invalidSel.badge}」`)
    const lastValidZ = invalidSel.position[2]
    assert(
      lastValidZ < conveyorNow[2] - 0.05 && lastValidZ > conveyorNow[2] - 0.25,
      `非法拖拽应停在最后合法位置（起点 ${conveyorNow[2]}，目标 ${(conveyorNow[2] - 0.3).toFixed(3)}，实际 ${lastValidZ}）`,
    )
    // 几何边界：传送带末端容器 z 下限（中心 - 0.19）与障碍物 z 上限 0.12 接触 → 中心约 0.31 m。
    assert(lastValidZ >= 0.28 && lastValidZ <= 0.36, `最后合法位置应在容器/障碍物接触边界附近（≈0.31 m），实际 ${lastValidZ}`)
    await screenshot(page, report, '06-invalid-drag-red.png', { note: '非法拖拽红色遮罩：传送带停在最后合法位置（未继续进入障碍物）' })
    await cuaUp(page)
    await sleep(220)
    await replanReady(page, revInvalid, '非法拖拽撤回后重规划')
    near((await readSelection(page)).position[2], lastValidZ, 0.01, '松开非法拖拽后保持最后合法位置')

    // 非法拖拽把传送带停在 z≈0.31（距障碍物 O-01 约 1.8 cm）；若不回拖，后续 O-01 偏航 30° 时
    // 其旋转后的 AABB 会与传送带接触、被物理沉降推回（实测 30° → 26.6°）。
    // 为单独验证旋转，先真实回拖传送带 +0.10 m 留出间隙（O-01 z 外包络 ≈0.16 < 带面 z 下限 0.24）。
    await resetViewIso(page)
    await selectRow(page, 'object-conveyor')
    const restoreStartZ = (await readSelection(page)).position[2]
    const restoreStart = project([0.75, beltTopY, restoreStartZ])
    const restoreEnd = project([0.75, beltTopY, restoreStartZ + 0.1])
    const revRestore = (await planSnapshot(page)).revision
    await cuaDrag(page, restoreStart, restoreEnd, { steps: 12, holdMs: 240 })
    await replanReady(page, revRestore, '非法拖拽后回拖传送带 +0.10 m')
    const restoredConveyor = await readSelection(page)
    readouts.conveyorRestored = restoredConveyor.position
    near(restoredConveyor.position[2], restoreStartZ + 0.1, 0.02, '非法拖拽后回拖传送带应沿 +Z 移动约 0.10 m')
    await resetViewIso(page)
  })

  // =========================================================================
  // C05 滚轮/方向键旋转与朝向读数、旋转标签、右键旋转/删除、目标仅偏航
  // =========================================================================
  await runStep(report, 'C05 滚轮/方向键旋转、朝向读数、右键旋转/删除与标签视觉', async () => {
    await resetViewIso(page)
    await selectRow(page, 'object-O-01')
    let orient = await readAssetOrientation(page)
    for (let index = 0; index < 3; index += 1) near(orient[index], 0, 0.6, `O-01 初始欧拉角[${index}]`)

    // 真实滚轮：向上滚 2 次 → 偏航累计 2×15°（同向）
    let revBefore = (await planSnapshot(page)).revision
    await wheelOnCanvas(page, -120)
    let immediate = await pollAssetOrientation(page, orient, 1, 15 * WHEEL_UP_YAW_SIGN)
    assert(immediate.ok, `向上滚轮应立即绕世界 Y 偏航 ${15 * WHEEL_UP_YAW_SIGN}°，实际 ${JSON.stringify(immediate)}`)
    await wheelOnCanvas(page, -120)
    await replanReady(page, revBefore, '滚轮偏航 2 步后重规划')
    let settled = await readAssetOrientation(page)
    readouts.wheelYaw = settled
    near(settled[1], 30 * WHEEL_UP_YAW_SIGN, 1.5, '滚轮同向 2 次应累计偏航 ±30°')
    near(settled[0], 0, 1.2, '滚轮偏航不应改变 RX')
    near(settled[2], 0, 1.2, '滚轮偏航不应改变 RZ')
    await screenshot(page, report, '07-rotate-wheel-yaw.png', { note: '滚轮旋转 O-01：朝向读数 RY 变化' })
    // 反向滚轮 2 次回到 0
    revBefore = (await planSnapshot(page)).revision
    await wheelOnCanvas(page, 120)
    await wheelOnCanvas(page, 120)
    await replanReady(page, revBefore, '反向滚轮回正后重规划')
    settled = await readAssetOrientation(page)
    near(settled[1], 0, 1.5, '反向滚轮应回到 0°')

    // 方向键 ← +15°，→ 回正
    revBefore = (await planSnapshot(page)).revision
    await cuaKey(page, 'ArrowLeft', { afterMs: 40 })
    immediate = await pollAssetOrientation(page, settled, 1, 15)
    assert(immediate.ok, `← 应立即把偏航增加 15°，实际 ${JSON.stringify(immediate)}`)
    await replanReady(page, revBefore, '← 偏航后重规划')
    settled = await readAssetOrientation(page)
    near(settled[1], 15, 1.2, '← 后稳定偏航 +15°')
    revBefore = (await planSnapshot(page)).revision
    await cuaKey(page, 'ArrowRight', { afterMs: 40 })
    await replanReady(page, revBefore, '→ 偏航回正后重规划')
    settled = await readAssetOrientation(page)
    near(settled[1], 0, 1.2, '→ 后回正 0°')

    // 俯仰：↑ 抬起 15°；抓拍「翻转中的障碍物 + 世界朝上标签」，再 ↓ 抵消
    revBefore = (await planSnapshot(page)).revision
    await cuaKey(page, 'ArrowUp', { afterMs: 20 })
    immediate = await pollAssetOrientation(page, settled, 0, 15)
    assert(immediate.ok, `↑ 应立即绕世界 X 抬起 15°（RX），实际 ${JSON.stringify(immediate)}`)
    const tilted = await capturePng(page)
    await screenshot(page, report, '07-obstacle-tilted.png', { note: 'O-01 俯仰 15° 即刻：障碍物倾斜，标签应保持世界朝上不穿模' })
    await cropToFile(page, tilted, VISUAL.obstacleLabelRegion, path.join(outDir, '07-obstacle-tilted-label.png'), 3)
    await cuaKey(page, 'ArrowDown', { afterMs: 30 })
    await replanReady(page, revBefore, '俯仰 +15/-15 后沉降重规划')
    const settledPitch = await readAssetOrientation(page)
    readouts.pitchSettled = settledPitch
    // 俯仰抬起后自由落体回弹有约 ±3° 残差（实测），要求回落至接近水平。
    assert(Math.abs(settledPitch[0]) <= 4, `俯仰抵消后应回落至接近水平（|RX|≤4°），实际 RX=${settledPitch[0]}`)

    // 翻滚：Shift+← +15°，Shift+→ 抵消
    revBefore = (await planSnapshot(page)).revision
    await cuaKey(page, 'ArrowLeft', { modifiers: ['Shift'], afterMs: 30 })
    immediate = await pollAssetOrientation(page, settledPitch, 2, 15)
    assert(immediate.ok, `Shift+← 应立即绕世界 Z 翻滚 15°（RZ），实际 ${JSON.stringify(immediate)}`)
    await cuaKey(page, 'ArrowRight', { modifiers: ['Shift'], afterMs: 30 })
    await replanReady(page, revBefore, '翻滚 +15/-15 后沉降重规划')
    const settledRoll = await readAssetOrientation(page)
    readouts.rollSettled = settledRoll
    assert(Math.abs(settledRoll[2]) <= 4, `翻滚抵消后应回落至接近水平（|RZ|≤4°），实际 RZ=${settledRoll[2]}`)

    // Shift+滚轮：绕世界 Z 翻滚
    revBefore = (await planSnapshot(page)).revision
    await wheelOnCanvas(page, -120, { shift: true })
    immediate = await pollAssetOrientation(page, settledRoll, 2, 15 * WHEEL_UP_ROLL_SIGN)
    assert(immediate.ok, `Shift+向上滚轮应立即绕世界 Z 翻滚 ${15 * WHEEL_UP_ROLL_SIGN}°，实际 ${JSON.stringify(immediate)}`)
    await replanReady(page, revBefore, 'Shift+滚轮翻滚后重规划')
    readouts.wheelRollSettled = await readAssetOrientation(page)
    revBefore = (await planSnapshot(page)).revision
    await wheelOnCanvas(page, 120, { shift: true })
    await replanReady(page, revBefore, '反向 Shift+滚轮后重规划')
    const rollBack = await readAssetOrientation(page)

    // 目标仅允许偏航
    await selectRow(page, 'object-target')
    const targetBefore = await readTargetFields(page)
    const revTarget = (await planSnapshot(page)).revision
    await cuaKey(page, 'ArrowUp', { afterMs: 240 })
    await cuaKey(page, 'ArrowLeft', { modifiers: ['Shift'], afterMs: 240 })
    near((await readTargetFields(page)).yaw, targetBefore.yaw, 0.2, '目标 ↑ / Shift+← 应被忽略（目标仅允许偏航）')
    assert((await planSnapshot(page)).revision === revTarget, '目标被忽略的俯仰/翻滚不应触发重规划')
    revBefore = (await planSnapshot(page)).revision
    await wheelOnCanvas(page, -120)
    await replanReady(page, revBefore, '目标滚轮偏航后重规划')
    const targetWheel = await readTargetFields(page)
    const targetDelta = angleDelta(targetWheel.yaw, targetBefore.yaw)
    near(Math.abs(targetDelta), 15, 0.6, '目标滚轮应只改变 YAW ±15°')
    near(targetWheel.x, targetBefore.x, 0.002, '目标滚轮不应改变 X')
    near(targetWheel.z, targetBefore.z, 0.002, '目标滚轮不应改变 Z')
    await screenshot(page, report, '07-target-yaw.png', { note: '选中目标：滚轮仅改变 YAW 读数' })
    revBefore = (await planSnapshot(page)).revision
    await cuaKey(page, 'ArrowRight', { afterMs: 40 })
    await replanReady(page, revBefore, '目标偏航回正后重规划')
    revBefore = (await planSnapshot(page)).revision
    await fillTargetField(page, 'yaw', -19.8)
    await replanReady(page, revBefore, '目标 YAW 恢复默认')
    near((await readTargetFields(page)).yaw, -19.8, 0.2, '目标 YAW 应恢复 -19.8°')
    readouts.rollBack = rollBack

    // 右键旋转：进入旋转模式 → ← 旋转 → 右键删除
    await resetViewIso(page)
    await cuaRightClick(page, 'object-O-01')
    await screenshot(page, report, '07-asset-context.png', { note: '右键资产行：旋转 / 删除菜单' })
    const menuText = await textOf(page, 'object-context-menu')
    assert(menuText.includes('旋转') && menuText.includes('删除'), `资产右键菜单应包含旋转与删除，实际「${menuText}」`)
    await chooseContextItem(page, 'context-rotate')
    await sleep(220)
    const rotSel = await readSelection(page)
    assert(rotSel.name.includes('基准墩') && rotSel.rotationMode === true, `右键旋转应选中资产并进入旋转模式，实际 ${JSON.stringify({ name: rotSel.name, rotationMode: rotSel.rotationMode })}`)
    await screenshot(page, report, '07-rotation-mode.png', { note: '旋转模式：右栏旋转模式标签与提示' })
    const beforeRotate = await readAssetOrientation(page)
    revBefore = (await planSnapshot(page)).revision
    await cuaKey(page, 'ArrowLeft', { afterMs: 40 })
    await replanReady(page, revBefore, '右键旋转后 ← 旋转重规划')
    near(angleDelta((await readAssetOrientation(page))[1], beforeRotate[1]), 15, 1.2, '右键旋转后 ← 应使偏航 +15°')
    await screenshot(page, report, '07-after-context-rotate.png', { note: '右键旋转生效：O-01 偏航 +15°' })

    const revDelete = (await planSnapshot(page)).revision
    await cuaRightClick(page, 'object-O-01')
    await chooseContextItem(page, 'context-delete')
    await page.waitForFunction(() => !document.querySelector('[data-testid="object-O-01"]'), null, { timeout: 8000 })
    await replanReady(page, revDelete, '右键删除 O-01 后重规划')
    assert(!(await exists(page, 'object-O-01')), '右键删除后 O-01 行应消失')
    assert((await textOf(page, 'visible-count')) === '08/08', `删除 O-01 后对象计数应为 08/08，实际 ${await textOf(page, 'visible-count')}`)
    assert(!(await readSelection(page)).selected, '删除选中对象后选择应清空')
    await screenshot(page, report, '07-obstacle-deleted.png', { note: '右键删除 O-01 后重新规划' })
  })

  // =========================================================================
  // C06 新增 P-02 并 Shift 拖出工作台掉落删除
  // =========================================================================
  await runStep(report, 'C06 Shift 拖出工作台掉落删除', async () => {
    const revAdd = (await planSnapshot(page)).revision
    await addAssetViaCatalog(page, 'workpiece', 'cube')
    await replanReady(page, revAdd, '新增 P-02 后沉降重规划')
    assert(await exists(page, 'object-P-02'), '应新增 P-02 工件')
    const p2 = await readSelection(page)
    assert(p2.name.includes('标准立方体') && p2.position, '新增 P-02 应选中并显示世界坐标')
    readouts.p02Spawn = p2.position
    await screenshot(page, report, '08-p02-added.png', { note: '资产库新增 P-02 标准立方体（自动选中并成为活动工件）' })

    await resetViewIso(page)
    const start = project([p2.position[0], p2.position[1], p2.position[2]])
    const offTable = [0.2, 1.45, 1.0]
    const end = project(offTable)
    const revDrop = (await planSnapshot(page)).revision
    actions.drags += 1
    await cuaMove(page, start[0], start[1], { steps: 4 })
    await sleep(70)
    await page.keyboard.down('Shift')
    await cuaDown(page)
    for (let index = 1; index <= 16; index += 1) {
      const u = index / 16
      await cuaMove(page, start[0] + (end[0] - start[0]) * u, start[1] + (end[1] - start[1]) * u)
    }
    await sleep(260)
    const hover = await readSelection(page)
    readouts.shiftDragHover = { badge: hover.badge, position: hover.position }
    assert(hover.name.includes('标准立方体') && hover.badge.includes('可拖拽'), `Shift 拖动应选中 P-02 且悬停合法，实际「${hover.name}」/「${hover.badge}」`)
    near(hover.position[0], 0.2, 0.04, 'Shift 拖动按 1.45 m 高度映射 X')
    near(hover.position[1], 1.45, 0.02, 'Shift 拖动把 P-02 抬到 1.45 m')
    near(hover.position[2], 1.0, 0.04, 'Shift 拖动按 1.45 m 高度映射 Z')
    await screenshot(page, report, '08-shift-drag-hover.png', { note: 'Shift 拖出工作台：P-02 抬离台面悬停在台面外' })
    await cuaUp(page)
    await page.keyboard.up('Shift')
    await page.waitForFunction(() => !document.querySelector('[data-testid="object-P-02"]'), null, { timeout: 20000 })
    await replanReady(page, revDrop, 'P-02 掉台删除后重规划')
    assert(!(await exists(page, 'object-P-02')), '掉出工作台的 P-02 应删除')
    assert((await textOf(page, 'visible-count')) === '08/08', `掉台删除后计数应为 08/08，实际 ${await textOf(page, 'visible-count')}`)
    assert(!(await readSelection(page)).selected, '掉台删除后选择应清空')
    await screenshot(page, report, '08-after-drop-off.png', { note: 'P-02 掉出工作台删除，剩余工件恢复规划' })
  })

  // =========================================================================
  // C07 播放中标签隐藏（除目标）与箭头闪烁；完成→皮带输送→计数→清零
  // =========================================================================
  await runStep(report, 'C07 播放中标签隐藏/箭头闪烁、目标在皮带→输送→计数 01→清零', async () => {
    await selectRow(page, 'object-P-01')
    assert((await readSelection(page)).name.includes('标准立方体'), '应选中 P-01 以追踪输送位置')
    await resetViewIso(page)
    const beforePlay = await capturePng(page)
    await cropToFile(page, beforePlay, VISUAL.workAreaLabelRegion, path.join(outDir, '09-label-workarea-before.png'), 2)
    await cropToFile(page, beforePlay, VISUAL.targetLabelRegion, path.join(outDir, '09-label-target-before.png'), 3)
    await screenshot(page, report, '09-before-play.png', { note: '播放前：全部标签可见（作业区/障碍物/目标等）' })

    await loc(page, 'speed-2').click()
    await sleep(80)
    await loc(page, 'transport-play').click()
    await page.waitForFunction(() => (document.querySelector('[data-testid="run-status"]')?.textContent || '').includes('RUNNING'), null, { timeout: 6000 })
    await page.waitForFunction(
      () => {
        const text = document.querySelector('[data-testid="timeline-time"]')?.textContent || ''
        return Number.parseFloat(text.replace(',', '.')) >= 2.3
      },
      null,
      { timeout: 30000 },
    ).catch(() => sleep(2500))
    await sleep(240)
    const duringA = await capturePng(page)
    const duringStatus = await textOf(page, 'run-status')
    const duringTime = await textOf(page, 'timeline-time')
    const duringFlags = await readStageFlags(page)
    await saveCapture(report, '09-during-playback.png', duringA, '播放中：除目标外的标签隐藏；目标标签/圆环/箭头可见')
    await cropToFile(page, duringA, VISUAL.workAreaLabelRegion, path.join(outDir, '09-label-workarea-during.png'), 2)
    await cropToFile(page, duringA, VISUAL.targetLabelRegion, path.join(outDir, '09-label-target-during.png'), 3)
    readouts.playbackDuring = { status: duringStatus, time: duringTime, beforePlayShot: '09-before-play.png', duringShot: '09-during-playback.png' }
    assert(duringStatus.includes('RUNNING'), `抓帧时应处于播放中（RUNNING），实际「${duringStatus}」`)
    assert(duringFlags.labelsVisible === 'false', `播放中舞台 data-labels-visible 应为 false（隐藏除目标外标签），实际 ${duringFlags.labelsVisible}`)

    const labelHidden = await imageDiff(page, beforePlay, duringA, VISUAL.workAreaLabelRegion)
    readouts.labelHiddenProbe = labelHidden
    assert(
      labelHidden.meanAbsDiff > 2.5 || labelHidden.changedRatio > 0.04,
      `播放中应隐藏除目标外的标签（作业区标签区域明显变化）：${JSON.stringify(labelHidden)}`,
    )
    const targetColor = await readTargetColor(page)
    const brightIdle = await imageColorStats(page, beforePlay, VISUAL.targetLabelRegion, [230, 240, 240], 90)
    const brightDuring = await imageColorStats(page, duringA, VISUAL.targetLabelRegion, [230, 240, 240], 90)
    readouts.targetLabelProbe = {
      brightPixels: { idle: brightIdle.count, during: brightDuring.count },
    }
    // 播放前基线含部分机械臂亮像素，故要求播放中亮像素 >= 20 且不低于基线的 25%。
    assert(
      brightDuring.count >= 20 && brightDuring.count >= brightIdle.count * 0.25,
      `播放中目标标签应保留可见：亮像素 播放前 ${brightIdle.count} → 播放中 ${brightDuring.count}`,
    )

    // 播放中目标箭头仍可见且居中（闪烁的 6 帧时序在 C01 已验证；此处用播放中整帧检查目标色像素质心并留特写）。
    // 低相位时箭头透明度 0.2，混色后与目标色距离约 110；用宽容差 120 仍可把箭头与暗背景区分开（实测每帧 340–368 px）。
    const arrowDuring = await imageColorStats(page, duringA, VISUAL.targetArrowRegion, targetColor.rgb, 120)
    readouts.arrowDuring = { count: arrowDuring.count, centroid: arrowDuring.centroid }
    await cropToFile(page, duringA, VISUAL.targetArrowRegion, path.join(outDir, '09-arrow-during.png'), 4)
    const ringCenter = project([0.2, 0.886 + RING_OFFSET_Y, 0.36])
    assert(arrowDuring.count > 10 && arrowDuring.centroid, `播放中目标箭头应仍可见：目标色像素 ${arrowDuring.count}`)
    assert(Math.abs(arrowDuring.centroid[0] - ringCenter[0]) <= 6, `播放中目标箭头仍应水平居中：X=${arrowDuring.centroid[0]} vs ${ringCenter[0]}`)

    await page.waitForFunction(
      () => (document.querySelector('[data-testid="run-status"]')?.textContent || '').includes('COMPLETE'),
      null,
      { timeout: 120000 },
    )
    await sleep(200)
    assert((await readStageFlags(page)).labelsVisible === 'true', '播放完成后标签应恢复可见（data-labels-visible=true）')
    readouts.complete = { time: await textOf(page, 'timeline-time'), status: await textOf(page, 'run-status') }

    // 立即追踪带面输送（截图放在采样之后，避免截图耗时吞掉输送窗口）。
    const track = []
    const started = Date.now()
    let completeShot = false
    let transportShot = false
    while (Date.now() - started < 25000) {
      if (!(await exists(page, 'object-P-01'))) break
      const sel = await readSelection(page)
      if (sel.selected && sel.position) {
        const sample = { t: Date.now() - started, x: Number(sel.position[0].toFixed(3)), z: Number(sel.position[2].toFixed(3)) }
        track.push(sample)
        if (!completeShot && track.length >= 2) {
          completeShot = true
          await screenshot(page, report, '09-complete-on-belt.png', { note: '播放完成：工件提交到传送带目标位，随后被皮带输送' })
        } else if (completeShot && !transportShot && sample.x > 0.65) {
          transportShot = true
          await screenshot(page, report, '09-belt-transport.png', { note: '皮带把已放置工件沿 +X 送向末端容器（中途）' })
        }
      }
      await sleep(150)
    }
    readouts.completeTransportTrack = track
    assert(track.length >= 2, `播放完成后工件应沿皮带移动，实际采样 ${track.length} 次`)
    const minX = Math.min(...track.map((item) => item.x))
    const maxX = Math.max(...track.map((item) => item.x))
    assert(minX < 0.45, `输送起点应接近目标位 X≈0.20，实际最小 X=${minX}`)
    assert(maxX > 0.8, `工件应被送到末端附近，实际最大 X=${maxX}`)

    await page.waitForFunction(() => !document.querySelector('[data-testid="object-P-01"]'), null, { timeout: 15000 })
    await sleep(350)
    const collected = await planSnapshot(page)
    const counts = await readContainerState(page)
    readouts.collection = { plan: collected, counts }
    assert(!(await exists(page, 'object-P-01')), '被容器收集后 P-01 应删除')
    assert(counts.length >= 1 && counts.every((item) => item.text.includes('01')), `容器计数应增加为 01，实际 ${JSON.stringify(counts)}`)
    assert(collected.state === 'error', `活动工件被收集后计划应失效（error），实际 ${collected.state}`)
    assert(/收集容器|workpiece-collected/.test(`${collected.title} ${collected.text}`), `应显示明确收集错误，实际「${collected.title || collected.text}」`)
    await screenshot(page, report, '09-collected-count-01.png', { note: '容器收集：计数 OUT 01（行内与容器计数牌一致），计划失效并提示，未自动重求' })

    // 此时工件列表为空，新增工件按 nextAssetIndex 复用编号 P-01；下次求解同时清零计数。
    const revAdd = (await planSnapshot(page)).revision
    await addAssetViaCatalog(page, 'workpiece', 'cube')
    await replanReady(page, revAdd, '收集后新增工件重新求解')
    const countsReset = await readContainerState(page)
    readouts.countReset = countsReset
    assert(countsReset.every((item) => item.text.includes('00')), `下一次求解应清零计数，实际 ${JSON.stringify(countsReset)}`)
    assert((await textOf(page, 'plan-validation')).includes('碰撞校验通过'), '恢复求解后应显示碰撞校验通过')
    await screenshot(page, report, '10-count-reset.png', { note: '新增工件（编号复用 P-01）触发下一次求解：容器计数清零 00，计划恢复 ready' })
  })

  // =========================================================================
  // C08 目标拖到台面后规划
  // =========================================================================
  await runStep(report, 'C08 目标拖到台面、自动吸附与规划', async () => {
    await resetViewIso(page)
    await selectRow(page, 'object-target')
    const before = await readTargetFields(page)
    const beforeWorld = targetWorld(before)
    const pressed = await pressTargetRing(page, project, beforeWorld)
    assert(pressed.selection.name.includes('放置目标'), '按住目标圆环应选中目标')
    const tableSpot = [-0.3, TABLE_TOP, 0.45]
    const endPoint = project(tableSpot)
    for (let index = 1; index <= 16; index += 1) {
      const u = index / 16
      await cuaMove(page, pressed.point[0] + (endPoint[0] - pressed.point[0]) * u, pressed.point[1] + (endPoint[1] - pressed.point[1]) * u)
    }
    await sleep(280)
    const hover = await readSelection(page)
    readouts.targetHover = { badge: hover.badge, position: hover.position }
    assert(hover.name.includes('放置目标') && hover.badge.includes('可拖拽'), `目标拖到台面空位应合法，实际「${hover.name}」/「${hover.badge}」`)
    near(hover.position[0], tableSpot[0], 0.04, '目标悬停 X 跟随指针')
    near(hover.position[2], tableSpot[2], 0.04, '目标悬停 Z 跟随指针')
    near(hover.position[1], TABLE_TOP + CUBE_HALF + 0.025, 0.02, '目标悬停高度 = 台面 + 半高 + 25 mm')
    await screenshot(page, report, '11-target-drag-hover.png', { note: '目标标记拖到台面空位上方（悬停 25 mm）' })
    const revDrop = (await planSnapshot(page)).revision
    await cuaUp(page)
    await sleep(180)
    await replanReady(page, revDrop, '目标落台后重规划（自动吸附 Y）')
    const after = await readTargetFields(page)
    readouts.targetOnTable = { fields: after, world: targetWorld(after) }
    near(after.x, tableSpot[0] - BASE.x, 0.04, '目标 X 落在台面点')
    near(after.z, tableSpot[2] - BASE.z, 0.04, '目标 Z 落在台面点')
    near(after.y, TABLE_TOP + CUBE_HALF - BASE.y, 0.02, '目标 Y 自动吸附到台面 + 半高（世界 0.806）')
    const sel = await readSelection(page)
    near(sel.position[1], TABLE_TOP + CUBE_HALF, 0.02, '目标世界高度应为 0.806')
    await screenshot(page, report, '11-target-on-table.png', { note: '目标吸附到台面，自动重新规划并通过碰撞校验' })
  })

  // =========================================================================
  // C09 工作台宽度变宽（真实拖动滑块 + 截图对比 + 读数值）
  // =========================================================================
  await runStep(report, 'C09 工作台 Z 向变宽（1.5→4.0 m）：真实拖动滑块、截图对比与读数', async () => {
    const rangesBefore = await readTargetRanges(page)
    const widthBefore = await textOf(page, 'workbench-width-value')
    // 加宽前 TOP 俯视（深度方向对比）
    await loc(page, 'view-top').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="view-top"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 4000 })
    await sleep(1200)
    await screenshot(page, report, '12-top-1.50m.png', { note: '1.50 m 默认宽度 TOP 俯视（对比前后 Z 深度）' })
    await loc(page, 'view-iso').click()
    await sleep(1200)

    const slider = loc(page, 'workbench-width')
    await slider.scrollIntoViewIfNeeded()
    const box = await slider.boundingBox()
    assert(box, '应能定位工作台宽度滑块')
    const thumbX = box.x + 5
    const thumbY = box.y + box.height / 2
    const endX = box.x + box.width - 5
    const revBefore = (await planSnapshot(page)).revision
    actions.drags += 1
    await cuaMove(page, thumbX, thumbY, { steps: 4 })
    await sleep(80)
    await cuaDown(page)
    for (let index = 1; index <= 14; index += 1) {
      const u = index / 14
      await cuaMove(page, thumbX + (endX - thumbX) * u, thumbY)
    }
    await sleep(140)
    await cuaUp(page)
    await sleep(220)
    const valueAfterDrag = await textOf(page, 'workbench-width-value')
    readouts.widthDrag = { before: widthBefore, afterDrag: valueAfterDrag }
    assert(valueAfterDrag === '4.00 m', `真实拖动滑块到最右应把宽度调到 4.00 m，实际 ${valueAfterDrag}`)
    await replanReady(page, revBefore, '宽度 4.0 m 沉降重规划')
    const rangesAfter = await readTargetRanges(page)
    readouts.widthRanges = { before: rangesBefore, after: rangesAfter }
    near(rangesAfter.x.min, rangesBefore.x.min, 0.02, '加宽后目标 X 下限不变（X 长度 2.80 m 固定）')
    near(rangesAfter.x.max, rangesBefore.x.max, 0.02, '加宽后目标 X 上限不变（X 长度 2.80 m 固定）')
    near(rangesAfter.z.min, -2.02, 0.02, '4.0 m 宽度下目标 Z 下限应扩到 -2.02')
    near(rangesAfter.z.max, 1.86, 0.02, '4.0 m 宽度下目标 Z 上限应扩到 1.86')
    assert((await attrOf(page, 'plan-status', 'data-state')) === 'ready', '加宽后目标仍在台面且应规划成功')
    await screenshot(page, report, '12-wide-iso.png', { note: '4.00 m 宽台面 ISO：前后对称扩展，X 长度不变' })
    await loc(page, 'view-top').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="view-top"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 4000 })
    await sleep(1200)
    await screenshot(page, report, '12-top-4.00m.png', { note: '4.00 m 宽台面 TOP 俯视：可见 Z 向深度扩展，X 长度不变' })
    await loc(page, 'view-iso').click()
    await sleep(1200)
  })

  // =========================================================================
  // C10 极简主题按钮与纸面/蓝图切换
  // =========================================================================
  await runStep(report, 'C10 极简主题按钮与纸面/蓝图切换', async () => {
    const button = loc(page, 'theme-switch')
    const box = await button.boundingBox()
    await button.click()
    await sleep(480)
    assert((await page.locator('html').getAttribute('data-theme')) === 'paper', '点击主题按钮应切到纸面主题')
    assert((await button.getAttribute('aria-checked')) === 'true', '纸面主题下 aria-checked 应为 true')
    await screenshot(page, report, '13-paper.png', { note: '纸面主题：极简 34 px 主题按钮 + 等高线质感' })
    readouts.themeButton = { width: box?.width, height: box?.height, theme: 'paper' }
    await button.click()
    await sleep(480)
    assert((await page.locator('html').getAttribute('data-theme')) === 'blueprint', '再次点击应恢复蓝图主题')
    assert((await button.getAttribute('aria-checked')) === 'false', '蓝图主题下 aria-checked 应为 false')
    await screenshot(page, report, '13-blueprint.png', { note: '恢复蓝图主题' })
    assert(report.pageErrors.length === 0, `页面不应抛出未捕获异常，实际 ${JSON.stringify(report.pageErrors)}`)
    assert(report.console.length === 0, `控制台不应有应用错误，实际 ${JSON.stringify(report.console)}`)
    assert(report.httpErrors.length === 0, `不应有非 favicon 的资源失败，实际 ${JSON.stringify(report.httpErrors)}`)
  })

  // =========================================================================
  // C11 移动端视口（真实 390×844 / 768×1024）
  // =========================================================================
  for (const viewport of [{ width: 390, height: 844 }, { width: 768, height: 1024 }]) {
    await runStep(report, `C11 移动端视口 ${viewport.width}×${viewport.height}`, async () => {
      const opened = await openPage(browser, { viewport, locale: 'zh-CN' })
      const p = opened.page
      attachDiagnostics(p, report)
      try {
        await p.goto(url, { waitUntil: 'networkidle' })
        await waitAppReady(p)
        const metrics = await p.evaluate(() => {
          const box = (selector) => {
            const el = document.querySelector(selector)
            if (!el) return null
            const r = el.getBoundingClientRect()
            return { top: Math.round(r.top), bottom: Math.round(r.bottom), w: Math.round(r.width), h: Math.round(r.height) }
          }
          const expanded = (id) => document.querySelector(`[data-testid="${id}"]`)?.getAttribute('aria-expanded') ?? null
          return {
            bodyW: document.body.scrollWidth,
            innerW: innerWidth,
            topbar: box('.topbar'),
            stage: box('.stage'),
            timeline: box('.timeline-dock'),
            leftRail: box('.left-rail'),
            inspector: box('.inspector'),
            targetPanel: box('[data-testid="target-panel"]'),
            selectionPanel: box('[data-testid="selection-panel"]'),
            posePanel: box('[data-testid="pose-panel"]'),
            solve: box('[data-testid="solve-ik"]'),
            expanded: {
              timeline: expanded('timeline-panel-toggle'),
              ik: expanded('ik-panel-toggle'),
              selection: expanded('selection-panel-toggle'),
              pose: expanded('pose-panel-toggle'),
              objects: expanded('objects-panel-toggle'),
              joints: expanded('joints-panel-toggle'),
            },
          }
        })
        readouts[`mobile-${viewport.width}`] = metrics
        assert(metrics.bodyW === metrics.innerW, `${viewport.width} 宽度下不应横向溢出`)
        assert(metrics.stage.top === metrics.topbar.bottom, '移动端舞台应紧接顶栏')
        assert(metrics.stage.w === metrics.innerW && metrics.stage.h >= 320, `舞台应占满宽度并保持主体高度（${metrics.stage.w}×${metrics.stage.h}）`)
        assert(metrics.timeline.top === metrics.stage.bottom, '时间轴应紧接舞台')
        assert(metrics.inspector.top === metrics.timeline.bottom, '检查器应排在时间轴下方')
        assert(metrics.leftRail.top === metrics.inspector.bottom, '场景与关节面板应排在检查器之后')
        assert(Object.values(metrics.expanded).every((value) => value === 'false'), `移动端面板初始应折叠，实际 ${JSON.stringify(metrics.expanded)}`)
        assert(metrics.solve && metrics.solve.top >= metrics.timeline.top && metrics.solve.bottom <= viewport.height, '求解按钮应在首屏可见')
        assert(metrics.targetPanel.top < metrics.selectionPanel.top && metrics.selectionPanel.top < metrics.posePanel.top, '移动端右栏顺序仍为 目标位姿→选中对象→末端位姿')
        await screenshot(p, report, `14-mobile-${viewport.width}x${viewport.height}.png`, { note: `${viewport.width}×${viewport.height} 移动端：舞台主体 + 折叠面板` })
        // 展开目标面板确认可交互
        await p.getByTestId('ik-panel-toggle').click()
        await p.waitForTimeout(360)
        assert(await p.getByTestId('target-x').isVisible(), '移动端展开后目标参数应可交互')
      } finally {
        await opened.context.close()
      }
    })
  }

  await runStep(report, 'C12 全流程控制台与网络复查（含移动端页面）', async () => {
    assert(report.pageErrors.length === 0, `全部页面不应抛出未捕获异常，实际 ${JSON.stringify(report.pageErrors)}`)
    assert(report.console.length === 0, `全部页面不应有应用级 console.error，实际 ${JSON.stringify(report.console)}`)
    assert(report.httpErrors.length === 0, `不应有资源/接口失败，实际 ${JSON.stringify(report.httpErrors)}`)
  })
} catch (error) {
  failed = true
  if (!report.failures.length) report.failures.push({ step: 'unexpected', message: String(error?.message || error) })
  console.error('CUA WALKTHROUGH ERROR:', error)
  try {
    const pages = browser?.contexts().flatMap((ctx) => ctx.pages()) ?? []
    if (pages[0]) await pages[0].screenshot({ path: path.join(outDir, 'failure.png') })
  } catch {}
} finally {
  if (mainContext) await mainContext.close().catch(() => {})
  if (browser) await browser.close().catch(() => {})
}

readouts.actions = actions
readouts.screenshots = report.screenshots
readouts.assertions = report.assertions.length
report.readouts = readouts
await saveReport(report, jsonPath)
const resultOk = report.ok && !failed && report.failures.length === 0
console.log(
  `\nRESULT ${resultOk ? 'PASS' : 'FAIL'} · ${report.steps.length} steps · ${report.assertions.length} assertions · ${report.screenshots.length} screenshots · ${report.failures.length} failures · actions=${JSON.stringify(actions)}`,
)
if (!resultOk) process.exitCode = 1
