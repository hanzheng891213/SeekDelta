/**
 * SeekDelta 本轮增量 · 自动化浏览器走查（真实 Edge / WebGL2 / 真实指针与键盘）
 *
 * 运行：npm run test:browser   （或 node scripts/browser-walkthrough.mjs）
 * 环境变量：APP_URL（默认 http://127.0.0.1:5690/）、EVIDENCE_DIR（默认 test-results/visual）
 * 输出：test-results/browser-walkthrough.json + EVIDENCE_DIR 截图
 *
 * 覆盖契约（docs/本轮增量设计与分工.md 第 4–6 节）：
 *   A 组：初始布局/右栏顺序与压缩/宽度语义、四机械臂与默认规划、工作台与机械臂无遮罩、
 *         锁定/解锁与传送带/料箱拖拽（含非法拖拽）、滚轮/方向键/右键旋转与删除、Shift 掉台删除、
 *         目标拖到台面与台面放置、皮带输送→容器计数→下次求解清零、宽度变宽方向、主题/语言、
 *         控制台无错误、桌面/移动端响应式。
 *   B 组（新页面、默认场景）：阴影稳定、目标箭头闪烁/居中、播放中标签隐藏且目标标签保留、
 *         播放完成→目标在传送带→皮带输送→容器计数→错误→下次求解清零。
 *
 * 说明：像素探针仅用于阴影/标签/箭头/遮罩等视觉可见性；业务语义全部以 DOM 读数与几何断言验证。
 * 探针区域由相机投影 + 渲染源几何换算，参数集中在 VISUAL 中，集成后按实际渲染校准（不改业务断言）。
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
  allTextOf,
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
  mouseDrag,
  pressKey,
  openRowContextMenu,
  chooseContextItem,
  openRobotPicker,
  addAssetViaCatalog,
  sleep,
  parseNumbers,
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
const outDir = path.resolve(process.env.EVIDENCE_DIR || 'test-results/visual')
const jsonPath = path.resolve(process.env.WALK_RESULT || 'test-results/browser-walkthrough.json')
await mkdir(outDir, { recursive: true })

const report = createReport({ name: 'browser-walkthrough', url, outDir, jsonPath })
const assert = createAssert(report)
const results = {} // 供文档引用的关键读数

const { BASE, TABLE_TOP, CUBE_HALF, RING_RADIUS, RING_OFFSET_Y, WHEEL_UP_YAW_SIGN, WHEEL_UP_ROLL_SIGN } = SCENE

function targetWorld(fields) {
  return [BASE.x + fields.x, BASE.y + fields.y, BASE.z + fields.z]
}

function fieldsFromWorld(world) {
  return { x: world[0] - BASE.x, y: world[1] - BASE.y, z: world[2] - BASE.z }
}

function angleDelta(next, previous) {
  return ((((next - previous + 180) % 360) + 360) % 360) - 180
}

function near(actual, expected, tolerance, label) {
  assert(
    Math.abs(actual - expected) <= tolerance,
    `${label}：期望 ${expected} ±${tolerance}，实际 ${actual}`,
  )
}

async function isVisible(page, id) {
  return (await loc(page, id).count()) > 0 && loc(page, id).isVisible()
}

/** 等待一次新的规划完成，并要求解后碰撞校验通过。 */
async function replanReady(page, revBefore, label, options = {}) {
  const snap = await waitReplan(page, revBefore, { timeout: options.timeout ?? 90000, expect: 'ready' })
  assert(
    snap.validation?.validated === true,
    `${label}：ready 时应通过解后碰撞校验（plan-validation data-validated=true），实际 ${JSON.stringify(snap.validation)}`,
  )
  return snap
}

async function selectRow(page, testId) {
  await loc(page, testId).click()
  await sleep(140)
}

/** 真实按住目标圆环并保持按下，返回当前指针位置；调用方负责继续拖拽/松开。 */
async function pressTargetRing(page, project, world, halfHeight = CUBE_HALF) {
  // 目标中心在工件中心高度；圆环网格平面 = 中心 - 支撑半高 + 0.004（marker）+ 0.002（环面）。本流程中活动工件均为 cube。
  const ringY = world[1] - halfHeight + 0.006
  const radii = [RING_RADIUS, 0.065, 0.078, 0.058]
  const angles = [0, 45, 90, 135, 180, 225, 270, 315]
  for (const radius of radii) {
    for (const angle of angles) {
      const rad = (angle * Math.PI) / 180
      const point = project([
        world[0] + Math.cos(rad) * radius,
        ringY,
        world[2] + Math.sin(rad) * radius,
      ])
      await page.mouse.move(point[0], point[1], { steps: 3 })
      await sleep(50)
      await page.mouse.down()
      await sleep(150)
      const selection = await readSelection(page)
      if (selection.selected && selection.name.includes('放置目标')) {
        return { point, selection }
      }
      await page.mouse.up()
      await sleep(160)
      // 点到传送带等可拖拽固定设备会触发一次未移动的拖拽会话并重规划；等待其稳定后重试。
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

/** 读取资产朝向（RX/RY/RZ）；目标只有 YAW，不使用本函数。 */
async function readAssetOrientation(page) {
  const selection = await readSelection(page)
  assert(
    selection.selected && selection.orientation && selection.orientation.length >= 3,
    `应选中资产并显示 RX/RY/RZ 朝向读数，实际 ${JSON.stringify(selection)}`,
  )
  return selection.orientation
}

/** 轮询「指令已作用」的即时朝向读数（沉降防抖 120 ms 窗口内），用于验证单步旋转量。 */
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
    await sleep(18)
  }
  return { ok: false, orientation: last, delta: last ? angleDelta(last[axisIndex], before[axisIndex]) : null }
}

async function fillTargetField(page, field, value) {
  const input = loc(page, await targetFieldTestId(page, field))
  await input.fill(String(value))
  await input.press('Tab')
  await sleep(60)
}

async function wheelOnCanvas(page, deltaY, options = {}) {
  const rect = await readCanvasRect(page)
  await page.mouse.move(rect.x + rect.width / 2, rect.y + rect.height / 2, { steps: 4 })
  await sleep(70)
  const { shift = false } = options
  if (shift) await page.keyboard.down('Shift')
  await page.mouse.wheel(0, deltaY)
  await sleep(120)
  if (shift) await page.keyboard.up('Shift')
}

async function readAllRanges(page) {
  return readTargetRanges(page)
}

console.log(`browser-walkthrough · ${url} · evidence ${outDir}`)

let browser
let mainContext
let failed = false
try {
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: VIEWPORT, locale: 'zh-CN' })
  mainContext = opened.context
  let page = opened.page
  attachDiagnostics(page, report)

  await page.goto(url, { waitUntil: 'networkidle' })
  await waitAppReady(page)

  // =========================================================================
  // A01 初始加载、双栏顺序/压缩、宽度语义与极简主题按钮
  // =========================================================================
  await runStep(report, 'A01 初始加载、双栏顺序/压缩、宽度语义与极简主题按钮', async () => {
    assert((await page.title()).includes('AXIS-6R'), '默认页面标题应包含 AXIS-6R')
    const chrome = await readRobotChrome(page)
    assert(chrome.theme === 'blueprint', `默认主题应为 blueprint，实际 ${chrome.theme}`)
    assert(chrome.brand.includes('AXIS-6R'), `顶栏品牌应显示 AXIS-6R，实际 ${chrome.brand}`)
    assert(chrome.solver.includes('6 DOF'), `SOLVER 应显示 6 DOF，实际 ${chrome.solver}`)
    assert(chrome.hud.includes('6R WORKCELL'), `HUD 应显示 6R WORKCELL，实际 ${chrome.hud}`)
    assert((await textOf(page, 'run-status')).includes('READY'), '初始运行状态应为 READY')
    assert((await textOf(page, 'visible-count')) === '09/09', '默认应显示 9 个对象')
    const plan = await planSnapshot(page)
    assert(plan.state === 'ready', `初始场景应生成动态轨迹，实际 ${plan.state}`)
    assert(plan.validation?.validated === true, '初始轨迹应通过解后碰撞校验（data-validated=true）')
    assert((await textOf(page, 'plan-status')).includes('动态轨迹'), '规划徽标应显示动态轨迹')
    assert((await textOf(page, 'plan-validation')).includes('碰撞校验通过'), '校验徽标应显示碰撞校验通过')
    const safety = await attrOf(page, 'safety-status', 'data-kind')
    assert(safety === 'normal', `初始安全状态应为 normal，实际 ${safety}`)

    const layout = await page.evaluate(() => {
      const box = (selector) => {
        const element = document.querySelector(selector)
        if (!element) return null
        const rect = element.getBoundingClientRect()
        return {
          x: Math.round(rect.x),
          y: Math.round(rect.y),
          w: Math.round(rect.width),
          h: Math.round(rect.height),
          top: Math.round(rect.top),
          bottom: Math.round(rect.bottom),
        }
      }
      const canvas = document.querySelector('canvas.simulation-canvas')
      const gl = canvas ? canvas.getContext('webgl2') : null
      const themeButton = document.querySelector('[data-testid="theme-switch"]')
      const themeStyle = themeButton ? getComputedStyle(themeButton) : null
      const themeBefore = themeButton ? getComputedStyle(themeButton, '::before') : null
      const jointsPanel = document.querySelector('[data-testid="joints-panel"]')
      const jointsStyle = jointsPanel ? getComputedStyle(jointsPanel) : null
      const slider = document.querySelector('[data-testid="workbench-width"]')
      const assetGrid = document.querySelector('.asset-grid')
      return {
        glVersion: gl ? gl.getParameter(gl.VERSION) : null,
        canvas: box('canvas.simulation-canvas'),
        bodyW: document.body.scrollWidth,
        innerW: innerWidth,
        stage: box('.stage'),
        topbar: box('.topbar'),
        leftRail: box('.left-rail'),
        inspector: box('.inspector'),
        targetPanel: box('[data-testid="target-panel"]'),
        selectionPanel: box('[data-testid="selection-panel"]'),
        posePanel: box('[data-testid="pose-panel"]'),
        jointsPanel: box('[data-testid="joints-panel"]'),
        objectPanel: box('.object-panel'),
        jointsPosition: jointsStyle?.position ?? null,
        tcp: ['tcp-x', 'tcp-y', 'tcp-z', 'tcp-rx', 'tcp-ry', 'tcp-rz'].map((id) => {
          const element = document.querySelector(`[data-testid="${id}"]`)
          if (!element) return null
          const rect = element.getBoundingClientRect()
          return { id, top: Math.round(rect.top), left: Math.round(rect.left), h: Math.round(rect.height) }
        }),
        rotateButtons: document.querySelectorAll('[data-testid="rotate-selected-left"], [data-testid="rotate-selected-right"]').length,
        theme: themeButton
          ? {
              role: themeButton.getAttribute('role'),
              checked: themeButton.getAttribute('aria-checked'),
              width: Math.round(themeButton.getBoundingClientRect().width),
              height: Math.round(themeButton.getBoundingClientRect().height),
              before: themeBefore?.backgroundImage ?? '',
              topbar: getComputedStyle(document.querySelector('.topbar')).backgroundImage,
              text: (themeButton.textContent || '').trim(),
            }
          : null,
        slider: slider ? { value: slider.value, min: slider.min, max: slider.max, step: slider.step } : null,
        assetGrid: assetGrid ? getComputedStyle(assetGrid).gridTemplateColumns : null,
      }
    })
    results.initialLayout = layout
    assert(layout.glVersion?.startsWith('WebGL 2.0'), `应获得 WebGL 2 上下文，实际 ${layout.glVersion}`)
    assert(layout.canvas.w > 500 && layout.canvas.h > 450, `3D 画布应占据主舞台，实际 ${layout.canvas.w}×${layout.canvas.h}`)
    assert(layout.bodyW === layout.innerW, `1440 宽度下不应横向溢出（body ${layout.bodyW} / inner ${layout.innerW}）`)
    assert(layout.topbar.h === 54, `顶栏高度应保持 54，实际 ${layout.topbar.h}`)

    // 左栏：关节点动置顶 sticky；场景对象在后；工件/障碍物双列网格
    assert(layout.jointsPanel && layout.objectPanel, '应存在关节点动与场景对象面板')
    assert(layout.jointsPanel.top < layout.objectPanel.top, `关节点动应排在场景对象之前（${layout.jointsPanel.top} vs ${layout.objectPanel.top}）`)
    assert(layout.jointsPosition === 'sticky', `桌面端关节点动应为 sticky，实际 ${layout.jointsPosition}`)
    assert(layout.assetGrid && layout.assetGrid.split(' ').length === 2, `工件/障碍物应为双列网格，实际 ${layout.assetGrid}`)

    // 右栏：目标位姿（置顶）→ 选中对象 → 末端位姿
    assert(layout.targetPanel && layout.selectionPanel && layout.posePanel, '右栏应包含目标位姿、选中对象、末端位姿三个面板')
    assert(layout.targetPanel.top < layout.selectionPanel.top, `目标位姿应置顶于选中对象之前（${layout.targetPanel.top} vs ${layout.selectionPanel.top}）`)
    assert(layout.selectionPanel.top < layout.posePanel.top, `选中对象应排在末端位姿之前（${layout.selectionPanel.top} vs ${layout.posePanel.top}）`)

    // 末端位姿压缩为两行内联：X/Y/Z 同行，RX/RY/RZ 同行，两行不同行；高度压缩
    const [tx, ty, tz, rx, ry, rz] = layout.tcp
    assert(tx && ty && tz && rx && ry && rz, '末端位姿六个读数都应存在')
    assert(Math.abs(tx.top - ty.top) <= 1 && Math.abs(ty.top - tz.top) <= 1, `TCP 位置 X/Y/Z 应同一行：${tx.top}/${ty.top}/${tz.top}`)
    assert(Math.abs(rx.top - ry.top) <= 1 && Math.abs(ry.top - rz.top) <= 1, `TCP 姿态 RX/RY/RZ 应同一行：${rx.top}/${ry.top}/${rz.top}`)
    assert(tx.top !== rx.top, '位置行与姿态行应为两行')
    assert(rx.left > tx.left, '姿态行应位于位置行下方/右侧的独立行')
    assert(layout.rotateButtons === 0, '旧的左旋/右旋按钮应已移除')
    assert(layout.posePanel.h <= 190, `末端位姿面板应压缩（≤190 px），实际 ${layout.posePanel.h}`)

    // 极简主题按钮：34px、role=switch、等高线纹理背景
    assert(layout.theme, '应存在主题按钮')
    assert(layout.theme.role === 'switch', `主题按钮应保留 role=switch，实际 ${layout.theme.role}`)
    assert(layout.theme.checked === 'false', `默认 aria-checked 应为 false，实际 ${layout.theme.checked}`)
    assert(layout.theme.width === 34 && layout.theme.height === 34, `主题按钮应为 34×34，实际 ${layout.theme.width}×${layout.theme.height}`)
    assert(layout.theme.before.includes('radial-gradient'), `主题按钮应有等高线径向纹理，实际 ${layout.theme.before}`)
    assert(layout.theme.topbar.includes('radial-gradient'), `顶栏应有极淡等高线纹理，实际 ${layout.theme.topbar}`)

    // 工作台宽度语义：Z 向 1.5–4.0 m；默认 1.5；X 长度保持 2.80 m
    assert(layout.slider, '应存在工作台宽度滑块')
    assert(layout.slider.min === '1.5' && layout.slider.max === '4', `宽度滑块范围应为 1.5–4.0，实际 ${layout.slider.min}–${layout.slider.max}`)
    assert(Number(layout.slider.value) === 1.5, `默认宽度应为 1.50 m，实际 ${layout.slider.value}`)
    assert((await textOf(page, 'workbench-width-value')) === '1.50 m', `宽度读数应为 1.50 m，实际 ${await textOf(page, 'workbench-width-value')}`)
    const widthNote = await textOf(page, 'workbench-width-note')
    assert(widthNote.includes('长度保持 2.80') && widthNote.includes('对称'), `宽度提示应说明 Z 向对称扩展且长度保持 2.80 m，实际「${widthNote}」`)

    const ranges = await readAllRanges(page)
    results.initialRanges = ranges
    assert(ranges.z && Math.abs(ranges.z.min + 0.77) <= 0.02 && Math.abs(ranges.z.max - 0.61) <= 0.02, `默认 1.5 m 台面的目标 Z 范围应为 [-0.77, 0.61]，实际 ${JSON.stringify(ranges.z)}`)
    assert(ranges.x && Math.abs(ranges.x.min - 0.15) <= 0.02 && Math.abs(ranges.x.max - 1.04) <= 0.02, `6R 默认目标 X 范围应为 [0.15, 1.04]（X 长度 2.80 m + 臂展），实际 ${JSON.stringify(ranges.x)}`)

    await screenshot(page, report, 'A01-initial.png', { note: '初始布局：左栏关节置顶/双列、右栏目标→选中→末端位姿、极简主题按钮' })
  })

  // =========================================================================
  // A02 四套机械臂选择器与默认规划
  // =========================================================================
  await runStep(report, 'A02 四套机械臂选择器与默认规划（含 3R 目标偏航耦合）', async () => {
    const robots = [
      { id: 'axis-3r', name: 'AXIS-3R', shortName: 'AXIS-3R', dof: 3, reach: 0.98 },
      { id: 'axis-6rw', name: 'AXIS-6R WIDE', shortName: 'AXIS-6RW', dof: 6, reach: 1.46 },
      { id: 'axis-7r', name: 'AXIS-7R', shortName: 'AXIS-7R', dof: 7, reach: 1.23 },
      { id: 'axis-6r', name: 'AXIS-6R', shortName: 'AXIS-6R', dof: 6, reach: 1.08 },
    ]

    await openRobotPicker(page)
    assert(await isVisible(page, 'robot-picker'), '左键 R-01 应弹出机械臂选择器')
    const optionIds = await page.locator('[data-testid^="robot-option-"]').evaluateAll((nodes) => nodes.map((node) => node.getAttribute('data-testid')))
    assert(
      ['robot-option-axis-3r', 'robot-option-axis-6r', 'robot-option-axis-6rw', 'robot-option-axis-7r'].every((id) => optionIds.includes(id)),
      `选择器应提供四个候选：3R / 6R / 6RW / 7R，实际 ${JSON.stringify(optionIds)}`,
    )
    assert(await loc(page, 'object-robot').getAttribute('aria-expanded') === 'true', '选择器打开时 R-01 行 aria-expanded 应为 true')
    await screenshot(page, report, 'A02-robot-picker.png', { note: 'R-01 左键弹出的四机械臂选择器' })

    for (const robot of robots) {
      const before = await planSnapshot(page)
      if (!(await isVisible(page, 'robot-picker'))) await openRobotPicker(page)
      await loc(page, `robot-option-${robot.id}`).click()
      await sleep(160)
      assert(!(await isVisible(page, 'robot-picker')), `选择 ${robot.id} 后选择器应收起`)
      const snap = await replanReady(page, before.revision, `切换到 ${robot.name}`)
      assert(snap.state === 'ready', `${robot.name} 默认场景应规划成功`)
      const chrome = await readRobotChrome(page)
      assert(chrome.title.includes(robot.name), `document.title 应同步为 ${robot.name}，实际「${chrome.title}」`)
      // 契约：品牌显示 robot.shortName；6RW 的 shortName 实现为 AXIS-6R WIDE（全名），缩写 AXIS-6RW 亦接受。
      assert(
        [robot.name, robot.shortName].some((candidate) => chrome.brand.includes(candidate)),
        `顶栏品牌应显示 ${robot.name}（或 shortName ${robot.shortName}），实际「${chrome.brand}」`,
      )
      assert(chrome.solver.includes(`${robot.dof} DOF`), `SOLVER 应显示 ${robot.dof} DOF，实际「${chrome.solver}」`)
      assert(chrome.hud.includes(`${robot.dof}R WORKCELL`), `HUD 应显示 ${robot.dof}R WORKCELL，实际「${chrome.hud}」`)
      assert(chrome.robotCurrentName.includes(robot.name), `R-01 行应显示当前机械臂名 ${robot.name}，实际「${chrome.robotCurrentName}」`)
      const flags = await readStageFlags(page)
      assert(flags.robotId === robot.id, `舞台 data-robot-id 应同步为 ${robot.id}（场上仅一台机械臂），实际 ${flags.robotId}`)
      const joints = await readJoints(page)
      assert(joints.length === robot.dof, `${robot.name} 应显示 ${robot.dof} 个主动关节，实际 ${joints.length}（${joints.map((j) => j.id).join(',')}）`)
      assert(await exists(page, `joint-J${robot.dof}-number`), `${robot.name} 应显示 J${robot.dof} 输入`)
      if (robot.dof === 3) {
        assert(!(await exists(page, 'joint-J4-number')), '3R 不应显示 J4 主动关节输入')
        assert((await attrOf(page, 'target-panel', 'data-auto-yaw')) === 'true', '3R 目标面板应标记 YAW 自动对齐')
        assert(await isVisible(page, 'target-auto-yaw'), '3R 应显示目标偏航自动对齐提示')
      } else {
        assert((await attrOf(page, 'target-panel', 'data-auto-yaw')) === 'false', `${robot.name} 不应标记目标偏航自动对齐`)
      }
      const ranges = await readAllRanges(page)
      const expectedXMax = Math.min(2.17, robot.reach - 0.04)
      near(ranges.x.max, expectedXMax, 0.02, `${robot.name} 目标 X 上限应体现臂展/台面限制`)
      near(ranges.z.max, 0.61, 0.02, `${robot.name} 默认台面下目标 Z 上限`)

      if (robot.id === 'axis-3r') {
        // 3R 规则：目标偏航自动对齐取放方位；改目标 X 后 YAW 应自动更新。
        const revBefore = (await planSnapshot(page)).revision
        await fillTargetField(page, 'x', 0.7)
        await replanReady(page, revBefore, '3R 目标 X=0.70 重规划')
        const fieldsAfter = await readTargetFields(page)
        // 世界 (0.12, 0.886, 0.36) 的放置方位角：atan2(-(0.36-0.08), 0.12+0.58) = -21.80°
        near(fieldsAfter.yaw, -21.8, 0.6, '3R 目标 YAW 应自动对齐放置方位角')
        const revRestore = (await planSnapshot(page)).revision
        await fillTargetField(page, 'x', 0.78)
        await replanReady(page, revRestore, '3R 目标 X 恢复 0.78')
        const restored = await readTargetFields(page)
        near(restored.yaw, -19.8, 0.6, '3R 目标恢复默认位置后 YAW 应回到 -19.8°')
        results.threeRYaw = { moved: fieldsAfter.yaw, restored: restored.yaw }
      }

      // 6R 默认态已在 A01 留证；其余三臂各留一张，控制 SwiftShader 截图耗时。
      if (robot.id !== 'axis-6r') {
        await screenshot(page, report, `A02-robot-${robot.id}.png`, { note: `${robot.name} 默认规划与界面读数` })
      }
    }

    // 收尾确认回到默认 6R
    const chrome = await readRobotChrome(page)
    assert(chrome.title.includes('AXIS-6R'), '测试结束应回到默认 AXIS-6R')
    assert((await readJoints(page)).length === 6, '默认 6R 应显示 6 个关节')
  })

  // =========================================================================
  // A03 选中工作台 / 机械臂无遮罩（像素对比）
  // =========================================================================
  await runStep(report, 'A03 选中工作台/机械臂不生成选中遮罩', async () => {
    await resetViewIso(page)
    await pressKey(page, 'Escape', { afterMs: 120 })
    assert(!(await readSelection(page)).selected, 'Escape 应清除选择')
    assert((await readStageFlags(page)).labelsVisible === 'true', '静止状态舞台 data-labels-visible 应为 true')

    // 工作台：选中前后对比桌腿/台面左前区域，若存在选中遮罩会出现大范围着色
    const baselineWorkbench = await capturePng(page)
    await selectRow(page, 'object-workbench')
    const selectedWorkbench = await readSelection(page)
    assert(selectedWorkbench.name.includes('工作台'), `点击对象行应选中工作台，实际「${selectedWorkbench.name}」`)
    assert(selectedWorkbench.badge.includes('固定'), `工作台应显示固定不可移动，实际「${selectedWorkbench.badge}」`)
    await sleep(250)
    const withWorkbench = await capturePng(page)
    await screenshot(page, report, 'A03-select-workbench.png', { note: '选中工作台：3D 工作台不应出现选中遮罩' })
    const workbenchDiff = await imageDiff(page, baselineWorkbench, withWorkbench, VISUAL.workbenchMaskRegion)
    results.workbenchOverlayProbe = workbenchDiff
    assert(
      workbenchDiff.meanAbsDiff < 2.0 && workbenchDiff.changedRatio < 0.03,
      `选中工作台不应改变 3D 工作台区域像素（无遮罩）：meanAbsDiff=${workbenchDiff.meanAbsDiff}, changedRatio=${workbenchDiff.changedRatio}`,
    )

    await pressKey(page, 'Escape', { afterMs: 150 })
    assert(!(await readSelection(page)).selected, '再次 Escape 应清除工作台选择')

    // 机械臂：点 R-01 打开选择器同时选中机械臂；再点一次收起选择器，仅保留选中态
    const baselineRobot = await capturePng(page)
    await loc(page, 'object-robot').click()
    await loc(page, 'robot-picker').waitFor({ state: 'visible', timeout: 4000 })
    await loc(page, 'object-robot').click()
    await loc(page, 'robot-picker').waitFor({ state: 'detached', timeout: 4000 })
    await sleep(200)
    const selectedRobot = await readSelection(page)
    assert(selectedRobot.selected && selectedRobot.name.includes('AXIS-6R'), `应选中机械臂对象 AXIS-6R，实际「${selectedRobot.name}」`)
    assert(selectedRobot.badge.includes('固定'), `机械臂应显示固定不可移动，实际「${selectedRobot.badge}」`)
    await sleep(250)
    const withRobot = await capturePng(page)
    await screenshot(page, report, 'A03-select-robot.png', { note: '选中机械臂：机械臂本体不应出现选中遮罩' })
    const robotDiff = await imageDiff(page, baselineRobot, withRobot, VISUAL.robotMaskRegion)
    results.robotOverlayProbe = robotDiff
    assert(
      robotDiff.meanAbsDiff < 2.0 && robotDiff.changedRatio < 0.03,
      `选中机械臂不应改变机械臂区域像素（无遮罩）：meanAbsDiff=${robotDiff.meanAbsDiff}, changedRatio=${robotDiff.changedRatio}`,
    )
    await pressKey(page, 'Escape', { afterMs: 150 })
    assert(!(await readSelection(page)).selected, 'Escape 应清除机械臂选择')
  })

  // =========================================================================
  // A04 锁定/解锁与传送带、料箱拖拽
  // =========================================================================
  await runStep(report, 'A04 右键锁定/解锁与传送带、料箱真实拖拽', async () => {
    const camera = loadCamera()
    const rect = await readCanvasRect(page)
    const project = makeProjector(rect, camera)
    results.camera = { ...camera, canvas: rect }

    // 初始传送带 / 料箱位置
    await selectRow(page, 'object-conveyor')
    let conveyorSel = await readSelection(page)
    assert(conveyorSel.name.includes('传送带'), `应选中传送带，实际「${conveyorSel.name}」`)
    assert(conveyorSel.lockState === 'false', `传送带默认应未锁定，实际 data-locked=${conveyorSel.lockState}`)
    assert(conveyorSel.position, '选中传送带应显示世界坐标')
    results.conveyorInitial = conveyorSel.position
    near(conveyorSel.position[0], 0.7, 0.02, '传送带初始中心 X')
    near(conveyorSel.position[2], 0.36, 0.02, '传送带初始中心 Z')
    assert((await attrOf(page, 'lock-conveyor', 'data-locked')) === 'false', '行内锁定指示初始应为未锁定')

    const beltTopY = 0.86
    const beltStartZ = conveyorSel.position[2]
    const beltStart = project([0.75, beltTopY, beltStartZ])
    const beltEnd = project([0.75, beltTopY, beltStartZ + 0.08])

    // 锁定 → 拖动无效 → 解锁 → 拖动有效
    await openRowContextMenu(page, 'object-conveyor')
    const lockMenuText = await textOf(page, 'object-context-menu')
    assert(lockMenuText.includes('锁定') && lockMenuText.includes('C-01'), `固定设备右键菜单应包含锁定项，实际「${lockMenuText}」`)
    assert(!(await exists(page, 'context-rotate')), '传送带右键菜单不应提供旋转')
    await chooseContextItem(page, 'context-toggle-lock')
    assert((await attrOf(page, 'lock-conveyor', 'data-locked')) === 'true', '右键锁定后行内锁定指示应为已锁定')
    assert((await attrOf(page, 'selection-lock-state', 'data-locked')) === 'true', '选中面板应同步显示已锁定')
    assert((await textOf(page, 'selection-badge')).includes('已锁定'), `锁定后选择徽标应显示已锁定，实际「${await textOf(page, 'selection-badge')}」`)

    const conveyorBeforeLockedDrag = (await readSelection(page)).position
    await resetViewIso(page)
    await mouseDrag(page, beltStart, beltEnd, { steps: 10, holdMs: 200 })
    await sleep(250)
    const conveyorAfterLockedDrag = (await readSelection(page)).position
    results.conveyorLockedDrag = { before: conveyorBeforeLockedDrag, after: conveyorAfterLockedDrag }
    for (let index = 0; index < 3; index += 1) {
      near(conveyorAfterLockedDrag[index], conveyorBeforeLockedDrag[index], 0.003, `锁定状态下拖动传送带坐标[${index}]应保持不变`)
    }
    // 锁定设备不进入 movableIds，真实拖拽会落到 OrbitControls 旋转相机；先复位 ISO 再截图。
    await resetViewIso(page)
    await screenshot(page, report, 'A04-conveyor-locked.png', { note: '传送带已锁定：拖动无效，坐标不变' })

    await openRowContextMenu(page, 'object-conveyor')
    await chooseContextItem(page, 'context-toggle-lock')
    assert((await attrOf(page, 'lock-conveyor', 'data-locked')) === 'false', '再次右键应解锁传送带')
    assert((await attrOf(page, 'selection-lock-state', 'data-locked')) === 'false', '选中面板应同步显示未锁定')

    const revBeforeBeltDrag = (await planSnapshot(page)).revision
    await mouseDrag(page, beltStart, beltEnd, { steps: 14, holdMs: 240 })
    const selectionDuringBeltDrag = await readSelection(page)
    assert(selectionDuringBeltDrag.name.includes('传送带'), `拖动传送带时应保持选中传送带，实际「${selectionDuringBeltDrag.name}」`)
    await replanReady(page, revBeforeBeltDrag, '传送带拖拽落位后重规划')
    conveyorSel = await readSelection(page)
    results.conveyorDragged = conveyorSel.position
    near(conveyorSel.position[0], 0.7, 0.02, '传送带仅沿 Z 平移，中心 X 应保持 0.70')
    near(conveyorSel.position[2], 0.36 + 0.08, 0.02, '解锁后拖动传送带应沿 +Z 移动约 0.08 m')
    await screenshot(page, report, 'A04-conveyor-dragged.png', { note: '解锁后拖动传送带 +Z 0.08 m（容器随传送带平移）' })

    // 料箱：锁定 → 拖动无效 → 解锁 → 拖动有效（-Z 0.10 m，工件随箱移动）
    await selectRow(page, 'object-bin')
    let binSel = await readSelection(page)
    assert(binSel.name.includes('物料箱'), `应选中物料箱，实际「${binSel.name}」`)
    assert(binSel.lockState === 'false', '料箱默认应未锁定')
    near(binSel.position[0], -0.08, 0.02, '料箱初始中心 X')
    near(binSel.position[2], -0.34, 0.02, '料箱初始中心 Z')
    const binTopY = TABLE_TOP + 0.084
    const binClick = [-0.2, 0.84, -0.17] // 料箱前壁外表面上的点，确保射线先命中料箱
    const binPlaneStart = planeHitThroughWorld(binClick, binTopY, camera)
    const binDragEndWorld = [binPlaneStart[0], binTopY, binPlaneStart[2] - 0.1]
    const binStart = project(binClick)
    const binEnd = project(binDragEndWorld)

    await openRowContextMenu(page, 'object-bin')
    await chooseContextItem(page, 'context-toggle-lock')
    assert((await attrOf(page, 'lock-bin', 'data-locked')) === 'true', '右键锁定后料箱行内指示应为已锁定')
    assert((await textOf(page, 'selection-badge')).includes('已锁定'), '料箱锁定后选择徽标应显示已锁定')
    const binBeforeLockedDrag = (await readSelection(page)).position
    await resetViewIso(page)
    await mouseDrag(page, binStart, binEnd, { steps: 10, holdMs: 200 })
    await sleep(220)
    const binAfterLockedDrag = (await readSelection(page)).position
    results.binLockedDrag = { before: binBeforeLockedDrag, after: binAfterLockedDrag }
    for (let index = 0; index < 3; index += 1) {
      near(binAfterLockedDrag[index], binBeforeLockedDrag[index], 0.003, `锁定状态下拖动料箱坐标[${index}]应保持不变`)
    }

    await resetViewIso(page)
    await openRowContextMenu(page, 'object-bin')
    await chooseContextItem(page, 'context-toggle-lock')
    assert((await attrOf(page, 'lock-bin', 'data-locked')) === 'false', '再次右键应解锁料箱')
    const revBeforeBinDrag = (await planSnapshot(page)).revision
    await mouseDrag(page, binStart, binEnd, { steps: 14, holdMs: 240 })
    const selectionDuringBinDrag = await readSelection(page)
    assert(selectionDuringBinDrag.name.includes('物料箱'), `拖动料箱时应保持选中物料箱，实际「${selectionDuringBinDrag.name}」`)
    await replanReady(page, revBeforeBinDrag, '料箱拖拽落位后重规划')
    binSel = await readSelection(page)
    results.binDragged = binSel.position
    near(binSel.position[0], -0.08, 0.02, '料箱中心 X 应保持不变')
    near(binSel.position[2], -0.34 - 0.1, 0.02, '解锁后拖动料箱应沿 -Z 移动约 0.10 m')
    // 工件随料箱一起移动：选择 P-01 读数应仍在箱内（z ≈ -0.44, y ≈ 0.82）
    await selectRow(page, 'object-P-01')
    const cubeSel = await readSelection(page)
    assert(cubeSel.position, '选中 P-01 应显示世界坐标')
    near(cubeSel.position[2], -0.44, 0.03, '料箱内 P-01 应随箱平移（Z ≈ -0.44）')
    near(cubeSel.position[1], 0.82, 0.02, '料箱内 P-01 高度应保持 0.82')
    results.cubeAfterBinDrag = cubeSel.position
    await screenshot(page, report, 'A04-bin-dragged.png', { note: '解锁后拖动料箱 -Z 0.10 m，箱内工件随行' })

    // 非法拖拽：把传送带拖向障碍物方向（起点 z≈0.43 → 目标 z≈0.13）。
    // 语义：拖动经过的合法候选会实时生效；与障碍物重叠时显示红色非法遮罩并停在「上一个合法位置」，
    // 松开后保持该最后合法位置（不是回到拖拽起点）。
    await resetViewIso(page)
    await selectRow(page, 'object-conveyor')
    const conveyorNow = (await readSelection(page)).position
    const invalidStart = project([0.75, beltTopY, conveyorNow[2]])
    // 指针平面映射：起点落在带面中心；终点 = 平面交点向 -Z 0.30 m
    const invalidStartPlane = planeHitThroughWorld([0.75, beltTopY, conveyorNow[2]], beltTopY, camera)
    const invalidEnd = project([invalidStartPlane[0], beltTopY, invalidStartPlane[2] - 0.3])
    const revBeforeInvalid = (await planSnapshot(page)).revision
    await page.mouse.move(invalidStart[0], invalidStart[1], { steps: 4 })
    await sleep(60)
    await page.mouse.down()
    for (let index = 1; index <= 12; index += 1) {
      const u = index / 12
      await page.mouse.move(invalidStart[0] + (invalidEnd[0] - invalidStart[0]) * u, invalidStart[1] + (invalidEnd[1] - invalidStart[1]) * u)
    }
    await sleep(260)
    const invalidSel = await readSelection(page)
    results.invalidBeltDrag = { badge: invalidSel.badge, position: invalidSel.position, start: conveyorNow, targetZ: conveyorNow[2] - 0.3 }
    assert(invalidSel.badge.includes('位置不合法'), `与障碍物重叠的传送带拖拽应显示非法提示，实际「${invalidSel.badge}」`)
    const lastValidZ = invalidSel.position[2]
    assert(
      lastValidZ < conveyorNow[2] - 0.05 && lastValidZ > conveyorNow[2] - 0.25,
      `非法拖拽应停在最后合法位置（起点 ${conveyorNow[2]}，目标 ${(conveyorNow[2] - 0.3).toFixed(3)}，实际 ${lastValidZ}）`,
    )
    // 几何边界：传送带末端容器 z 下限 = 中心 - 0.19 与障碍物 z 上限 0.12 接触 → 中心约 0.31 m。
    assert(lastValidZ >= 0.28 && lastValidZ <= 0.36, `最后合法位置应在容器/障碍物接触边界附近（≈0.31 m），实际 ${lastValidZ}`)
    await screenshot(page, report, 'A04-invalid-drag-red.png', { note: '非法拖拽红色遮罩：停在最后合法位置（未继续进入障碍物）' })
    await page.mouse.up()
    await sleep(200)
    await replanReady(page, revBeforeInvalid, '非法拖拽撤回后重规划')
    const afterInvalid = (await readSelection(page)).position
    near(afterInvalid[2], lastValidZ, 0.01, '松开非法拖拽后传送带应保持最后合法位置')
    assert(!(await textOf(page, 'selection-badge')).includes('位置不合法'), '松开后非法状态应清除')
  })

  // =========================================================================
  // A05 滚轮/方向键旋转、右键旋转与删除、Shift 拖出工作台掉落删除
  // =========================================================================
  await runStep(report, 'A05 滚轮/方向键旋转与朝向读数、右键旋转/删除、Shift 掉台删除', async () => {
    await resetViewIso(page)
    await selectRow(page, 'object-O-01')
    let orient = await readAssetOrientation(page)
    results.rotationInitial = orient
    for (let index = 0; index < 3; index += 1) near(orient[index], 0, 0.6, `O-01 初始欧拉角[${index}]`)

    // 1) 方向键：← 偏航 +15°，→ 偏航 -15°；3 次连按不丢事件
    let revBefore = (await planSnapshot(page)).revision
    await pressKey(page, 'ArrowLeft', { afterMs: 40 })
    let immediate = await pollAssetOrientation(page, orient, 1, 15)
    assert(immediate.ok, `← 应立即把偏航增加 15°，实际 ${JSON.stringify(immediate)}`)
    await replanReady(page, revBefore, 'O-01 偏航 +15° 后重规划')
    let settled = await readAssetOrientation(page)
    near(settled[1], 15, 1.2, '← 后沉降完成的偏航角应保持 +15°')
    near(settled[0], 0, 1.2, '偏航旋转不应改变 RX')
    near(settled[2], 0, 1.2, '偏航旋转不应改变 RZ')

    revBefore = (await planSnapshot(page)).revision
    for (let index = 0; index < 3; index += 1) await pressKey(page, 'ArrowLeft', { afterMs: 35 })
    await replanReady(page, revBefore, 'O-01 连续 3 次 ← 后重规划')
    settled = await readAssetOrientation(page)
    results.yawAfterThreeLeft = settled
    near(settled[1], 60, 1.2, '从 +15° 起连续 3 次 ← 应累计到 +60°（事件不丢失）')

    revBefore = (await planSnapshot(page)).revision
    for (let index = 0; index < 4; index += 1) await pressKey(page, 'ArrowRight', { afterMs: 35 })
    await replanReady(page, revBefore, 'O-01 连续 4 次 → 后重规划')
    settled = await readAssetOrientation(page)
    near(settled[1], 0, 1.2, '连续 4 次 → 应回到 0°')

    // 2) 俯仰：↑ 世界 X +15°；随后 ↓ 抵消，验证沉降前即时读数与最终稳定
    revBefore = (await planSnapshot(page)).revision
    await pressKey(page, 'ArrowUp', { afterMs: 30 })
    immediate = await pollAssetOrientation(page, settled, 0, 15)
    assert(immediate.ok, `↑ 应立即绕世界 X 增加 15°（RX），实际 ${JSON.stringify(immediate)}`)
    await pressKey(page, 'ArrowDown', { afterMs: 30 })
    await replanReady(page, revBefore, 'O-01 俯仰 +15°/-15° 后沉降重规划')
    const settledPitch = await readAssetOrientation(page)
    results.pitchSettled = settledPitch
    // 物理沉降允许小幅残差（实测 15° 抬起后自由落体回弹约 ±3°），要求回到接近水平而非精确 0。
    assert(Math.abs(settledPitch[0]) <= 4, `俯仰 +15° 再 -15° 后应回落至接近水平（|RX|≤4°），实际 RX=${settledPitch[0]}`)

    // 3) 翻滚：Shift+← 世界 Z +15°；随后 Shift+→ 抵消
    revBefore = (await planSnapshot(page)).revision
    await pressKey(page, 'ArrowLeft', { modifiers: ['Shift'], afterMs: 30 })
    immediate = await pollAssetOrientation(page, settledPitch, 2, 15)
    assert(immediate.ok, `Shift+← 应立即绕世界 Z 增加 15°（RZ），实际 ${JSON.stringify(immediate)}`)
    await pressKey(page, 'ArrowRight', { modifiers: ['Shift'], afterMs: 30 })
    await replanReady(page, revBefore, 'O-01 翻滚 +15°/-15° 后沉降重规划')
    const settledRoll = await readAssetOrientation(page)
    results.rollSettled = settledRoll
    assert(Math.abs(settledRoll[2]) <= 4, `翻滚 +15° 再 -15° 后应回落至接近水平（|RZ|≤4°），实际 RZ=${settledRoll[2]}`)

    // 4) 滚轮：绕世界 Y 偏航；Shift+滚轮：绕世界 Z 翻滚
    const wheelBase = await readAssetOrientation(page)
    revBefore = (await planSnapshot(page)).revision
    await wheelOnCanvas(page, -120)
    immediate = await pollAssetOrientation(page, wheelBase, 1, 15 * WHEEL_UP_YAW_SIGN)
    assert(immediate.ok, `向上滚轮应立即绕世界 Y 偏航 ${15 * WHEEL_UP_YAW_SIGN}°，实际 ${JSON.stringify(immediate)}`)
    await replanReady(page, revBefore, '滚轮偏航后重规划')
    settled = await readAssetOrientation(page)
    results.wheelYaw = settled
    near(settled[1], 15 * WHEEL_UP_YAW_SIGN, 1.2, '滚轮偏航后最终朝向应保持')
    near(settled[0], 0, 1.2, '滚轮偏航不应改变 RX')
    near(settled[2], 0, 1.2, '滚轮偏航不应改变 RZ')

    revBefore = (await planSnapshot(page)).revision
    await wheelOnCanvas(page, 120)
    await replanReady(page, revBefore, '反向滚轮偏航后重规划')
    settled = await readAssetOrientation(page)
    near(settled[1], 0, 1.5, '反向滚轮应把偏航退回 0°')

    revBefore = (await planSnapshot(page)).revision
    await wheelOnCanvas(page, -120, { shift: true })
    immediate = await pollAssetOrientation(page, settled, 2, 15 * WHEEL_UP_ROLL_SIGN)
    assert(immediate.ok, `Shift+向上滚轮应立即绕世界 Z 翻滚 ${15 * WHEEL_UP_ROLL_SIGN}°，实际 ${JSON.stringify(immediate)}`)
    await replanReady(page, revBefore, 'Shift+滚轮翻滚后重规划')
    // 翻滚后物理沉降可能改变姿态；记录稳定值，并继续反向滚轮抵消。
    const afterRollWheel = await readAssetOrientation(page)
    results.wheelRollSettled = afterRollWheel
    revBefore = (await planSnapshot(page)).revision
    await wheelOnCanvas(page, 120, { shift: true })
    await replanReady(page, revBefore, '反向 Shift+滚轮后重规划')
    const afterRollBack = await readAssetOrientation(page)
    results.wheelRollBack = afterRollBack

    // 5) 目标仅允许偏航：↑/↓ 与 Shift+← 对目标无效；←/→ 与滚轮改变目标 YAW
    await selectRow(page, 'object-target')
    const targetBefore = await readTargetFields(page)
    const revBeforeTarget = (await planSnapshot(page)).revision
    await pressKey(page, 'ArrowUp', { afterMs: 260 })
    await pressKey(page, 'ArrowLeft', { modifiers: ['Shift'], afterMs: 260 })
    const targetAfterIgnored = await readTargetFields(page)
    near(targetAfterIgnored.yaw, targetBefore.yaw, 0.2, '目标 ↑ / Shift+← 应被忽略（目标仅允许偏航）')
    near(targetAfterIgnored.x, targetBefore.x, 0.002, '目标忽略俯仰/翻滚后 X 不应变化')
    const planAfterIgnored = await planSnapshot(page)
    assert(planAfterIgnored.revision === revBeforeTarget, '目标上被忽略的按键不应触发重规划')

    revBefore = (await planSnapshot(page)).revision
    await pressKey(page, 'ArrowLeft', { afterMs: 40 })
    await replanReady(page, revBefore, '目标偏航 +15° 后重规划')
    const targetAfterLeft = await readTargetFields(page)
    near(angleDelta(targetAfterLeft.yaw, targetBefore.yaw), 15, 0.6, '目标 ← 应使 YAW +15°')

    revBefore = (await planSnapshot(page)).revision
    await pressKey(page, 'ArrowRight', { afterMs: 40 })
    await replanReady(page, revBefore, '目标偏航 -15° 后重规划')
    near(angleDelta((await readTargetFields(page)).yaw, targetBefore.yaw), 0, 0.6, '目标 → 应把 YAW 退回原值')

    revBefore = (await planSnapshot(page)).revision
    await wheelOnCanvas(page, -120)
    await replanReady(page, revBefore, '目标滚轮偏航后重规划')
    const targetAfterWheel = await readTargetFields(page)
    near(angleDelta(targetAfterWheel.yaw, targetBefore.yaw), 15 * WHEEL_UP_YAW_SIGN, 0.6, '目标滚轮应仅改变 YAW ±15°')
    near(targetAfterWheel.x, targetBefore.x, 0.002, '目标滚轮不应改变 X')
    near(targetAfterWheel.z, targetBefore.z, 0.002, '目标滚轮不应改变 Z')
    // 恢复默认目标 YAW
    revBefore = (await planSnapshot(page)).revision
    await fillTargetField(page, 'yaw', -19.8)
    await replanReady(page, revBefore, '目标 YAW 恢复默认')
    near((await readTargetFields(page)).yaw, -19.8, 0.2, '目标 YAW 应恢复为 -19.8°')

    // 6) 右键旋转：进入旋转模式并选中资产，随后方向键可旋转
    await resetViewIso(page)
    await openRowContextMenu(page, 'object-O-01')
    const assetMenuText = await textOf(page, 'object-context-menu')
    assert(assetMenuText.includes('旋转') && assetMenuText.includes('O-01'), `资产行右键菜单应包含旋转项，实际「${assetMenuText}」`)
    assert((await exists(page, 'context-rotate')) && (await exists(page, 'context-delete')), '资产行右键菜单应提供旋转与删除')
    await chooseContextItem(page, 'context-rotate')
    await sleep(200)
    const rotatedSel = await readSelection(page)
    assert(rotatedSel.name.includes('基准墩'), `右键旋转应选中该资产，实际「${rotatedSel.name}」`)
    assert(rotatedSel.rotationMode === true, '右键旋转应进入旋转模式（selection-panel data-rotating=true）')
    assert(await isVisible(page, 'selection-rotation-mode'), '旋转模式应显示标签')
    const beforeContextRotate = await readAssetOrientation(page)
    revBefore = (await planSnapshot(page)).revision
    await pressKey(page, 'ArrowLeft', { afterMs: 40 })
    await replanReady(page, revBefore, '右键旋转后方向键旋转重规划')
    const afterContextRotate = await readAssetOrientation(page)
    near(angleDelta(afterContextRotate[1], beforeContextRotate[1]), 15, 1.2, '右键旋转后 ← 应使偏航 +15°')
    await screenshot(page, report, 'A05-context-rotate.png', { note: '右键旋转：旋转模式标签与朝向读数' })

    // 7) 右键删除 O-01
    const revBeforeDelete = (await planSnapshot(page)).revision
    await openRowContextMenu(page, 'object-O-01')
    assert((await exists(page, 'context-delete')), '资产行右键菜单应提供删除')
    await chooseContextItem(page, 'context-delete')
    await page.waitForFunction(() => !document.querySelector('[data-testid="object-O-01"]'), null, { timeout: 8000 })
    await replanReady(page, revBeforeDelete, '删除 O-01 后重规划')
    assert(!(await exists(page, 'object-O-01')), 'O-01 行应被删除')
    assert((await textOf(page, 'visible-count')) === '08/08', `删除障碍物后对象计数应为 08/08，实际 ${await textOf(page, 'visible-count')}`)
    assert(!(await readSelection(page)).selected, '删除被选中资产后选择应清空')
    await screenshot(page, report, 'A05-obstacle-deleted.png', { note: '右键删除障碍物 O-01 后重新规划与计数更新' })

    // 8) 新增 P-02 并以 Shift 拖出工作台 → 掉落删除
    const revBeforeAdd = (await planSnapshot(page)).revision
    await addAssetViaCatalog(page, 'workpiece', 'cube')
    await replanReady(page, revBeforeAdd, '新增 P-02 工件后沉降重规划')
    assert(await exists(page, 'object-P-02'), '应新增 P-02 工件行')
    assert((await textOf(page, 'visible-count')) === '09/09', `新增 P-02 后对象计数应为 09/09，实际 ${await textOf(page, 'visible-count')}`)
    const p2 = await readSelection(page)
    assert(p2.name.includes('标准立方体'), `新增 P-02 应自动选中，实际「${p2.name}」`)
    assert(p2.position, '新增 P-02 应显示世界坐标')
    results.p02Spawn = p2.position

    const camera = loadCamera()
    const rect = await readCanvasRect(page)
    const project = makeProjector(rect, camera)
    await resetViewIso(page)
    const p2Start = project([p2.position[0], p2.position[1], p2.position[2]])
    const offTableWorld = [0.2, 1.45, 1.0]
    const p2End = project(offTableWorld)
    const revBeforeDrop = (await planSnapshot(page)).revision
    await page.mouse.move(p2Start[0], p2Start[1], { steps: 4 })
    await sleep(70)
    await page.keyboard.down('Shift')
    await page.mouse.down()
    for (let index = 1; index <= 16; index += 1) {
      const u = index / 16
      await page.mouse.move(p2Start[0] + (p2End[0] - p2Start[0]) * u, p2Start[1] + (p2End[1] - p2Start[1]) * u)
    }
    await sleep(260)
    const hover = await readSelection(page)
    assert(hover.name.includes('标准立方体'), `Shift 拖动应选中 P-02，实际「${hover.name}」`)
    assert(hover.badge.includes('可拖拽'), `Shift 抬起 P-02 在空处悬停应为合法，实际「${hover.badge}」`)
    near(hover.position[0], 0.2, 0.04, 'Shift 拖动时应按 1.45 m 高度映射指针 X')
    near(hover.position[1], 1.45, 0.02, 'Shift 拖动应把 P-02 抬到 1.45 m')
    near(hover.position[2], 1.0, 0.04, 'Shift 拖动时应按 1.45 m 高度映射指针 Z')
    await screenshot(page, report, 'A05-shift-drag-offtable.png', { note: 'Shift 拖出工作台：工件被抬离台面，悬停在台面外' })
    await page.mouse.up()
    await page.keyboard.up('Shift')
    await page.waitForFunction(() => !document.querySelector('[data-testid="object-P-02"]'), null, { timeout: 20000 })
    await replanReady(page, revBeforeDrop, 'P-02 掉台删除后重规划')
    assert(!(await exists(page, 'object-P-02')), '掉出工作台的 P-02 应从对象列表删除')
    assert((await textOf(page, 'visible-count')) === '08/08', `掉台删除后对象计数应为 08/08，实际 ${await textOf(page, 'visible-count')}`)
    const afterDrop = await readSelection(page)
    assert(!afterDrop.selected, '掉台删除后选择应清空')
    assert((await textOf(page, 'plan-status')).includes('动态轨迹'), '掉台删除后剩余工件应重新生成轨迹')
    results.dropOff = { removed: 'P-02', visibleCount: await textOf(page, 'visible-count') }
    await screenshot(page, report, 'A05-after-drop-off.png', { note: 'Shift 拖出工作台后 P-02 删除并恢复规划' })
  })

  // =========================================================================
  // A06 目标拖到台面 → 吸附 → 规划 → 播放后工件留在台面
  // =========================================================================
  await runStep(report, 'A06 目标拖到台面、自动吸附与台面放置后不被输送', async () => {
    const camera = loadCamera()
    const rect = await readCanvasRect(page)
    const project = makeProjector(rect, camera)
    await resetViewIso(page)
    await selectRow(page, 'object-target')
    const targetBefore = await readTargetFields(page)
    const targetBeforeWorld = targetWorld(targetBefore)
    results.targetBeforeDrag = { fields: targetBefore, world: targetBeforeWorld }

    const pressed = await pressTargetRing(page, project, targetBeforeWorld)
    assert(pressed.selection.name.includes('放置目标'), '按住目标圆环应选中目标')
    const tableSpot = [-0.3, TABLE_TOP, 0.45]
    const endPoint = project(tableSpot)
    for (let index = 1; index <= 16; index += 1) {
      const u = index / 16
      await page.mouse.move(pressed.point[0] + (endPoint[0] - pressed.point[0]) * u, pressed.point[1] + (endPoint[1] - pressed.point[1]) * u)
    }
    await sleep(280)
    const hover = await readSelection(page)
    assert(hover.name.includes('放置目标'), `拖动中应保持选中目标，实际「${hover.name}」`)
    assert(hover.badge.includes('可拖拽'), `台面空位应为合法目标位置，实际「${hover.badge}」`)
    assert(hover.position, '拖动中应显示目标世界坐标')
    near(hover.position[0], tableSpot[0], 0.04, '目标悬停世界 X 应跟随指针')
    near(hover.position[2], tableSpot[2], 0.04, '目标悬停世界 Z 应跟随指针')
    near(hover.position[1], TABLE_TOP + CUBE_HALF + 0.025, 0.02, '目标悬停高度应为台面 + 半高 + 25 mm')

    const revBeforeDrop = (await planSnapshot(page)).revision
    await page.mouse.up()
    await sleep(180)
    await replanReady(page, revBeforeDrop, '目标落到台面后重规划（自动吸附 Y）')
    const targetAfter = await readTargetFields(page)
    results.targetOnTable = { fields: targetAfter, world: targetWorld(targetAfter) }
    near(targetAfter.x, tableSpot[0] - BASE.x, 0.04, '目标 X 应落在台面目标点')
    near(targetAfter.z, tableSpot[2] - BASE.z, 0.04, '目标 Z 应落在台面目标点')
    near(targetAfter.y, TABLE_TOP + CUBE_HALF - BASE.y, 0.02, '目标 Y 应自动吸附到台面 + 半高（世界 0.806）')
    const targetSel = await readSelection(page)
    assert(targetSel.name.includes('放置目标'), '目标落位后应保持选中')
    near(targetSel.position[1], TABLE_TOP + CUBE_HALF, 0.02, '目标世界高度应为 0.806')
    await screenshot(page, report, 'A06-target-on-table.png', { note: '目标吸附到台面并通过解后校验规划' })

    // 播放并完成：工件放到台面目标处，不进入传送带
    const activeBefore = await readSelection(page)
    assert(activeBefore.name.includes('放置目标'), '播放前目标应保持选中')
    await loc(page, 'speed-2').click()
    await sleep(80)
    await loc(page, 'transport-play').click()
    await page.waitForFunction(() => (document.querySelector('[data-testid="run-status"]')?.textContent || '').includes('RUNNING'), null, { timeout: 6000 })
    await page.waitForFunction(
      () => (document.querySelector('[data-testid="run-status"]')?.textContent || '').includes('COMPLETE'),
      null,
      { timeout: 120000 },
    )
    await sleep(250)
    results.playbackOnTable = { status: await textOf(page, 'run-status'), time: await textOf(page, 'timeline-time') }
    await screenshot(page, report, 'A06-complete-table.png', { note: '目标在台面：播放完成，工件留在台面' })

    await selectRow(page, 'object-P-01')
    const placedSel = await readSelection(page)
    assert(placedSel.name.includes('标准立方体'), `应选中 P-01，实际「${placedSel.name}」`)
    assert(placedSel.position, 'P-01 应显示世界坐标')
    near(placedSel.position[0], targetWorld(targetAfter)[0], 0.025, 'P-01 放置后 X 应对准台面目标')
    near(placedSel.position[1], TABLE_TOP + CUBE_HALF, 0.02, 'P-01 放置后应停在台面上')
    near(placedSel.position[2], targetWorld(targetAfter)[2], 0.025, 'P-01 放置后 Z 应对准台面目标')
    const countsAfterComplete = await readContainerState(page)
    results.containerAfterTableComplete = countsAfterComplete
    assert(
      countsAfterComplete.every((item) => item.text.includes('00')),
      `目标在台面时放置完成后容器计数应保持 00，实际 ${JSON.stringify(countsAfterComplete)}`,
    )
    // 等待 1.6 s：台面上的工件不应被传送带输送或删除
    await sleep(1600)
    assert(await exists(page, 'object-P-01'), '目标在台面时 P-01 不应被收集删除')
    const stillSel = await readSelection(page)
    near(stillSel.position[0], placedSel.position[0], 0.005, '等待 1.6 s 后 P-01 X 不应移动（不随皮带）')
    near(stillSel.position[2], placedSel.position[2], 0.005, '等待 1.6 s 后 P-01 Z 不应移动')
    near((await readTargetFields(page)).x, targetAfter.x, 0.002, '等待后目标 X 不应改变')
  })

  // =========================================================================
  // A07 皮带输送工件 → 容器计数增加 → 失败 → 下次求解清零
  // =========================================================================
  await runStep(report, 'A07 工件上带→皮带输送→容器计数→下次求解清零', async () => {
    // 目标仍在台面；P-01 在台面目标处且已选中。把 P-01 拖到传送带。
    await selectRow(page, 'object-conveyor')
    const conveyorSel = await readSelection(page)
    const beltZ = conveyorSel.position[2]
    results.beltZForDrop = beltZ
    await selectRow(page, 'object-P-01')
    const before = await readSelection(page)
    assert(before.name.includes('标准立方体'), '应选中 P-01 作为拖拽对象')
    assert(before.position, 'P-01 应显示世界坐标')

    const camera = loadCamera()
    const rect = await readCanvasRect(page)
    const project = makeProjector(rect, camera)
    await resetViewIso(page)
    const p1Start = project([before.position[0], before.position[1], before.position[2]])
    const beltSpot = [0.62, 0.86, beltZ]
    const p1End = project(beltSpot)
    const revBefore = (await planSnapshot(page)).revision
    await mouseDrag(page, p1Start, p1End, { steps: 16, holdMs: 260 })
    const afterDrop = await readSelection(page)
    assert(afterDrop.name.includes('标准立方体'), `拖到皮带后应保持选中 P-01，实际「${afterDrop.name}」`)
    assert(afterDrop.badge.includes('可拖拽'), `落在带面上应为合法位置，实际「${afterDrop.badge}」`)

    // 立即开始追踪 P-01 沿 +X 被输送（截图放在采样之后，避免截图耗时吞掉输送窗口）。
    const track = []
    const started = Date.now()
    let onBeltShot = false
    let transportShot = false
    while (Date.now() - started < 25000) {
      if (!(await exists(page, 'object-P-01'))) break
      const sel = await readSelection(page)
      if (sel.selected && sel.position) {
        const sample = { t: Date.now() - started, x: Number(sel.position[0].toFixed(3)), y: Number(sel.position[1].toFixed(3)), z: Number(sel.position[2].toFixed(3)) }
        track.push(sample)
        if (!onBeltShot && track.length >= 2) {
          onBeltShot = true
          await screenshot(page, report, 'A07-workpiece-on-belt.png', { note: 'P-01 被拖到传送带带面上（沉降/开始输送）' })
        } else if (onBeltShot && !transportShot && sample.x > beltSpot[0] + 0.15) {
          transportShot = true
          await screenshot(page, report, 'A07-belt-transport.png', { note: '皮带把 P-01 沿 +X 送向末端容器（中途）' })
        }
      }
      await sleep(150)
    }
    results.beltTransportTrack = track
    assert(track.length >= 2, `P-01 在皮带上应被持续输送，实际只记录到 ${track.length} 个位置样本`)
    near(track[0].x, beltSpot[0], 0.06, 'P-01 落带后首个采样应仍在放料点附近')
    const minX = Math.min(...track.map((item) => item.x))
    const maxX = Math.max(...track.map((item) => item.x))
    assert(maxX > beltSpot[0] + 0.15, `P-01 应沿 +X 明显移动（放料点 ${beltSpot[0]}，观测到 ${minX} → ${maxX}）`)
    for (const sample of track) near(sample.z, beltZ, 0.03, '皮带输送过程中 P-01 的 Z 应保持在带中心')
    near(track[track.length - 1].y, 0.886, 0.03, '皮带输送过程中 P-01 高度应保持在带面上')

    await page.waitForFunction(() => !document.querySelector('[data-testid="object-P-01"]'), null, { timeout: 15000 })
    await sleep(300)
    const collected = await planSnapshot(page)
    const counts = await readContainerState(page)
    results.collection = { plan: collected, counts }
    assert(!(await exists(page, 'object-P-01')), '被收集后 P-01 对象行应被删除')
    assert(counts.length >= 1 && counts.every((item) => item.text.includes('01')), `容器计数应增加为 01，实际 ${JSON.stringify(counts)}`)
    assert(collected.state === 'error', `活动工件被收集后计划应失效（error），实际 ${collected.state}`)
    assert(
      /工件已送入收集容器|workpiece-collected|收集容器/.test(`${collected.title} ${collected.text}`),
      `收集后应给出明确错误（工件已送入收集容器），实际「${collected.title || collected.text}」`,
    )
    assert(!(await exists(page, 'plan-validation')), '计划失效（error）时不应显示碰撞校验通过徽标')
    await screenshot(page, report, 'A07-collected-count-01.png', { note: '活动工件入容器：计数 01、计划失效并提示，未自动重求解' })

    // 下一次求解清零：新增工件 → 沉降 + 重规划 → 计数 00、ready。
    // 此时 P-01 已被收集、工件列表为空，编号复用规则（nextAssetIndex）使新工件为 P-01。
    const revBeforeAdd = (await planSnapshot(page)).revision
    await addAssetViaCatalog(page, 'workpiece', 'cube')
    await replanReady(page, revBeforeAdd, '收集后新增工件重新求解')
    const countsAfterReset = await readContainerState(page)
    results.countReset = countsAfterReset
    assert(countsAfterReset.every((item) => item.text.includes('00')), `下一次求解应把容器计数清零为 00，实际 ${JSON.stringify(countsAfterReset)}`)
    assert(await exists(page, 'object-P-01'), '收集后新增工件应复用编号 P-01（nextAssetIndex 取最小可用编号）')
    assert((await textOf(page, 'plan-validation')).includes('碰撞校验通过'), '重新求解成功后应显示碰撞校验通过')
    await screenshot(page, report, 'A07-count-reset.png', { note: '新增工件（编号复用 P-01）触发下一次求解：容器计数清零 00，计划恢复 ready' })
  })

  // =========================================================================
  // A08 工作台宽度：Z 向变宽、X 长度保持 2.80 m（截图对比 + 数值）
  // =========================================================================
  await runStep(report, 'A08 工作台 Z 向变宽（1.5→4.0 m）与 X 长度保持', async () => {
    const rangesBefore = await readAllRanges(page)
    const widthBefore = await textOf(page, 'workbench-width-value')

    // 默认宽度 TOP 俯视截图（与加宽后对比深度方向）
    await loc(page, 'view-top').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="view-top"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 4000 })
    await sleep(1100)
    await screenshot(page, report, 'A08-top-1.50m.png', { note: '1.50 m 默认宽度 TOP 俯视（对比 Z 向深度）' })
    await loc(page, 'view-iso').click()
    await sleep(1100)

    const revBefore = (await planSnapshot(page)).revision
    const slider = loc(page, 'workbench-width')
    await slider.focus()
    await page.keyboard.press('End')
    await sleep(200)
    await replanReady(page, revBefore, '宽度调到 4.0 m 后沉降重规划')
    assert((await textOf(page, 'workbench-width-value')) === '4.00 m', `宽度读数应更新为 4.00 m，实际 ${await textOf(page, 'workbench-width-value')}`)
    assert((await slider.inputValue()) === '4', `滑块值应为 4，实际 ${await slider.inputValue()}`)
    const rangesAfter = await readAllRanges(page)
    results.widthChange = { widthBefore, widthAfter: await textOf(page, 'workbench-width-value'), rangesBefore, rangesAfter }
    assert(rangesBefore.x && rangesAfter.x, '加宽前后都应读取到目标 X 范围')
    near(rangesAfter.x.min, rangesBefore.x.min, 0.02, '加宽后目标 X 下限应保持不变（X 长度 2.80 m 固定）')
    near(rangesAfter.x.max, rangesBefore.x.max, 0.02, '加宽后目标 X 上限应保持不变（X 长度 2.80 m 固定）')
    near(rangesAfter.z.min, -2.02, 0.02, '4.0 m 宽度下目标 Z 下限应扩展到 -2.02')
    near(rangesAfter.z.max, 1.86, 0.02, '4.0 m 宽度下目标 Z 上限应扩展到 1.86')
    assert(
      Math.abs(rangesAfter.z.max - rangesAfter.z.min) > Math.abs(rangesBefore.z.max - rangesBefore.z.min) + 2,
      `Z 向范围应随宽度明显扩展：${JSON.stringify(rangesBefore.z)} → ${JSON.stringify(rangesAfter.z)}`,
    )
    assert((await attrOf(page, 'plan-status', 'data-state')) === 'ready', '加宽后目标仍在台面且应规划成功')
    assert(await exists(page, 'object-P-01'), '加宽后工件仍应保留')

    await screenshot(page, report, 'A08-wide-iso.png', { note: '4.00 m 宽台面 ISO 视角' })
    await loc(page, 'view-top').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="view-top"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 4000 })
    await sleep(1100)
    await screenshot(page, report, 'A08-top-4.00m.png', { note: '4.00 m 宽台面 TOP 俯视：可见前后（Z）对称扩展，X 长度不变' })
    await loc(page, 'view-iso').click()
    await sleep(1100)
  })

  // =========================================================================
  // A09 主题/语言切换、控制台无应用错误
  // =========================================================================
  await runStep(report, 'A09 极简主题按钮纸面/蓝图切换、语言切换与零控制台错误', async () => {
    const themeButton = loc(page, 'theme-switch')
    await themeButton.click()
    await sleep(450)
    assert((await page.locator('html').getAttribute('data-theme')) === 'paper', '主题按钮应切到纸面主题')
    assert((await themeButton.getAttribute('aria-checked')) === 'true', '纸面主题下 aria-checked 应为 true')
    await screenshot(page, report, 'A09-paper-theme.png', { note: '纸面主题（极简主题按钮）' })
    const paperTokens = await page.evaluate(() => ({
      theme: document.documentElement.dataset.theme,
      accent: getComputedStyle(document.documentElement).getPropertyValue('--color-accent').trim(),
      stage: getComputedStyle(document.documentElement).getPropertyValue('--scene-stage-bg').trim(),
    }))
    await themeButton.click()
    await sleep(450)
    assert((await page.locator('html').getAttribute('data-theme')) === 'blueprint', '再次点击应恢复蓝图主题')
    assert((await themeButton.getAttribute('aria-checked')) === 'false', '蓝图主题下 aria-checked 应为 false')

    await loc(page, 'lang-en').click()
    await sleep(220)
    assert((await textOf(page, 'plan-status')).includes('Dynamic plan'), `英文下规划徽标应本地化，实际「${await textOf(page, 'plan-status')}」`)
    assert((await page.locator('#selection-heading').innerText()).includes('Selected object'), '英文下右栏选中对象标题应本地化')
    assert((await page.locator('#target-heading').innerText()).includes('Target pose'), '英文下目标面板标题应本地化')
    assert((await page.locator('#tcp-heading').innerText()).includes('End-effector'), '英文下末端位姿标题应本地化')
    await screenshot(page, report, 'A09-en-blueprint.png', { note: '英文界面 + 蓝图主题' })
    await loc(page, 'lang-zh').click()
    await sleep(220)
    assert((await page.locator('#selection-heading').innerText()).includes('选中对象'), '切回中文后标题应恢复')

    results.themeTokens = paperTokens
    assert(report.pageErrors.length === 0, `页面不应抛出未捕获异常，实际 ${JSON.stringify(report.pageErrors)}`)
    assert(report.console.length === 0, `控制台不应有应用错误，实际 ${JSON.stringify(report.console)}`)
    assert(report.httpErrors.length === 0, `不应有非 favicon 的资源/请求失败，实际 ${JSON.stringify(report.httpErrors)}`)
  })

  await mainContext.close()

  // =========================================================================
  // B 组：新页面默认场景（视觉探针 + 目标在传送带的播放/输送/清零）
  // =========================================================================
  const openedB = await openPage(browser, { viewport: VIEWPORT, locale: 'zh-CN' })
  mainContext = openedB.context
  const pageB = openedB.page
  attachDiagnostics(pageB, report)
  await pageB.goto(url, { waitUntil: 'networkidle' })
  await waitAppReady(pageB)
  const cameraB = loadCamera()
  const rectB = await readCanvasRect(pageB)
  const projectB = makeProjector(rectB, cameraB)

  await runStep(report, 'B01 阴影稳定（TOP 视料箱）、目标箭头闪烁/居中与标签基线', async () => {
    await screenshot(pageB, report, 'B01-idle-iso.png', { note: '默认场景初始 ISO（标签全部可见）' })
    const idleA = await capturePng(pageB)

    // 料箱阴影/共面稳定性：TOP 俯视连拍 3 帧，检查料箱内底区域无闪烁/条纹抖动
    await loc(pageB, 'view-top').click()
    await pageB.waitForFunction(() => document.querySelector('[data-testid="view-top"]')?.getAttribute('aria-pressed') === 'true', null, { timeout: 4000 })
    await sleep(1200)
    await screenshot(pageB, report, 'B01-top-idle.png', { note: 'TOP 俯视：料箱内底/底板共面与阴影检查' })
    const binFrames = []
    for (let index = 0; index < 3; index += 1) {
      binFrames.push(await capturePng(pageB))
      if (index < 2) await sleep(380)
    }
    const binDiff01 = await imageDiff(pageB, binFrames[0], binFrames[1], VISUAL.binTopViewRegion)
    const binDiff12 = await imageDiff(pageB, binFrames[1], binFrames[2], VISUAL.binTopViewRegion)
    results.binShadowProbe = { diff01: binDiff01, diff12: binDiff12 }
    assert(
      binDiff01.meanAbsDiff < 1.6 && binDiff12.meanAbsDiff < 1.6,
      `料箱内底区域静止时应稳定无闪烁：帧差 ${binDiff01.meanAbsDiff} / ${binDiff12.meanAbsDiff}（阈值 1.6）`,
    )
    await cropToFile(pageB, binFrames[0], VISUAL.binTopViewRegion, path.join(outDir, 'B01-bin-closeup-top.png'), 3)

    // 回到 ISO 做箭头/标签探针
    await loc(pageB, 'view-iso').click()
    await sleep(1200)
    const targetInfo = await readTargetFields(pageB)
    const targetWorldPos = targetWorld(targetInfo)
    const targetColor = await readTargetColor(pageB)
    results.targetColor = targetColor
    // 目标箭头：6 帧（间隔错开闪烁周期 1.05 s，避免采样混叠）。
    // 闪烁判定用箭头本体区域的原始平均亮度（不受颜色阈值影响）；居中判定用目标色像素质心。
    const arrowFrames = []
    const arrowGaps = [260, 420, 180, 520, 300]
    for (let index = 0; index < 6; index += 1) {
      arrowFrames.push(await capturePng(pageB))
      if (index < arrowGaps.length) await sleep(arrowGaps[index])
    }
    const arrowStats = []
    const arrowCore = []
    for (const frame of arrowFrames) {
      arrowStats.push(await imageColorStats(pageB, frame, VISUAL.targetArrowRegion, targetColor.rgb, 62))
      arrowCore.push(await imageRegionStats(pageB, frame, VISUAL.targetArrowCoreRegion))
    }
    results.arrowStats = arrowStats.map((item) => ({ count: item.count, meanLuma: item.meanLuma, centroid: item.centroid, bbox: item.bbox }))
    results.arrowCoreLuma = arrowCore.map((item) => item.meanLuma)
    const counts = arrowStats.map((item) => item.count)
    assert(Math.max(...counts) > 10, `目标箭头/标记应使用主题目标色可见，实际像素数 ${counts.join(',')}`)
    const coreLumaRange = Math.max(...arrowCore.map((item) => item.meanLuma)) - Math.min(...arrowCore.map((item) => item.meanLuma))
    results.arrowBlink = { counts, coreLuma: results.arrowCoreLuma, coreLumaRange: Number(coreLumaRange.toFixed(2)) }
    assert(
      coreLumaRange > 5,
      `目标箭头应持续闪烁（6 帧箭头区域平均亮度应变化 >5）：coreLuma=${results.arrowCoreLuma.join(',')} range=${coreLumaRange.toFixed(2)}`,
    )
    const ringCenter = projectB([targetWorldPos[0], targetWorldPos[1] + RING_OFFSET_Y, targetWorldPos[2]])
    const arrowCentroids = arrowStats.filter((item) => item.centroid).map((item) => item.centroid[0])
    results.arrowCenter = { ringCenterX: ringCenter[0], centroids: arrowCentroids }
    assert(arrowCentroids.length > 0, '应能在目标箭头区域检测到目标色像素')
    // 箭头位于圆心正上方：目标色像素质心 X 应与圆环中心 X 对齐（实测 691.9 vs 692）。
    const bestIndex = counts.indexOf(Math.max(...counts))
    const best = arrowStats[bestIndex]
    assert(
      Math.abs(best.centroid[0] - ringCenter[0]) <= 5,
      `目标箭头应水平居中于圆环（X=${best.centroid[0]} vs 圆环中心 X=${ringCenter[0]}）`,
    )
    const lowIndex = arrowCore.reduce((acc, item, index) => (item.meanLuma < arrowCore[acc].meanLuma ? index : acc), 0)
    const highIndex = arrowCore.reduce((acc, item, index) => (item.meanLuma > arrowCore[acc].meanLuma ? index : acc), 0)
    await cropToFile(pageB, arrowFrames[lowIndex], VISUAL.targetArrowRegion, path.join(outDir, 'B01-target-arrow-low.png'), 4)
    await cropToFile(pageB, arrowFrames[highIndex], VISUAL.targetArrowRegion, path.join(outDir, 'B01-target-arrow-high.png'), 4)

    // 标签基线：作业区标签可见（供 B02 播放中隐藏对比）
    results.labelsBaseline = { targetColor: targetColor.raw }
    await cropToFile(pageB, idleA, VISUAL.workAreaLabelRegion, path.join(outDir, 'B01-label-workarea-idle.png'), 2)
    await cropToFile(pageB, idleA, VISUAL.targetLabelRegion, path.join(outDir, 'B01-label-target-idle.png'), 3)
  })

  await runStep(report, 'B02 播放中标签隐藏（目标标签保留）、箭头闪烁，完成后目标在传送带→输送→计数→错误→清零', async () => {
    // 选中 P-01 便于追踪带面输送位置；播放前记录基线
    await selectRow(pageB, 'object-P-01')
    assert((await readSelection(pageB)).name.includes('标准立方体'), '应选中 P-01')
    await resetViewIso(pageB)
    const beforePlay = await capturePng(pageB)
    await cropToFile(pageB, beforePlay, VISUAL.workAreaLabelRegion, path.join(outDir, 'B02-label-workarea-before-play.png'), 2)
    await cropToFile(pageB, beforePlay, VISUAL.targetLabelRegion, path.join(outDir, 'B02-label-target-before-play.png'), 3)

    await loc(pageB, 'speed-2').click()
    await sleep(80)
    await loc(pageB, 'transport-play').click()
    await pageB.waitForFunction(() => (document.querySelector('[data-testid="run-status"]')?.textContent || '').includes('RUNNING'), null, { timeout: 6000 })
    // 等待播放时间推进到约 2.4 s，再抓取「运动期间」多帧
    await pageB.waitForFunction(
      () => {
        const text = document.querySelector('[data-testid="timeline-time"]')?.textContent || ''
        const match = /(\d+):?(\d+)?\.?\d*/.exec(text)
        return text.trim().length > 0 && Number.parseFloat(text.replace(',', '.')) >= 2.3
      },
      null,
      { timeout: 30000 },
    ).catch(async () => {
      await sleep(2500)
    })
    await sleep(250)
    const duringA = await capturePng(pageB)
    const duringStatus = await textOf(pageB, 'run-status')
    const duringTime = await textOf(pageB, 'timeline-time')
    const duringFlags = await readStageFlags(pageB)
    await saveCapture(report, 'B02-during-playback.png', duringA, '播放中（2×）：除目标外标签隐藏；目标箭头/圆环/标签可见')
    results.duringPlayback = { status: duringStatus, time: duringTime }
    assert(duringStatus.includes('RUNNING'), `抓帧时应处于播放中（RUNNING），实际「${duringStatus}」`)
    assert(duringFlags.labelsVisible === 'false', `播放中舞台 data-labels-visible 应为 false（隐藏除目标外标签），实际 ${duringFlags.labelsVisible}`)

    // 标签隐藏：作业区标签区域在播放中应消失（与播放前差异显著）
    const labelHiddenDiff = await imageDiff(pageB, beforePlay, duringA, VISUAL.workAreaLabelRegion)
    results.labelHiddenProbe = labelHiddenDiff
    await cropToFile(pageB, duringA, VISUAL.workAreaLabelRegion, path.join(outDir, 'B02-label-workarea-during-play.png'), 2)
    assert(
      labelHiddenDiff.meanAbsDiff > 2.5 || labelHiddenDiff.changedRatio > 0.04,
      `播放中应隐藏除目标外的标签（作业区标签区域应有明显变化）：meanAbsDiff=${labelHiddenDiff.meanAbsDiff}, changedRatio=${labelHiddenDiff.changedRatio}`,
    )

    // 目标标签保留：播放中目标标签区域仍应有文字亮像素（播放前基线含部分机械臂亮像素，故给比例下限）。
    const targetColor = await readTargetColor(pageB)
    const lumaIdle = await imageColorStats(pageB, beforePlay, VISUAL.targetLabelRegion, [230, 240, 240], 90)
    const lumaDuring = await imageColorStats(pageB, duringA, VISUAL.targetLabelRegion, [230, 240, 240], 90)
    results.targetLabelProbe = {
      brightPixels: { idle: lumaIdle.count, during: lumaDuring.count },
    }
    await cropToFile(pageB, duringA, VISUAL.targetLabelRegion, path.join(outDir, 'B02-label-target-during-play.png'), 3)
    assert(
      lumaDuring.count >= 20 && lumaDuring.count >= lumaIdle.count * 0.25,
      `播放中目标标签应保持可见：亮像素 播放前 ${lumaIdle.count} → 播放中 ${lumaDuring.count}`,
    )

    // 播放中目标箭头仍可见且居中（闪烁的 6 帧时序在 B01 已经验证；此处用播放中整帧检查目标色像素质心）。
    // 默认目标（传送带位）世界坐标 (0.200, 0.886, 0.360)；圆环中心 Y = 中心 - 半高 + 0.004。
    const ringCenterX = projectB([0.2, 0.886 + RING_OFFSET_Y, 0.36])[0]
    // 低相位时箭头透明度 0.2，混色后与目标色距离约 110；用宽容差 120 仍可把箭头与暗背景区分开（实测每帧 340–368 px）。
    const arrowDuring = await imageColorStats(pageB, duringA, VISUAL.targetArrowRegion, targetColor.rgb, 120)
    results.arrowDuringPlayback = { count: arrowDuring.count, centroid: arrowDuring.centroid, ringCenterX }
    assert(arrowDuring.count > 10 && arrowDuring.centroid, `播放中目标箭头应仍可见：目标色像素 ${arrowDuring.count}`)
    assert(
      Math.abs(arrowDuring.centroid[0] - ringCenterX) <= 6,
      `播放中目标箭头仍应水平居中：X=${arrowDuring.centroid[0]} vs 圆环中心 X=${ringCenterX}`,
    )

    // 等待播放完成
    await pageB.waitForFunction(
      () => (document.querySelector('[data-testid="run-status"]')?.textContent || '').includes('COMPLETE'),
      null,
      { timeout: 120000 },
    )
    await sleep(200)
    assert((await readStageFlags(pageB)).labelsVisible === 'true', '播放完成后标签应恢复可见（data-labels-visible=true）')
    results.completeOnBelt = { time: await textOf(pageB, 'timeline-time'), status: await textOf(pageB, 'run-status') }

    // 立即追踪带面输送（截图放在采样之后，避免截图耗时吞掉输送窗口）：
    // P-01 已选中，其选中坐标应沿 +X 增加，直至被容器收集。
    const track = []
    const started = Date.now()
    let completeShot = false
    let transportShot = false
    while (Date.now() - started < 25000) {
      if (!(await exists(pageB, 'object-P-01'))) break
      const sel = await readSelection(pageB)
      if (sel.selected && sel.position) {
        const sample = { t: Date.now() - started, x: Number(sel.position[0].toFixed(3)), y: Number(sel.position[1].toFixed(3)), z: Number(sel.position[2].toFixed(3)) }
        track.push(sample)
        if (!completeShot && track.length >= 2) {
          completeShot = true
          await screenshot(pageB, report, 'B02-complete-on-belt.png', { note: '播放完成：工件已提交到传送带上的目标位，随后开始被输送' })
        } else if (completeShot && !transportShot && sample.x > 0.65) {
          transportShot = true
          await screenshot(pageB, report, 'B02-belt-transport.png', { note: '播放完成后，皮带把已放置工件送向末端容器（中途）' })
        }
      }
      await sleep(150)
    }
    results.completeTransportTrack = track
    assert(track.length >= 2, `播放完成后工件应沿皮带移动，实际采样 ${track.length} 次`)
    const minX = Math.min(...track.map((item) => item.x))
    const maxX = Math.max(...track.map((item) => item.x))
    assert(minX < 0.45, `输送起点应接近传送带上的目标位（X≈0.20），实际最小 X=${minX}`)
    assert(maxX > 0.8, `播放完成后工件应被皮带送到末端附近，实际最大 X=${maxX}`)

    await pageB.waitForFunction(() => !document.querySelector('[data-testid="object-P-01"]'), null, { timeout: 15000 })
    await sleep(350)
    const collected = await planSnapshot(pageB)
    const counts = await readContainerState(pageB)
    results.completeCollection = { plan: collected, counts }
    assert(!(await exists(pageB, 'object-P-01')), '被容器收集后 P-01 应删除')
    assert(counts.length >= 1 && counts.every((item) => item.text.includes('01')), `播放完成后收集的容器计数应为 01，实际 ${JSON.stringify(counts)}`)
    assert(collected.state === 'error', `活动工件被收集后计划应失效（error），实际 ${collected.state}`)
    assert(
      /收集容器|workpiece-collected/.test(`${collected.title} ${collected.text}`),
      `应显示明确收集错误，实际「${collected.title || collected.text}」`,
    )
    await screenshot(pageB, report, 'B02-collected-count-01.png', { note: '播放完成→皮带输送→容器收集：计数 01、计划失效' })

    // 下一次求解清零：新增工件（此时工件列表为空，编号复用 P-01）→ 重规划成功且计数 00
    const revBeforeAdd = (await planSnapshot(pageB)).revision
    await addAssetViaCatalog(pageB, 'workpiece', 'cube')
    await replanReady(pageB, revBeforeAdd, '收集后新增工件重新求解')
    const countsReset = await readContainerState(pageB)
    results.completeReset = countsReset
    assert(countsReset.every((item) => item.text.includes('00')), `下一次求解应清零计数，实际 ${JSON.stringify(countsReset)}`)
    assert((await attrOf(pageB, 'plan-status', 'data-state')) === 'ready', '清零后计划应恢复 ready')
    await screenshot(pageB, report, 'B02-reset.png', { note: '新增工件（编号复用 P-01）触发求解：容器计数清零 00，计划恢复 ready' })
  })

  await runStep(report, 'B03 全流程控制台与网络无应用错误', async () => {
    assert(report.pageErrors.length === 0, `全部页面不应抛出未捕获异常，实际 ${JSON.stringify(report.pageErrors)}`)
    assert(report.console.length === 0, `全部页面不应有应用级 console.error，实际 ${JSON.stringify(report.console)}`)
    assert(report.httpErrors.length === 0, `不应有资源/接口失败，实际 ${JSON.stringify(report.httpErrors)}`)
  })
  await mainContext.close()
  mainContext = null

  // =========================================================================
  // C 响应式：1440×900 / 1366×768 / 1920×1080 / 768×1024 / 390×844
  // =========================================================================
  for (const viewport of [{ width: 1366, height: 768 }, { width: 1920, height: 1080 }]) {
    await runStep(report, `C 桌面响应式 ${viewport.width}×${viewport.height}`, async () => {
      const opened = await openPage(browser, { viewport, locale: 'zh-CN' })
      const p = opened.page
      attachDiagnostics(p, report)
      try {
        await p.goto(url, { waitUntil: 'networkidle' })
        await waitAppReady(p)
        const metrics = await p.evaluate(() => {
          const canvas = document.querySelector('canvas.simulation-canvas')
          const stage = document.querySelector('.stage')
          const box = (selector) => {
            const el = document.querySelector(selector)
            const r = el.getBoundingClientRect()
            return { top: Math.round(r.top), bottom: Math.round(r.bottom), w: Math.round(r.width), h: Math.round(r.height) }
          }
          return {
            bodyW: document.body.scrollWidth,
            innerW: innerWidth,
            canvas: (() => {
              const r = canvas.getBoundingClientRect()
              return { w: Math.round(r.width), h: Math.round(r.height) }
            })(),
            stageOverflow: { w: stage.clientWidth, scrollW: stage.scrollWidth, h: stage.clientHeight, scrollH: stage.scrollHeight },
            plan: document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state'),
            validated: document.querySelector('[data-testid="plan-validation"]')?.getAttribute('data-validated'),
            targetPanel: box('[data-testid="target-panel"]'),
            selectionPanel: box('[data-testid="selection-panel"]'),
            posePanel: box('[data-testid="pose-panel"]'),
            jointsPanel: box('[data-testid="joints-panel"]'),
            objectPanel: box('.object-panel'),
          }
        })
        results[`layout-${viewport.width}`] = metrics
        assert(metrics.bodyW === metrics.innerW, `${viewport.width} 宽度下不应横向溢出（body ${metrics.bodyW} / inner ${metrics.innerW}）`)
        assert(metrics.canvas.w > 450 && metrics.canvas.h > 420, `${viewport.width}×${viewport.height} 下画布应足够大，实际 ${metrics.canvas.w}×${metrics.canvas.h}`)
        assert(
          metrics.stageOverflow.scrollW <= metrics.stageOverflow.w && metrics.stageOverflow.scrollH <= metrics.stageOverflow.h,
          `${viewport.width}×${viewport.height} 下舞台叠加层不应溢出：${JSON.stringify(metrics.stageOverflow)}`,
        )
        assert(metrics.plan === 'ready' && metrics.validated === 'true', `${viewport.width}×${viewport.height} 下默认场景应规划成功并通过碰撞校验`)
        assert(metrics.targetPanel.top < metrics.selectionPanel.top && metrics.selectionPanel.top < metrics.posePanel.top, '桌面端右栏顺序应保持 目标位姿→选中对象→末端位姿')
        assert(metrics.jointsPanel.top < metrics.objectPanel.top, '桌面端左栏应保持 关节点动→场景对象')
        await screenshot(p, report, `C-blueprint-${viewport.width}x${viewport.height}.png`, { note: `${viewport.width}×${viewport.height} 桌面布局` })
      } finally {
        await opened.context.close()
      }
    })
  }

  for (const viewport of [{ width: 390, height: 844 }, { width: 768, height: 1024 }]) {
    await runStep(report, `C 移动端以舞台为主体 ${viewport.width}×${viewport.height}`, async () => {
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
            return { top: Math.round(r.top), bottom: Math.round(r.bottom), left: Math.round(r.left), right: Math.round(r.right), w: Math.round(r.width), h: Math.round(r.height) }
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
        results[`mobile-${viewport.width}`] = metrics
        assert(metrics.bodyW === metrics.innerW, `${viewport.width} 宽度移动端不应横向溢出`)
        assert(metrics.stage.top === metrics.topbar.bottom, '舞台应紧接顶栏，成为首屏主体')
        assert(metrics.stage.w === metrics.innerW && metrics.stage.h >= 320, `舞台应占满视口宽度并保持主体高度（${metrics.stage.w}×${metrics.stage.h}）`)
        assert(metrics.timeline.top === metrics.stage.bottom, '时间轴应紧接舞台')
        assert(metrics.inspector.top === metrics.timeline.bottom, '检查器应排在时间轴下方')
        assert(metrics.leftRail.top === metrics.inspector.bottom, '场景与关节面板应排在检查器之后')
        assert(Object.values(metrics.expanded).every((value) => value === 'false'), `移动端面板初始都应折叠，实际 ${JSON.stringify(metrics.expanded)}`)
        assert(metrics.solve && metrics.solve.top >= metrics.timeline.top && metrics.solve.bottom <= viewport.height, '求解按钮应在首屏常驻可见')
        assert(metrics.targetPanel.top < metrics.selectionPanel.top && metrics.selectionPanel.top < metrics.posePanel.top, '移动端右栏顺序仍为目标位姿→选中对象→末端位姿')
        assert(!(await p.getByTestId('target-x').isVisible()), '折叠状态下 IK 参数不应可交互')
        await screenshot(p, report, `C-mobile-${viewport.width}x${viewport.height}.png`, { note: `${viewport.width}×${viewport.height} 移动端：舞台主体 + 折叠面板` })

        // 展开与交互可用性
        await p.getByTestId('solve-ik').click()
        await p.waitForFunction(() => document.querySelector('[data-testid="ik-status"]')?.getAttribute('data-tone') !== 'idle', null, { timeout: 10000 })
        assert(await p.getByTestId('ik-status').isVisible(), '折叠时求解结果摘要应保持可见')
        await p.getByTestId('ik-panel-toggle').click()
        await p.waitForTimeout(340)
        assert((await p.getByTestId('ik-panel-toggle').getAttribute('aria-expanded')) === 'true', 'IK 检查器应可展开')
        assert(await p.getByTestId('target-x').isVisible(), '展开后目标参数应可交互')
        await p.getByTestId('timeline-panel-toggle').click()
        await p.waitForTimeout(340)
        assert(await p.getByTestId('timeline-track').isVisible(), '展开后时间轴轨道应可见')
        await p.getByTestId('objects-panel-toggle').click()
        await p.waitForTimeout(340)
        assert(await p.getByTestId('object-P-01').isVisible(), '展开后场景对象行应可见')
        await p.getByTestId('joints-panel-toggle').click()
        await p.waitForTimeout(340)
        assert(await p.getByTestId('joint-J1-number').isVisible(), '展开后关节参数应可见')
      } finally {
        await opened.context.close()
      }
    })
  }

  await runStep(report, 'C 全流程控制台与网络复查（含响应式页面）', async () => {
    assert(report.pageErrors.length === 0, `全部页面不应抛出未捕获异常，实际 ${JSON.stringify(report.pageErrors)}`)
    assert(report.console.length === 0, `全部页面不应有应用级 console.error，实际 ${JSON.stringify(report.console)}`)
    assert(report.httpErrors.length === 0, `不应有资源/接口失败，实际 ${JSON.stringify(report.httpErrors)}`)
  })
} catch (error) {
  failed = true
  if (!report.failures.length) report.failures.push({ step: 'unexpected', message: String(error?.message || error) })
  console.error('WALKTHROUGH ERROR:', error)
  try {
    const pages = browser?.contexts().flatMap((ctx) => ctx.pages()) ?? []
    if (pages[0]) await pages[0].screenshot({ path: path.join(outDir, 'failure.png') })
  } catch {}
} finally {
  if (mainContext) await mainContext.close().catch(() => {})
  if (browser) await browser.close().catch(() => {})
}

report.readouts = results
await saveReport(report, jsonPath)
const resultOk = report.ok && !failed && report.failures.length === 0
console.log(
  `\nRESULT ${resultOk ? 'PASS' : 'FAIL'} · ${report.steps.length} steps · ${report.assertions.length} assertions · ${report.screenshots.length} screenshots · ${report.failures.length} failures · console=${report.console.length} pageErrors=${report.pageErrors.length} http=${report.httpErrors.length}`,
)
if (!resultOk) process.exitCode = 1
