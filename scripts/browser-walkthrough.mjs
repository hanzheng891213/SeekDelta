import { chromium } from 'playwright-core'
import { mkdir, writeFile } from 'node:fs/promises'
import path from 'node:path'
import { PerspectiveCamera, Vector3 } from 'three'

const url = process.env.APP_URL || 'http://127.0.0.1:5691/'
const outDir = path.resolve(process.env.EVIDENCE_DIR || 'test-results/visual')
const browserPath = process.env.BROWSER_PATH || 'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe'
await mkdir(outDir, { recursive: true })

const results = {
  url,
  startedAt: new Date().toISOString(),
  steps: [],
  assertions: [],
  console: [],
  screenshots: [],
  failures: [],
}
let browser
let failed = false

function assert(condition, message, details) {
  if (!condition) {
    const error = new Error(message)
    error.details = details
    throw error
  }
  results.assertions.push({ message, passed: true })
}

async function runStep(name, fn) {
  const started = Date.now()
  try {
    await fn()
    results.steps.push({ name, ok: true, ms: Date.now() - started })
    console.log(`PASS  ${name} (${Date.now() - started} ms)`)
  } catch (error) {
    failed = true
    results.steps.push({ name, ok: false, ms: Date.now() - started, error: String(error?.stack || error) })
    results.failures.push({ step: name, message: String(error?.message || error), details: error?.details ?? null })
    console.error(`FAIL  ${name}: ${error?.message || error}`)
    throw error
  }
}

const byTestId = (page, id) => page.locator(`[data-testid="${id}"]`)
const textOf = async (page, id) => ((await byTestId(page, id).innerText()) || '').replace(/\s+/g, ' ').trim()
const numberFrom = async (page, id) => Number.parseFloat(await textOf(page, id))
const timelineSeconds = async (page) => Number.parseFloat(await textOf(page, 'timeline-time'))
const planState = async (page) => byTestId(page, 'plan-status').getAttribute('data-state')
const planRevision = async (page) => Number(await byTestId(page, 'plan-status').getAttribute('data-plan-revision'))
const selectedName = async (page) => textOf(page, 'selection-name')
const selectionPosition = async (page) => {
  const text = await textOf(page, 'selection-position')
  return [...text.matchAll(/[XYZ]\s*(-?[\d.]+)/g)].map((match) => Number(match[1]))
}
const tcp = async (page) => [await numberFrom(page, 'tcp-x'), await numberFrom(page, 'tcp-y'), await numberFrom(page, 'tcp-z')]
const targetFields = async (page) => [
  Number(await byTestId(page, 'target-x').inputValue()),
  Number(await byTestId(page, 'target-y').inputValue()),
  Number(await byTestId(page, 'target-z').inputValue()),
]

async function screenshot(page, name) {
  await page.screenshot({ path: path.join(outDir, name) })
  results.screenshots.push(name)
}

async function waitPlan(page, expected = ['ready', 'error'], timeout = 20000) {
  await page.waitForFunction(
    (states) => states.includes(document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state') || ''),
    expected,
    { timeout },
  )
  return planState(page)
}

async function waitReady(page, timeout = 20000) {
  const state = await waitPlan(page, ['ready', 'error'], timeout)
  assert(state === 'ready', `动态规划应成功，实际 ${state}: ${await byTestId(page, 'plan-status').getAttribute('title')}`)
  return state
}

async function fillNumber(locator, value) {
  await locator.fill(String(value))
  await locator.press('Tab')
}

function projector(page, rect) {
  const camera = new PerspectiveCamera(35, rect.width / rect.height, 0.05, 60)
  camera.position.set(1.95, 2.22, 4.25)
  camera.lookAt(0.1, 1.0, 0.04)
  camera.updateMatrixWorld()
  camera.updateProjectionMatrix()
  return (world) => {
    const projected = new Vector3(...world).project(camera)
    return [rect.x + ((projected.x + 1) * rect.width) / 2, rect.y + ((1 - projected.y) * rect.height) / 2]
  }
}

async function dragScreen(page, from, to, steps = 14, modifiers = []) {
  await page.mouse.move(from[0], from[1])
  for (const modifier of modifiers) await page.keyboard.down(modifier)
  await page.mouse.down()
  await page.mouse.move(to[0], to[1], { steps })
  await page.waitForTimeout(240)
  return async () => {
    await page.mouse.up()
    for (const modifier of modifiers) await page.keyboard.up(modifier)
  }
}

async function contextAdd(page, category, kind) {
  await byTestId(page, `group-${category}`).click({ button: 'right' })
  await page.waitForTimeout(80)
  await byTestId(page, 'context-add').click()
  await page.waitForTimeout(120)
  await byTestId(page, `catalog-item-${kind}`).click()
  await page.waitForTimeout(180)
}

try {
  browser = await chromium.launch({
    executablePath: browserPath,
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-webgl', '--ignore-gpu-blocklist', '--enable-unsafe-swiftshader'],
  })
  const context = await browser.newContext({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 1, locale: 'zh-CN' })
  const page = await context.newPage()
  const pageErrors = []
  page.on('pageerror', (error) => {
    pageErrors.push(error.message)
    results.console.push(`[pageerror] ${error.message}`)
  })
  page.on('console', (message) => {
    if (message.type() === 'error') results.console.push(`[console.error] ${message.text()}`)
  })

  await page.goto(url, { waitUntil: 'networkidle' })
  await page.waitForSelector('canvas.simulation-canvas', { timeout: 15000 })
  await page.waitForTimeout(900)
  const rect = await byTestId(page, 'plan-status').evaluate(() => {
    const r = document.querySelector('canvas.simulation-canvas').getBoundingClientRect()
    return { x: r.x, y: r.y, width: r.width, height: r.height }
  })
  const project = projector(page, rect)

  await runStep('01 初始加载、动态轨迹与 WebGL2', async () => {
    assert((await page.title()).includes('AXIS-6R'), '页面标题应包含 AXIS-6R')
    assert((await page.locator('html').getAttribute('data-theme')) === 'blueprint', '默认主题应为 blueprint')
    assert((await textOf(page, 'run-status')).includes('READY'), '初始运行状态应为 READY')
    assert((await textOf(page, 'visible-count')) === '09/09', '默认应显示 9 个对象')
    assert((await page.locator('.timeline-segment').count()) === 10, '应生成 10 个动态运动分段')
    assert((await waitPlan(page, ['ready', 'error'])) === 'ready', '初始场景应生成动态轨迹')
    assert((await textOf(page, 'plan-status')).includes('动态轨迹'), '规划徽标应显示动态轨迹')
    const metrics = await page.evaluate(() => {
      const canvas = document.querySelector('canvas.simulation-canvas')
      const gl = canvas.getContext('webgl2')
      return {
        glVersion: gl ? gl.getParameter(gl.VERSION) : null,
        bodyW: document.body.scrollWidth,
        innerW: innerWidth,
        canvas: (() => { const r = canvas.getBoundingClientRect(); return { w: r.width, h: r.height } })(),
      }
    })
    results.initialMetrics = metrics
    assert(metrics.glVersion?.startsWith('WebGL 2.0'), '应获得 WebGL 2 上下文')
    assert(metrics.canvas.w > 500 && metrics.canvas.h > 500, '3D 画布应占据主舞台')
    assert(metrics.bodyW === metrics.innerW, '1440 宽度下不应出现横向页面溢出')
    await screenshot(page, '01-initial-dynamic-plan.png')
  })

  await runStep('02 点击对象行选中，眼睛图标只控制显隐', async () => {
    await byTestId(page, 'object-O-01').click()
    await page.waitForTimeout(140)
    assert((await selectedName(page)).includes('基准墩'), '点击对象行应选中基准墩')
    assert((await textOf(page, 'selection-badge')).includes('可拖拽'), '工件/障碍物应标记为可拖拽')
    assert((await textOf(page, 'visible-count')) === '09/09', '点击对象行不应改变显隐计数')
    assert((await byTestId(page, 'object-O-01').getAttribute('aria-pressed')) === 'true', '对象行应显示选中状态')
    await byTestId(page, 'toggle-O-01').click()
    await page.waitForTimeout(120)
    assert((await textOf(page, 'visible-count')).startsWith('08/09'), '点击眼睛图标应单独隐藏障碍物')
    assert((await selectedName(page)).includes('基准墩'), '隐藏后选择应保持在原对象')
    assert((await textOf(page, 'plan-status')).includes('动态轨迹'), '显隐变化不应破坏当前轨迹')
    await screenshot(page, '02-selected-hidden.png')
    await byTestId(page, 'toggle-O-01').click()
    assert((await textOf(page, 'visible-count')) === '09/09', '再次点击眼睛应恢复显示')
    await byTestId(page, 'object-robot').click()
    await page.waitForTimeout(100)
    assert((await textOf(page, 'selection-badge')).includes('固定'), '机械臂应显示为固定不可移动')
  })

  let durationBeforeMove = 0
  await runStep('03 工作台内合法拖拽、选中遮罩与物理沉降', async () => {
    await byTestId(page, 'object-P-01').click()
    await page.waitForTimeout(120)
    const from = project([-0.08, 0.82, -0.34])
    const to = project([-0.38, 0.78, 0.56])
    const release = await dragScreen(page, from, to)
    assert((await selectedName(page)).includes('标准立方体'), '舞台拖拽应选中并拖动工件')
    assert((await textOf(page, 'selection-badge')).includes('可拖拽'), '合法位置不应出现红色非法提示')
    const during = await selectionPosition(page)
    assert(Math.abs(during[0] + 0.38) < 0.012 && Math.abs(during[2] - 0.56) < 0.012, `悬停位置应跟随指针，实际 ${during}`)
    assert(Math.abs(during[1] - 0.831) < 0.015, `悬停应有 25 mm 抬升，实际 Y=${during[1]}`)
    await screenshot(page, '03-valid-drag.png')
    await release()
    await page.waitForTimeout(120)
    assert(['settling', 'planning', 'ready'].includes(await planState(page)), '松手后应进入沉降 / 重规划')
    await waitReady(page)
    const settled = await selectionPosition(page)
    assert(Math.abs(settled[1] - 0.806) < 0.008, `立方体应沉到台面 + 半高，实际 Y=${settled[1]}`)
    assert((await textOf(page, 'run-status')).includes('READY'), '沉降并重规划后应回到 READY')
    assert((await planRevision(page)) >= 2, '移动工件后应生成新的规划版本')
    durationBeforeMove = Number.parseFloat((await textOf(page, 'timeline-time')).split('/')[1])
  })

  await runStep('04 拖入机器人基座附近出现红色非法遮罩并自动撤回', async () => {
    await byTestId(page, 'object-O-01').click()
    await page.waitForTimeout(100)
    const before = await selectionPosition(page)
    const from = project([0.36, 0.88, 0.035])
    const to = project([-0.45, 0.78, -0.02])
    const release = await dragScreen(page, from, to)
    assert((await selectedName(page)).includes('基准墩'), '应拖拽基准墩')
    assert((await textOf(page, 'selection-badge')).includes('位置不合法'), '与机械臂基座重叠时应有非法提示')
    const invalid = await selectionPosition(page)
    assert(invalid[0] < -0.3, `非法候选位置应继续跟随指针以显示红罩，实际 ${invalid}`)
    await screenshot(page, '04-invalid-drag-red.png')
    await release()
    await page.waitForTimeout(160)
    const after = await selectionPosition(page)
    assert(after.every((value, index) => Math.abs(value - before[index]) < 0.01), `松开非法位置应还原，实际 ${after}`)
    assert((await textOf(page, 'selection-badge')).includes('可拖拽'), '撤回后非法状态应清除')
    await waitReady(page)
  })

  await runStep('05 工件资产库展示 6 个预览，右键新增薄片块并触发新开度规划', async () => {
    await byTestId(page, 'group-workpiece').click({ button: 'right' })
    assert(await byTestId(page, 'object-context-menu').isVisible(), '右键工件按钮应弹出新增 / 删除菜单')
    const menuText = await textOf(page, 'object-context-menu')
    assert(menuText.includes('新增工件') && menuText.includes('删除'), '右键菜单应包含新增与删除')
    await byTestId(page, 'context-add').click()
    await page.waitForTimeout(160)
    assert((await byTestId(page, 'catalog-modal').getAttribute('data-catalog-category')) === 'workpiece', '应打开工件资产库')
    assert((await page.locator('.catalog-card').count()) === 6, '工件列表应有 6 个资产')
    assert((await page.locator('.catalog-card .asset-preview svg').count()) === 6, '每个工件应有预览图')
    const names = (await page.locator('.catalog-card-name').allInnerTexts()).join('|')
    assert(['标准立方体', '微型方块', '薄片块', '长条块', '三棱柱', '圆柱体'].every((name) => names.includes(name)), `工件名称不完整：${names}`)
    assert((await page.locator('.catalog-grip-fit').count()) === 6, '每个工件应显示夹爪宽度校验')
    await screenshot(page, '05-workpiece-library-six.png')
    await byTestId(page, 'catalog-item-slab').click()
    await page.waitForTimeout(180)
    assert(['settling', 'planning', 'ready'].includes(await planState(page)), '新增工件应先进入物理沉降')
    await waitReady(page)
    assert((await selectedName(page)).includes('薄片块'), '新增工件应自动被选中并成为作业对象')
    assert((await byTestId(page, 'object-P-02').count()) === 1, '应新增 P-02 工件行')
    assert((await textOf(page, 'visible-count')).startsWith('10/10'), '工件资产库新增后对象数应为 10')
    const p2 = await selectionPosition(page)
    assert(p2[1] < 0.9 && (await textOf(page, 'timeline-time')).includes('00.00'), '新增薄片块应落到左前空位并生成新轨迹')
    await screenshot(page, '06-after-add-slab.png')
  })

  await runStep('06 右键删除当前工件并重新沉降、规划', async () => {
    await byTestId(page, 'group-workpiece').click({ button: 'right' })
    await page.waitForTimeout(80)
    assert((await textOf(page, 'context-delete')).includes('P-02'), '菜单应针对当前选中的 P-02 删除')
    await byTestId(page, 'context-delete').click()
    await page.waitForTimeout(180)
    assert((await waitReady(page)) === 'ready', '删除后应重新生成默认工件轨迹')
    assert((await byTestId(page, 'object-P-02').count()) === 0, 'P-02 行应被删除')
    assert((await textOf(page, 'visible-count')).startsWith('09/09'), '删除后对象计数应回到 09/09')
    assert((await byTestId(page, 'selection-hint').count()) === 0, '被删对象不应残留选中面板')
  })

  await runStep('07 障碍物资产库展示 4 个预览，右键新增窄塔并重新避障', async () => {
    await byTestId(page, 'group-obstacle').click({ button: 'right' })
    await byTestId(page, 'context-add').click()
    await page.waitForTimeout(160)
    assert((await byTestId(page, 'catalog-modal').getAttribute('data-catalog-category')) === 'obstacle', '应打开障碍物资产库')
    assert((await page.locator('.catalog-card').count()) === 4, '障碍物列表应有 4 个资产')
    assert((await page.locator('.catalog-card .asset-preview svg').count()) === 4, '每个障碍物应有预览图')
    const names = (await page.locator('.catalog-card-name').allInnerTexts()).join('|')
    assert(['基准墩', '低位挡条', '窄塔', '高墙'].every((name) => names.includes(name)), `障碍物名称不完整：${names}`)
    await screenshot(page, '07-obstacle-library-four.png')
    await byTestId(page, 'catalog-item-tower').click()
    await page.waitForTimeout(180)
    await waitReady(page)
    assert((await selectedName(page)).includes('窄塔'), '新增窄塔应自动被选中')
    assert((await byTestId(page, 'object-O-02').count()) === 1, '应新增 O-02 障碍物行')
    assert((await textOf(page, 'visible-count')).startsWith('10/10'), '新增障碍物后对象数应为 10')
    assert((await textOf(page, 'safety-status')).includes('防护正常'), '成功沉降与规划后防护状态应回到正常')
  })

  await runStep('08 调整工作台宽度，保留基座位置并生成新轨迹', async () => {
    await byTestId(page, 'workbench-width').evaluate((element) => {
      element.value = '3.6'
      element.dispatchEvent(new Event('input', { bubbles: true }))
    })
    await page.waitForTimeout(160)
    assert((await textOf(page, 'workbench-width-value')) === '3.60 m', '宽度读数应实时更新为 3.60 m')
    assert(['settling', 'planning', 'ready'].includes(await planState(page)), '调整宽度后应重新物理沉降')
    await waitReady(page)
    const home = await tcp(page)
    assert(Math.abs(home[0] - 0.646) < 0.005 && Math.abs(home[1] - 0.445) < 0.005, `机械臂基座位置不应随台面加宽变化，实际 TCP=${home}`)
    assert((await byTestId(page, 'object-O-02').count()) === 1, '加宽后新增窄塔仍应保留在工作台上')
    await screenshot(page, '08-wider-workbench.png')
  })

  await runStep('09 拖拽目标标记，轨迹时长 / 样本随新目标重算', async () => {
    await byTestId(page, 'object-target').click()
    await page.waitForTimeout(100)
    const revBefore = await planRevision(page)
    const durationBefore = durationBeforeMove
    const yaw = (-19.8 * Math.PI) / 180
    const ringPoint = [0.2 + Math.cos(yaw) * 0.071, 0.866, 0.36 - Math.sin(yaw) * 0.071]
    const release = await dragScreen(page, project(ringPoint), project([-0.35, 0.78, 0.4]))
    assert((await selectedName(page)).includes('放置目标'), '按住目标环应拖动放置目标')
    const hover = await selectionPosition(page)
    assert(Math.abs(hover[0] + 0.35) < 0.012 && Math.abs(hover[2] - 0.4) < 0.012, `目标悬停应跟随指针，实际 ${hover}`)
    assert((await textOf(page, 'selection-badge')).includes('可拖拽'), '合法目标位置应有可拖拽提示')
    await release()
    await page.waitForTimeout(160)
    await waitReady(page)
    const dropped = await selectionPosition(page)
    assert(Math.abs(dropped[1] - 0.806) < 0.01, `目标松手后应吸附到台面 + 立方体半高，实际 ${dropped}`)
    assert((await planRevision(page)) > revBefore, '移动目标后应重新求解轨迹')
    const budget = (await textOf(page, 'timeline-time')).split('/')[1]
    const duration = Number.parseFloat(budget)
    assert(Number.isFinite(duration) && Math.abs(duration - durationBefore) > 0.05, `新目标轨迹时长应改变，旧 ${durationBefore} / 新 ${duration}`)
    results.targetMove = { target: await targetFields(page), duration, dropped }
    await screenshot(page, '09-target-moved-replanned.png')
  })

  await runStep('10 播放复算后的动态轨迹，在新目标处完成放置并回到安全位', async () => {
    const target = await targetFields(page)
    await byTestId(page, 'speed-2').click()
    await byTestId(page, 'transport-play').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="run-status"]')?.textContent?.includes('RUNNING'), null, { timeout: 4000 })
    await page.waitForFunction(
      () => (document.querySelector('.now-meta')?.textContent || '').includes('已放置到目标'),
      null,
      { timeout: 45000 },
    )
    if ((await textOf(page, 'run-status')).includes('RUNNING')) await byTestId(page, 'transport-play').click()
    await page.waitForTimeout(160)
    const placedTcp = await tcp(page)
    results.dynamicPlayback = { target, placedTcp, time: await timelineSeconds(page) }
    // 从检测到“已放置”到暂停点击生效之间可能已进入竖直抬升段：X/Z 必须仍在目标处，
    // Y 处于目标高度到抬升终点之间；旧目标的 X 差为 0.55 m，仍能明确区分轨迹是否跟随了新目标。
    assert(
      Math.hypot(placedTcp[0] - target[0], placedTcp[2] - target[2]) < 0.012 &&
        placedTcp[1] >= target[1] - 0.012 &&
        placedTcp[1] <= target[1] + 0.17,
      `目标变更后动画应把 TCP 带到新目标并开始抬升，实际 ${placedTcp} vs ${target}`,
    )
    assert((await page.locator('.now-meta').innerText()).includes('已放置到目标'), '动画到达放置段后工件状态应为已放置到目标')
    await screenshot(page, '10-dynamic-playback-new-target.png')
    const stateAfterShot = await textOf(page, 'run-status')
    if (stateAfterShot.includes('HOLD')) await byTestId(page, 'transport-play').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="run-status"]')?.textContent?.includes('COMPLETE'), null, { timeout: 120000 })
    await page.waitForTimeout(180)
    const done = await tcp(page)
    assert(Math.abs(done[0] - 0.646) < 0.006 && Math.abs(done[1] - 0.445) < 0.006 && Math.abs(done[2] + 0.068) < 0.006, `完成时应回到安全位，实际 ${done}`)
    const timeText = await textOf(page, 'timeline-time')
    assert(timeText.startsWith(timeText.split('/')[1].trim().slice(0, 5)), `完成时模拟时间应到终点，实际 ${timeText}`)
    await screenshot(page, '11-complete-at-home.png')
    await byTestId(page, 'transport-reset').click()
    await page.waitForTimeout(140)
    assert((await textOf(page, 'run-status')).includes('READY'), '复位后应回到 READY')
    assert((await timelineSeconds(page)) === 0, '复位后时间应为 0')
    assert((await textOf(page, 'timeline-time')).includes('00.00'), '复位后时间读数应为 00.00')
    assert((await page.locator('.now-meta').innerText()).includes('工件待取'), '复位后活动工件状态应回到待取')
  })

  await runStep('11 关节限位钳位、碰撞防护阻止与无碰撞手动 IK', async () => {
    await byTestId(page, 'joints-home').click()
    await page.waitForTimeout(900)
    const home = await tcp(page)
    await fillNumber(byTestId(page, 'joint-J6-number'), 999)
    await page.waitForTimeout(200)
    assert((await byTestId(page, 'joint-J6-number').inputValue()) === '180.0', 'J6 越界输入应钳位到 180.0°')
    assert((await textOf(page, 'safety-status')).includes('限位已钳位'), '限位钳位后应显示安全提示')
    assert((await textOf(page, 'run-status')).includes('MANUAL'), '关节输入后应进入手动模式')
    await byTestId(page, 'joints-home').click()
    await page.waitForTimeout(1400)
    assert((await textOf(page, 'safety-status')).includes('防护正常'), '安全位后防护状态应正常')
    await fillNumber(byTestId(page, 'joint-J2-number'), -125)
    await page.waitForTimeout(240)
    assert(Number(await byTestId(page, 'joint-J2-number').inputValue()) === -16, '会撞台面的 J2 输入应被拒绝，机械臂保持安全位')
    assert((await textOf(page, 'safety-status')).includes('碰撞阻止'), '应显示碰撞阻止提示')
    const blockedTcp = await tcp(page)
    assert(home.every((value, index) => Math.abs(value - blockedTcp[index]) < 0.004), '碰撞阻止不应改变 TCP')
    await byTestId(page, 'joints-home').click()
    await page.waitForTimeout(700)
    await byTestId(page, 'preset-pick').click()
    await page.waitForTimeout(160)
    await byTestId(page, 'solve-ik').click()
    await page.waitForTimeout(1200)
    assert((await byTestId(page, 'ik-status').getAttribute('data-tone')) === 'success', '取件位手动 IK 应成功')
    const pickTarget = await targetFields(page)
    const pickTcp = await tcp(page)
    assert(Math.hypot(pickTcp[0] - pickTarget[0], pickTcp[1] - pickTarget[1], pickTcp[2] - pickTarget[2]) < 0.008, `取件位 TCP 应回代，实际 ${pickTcp} vs ${pickTarget}`)
    await byTestId(page, 'preset-place').click()
    await page.waitForTimeout(300)
    await byTestId(page, 'solve-ik').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="ik-status"]')?.getAttribute('data-tone') === 'success', null, { timeout: 12000 })
    await page.waitForTimeout(1200)
    const placeTarget = await targetFields(page)
    const placeTcp = await tcp(page)
    assert(Math.hypot(placeTcp[0] - placeTarget[0], placeTcp[1] - placeTarget[1], placeTcp[2] - placeTarget[2]) < 0.008, `放置位手动 IK 应绕障回代，实际 ${placeTcp} vs ${placeTarget}`)
    await screenshot(page, '12-manual-safety-ik.png')
    await byTestId(page, 'transport-reset').click()
    await waitReady(page)
  })

  await runStep('12 纸面主题、英文标签恢复与 3D 场景完整性', async () => {
    await byTestId(page, 'theme-switch').click()
    await page.waitForTimeout(220)
    assert((await page.locator('html').getAttribute('data-theme')) === 'paper', '主题开关应切到纸面主题')
    await screenshot(page, '13-paper-theme.png')
    await byTestId(page, 'lang-en').click()
    await page.waitForTimeout(180)
    assert((await page.locator('#selection-heading').innerText()).includes('Selected object'), '切换英文后标题应本地化')
    const planEn = await textOf(page, 'plan-status')
    assert(planEn.includes('Dynamic plan'), `英文规划徽标应本地化，实际 ${planEn}`)
    await byTestId(page, 'lang-zh').click()
    await byTestId(page, 'theme-switch').click()
    await page.waitForTimeout(220)
    assert((await page.locator('html').getAttribute('data-theme')) === 'blueprint', '应恢复蓝图主题')
  })

  await runStep('13 控制台无应用错误', async () => {
    assert(pageErrors.length === 0, `页面不应抛出未捕获异常，实际 ${JSON.stringify(pageErrors)}`)
    const consoleErrors = results.console.filter((line) => line.startsWith('[console.error]'))
    assert(consoleErrors.length === 0, `控制台不应有应用错误，实际 ${JSON.stringify(consoleErrors)}`)
  })

  await context.close()

  for (const viewport of [{ width: 1366, height: 768 }, { width: 1920, height: 1080 }]) {
    await runStep(`14 响应式布局 ${viewport.width}×${viewport.height}`, async () => {
      const p = await browser.newPage({ viewport, deviceScaleFactor: 1 })
      const errors = []
      p.on('pageerror', (error) => errors.push(error.message))
      await p.goto(url, { waitUntil: 'networkidle' })
      await p.waitForSelector('canvas.simulation-canvas')
      await p.waitForTimeout(800)
      const metrics = await p.evaluate(() => ({
        bodyW: document.body.scrollWidth,
        innerW: innerWidth,
        canvas: (() => { const r = document.querySelector('canvas.simulation-canvas').getBoundingClientRect(); return { w: Math.round(r.width), h: Math.round(r.height) } })(),
        stageOverflow: (() => { const el = document.querySelector('.stage'); return { w: el.clientWidth, scrollW: el.scrollWidth, h: el.clientHeight, scrollH: el.scrollHeight } })(),
        plan: document.querySelector('[data-testid="plan-status"]')?.getAttribute('data-state'),
      }))
      results[`layout-${viewport.width}`] = metrics
      assert(metrics.bodyW === metrics.innerW, `${viewport.width} 宽度下不应横向溢出`)
      assert(metrics.canvas.w > 450 && metrics.canvas.h > 450, '该视口下画布应有足够尺寸')
      assert(metrics.stageOverflow.scrollW <= metrics.stageOverflow.w && metrics.stageOverflow.scrollH <= metrics.stageOverflow.h, '舞台叠加层不应造成溢出')
      assert(errors.length === 0, '布局视口不应有页面异常')
      await p.screenshot({ path: path.join(outDir, `14-blueprint-${viewport.width}x${viewport.height}.png`) })
      results.screenshots.push(`14-blueprint-${viewport.width}x${viewport.height}.png`)
      await p.close()
    })
  }

  for (const viewport of [{ width: 390, height: 844 }, { width: 768, height: 1024 }]) {
    await runStep(`15 移动端以舞台为主体 ${viewport.width}×${viewport.height}`, async () => {
      const p = await browser.newPage({ viewport, deviceScaleFactor: 1 })
      await p.goto(url, { waitUntil: 'networkidle' })
      await p.waitForSelector('canvas.simulation-canvas')
      await p.waitForTimeout(800)
      const metrics = await p.evaluate(() => {
        const box = (selector) => {
          const r = document.querySelector(selector).getBoundingClientRect()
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
      assert(metrics.bodyW === metrics.innerW, '移动端不应横向溢出')
      assert(metrics.stage.top === metrics.topbar.bottom, '舞台应紧接顶栏，成为首屏主体')
      assert(metrics.stage.w === metrics.innerW && metrics.stage.h >= 340, '舞台应占满视口宽度并保持主体高度')
      assert(metrics.timeline.top === metrics.stage.bottom, '时间轴应紧接舞台')
      assert(metrics.inspector.top === metrics.timeline.bottom, '检查器应排在时间轴下方')
      assert(metrics.leftRail.top === metrics.inspector.bottom, '场景与关节面板应排在检查器之后')
      assert(Object.values(metrics.expanded).every((value) => value === 'false'), `移动端面板初始都应折叠，实际 ${JSON.stringify(metrics.expanded)}`)
      assert(metrics.solve.h > 0 && metrics.solve.top >= metrics.timeline.top && metrics.solve.bottom <= viewport.height, '求解按钮应在首屏常驻可见')
      assert(!(await p.getByTestId('target-x').isVisible()), '折叠状态下 IK 参数不应可交互')
      await p.screenshot({ path: path.join(outDir, `15-mobile-${viewport.width}x${viewport.height}.png`), fullPage: false })
      results.screenshots.push(`15-mobile-${viewport.width}x${viewport.height}.png`)

      await p.getByTestId('solve-ik').click()
      await p.waitForFunction(() => document.querySelector('[data-testid="ik-status"]')?.getAttribute('data-tone') !== 'idle', null, { timeout: 10000 })
      assert(await p.getByTestId('ik-status').isVisible(), '折叠时求解结果摘要应保持可见')
      await p.getByTestId('ik-panel-toggle').click()
      await p.waitForTimeout(320)
      assert((await p.getByTestId('ik-panel-toggle').getAttribute('aria-expanded')) === 'true', 'IK 检查器应可展开')
      assert(await p.getByTestId('target-x').isVisible(), '展开后 IK 参数应可交互')
      await p.getByTestId('timeline-panel-toggle').click()
      await p.waitForTimeout(320)
      assert(await p.getByTestId('timeline-track').isVisible(), '展开后时间轴轨道应可见')
      await p.getByTestId('objects-panel-toggle').click()
      await p.waitForTimeout(320)
      assert(await p.getByTestId('object-P-01').isVisible(), '展开后场景对象行应可见')
      await p.getByTestId('joints-panel-toggle').click()
      await p.waitForTimeout(320)
      assert(await p.getByTestId('joint-J1-number').isVisible(), '展开后关节参数应可见')
      await p.close()
    })
  }
} catch (error) {
  failed = true
  if (!results.failures.length) results.failures.push({ step: 'unexpected', message: String(error?.message || error) })
  console.error('WALKTHROUGH ERROR:', error)
  try {
    const pages = browser?.contexts().flatMap((ctx) => ctx.pages()) ?? []
    if (pages[0]) await pages[0].screenshot({ path: path.join(outDir, 'failure.png') })
  } catch {}
} finally {
  if (browser) await browser.close().catch(() => {})
}

results.finishedAt = new Date().toISOString()
results.ok = !failed
await writeFile(path.resolve('test-results/browser-walkthrough.json'), JSON.stringify(results, null, 2), 'utf8')
console.log(`\nRESULT ${results.ok ? 'PASS' : 'FAIL'} · ${results.steps.length} steps · ${results.assertions.length} assertions · ${results.screenshots.length} screenshots`)
if (failed) process.exitCode = 1
