/**
 * 四臂自碰撞边界 · 真实 Edge/WebGL2 走查与截图
 *
 * 运行：npm run test:boundaries （默认 http://127.0.0.1:5690/）
 * 环境变量：BOUNDARY_OUT、BOUNDARY_RESULT、BOUNDARY_DPR、APP_URL
 * 输出：test-results/selfcollision-boundaries/browser-self-collision-boundaries.json + 截图
 *
 * 每个 case 都把某个关节从安全位推到“边界内最后一格”（accepted）和“第一格命中”（blocked）：
 *   1) accepted：关节角应落位、safety-status data-kind=normal；
 *   2) blocked：关节角应回写为 accepted，safety-status data-kind=blocked 且文本含预期连杆；
 * 全部截图只裁取舞台区域（含防护徽标），默认以 DPR 2 保存。
 */
import path from 'node:path'
import { mkdir } from 'node:fs/promises'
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
const outDir = path.resolve(ROOT, process.env.BOUNDARY_OUT || 'test-results/selfcollision-boundaries')
const jsonPath = path.resolve(
  ROOT,
  process.env.BOUNDARY_RESULT || 'test-results/selfcollision-boundaries/browser-self-collision-boundaries.json',
)
const deviceScaleFactor = Number(process.env.BOUNDARY_DPR ?? 2)
await mkdir(outDir, { recursive: true })
const report = createReport({ name: 'browser-self-collision-boundaries', url, outDir, jsonPath })
report.notes.push(
  `真实 Edge 无头 + SwiftShader WebGL2，视口 1440×900，DPR=${deviceScaleFactor}，截图裁取舞台区域（含 safety-status 徽标）。`,
  '边界值来自 scripts/audit-self-collision.ts（零位单轴扫描）并在脚本开头从当前安全位重新走查；由运行期防护实际裁决。',
)
const results = { cases: [], limits: [], baseline: {} }
report.results = results

function assert(condition, message, details) {
  report.assertions.push({ message, passed: Boolean(condition), ...(details !== undefined ? { details } : {}) })
  if (!condition) {
    const error = new Error(message)
    error.details = details ?? null
    throw error
  }
}
const clean = (value) => String(value || '').replace(/\s+/g, ' ').trim()

let stepNo = 0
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
    if (page && !page.isClosed()) {
      try {
        await page.screenshot({ path: path.join(outDir, `FAIL-${String(stepNo).padStart(2, '0')}.png`) })
      } catch {
        /* keep original failure */
      }
    }
    throw error
  }
}

async function readJoints() {
  return page.evaluate(() =>
    [...document.querySelectorAll('[data-testid^="joint-"][data-testid$="-number"]')].map((input) => Number(input.value)),
  )
}
async function readSafety() {
  return page.evaluate(() => {
    const el = document.querySelector('[data-testid="safety-status"]')
    return {
      kind: el?.getAttribute('data-kind') ?? '',
      text: String(el?.textContent || '').replace(/\s+/g, ' ').trim(),
    }
  })
}
async function setJoint(id, degrees) {
  const input = loc(page, `joint-${id}-number`)
  await input.fill(String(degrees))
  await input.blur()
  await loc(page, 'safety-status').and(page.locator('[data-checking="false"]')).waitFor({ timeout: 45000 })
}
async function chooseRobot(id) {
  await loc(page, 'object-robot').click()
  await loc(page, 'robot-picker').waitFor({ state: 'visible', timeout: 4000 })
  await loc(page, `robot-option-${id}`).click()
  await loc(page, 'robot-picker').waitFor({ state: 'hidden', timeout: 4000 })
  await sleep(650)
}
async function readStageBox() {
  const box = await page.locator('canvas.simulation-canvas').boundingBox()
  return { x: Math.round(box.x), y: Math.round(box.y), width: Math.round(box.width), height: Math.round(box.height) }
}
async function walk3rOpenPose() {
  for (let index = 1; index < PATH_3R_OPEN.length; index += 1) {
    const target = PATH_3R_OPEN[index]
    let current = await readJoints()
    for (let jointIndex = 0; jointIndex < 3; jointIndex += 1) {
      if (Math.abs(target[jointIndex] - current[jointIndex]) < 1e-6) continue
      await setJoint(`J${jointIndex + 1}`, target[jointIndex])
      current = await readJoints()
      assert(
        Math.abs(current[jointIndex] - target[jointIndex]) < 0.06,
        `3R 展开路径 ${PATH_3R_OPEN[index - 1].join(',')} → ${target.join(',')}：J${jointIndex + 1} 未接受，实际 ${current[jointIndex]}`,
      )
    }
  }
}
let stageBox = null
async function shot(name, note) {
  await page.screenshot({ path: path.join(outDir, name), clip: stageBox })
  report.screenshots.push({ name, note })
}

let page = null
const browser = await launchBrowser()
const { context, page: openedPage } = await openPage(browser, { deviceScaleFactor })
page = openedPage
attachDiagnostics(page, report)

const CASES = [
  // 肘部 J3：正/负两方向都取从当前安全位出发的第一格安全值和第一格命中值。
  { robot: 'axis-3r', joint: 'J3', accepted: 21, blocked: 22, pair: 'forearm×gripper', tag: '3r-elbow-positive' },
  {
    robot: 'axis-3r',
    joint: 'J3',
    accepted: -123,
    blocked: -124,
    pair: 'upperArm×wrist',
    tag: '3r-elbow-negative',
    // 3R 自带安全位紧邻料箱/障碍物，J3 在 home 处只被允许 4.5°–20.5°。先沿一条
    // 经真实手动防护逐步验证过的单轴路径把臂展开到 [0,15,-123]，再测真实连杆边界。
    openPose: true,
    noRestore: true,
  },
  { robot: 'axis-6r', joint: 'J3', accepted: 105, blocked: 106, pair: 'upperArm×forearm', tag: '6r-elbow-positive' },
  { robot: 'axis-6r', joint: 'J3', accepted: -111, blocked: -112, pair: 'upperArm×forearm', tag: '6r-elbow-negative', openJ2: 40 },
  { robot: 'axis-6rw', joint: 'J3', accepted: 116, blocked: 117, pair: 'upperArm×forearm', tag: '6rw-elbow-positive' },
  { robot: 'axis-6rw', joint: 'J3', accepted: -122, blocked: -123, pair: 'upperArm×forearm', tag: '6rw-elbow-negative', openJ2: 60 },
  { robot: 'axis-7r', joint: 'J3', accepted: 111, blocked: 112, pair: 'upperArm×forearm', tag: '7r-elbow-positive' },
  { robot: 'axis-7r', joint: 'J3', accepted: -117, blocked: -118, pair: 'upperArm×forearm', tag: '7r-elbow-negative', openJ2: 40 },
  // 腕部俯仰：6R/6RW 为 J5，7R 为 J6；边界从各自 home 实测，不与零位扫描混用。
  { robot: 'axis-6r', joint: 'J5', accepted: 108, blocked: 109, pair: 'wristRoll×gripper', tag: '6r-wrist-positive' },
  { robot: 'axis-6r', joint: 'J5', accepted: -73, blocked: -74, pair: 'wristRoll×wristLink', tag: '6r-wrist-negative' },
  { robot: 'axis-6rw', joint: 'J5', accepted: 87, blocked: 88, pair: 'wristRoll×wristLink', tag: '6rw-wrist-positive' },
  { robot: 'axis-6rw', joint: 'J5', accepted: -79, blocked: -80, pair: 'wristRoll×wristLink', tag: '6rw-wrist-negative' },
  { robot: 'axis-7r', joint: 'J6', accepted: 91, blocked: 92, pair: 'wrist×toolLink', tag: '7r-wrist-positive' },
  { robot: 'axis-7r', joint: 'J6', accepted: -62, blocked: -63, pair: 'wrist×toolLink', tag: '7r-wrist-negative' },
  { robot: 'axis-7r', joint: 'J4', accepted: 63, blocked: 64, pair: 'forearm×wrist', tag: '7r-forearm-pitch-positive' },
]

/** 3R 从 home 展开到真实肘部边界的单轴 5° 路径（每步均用同一 armSweptFree 检查）。 */
const PATH_3R_OPEN = [
  [0, -15, 20],
  [0, -15, 15],
  [0, -10, 15],
  [0, -10, 10],
  [0, -5, 10],
  [0, -5, 5],
  [0, 0, 5],
  [0, 0, 0],
  [0, 5, 0],
  [0, 5, -5],
  [0, 10, -5],
  [0, 10, -10],
  [0, 15, -10],
  [0, 15, -15],
  [0, 15, -20],
  [0, 15, -25],
  [0, 15, -30],
  [0, 15, -35],
  [0, 15, -40],
  [0, 15, -45],
  [0, 15, -50],
  [0, 15, -55],
  [0, 15, -60],
  [0, 15, -65],
  [0, 15, -70],
  [0, 15, -75],
  [0, 15, -80],
  [0, 15, -85],
  [0, 15, -90],
  [0, 15, -95],
  [0, 15, -100],
  [0, 15, -105],
  [0, 15, -110],
  [0, 15, -115],
  [0, 15, -123],
]

try {
  await step('B01 初始加载、舞台裁切与四臂自带安全位', async () => {
    const workers = []
    page.on('worker', (worker) => workers.push(worker.url()))
    await page.goto(url, { waitUntil: 'domcontentloaded' })
    await waitAppReady(page, 90000)
    await sleep(500)
    stageBox = await readStageBox()
    assert(stageBox.width > 600 && stageBox.height > 500, '应取得有效舞台矩形')
    results.baseline.stageBox = stageBox
    results.baseline.joints = await readJoints()
    results.baseline.safety = await readSafety()
    assert(results.baseline.joints.join(',') === '6,-20,40,0,-45,0', '默认应为 6R 安全位')
    assert(results.baseline.safety.kind === 'normal', '初始防护徽标应为 normal')
    const status = loc(page, 'plan-status')
    assert(await status.getAttribute('data-state') === 'ready', '默认轨迹应成功生成')
    assert(workers.some((url) => url.includes('motion.worker')), '默认轨迹应由 Web Worker 求解', { workers })
  })

  let robotRun = 0
  for (const robot of ['axis-3r', 'axis-6r', 'axis-6rw', 'axis-7r']) {
    const robotCases = CASES.filter((item) => item.robot === robot)
    robotRun += 1
    await step(`B0${robotRun + 1} ${robot} 切换到自带安全位`, async () => {
      await chooseRobot(robot)
      const joints = await readJoints()
      const safety = await readSafety()
      const expectedCount = { 'axis-3r': 3, 'axis-6r': 6, 'axis-6rw': 6, 'axis-7r': 7 }[robot]
      assert(joints.length === expectedCount, `${robot} 应显示 ${expectedCount} 个主动关节`)
      assert(safety.kind === 'normal', `${robot} 切臂后防护应为 normal，实际 ${JSON.stringify(safety)}`)
      results.baseline[robot] = { joints, safety }
      await shot(`arm-${robot}-home.png`, `${robot} 自带无自交安全位（从首页切臂后）`)
    })
    const homeJoints = results.baseline[robot].joints

      // 肩部正反边界：前向 90° 可动；180° 后折会穿肩叉架，不能沿用旧“180° 可动”结论。
    if (robot !== 'axis-3r') {
      await step(`B-SHOULDER ${robot} J2=90° 可动 / 180° 后折穿肩叉架被阻断`, async () => {
        const homeBefore = await readJoints()
        await setJoint('J2', 90)
        let joints = await readJoints()
        let safety = await readSafety()
        assert(joints[1] === 90 && safety.kind === 'normal', `${robot} J2=90° 应安全可动，实际 ${JSON.stringify({ joints, safety })}`)
        await shot(`shoulder-${robot}-j2-90.png`, `${robot} J2=90°：前向肩部安全姿态`)
        await setJoint('J2', 180)
        joints = await readJoints()
        safety = await readSafety()
        assert(joints[1] === 90 && safety.kind === 'blocked', `${robot} J2=180° 后折应被阻断并回写 90°，实际 ${JSON.stringify({ joints, safety })}`)
        assert(safety.text.includes('turret') || safety.text.includes('upperArm'), `${robot} 后折提示应定位肩叉架/大臂，实际 ${safety.text}`)
        results.limits.push({ robot, homeBefore, joint: 'J2', input: 180, readback: joints[1], safety })
        await shot(`shoulder-${robot}-j2-180-blocked.png`, `${robot} J2=180°：后折穿肩叉架被阻止，保持 90° 安全姿态`)
        await setJoint('J2', homeBefore[1])
        const back = await readJoints()
        assert(back[1] === homeBefore[1], `${robot} 应可回到原 J2 安全角`)
      })
    }
    if (robot === 'axis-3r') {
      await step('B-LIMIT axis-3r J1=180 收下全周基座方位且越界 181 回到 180', async () => {
        const homeBefore = await readJoints()
        await setJoint('J1', 180)
        let joints = await readJoints()
        let safety = await readSafety()
        assert(joints[0] === 180 && safety.kind === 'normal', `3R J1=180 应可动，实际 ${JSON.stringify({ joints, safety })}`)
        results.limits.push({ robot, joint: 'J1', input: 180, readback: joints[0], safety })
        await shot('limit-axis-3r-j1-180.png', '3R J1 放宽到 ±180°：180° 边界方位可动、防护 normal')
        await setJoint('J1', 181)
        joints = await readJoints()
        safety = await readSafety()
        assert(joints[0] === 180 && safety.kind === 'limit', '3R J1=181 应钳位到 180 并显示限位提示')
        await setJoint('J1', homeBefore[0])
      })
    }

    for (const item of robotCases) {
      await step(`BOUNDARY ${item.tag}（${robot} ${item.joint} ${item.accepted}° 可动 / ${item.blocked}° 阻断）`, async () => {
        if (item.openPose) await walk3rOpenPose()
        if (item.openJ2 !== undefined) {
          // 自带安全位靠近台面/障碍物，J3 负向先会被 gripper×O-01 挡住；把 J2 抬到
          // 40–60°（从 home 到该值仍在本臂无碰撞区间内），才能走到真实的肘部自碰撞边界。
          await setJoint('J2', item.openJ2)
          const opened = await readJoints()
          assert(
            Math.abs(opened[1] - item.openJ2) < 0.06,
            `${item.tag} 展开 J2=${item.openJ2} 未接受，实际 ${opened[1]}`,
          )
        }
        await setJoint(item.joint, item.accepted)
        let joints = await readJoints()
        let safety = await readSafety()
        const jointIndex = Number(item.joint.slice(1)) - 1
        assert(
          Math.abs(joints[jointIndex] - item.accepted) < 0.06,
          `${item.tag} accepted=${item.accepted} 应被接受，实际关节 ${joints[jointIndex]}`,
          { joints, safety },
        )
        assert(safety.kind === 'normal', `${item.tag} accepted 后应为 normal，实际 ${JSON.stringify(safety)}`)
        await shot(`${item.tag}-allowed.png`, `${robot} ${item.joint}=${item.accepted}°：边界内最后一格，点动被接受、防护正常`)
        const allowedSnapshot = { joints: [...joints], safety: { ...safety } }

        await setJoint(item.joint, item.blocked)
        joints = await readJoints()
        safety = await readSafety()
        assert(safety.kind === 'blocked', `${item.tag} blocked=${item.blocked} 应被阻断，实际 ${JSON.stringify(safety)}`)
        assert(
          Math.abs(joints[jointIndex] - item.accepted) < 0.06,
          `${item.tag} 被阻断后应回写 ${item.accepted}，实际 ${joints[jointIndex]}`,
          { joints, safety },
        )
        const pairTokens = item.pair.split('×')
        assert(
          pairTokens.some((token) => safety.text.includes(token)),
          `${item.tag} 阻断提示应定位到 ${item.pair}，实际「${safety.text}」`,
        )
        results.cases.push({
          ...item,
          allowedJoints: allowedSnapshot.joints,
          allowedSafety: allowedSnapshot.safety,
          blockedJoints: joints,
          blockedSafety: safety,
        })
        await shot(`${item.tag}-blocked.png`, `${robot} ${item.joint}=${item.blocked}°：越界一格被阻断，关节回写 ${item.accepted}°，徽标定位 ${item.pair}`)

        if (!item.noRestore) {
          // 回到该臂的安全位，确保下一个 case 从同一个无碰撞基准出发。
          await setJoint(item.joint, homeJoints[jointIndex])
          const restored = await readJoints()
          assert(
            Math.abs(restored[jointIndex] - homeJoints[jointIndex]) < 0.06,
            `${item.tag} 收尾回到 ${homeJoints[jointIndex]}° 失败，实际 ${restored[jointIndex]}`,
          )
          if (item.openJ2 !== undefined) {
            await setJoint('J2', homeJoints[1])
            const restoredJ2 = await readJoints()
            assert(
              Math.abs(restoredJ2[1] - homeJoints[1]) < 0.06,
              `${item.tag} 收尾 J2 回 ${homeJoints[1]}° 失败，实际 ${restoredJ2[1]}`,
            )
          }
        }
      })
    }
    if (robot === 'axis-6r') {
      await step('B-DRAG 6R J3 实际鼠标跨过肘部边界、继续推与反向拖回', async () => {
        await setJoint('J3', 105)
        const range = loc(page, 'joint-J3-range')
        const box = await range.boundingBox()
        const point = await range.evaluate((input) => ({
          min: Number(input.min), max: Number(input.max), value: input.valueAsNumber,
        }))
        const xFor = (angle) => box.x + 5 + (box.width - 10) * (angle - point.min) / (point.max - point.min)
        const y = box.y + box.height / 2
        await range.evaluate((input) => {
          window.jogSamples = []
          input.addEventListener('input', () => {
            const number = document.querySelector('[data-testid="joint-J3-number"]')
            window.jogSamples.push({ thumb: input.valueAsNumber, joint: number.valueAsNumber })
          })
        })
        await page.mouse.move(xFor(point.value), y)
        await page.mouse.down()
        await page.mouse.move(xFor(point.max) + 45, y)
        await page.waitForFunction(() => document.querySelector('[data-testid="safety-status"]').dataset.kind === 'blocked')
        const clamped = Number(await range.inputValue())
        assert(clamped >= 104 && clamped < 106, '鼠标越界时滑块应停在肘部碰撞前', { clamped })
        await page.mouse.move(xFor(point.max) + 80, y)
        await page.mouse.move(xFor(point.max) - 10, y)
        assert(Number(await range.inputValue()) === clamped, '同方向继续拖动应保持碰撞边界')
        await shot('6r-elbow-mouse-drag-blocked.png', '实际鼠标越界时关节停在最后验证的姿态')
        await page.mouse.move(xFor(100), y)
        await page.waitForFunction(() => {
          const range = document.querySelector('[data-testid="joint-J3-range"]')
          return range.valueAsNumber < 104 && document.querySelector('[data-testid="safety-status"]').dataset.kind === 'normal'
        })
        await page.mouse.up()
        const samples = await page.evaluate(() => window.jogSamples)
        assert(samples.length >= 2, '应采集到实际鼠标拖动的输入事件', { samples })
        assert(samples.every(({ thumb, joint }) => Math.abs(thumb - joint) <= 0.051),
          '每次输入事件结束时滑块与读数均来自已提交姿态', { samples })
        results.mouseDrag = { clamped, retreat: Number(await range.inputValue()), samples }
      })
    }
  }

  await step('B90 最终诊断清零', async () => {
    assert(report.pageErrors.length === 0, `pageErrors 应为 0：${JSON.stringify(report.pageErrors)}`)
    assert(report.console.length === 0, `应用 console.error 应为 0：${JSON.stringify(report.console)}`)
    assert(report.httpErrors.length === 0, `HTTP 错误应为 0：${JSON.stringify(report.httpErrors)}`)
  })
} catch {
  // 证据已记录；统一在 finally 中收尾。
} finally {
  await context.close().catch(() => {})
  await browser.close().catch(() => {})
  await saveReport(report, jsonPath)
  console.log(
    `\n${report.ok ? 'PASS' : 'FAIL'}  steps=${report.steps.filter((item) => item.ok).length}/${report.steps.length} assertions=${report.assertions.filter((item) => item.passed).length}/${report.assertions.length} screenshots=${report.screenshots.length}`,
  )
  console.log(`report: ${jsonPath}`)
  for (const failure of report.failures) console.error(`- ${failure.step}: ${failure.message}`)
}
process.exitCode = report.ok ? 0 : 1
