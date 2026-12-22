/**
 * V0.1-1 / V0.1-2 独立预研核验页 · 真实 Edge 无头 + WebGL2 走查。
 *
 * 运行：
 *   npm run build
 *   node scripts/browser-v01-lab.mjs
 * 默认打开 http://127.0.0.1:5691/v01.html。
 * 可选环境变量：
 *   V01_URL   完整页面地址（覆盖默认；此时脚本不会自行启动预览，目标不可达即失败）
 *   APP_URL   基址（V01_URL 未设时，取 APP_URL 的 v01.html；默认 http://127.0.0.1:5691/）
 *   V01_OUT   输出目录（默认 test-results/v01-lab）
 *   BROWSER_PATH / HEADED 由 walkthrough-kit 读取。
 *
 * 预览服务策略：目标已可达 → 复用（不启动/不停止任何进程）；默认地址不可达 → 仅由本脚本
 * 启动自己的 `vite preview --host 127.0.0.1 --port 5691 --strictPort`，结束时只停这个子进程，
 * 不触碰其它端口/服务。若预览已在运行但缺 v01.html，则报错提示重新 build，不杀别人的服务。
 */
import { spawn } from 'node:child_process'
import { once } from 'node:events'
import { mkdir } from 'node:fs/promises'
import path from 'node:path'
import {
  ROOT,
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
} from './lib/walkthrough-kit.mjs'

const DEFAULT_V01_URL = 'http://127.0.0.1:5691/v01.html'
const TOL = 1e-9
const DEG = Math.PI / 180

function resolveV01Url() {
  if (process.env.V01_URL) return process.env.V01_URL
  if (!process.env.APP_URL) return DEFAULT_V01_URL
  const base = process.env.APP_URL || 'http://127.0.0.1:5691/'
  return new URL('v01.html', base.endsWith('/') ? base : `${base}/`).toString()
}

const url = resolveV01Url()
const outDir = path.resolve(ROOT, process.env.V01_OUT || 'test-results/v01-lab')
const jsonPath = path.join(outDir, 'browser-v01-lab.json')
await mkdir(outDir, { recursive: true })

const report = createReport({ name: 'browser-v01-lab', url, outDir, jsonPath })
report.notes.push(
  'V0.1 技术预研核验页独立于主工作台（/v01.html）；不改写主应用桌面坐标轴或产品界面。',
  '计算侧只调用 forwardKinematics(AXIS_6R, q)；渲染侧只从真实 createRobotRig 的 root/jointGroups/tcpAnchor 世界矩阵读回并换算到基座系，残差为二者实际差值。',
  '阈值：位置 < 1e-9 m；姿态 / 关节轴角 < 1e-9 rad。',
  '所有位形变化均通过真实 DOM 点击预设按钮或填写 number 输入框完成；API 仅用于交叉核验 measureJointIndependence()/拒绝与钳位路径。',
)
report.config = { url, outDir, jsonPath, thresholds: { position: 1e-9, orientation: 1e-9, axis: 1e-9 } }
const assert = createAssert(report)

// ---------------------------------------------------------------------------
// 几何比较小工具（数值稳定；姿态差使用相对四元数 + atan2，不用 acos(dot)）
// ---------------------------------------------------------------------------

function sub(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
function dist(a, b) {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])
}
function normalize(v) {
  const l = Math.hypot(v[0], v[1], v[2]) || 1
  return [v[0] / l, v[1] / l, v[2] / l]
}
function vecAngle(a, b) {
  const an = normalize(a)
  const bn = normalize(b)
  const cross = [an[1] * bn[2] - an[2] * bn[1], an[2] * bn[0] - an[0] * bn[2], an[0] * bn[1] - an[1] * bn[0]]
  return Math.atan2(Math.hypot(cross[0], cross[1], cross[2]), an[0] * bn[0] + an[1] * bn[1] + an[2] * bn[2])
}
function normalizeQuat(q) {
  const l = Math.hypot(q[0], q[1], q[2], q[3]) || 1
  return [q[0] / l, q[1] / l, q[2] / l, q[3] / l]
}
function quatAngle(a, b) {
  const [ax, ay, az, aw] = normalizeQuat(a)
  const [bx, by, bz, bw] = normalizeQuat(b)
  // d = a · conj(b)
  const dx = -aw * bx + ax * bw - ay * bz + az * by
  const dy = -aw * by + ax * bz + ay * bw - az * bx
  const dz = -aw * bz - ax * by + ay * bx + az * bw
  const dw = aw * bw + ax * bx + ay * by + az * bz
  return 2 * Math.atan2(Math.hypot(dx, dy, dz), Math.abs(dw))
}
function quatRotate(q, v) {
  const [x, y, z, w] = q
  const [vx, vy, vz] = v
  const tx = 2 * (y * vz - z * vy)
  const ty = 2 * (z * vx - x * vz)
  const tz = 2 * (x * vy - y * vx)
  return [vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx)]
}

// ---------------------------------------------------------------------------
// 预览服务：可达即复用；默认地址不可达时只启动/停止自己的 vite preview 子进程
// ---------------------------------------------------------------------------

async function probe(target) {
  try {
    const response = await fetch(target, { signal: AbortSignal.timeout(1800), redirect: 'manual' })
    return { reachable: response.status >= 200 && response.status < 400, status: response.status }
  } catch (error) {
    return { reachable: false, error: String(error?.cause?.code || error?.message || error) }
  }
}

async function stopOwnedChild(child) {
  if (!child) return true
  const ended = () => child.exitCode !== null || child.signalCode !== null
  if (ended()) return true
  child.kill()
  await Promise.race([once(child, 'exit'), sleep(3000)])
  if (!ended()) {
    child.kill('SIGKILL')
    await Promise.race([once(child, 'exit'), sleep(1500)])
  }
  return ended()
}

async function ensurePreview(targetUrl) {
  const first = await probe(targetUrl)
  if (first.reachable) {
    report.server = { mode: 'reused', url: targetUrl, reused: true, stopped: false, note: '复用已运行的预览服务；本脚本未启动或停止任何进程' }
    report.notes.push('复用已运行的预览服务（未启动/停止任何进程）。')
    return { reused: true, stop: async () => {} }
  }

  // 预览已存在但没有提供 v01.html（多半是旧 dist）——不杀别人的服务，直接给出可操作错误。
  const baseProbe = await probe(new URL('/', targetUrl).toString())
  if (baseProbe.reachable) {
    throw new Error(
      `预览服务 ${new URL('/', targetUrl).toString()} 可达（HTTP ${baseProbe.status}），但 ${targetUrl} 不可达（HTTP ${first.status ?? first.error ?? 'unknown'}）。` +
        '请重新执行 npm run build 生成 dist/v01.html；若已有旧预览进程在运行，请由启动它的人重启。本脚本不会停止非自己启动的进程。',
    )
  }

  if (process.env.V01_URL || process.env.APP_URL || process.env.V01_NO_PREVIEW === '1') {
    throw new Error(
      `目标不可达（${targetUrl}）。请先执行 npm run build，并启动 npx vite preview --host 127.0.0.1 --port 5691 --strictPort（或设置可用的 V01_URL）。`,
    )
  }

  const viteBin = path.join(ROOT, 'node_modules', 'vite', 'bin', 'vite.js')
  const child = spawn(
    process.execPath,
    [viteBin, 'preview', '--host', '127.0.0.1', '--port', '5691', '--strictPort'],
    { cwd: ROOT, stdio: ['ignore', 'pipe', 'pipe'], windowsHide: true },
  )
  let log = ''
  child.stdout.on('data', (chunk) => {
    log += String(chunk)
  })
  child.stderr.on('data', (chunk) => {
    log += String(chunk)
  })
  let exited = false
  child.once('exit', () => {
    exited = true
  })
  const deadline = Date.now() + 25000
  while (Date.now() < deadline) {
    await sleep(300)
    const state = await probe(targetUrl)
    if (state.reachable) {
      report.server = {
        mode: 'owned',
        url: targetUrl,
        port: 5691,
        pid: child.pid,
        reused: false,
        stopped: false,
        note: '目标原本不可达：由本脚本启动自己的 vite preview；结束时只停止该子进程',
      }
      report.notes.push(`由脚本启动 vite preview（pid ${child.pid}），结束时仅停止该子进程。`)
      return {
        reused: false,
        stop: async () => {
          const stopped = await stopOwnedChild(child)
          report.server.stopped = stopped
          report.server.stoppedAt = new Date().toISOString()
        },
      }
    }
    if (exited) break
  }
  const exitedNow = await stopOwnedChild(child)
  throw new Error(
    `无法启动/访问默认预览服务 ${targetUrl}（子进程已停止=${exitedNow}）。请先执行 npm run build。vite preview 日志：\n${log.slice(-1600)}`,
  )
}

// ---------------------------------------------------------------------------
// 浏览器侧读取与断言
// ---------------------------------------------------------------------------

let browser
let context
let page
let serverHandle

async function readSnapshot() {
  return page.evaluate(() => window.__V01_LAB__.getSnapshot())
}
async function readRendererInfo() {
  return page.evaluate(() => window.__V01_LAB__.getRendererInfo())
}
async function waitFrames(previousFrames) {
  await page.waitForFunction((previous) => window.__V01_LAB__.getRendererInfo().frames > previous, previousFrames, {
    timeout: 15000,
  })
}
async function waitPose(name) {
  await page.waitForFunction((wanted) => window.__V01_LAB__.getSnapshot().poseName === wanted, name, { timeout: 8000 })
}

async function readDomSummary() {
  return page.evaluate(() => {
    const q = (id) => document.querySelector(`[data-testid="${id}"]`)
    const txt = (id) => (q(id)?.textContent || '').replace(/\s+/g, ' ').trim()
    const numAttr = (node, name) => {
      const raw = node?.getAttribute(name)
      return raw === null || raw === undefined || raw === '' ? null : Number(raw)
    }
    const residuals = {}
    const keys = ['base', 'joint-0', 'joint-1', 'joint-2', 'joint-3', 'joint-4', 'joint-5', 'tcp', 'max']
    for (const key of keys) {
      const node = q(`verify-residual-${key}`)
      residuals[key] = node
        ? {
            pos: numAttr(node, 'data-pos'),
            ori: numAttr(node, 'data-ori'),
            axis: numAttr(node, 'data-axis'),
            pass: node.getAttribute('data-pass') === 'true',
            text: (node.textContent || '').replace(/\s+/g, ' ').trim(),
          }
        : null
    }
    const inputs = Array.from({ length: 6 }, (_, index) => ({
      number: q(`joint-input-${index}`)?.value ?? null,
      range: q(`joint-range-${index}`)?.value ?? null,
      readout: txt(`joint-readout-${index}`),
      type: q(`joint-input-${index}`)?.getAttribute('type') ?? null,
      min: q(`joint-input-${index}`)?.getAttribute('min') ?? null,
      max: q(`joint-input-${index}`)?.getAttribute('max') ?? null,
    }))
    return {
      title: document.title,
      header: (document.querySelector('.v01-header')?.textContent || '').replace(/\s+/g, ' ').trim(),
      ready: { attr: q('lab-ready')?.getAttribute('data-ready'), text: txt('lab-ready') },
      poseName: txt('pose-name'),
      poseKey: q('pose-name')?.getAttribute('data-pose') ?? '',
      status: { state: q('v01-status')?.getAttribute('data-state') ?? '', text: txt('v01-status') },
      tcpReadout: txt('tcp-readout'),
      tcpQuaternion: txt('tcp-quaternion-readout'),
      maxResidual: txt('max-residual-readout'),
      chips: {
        position: txt('residual-max-position'),
        orientation: txt('residual-max-orientation'),
        axis: txt('residual-max-axis'),
      },
      residuals,
      inputs,
      jointNumberCount: document.querySelectorAll('input[data-testid^="joint-input-"]').length,
      jointRangeCount: document.querySelectorAll('input[data-testid^="joint-range-"]').length,
      verifyRows: document.querySelectorAll('[data-testid^="verify-row-"]').length,
      legend: {
        base: txt('legend-base'),
        joints: txt('legend-joints'),
        tcp: txt('legend-tcp'),
        model: txt('legend-model'),
      },
      independence: {
        ok: q('independence-result')?.getAttribute('data-ok') ?? '',
        summary: txt('independence-summary'),
        summaryOk: q('independence-summary')?.getAttribute('data-ok') ?? '',
        summaryPassed: q('independence-summary')?.getAttribute('data-passed') ?? '',
        summaryTotal: q('independence-summary')?.getAttribute('data-total') ?? '',
        rows: [...document.querySelectorAll('[data-testid^="independence-joint-"]')].map((node) => ({
          index: Number(node.getAttribute('data-index')),
          ok: node.getAttribute('data-ok'),
          self: node.getAttribute('data-self-rotation-changed'),
          upstream: node.getAttribute('data-upstream-unchanged'),
          downstream: node.getAttribute('data-downstream-changed'),
          sceneUpstream: node.getAttribute('data-scene-upstream-unchanged'),
          sceneDownstream: node.getAttribute('data-scene-downstream-changed'),
          sceneConsistent: node.getAttribute('data-scene-consistent'),
          tcpPositionChanged: node.getAttribute('data-tcp-position-changed'),
          tcpOrientationChanged: node.getAttribute('data-tcp-orientation-changed'),
          text: (node.textContent || '').replace(/\s+/g, ' ').trim(),
        })),
      },
    }
  })
}

function assertResidualsWithin(current, snapshot, label) {
  const r = snapshot.residuals
  assert(Number.isFinite(r.max) && r.max < TOL, `${label}：最大残差 ${r.max} < ${TOL}`, { max: r.max })
  assert(Number.isFinite(r.maxPosition) && r.maxPosition < TOL, `${label}：位置最大残差 < 1e-9 m`, { maxPosition: r.maxPosition })
  assert(Number.isFinite(r.maxOrientation) && r.maxOrientation < TOL, `${label}：姿态最大残差（含关节旋转前/后姿态）< 1e-9 rad`, { maxOrientation: r.maxOrientation })
  assert(Number.isFinite(r.maxAxis) && r.maxAxis < TOL, `${label}：关节轴角最大残差 < 1e-9 rad`, { maxAxis: r.maxAxis })
  assert(snapshot.checks.fkSceneConsistent === true, `${label}：checks.fkSceneConsistent === true`)
  assert(snapshot.checks.finite === true, `${label}：snapshot 全部数值有限（无 NaN/Infinity）`)
  assert(snapshot.checks.overlaysComplete === true, `${label}：覆盖层对象全部存在`, { missing: snapshot.overlays.missing })
  assert(snapshot.checks.overlaysVisible === true, `${label}：覆盖层全部可见且在相机视锥内`, { labelsOutOfView: snapshot.overlays.labelsOutOfView })
}

function assertOverlaysAligned(current, snapshot, label) {
  const ov = snapshot.overlays
  const counts = ov.counts
  assert(
    counts.baseAxes === 3 && counts.jointCenters === 6 && counts.jointAxes === 6 && counts.tcpAxes === 3 && counts.tcpMarker === 1 && counts.labels === 11,
    `${label}：覆盖层计数 = 3 基座轴 / 6 关节中心 / 6 关节轴 / TCP 标记 + 3 轴 / 11 标签`,
    { counts },
  )
  assert(ov.allPresent === true && ov.allVisible === true, `${label}：覆盖层全部真实存在且默认可见`, { missing: ov.missing, outOfView: ov.labelsOutOfView })

  const expectedTexts = ['BASE', 'X', 'Y', 'Z', 'J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'TCP']
  const labelTexts = ov.labels.map((item) => item.text)
  for (const text of expectedTexts) {
    assert(labelTexts.includes(text), `${label}：3D 文字标签「${text}」存在`, { labelTexts })
  }
  const labelSet = new Set(labelTexts)
  const tcpMarkerLabel = ov.tcpMarker
  const rootWorld = snapshot.scene.root.worldPosition

  // 基座坐标系：三轴从基座原点出发，方向 X/Y/Z，颜色/标签由场景覆盖层给出。
  const expectedBaseDirs = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ]
  ov.baseAxes.forEach((axis, index) => {
    assert(axis.visible === true, `${label}：基座 ${axis.label} 轴箭头可见`)
    assert(vecAngle(axis.baseDirection, expectedBaseDirs[index]) < 1e-9, `${label}：基座 ${axis.label} 轴方向为 ${expectedBaseDirs[index].join(',')}`, { actual: axis.baseDirection })
    assert(dist(axis.originWorld, rootWorld) < 1e-9, `${label}：基座 ${axis.label} 轴从基座原点（root 世界位置）出发`, { originWorld: axis.originWorld, rootWorld })
  })
  assert(labelSet.has('BASE'), `${label}：基座有 BASE 文字标签`)

  // 六个关节中心 + 各自世界关节轴：标记/箭头是真实场景对象，位置/方向与 FK 一致。
  assert(snapshot.fk.joints.length === 6 && ov.jointCenters.length === 6 && ov.jointAxes.length === 6, `${label}：6 个关节中心 + 6 根关节轴`)
  ov.jointCenters.forEach((center, index) => {
    const fkJoint = snapshot.fk.joints[index]
    assert(center.visible === true, `${label}：J${index + 1} 中心小球可见`)
    assert(dist(center.basePosition, fkJoint.position) < 1e-9, `${label}：J${index + 1} 中心标记（基座系）与 FK 一致`, { overlay: center.basePosition, fk: fkJoint.position })
    const mappedWorld = [rootWorld[0] + fkJoint.position[0], rootWorld[1] + fkJoint.position[1], rootWorld[2] + fkJoint.position[2]]
    assert(dist(center.worldPosition, mappedWorld) < 1e-9, `${label}：J${index + 1} 中心标记（世界系）= 基座原点的平移 + FK`, { overlayWorld: center.worldPosition, mappedWorld })
  })
  ov.jointAxes.forEach((axis, index) => {
    const fkJoint = snapshot.fk.joints[index]
    assert(axis.visible === true, `${label}：J${index + 1} 关节轴箭头可见`)
    assert(vecAngle(axis.baseDirection, fkJoint.axis) < 1e-9, `${label}：J${index + 1} 关节轴箭头方向 = FK joints[${index}].axis`, { overlay: axis.baseDirection, fk: fkJoint.axis })
    const mappedWorld = [rootWorld[0] + fkJoint.position[0], rootWorld[1] + fkJoint.position[1], rootWorld[2] + fkJoint.position[2]]
    assert(dist(axis.originWorld, mappedWorld) < 1e-9, `${label}：J${index + 1} 关节轴箭头起点 = 该关节中心`, { originWorld: axis.originWorld, mappedWorld })
  })

  // TCP 标记 + TCP 坐标系（tcpAnchor 世界姿态）。
  assert(tcpMarkerLabel && tcpMarkerLabel.visible === true, `${label}：TCP 标记可见`)
  assert(dist(tcpMarkerLabel.basePosition, snapshot.fk.tcp.position) < 1e-9, `${label}：TCP 标记位置与 FK TCP 一致`, { overlay: tcpMarkerLabel.basePosition, fk: snapshot.fk.tcp.position })
  assert(tcpMarkerLabel.basePosition.every((value) => Number.isFinite(value)), `${label}：TCP 标记坐标有限`)
  assert(labelSet.has('TCP'), `${label}：TCP 文字标签存在`)
  const tcpAxesExpected = [
    quatRotate(snapshot.fk.tcp.quaternion, [1, 0, 0]),
    quatRotate(snapshot.fk.tcp.quaternion, [0, 1, 0]),
    quatRotate(snapshot.fk.tcp.quaternion, [0, 0, 1]),
  ]
  ov.tcpAxes.forEach((axis, index) => {
    assert(axis.visible === true, `${label}：TCP ${axis.label} 轴箭头可见`)
    assert(vecAngle(axis.baseDirection, tcpAxesExpected[index]) < 1e-9, `${label}：TCP ${axis.label} 轴方向 = tcpAnchor 世界姿态 × 局部轴`, { actual: axis.baseDirection, expected: tcpAxesExpected[index] })
    assert(dist(axis.originWorld, tcpMarkerLabel.worldPosition) < 1e-9, `${label}：TCP ${axis.label} 轴从 TCP 标记出发`)
  })

  // 标签真实可见性：每个 Sprite 都 visible 且在相机视锥内。
  for (const item of ov.labels) {
    assert(item.visible === true && item.inView === true, `${label}：3D 标签「${item.text}」可见且在视锥内`, { ndc: item.ndc, visible: item.visible, inView: item.inView })
  }
  assert(tcpMarkerLabel && tcpMarkerLabel.visible, `${label}：TCP 标记保留`)
}

function fkFrame(snapshot) {
  return {
    joints: snapshot.fk.joints.map((joint, index) => ({
      position: joint.position,
      quaternion: joint.quaternion,
      post: snapshot.fk.postJointQuaternions[index],
    })),
    tcp: snapshot.fk.tcp,
  }
}
function sceneFrame(snapshot) {
  return {
    joints: snapshot.scene.joints.map((joint) => ({
      position: joint.position,
      quaternion: joint.quaternion,
      post: joint.postRotationQuaternion,
    })),
    tcp: snapshot.scene.tcp,
  }
}
function measureFrameDelta(before, after, index) {
  let upstreamMaxPos = 0
  let upstreamMaxOri = 0
  let downstreamMaxPos = 0
  let downstreamMaxOri = 0
  const downstream = []
  for (let j = 0; j < 6; j += 1) {
    if (j === index) continue
    const positionDelta = dist(before.joints[j].position, after.joints[j].position)
    const preOrientationDelta = quatAngle(before.joints[j].quaternion, after.joints[j].quaternion)
    const postOrientationDelta = quatAngle(before.joints[j].post, after.joints[j].post)
    if (j < index) {
      upstreamMaxPos = Math.max(upstreamMaxPos, positionDelta)
      upstreamMaxOri = Math.max(upstreamMaxOri, preOrientationDelta, postOrientationDelta)
    } else {
      downstreamMaxPos = Math.max(downstreamMaxPos, positionDelta)
      downstreamMaxOri = Math.max(downstreamMaxOri, preOrientationDelta, postOrientationDelta)
      downstream.push({
        index: j,
        positionDelta,
        preOrientationDelta,
        postOrientationDelta,
        changed: positionDelta > 1e-9 || preOrientationDelta > 1e-9 || postOrientationDelta > 1e-9,
      })
    }
  }
  return {
    selfPreOrientationDelta: quatAngle(before.joints[index].quaternion, after.joints[index].quaternion),
    selfPostOrientationDelta: quatAngle(before.joints[index].post, after.joints[index].post),
    selfPositionDelta: dist(before.joints[index].position, after.joints[index].position),
    upstreamMaxPos,
    upstreamMaxOri,
    downstreamMaxPos,
    downstreamMaxOri,
    downstream,
    tcpPositionDelta: dist(before.tcp.position, after.tcp.position),
    tcpOrientationDelta: quatAngle(before.tcp.quaternion, after.tcp.quaternion),
  }
}

// ---------------------------------------------------------------------------
// 走查主流程
// ---------------------------------------------------------------------------

const DEG_RE = /°$/

try {
  serverHandle = await ensurePreview(url)
  browser = await launchBrowser()
  const opened = await openPage(browser, { viewport: { width: 1440, height: 900 }, locale: 'zh-CN' })
  context = opened.context
  page = opened.page
  attachDiagnostics(page, report)
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 120000 })
  await page.waitForFunction(() => window.__V01_LAB__?.ready === true, null, { timeout: 60000 })
  await page.waitForFunction(() => window.__V01_LAB__.getRendererInfo().frames > 0, null, { timeout: 30000 })
  await sleep(400)

  // -------------------------------------------------------------------------
  await runStep(report, 'B01 · 页面 ready、WebGL2 canvas 与零位默认核验', async () => {
    const info = await readRendererInfo()
    report.webgl = info
    assert((await page.locator('[data-testid="v01-canvas"]').count()) === 1, '页面存在唯一的 canvas[data-testid="v01-canvas"]')
    assert(info.webgl2 === true && /WebGL 2\b/i.test(info.version), 'Three.js 渲染器运行在 WebGL2 上下文', info)
    const glProbe = await page.evaluate(() => {
      const canvas = document.querySelector('[data-testid="v01-canvas"]')
      const gl = canvas?.getContext('webgl2')
      return {
        presence: Boolean(canvas),
        context: Boolean(gl),
        version: gl ? gl.getParameter(gl.VERSION) : null,
        width: canvas?.width ?? 0,
        height: canvas?.height ?? 0,
        clientWidth: canvas?.clientWidth ?? 0,
        clientHeight: canvas?.clientHeight ?? 0,
      }
    })
    assert(glProbe.context === true && /WebGL 2/i.test(String(glProbe.version)), 'canvas.getContext("webgl2") 可用', glProbe)
    assert(glProbe.width > 300 && glProbe.height > 300, 'canvas 绘制缓冲尺寸有效（>300px）', glProbe)
    assert(info.frames > 0, '至少已渲染 1 帧（真实 rAF 渲染）', { frames: info.frames })
    assert(info.threeRevision.length > 0, '可读取 Three.js 版本', { revision: info.threeRevision })

    const dom = await readDomSummary()
    assert(dom.title.includes('V0.1') && /AXIS-6R/.test(dom.title), '页面标题为 V0.1 AXIS-6R 预研核验页', { title: dom.title })
    assert(dom.header.includes('非主工作台') && dom.header.includes('V0.1'), '顶栏明确标注 V0.1 与“非主工作台”', { header: dom.header })
    assert(dom.ready.attr === 'true' && /READY/.test(dom.ready.text), '页面 READY 状态已置位', dom.ready)
    assert(dom.jointNumberCount === 6 && dom.jointRangeCount === 6, '六个关节输入：number × 6 + range × 6', { number: dom.jointNumberCount, range: dom.jointRangeCount })
    assert(dom.inputs.every((item) => item.type === 'number' && item.min !== null && item.max !== null), '六个关节输入带限位 min/max 属性', dom.inputs)

    const snapshot = await readSnapshot()
    assert(snapshot.ready === true, 'getSnapshot().ready === true')
    assert(snapshot.poseName === 'zero', '默认位形为 zero（零位）', { poseName: snapshot.poseName })
    assert(snapshot.jointsDeg.length === 6 && snapshot.jointsRad.length === 6, '快照包含 6 个关节角（deg 与 rad）')
    assert(snapshot.jointsDeg.every((value) => Math.abs(value) < 1e-12), '默认六轴全为 0°', { jointsDeg: snapshot.jointsDeg })
    assert(snapshot.checks.jointCount === 6 && snapshot.checks.activeDof === 6, '关节计数 = 6（rig.jointGroups 与显式模型一致）', snapshot.checks)
    assert(snapshot.checks.poseWithinLimits === true && snapshot.checks.jointsWithinLimits.every(Boolean), '零位在模型限位内')
    assert(dist(snapshot.fk.tcp.position, [1.08, 0.34, 0]) < 1e-12, '零位 FK TCP = [1.08, 0.34, 0] m', { tcp: snapshot.fk.tcp.position })
    assert(quatAngle(snapshot.fk.tcp.quaternion, [0, 0, 0, 1]) < 1e-12, '零位 TCP 姿态 = 单位四元数', { quat: snapshot.fk.tcp.quaternion })
    assertResidualsWithin(assert, snapshot, '零位')
    assertOverlaysAligned(assert, snapshot, '零位')

    // DOM 核验表：基座 + 6 关节 + TCP + 最大残差；所有残差有限且 < 1e-9。
    assert(dom.verifyRows === 9, 'DOM 核验表 9 行：基座 + 6 关节 + TCP + 最大残差', { rows: dom.verifyRows })
    const keys = ['base', 'joint-0', 'joint-1', 'joint-2', 'joint-3', 'joint-4', 'joint-5', 'tcp', 'max']
    for (const key of keys) {
      const cell = dom.residuals[key]
      assert(
        cell && cell.pass === true && Number.isFinite(cell.pos) && Number.isFinite(cell.ori) && Number.isFinite(cell.axis),
        `DOM 核验表：${key} 残差存在、有限且 data-pass=true`,
        cell,
      )
      assert(cell.pos < TOL && cell.ori < TOL && cell.axis < TOL && !/NaN|undefined/.test(cell.text), `DOM 核验表：${key} 各项残差 < 1e-9 且文本无 NaN`, cell)
    }
    for (const [name, text] of [
      ['tcp-readout', dom.tcpReadout],
      ['tcp-quaternion-readout', dom.tcpQuaternion],
      ['max-residual-readout', dom.maxResidual],
    ]) {
      assert(text.length > 0 && !/NaN|undefined|—/.test(text), `页面坐标读数 ${name} 非空且无 NaN`, { text })
    }
    assert(dom.tcpReadout.includes('1.0800') && dom.tcpReadout.includes('0.3400') && dom.tcpReadout.includes('0.0000'), 'TCP 读数显示零位解析坐标 (1.0800, 0.3400, 0.0000)', { tcpReadout: dom.tcpReadout })
    assert(dom.inputs.every((item) => DEG_RE.test(item.readout) && !/NaN/.test(item.readout)), '六个关节 deg 读数完整可见', { readouts: dom.inputs.map((item) => item.readout) })
    assert(dom.inputs.every((item) => Math.abs(Number(item.number)) < 1e-12 && Math.abs(Number(item.range)) < 1e-12), '零位六个输入框/滑块值均为 0', dom.inputs)
    assert(/基座坐标系/.test(dom.legend.base) && /三轴/.test(dom.legend.base), '图例文字：基座坐标系三轴', dom.legend.base)
    assert(/关节中心/.test(dom.legend.joints) && /关节轴/.test(dom.legend.joints) && /J1–J6/.test(dom.legend.joints), '图例文字：关节中心与关节轴 J1–J6', dom.legend.joints)
    assert(/TCP 标记/.test(dom.legend.tcp) && /TCP 坐标系/.test(dom.legend.tcp), '图例文字：TCP 标记与 TCP 坐标系', dom.legend.tcp)
    assert(/createRobotRig/.test(dom.legend.model), '图例文字：真实 createRobotRig(AXIS-6R) 模型', dom.legend.model)

    report.zero = {
      jointsDeg: snapshot.jointsDeg,
      tcp: snapshot.fk.tcp.position,
      tcpQuaternion: snapshot.fk.tcp.quaternion,
      residuals: snapshot.residuals,
      overlayCounts: snapshot.overlays.counts,
      labels: snapshot.overlays.labels.map((item) => ({ text: item.text, ndc: item.ndc, inView: item.inView })),
      demoPages: await page.evaluate(() => ({ title: document.title, ready: document.documentElement.dataset.v01Ready ?? null })),
    }
    await screenshot(page, report, '01-zero-pose.png', {
      note: '默认零位：机械臂 + 基座坐标系 + 6 关节中心/轴 + TCP 坐标系、六轴输入、计算值 vs 场景读回核验表',
    })
  })

  // -------------------------------------------------------------------------
  await runStep(report, 'B02 · 一般位形：UI 预设切换后 FK、场景与 DOM 实时同步', async () => {
    const before = await readSnapshot()
    const framesBefore = (await readRendererInfo()).frames
    await loc(page, 'pose-general').click()
    await waitPose('general')
    await waitFrames(framesBefore)
    await sleep(180)
    const snapshot = await readSnapshot()
    const expected = [32, -28, 48, 35, -52, 25]

    assert(snapshot.poseName === 'general', '点击 pose-general 后 poseName = general', { poseName: snapshot.poseName })
    assert(snapshot.jointsDeg.every((value, index) => Math.abs(value - expected[index]) < 1e-9), '六轴角度 = 一般位形 [32, -28, 48, 35, -52, 25]°', { jointsDeg: snapshot.jointsDeg })
    assert(dist(snapshot.fk.tcp.position, before.fk.tcp.position) > 0.1, '一般位形 TCP 相对零位发生明显移动', { zero: before.fk.tcp.position, general: snapshot.fk.tcp.position })
    assert(dist(snapshot.fk.tcp.position, [0.7692, 0.2291, -0.5873]) < 1e-3, '一般位形 TCP 与解析算例一致（≈ [0.7692, 0.2291, -0.5873] m）', { tcp: snapshot.fk.tcp.position })
    assert(quatAngle(snapshot.fk.tcp.quaternion, before.fk.tcp.quaternion) > 0.1, '一般位形 TCP 姿态相对零位发生明显变化', { zeroQ: before.fk.tcp.quaternion, generalQ: snapshot.fk.tcp.quaternion })
    assertResidualsWithin(assert, snapshot, '一般位形')
    assertOverlaysAligned(assert, snapshot, '一般位形')

    const dom = await readDomSummary()
    assert(dom.poseKey === 'general' && dom.poseName.includes('一般位形'), '页面位形徽标同步为 general · 一般位形', { poseName: dom.poseName, poseKey: dom.poseKey })
    assert(
      dom.inputs.every((item, index) => Math.abs(Number(item.number) - expected[index]) < 0.01 && Math.abs(Number(item.range) - expected[index]) < 0.02),
      '六个 UI 输入（number/range）与当前角度同步',
      dom.inputs,
    )
    assert(dom.inputs.every((item, index) => DEG_RE.test(item.readout) && Math.abs(parseFloat(item.readout) - expected[index]) < 0.01), '六个 deg 读数同步', { readouts: dom.inputs.map((item) => item.readout) })
    assert(dom.status.state === 'ok' && /一般位形/.test(dom.status.text), '状态栏显示预设切换成功与位形说明', dom.status)
    assert(dom.residuals.max.pass === true && dom.residuals.max.pos < TOL && dom.residuals.max.ori < TOL && dom.residuals.max.axis < TOL, 'DOM 核验表最大残差 < 1e-9', dom.residuals.max)
    assert(dom.residuals['joint-3'].pass === true && dom.residuals.tcp.pass === true, 'DOM 核验表：J4 与 TCP 行同步为通过', { j4: dom.residuals['joint-3'], tcp: dom.residuals.tcp })
    assert(dom.tcpReadout.includes('0.7692') && dom.tcpReadout.includes('0.2291') && dom.tcpReadout.includes('-0.5873'), '页面上 TCP 读数与一般位形一致', { tcpReadout: dom.tcpReadout })

    report.general = {
      jointsDeg: snapshot.jointsDeg,
      tcp: snapshot.fk.tcp.position,
      tcpQuaternion: snapshot.fk.tcp.quaternion,
      residuals: snapshot.residuals,
      poseName: dom.poseName,
      labels: snapshot.overlays.labels.map((item) => ({ text: item.text, ndc: item.ndc.map((value) => Number(value.toFixed(4))), inView: item.inView })),
    }
    await screenshot(page, report, '02-general-pose.png', {
      note: '一般位形：通过真实 UI 点击“一般位形”预设后，机械臂、覆盖层、输入读数与核验表同步更新',
    })
  })

  // -------------------------------------------------------------------------
  await runStep(report, 'B03 · 六轴独立（逐关节 UI 数字输入）：自身旋转 / 上游不变 / 下游与 TCP 随动 / 渲染同步', async () => {
    await loc(page, 'pose-general').click()
    await waitPose('general')
    await sleep(160)
    const base = await readSnapshot()
    const deltaRad = 0.2
    const deltaDeg = deltaRad / DEG
    const rows = []

    for (let index = 0; index < 6; index += 1) {
      const limits = base.limitsDeg[index]
      const current = base.jointsDeg[index]
      const plusRoom = limits[1] - current
      const minusRoom = current - limits[0]
      const direction = plusRoom >= minusRoom ? 1 : -1
      const targetDeg = current + direction * deltaDeg
      const input = loc(page, `joint-input-${index}`)
      const framesBefore = (await readRendererInfo()).frames

      // 真实 UI：在 number 输入框填新角度，Tab 提交（input/change 事件 → setSingleJoint → 场景更新）。
      await input.fill(targetDeg.toFixed(6))
      await page.keyboard.press('Tab')
      await page.waitForFunction(
        ({ jointIndex, target }) => {
          const snap = window.__V01_LAB__.getSnapshot()
          return Math.abs((snap.jointsDeg[jointIndex] ?? Number.NaN) - target) < 1e-6 && snap.residuals.max < 1e-9 && snap.status.state === 'ok'
        },
        { jointIndex: index, target: targetDeg },
        { timeout: 8000 },
      )
      await waitFrames(framesBefore)
      await sleep(110)

      const after = await readSnapshot()
      const dom = await readDomSummary()
      const fkM = measureFrameDelta(fkFrame(base), fkFrame(after), index)
      const sceneM = measureFrameDelta(sceneFrame(base), sceneFrame(after), index)

      const selfRotationChanged = Math.abs(fkM.selfPostOrientationDelta - deltaRad) < 1e-6 && Math.abs(sceneM.selfPostOrientationDelta - deltaRad) < 1e-6
      const upstreamUnchanged = fkM.upstreamMaxPos < 1e-9 && fkM.upstreamMaxOri < 1e-9
      const sceneUpstreamUnchanged = sceneM.upstreamMaxPos < 1e-9 && sceneM.upstreamMaxOri < 1e-9
      const downstreamJointsChanged = fkM.downstream.some((item) => item.changed)
      const tcpPositionChanged = fkM.tcpPositionDelta > 1e-9
      const tcpOrientationChanged = fkM.tcpOrientationDelta > 1e-9
      const downstreamChanged = downstreamJointsChanged || tcpPositionChanged || tcpOrientationChanged
      const sceneDownstreamChanged = sceneM.downstream.some((item) => item.changed) || sceneM.tcpPositionDelta > 1e-9 || sceneM.tcpOrientationDelta > 1e-9
      const sceneSynced = sceneM.selfPositionDelta < 1e-9 && sceneM.tcpPositionDelta === fkM.tcpPositionDelta && sceneM.tcpOrientationDelta === fkM.tcpOrientationDelta
      const row = {
        joint: `J${index + 1}`,
        index,
        directionRad: direction * deltaRad,
        targetDeg,
        appliedDeg: after.jointsDeg[index],
        selfRotationChanged,
        selfRotationDelta: fkM.selfPostOrientationDelta,
        sceneSelfRotationDelta: sceneM.selfPostOrientationDelta,
        selfPositionDelta: fkM.selfPositionDelta,
        upstreamUnchanged,
        upstreamCount: index,
        upstreamMaxPositionDelta: fkM.upstreamMaxPos,
        upstreamMaxOrientationDelta: fkM.upstreamMaxOri,
        sceneUpstreamUnchanged,
        downstreamChanged,
        downstreamJointsChanged,
        downstreamPositionChanged: fkM.downstreamMaxPos > 1e-9,
        downstreamOrientationChanged: fkM.downstreamMaxOri > 1e-9,
        downstreamMaxPositionDelta: fkM.downstreamMaxPos,
        downstreamMaxOrientationDelta: fkM.downstreamMaxOri,
        tcpPositionChanged,
        tcpOrientationChanged,
        tcpPositionDelta: fkM.tcpPositionDelta,
        tcpOrientationDelta: fkM.tcpOrientationDelta,
        sceneDownstreamChanged,
        sceneTcpPositionDelta: sceneM.tcpPositionDelta,
        sceneTcpOrientationDelta: sceneM.tcpOrientationDelta,
        sceneSynced,
        residualMax: after.residuals.max,
        poseName: after.poseName,
        ok: false,
      }
      row.ok =
        selfRotationChanged &&
        Math.abs(fkM.selfPositionDelta) < 1e-9 &&
        upstreamUnchanged &&
        downstreamChanged &&
        sceneUpstreamUnchanged &&
        sceneDownstreamChanged &&
        after.residuals.max < TOL &&
        after.poseName === 'custom'

      // 每个关节的独立断言。
      assert(Math.abs(after.jointsDeg[index] - targetDeg) < 1e-6, `J${index + 1}：UI 输入 ${targetDeg.toFixed(4)}° 已生效（实测 ${after.jointsDeg[index].toFixed(6)}°）`, { targetDeg, appliedDeg: after.jointsDeg[index] })
      assert(after.jointsDeg.every((value, j) => j === index || Math.abs(value - base.jointsDeg[j]) < 1e-9), `J${index + 1}：其余五个关节角保持不变`, { base: base.jointsDeg, after: after.jointsDeg })
      assert(selfRotationChanged, `J${index + 1}：自身旋转增量 = ${(direction * deltaRad).toFixed(3)} rad（FK ${fkM.selfPostOrientationDelta.toExponential(3)} / 场景 ${sceneM.selfPostOrientationDelta.toExponential(3)} rad）`, { fk: fkM.selfPostOrientationDelta, scene: sceneM.selfPostOrientationDelta })
      assert(fkM.selfPositionDelta < 1e-9 && sceneM.selfPositionDelta < 1e-9, `J${index + 1}：关节自身中心不移动`, { fk: fkM.selfPositionDelta, scene: sceneM.selfPositionDelta })
      assert(upstreamUnchanged && sceneUpstreamUnchanged, `J${index + 1}：上游 ${index} 个关节的位置/姿态不变（FK 与场景读回）`, { fkPos: fkM.upstreamMaxPos, fkOri: fkM.upstreamMaxOri, scenePos: sceneM.upstreamMaxPos, sceneOri: sceneM.upstreamMaxOri })
      assert(downstreamChanged, `J${index + 1}：至少一个下游关节或 TCP 的位置/姿态随动`, { downstreamJointsChanged, tcpPositionChanged, tcpOrientationChanged, downstreamMaxPos: fkM.downstreamMaxPos, downstreamMaxOri: fkM.downstreamMaxOri, tcpPos: fkM.tcpPositionDelta, tcpOri: fkM.tcpOrientationDelta })
      assert(sceneDownstreamChanged, `J${index + 1}：场景读回的下游/TCP 同样随动`, { sceneDownstreamChanged, sceneTcpPositionDelta: sceneM.tcpPositionDelta, sceneTcpOrientationDelta: sceneM.tcpOrientationDelta })
      assert(tcpPositionChanged || tcpOrientationChanged, `J${index + 1}：TCP 位置${tcpPositionChanged ? '与姿态均' : '或'}随动（位置 ${fkM.tcpPositionDelta.toExponential(2)} m / 姿态 ${fkM.tcpOrientationDelta.toExponential(2)} rad）`, { tcpPos: fkM.tcpPositionDelta, tcpOri: fkM.tcpOrientationDelta })
      assert(after.poseName === 'custom', `J${index + 1}：手动 UI 输入后位形标记为 custom`, { poseName: after.poseName })
      assertResidualsWithin(assert, after, `J${index + 1} 增量后`)
      assert(dom.residuals.max.pass === true && dom.residuals.max.pos < TOL && dom.residuals.max.ori < TOL && dom.residuals.max.axis < TOL, `J${index + 1}：DOM 核验表残差仍 < 1e-9`, dom.residuals.max)
      assert(Math.abs(Number(dom.inputs[index].number) - targetDeg) < 0.01, `J${index + 1}：DOM 输入框回写为 ${targetDeg.toFixed(3)}° 附近`, { input: dom.inputs[index].number, readout: dom.inputs[index].readout })
      assert(dom.status.state === 'ok' && dom.status.text.includes(`J${index + 1}`), `J${index + 1}：状态栏显示该轴已应用`, dom.status)

      rows.push(row)
      if (index === 3) {
        await screenshot(page, report, '03-independent-J4.png', {
          note: '六轴独立核验：一般位形下仅通过 UI 将 J4 增加 0.2 rad；上游不变、J6/TCP 随动',
        })
      }

      // 通过 UI 恢复一般位形基线，继续下一关节。
      const framesRestore = (await readRendererInfo()).frames
      await loc(page, `joint-input-${index}`).fill(String(base.jointsDeg[index]))
      await page.keyboard.press('Tab')
      await page.waitForFunction(
        ({ jointIndex, home }) => {
          const snap = window.__V01_LAB__.getSnapshot()
          return Math.abs((snap.jointsDeg[jointIndex] ?? Number.NaN) - home) < 1e-6 && snap.residuals.max < 1e-9 && snap.poseName === 'general'
        },
        { jointIndex: index, home: base.jointsDeg[index] },
        { timeout: 8000 },
      )
      await waitFrames(framesRestore)
      await sleep(60)
      const restored = await readSnapshot()
      assert(restored.jointsDeg.every((value, j) => Math.abs(value - base.jointsDeg[j]) < 1e-6), `J${index + 1}：UI 恢复一般位形基线`, { restored: restored.jointsDeg, base: base.jointsDeg })
      assert(restored.poseName === 'general', `J${index + 1}：恢复后 poseName = general`, { poseName: restored.poseName })
    }

    assert(rows.length === 6, '六个关节逐一完成 UI 独立驱动')
    assert(rows.every((row) => row.selfRotationChanged), '六轴独立性结果：6/6 selfRotationChanged = true')
    assert(rows.every((row) => row.upstreamUnchanged && row.sceneUpstreamUnchanged), '六轴独立性结果：6/6 upstreamUnchanged = true（FK 与场景）')
    assert(rows.every((row) => row.downstreamChanged && row.sceneDownstreamChanged), '六轴独立性结果：6/6 downstreamChanged = true（含下游关节或 TCP）')
    assert(rows.every((row) => row.ok), '六轴独立性结果：6/6 关节全部断言通过')
    assert(rows.every((row) => row.residualMax < TOL), '六轴独立性结果：每个增量位形 FK 与场景残差 < 1e-9')
    // 关键观察：J4（一般位形）位置与姿态都随动，J6 只改变 TCP 姿态（绕工具轴自转）。
    assert(rows[3].tcpPositionChanged && rows[3].tcpOrientationChanged, 'J4 在一般位形同时改变 TCP 位置与姿态', rows[3])
    assert(rows[5].tcpOrientationChanged && !rows[5].tcpPositionChanged, 'J6 绕工具轴自转：TCP 姿态变化、位置不变（随动由姿态断言覆盖）', rows[5])
    assert(rows[4].tcpPositionChanged && rows[4].tcpOrientationChanged, 'J5 同时改变 TCP 位置与姿态', rows[4])

    report.independenceUi = rows
    report.independenceSummary = {
      mode: 'real UI number input + Tab (input/change events)',
      basePose: 'general',
      deltaRad,
      allUpstreamUnchanged: rows.every((row) => row.upstreamUnchanged),
      allDownstreamChanged: rows.every((row) => row.downstreamChanged),
      allSelfRotationChanged: rows.every((row) => row.selfRotationChanged),
      rows: rows.map((row) => ({
        joint: row.joint,
        directionRad: row.directionRad,
        selfRotationDelta: row.selfRotationDelta,
        upstreamUnchanged: row.upstreamUnchanged,
        downstreamChanged: row.downstreamChanged,
        downstreamMaxPositionDelta: row.downstreamMaxPositionDelta,
        downstreamMaxOrientationDelta: row.downstreamMaxOrientationDelta,
        tcpPositionDelta: row.tcpPositionDelta,
        tcpOrientationDelta: row.tcpOrientationDelta,
        residualMax: row.residualMax,
        ok: row.ok,
      })),
    }
  })

  // -------------------------------------------------------------------------
  await runStep(report, 'B04 · measureJointIndependence() 报告 + 页面“六轴独立性核验”按钮与结果', async () => {
    await loc(page, 'pose-general').click()
    await waitPose('general')
    await sleep(180)
    const baseline = await readSnapshot()

    // 交叉核验：直接调用暴露 API（内部同样临时驱动真实 rig，结束后恢复基线）。
    const api = await page.evaluate(() => window.__V01_LAB__.measureJointIndependence())
    report.apiIndependence = api
    assert(api.total === 6 && api.passed === 6 && api.ok === true, 'measureJointIndependence()：6/6 关节通过', { passed: api.passed, total: api.total, summary: api.summary })
    assert(api.joints.length === 6, '报告包含 6 个关节结果', { length: api.joints.length })
    assert(api.basePoseName === 'general', '测量基线为一般位形 general', { basePoseName: api.basePoseName })
    assert(Math.abs(api.deltaRad - 0.2) < 1e-12, '报告显式给出增量 deltaRad = 0.2', { deltaRad: api.deltaRad })
    for (const joint of api.joints) {
      assert(Number.isInteger(joint.index) && joint.index >= 0 && joint.index < 6 && /^J[1-6]$/.test(joint.id), `API J${joint.index + 1}：报告带关节索引与 id`, { index: joint.index, id: joint.id })
      assert(joint.selfRotationChanged === true && joint.selfRotationMatchesCommand === true, `API J${joint.index + 1}：自身旋转变化 = 0.2 rad`, { selfRotationDelta: joint.selfRotationDelta, directionRad: joint.directionRad })
      assert(Math.abs(joint.directionRad) === 0.2, `API J${joint.index + 1}：增量大小为 0.2 rad（按限位余量选方向）`, { directionRad: joint.directionRad })
      assert(joint.upstreamUnchanged === true && joint.upstreamCount === joint.index, `API J${joint.index + 1}：上游 ${joint.index} 个关节位置/姿态不变`, { upstreamMaxPositionDelta: joint.upstreamMaxPositionDelta, upstreamMaxOrientationDelta: joint.upstreamMaxOrientationDelta })
      assert(joint.sceneUpstreamUnchanged === true, `API J${joint.index + 1}：场景读回的上游同样不变`)
      assert(joint.downstreamChanged === true && joint.sceneDownstreamChanged === true, `API J${joint.index + 1}：下游/TCP 随动（FK 与场景读回均确认）`, { downstreamJointsChanged: joint.downstreamJointsChanged, tcpPositionChanged: joint.tcpPositionChanged, tcpOrientationChanged: joint.tcpOrientationChanged })
      assert(joint.sceneMatchesFk === true && joint.residualMax < TOL, `API J${joint.index + 1}：增量位形下场景与 FK 一致（残差 ${joint.residualMax.toExponential(2)}）`, { residualMax: joint.residualMax })
      assert(joint.ok === true, `API J${joint.index + 1}：独立性结论 ok`)
    }
    assert(api.restored.ok === true && api.restored.jointsMatchBaseline === true && api.restored.residualMax < TOL, '测量结束后恢复基线：关节角与残差均正确', api.restored)
    const afterApi = await readSnapshot()
    assert(afterApi.poseName === 'general' && afterApi.jointsDeg.every((value, index) => Math.abs(value - baseline.jointsDeg[index]) < 1e-9), 'API 调用后页面位形仍为一般位形（无残留改变）', { poseName: afterApi.poseName, jointsDeg: afterApi.jointsDeg })
    assertResidualsWithin(assert, afterApi, 'API 独立性测量后')

    // 页面 UI：点击“运行”按钮 → DOM 展示 6 行结果。
    await loc(page, 'run-independence').click()
    await page.waitForFunction(() => document.querySelector('[data-testid="independence-result"]')?.getAttribute('data-ok') === 'true', null, { timeout: 8000 })
    await sleep(150)
    const dom = await readDomSummary()
    assert(dom.independence.ok === 'true', '页面独立性结果 data-ok = true', { ok: dom.independence.ok })
    assert(dom.independence.rows.length === 6, '页面显示 6 行关节独立性结果', { count: dom.independence.rows.length })
    for (const row of dom.independence.rows) {
      assert(row.ok === 'true' && row.self === 'true' && row.upstream === 'true' && row.downstream === 'true', `页面 J${row.index + 1}：自身旋转 / 上游不变 / 下游随动 = true`, row)
      assert(row.sceneUpstream === 'true' && row.sceneDownstream === 'true' && row.sceneConsistent === 'true', `页面 J${row.index + 1}：场景侧上游不变 / 下游随动 / FK 同步 = true`, row)
    }
    assert(dom.independence.summaryOk === 'true' && dom.independence.summaryPassed === '6' && dom.independence.summaryTotal === '6', '页面汇总 data-ok=true / data-passed=6 / data-total=6', dom.independence.summary)
    assert(/PASS/.test(dom.independence.summary) && /6\/6/.test(dom.independence.summary), '页面汇总文本显示 PASS · 6/6', { summary: dom.independence.summary })
    assertResidualsWithin(assert, await readSnapshot(), '页面独立性按钮运行后')

    // 把右栏滚到底部，让 6 行独立性结果进入截图；截完恢复顶部，便于后续步骤继续。
    const panel = page.locator('.v01-panel')
    await panel.evaluate((node) => {
      node.scrollTop = node.scrollHeight
    })
    await sleep(180)
    await screenshot(page, report, '04-independence-general.png', {
      note: '一般位形下 measureJointIndependence()：6/6 通过；右栏滚动到独立性结果，展示每个关节的自身旋转/上游不变/下游随动/场景同步',
    })
    await panel.evaluate((node) => {
      node.scrollTop = 0
    })
    await sleep(100)
  })

  // -------------------------------------------------------------------------
  await runStep(report, 'B05 · 近奇异位形：J5=3°（J4 与 J6 世界轴接近共线），残差仍 < 1e-9', async () => {
    const framesBefore = (await readRendererInfo()).frames
    await loc(page, 'pose-near-singular').click()
    await waitPose('near-singular')
    await waitFrames(framesBefore)
    await sleep(180)
    const snapshot = await readSnapshot()
    const expected = [24, -22, 38, 18, 3, -28]

    assert(snapshot.poseName === 'near-singular', '点击 pose-near-singular 后 poseName = near-singular', { poseName: snapshot.poseName })
    assert(snapshot.jointsDeg.every((value, index) => Math.abs(value - expected[index]) < 1e-9), '近奇异位形角度 = [24, -22, 38, 18, 3, -28]°', { jointsDeg: snapshot.jointsDeg })
    assert(Math.abs(Math.abs(snapshot.jointsDeg[4]) - 3) < 1e-9, 'J5 = 3°（接近 0°，腕部接近奇异）', { j5: snapshot.jointsDeg[4] })
    const j4Axis = snapshot.fk.joints[3].axis
    const j6Axis = snapshot.fk.joints[5].axis
    const axisAngle = vecAngle(j4Axis, j6Axis)
    assert(axisAngle > 0.03 && axisAngle < 0.06, `近奇异几何特征：J4 与 J6 世界轴夹角 ≈ 3°（实测 ${(axisAngle / DEG).toFixed(3)}°）`, { j4Axis, j6Axis, axisAngleRad: axisAngle })
    assert(snapshot.checks.poseWithinLimits === true, '近奇异位形在限位内')
    assert(snapshot.checks.nearLimitJoints.every((item) => item.marginDeg > 5), '近奇异位形不属于限位附近（余量 > 5°）', snapshot.checks.nearLimitJoints)
    assertResidualsWithin(assert, snapshot, '近奇异位形')
    assertOverlaysAligned(assert, snapshot, '近奇异位形')
    const dom = await readDomSummary()
    assert(dom.poseKey === 'near-singular' && dom.poseName.includes('近奇异'), '页面位形徽标同步为 near-singular · 近奇异', { poseName: dom.poseName })
    assert(dom.residuals.max.pass === true && dom.residuals.max.pos < TOL && dom.residuals.max.ori < TOL && dom.residuals.max.axis < TOL, 'DOM 核验表：近奇异位形残差仍 < 1e-9', dom.residuals.max)
    assert(dom.inputs[4].readout === '3.00°', '页面 J5 deg 读数为 3.00°（近奇异位形真实显示）', { j5Readout: dom.inputs[4].readout })
    assert(dom.tcpReadout.includes('0.9342') && dom.tcpReadout.includes('0.3806') && dom.tcpReadout.includes('-0.4124'), '页面 TCP 读数与近奇异位形解析值一致', { tcpReadout: dom.tcpReadout })

    report.nearSingular = {
      jointsDeg: snapshot.jointsDeg,
      tcp: snapshot.fk.tcp.position,
      residuals: snapshot.residuals,
      j4J6AxisAngleRad: axisAngle,
      j4J6AxisAngleDeg: axisAngle / DEG,
      labels: snapshot.overlays.labels.map((item) => ({ text: item.text, ndc: item.ndc.map((value) => Number(value.toFixed(4))), inView: item.inView })),
    }
    await screenshot(page, report, '05-near-singular-pose.png', {
      note: '近奇异位形 J5=3°：J4 与 J6 世界轴夹角 3°；覆盖层、读数、残差均正常',
    })
  })

  // -------------------------------------------------------------------------
  await runStep(report, 'B06 · 限位附近位形 + UI 超限钳位 + 错误长度/NaN 拒绝 + 重置回零', async () => {
    const framesBefore = (await readRendererInfo()).frames
    await loc(page, 'pose-limit').click()
    await waitPose('limit')
    await waitFrames(framesBefore)
    await sleep(180)
    const snapshot = await readSnapshot()
    const expected = [35, -38, 58, 172, 156, 176]

    assert(snapshot.poseName === 'limit', '点击 pose-limit 后 poseName = limit', { poseName: snapshot.poseName })
    assert(snapshot.jointsDeg.every((value, index) => Math.abs(value - expected[index]) < 1e-9), '限位附近位形角度 = [35, -38, 58, 172, 156, 176]°', { jointsDeg: snapshot.jointsDeg })
    assert(snapshot.checks.poseWithinLimits === true && snapshot.checks.jointsWithinLimits.every(Boolean), '限位附近预设全部落在模型限位内')
    const near = snapshot.checks.nearLimitJoints
    assert(near.length >= 2 && near.some((item) => item.id === 'J5') && near.some((item) => item.id === 'J6'), '近限位关节包含 J5（距上限 4°）与 J6（距上限 4°）', { near })
    assert(near.every((item) => item.marginDeg >= 0 && item.marginDeg <= 5), '近限位余量在 0–5° 内', near)
    assert(near.some((item) => item.id === 'J5' && item.side === 'max' && Math.abs(item.marginDeg - 4) < 1e-9), 'J5=156° 位于上限 160° 下方 4°', near)
    assertResidualsWithin(assert, snapshot, '限位附近位形')
    assertOverlaysAligned(assert, snapshot, '限位附近位形')
    const limitDom = await readDomSummary()
    assert(limitDom.residuals.max.pass === true && limitDom.residuals.max.pos < TOL && limitDom.residuals.max.ori < TOL && limitDom.residuals.max.axis < TOL, 'DOM 核验表：限位附近位形残差 < 1e-9', limitDom.residuals.max)
    assert(limitDom.inputs[4].readout === '156.00°' && limitDom.inputs[5].readout === '176.00°', '页面 J5 / J6 deg 读数真实显示 156.00° / 176.00°', limitDom.inputs.slice(4))
    report.limitNear = {
      jointsDeg: snapshot.jointsDeg,
      nearLimitJoints: near,
      residuals: snapshot.residuals,
      labels: snapshot.overlays.labels.map((item) => ({ text: item.text, ndc: item.ndc.map((value) => Number(value.toFixed(4))), inView: item.inView })),
    }
    await screenshot(page, report, '06-limit-near-pose.png', {
      note: '限位附近位形：J5=156°、J6=176° 接近模型上限；机械臂、覆盖层、读数与残差正常',
    })

    // ---- UI 超限钳位：J6 输入 999° → 上限 180°（在限位附近位形上只改变 J6 读数，画面保持可读） ----
    const clampFrames = (await readRendererInfo()).frames
    await loc(page, 'joint-input-5').fill('999')
    await page.keyboard.press('Tab')
    await page.waitForFunction(
      () => {
        const snap = window.__V01_LAB__.getSnapshot()
        return Math.abs(snap.jointsDeg[5] - 180) < 1e-6 && snap.status.state === 'clamped' && snap.residuals.max < 1e-9
      },
      null,
      { timeout: 8000 },
    )
    await waitFrames(clampFrames)
    await sleep(140)
    const clamped = await readSnapshot()
    const clampedDom = await readDomSummary()
    assert(Math.abs(clamped.jointsDeg[5] - 180) < 1e-9, 'UI 输入 J6=999° 被钳位到上限 180°', { jointsDeg: clamped.jointsDeg })
    assert(clamped.jointsDeg.every((value, index) => index === 5 || Math.abs(value - expected[index]) < 1e-9), '钳位只影响 J6，其余五轴保持限位附近位形', { jointsDeg: clamped.jointsDeg })
    assert(clamped.status.state === 'clamped' && /钳位/.test(clamped.status.message) && /J6/.test(clamped.status.message) && /上限/.test(clamped.status.message), '快照状态给出 J6 上限钳位说明', clamped.status)
    assert(clampedDom.status.state === 'clamped' && /180/.test(clampedDom.status.text) && /J6/.test(clampedDom.status.text), 'DOM 状态栏显示钳位后的 J6=180°', clampedDom.status)
    assert(Math.abs(Number(clampedDom.inputs[5].number) - 180) < 1e-6 && clampedDom.inputs[5].readout === '180.00°', 'DOM 输入框与 deg 读数回写为 180.00°', clampedDom.inputs[5])
    assert(clamped.poseName === 'custom', '超限钳位后位形标记为 custom', { poseName: clamped.poseName })
    assertResidualsWithin(assert, clamped, 'UI 超限钳位后')
    assertOverlaysAligned(assert, clamped, 'UI 超限钳位后')
    await screenshot(page, report, '07-clamped-J6.png', {
      note: 'J6 输入 999° 被钳位到 180°：状态栏显示 J6 钳位说明，输入框/读数回写 180.00°，残差仍 < 1e-9',
    })
    report.clamp = { requestedDeg: 999, requestedJoint: 'J6', appliedDeg: clamped.jointsDeg, appliedJ6: clamped.jointsDeg[5], status: clamped.status }

    // ---- API 错误长度：拒绝、状态不变、页面不崩溃 ----
    const beforeReject = await readSnapshot()
    const rejectResult = await page.evaluate(() => window.__V01_LAB__.setJoints([0, 0, 0]))
    const afterReject = await readSnapshot()
    assert(rejectResult.ok === false && rejectResult.status === 'rejected' && /拒绝/.test(rejectResult.message), 'API setJoints([0,0,0]) 返回 rejected 与说明', rejectResult)
    assert(afterReject.jointsDeg.every((value, index) => Math.abs(value - beforeReject.jointsDeg[index]) < 1e-12), '错误长度被拒绝后关节角保持不变', { before: beforeReject.jointsDeg, after: afterReject.jointsDeg })
    assert(afterReject.poseName === beforeReject.poseName, '错误长度被拒绝后 poseName 保持不变')
    assert(afterReject.status.state === 'rejected' && /需要 6 个/.test(afterReject.status.message), '快照状态 rejected 且说明需要 6 个关节角', afterReject.status)
    assertResidualsWithin(assert, afterReject, '错误长度拒绝后')
    assert((await page.locator('[data-testid="v01-canvas"]').count()) === 1 && (await page.title()).includes('V0.1'), '拒绝后 canvas 与页面仍正常存在（未崩溃）')
    const rejectedDom = await readDomSummary()
    assert(rejectedDom.status.state === 'rejected' && /拒绝/.test(rejectedDom.status.text), 'DOM 状态栏显示拒绝原因', rejectedDom.status)

    // ---- API 非有限值：拒绝 ----
    const nanResult = await page.evaluate(() => window.__V01_LAB__.setJoints([Number.NaN, 0, 0, 0, 0, 0]))
    assert(nanResult.ok === false && nanResult.status === 'rejected' && /有限数值/.test(nanResult.message), 'API setJoints 含 NaN 被拒绝', nanResult)
    const afterNan = await readSnapshot()
    assert(afterNan.jointsDeg.every((value, index) => Math.abs(value - beforeReject.jointsDeg[index]) < 1e-12), 'NaN 被拒绝后关节角保持不变', { after: afterNan.jointsDeg })

    // ---- API 超限钳位 ----
    const apiClamp = await page.evaluate(() => window.__V01_LAB__.setJoints([0, 0, 0, 0, 0, 999]))
    const afterApiClamp = await readSnapshot()
    assert(apiClamp.ok === true && apiClamp.status === 'clamped' && apiClamp.clampedIndices.includes(5), 'API setJoints([0,0,0,0,0,999]) 返回 clamped 且标记 J6', apiClamp)
    assert(Math.abs(afterApiClamp.jointsDeg[5] - 180) < 1e-9, 'API 超限 J6=999° 被钳位到 180°', { jointsDeg: afterApiClamp.jointsDeg })
    assert(afterApiClamp.status.state === 'clamped', 'API 钳位后快照状态为 clamped')
    assertResidualsWithin(assert, afterApiClamp, 'API 超限钳位后')
    assertOverlaysAligned(assert, afterApiClamp, 'API 超限钳位后')

    // ---- 重置按钮回零 ----
    const resetFrames = (await readRendererInfo()).frames
    await loc(page, 'pose-reset').click()
    await page.waitForFunction(
      () => {
        const snap = window.__V01_LAB__.getSnapshot()
        return snap.poseName === 'zero' && snap.jointsDeg.every((value) => Math.abs(value) < 1e-9) && snap.status.state === 'ok'
      },
      null,
      { timeout: 8000 },
    )
    await waitFrames(resetFrames)
    await sleep(150)
    const reset = await readSnapshot()
    assert(reset.poseName === 'zero' && reset.jointsDeg.every((value) => Math.abs(value) < 1e-12), '点击“重置”回到零位，六轴全为 0°', { jointsDeg: reset.jointsDeg })
    assertResidualsWithin(assert, reset, '重置回零后')
    assertOverlaysAligned(assert, reset, '重置回零后')
    const resetDom = await readDomSummary()
    assert(resetDom.inputs.every((item) => item.readout === '0.00°' && Math.abs(Number(item.number)) < 1e-9 && Math.abs(Number(item.range)) < 1e-9), '重置后六个输入框/滑块/deg 读数均为 0', resetDom.inputs)
    assert(resetDom.status.state === 'ok' && /零位/.test(resetDom.status.text), '重置后状态栏显示零位预设', resetDom.status)
    assert(resetDom.residuals.max.pass === true, '重置后 DOM 最大残差通过')
    assert(dist(reset.fk.tcp.position, [1.08, 0.34, 0]) < 1e-12, '重置后 TCP 回到解析零位 [1.08, 0.34, 0] m', { tcp: reset.fk.tcp.position })
    report.reset = { poseName: reset.poseName, jointsDeg: reset.jointsDeg, tcp: reset.fk.tcp.position, residuals: reset.residuals }
    report.rejections = { wrongLength: rejectResult, nan: nanResult, apiClamp }
  })

  // -------------------------------------------------------------------------
  await runStep(report, 'B07 · 文字/数值终检、主入口仍可访问、无 pageerror / console.error / HTTP 错误', async () => {
    const dom = await readDomSummary()
    assert(/基座坐标系/.test(dom.legend.base) && /三轴/.test(dom.legend.base), '文字终检：基座坐标系三轴图例可见', dom.legend.base)
    assert(/关节中心/.test(dom.legend.joints) && /关节轴/.test(dom.legend.joints), '文字终检：关节中心 / 关节轴图例可见', dom.legend.joints)
    assert(/TCP 标记/.test(dom.legend.tcp) && /TCP 坐标系/.test(dom.legend.tcp), '文字终检：TCP 标记 / TCP 坐标系图例可见', dom.legend.tcp)
    assert(dom.header.includes('V0.1') && dom.header.includes('独立预研页') && dom.header.includes('非主工作台'), '文字终检：顶栏标注 V0.1 独立预研页 / 非主工作台', dom.header)
    for (const [name, value] of [
      ['tcp-readout', dom.tcpReadout],
      ['tcp-quaternion-readout', dom.tcpQuaternion],
      ['max-residual-readout', dom.maxResidual],
    ]) {
      assert(typeof value === 'string' && value.length > 0 && !/NaN|undefined|Infinity|—/.test(value), `文字终检：${name} 非空且无异常数值`, { value })
    }
    assert(!/NaN/.test(dom.legend.base + dom.legend.joints + dom.legend.tcp + dom.legend.model), '文字终检：图例无 NaN')
    const snapshot = await readSnapshot()
    assert(snapshot.checks.finite === true && snapshot.residuals.max < TOL, '最终快照：数值有限且残差 < 1e-9', { max: snapshot.residuals.max })
    assert(snapshot.overlays.labels.every((item) => item.visible && item.inView), '最终快照：所有 3D 标签（BASE/X/Y/Z/J1..J6/TCP）可见且在视锥内', snapshot.overlays.labels.map((item) => ({ text: item.text, ndc: item.ndc, inView: item.inView })))

    // 多页构建：同一预览服务上 index.html 仍可访问，并且仍指向主应用入口。
    const indexUrl = new URL('index.html', url).toString()
    const response = await page.request.get(indexUrl)
    assert(response.status() === 200, '同一预览服务仍提供 index.html（多页构建未破坏主入口）', { status: response.status(), indexUrl })
    const indexHtml = await response.text()
    assert(indexHtml.includes('/assets/') || indexHtml.includes('src="/src/main.ts"'), 'index.html 仍引用主应用入口脚本', { length: indexHtml.length })
    assert(!indexHtml.includes('v01-app'), 'index.html 未被 v01 预研页内容污染')
    report.multiPage = { indexUrl, indexStatus: response.status(), indexBytes: indexHtml.length, v01Url: url }

    assert(report.pageErrors.length === 0, 'pageerror = 0', report.pageErrors)
    assert(report.console.length === 0, '应用 console.error = 0', report.console)
    assert(report.httpErrors.length === 0, 'HTTP/资源错误 = 0', report.httpErrors)

    await screenshot(page, report, '08-final-zero.png', {
      note: '最终回到零位：V0.1 独立预研核验页完整视图（机械臂 + 覆盖层 + 控制 + 计算/场景核验表）',
    })
    report.final = { poseName: snapshot.poseName, jointsDeg: snapshot.jointsDeg, tcp: snapshot.fk.tcp.position, residuals: snapshot.residuals }
  })
} catch (error) {
  if (page && !page.isClosed()) {
    try {
      await screenshot(page, report, 'FAIL-v01-lab.png', { note: String(error?.message || error) })
    } catch {
      // 保留原始错误。
    }
  }
  throw error
} finally {
  if (serverHandle) {
    try {
      await serverHandle.stop()
    } catch (error) {
      report.notes.push(`停止脚本自启预览进程时出错：${String(error?.message || error)}`)
    }
  }
  await browser?.close().catch(() => {})
  await saveReport(report)
}

console.log(
  `V0.1 预研核验走查完成：${report.steps.filter((step) => step.ok).length}/${report.steps.length} 步，${report.assertions.length} 项断言，${report.screenshots.length} 张截图，ok=${report.ok}。`,
)
console.log(`JSON：${jsonPath}`)
console.log(`截图目录：${outDir}`)
