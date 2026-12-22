/**
 * V0.1-1 / V0.1-2 独立预研核验页入口（仅由 /v01.html 加载）。
 * 纯 TS + HTML/CSS，不引入 Vue，不改写主工作台；所有数据来自 createV01Lab 的真实场景读回。
 */
import '../../css/theme.css'
import './v01.css'
import { radToDeg } from '../domain/math'
import { AXIS_6R } from '../domain/robot'
import {
  V01_PRESETS,
  createV01Lab,
  type V01IndependenceReport,
  type V01Lab,
  type V01Snapshot,
} from './lab'

declare global {
  interface Window {
    __V01_LAB__?: V01Lab
  }
}

const TOL = 1e-9

function roundDeg(value: number): number {
  return Math.round(value * 1e9) / 1e9
}

function sci(value: number): string {
  return Number.isFinite(value) ? value.toExponential(2) : 'NaN'
}

function formatInputDeg(value: number): string {
  return String(Number(value.toFixed(3)))
}

function triple(values: readonly number[], digits = 4): string {
  return values.map((value) => value.toFixed(digits)).join(', ')
}

function quad(values: readonly number[], digits = 3): string {
  return values.map((value) => value.toFixed(digits)).join(', ')
}

function sameJoints(a: readonly number[], b: readonly number[], tolerance = 1e-6): boolean {
  return a.length === b.length && a.every((value, index) => Math.abs(value - (b[index] ?? Number.NaN)) < tolerance)
}

function residualCell(testId: string, values: { pos: number; ori: number; axis?: number }): string {
  const axis = values.axis ?? 0
  const pass = values.pos < TOL && values.ori < TOL && axis < TOL
  const lines = [
    `<span class="res-line${values.pos < TOL && values.ori < TOL ? '' : ' bad'}"><span class="lbl">p</span>${sci(values.pos)} <span class="lbl">o</span>${sci(values.ori)}</span>`,
  ]
  if (values.axis !== undefined) {
    lines.push(`<span class="res-line${axis < TOL ? '' : ' bad'}"><span class="lbl">a</span>${sci(axis)}</span>`)
  }
  return `<td class="res" data-testid="${testId}" data-pos="${values.pos}" data-ori="${values.ori}" data-axis="${axis}" data-pass="${pass}">${lines.join('')}</td>`
}

function renderTable(snapshot: V01Snapshot): string {
  const { fk, scene, residuals } = snapshot
  const rows: string[] = []

  rows.push(`<tr data-testid="verify-row-base">
    <td class="item"><b>基座</b><small>root · 原点</small></td>
    <td data-testid="verify-fk-base"><span class="lbl">p</span> ${triple([0, 0, 0], 4)}<br /><span class="lbl">q</span> ${quad([0, 0, 0, 1], 3)}</td>
    <td data-testid="verify-scene-base"><span class="lbl">p</span> ${triple(scene.base.position, 4)}<br /><span class="lbl">q</span> ${quad(scene.base.quaternion, 3)}<br /><span class="lbl">世界</span> (${triple(scene.base.worldPosition, 3)})</td>
    ${residualCell('verify-residual-base', { pos: residuals.basePosition, ori: residuals.baseOrientation })}
  </tr>`)

  snapshot.fk.joints.forEach((joint, index) => {
    const definition = AXIS_6R.joints[index]
    const sceneJoint = scene.joints[index]
    rows.push(`<tr data-testid="verify-row-joint-${index}">
      <td class="item"><b>${definition.id}</b><small>中心 · 轴</small></td>
      <td data-testid="verify-fk-joint-${index}"><span class="lbl">p</span> ${triple(joint.position, 4)}<br /><span class="lbl">a</span> ${triple(joint.axis, 5)}</td>
      <td data-testid="verify-scene-joint-${index}"><span class="lbl">p</span> ${triple(sceneJoint.position, 4)}<br /><span class="lbl">a</span> ${triple(sceneJoint.axis, 5)}</td>
      ${residualCell(`verify-residual-joint-${index}`, {
        pos: residuals.jointPositions[index],
        ori: residuals.jointOrientations[index],
        axis: residuals.jointAxes[index],
      })}
    </tr>`)
  })

  rows.push(`<tr data-testid="verify-row-tcp">
    <td class="item"><b>TCP</b><small>位置 · 姿态</small></td>
    <td data-testid="verify-fk-tcp"><span class="lbl">p</span> ${triple(fk.tcp.position, 4)}<br /><span class="lbl">q</span> ${quad(fk.tcp.quaternion, 3)}</td>
    <td data-testid="verify-scene-tcp"><span class="lbl">p</span> ${triple(scene.tcp.position, 4)}<br /><span class="lbl">q</span> ${quad(scene.tcp.quaternion, 3)}</td>
    ${residualCell('verify-residual-tcp', { pos: residuals.tcpPosition, ori: residuals.tcpOrientation })}
  </tr>`)

  rows.push(`<tr class="row-max" data-testid="verify-row-max">
    <td class="item"><b>最大残差</b><small>全项</small></td>
    <td><span class="lbl">阈值</span> &lt; 1e-9</td>
    <td><span class="lbl">单位</span> m / rad</td>
    ${residualCell('verify-residual-max', {
      pos: residuals.maxPosition,
      ori: residuals.maxOrientation,
      axis: residuals.maxAxis,
    })}
  </tr>`)

  return rows.join('\n')
}

function renderIndependence(report: V01IndependenceReport): string {
  const rows = report.joints
    .map((joint) => {
      const delta = `${joint.directionRad >= 0 ? '+' : ''}${joint.directionRad.toFixed(3)}`
      const rotationOk = joint.selfRotationChanged && joint.selfRotationMatchesCommand
      const changedDeltaPos = Math.max(
        joint.downstreamMaxPositionDelta,
        joint.tcpPositionChanged ? joint.tcpPositionDelta : 0,
      )
      const changedDeltaOri = Math.max(
        joint.downstreamMaxOrientationDelta,
        joint.tcpOrientationChanged ? joint.tcpOrientationDelta : 0,
      )
      const sceneOk = joint.sceneMatchesFk && joint.sceneUpstreamUnchanged && joint.sceneDownstreamChanged
      return `<div class="indep-row" data-testid="independence-joint-${joint.index}" data-index="${joint.index}" data-ok="${joint.ok}" data-self-rotation-changed="${joint.selfRotationChanged}" data-upstream-unchanged="${joint.upstreamUnchanged}" data-downstream-changed="${joint.downstreamChanged}" data-scene-upstream-unchanged="${joint.sceneUpstreamUnchanged}" data-scene-downstream-changed="${joint.sceneDownstreamChanged}" data-scene-consistent="${joint.sceneMatchesFk}" data-tcp-position-changed="${joint.tcpPositionChanged}" data-tcp-orientation-changed="${joint.tcpOrientationChanged}">
        <b>J${joint.index + 1}</b>
        <span class="delta">Δ ${delta} rad</span>
        <span class="flag${rotationOk ? '' : ' bad'}">自身旋转 ${joint.selfRotationDelta.toFixed(4)} rad</span>
        <span class="flag${joint.upstreamUnchanged ? '' : ' bad'}">上游 ${joint.upstreamCount} 个不变</span>
        <span class="flag${joint.downstreamChanged ? '' : ' bad'}">下游/TCP 随动 (Δp ${changedDeltaPos.toExponential(1)} · Δθ ${changedDeltaOri.toExponential(1)})</span>
        <span class="flag${sceneOk ? '' : ' bad'}">场景同步</span>
      </div>`
    })
    .join('')
  return `<div class="indep-summary" data-testid="independence-summary" data-ok="${report.ok}" data-passed="${report.passed}" data-total="${report.total}">${report.ok ? 'PASS' : 'FAIL'} · ${report.summary}</div><div class="indep-list">${rows}</div>`
}

const app = document.querySelector<HTMLDivElement>('#v01-app')
if (!app) throw new Error('找不到 #v01-app 根节点')

const presetButtons = V01_PRESETS.map(
  (preset) =>
    `<button type="button" class="btn" data-pose="${preset.name}" data-testid="pose-${preset.name}" aria-pressed="false" title="${preset.note}">${preset.label}</button>`,
).join('')

const jointRows = AXIS_6R.joints
  .map((joint, index) => {
    const min = roundDeg(radToDeg(joint.min))
    const max = roundDeg(radToDeg(joint.max))
    return `<div class="joint-row" data-testid="joint-row-${index}">
      <label class="joint-label" for="joint-input-${index}"><b>${joint.id}</b><span>${joint.label}</span></label>
      <input class="joint-range" id="joint-range-${index}" data-testid="joint-range-${index}" type="range" min="${min}" max="${max}" step="0.1" value="0" aria-label="${joint.id} ${joint.label} 滑块（deg）" />
      <input class="joint-number" id="joint-input-${index}" data-testid="joint-input-${index}" type="number" min="${min}" max="${max}" step="0.1" value="0" inputmode="decimal" autocomplete="off" aria-label="${joint.id} ${joint.label} 角度（deg）" />
      <output class="joint-readout" data-testid="joint-readout-${index}" for="joint-input-${index}">0.00°</output>
    </div>`
  })
  .join('\n')

app.innerHTML = `<div class="v01-shell">
  <header class="v01-header">
    <div class="brand">
      <span class="brand-mark" aria-hidden="true">SD</span>
      <div class="brand-text"><strong>SeekDelta</strong><span class="brand-sub">V0.1 技术预研 · 独立核验页</span></div>
    </div>
    <span class="header-divider" aria-hidden="true"></span>
    <div class="header-context"><b>AXIS-6R</b> · FK 计算坐标 × Three.js 渲染坐标一致性核验</div>
    <div class="header-right">
      <span class="tag tag-warn">独立预研页 · 非主工作台</span>
      <span class="ready-pill" data-testid="lab-ready" data-ready="false"><i></i><span>初始化…</span></span>
    </div>
  </header>
  <main class="v01-main">
    <section class="v01-stage-wrap" data-testid="stage" aria-label="AXIS-6R 三维预研核验场景">
      <canvas id="v01-canvas" data-testid="v01-canvas" aria-label="AXIS-6R WebGL2 三维场景：机械臂、基座坐标系、关节中心与轴、TCP 坐标系"></canvas>
      <div class="stage-hud stage-hud-top">
        <div class="hud-panel">
          <div class="hud-title">V0.1-1/2 · 真实场景图里的覆盖层</div>
          <ul class="legend-list">
            <li data-testid="legend-base"><span class="swatches"><i style="background: var(--v01-axis-x)"></i><i style="background: var(--v01-axis-y)"></i><i style="background: var(--v01-axis-z)"></i></span><span><b>基座坐标系</b> X / Y / Z 三轴<small>从基座原点出发</small></span></li>
            <li data-testid="legend-joints"><span class="swatch-joint"></span><span><b>关节中心 + 关节轴</b> J1–J6<small>小球 / 箭头 / 标签</small></span></li>
            <li data-testid="legend-tcp"><span class="swatch-tcp"></span><span><b>TCP 标记 + TCP 坐标系</b><small>tcpAnchor 世界姿态</small></span></li>
            <li data-testid="legend-model"><span class="swatches"><i style="background: var(--v01-line-strong)"></i></span><span><b>机械臂模型</b> createRobotRig(AXIS-6R)<small>与主工作台同源</small></span></li>
          </ul>
        </div>
      </div>
      <div class="pose-badge"><span>当前位形</span><b data-testid="pose-name" data-pose="zero">zero · 零位</b></div>
      <div class="stage-hud stage-hud-bottom">
        <div class="hud-readout"><span>TCP · 基座系 (m)</span><b data-testid="tcp-readout">—</b></div>
        <div class="hud-readout"><span>TCP 姿态 · 四元数 (x, y, z, w)</span><b data-testid="tcp-quaternion-readout">—</b></div>
        <div class="hud-readout"><span>最大残差 · p / θ / 轴 (m / rad)</span><b data-testid="max-residual-readout">—</b></div>
      </div>
    </section>
    <aside class="v01-panel" aria-label="位形控制与坐标核验">
      <section class="panel-section" aria-labelledby="sec-control">
        <div class="sec-head"><span class="sec-index">01</span><h2 id="sec-control">位形控制</h2><span class="sec-hint">六轴独立 · 界面 deg / 内核 rad</span></div>
        <div class="preset-row" data-testid="presets" role="group" aria-label="位形预设">${presetButtons}<button type="button" class="btn btn-reset" data-reset="true" data-testid="pose-reset" title="重置到零位">重置</button></div>
        <div class="joint-list" data-testid="joint-list">${jointRows}</div>
        <div class="status" data-testid="v01-status" data-state="ok" role="status" aria-live="polite">就绪</div>
      </section>
      <section class="panel-section" aria-labelledby="sec-verify">
        <div class="sec-head"><span class="sec-index">02</span><h2 id="sec-verify">计算值 vs 场景读回</h2><span class="sec-hint">阈值 &lt; 1e-9 m / rad</span></div>
        <div class="residual-chips">
          <div class="chip"><span>位置最大残差 (m)</span><strong data-testid="residual-max-position" data-pass="true">—</strong></div>
          <div class="chip"><span>姿态最大残差 (rad)</span><strong data-testid="residual-max-orientation" data-pass="true">—</strong></div>
          <div class="chip"><span>轴角最大残差 (rad)</span><strong data-testid="residual-max-axis" data-pass="true">—</strong></div>
        </div>
        <table class="verify-table" data-testid="verify-table" aria-label="FK 计算值与 Three.js 场景读回值对比">
          <colgroup><col class="col-item" /><col class="col-fk" /><col class="col-scene" /><col /></colgroup>
          <thead><tr><th>项目</th><th>FK 计算值 · 基座系</th><th>Three.js 场景读回 · 基座系</th><th>残差 m / rad</th></tr></thead>
          <tbody data-testid="verify-body"></tbody>
        </table>
        <p class="table-note">计算：<code>forwardKinematics(AXIS_6R, q)</code>（m / rad，基座系）。渲染：<code>createRobotRig</code> 真实对象读回——<code>rig.root / jointGroups / tcpAnchor</code> 的 <code>getWorldPosition / getWorldQuaternion</code>，世界坐标减基座世界原点后换算到基座系。关节姿态取旋转前父级世界姿态；关节轴 = 父级世界姿态 × 局部轴。</p>
      </section>
      <section class="panel-section" aria-labelledby="sec-indep">
        <div class="sec-head"><span class="sec-index">03</span><h2 id="sec-indep">六轴独立性核验</h2><button type="button" class="btn btn-ghost" data-testid="run-independence">运行（Δ +0.2 rad）</button></div>
        <div class="indep-result" data-testid="independence-result" data-ok="pending"><div class="indep-placeholder">尚未运行：点击右上按钮，或在控制台调用 <code>window.__V01_LAB__.measureJointIndependence()</code>。每个关节在当前位形上单独增量，恢复基线后输出上游/下游结论。</div></div>
      </section>
      <p class="footnote"><b>V0.1-1 / V0.1-2 技术预研核验页，不是主工作台。</b> 模型、限位、零位、工具偏置全部来自显式 <code>AXIS_6R</code> 配置；本页不修改主应用桌面坐标轴或产品界面。零位解析结果：TCP = (1.080, 0.340, 0.000) m，单位姿态；世界系 <code>+Y</code> 向上。基座平移映射：场景世界坐标 = (0.420, 0.000, −0.280) + 基座系坐标（m）。</p>
    </aside>
  </main>
</div>`

function byTestId<T extends HTMLElement>(testId: string): T {
  const element = document.querySelector<T>(`[data-testid="${testId}"]`)
  if (!element) throw new Error(`缺少 [data-testid="${testId}"]`)
  return element
}

const canvas = byTestId<HTMLCanvasElement>('v01-canvas')
const stage = byTestId<HTMLElement>('stage')
const presetRow = byTestId<HTMLElement>('presets')
const verifyBody = byTestId<HTMLTableSectionElement>('verify-body')
const statusNode = byTestId<HTMLElement>('v01-status')
const readyPill = byTestId<HTMLElement>('lab-ready')
const poseNameNode = byTestId<HTMLElement>('pose-name')
const independenceNode = byTestId<HTMLElement>('independence-result')
const tcpReadout = byTestId<HTMLElement>('tcp-readout')
const tcpQuaternionReadout = byTestId<HTMLElement>('tcp-quaternion-readout')
const maxResidualReadout = byTestId<HTMLElement>('max-residual-readout')
const residualPosition = byTestId<HTMLElement>('residual-max-position')
const residualOrientation = byTestId<HTMLElement>('residual-max-orientation')
const residualAxis = byTestId<HTMLElement>('residual-max-axis')
const runIndependenceButton = byTestId<HTMLButtonElement>('run-independence')

const lab: V01Lab = createV01Lab({ canvas, container: stage })
let lastIndependence: { baseJointsDeg: number[]; report: V01IndependenceReport } | null = null

function renderAll(snapshot: V01Snapshot, options: { preserveFocusedInput?: boolean } = {}): void {
  if (lastIndependence && !sameJoints(lastIndependence.baseJointsDeg, snapshot.jointsDeg)) {
    lastIndependence = null
  }

  document.documentElement.dataset.v01Ready = String(snapshot.ready)
  readyPill.dataset.ready = String(snapshot.ready)
  const readyText = readyPill.querySelector('span')
  if (readyText) readyText.textContent = snapshot.ready ? 'READY · WEBGL2' : '初始化…'

  poseNameNode.dataset.pose = snapshot.poseName
  poseNameNode.textContent = `${snapshot.poseName} · ${snapshot.poseLabel}`
  poseNameNode.title = snapshot.poseNote

  document.querySelectorAll<HTMLButtonElement>('[data-pose]').forEach((button) => {
    button.setAttribute('aria-pressed', String(button.dataset.pose === snapshot.poseName))
  })

  for (let index = 0; index < AXIS_6R.joints.length; index += 1) {
    const degrees = snapshot.jointsDeg[index] ?? 0
    const range = document.getElementById(`joint-range-${index}`) as HTMLInputElement | null
    const number = document.getElementById(`joint-input-${index}`) as HTMLInputElement | null
    const readout = byTestId<HTMLElement>(`joint-readout-${index}`)
    if (range) range.value = String(degrees)
    if (number && !(options.preserveFocusedInput && document.activeElement === number)) {
      number.value = formatInputDeg(degrees)
    }
    readout.textContent = `${degrees.toFixed(2)}°`
  }

  statusNode.dataset.state = snapshot.status.state
  statusNode.textContent = snapshot.status.message

  tcpReadout.textContent = `(${triple(snapshot.fk.tcp.position, 4)})`
  tcpQuaternionReadout.textContent = `(${snapshot.fk.tcp.quaternion.map((value) => value.toFixed(5)).join(', ')})`
  maxResidualReadout.textContent = `p ${sci(snapshot.residuals.maxPosition)} · o ${sci(snapshot.residuals.maxOrientation)} · a ${sci(snapshot.residuals.maxAxis)}`

  const chips: [HTMLElement, number, number][] = [
    [residualPosition, snapshot.residuals.maxPosition, TOL],
    [residualOrientation, snapshot.residuals.maxOrientation, TOL],
    [residualAxis, snapshot.residuals.maxAxis, TOL],
  ]
  for (const [node, value, threshold] of chips) {
    node.textContent = sci(value)
    node.dataset.pass = String(value < threshold)
  }

  verifyBody.innerHTML = renderTable(snapshot)

  if (lastIndependence) {
    independenceNode.dataset.ok = String(lastIndependence.report.ok)
    independenceNode.innerHTML = renderIndependence(lastIndependence.report)
  } else {
    independenceNode.dataset.ok = 'pending'
    independenceNode.innerHTML =
      '<div class="indep-placeholder">尚未运行：点击右上按钮，或在控制台调用 <code>window.__V01_LAB__.measureJointIndependence()</code>。每个关节在当前位形上单独增量，恢复基线后输出上游/下游结论。</div>'
  }
}

// ---- UI 交互（全部走真实 DOM 事件；不绕过页面直接改状态） --------------------

presetRow.addEventListener('click', (event) => {
  const target = event.target as HTMLElement | null
  const button = target?.closest<HTMLButtonElement>('button[data-pose], button[data-reset]')
  if (!button) return
  if (button.dataset.reset === 'true') {
    lab.reset()
    return
  }
  const pose = button.dataset.pose
  if (pose) lab.setPose(pose)
})

for (let index = 0; index < AXIS_6R.joints.length; index += 1) {
  const range = document.getElementById(`joint-range-${index}`) as HTMLInputElement | null
  const number = document.getElementById(`joint-input-${index}`) as HTMLInputElement | null
  if (range) {
    range.addEventListener('input', () => {
      const value = Number(range.value)
      if (Number.isFinite(value)) lab.setSingleJoint(index, value)
    })
  }
  if (number) {
    number.addEventListener('input', () => {
      const raw = number.value.trim()
      if (raw === '' || raw === '-' || raw === '.' || raw === '-.') return
      const value = Number(raw)
      if (Number.isFinite(value)) lab.setSingleJoint(index, value)
    })
    number.addEventListener('change', () => {
      const raw = number.value.trim()
      const value = raw === '' ? Number.NaN : Number(raw)
      if (Number.isFinite(value)) lab.setSingleJoint(index, value)
      // 失焦 / 回车后用模型中的真实状态回写输入框（超限时显示钳位后的值）。
      number.value = formatInputDeg(lab.getJointsDeg()[index] ?? 0)
    })
    number.addEventListener('keydown', (event) => {
      if (event.key === 'Enter') number.blur()
    })
  }
}

runIndependenceButton.addEventListener('click', () => {
  const report = lab.measureJointIndependence()
  lastIndependence = { baseJointsDeg: report.baseJointsDeg, report }
  renderAll(lab.getSnapshot())
})

lab.onChange = (snapshot) => renderAll(snapshot, { preserveFocusedInput: true })

lab.ready = true
window.__V01_LAB__ = lab
renderAll(lab.getSnapshot())
// 首帧渲染完成后再标记 READY（供浏览器走查等待真实绘制帧）。
const announceReady = (): void => {
  if (!lab.ready) return
  if (lab.getRendererInfo().frames > 0) {
    renderAll(lab.getSnapshot())
    return
  }
  requestAnimationFrame(announceReady)
}
requestAnimationFrame(announceReady)
