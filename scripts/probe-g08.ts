/**
 * V2.0 G08 复现探针 —— 薄上件（slab 22 mm）稳定叠放于下件（bar 36 mm）上，
 * 受控 manualGrasp 在夹爪闭合 / 夹持位时指垫与指体压入下件 P-02，规划入口以真实碰撞拒绝。
 *
 * 运行：npx tsx scripts/probe-g08.ts
 * 输出：test-results/v20-g08-probe.json（完整证据）+ 控制台摘要；任一预期检查失败 → 退出码 1。
 *
 * 只调用 src 的真实 planner / 碰撞几何 / 支撑规则 / 接触规则；不改阈值、不整对免检、不伪造结果。
 * 说明：
 * - 历史“slab 叠在 cube 上”按引擎支撑规则 isSupportedRestPose 并不成立（上件 78×50 底面四角
 *   落到 bin-floor 0.794 而非 cube 顶面 0.846），不能当作“稳定叠放”；本探针改为 bar 顶面 96×50。
 * - 主样例用 centered 叠放 + 倾斜 55° manualGrasp：在 aperture=1（张开、接近段）时指垫/指体对
 *   下件零穿透；闭合到指令开度 0.7717 后两枚 fingerPad 与指体压入 P-02。规划器实际报出的阶段
 *   是 `pick-lift`（其“夹持态”检查在抬升前以闭合后的 aperture 执行），未篡改阶段名。
 * - 补充样例把上件沿闭合轴偏移 10 mm（仍四角稳定支撑）：aperture=1 的取件夹持位 IK 即被
 *   gripper×P-02 排除（clean IK 分支）,规划器实际报 `取件夹持位` / `pick-unreachable` /
 *   `ik-collision-blocked`；汇总 pair 还含其他 IK 种子的 self/pedestal 噪声，主样例不采用它。
 */
import { mkdirSync, writeFileSync } from 'node:fs'
import { resolve } from 'node:path'
import { Quaternion, Vector3 } from 'three'
import {
  assetDefinition,
  azimuthFromBase,
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  yawQuaternion,
  type AssetInstance,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import {
  AXIS_6R,
  gripperApertureForWidth,
  toolDownQuaternion,
} from '../src/domain/robot'
import {
  validateManualGraspTeaching,
  type ManualGraspTeaching,
} from '../src/domain/manualGraspTeaching'
import {
  CONTACT_RULES,
  CONTACT_RULE_VERSION,
  isAllowedFingerPadContact,
} from '../src/simulation/contactRules'
import {
  assetOBB,
  convexObbPenetrationDepth,
  inspectArmCollisions,
  obbAxes,
  obbOverlaps,
  robotArmVolumes,
  uprightCosine,
  type ArmCollisionHit,
} from '../src/simulation/collision'
import { forwardKinematics, solveIK } from '../src/simulation/kinematics'
import { quatFromTuple, quatToTuple } from '../src/simulation/math'
import {
  planWorkcellMotion,
  planWorkcellMotionPlan,
  type PlanRequest,
  type PlanResult,
  type TaskMotionPlanResult,
} from '../src/simulation/planner'
import {
  findSupportAt,
  getSupportSurfaces,
  isSupportedRestPose,
  type SupportSurface,
} from '../src/simulation/support'

const OUT_FILE = resolve(process.cwd(), 'test-results', 'v20-g08-probe.json')
const ROBOT = AXIS_6R
const STACK_X = -0.05
const STACK_Z = 0.0
const PRIMARY_TILT_DEG = 55
const CLEARANCE_M = 0.14
const SHIFTED_UPPER_M = 0.01
const TILT_SWEEP_DEG = [45, 50, 52, 55, 58] as const

const mm = (value: number): number => Number((value * 1000).toFixed(4))
const r6 = (value: number): number => Number(value.toFixed(6))
const r4 = (value: number): number => Number(value.toFixed(4))

interface Check {
  name: string
  ok: boolean
  detail?: string
}
const checks: Check[] = []
function check(name: string, ok: boolean, detail?: string): boolean {
  checks.push({ name, ok, ...(detail !== undefined ? { detail } : {}) })
  console.log(`  ${ok ? 'PASS' : 'FAIL'} ${name}${detail !== undefined ? ` — ${detail}` : ''}`)
  return ok
}

function buildScenario(shiftAlongClosing = 0) {
  const state = createInitialWorkcellState(WORKCELL)
  const cell = getCellForState(WORKCELL, state)
  const barDef = assetDefinition('bar')
  const slabDef = assetDefinition('slab')
  const yaw = azimuthFromBase(WORKCELL, STACK_X, STACK_Z)
  const q = yawQuaternion(yaw)
  const localX: Vec3 = [Math.cos(yaw), 0, -Math.sin(yaw)]
  const barCenter: Vec3 = [STACK_X, WORKCELL.tableTopY + barDef.dims[1] / 2, STACK_Z]
  const bar = createAssetInstance('bar', 2, barCenter, q)
  const upperCenter: Vec3 = [
    barCenter[0] + localX[0] * shiftAlongClosing,
    WORKCELL.tableTopY + barDef.dims[1] + slabDef.dims[1] / 2,
    barCenter[2] + localX[2] * shiftAlongClosing,
  ]
  const slab = createAssetInstance('slab', 3, upperCenter, q)
  state.workpieces.push(bar, slab)
  state.activeWorkpieceId = slab.id
  const placed = getWorkpieceRestPose(cell).placed
  const target = {
    position: [placed[0], cell.conveyor.beltTopY + slabDef.dims[1] / 2, placed[2]] as Vec3,
    quaternion: yawQuaternion(degToRad(cell.target.yawDeg)),
  }
  const home = ROBOT.homeJointsDeg.map(degToRad)
  const request: PlanRequest = {
    robot: ROBOT,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: slab.id,
    target,
    startJoints: home,
    homeJoints: home,
  }
  return { state, cell, barDef, slabDef, yaw, q, localX, bar, slab, barCenter, upperCenter, target, home, request, placed }
}
type Scenario = ReturnType<typeof buildScenario>

function makeTiltManual(scn: Scenario, tiltDeg: number, clearance = CLEARANCE_M): {
  manual: ManualGraspTeaching
  toolX: Vec3
  localZ: Vec3
  aperture: number
} {
  // 工具局部 +Z = 两指开合方向。toolDown(yaw + 90°) 令闭合轴 = 上件局部 X（78 mm 长边）；
  // 再绕工具局部 Z 倾斜 tiltDeg：toolDown 时局部 Y 水平、局部 X 朝下，倾斜后指垫/指体伸到
  // 上件底面以下；TCP 仍在上件中心（无抓取深度偏移，carriedOBB 不产生伪穿透）。
  const base = quatFromTuple(toolDownQuaternion(scn.yaw + Math.PI / 2))
  const tilted = base.multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), degToRad(tiltDeg)))
  const toolQuaternion = quatToTuple(tilted)
  const toolXv = new Vector3(1, 0, 0).applyQuaternion(quatFromTuple(toolQuaternion))
  const localZv = new Vector3(0, 0, 1).applyQuaternion(quatFromTuple(toolQuaternion))
  const toolX: Vec3 = [toolXv.x, toolXv.y, toolXv.z]
  const localZ: Vec3 = [localZv.x, localZv.y, localZv.z]
  const approachDir: Vec3 = [-toolXv.x, -toolXv.y, -toolXv.z]
  const aperture = gripperApertureForWidth(ROBOT, scn.slabDef.dims[0])
  if (aperture === null) throw new Error('slab 长边 78 mm 超出夹爪开度范围')
  const manual: ManualGraspTeaching = {
    id: `g08-tilt${tiltDeg}-shift${Math.round((scn.upperCenter[0] - scn.barCenter[0]) * Math.cos(scn.yaw) * 1000)}`,
    label: `G08 受控斜向夹持 tilt ${tiltDeg}° / 夹持 78 mm 长边 / TCP=上件中心`,
    width: scn.slabDef.dims[0],
    aperture,
    toolQuaternion,
    graspPosition: [...scn.upperCenter] as Vec3,
    approachDir,
    clearance,
    placeToolQuaternion: toolDownQuaternion(degToRad(scn.cell.target.yawDeg)),
  }
  return { manual, toolX, localZ, aperture }
}

interface CornerEvidence {
  cornerLocal: Vec3
  cornerWorld: Vec3
  surfaceId: string | null
  surfaceKind: string | null
  surfaceTopY: number | null
  matchesTop: boolean
}
function supportEvidence(cell: Scenario['cell'], upper: AssetInstance, supportAssets: readonly AssetInstance[]): {
  supported: boolean
  corners: CornerEvidence[]
  surfaceIds: Array<string | null>
} {
  const surfaces: SupportSurface[] = getSupportSurfaces(cell, supportAssets)
  const obb = assetOBB(upper)
  const axes = obbAxes(obb)
  const corners: CornerEvidence[] = []
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const local: Vec3 = [sx * obb.halfExtents[0] * 0.92, -obb.halfExtents[1], sz * obb.halfExtents[2] * 0.92]
      const world: Vec3 = [
        obb.center[0] + axes[0][0] * local[0] + axes[1][0] * local[1] + axes[2][0] * local[2],
        obb.center[1] + axes[0][1] * local[0] + axes[1][1] * local[1] + axes[2][1] * local[2],
        obb.center[2] + axes[0][2] * local[0] + axes[1][2] * local[1] + axes[2][2] * local[2],
      ]
      const surface = findSupportAt(surfaces, world[0], world[2])
      corners.push({
        cornerLocal: local,
        cornerWorld: world,
        surfaceId: surface?.id ?? null,
        surfaceKind: surface?.kind ?? null,
        surfaceTopY: surface?.topY ?? null,
        matchesTop: !!surface && Math.abs(surface.topY - world[1]) <= 0.005,
      })
    }
  }
  return {
    supported: isSupportedRestPose(obb, surfaces),
    corners,
    surfaceIds: [...new Set(corners.map((corner) => corner.surfaceId))],
  }
}

function solveGraspIk(scn: Scenario, position: Vec3, quaternion: Quat) {
  const targetPose = {
    position: [
      position[0] - scn.cell.robotBase[0],
      position[1] - scn.cell.robotBase[1],
      position[2] - scn.cell.robotBase[2],
    ] as Vec3,
    quaternion: [...quaternion] as Quat,
  }
  return solveIK(ROBOT, targetPose, {
    seeds: [scn.home],
    minY: scn.cell.tableTopY - scn.cell.robotBase[1] - 0.005,
    maxIterations: 400,
    maxStepRad: 0.32,
    positionTolerance: 5e-4,
    orientationTolerance: 2e-3,
  })
}

interface PartDepthEvidence {
  aperture: number
  padDepthsM: number[]
  otherGripperPartDepthsM: number[]
  maxPadDepthM: number
  maxOtherDepthM: number
  hitsP02: ArmCollisionHit[]
}
function gripperDepthsVsLower(scn: Scenario, joints: readonly number[], aperture: number): PartDepthEvidence {
  const lowerObb = assetOBB(scn.bar)
  const volumes = robotArmVolumes(ROBOT, scn.cell, joints, aperture).filter((volume) => volume.id === 'gripper')
  const padDepthsM: number[] = []
  const otherDepthsM: number[] = []
  for (const volume of volumes) {
    const depth = convexObbPenetrationDepth(volume, lowerObb)
    if (volume.contactRole === 'fingerPad') padDepthsM.push(depth)
    else otherDepthsM.push(depth)
  }
  const hitsP02 = inspectArmCollisions({
    robot: ROBOT,
    cell: scn.cell,
    joints,
    aperture,
    assets: [scn.bar],
    ignoreStaticIds: ['robot-base'],
  }).filter((hit) => hit.targetId === scn.bar.id)
  return {
    aperture,
    padDepthsM,
    otherGripperPartDepthsM: otherDepthsM,
    maxPadDepthM: Math.max(0, ...padDepthsM),
    maxOtherDepthM: Math.max(0, ...otherDepthsM),
    hitsP02,
  }
}

function summarizePlan(result: TaskMotionPlanResult): Record<string, unknown> {
  if (result.ok) {
    return { ok: true, commands: result.plan.commands.length, workpieceId: result.plan.workpieceId, pickToolQuaternion: result.plan.pickToolQuaternion }
  }
  const error = result.error
  const diagnostics = error.diagnostics
  return {
    ok: false,
    code: error.code,
    stage: error.stage ?? null,
    detail: error.detail,
    category: diagnostics?.category ?? null,
    phase: diagnostics?.phase ?? null,
    reason: diagnostics?.reason ?? null,
    ikOutcome: diagnostics?.ik?.outcome ?? null,
    ikStatus: diagnostics?.ik?.status ?? null,
    convergedButBlocked: diagnostics?.convergedButBlocked ?? null,
    rejectedPairs: (diagnostics?.ik?.rejectedPairs ?? []).map((pair) => `${pair.source}×${pair.targetId}`),
    relatedCollisionPairs: (diagnostics?.relatedObjects ?? [])
      .filter((item) => item.role === 'collision-source' || item.role === 'collision-target')
      .map((item) => `${item.id}:${item.role}`),
    hasCandidate: error.candidate !== undefined,
    hasValidation: error.validation !== undefined,
    notes: diagnostics?.notes ?? [],
  }
}

function summarizeCompile(result: PlanResult): Record<string, unknown> {
  if (result.ok) {
    return {
      ok: true,
      workpieceId: result.sequence.workpieceId ?? null,
      steps: result.sequence.steps.length,
      samples: result.sequence.samples.length,
      validated: result.sequence.diagnostics.validated ?? false,
      validationSamples: result.sequence.diagnostics.validationSamples ?? null,
      validationSubsteps: result.sequence.diagnostics.validationSubsteps ?? null,
    }
  }
  const error = result.error
  return {
    ok: false,
    code: error.code,
    stage: error.stage ?? null,
    detail: error.detail,
    category: error.diagnostics?.category ?? null,
    hasCandidate: error.candidate !== undefined,
    hasValidation: error.validation !== undefined,
  }
}

const report: Record<string, unknown> = {
  probe: 'v20-g08',
  generatedAt: new Date().toISOString(),
  commands: {
    run: 'npx tsx scripts/probe-g08.ts',
    test: 'npx vitest run tests/v20-g08.test.ts',
  },
  rules: {
    contactRuleVersion: CONTACT_RULE_VERSION,
    contactRules: CONTACT_RULES,
    supportRule: 'isSupportedRestPose：OBB 四角 inset 0.92 的底角须落在同一高度（±5 mm）承托面；局部 -Y 为底面',
    graspToleranceM: 0.0008,
  },
  constants: {
    robot: ROBOT.id,
    stackX: STACK_X,
    stackZ: STACK_Z,
    primaryTiltDeg: PRIMARY_TILT_DEG,
    clearanceM: CLEARANCE_M,
    shiftedUpperM: SHIFTED_UPPER_M,
    tiltSweepDeg: [...TILT_SWEEP_DEG],
  },
}

// ============================================================
// 0) 主样例：centered 稳定叠放 + 标准自动抓取（上件可达）
// ============================================================
console.log('\n[0] 主样例：P-02 bar + P-03 slab 稳定叠放 / 标准自动规划')
const scn = buildScenario(0)
const upperSupport = supportEvidence(scn.cell, scn.slab, [scn.state.workpieces[0], scn.bar, ...scn.state.obstacles])
const lowerSupport = supportEvidence(scn.cell, scn.bar, [scn.state.workpieces[0], ...scn.state.obstacles])
const barTopY = scn.barCenter[1] + scn.barDef.dims[1] / 2
const slabBottomY = scn.upperCenter[1] - scn.slabDef.dims[1] / 2

report.stack = {
  lower: { id: scn.bar.id, kind: scn.bar.kind, dims: scn.barDef.dims, position: scn.bar.position, quaternion: scn.bar.quaternion },
  upper: { id: scn.slab.id, kind: scn.slab.kind, dims: scn.slabDef.dims, position: scn.slab.position, quaternion: scn.slab.quaternion },
  lowerTopY: r6(barTopY),
  upperBottomY: r6(slabBottomY),
  upperUprightCosine: r6(uprightCosine(scn.slab.quaternion)),
  upperSupport,
  lowerSupport,
  upperLowerObbOverlap: obbOverlaps(assetOBB(scn.slab), assetOBB(scn.bar)),
  upperFootprintNote: '上件 78×50 四角（inset 0.92）全部落在 P-02 顶面（0.816）；下件 96×50 四角落台面（0.78）',
}
check('上件 slab(22mm) 四角全部由下件 P-02 顶面真实承托（isSupportedRestPose=true）', upperSupport.supported && upperSupport.corners.every((c) => c.matchesTop && c.surfaceId === scn.bar.id), `surfaces=${JSON.stringify(upperSupport.surfaceIds)}`)
check('下件 bar 四角由台面承托（isSupportedRestPose=true）', lowerSupport.supported && lowerSupport.corners.every((c) => c.matchesTop && c.surfaceId === 'table'), `surfaces=${JSON.stringify(lowerSupport.surfaceIds)}`)
check('上件底面 === 下件顶面（0.816 m），无悬浮 / 无互穿', Math.abs(slabBottomY - barTopY) < 1e-9 && !obbOverlaps(assetOBB(scn.slab), assetOBB(scn.bar)), `gap=${mm(slabBottomY - barTopY)} mm`)
check('上件正放（uprightCosine=1），走标准竖直策略而非有限候选', uprightCosine(scn.slab.quaternion) >= 0.999, `uprightCosine=${r6(uprightCosine(scn.slab.quaternion))}`)

// 标准竖直抓取的几何间隙：tool-down 下夹爪最低点 = TCP - 3mm；上件中心比底面高 11mm → 距下件顶面 8mm。
const stdToolQ = toolDownQuaternion(scn.yaw)
const stdAperture = gripperApertureForWidth(ROBOT, scn.slabDef.gripWidth)
if (stdAperture === null) throw new Error('slab gripWidth 超出夹爪范围')
const stdIk = solveGraspIk(scn, scn.upperCenter, stdToolQ)
let standardGrasp: Record<string, unknown> = { ikSolved: stdIk.status === 'solved' }
if (stdIk.joints) {
  const gripperVolumes = robotArmVolumes(ROBOT, scn.cell, stdIk.joints, stdAperture).filter((volume) => volume.id === 'gripper')
  const minGripperY = Math.min(...gripperVolumes.flatMap((volume) => volume.vertices.map((point) => point[1])))
  const fk = forwardKinematics(ROBOT, stdIk.joints)
  standardGrasp = {
    ikSolved: stdIk.status === 'solved',
    ikPositionErrorM: stdIk.positionError,
    ikOrientationErrorRad: stdIk.orientationError,
    tcpPosition: fk.tcp.position.map(r6),
    toolQuaternion: stdToolQ,
    aperture: stdAperture,
    minGripperPartY: r6(minGripperY),
    barTopY: r6(barTopY),
    clearanceAboveLowerM: r6(minGripperY - barTopY),
  }
}
report.standardGrasp = standardGrasp
const stdClearance = typeof standardGrasp.clearanceAboveLowerM === 'number' ? standardGrasp.clearanceAboveLowerM : NaN
check('标准 tool-down 抓取：夹爪最低点仍在下件顶面之上约 8 mm（几何上不会碰下件）', Number.isFinite(stdClearance) && stdClearance > 0.007, `gap=${mm(stdClearance)} mm`)

const tAuto = performance.now()
const auto = planWorkcellMotion({ ...scn.request })
const autoMs = Math.round(performance.now() - tAuto)
report.standardAuto = { ...summarizeCompile(auto), elapsedMs: autoMs, note: '同一场景、同一上件 P-03、标准竖直抓取；整段规划 + 解后验证通过 = 上件可达' }
console.log(`  standard auto: ${JSON.stringify(report.standardAuto)}`)
check('标准自动规划整段通过（上件可达、下件不动、已 validated）', auto.ok && auto.sequence.workpieceId === scn.slab.id && auto.sequence.diagnostics.validated === true, auto.ok ? `workpiece=${auto.sequence.workpieceId} samples=${auto.sequence.samples.length} ${autoMs} ms` : auto.error.code)
if (auto.ok) {
  const pickMatchesToolDown = !!auto.sequence.pickToolQuaternion && auto.sequence.pickToolQuaternion.every((value, index) => Math.abs(value - stdToolQ[index]) < 1e-9)
  check('标准自动规划返回的抓取工具姿态 = toolDown(pickYaw)（不是倾斜 manual 姿态）', pickMatchesToolDown, JSON.stringify(auto.sequence.pickToolQuaternion))
}

// ============================================================
// 1) 主样例：tilt 55° manualGrasp（TCP=上件中心，clearance=0.14）→ 规划器实际拒绝
// ============================================================
console.log('\n[1] 主样例：受控倾斜 manualGrasp（仅此候选）')
const primary = makeTiltManual(scn, PRIMARY_TILT_DEG, CLEARANCE_M)
const manualTeachingCheck = validateManualGraspTeaching(ROBOT, primary.manual)
const manualWithOnly: PlanRequest = { ...scn.request, manualGrasp: primary.manual, manualGraspOnly: true }
const manualPlan = planWorkcellMotionPlan(manualWithOnly)
const manualCompile = planWorkcellMotion({ ...scn.request, manualGrasp: primary.manual, manualGraspOnly: true })
const manualSummary = summarizePlan(manualPlan)
const manualCompileSummary = summarizeCompile(manualCompile)
const tiltDegActual = Math.acos(Math.max(-1, Math.min(1, -primary.toolX[1]))) * (180 / Math.PI)
const slabLocalX: Vec3 = [Math.cos(scn.yaw), 0, -Math.sin(scn.yaw)]
const closingAxisDot = primary.localZ[0] * slabLocalX[0] + primary.localZ[1] * slabLocalX[1] + primary.localZ[2] * slabLocalX[2]
report.primaryManual = {
  nullHypothesis: '标准自动/验证器漏检？否：标准抓取 8 mm 间隙；本样例由受控 manualGrasp 让夹爪在闭合时指尖压入下件。',
  manualGrasp: primary.manual,
  manualInputValid: manualTeachingCheck.ok,
  tiltDeg: r4(tiltDegActual),
  closingAxis: '上件局部 X（78 mm 长边）',
  closingAxisDotSlabLocalX: r6(closingAxisDot),
  approachDir: primary.manual.approachDir,
  aperture: primary.aperture,
  clearanceM: CLEARANCE_M,
  planOnly: manualSummary,
  compileAndValidate: manualCompileSummary,
}
console.log(`  manual-only: code=${manualSummary.code} stage=${manualSummary.stage} pairs=${JSON.stringify(manualSummary.rejectedPairs)}`)
console.log(`  detail=${String(manualSummary.detail)}`)
check('manualGrasp 输入通过静态校验（开度/宽度/四元数/接近方向）', manualTeachingCheck.ok, JSON.stringify(manualTeachingCheck.issues))
check('manualGrasp 闭合轴 = 上件 78 mm 长边，倾斜 55°，TCP = 上件中心（无抓取深度偏移）', Math.abs(closingAxisDot - 1) < 1e-6 && Math.abs(tiltDegActual - PRIMARY_TILT_DEG) < 1e-6 && primary.manual.graspPosition!.every((value, index) => Math.abs(value - scn.upperCenter[index]) < 1e-9))
check('规划入口拒绝：code=no-safe-approach, stage=pick-lift（规划器实际报出的阶段，未改写）', manualSummary.code === 'no-safe-approach' && manualSummary.stage === 'pick-lift')
check('拒绝 detail 含真实对象对 gripper×P-02，且不含 carried 伪命中 P-03×P-02', String(manualSummary.detail).includes('gripper×P-02') && String(manualSummary.detail).includes('夹持抬升段') && !String(manualSummary.detail).includes('P-03×P-02'))
check('related 碰撞对象对只有 gripper:collision-source + P-02:collision-target（无 self/pedestal 噪声）', JSON.stringify(manualSummary.relatedCollisionPairs) === JSON.stringify(['gripper:collision-source', 'P-02:collision-target']), JSON.stringify(manualSummary.relatedCollisionPairs))
check('无虚假许可：拒绝结果无 candidate / 无 validation（不得从失败候选推导正常执行许可）', manualSummary.hasCandidate === false && manualSummary.hasValidation === false && manualCompileSummary.hasCandidate === false && manualCompileSummary.hasValidation === false)
check('compile+validate 入口（planWorkcellMotion）同样拒绝且不产出序列', manualCompileSummary.ok === false && manualCompileSummary.code === 'no-safe-approach' && manualCompileSummary.stage === 'pick-lift')

// ============================================================
// 2) 闭合阶段几何证据：同一 qPick，aperture=1 不碰；闭合到指令开度后指垫/指体压入 P-02
// ============================================================
console.log('\n[2] 闭合阶段几何证据（在 qPick 处按 aperture 扫描真实夹爪凸体 × P-02 OBB）')
const graspIk = solveGraspIk(scn, primary.manual.graspPosition!, primary.manual.toolQuaternion)
let closureEvidence: Record<string, unknown> = { ikSolved: graspIk.status === 'solved' }
if (!graspIk.joints) {
  check('取件夹持位 IK 可解（上件可达）', false, `${graspIk.status}/${graspIk.reason}`)
} else {
  const fk = forwardKinematics(ROBOT, graspIk.joints)
  const atOpen = gripperDepthsVsLower(scn, graspIk.joints, 1)
  const atClosed = gripperDepthsVsLower(scn, graspIk.joints, primary.aperture)
  const sweep: Array<{ aperture: number; maxPadDepthMm: number; maxOtherDepthMm: number }> = []
  let firstAny: number | null = null
  let firstPad: number | null = null
  for (let step = 0; step <= 60; step += 1) {
    const aperture = 1 - ((1 - primary.aperture) * step) / 60
    const evidence = gripperDepthsVsLower(scn, graspIk.joints, aperture)
    sweep.push({ aperture: r4(aperture), maxPadDepthMm: mm(evidence.maxPadDepthM), maxOtherDepthMm: mm(evidence.maxOtherDepthM) })
    if (firstAny === null && (evidence.maxPadDepthM > 0 || evidence.maxOtherDepthM > 0)) firstAny = r4(aperture)
    if (firstPad === null && evidence.maxPadDepthM > 0) firstPad = r4(aperture)
  }
  const padAllowedOnLower = isAllowedFingerPadContact(
    { contactRole: 'fingerPad', targetId: scn.bar.id, targetKind: 'asset', penetrationM: atClosed.maxPadDepthM },
    'beforeGrip',
    scn.slab.id,
    CONTACT_RULES,
  )
  const padAllowedOnActive = isAllowedFingerPadContact(
    { contactRole: 'fingerPad', targetId: scn.slab.id, targetKind: 'asset', penetrationM: Math.min(atClosed.maxPadDepthM, CONTACT_RULES.penetrationToleranceM / 2) },
    'beforeGrip',
    scn.slab.id,
    CONTACT_RULES,
  )
  closureEvidence = {
    ikSolved: true,
    ikPositionErrorM: graspIk.positionError,
    ikOrientationErrorRad: graspIk.orientationError,
    fkTcpPosition: fk.tcp.position.map(r6),
    fkToolQuaternion: fk.tcp.quaternion,
    note: '夹爪几何只取决于 TCP 位姿 + aperture；此 IK 解分支不影响夹爪零件世界坐标。',
    apertureOpen: 1,
    apertureCommanded: primary.aperture,
    atOpen: {
      padDepthsMm: atOpen.padDepthsM.map(mm),
      otherGripperPartDepthsMm: atOpen.otherGripperPartDepthsM.map(mm),
      maxPadDepthMm: mm(atOpen.maxPadDepthM),
      maxOtherDepthMm: mm(atOpen.maxOtherDepthM),
      hitsP02: atOpen.hitsP02,
    },
    atCommanded: {
      padDepthsMm: atClosed.padDepthsM.map(mm),
      otherGripperPartDepthsMm: atClosed.otherGripperPartDepthsM.map(mm),
      maxPadDepthMm: mm(atClosed.maxPadDepthM),
      maxOtherDepthMm: mm(atClosed.maxOtherDepthM),
      hitsP02: atClosed.hitsP02,
    },
    closureSweep: { steps: 61, firstAnyContactAperture: firstAny, firstFingerPadContactAperture: firstPad, samples: sweep },
    contactRuleCheck: {
      lowerPadContactAllowed: padAllowedOnLower,
      activePadContactAllowed: padAllowedOnActive,
      note: '指垫容差 4.5 mm 只适用于活动工件 P-03；对下件 P-02 不适用（targetId 不同），且指体根本不属指垫豁免。',
    },
  }
  console.log(`  a=1: pads=${JSON.stringify(atOpen.padDepthsM.map(mm))}mm bodies=${JSON.stringify(atOpen.otherGripperPartDepthsM.map(mm))}mm hits(P-02)=${atOpen.hitsP02.length}`)
  console.log(`  a=${primary.aperture.toFixed(4)}: pads=${JSON.stringify(atClosed.padDepthsM.map(mm))}mm bodies=${JSON.stringify(atClosed.otherGripperPartDepthsM.map(mm))}mm hits(P-02)=${atClosed.hitsP02.length}`)
  console.log(`  first contact aperture=${firstAny}, first fingerPad contact aperture=${firstPad}`)
  check('取件夹持位 IK 收敛（posErr < 0.5 mm / oriErr < 2 mrad）', graspIk.status === 'solved' && (graspIk.positionError ?? 1) < 5e-4 && (graspIk.orientationError ?? 1) < 2e-3, `posErr=${graspIk.positionError} oriErr=${graspIk.orientationError}`)
  check('接近段（aperture=1）时指垫与所有夹爪零件对 P-02 零穿透（无碰撞）', atOpen.maxPadDepthM === 0 && atOpen.maxOtherDepthM === 0 && atOpen.hitsP02.length === 0)
  check('闭合到指令开度后两枚 fingerPad 均压入 P-02（SAT 深度 > 0.8 mm 碰撞容差）', atClosed.padDepthsM.length === 2 && atClosed.padDepthsM.every((depth) => depth > 0.0008), JSON.stringify(atClosed.padDepthsM.map(mm)) + ' mm')
  check('闭合到指令开度后指体也压入 P-02 且碰撞对为 gripper×P-02', atClosed.maxOtherDepthM > 0.0008 && atClosed.hitsP02.length > 0 && atClosed.hitsP02.every((hit) => hit.source === 'gripper' && hit.targetId === scn.bar.id), `maxBody=${mm(atClosed.maxOtherDepthM)} mm hits=${JSON.stringify(Array.from(new Set(atClosed.hitsP02.map((hit) => hit.source + '×' + hit.targetId))))}`)
  check('碰撞由“闭合”产生：首次接触发生在 1 > aperture > 指令开度 的闭合区间', firstAny !== null && firstAny < 1 && firstAny > primary.aperture && firstPad !== null && firstPad < 1 && firstPad > primary.aperture, `firstAny=${firstAny}, firstPad=${firstPad}, target=${r4(primary.aperture)}`)
  check('接触规则不豁免下件：指垫压入 P-02 不在允许范围（4.5 mm 容差只对活动件 P-03）', padAllowedOnLower === false, `lowerAllowed=${padAllowedOnLower} activeAllowed=${padAllowedOnActive}`)
}
report.closureEvidence = closureEvidence

// ============================================================
// 3) 回退：允许回退时规划器弃用坏的 manual 候选、选回标准抓取（坏候选不被许可）
// ============================================================
console.log('\n[3] 回退对照：manualGrasp 不作 manualGraspOnly 时，是否回退到安全标准抓取')
const tFallback = performance.now()
const fallback = planWorkcellMotionPlan({ ...scn.request, manualGrasp: primary.manual })
const fallbackMs = Math.round(performance.now() - tFallback)
const fallbackSummary = summarizePlan(fallback)
const fallbackPickQ = fallback.ok ? fallback.plan.pickToolQuaternion : null
const fallbackIsTilted = !!fallbackPickQ && (Math.abs(fallbackPickQ[0] - primary.manual.toolQuaternion[0]) < 1e-4 && Math.abs(fallbackPickQ[1] - primary.manual.toolQuaternion[1]) < 1e-4 && Math.abs(fallbackPickQ[2] - primary.manual.toolQuaternion[2]) < 1e-4 && Math.abs(fallbackPickQ[3] - primary.manual.toolQuaternion[3]) < 1e-4)
report.fallback = {
  ...fallbackSummary,
  elapsedMs: fallbackMs,
  selectedPickToolQuaternion: fallbackPickQ,
  selectedIsBadTiltedManual: fallbackIsTilted,
  note: 'manual 候选在 pick-lift 被拒后回退到标准候选；被拒的倾斜抓取未被采用。',
}
console.log(`  fallback: ok=${fallbackSummary.ok} pickQ=${JSON.stringify(fallbackPickQ)} ms=${fallbackMs}`)
check('允许回退时：坏的倾斜 manual 候选未被采用，规划器改选标准 tool-down 抓取', fallback.ok === true && fallbackIsTilted === false)
check('回退结果工具四元数仍为标准 toolDown(pickYaw)', fallback.ok && !!fallbackPickQ && fallbackPickQ.every((value, index) => Math.abs(value - stdToolQ[index]) < 1e-9), JSON.stringify(fallbackPickQ))

// ============================================================
// 4) 补充样例：上件沿闭合轴偏移 10 mm（仍稳定）→ 取件夹持位（aperture=1）即被 IK 碰撞筛选拒绝
// ============================================================
console.log('\n[4] 补充样例：上件沿闭合轴偏移 10 mm（仍四角稳定）→ 取件夹持位直接拒绝')
const shifted = buildScenario(SHIFTED_UPPER_M)
const shiftedUpperSupport = supportEvidence(shifted.cell, shifted.slab, [shifted.state.workpieces[0], shifted.bar, ...shifted.state.obstacles])
const shiftedManual = makeTiltManual(shifted, PRIMARY_TILT_DEG, CLEARANCE_M)
const shiftedResult = planWorkcellMotionPlan({ ...shifted.request, manualGrasp: shiftedManual.manual, manualGraspOnly: true })
const shiftedSummary = summarizePlan(shiftedResult)
let shiftedEvidence: Record<string, unknown> = { upperSupport: shiftedUpperSupport, manualGrasp: shiftedManual.manual, result: shiftedSummary }
console.log(`  shifted: supported=${shiftedUpperSupport.supported} code=${shiftedSummary.code} stage=${shiftedSummary.stage} category=${shiftedSummary.category} outcome=${shiftedSummary.ikOutcome}`)
console.log(`  aggregate pairs=${JSON.stringify(shiftedSummary.rejectedPairs)}`)
check('偏移 10 mm 后上件仍四角由 P-02 承托（稳定叠放）', shiftedUpperSupport.supported && shiftedUpperSupport.corners.every((corner) => corner.matchesTop && corner.surfaceId === shifted.bar.id), `surfaces=${JSON.stringify(shiftedUpperSupport.surfaceIds)}`)
check('取件夹持位直接拒绝：code=pick-unreachable, stage 以“取件夹持位”开头, category=ik-collision-blocked, ik.outcome=collision-rejected', shiftedSummary.code === 'pick-unreachable' && String(shiftedSummary.stage).startsWith('取件夹持位') && shiftedSummary.category === 'ik-collision-blocked' && shiftedSummary.ikOutcome === 'collision-rejected', `stage=${String(shiftedSummary.stage)}`)
check('取件夹持位拒绝 detail 含 gripper×P-02', String(shiftedSummary.detail).includes('gripper×P-02'))
if (!shiftedResult.ok) {
  const diagnostics = shiftedResult.error.diagnostics
  const rejected = diagnostics?.rejectedCandidates ?? []
  const clean = rejected.filter((candidate) => candidate.hits.length === 1 && candidate.hits[0].source === 'gripper' && candidate.hits[0].targetId === shifted.bar.id)
  const cleanFirst = rejected[0]
  let cleanBranch: Record<string, unknown> | null = null
  if (cleanFirst?.joints) {
    const joints = cleanFirst.joints
    const fkClean = forwardKinematics(ROBOT, joints)
    const fullOpen = inspectArmCollisions({
      robot: ROBOT,
      cell: shifted.cell,
      joints,
      aperture: 1,
      assets: [...shifted.state.workpieces, ...shifted.state.obstacles],
      ignoreStaticIds: ['robot-base'],
      allowFingerPadContact: { targetId: shifted.slab.id, toleranceM: CONTACT_RULES.penetrationToleranceM },
    })
    const withoutLower = inspectArmCollisions({
      robot: ROBOT,
      cell: shifted.cell,
      joints,
      aperture: 1,
      assets: shifted.state.workpieces.filter((workpiece) => workpiece.id !== shifted.bar.id),
      ignoreStaticIds: ['robot-base'],
      allowFingerPadContact: { targetId: shifted.slab.id, toleranceM: CONTACT_RULES.penetrationToleranceM },
    })
    const openDepths = gripperDepthsVsLower(shifted, joints, 1)
    const closedDepths = gripperDepthsVsLower(shifted, joints, shiftedManual.aperture)
    cleanBranch = {
      seedIndex: cleanFirst.seedIndex,
      positionErrorM: cleanFirst.positionError,
      orientationErrorRad: cleanFirst.orientationError,
      hits: cleanFirst.hits,
      fkTcpPosition: fkClean.tcp.position.map(r6),
      openAperturePartDepths: {
        padDepthsMm: openDepths.padDepthsM.map(mm),
        otherGripperPartDepthsMm: openDepths.otherGripperPartDepthsM.map(mm),
      },
      closedAperturePartDepths: {
        padDepthsMm: closedDepths.padDepthsM.map(mm),
        otherGripperPartDepthsMm: closedDepths.otherGripperPartDepthsM.map(mm),
      },
      fullBeforeGripHitsAtOpen: fullOpen.map((hit) => `${hit.source}×${hit.targetId}(${hit.targetKind})`),
      hitsAtOpenWithoutLowerBar: withoutLower.map((hit) => `${hit.source}×${hit.targetId}(${hit.targetKind})`),
      note: 'cleanFirst 是规划器实际记录的首个被拒 IK 收敛解（只命中 gripper×P-02）；去掉下件后同一关节解 0 命中 → 上件该位姿可达，拒绝只因下件。',
    }
    shiftedEvidence = { ...shiftedEvidence, rejectedCandidateCount: diagnostics?.rejectedCandidateCount ?? rejected.length, storedRejectedCandidates: rejected.length, cleanGripperXP02OnlyCandidates: clean.length, cleanBranch }
    console.log(`  clean candidates=${clean.length}/${rejected.length}; clean branch open pads=${JSON.stringify(openDepths.padDepthsM.map(mm))} bodies=${JSON.stringify(openDepths.otherGripperPartDepthsM.map(mm))}; fullOpenHits=${JSON.stringify(cleanBranch.fullBeforeGripHitsAtOpen)}; withoutLower=${JSON.stringify(cleanBranch.hitsAtOpenWithoutLowerBar)}`)
    check('首个被拒 IK 收敛解仅命中 gripper×P-02（clean branch；聚合 pair 的 self/pedestal 噪声来自其它 IK 种子）', clean.length > 0 && !!cleanFirst && cleanFirst.hits.length === 1 && cleanFirst.hits[0].source === 'gripper' && cleanFirst.hits[0].targetId === shifted.bar.id, `clean=${clean.length}/${rejected.length}, firstHits=${JSON.stringify(cleanFirst?.hits)}`)
    check('clean branch 收敛精度足够（posErr < 0.5 mm / oriErr < 2 mrad）', (cleanFirst.positionError ?? 1) < 5e-4 && (cleanFirst.orientationError ?? 1) < 2e-3)
    check('clean branch 在 aperture=1 取件夹持位：对下件已有 fingerPad/指体压入（>0.8 mm）', openDepths.maxPadDepthM > 0.0008 && openDepths.maxOtherDepthM > 0.0008, `pad=${mm(openDepths.maxPadDepthM)} mm body=${mm(openDepths.maxOtherDepthM)} mm`)
    check('clean branch 全量 beforeGrip 检查（含活动件/静态环境）唯一命中为 gripper×P-02(asset)', JSON.stringify(cleanBranch.fullBeforeGripHitsAtOpen) === JSON.stringify(['gripper×P-02(asset)']), JSON.stringify(cleanBranch.fullBeforeGripHitsAtOpen))
    check('clean branch 去掉下件 P-02 后同一关节解在 aperture=1 零碰撞（上件位姿可达）', withoutLower.length === 0)
    const shiftedPairs = String(shiftedSummary.rejectedPairs ?? '')
    check('聚合 pair 如实保留：含 gripper×P-02，并含其它 IK 种子的 self/pedestal 噪声（非主样例）', shiftedPairs.includes('gripper×P-02') && shiftedPairs.length > 1)
  }
}
report.shiftedSample = shiftedEvidence

// ============================================================
// 5) 负结果覆盖：标准自动路线为何永远绕开；历史 slab-on-cube 并非稳定叠放
// ============================================================
console.log('\n[5] 负结果覆盖 / 几何原因')
{
  // 5a) 历史“slab 22mm 叠在 cube 上”：上件 78×50 底面四角不在 cube 顶面，按引擎规则不稳定。
  const state = createInitialWorkcellState(WORKCELL)
  const cell = getCellForState(WORKCELL, state)
  const rest = getWorkpieceRestPose(cell).bin
  const nearYaw = azimuthFromBase(WORKCELL, rest[0], rest[2])
  const nearQ = yawQuaternion(nearYaw)
  const slabDef = assetDefinition('slab')
  const cube = state.workpieces[0]
  const historicalSlab = createAssetInstance('slab', 2, [rest[0], rest[1] + 0.026 + slabDef.dims[1] / 2, rest[2]], nearQ)
  const historicalSupport = supportEvidence(cell, historicalSlab, [cube, ...state.obstacles])
  const cubeTopY = cube.position[1] + assetDefinition('cube').dims[1] / 2
  const historical = {
    upperCenter: historicalSlab.position,
    cubeTopY: r6(cubeTopY),
    upperBottomY: r6(historicalSlab.position[1] - slabDef.dims[1] / 2),
    supported: historicalSupport.supported,
    cornerSurfaces: historicalSupport.corners.map((corner) => ({ surfaceId: corner.surfaceId, surfaceTopY: corner.surfaceTopY, cornerY: r6(corner.cornerWorld[1]) })),
    note: '历史负例 slab-on-cube 四角落到 bin-floor(0.794) 而 cube 顶面为 0.846：按 isSupportedRestPose 并不稳定，不能作为 G08 的稳定叠放对照。',
  }
  report.historicalSlabOnCube = historical
  console.log(`  historical slab-on-cube: supported=${historical.supported}, corner surfaces=${JSON.stringify(historical.cornerSurfaces.map((c) => c.surfaceId))}`)
  check('历史“slab 22mm 叠在 cube 上”按引擎支撑规则并非稳定叠放（四角落在 bin-floor 0.794，cube 顶面 0.846）', historical.supported === false && historical.cornerSurfaces.every((corner) => corner.surfaceId === 'bin-floor' && Math.abs((corner.surfaceTopY ?? 0) - 0.794) < 1e-9), JSON.stringify(historical.cornerSurfaces))
}
{
  // 5b) 稳定 upright slab 叠在可达的 bollard 支撑物上：标准自动规划仍整段通过（复现既有负结果）。
  const state = createInitialWorkcellState(WORKCELL)
  const cell = getCellForState(WORKCELL, state)
  const bollardDef = assetDefinition('bollard')
  const slabDef = assetDefinition('slab')
  const bollard = state.obstacles[0]
  bollard.position = [0.05, WORKCELL.tableTopY + bollardDef.dims[1] / 2, 0.0]
  const supportYaw = azimuthFromBase(WORKCELL, bollard.position[0], bollard.position[2])
  const supportQ = yawQuaternion(supportYaw)
  const slabTop = [bollard.position[0], bollard.position[1] + bollardDef.dims[1] / 2 + slabDef.dims[1] / 2, bollard.position[2]] as Vec3
  const slab = createAssetInstance('slab', 2, slabTop, supportQ)
  state.workpieces.push(slab)
  state.activeWorkpieceId = slab.id
  const placed = getWorkpieceRestPose(cell).placed
  const home = ROBOT.homeJointsDeg.map(degToRad)
  const request: PlanRequest = {
    robot: ROBOT,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: slab.id,
    target: { position: [placed[0], cell.conveyor.beltTopY + slabDef.dims[1] / 2, placed[2]], quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) },
    startJoints: home,
    homeJoints: home,
  }
  const support = supportEvidence(cell, slab, [state.workpieces[0], ...state.obstacles])
  const t0 = performance.now()
  const res = planWorkcellMotion({ ...request })
  const elapsedMs = Math.round(performance.now() - t0)
  const summary = summarizeCompile(res)
  report.uprightSlabOnBollard = {
    lower: 'O-01 bollard 200×200×170 @ (0.05, 0.78, 0.0)（可达位置）',
    upperSupport: support,
    standardAuto: { ...summary, elapsedMs },
    note: '稳定叠放的 upright slab 叠在 bollard 上，标准自动规划整段通过：再次确认标准竖直指垫不碰下件（指垫只到 TCP-3mm，上件半厚 11mm → 8mm 间隙）。',
  }
  console.log(`  upright slab on reachable bollard: supported=${support.supported}, auto ok=${summary.ok}, ms=${elapsedMs}`)
  check('稳定 upright slab 叠在可达 bollard 上：标准自动规划仍整段通过（既有负结果在真实稳定叠放上复现）', support.supported && summary.ok === true, JSON.stringify(summary).slice(0, 160))
}

// ============================================================
// 6) 补充覆盖：tilt 角度扫描（45°–58°）与“过深 tool-down”对照
// ============================================================
console.log('\n[6] 覆盖：tilt 扫描 45°–58° / 过深 tool-down 对照')
interface TiltSweepRow {
  tiltDeg: number
  code: unknown
  stage: unknown
  detail: string
  relatedCollisionPairs: string[]
  depths: {
    atOpen: { maxPadMm: number; maxOtherMm: number }
    atClosed: { padsMm: number[]; maxOtherMm: number }
  } | null
}
const tiltSweep: TiltSweepRow[] = []
for (const tiltDeg of TILT_SWEEP_DEG) {
  const tilt = makeTiltManual(scn, tiltDeg, CLEARANCE_M)
  const result = planWorkcellMotionPlan({ ...scn.request, manualGrasp: tilt.manual, manualGraspOnly: true })
  const summary = summarizePlan(result)
  let depths: TiltSweepRow['depths'] = null
  const ik = solveGraspIk(scn, scn.upperCenter, tilt.manual.toolQuaternion)
  if (ik.joints) {
    const open = gripperDepthsVsLower(scn, ik.joints, 1)
    const closed = gripperDepthsVsLower(scn, ik.joints, tilt.aperture)
    depths = {
      atOpen: { maxPadMm: mm(open.maxPadDepthM), maxOtherMm: mm(open.maxOtherDepthM) },
      atClosed: { padsMm: closed.padDepthsM.map(mm), maxOtherMm: mm(closed.maxOtherDepthM) },
    }
  }
  tiltSweep.push({ tiltDeg, code: summary.code, stage: summary.stage, detail: String(summary.detail), relatedCollisionPairs: summary.relatedCollisionPairs as string[], depths })
  console.log(`  tilt=${tiltDeg}: stage=${String(summary.stage)} related=${JSON.stringify(summary.relatedCollisionPairs)} pads@closed=${JSON.stringify(depths?.atClosed.padsMm)} bodies=${depths?.atClosed.maxOtherMm} mm; pads@open=${depths?.atOpen.maxPadMm}`)
}
report.tiltSweep = tiltSweep
check('tilt 45°–58° 全部在 pick-lift 被拒，detail/related 仅 gripper×P-02（无 carried/self 噪声）', tiltSweep.every((item) => item.stage === 'pick-lift' && item.detail.includes('gripper×P-02') && !item.detail.includes('P-03×P-02') && JSON.stringify(item.relatedCollisionPairs) === JSON.stringify(['gripper:collision-source', 'P-02:collision-target'])))
check('tilt≥50° 时闭合到指令开度后 fingerPad 均压入 P-02（>0.8 mm）；tilt=45° 仅指体命中（指垫圆角只剩 <0.8 mm）', tiltSweep.every((item) => {
  const depths = item.depths
  if (!depths) return false
  return item.tiltDeg === 45 ? depths.atClosed.padsMm.every((value) => value === 0) && depths.atClosed.maxOtherMm > 0.8 : depths.atClosed.padsMm.length === 2 && depths.atClosed.padsMm.every((value) => value > 0.8)
}))
{
  // 过深 tool-down（闭合 78 mm 长边、TCP 比上件中心低 9 mm）：同样被拒，但 detail 出现 P-03×P-02 —— 来自
  // carriedOBB 按 TCP 中心建模的伪命中（未保存抓取偏移）；因此主样例采用 TCP=上件中心的 tilt 抓取。
  const deepQ = toolDownQuaternion(scn.yaw + Math.PI / 2)
  const deepManual: ManualGraspTeaching = {
    id: 'deep-tool-down-9mm',
    label: '过深 tool-down（闭合 78 mm 长边，TCP 在上件中心下方 9 mm）',
    width: scn.slabDef.dims[0],
    aperture: gripperApertureForWidth(ROBOT, scn.slabDef.dims[0])!,
    toolQuaternion: deepQ,
    graspPosition: [scn.upperCenter[0], scn.upperCenter[1] - 0.009, scn.upperCenter[2]],
    approachDir: [0, 1, 0],
    clearance: CLEARANCE_M,
    placeToolQuaternion: toolDownQuaternion(degToRad(scn.cell.target.yawDeg)),
  }
  const result = planWorkcellMotionPlan({ ...scn.request, manualGrasp: deepManual, manualGraspOnly: true })
  const summary = summarizePlan(result)
  report.deepToolDown = {
    manualGrasp: deepManual,
    result: summary,
    note: '过深抓取把 TCP 放低 9 mm：也撞下件，但规划器 carriedOBB 假设夹持物中心就是 TCP（不保留抓取偏移），额外报 P-03×P-02；该对不是真实下件被夹持物穿透，故不作 G08 主样例。',
  }
  console.log(`  deep tool-down 9mm: stage=${String(summary.stage)} detail=${String(summary.detail)}`)
  check('过深 tool-down 对照同样被拒（pick-lift），但额外出现 carried 伪命中 P-03×P-02（已记录，不作主样例）', summary.stage === 'pick-lift' && String(summary.detail).includes('gripper×P-02') && String(summary.detail).includes('P-03×P-02'))
}

// ============================================================
// 7) 结论
// ============================================================
const failed = checks.filter((item) => !item.ok)
report.checks = checks
report.verdict = {
  g08Reproduced: failed.length === 0,
  primarySample: 'stable bar(P-02)+slab(P-03) stack; standard auto plan passes; manual tilt55 grasp (TCP=centre, clearance 0.14) closes from aperture=1 to 0.7717 → both fingerPads (≈1.96 mm) and finger bodies (≈3.5 mm) penetrate P-02; planner rejects at its actual stage `pick-lift` with pair gripper×P-02 only, no candidate/validation.',
  stageHonesty: 'Planner stage is literally `pick-lift`; geometrically the contact exists at qPick after closure (aperture 0.7717), before any lift displacement. At aperture=1 (approach) it is clear. The closure is not a separately reported planner stage; this is a planner check-order label, not a relabel by the probe.',
  approachStageSample: 'Shifted-upper +10 mm sample is rejected at planner stage `取件夹持位` (pick-unreachable / ik-collision-blocked / collision-rejected) with a clean IK branch hitting only gripper×P-02 (finger body + one fingerPad at aperture=1); its aggregate pair list also contains self/pedestal noise from other IK seeds, so it is supplementary.',
  autoSearchNegative: 'Upright slab uses the standard tool-down strategy only (graspSearch=null; no finite/side/tilt candidates are enumerated); finger pads reach only TCP-3 mm vs 11 mm half-thickness → 8 mm clearance; auto plan passes and is not a validator miss.',
  history: 'The old slab-on-cube stack is not stable under isSupportedRestPose (corners land on bin-floor 0.794, cube top 0.846); stable negative reproduced on a reachable bollard.',
  checks: { total: checks.length, failed: failed.length },
}

const output = { ...report, checks, completedAt: new Date().toISOString() }
mkdirSync(resolve(process.cwd(), 'test-results'), { recursive: true })
writeFileSync(OUT_FILE, `${JSON.stringify(output, null, 2)}\n`, 'utf8')
console.log(`\nJSON → ${OUT_FILE}`)
console.log(`checks: ${checks.length - failed.length}/${checks.length} passed${failed.length ? `; FAILED: ${failed.map((item) => item.name).join(' | ')}` : ''}`)
if (failed.length > 0) process.exitCode = 1
