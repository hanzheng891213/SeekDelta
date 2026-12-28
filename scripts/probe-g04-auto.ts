/**
 * V2.0 G04 自动有限候选整体成功探针。
 *
 * 运行：npx tsx scripts/probe-g04-auto.ts
 * 输出：test-results/g04-auto-probe.json
 *
 * 受控输入：把 bar（96×36×50 mm）绕局部 Z 轴侧立 90°，置于两层 tower 的顶面
 * （O-02 顶面 1.46 m），使其成为四角真实承托的稳定侧放长方体；放置目标在传送带
 * 默认落点、竖直朝向。标准竖直策略不适用（uprightCosine≈0），有限候选从
 * top-approach 开始全部因取件可达性失败，最终由 side-approach-c3-a2+-d0 选中并
 * 完成整段规划 + 统一复核通过。探针同时保留默认侧放立方体的已知负例与覆盖范围。
 *
 * 只调用真实 planner / support / review；不改阈值、不放宽碰撞/接触规则。
 */
import { mkdirSync, writeFileSync } from 'node:fs'
import { resolve } from 'node:path'
import {
  assetDefinition,
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import { AXIS_6R } from '../src/domain/robot'
import { planWorkcellMotionPlan, type PlanRequest } from '../src/simulation/planner'
import { searchBoxGraspCandidates } from '../src/simulation/graspStrategies'
import { buildTaskBinding, reviewPlanAgainstScenario } from '../src/simulation/planReview'
import { assetWorldAABB } from '../src/simulation/support'
import { detectWorkpieceSupport } from '../src/simulation/workpieceRuntime'
import { uprightCosine } from '../src/simulation/collision'

const ROT_Z90: Quat = [0, 0, Math.SQRT1_2, Math.SQRT1_2]
const TOWER_X = 0.36
const TOWER_Z = 0.15
const BAR_PICK_X = 0.34

function buildFoundSetup() {
  const state = createInitialWorkcellState(WORKCELL)
  const cell = getCellForState(WORKCELL, state)
  const tower = assetDefinition('tower')
  const obstacles = []
  let topY = cell.tableTopY
  for (let index = 0; index < 2; index += 1) {
    topY += tower.dims[1]
    obstacles.push(
      createAssetInstance('tower', index + 1, [TOWER_X, topY - tower.dims[1] / 2, TOWER_Z]),
    )
  }
  state.obstacles = obstacles
  const active = state.workpieces[0]
  const bar = assetDefinition('bar')
  active.kind = 'bar'
  active.position = [BAR_PICK_X, topY + bar.dims[0] / 2, TOWER_Z]
  active.quaternion = [...ROT_Z90]
  state.activeWorkpieceId = active.id

  const target = {
    position: [0.2, cell.conveyor.beltTopY + bar.dims[1] / 2, 0.36] as Vec3,
    quaternion: yawQuaternion(degToRad(-19.8)) as Quat,
  }
  const home = AXIS_6R.homeJointsDeg.map(degToRad)
  const request: PlanRequest = {
    robot: AXIS_6R,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: active.id,
    target,
    startJoints: home,
    homeJoints: home,
    assetStates: { [active.id]: { motion: 'resting', outOfBounds: null } },
  }
  return { state, cell, active, target, request, topY }
}

function buildDefaultSideCubeNegative() {
  const state = createInitialWorkcellState(WORKCELL)
  const cell = getCellForState(WORKCELL, state)
  const rest = getWorkpieceRestPose(cell).placed
  const cube = state.workpieces[0]
  cube.position = [...rest]
  cube.quaternion = [Math.SQRT1_2, 0, 0, Math.SQRT1_2]
  const target = {
    position: [...rest] as Vec3,
    quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as Quat,
  }
  const home = AXIS_6R.homeJointsDeg.map(degToRad)
  const request: PlanRequest = {
    robot: AXIS_6R,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: cube.id,
    target,
    startJoints: home,
    homeJoints: home,
    assetStates: { [cube.id]: { motion: 'resting', outOfBounds: null } },
  }
  return { cell, request }
}

async function main(): Promise<void> {
  const found = buildFoundSetup()
  const support = detectWorkpieceSupport(found.active, found.cell, [
    ...found.state.obstacles,
    ...found.state.workpieces,
  ])
  const aabb = assetWorldAABB(found.active)
  const upright = uprightCosine(found.active.quaternion)
  const search = searchBoxGraspCandidates({ robot: AXIS_6R, active: found.active })

  console.log('[1] 默认侧放立方体负例（6R / 默认落点）')
  const neg = buildDefaultSideCubeNegative()
  const negStart = performance.now()
  const negPlanned = planWorkcellMotionPlan(neg.request)
  const negMs = Math.round(performance.now() - negStart)
  const negative = {
    ok: negPlanned.ok,
    code: negPlanned.ok ? null : negPlanned.error.code,
    stage: negPlanned.ok ? null : (negPlanned.error.stage ?? null),
    ms: negMs,
    note: '既有负结果复跑：侧放立方体的有限候选只到 pick 通过或放置阶段不可达，未取得整体成功。',
  }
  console.log(`   ok=${negative.ok} code=${negative.code} ms=${negative.ms}`)

  console.log('[2] 稳定侧立 bar + 双层 tower 顶面：自动有限候选整体成功')
  const planStart = performance.now()
  const planned = planWorkcellMotionPlan(found.request)
  const planMs = Math.round(performance.now() - planStart)
  if (!planned.ok) {
    console.error(`   FAIL plan: ${planned.error.code} · ${planned.error.detail}`)
  }
  let reviewSummary: Record<string, unknown> | null = null
  let reviewMs = 0
  if (planned.ok) {
    const scenario = {
      cell: found.cell,
      workpieces: found.state.workpieces,
      obstacles: found.state.obstacles,
      activeWorkpieceId: found.active.id,
      target: found.target,
    }
    const binding = buildTaskBinding(AXIS_6R, scenario)
    const reviewStart = performance.now()
    const reviewed = reviewPlanAgainstScenario({
      plan: planned.plan,
      robot: AXIS_6R,
      scenario,
      binding,
    })
    reviewMs = Math.round(performance.now() - reviewStart)
    const evaluation = reviewed.evaluation
    reviewSummary = {
      generation: evaluation.candidate.generation,
      validation: evaluation.validation.status,
      normalExecution: evaluation.permit.normalExecution,
      violations: evaluation.validation.violations.length,
      events: evaluation.validation.events.length,
      acceptedContacts: evaluation.validation.acceptedContacts?.length ?? 0,
      replay: evaluation.replay.eligibility,
      issues: evaluation.issues.length,
      mismatch: reviewed.mismatch.match,
      samples: evaluation.candidate.sequence?.samples.length ?? 0,
      duration: evaluation.candidate.sequence?.duration ?? null,
    }
    console.log(`   plan ok ms=${planMs}; review=${JSON.stringify(reviewSummary)} (${reviewMs} ms)`)
  }

  const selected = planned.ok
    ? (planned.graspSearch?.attempts ?? []).find((attempt) => attempt.outcome === 'selected')
    : null
  const attempts = planned.ok ? (planned.graspSearch?.attempts ?? []) : []
  const summary = {
    probe: 'v20-g04-auto',
    generatedAt: new Date().toISOString(),
    rules: {
      changed: false,
      note: '未修改规划 / 碰撞 / 接触规则或阈值；使用仓库默认配置与 planner 固定种子。',
    },
    coverage: {
      priorRounds: [
        '第三十二轮：6R 侧放立方体 upright target yaw 0–360 / 位置网格 / 7R / 6RW 均 place-unreachable。',
        '探针阶段日志（test-results/tmp-g04-yaw*.log）覆盖 6R/7R/6RW 与多 yaw；本轮最终成功样例为 6R 稳定侧立 bar 置于双层 tower。',
      ],
      thisProbe: [negative.note],
    },
    setup: {
      robotId: AXIS_6R.id,
      workbench: WORKCELL.id,
      workpiece: {
        id: found.active.id,
        kind: found.active.kind,
        dims: assetDefinition('bar').dims,
        position: found.active.position,
        quaternion: found.active.quaternion,
      },
      obstacles: found.state.obstacles.map((item) => ({
        id: item.id,
        kind: item.kind,
        position: item.position,
      })),
      target: found.target,
      uprightCosine: upright,
      support,
      worldAABB: aabb,
      stableSupportNote:
        'detectWorkpieceSupport 以世界 AABB 底面与支撑面判定：O-02 顶面 1.46 m、接触面积 0.0018 m²；bar 侧立后世界底面 1.46 m。isSupportedRestPose 只适用于局部 -Y 朝下的正放姿态，不用于侧放支撑判断。',
    },
    autoSearch: {
      strategy: search.strategy,
      candidates: search.candidates.length,
      firstCandidate: search.candidates[0]?.id ?? null,
      sideCandidateId: 'side-approach-c3-a2+-d0',
      sideCandidateOrder: search.candidates.findIndex((candidate) => candidate.id === 'side-approach-c3-a2+-d0'),
      candidateSummary: search.candidates.map((candidate) => ({
        id: candidate.id,
        strategy: candidate.strategy,
        order: candidate.order,
      })),
      rejections: search.rejections,
      notes: search.notes,
    },
    plan: planned.ok
      ? {
          ok: true,
          ms: planMs,
          id: planned.plan.id,
          source: planned.plan.source,
          workpieceId: planned.plan.workpieceId,
          commands: planned.plan.commands.map((command) => `${command.id}:${command.kind}`),
          pickToolQuaternion: planned.plan.pickToolQuaternion,
          selectedCandidate: selected ?? null,
          attempts,
          attemptOutcomes: attempts.reduce<Record<string, number>>((counts, attempt) => {
            counts[attempt.outcome] = (counts[attempt.outcome] ?? 0) + 1
            return counts
          }, {}),
        }
      : {
          ok: false,
          ms: planMs,
          error: {
            code: planned.error.code,
            stage: planned.error.stage ?? null,
            detail: planned.error.detail,
            notes: planned.error.diagnostics?.notes ?? [],
          },
        },
    review: reviewSummary,
    reviewMs,
    negative,
    verdict: {
      automaticFiniteCandidateWholeSuccess:
        planned.ok &&
        selected?.candidateId === 'side-approach-c3-a2+-d0' &&
        reviewSummary?.generation === 'complete' &&
        reviewSummary?.validation === 'passed' &&
        reviewSummary?.normalExecution === true &&
        reviewSummary?.violations === 0,
      caveat:
        '样例由双层 tower 抬高取件位、使 top-approach 因可达性失败，再由 side-approach 选中；属受控场景，不是默认场景自动侧放成功。该自动样例为 Node 级；G04 浏览器证据来自人工示教通过 / 错误开度 / 错误接近方向（r36），默认场景自动侧放仍为负例。',
    },
    completedAt: new Date().toISOString(),
  }

  mkdirSync(resolve(process.cwd(), 'test-results'), { recursive: true })
  const outPath = resolve(process.cwd(), 'test-results', 'g04-auto-probe.json')
  writeFileSync(outPath, JSON.stringify(summary, null, 2), 'utf8')
  console.log(`JSON → ${outPath}`)
  console.log(`verdict → ${JSON.stringify(summary.verdict)}`)
  if (!summary.verdict.automaticFiniteCandidateWholeSuccess) process.exitCode = 1
}

main().catch((error) => {
  console.error(error)
  process.exitCode = 1
})
