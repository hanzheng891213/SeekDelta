/**
 * 本轮增量计算基准：四套机械臂、目标在台面、4.0 m 宽台面与「带解后验证」的规划耗时。
 *
 * 运行：npx tsx scripts/benchmark-multi-robot.ts
 * 输出：test-results/multi-robot-benchmark.json（原始数据）与 test-results/multi-robot-benchmark.log
 *
 * 说明：
 * - 与 scripts/benchmark-compute.ts 一样，测量纯 JS 计算（Node），不含 Three.js WebGL 渲染开销。
 * - 每个场景先做 2 次预热（不计入统计），再运行 N 次；所有样本都要求规划成功且 diagnostics.validated === true。
 * - 失败不会被吞掉：记录失败原因、继续其余场景，最终以非零退出码结束。
 */
import { mkdir, writeFile } from 'node:fs/promises'
import { performance } from 'node:perf_hooks'
import path from 'node:path'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import {
  assetDefinition,
  createInitialWorkcellState,
  getCellForWidth,
  yawQuaternion,
  type AssetInstance,
} from '../src/domain/assets'
import { degToRad, radToDeg } from '../src/domain/math'
import { HOME_JOINTS_DEG, getRobotDefinition, type RobotDefinition } from '../src/domain/robot'
import { planWorkcellMotion } from '../src/simulation/planner'
import type { CellDefinition } from '../src/domain/cell'

const DEFAULT_RUNS = Number(process.env.BENCH_RUNS || 12)
const WARMUP_RUNS = 2
const OUT_JSON = path.resolve(process.env.BENCH_OUT || 'test-results/multi-robot-benchmark.json')
const OUT_LOG = OUT_JSON.replace(/\.json$/, '.log')

function round3(value: number): number {
  return Number(value.toFixed(3))
}

function summary(samples: number[]): { runs: number; medianMs: number; meanMs: number; minMs: number; maxMs: number; p90Ms: number } {
  const sorted = [...samples].sort((a, b) => a - b)
  const pick = (q: number): number => sorted[Math.min(sorted.length - 1, Math.floor(q * sorted.length))]
  return {
    runs: samples.length,
    medianMs: round3(pick(0.5)),
    meanMs: round3(samples.reduce((sum, value) => sum + value, 0) / samples.length),
    minMs: round3(sorted[0]),
    maxMs: round3(sorted[sorted.length - 1]),
    p90Ms: round3(pick(0.9)),
  }
}

function robotHome(robot: RobotDefinition): number[] {
  const home = robot.homeJointsDeg && robot.homeJointsDeg.length > 0 ? robot.homeJointsDeg : HOME_JOINTS_DEG
  return home.map((value) => degToRad(value))
}

interface ScenarioInput {
  id: string
  label: string
  robotId: string
  runs?: number
  workbenchWidth: number
  targetKind: 'belt' | 'table'
  /** 目标在台面时的世界 XZ；缺省使用默认传送带目标。 */
  targetXZ?: [number, number]
}

interface ScenarioReport {
  id: string
  label: string
  robot: { id: string; name: string; dof: number; family: string; orientationMode: string }
  workbenchWidth: number
  target: { world: [number, number, number]; yawDeg: number; onTable: boolean }
  runs: number
  ok: boolean
  failures: Array<{ run: number; code: string; detail: string }>
  summary: ReturnType<typeof summary> | null
  plan: {
    steps: number
    samples: number
    durationS: number
    validated: boolean
    validationSamples: number | null
    validationSubsteps: number | null
    moveLMaxPositionErrorMm: number | null
  } | null
  samplesMs: number[]
}

function buildTarget(scenario: ScenarioInput, cell: CellDefinition): { world: [number, number, number]; yawDeg: number } {
  const baseX = cell.robotBase[0]
  const baseZ = cell.robotBase[2]
  if (scenario.targetKind === 'table') {
    const halfHeight = assetDefinition('cube').dims[1] / 2
    const [x, z] = scenario.targetXZ ?? [-0.3, 0.45]
    const world: [number, number, number] = [x, cell.tableTopY + halfHeight, z]
    return { world, yawDeg: radToDeg(Math.atan2(-(z - baseZ), x - baseX)) }
  }
  const placed = getWorkpieceRestPose(cell).placed
  const world: [number, number, number] = [placed[0], placed[1], placed[2]]
  return { world, yawDeg: radToDeg(Math.atan2(-(world[2] - baseZ), world[0] - baseX)) }
}

function scenarioRequest(scenario: ScenarioInput) {
  const robot = getRobotDefinition(scenario.robotId)
  const baseState = createInitialWorkcellState(WORKCELL)
  const cell = getCellForWidth(WORKCELL, scenario.workbenchWidth)
  const target = buildTarget(scenario, cell)
  const workpieces: AssetInstance[] = baseState.workpieces.map((asset) => ({
    ...asset,
    position: [...asset.position] as [number, number, number],
    quaternion: [...asset.quaternion] as [number, number, number, number],
  }))
  const obstacles: AssetInstance[] = baseState.obstacles.map((asset) => ({
    ...asset,
    position: [...asset.position] as [number, number, number],
    quaternion: [...asset.quaternion] as [number, number, number, number],
  }))
  const startJoints = robotHome(robot)
  return {
    robot,
    cell,
    target,
    request: {
      robot,
      cell,
      workpieces,
      obstacles,
      activeWorkpieceId: baseState.activeWorkpieceId ?? 'P-01',
      target: {
        position: target.world,
        quaternion: yawQuaternion(degToRad(target.yawDeg)),
      },
      startJoints,
      homeJoints: startJoints,
    },
  }
}

const SCENARIOS: ScenarioInput[] = [
  { id: 'default-6r', label: '默认 6R（目标在传送带，带解后验证）', robotId: 'axis-6r', workbenchWidth: 1.5, targetKind: 'belt', runs: Math.max(DEFAULT_RUNS, 16) },
  { id: 'axis-3r', label: 'AXIS-3R 被动调平（默认场景）', robotId: 'axis-3r', workbenchWidth: 1.5, targetKind: 'belt' },
  { id: 'axis-6rw', label: 'AXIS-6R WIDE 广域（默认场景）', robotId: 'axis-6rw', workbenchWidth: 1.5, targetKind: 'belt' },
  { id: 'axis-7r', label: 'AXIS-7R 冗余（默认场景）', robotId: 'axis-7r', workbenchWidth: 1.5, targetKind: 'belt' },
  { id: 'target-on-table-6r', label: '6R 目标在台面', robotId: 'axis-6r', workbenchWidth: 1.5, targetKind: 'table', targetXZ: [-0.3, 0.45] },
  { id: 'width-4.0-6r', label: '6R 4.0 m 宽台面（默认传送带目标）', robotId: 'axis-6r', workbenchWidth: 4.0, targetKind: 'belt' },
]

const report: {
  measuredAt: string
  runtime: Record<string, unknown>
  settings: Record<string, unknown>
  scenarios: ScenarioReport[]
  failures: string[]
  notes: string[]
} = {
  measuredAt: new Date().toISOString(),
  runtime: {
    node: process.version,
    platform: `${process.platform}-${process.arch}`,
    note: '纯 JS 计算在 Node 与浏览器主线程使用同一套 TypeScript 模块；以下不包含 Three.js WebGL 渲染开销。',
  },
  settings: {
    warmupRuns: WARMUP_RUNS,
    defaultRuns: DEFAULT_RUNS,
    sampleInterval: 0.02,
    homeJointsSource: 'robot.homeJointsDeg（缺省 HOME_JOINTS_DEG）',
    targetYawRule: '目标偏航取目标方位角 atan2(-(z-bz), x-bx)，与 3R 放置工具偏航规则一致；6R/6RW/7R 也接受该朝向。',
    validation: 'planWorkcellMotion 内部执行编译后逐样本 + 子步碰撞校验；要求 diagnostics.validated === true。',
    targetOnTable: '世界 (-0.30, 0.806, 0.45)，台面支撑；6R。',
  },
  scenarios: [],
  failures: [],
  notes: [],
}

const logs: string[] = []
function log(line: string): void {
  logs.push(line)
  console.log(line)
}

try {
  for (const scenario of SCENARIOS) {
    const runs = scenario.runs ?? DEFAULT_RUNS
    const prepared = scenarioRequest(scenario)
    const { robot, target, request } = prepared
    const scenarioReport: ScenarioReport = {
      id: scenario.id,
      label: scenario.label,
      robot: {
        id: robot.id,
        name: robot.name,
        dof: robot.dof,
        family: robot.family,
        orientationMode: robot.orientationMode,
      },
      workbenchWidth: scenario.workbenchWidth,
      target: { world: target.world, yawDeg: Number(target.yawDeg.toFixed(3)), onTable: scenario.targetKind === 'table' },
      runs,
      ok: false,
      failures: [],
      summary: null,
      plan: null,
      samplesMs: [],
    }

    // 预热：验证该场景可规划成功，避免把首轮 JIT/缓存冷启动算入统计。
    let warmupOk = true
    for (let index = 0; index < WARMUP_RUNS; index += 1) {
      try {
        const result = planWorkcellMotion(request)
        if (!result.ok) {
          warmupOk = false
          scenarioReport.failures.push({ run: -(index + 1), code: result.error.code, detail: result.error.detail })
          break
        }
        const diagnostics = result.sequence.diagnostics
        if (diagnostics.validated !== true) {
          warmupOk = false
          scenarioReport.failures.push({ run: -(index + 1), code: 'not-validated', detail: 'diagnostics.validated !== true' })
          break
        }
        if (!scenarioReport.plan) {
          scenarioReport.plan = {
            steps: result.sequence.steps.length,
            samples: result.sequence.samples.length,
            durationS: Number(result.sequence.duration.toFixed(3)),
            validated: diagnostics.validated === true,
            validationSamples: diagnostics.validationSamples ?? null,
            validationSubsteps: diagnostics.validationSubsteps ?? null,
            moveLMaxPositionErrorMm:
              diagnostics.moveLMaxPositionError === undefined
                ? null
                : Number((diagnostics.moveLMaxPositionError * 1000).toFixed(4)),
          }
        }
      } catch (error) {
        warmupOk = false
        scenarioReport.failures.push({ run: -(index + 1), code: 'exception', detail: String(error) })
        break
      }
    }

    if (warmupOk) {
      for (let run = 1; run <= runs; run += 1) {
        const started = performance.now()
        try {
          const result = planWorkcellMotion(request)
          const elapsed = performance.now() - started
          if (!result.ok) {
            scenarioReport.failures.push({ run, code: result.error.code, detail: result.error.detail })
            continue
          }
          const diagnostics = result.sequence.diagnostics
          if (diagnostics.validated !== true) {
            scenarioReport.failures.push({ run, code: 'not-validated', detail: 'diagnostics.validated !== true' })
            continue
          }
          scenarioReport.samplesMs.push(Number(elapsed.toFixed(3)))
        } catch (error) {
          scenarioReport.failures.push({ run, code: 'exception', detail: String(error) })
        }
      }
    }

    scenarioReport.ok =
      scenarioReport.failures.length === 0 && scenarioReport.samplesMs.length === runs && scenarioReport.plan !== null
    scenarioReport.summary = scenarioReport.samplesMs.length > 0 ? summary(scenarioReport.samplesMs) : null
    report.scenarios.push(scenarioReport)

    if (!scenarioReport.ok) {
      report.failures.push(`${scenario.id}: ${scenarioReport.failures.map((item) => `${item.code}: ${item.detail}`).join('; ') || '样本数不足'}`)
      log(`FAIL  ${scenario.id} · ${scenarioReport.failures.map((item) => `${item.code}:${item.detail}`).join('; ') || '样本数不足'}`)
    } else {
      const stats = scenarioReport.summary!
      log(
        `PASS  ${scenario.id.padEnd(18)} median=${String(stats.medianMs).padStart(8)} ms  mean=${String(stats.meanMs).padStart(8)} ms  max=${String(stats.maxMs).padStart(8)} ms  ` +
          `runs=${stats.runs}  steps=${scenarioReport.plan!.steps} samples=${scenarioReport.plan!.samples} validated=${scenarioReport.plan!.validated} validationSamples=${scenarioReport.plan!.validationSamples}`,
      )
    }
  }
} catch (error) {
  const message = error instanceof Error ? error.stack || error.message : String(error)
  report.failures.push(`unexpected: ${message}`)
  log(`ERROR ${message}`)
}

const ok = report.failures.length === 0
log(`\nRESULT ${ok ? 'PASS' : 'FAIL'} · ${report.scenarios.filter((item) => item.ok).length}/${report.scenarios.length} scenarios · ${report.failures.length} failures`)
if (!ok) report.notes.push('存在失败场景；未为通过而重试或放宽校验，请查看 failures 与各场景 plan/failures。')

await mkdir(path.dirname(OUT_JSON), { recursive: true })
const finishedAt = new Date().toISOString()
const output = { ...report, finishedAt, ok }
await writeFile(OUT_JSON, JSON.stringify(output, null, 2), 'utf8')
await writeFile(OUT_LOG, logs.join('\n') + '\n', 'utf8')
console.log(`report: ${OUT_JSON}`)
if (!ok) process.exitCode = 1
