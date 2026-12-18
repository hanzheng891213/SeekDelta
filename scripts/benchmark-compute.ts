import { mkdir, writeFile } from 'node:fs/promises'
import { performance } from 'node:perf_hooks'
import path from 'node:path'
import { AXIS_6R, HOME_JOINTS_DEG } from '../src/domain/robot'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import {
  createAssetInstance,
  createInitialWorkcellState,
  yawQuaternion,
} from '../src/domain/assets'
import { planWorkcellMotion } from '../src/simulation/planner'
import { AssetPhysicsWorld } from '../src/simulation/physics'

function summary(samples: number[]): { runs: number; medianMs: number; meanMs: number; maxMs: number } {
  const sorted = [...samples].sort((a, b) => a - b)
  const median = sorted[Math.floor(sorted.length / 2)]
  return {
    runs: samples.length,
    medianMs: Number(median.toFixed(3)),
    meanMs: Number((samples.reduce((sum, value) => sum + value, 0) / samples.length).toFixed(3)),
    maxMs: Number(sorted[sorted.length - 1].toFixed(3)),
  }
}

const home = HOME_JOINTS_DEG.map(degToRad)
const state = createInitialWorkcellState(WORKCELL)
const placed = getWorkpieceRestPose(WORKCELL).placed
const target = {
  position: [...placed] as [number, number, number],
  quaternion: yawQuaternion(degToRad(WORKCELL.target.yawDeg)),
}
const baseRequest = {
  robot: AXIS_6R,
  cell: WORKCELL,
  workpieces: state.workpieces,
  obstacles: state.obstacles,
  activeWorkpieceId: 'P-01',
  target,
  startJoints: home,
}

const defaultTimes: number[] = []
for (let index = 0; index < 25; index += 1) {
  const started = performance.now()
  const result = planWorkcellMotion(baseRequest)
  if (!result.ok) throw new Error(`default plan failed: ${JSON.stringify(result.error)}`)
  defaultTimes.push(performance.now() - started)
}

const obstacleState = structuredClone(state)
obstacleState.obstacles.push(
  createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0]),
)
const rrtTimes: number[] = []
for (let index = 0; index < 8; index += 1) {
  const started = performance.now()
  const result = planWorkcellMotion({
    ...baseRequest,
    obstacles: obstacleState.obstacles,
    workpieces: obstacleState.workpieces,
  })
  if (!result.ok) throw new Error(`obstacle plan failed: ${JSON.stringify(result.error)}`)
  rrtTimes.push(performance.now() - started)
}

const stackAssets = [
  createAssetInstance('lowBarrier', 1, [0.8, WORKCELL.tableTopY + 0.05, -0.4]),
  createAssetInstance('tower', 2, [0.8, WORKCELL.tableTopY + 0.1 + 0.17 + 0.006, -0.4]),
]
const overhangAssets = [
  createAssetInstance('lowBarrier', 1, [0.8, WORKCELL.tableTopY + 0.05, -0.4]),
  createAssetInstance('tower', 2, [0.99, WORKCELL.tableTopY + 0.1 + 0.17 + 0.006, -0.4]),
]
const stackTimes: number[] = []
const overhangTimes: number[] = []
let stackElapsed = 0
let overhangElapsed = 0
for (let index = 0; index < 25; index += 1) {
  const startedStack = performance.now()
  const stackWorld = new AssetPhysicsWorld(WORKCELL, stackAssets)
  stackWorld.simulate(480)
  stackTimes.push(performance.now() - startedStack)
  stackElapsed = Math.max(stackElapsed, stackWorld.elapsed)

  const startedOverhang = performance.now()
  const overhangWorld = new AssetPhysicsWorld(WORKCELL, overhangAssets)
  overhangWorld.simulate(480)
  overhangTimes.push(performance.now() - startedOverhang)
  overhangElapsed = Math.max(overhangElapsed, overhangWorld.elapsed)
}

const report = {
  measuredAt: new Date().toISOString(),
  runtime: {
    node: process.version,
    platform: `${process.platform}-${process.arch}`,
    note: '纯 JS/WASM 计算在 Node 与浏览器主线程使用同一套 TypeScript 模块；以下不包含 Three.js WebGL 渲染开销。',
  },
  defaultPlan: summary(defaultTimes),
  rrtObstaclePlan: summary(rrtTimes),
  settleCenteredStack: { ...summary(stackTimes), simulatedSeconds: Number(stackElapsed.toFixed(3)) },
  settleOverhangFall: { ...summary(overhangTimes), simulatedSeconds: Number(overhangElapsed.toFixed(3)) },
  memory: process.memoryUsage(),
}

await mkdir(path.resolve('test-results'), { recursive: true })
await writeFile(path.resolve('test-results/compute-benchmark.json'), JSON.stringify(report, null, 2), 'utf8')
console.log(JSON.stringify(report, (key, value) => (key === 'memory' ? undefined : value), 2))
