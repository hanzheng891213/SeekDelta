/**
 * 四臂自碰撞的可重复数值审计（无渲染、无浏览器）。
 *
 * 运行：npx tsx scripts/audit-self-collision.ts
 * 输出：
 *   - 每臂安全位自碰撞；
 *   - 从零位摆肘（J3）的第一处任意自碰撞，以及 upperArm×forearm 首次命中；
 *   - 腕部俯仰（6R/6RW 的 J5、7R 的 J6）正负方向的首个自碰撞；
 *   - 随机限位内位形自碰撞比例（固定种子）；
 *   - 默认工作台场景 10 步抓取—放置轨迹的最大肘部折叠角。
 */
import { createInitialWorkcellState, yawQuaternion } from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, type Vec3 } from '../src/domain/math'
import { ROBOT_CATALOG, type RobotDefinition } from '../src/domain/robot'
import { armSelfHits, robotArmVolumes } from '../src/simulation/collision'
import { forwardKinematics } from '../src/simulation/kinematics'
import { planWorkcellMotion } from '../src/simulation/planner'

function sub(a: readonly number[], b: readonly number[]): number[] {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
function norm(a: readonly number[]): number {
  return Math.hypot(a[0], a[1], a[2])
}
function dot(a: readonly number[], b: readonly number[]): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
function mulberry32(seed: number): () => number {
  let value = seed >>> 0
  return () => {
    value += 0x6d2b79f5
    let next = Math.imul(value ^ (value >>> 15), 1 | value)
    next ^= next + Math.imul(next ^ (next >>> 7), 61 | next)
    return ((next ^ (next >>> 14)) >>> 0) / 4294967296
  }
}

function selfPairs(robot: RobotDefinition, joints: readonly number[]): string[] {
  return armSelfHits(robotArmVolumes(robot, WORKCELL, joints, 1), robot).map((hit) => `${hit.source}×${hit.targetId}`)
}

/** 该位形的相邻连杆折叠角（deg）：上臂与小臂在共享肘关节处外伸方向的夹角补角。 */
function elbowFold(robot: RobotDefinition, joints: readonly number[]): number {
  const fk = forwardKinematics(robot, joints)
  const upper = robot.linkVolumes.find((link) => link.id === 'upperArm')!
  const forearm = robot.linkVolumes.find((link) => link.id === 'forearm')!
  const pivot = fk.chain[upper.to].position
  const va = sub(fk.chain[upper.from].position, pivot)
  const vb = sub(fk.chain[forearm.to].position, pivot)
  const theta = Math.acos(Math.max(-1, Math.min(1, dot(va, vb) / (norm(va) * norm(vb)))))
  return 180 - (theta * 180) / Math.PI
}

interface ScanHit {
  deg: number
  pairs: string[]
}

function scanFirst(
  robot: RobotDefinition,
  make: (degrees: number) => number[],
  from: number,
  to: number,
  requiredPair?: string,
): ScanHit | null {
  const step = from <= to ? 1 : -1
  for (let degrees = from; degrees !== to + step; degrees += step) {
    const pairs = selfPairs(robot, make(degrees).map(degToRad))
    if (requiredPair ? pairs.includes(requiredPair) : pairs.length > 0) return { deg: degrees, pairs }
  }
  return null
}

const audit: Record<string, unknown> = {}
for (const robot of ROBOT_CATALOG) {
  const zero = (): number[] => robot.joints.map(() => 0)
  const elbowAnyPositive = scanFirst(robot, (d) => {
    const q = zero()
    q[2] = d
    return q
  }, 0, 160)
  const elbowAnyNegative = scanFirst(robot, (d) => {
    const q = zero()
    q[2] = d
    return q
  }, 0, -160)
  const elbowPairPositive = scanFirst(robot, (d) => {
    const q = zero()
    q[2] = d
    return q
  }, 0, 160, 'upperArm×forearm')
  const elbowPairNegative = scanFirst(robot, (d) => {
    const q = zero()
    q[2] = d
    return q
  }, 0, -160, 'upperArm×forearm')

  // 腕部俯仰相邻对：6R / 6RW 的 J5（index 4），7R 的 J6（index 5）。
  let wristJoint: string | null = null
  let wristPositive: ScanHit | null = null
  let wristNegative: ScanHit | null = null
  if (robot.family === '6r' || robot.family === '6r-wide') {
    wristJoint = 'J5'
    wristPositive = scanFirst(robot, (d) => {
      const q = zero()
      q[4] = d
      return q
    }, 0, 160)
    wristNegative = scanFirst(robot, (d) => {
      const q = zero()
      q[4] = d
      return q
    }, 0, -160)
  } else if (robot.family === '7r') {
    wristJoint = 'J6'
    wristPositive = scanFirst(robot, (d) => {
      const q = zero()
      q[5] = d
      return q
    }, 0, 160)
    wristNegative = scanFirst(robot, (d) => {
      const q = zero()
      q[5] = d
      return q
    }, 0, -160)
  }

  const rng = mulberry32(0x5eed)
  const sampleCount = 1000
  let hitCount = 0
  const pairCounts = new Map<string, number>()
  for (let index = 0; index < sampleCount; index += 1) {
    const q = robot.joints.map((joint) => joint.min + rng() * (joint.max - joint.min))
    const hits = selfPairs(robot, q)
    if (hits.length > 0) hitCount += 1
    for (const hit of new Set(hits)) pairCounts.set(hit, (pairCounts.get(hit) ?? 0) + 1)
  }

  const state = createInitialWorkcellState(WORKCELL)
  const placed = getWorkpieceRestPose(WORKCELL).placed
  const plan = planWorkcellMotion({
    robot,
    cell: WORKCELL,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: state.activeWorkpieceId ?? '',
    target: { position: [...placed] as Vec3, quaternion: yawQuaternion(degToRad(WORKCELL.target.yawDeg)) },
    startJoints: robot.homeJointsDeg.map(degToRad),
    homeJoints: robot.homeJointsDeg.map(degToRad),
  })
  let maxFold: number | null = null
  let planSummary: unknown
  if (plan.ok) {
    maxFold = 0
    for (const sample of plan.sequence.samples) {
      maxFold = Math.max(maxFold, elbowFold(robot, sample.joints))
    }
    planSummary = {
      ok: true,
      steps: plan.sequence.steps.length,
      samples: plan.sequence.samples.length,
      duration: Number(plan.sequence.duration.toFixed(3)),
      validated: plan.sequence.diagnostics.validated,
      maxElbowFoldDeg: Number(maxFold.toFixed(2)),
    }
  } else {
    planSummary = { ok: false, code: plan.error.code, detail: plan.error.detail }
  }

  audit[robot.id] = {
    dof: robot.dof,
    homeDeg: robot.homeJointsDeg,
    homeSelfHits: selfPairs(robot, robot.homeJointsDeg.map(degToRad)),
    elbowAnyPositiveDeg: elbowAnyPositive?.deg ?? null,
    elbowAnyNegativeDeg: elbowAnyNegative?.deg ?? null,
    elbowAnyPositivePairs: elbowAnyPositive?.pairs ?? [],
    elbowAnyNegativePairs: elbowAnyNegative?.pairs ?? [],
    elbowUpperForearmPositiveDeg: elbowPairPositive?.deg ?? null,
    elbowUpperForearmNegativeDeg: elbowPairNegative?.deg ?? null,
    wristJoint,
    wristPositiveFirstHitDeg: wristPositive?.deg ?? null,
    wristPositivePairs: wristPositive?.pairs ?? [],
    wristNegativeFirstHitDeg: wristNegative?.deg ?? null,
    wristNegativePairs: wristNegative?.pairs ?? [],
    randomSamples: sampleCount,
    randomSelfHitConfigs: hitCount,
    randomSelfHitRate: Number((hitCount / sampleCount).toFixed(3)),
    randomPairCounts: Object.fromEntries([...pairCounts.entries()].sort((a, b) => b[1] - a[1])),
    defaultPlan: planSummary,
  }
}

console.log(JSON.stringify(audit, null, 2))
