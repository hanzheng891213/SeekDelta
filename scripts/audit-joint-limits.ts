/**
 * 关节限位与可移动区间审计（固定场景，非渲染）。
 *
 * 运行：npx tsx scripts/audit-joint-limits.ts
 * 方法：从安全位出发只改变一个关节，沿 ± 方向每 0.5° 检查同一套运行期碰撞守卫
 * （自碰撞 + 固定环境 + 初始工件/障碍物），直到首次碰撞；该检查不套用数值限位。
 * 目的：找出“数值限位比实际无碰撞区间更窄”的关节，作为放宽限位的复查依据。
 */
import { createInitialWorkcellState } from '../src/domain/assets'
import { WORKCELL } from '../src/domain/cell'
import { degToRad, radToDeg } from '../src/domain/math'
import { ROBOT_CATALOG } from '../src/domain/robot'
import { buildStaticColliders, inspectArmCollisions } from '../src/simulation/collision'

const state = createInitialWorkcellState(WORKCELL)
const staticColliders = buildStaticColliders(WORKCELL)
const assets = [...state.workpieces, ...state.obstacles]
const activeId = state.activeWorkpieceId ?? ''
const report: Record<string, unknown> = {}

for (const robot of ROBOT_CATALOG) {
  const home = robot.homeJointsDeg.map(degToRad)
  const rows: unknown[] = []
  for (let jointIndex = 0; jointIndex < robot.joints.length; jointIndex += 1) {
    const joint = robot.joints[jointIndex]
    const freeAt = (degrees: number): { free: boolean; pairs: string[] } => {
      const candidate = [...home]
      candidate[jointIndex] = degToRad(degrees)
      const hits = inspectArmCollisions({
        robot,
        cell: WORKCELL,
        joints: candidate,
        aperture: 1,
        assets,
        staticColliders,
        ignoreStaticIds: ['robot-base'],
        ignoreGripperAssetIds: [activeId],
      })
      return { free: hits.length === 0, pairs: [...new Set(hits.map((hit) => `${hit.source}×${hit.targetId}`))] }
    }
    const homeDeg = radToDeg(home[jointIndex])
    let low = homeDeg
    let lowBlock: string[] = []
    for (let degrees = homeDeg; degrees >= -180; degrees -= 0.5) {
      const result = freeAt(degrees)
      if (!result.free) {
        lowBlock = result.pairs
        break
      }
      low = degrees
    }
    let high = homeDeg
    let highBlock: string[] = []
    for (let degrees = homeDeg; degrees <= 180; degrees += 0.5) {
      const result = freeAt(degrees)
      if (!result.free) {
        highBlock = result.pairs
        break
      }
      high = degrees
    }
    const configuredMin = Math.round(radToDeg(joint.min))
    const configuredMax = Math.round(radToDeg(joint.max))
    rows.push({
      joint: joint.id,
      homeDeg: Number(homeDeg.toFixed(1)),
      configuredMinDeg: configuredMin,
      configuredMaxDeg: configuredMax,
      collisionFreeMinDeg: Number(low.toFixed(1)),
      collisionFreeMaxDeg: Number(high.toFixed(1)),
      blockedBelowBy: lowBlock,
      blockedAboveBy: highBlock,
      collisionGuardBlocksBeforeNumericLimit: low > configuredMin + 0.25 || high < configuredMax - 0.25,
      freeSpaceExceedsNumericLimit: low < configuredMin - 0.25 || high > configuredMax + 0.25,
    })
  }
  report[robot.id] = rows
}

console.log(JSON.stringify(report, null, 2))
