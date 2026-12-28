import { Matrix4, Quaternion, Vector3 } from 'three'
import { assetDefinition, type AssetInstance } from '../domain/assets'
import type { Quat, Vec3 } from '../domain/math'
import { gripperApertureForWidth, type RobotDefinition } from '../domain/robot'
import { quatFromTuple, quatToTuple } from './math'

/**
 * V2.0-2B 有限抓取候选（仅稳定长方体）。
 *
 * - 标准竖直策略（tool-down，对正放工件）保持原样，不由此模块生成。
 * - 非正放的长方体按实际四元数枚举有限候选：上方接近、可夹持对面（局部轴）、
 *   偏航（由夹持轴 / 接近轴组合给出）与夹持深度（沿接近方向的 TCP 偏移）。
 * - 每个候选只是「待检查」的位姿假设，不是已通过的抓取：开度、预抓取 IK、接近路径、
 *   闭合、抬升等仍由 planner 的真实检查逐项筛选。
 */
export const GRASP_SEARCH_VERSION = 'seekdelta.grasp-search/1' as const

export type GraspCandidateStrategy = 'top-approach' | 'side-approach'

export interface GraspCandidate {
  id: string
  order: number
  strategy: GraspCandidateStrategy
  closingAxis: 0 | 1 | 2
  approachAxis: 0 | 1 | 2
  approachSign: 1 | -1
  /** 沿接近方向（外法向）的 TCP 偏移（m）；正 = 更浅（离物体中心更远）。 */
  depthOffset: number
  /** 被夹持对面之间的宽度（m）。 */
  width: number
  aperture: number
  toolQuaternion: Quat
  graspPosition: Vec3
  /** 从物体中心指向预抓取位的单位方向。 */
  approachDir: Vec3
}

export interface GraspCandidateRejection {
  strategy: GraspCandidateStrategy | 'standard'
  closingAxis: 0 | 1 | 2 | null
  approachAxis: 0 | 1 | 2 | null
  approachSign: 1 | -1 | null
  reason: string
}

export interface GraspCandidateSearch {
  version: typeof GRASP_SEARCH_VERSION
  strategy: 'standard-upright' | 'finite-box' | 'unsupported'
  candidates: GraspCandidate[]
  rejections: GraspCandidateRejection[]
  notes: string[]
  /** 实际尝试结果（按尝试顺序）；候选本身只是位姿假设。 */
  attempts?: Array<{ candidateId: string; order: number; outcome: string; detail: string }>
}

const AXIS_NAMES = ['X', 'Y', 'Z'] as const

function localAxis(quaternion: Quat, index: number): Vec3 {
  const base = index === 0 ? new Vector3(1, 0, 0) : index === 1 ? new Vector3(0, 1, 0) : new Vector3(0, 0, 1)
  const rotated = base.applyQuaternion(quatFromTuple(quaternion)).normalize()
  return [rotated.x, rotated.y, rotated.z]
}

function dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

function cross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

function normalize(v: Vec3): Vec3 | null {
  const length = Math.hypot(v[0], v[1], v[2])
  if (length < 1e-9) return null
  return [v[0] / length, v[1] / length, v[2] / length]
}

function negate(v: Vec3): Vec3 {
  return [-v[0], -v[1], -v[2]]
}

/**
 * 工具坐标系：局部 +X = 工具前进方向（腕 → TCP），局部 +Z = 两指开合方向。
 * 与 `toolDownQuaternion` 的约定一致（tool-down 时 +X → 世界 -Y，+Z 保持世界 +Z）。
 */
export function toolQuaternionFromBasis(forward: Vec3, closingAxis: Vec3): Quat | null {
  const x = normalize(forward)
  const z = normalize(closingAxis)
  if (!x || !z) return null
  if (Math.abs(dot(x, z)) > 1e-5) return null
  const y = normalize(cross(z, x))
  if (!y) return null
  const matrix = new Matrix4().makeBasis(new Vector3(...x), new Vector3(...y), new Vector3(...z))
  const q = new Quaternion().setFromRotationMatrix(matrix)
  return quatToTuple(q)
}

const DEPTH_OFFSETS = [0, 0.006, -0.006] as const
const MAX_CANDIDATES = 18

export function searchBoxGraspCandidates(input: {
  robot: RobotDefinition
  active: AssetInstance
  maxCandidates?: number
}): GraspCandidateSearch {
  const { robot, active } = input
  const definition = assetDefinition(active.kind)
  const limit = input.maxCandidates ?? MAX_CANDIDATES
  const notes: string[] = []
  const rejections: GraspCandidateRejection[] = []
  if (definition.shape !== 'box') {
    return {
      version: GRASP_SEARCH_VERSION,
      strategy: 'unsupported',
      candidates: [],
      rejections,
      notes: [`${definition.kind} 非长方体，有限候选策略不适用；需要人工示教`],
    }
  }
  const axes = [localAxis(active.quaternion, 0), localAxis(active.quaternion, 1), localAxis(active.quaternion, 2)]
  const widths = definition.dims
  const candidates: GraspCandidate[] = []
  let order = 0

  const pushCandidate = (
    strategy: GraspCandidateStrategy,
    closingAxis: 0 | 1 | 2,
    approachAxis: 0 | 1 | 2,
    approachSign: 1 | -1,
    approachDir: Vec3,
    aperture: number,
    depthOffset: number,
  ): void => {
    if (candidates.length >= limit) return
    const q = toolQuaternionFromBasis(negate(approachDir), axes[closingAxis])
    if (!q) return
    const halfExtentAlongApproach = widths[approachAxis] / 2
    // 夹持深度偏移不得把 TCP 移到物体本体之外太多。
    const boundedOffset = Math.max(-halfExtentAlongApproach * 0.6, Math.min(halfExtentAlongApproach * 0.6, depthOffset))
    const graspPosition: Vec3 = [
      active.position[0] + approachDir[0] * boundedOffset,
      active.position[1] + approachDir[1] * boundedOffset,
      active.position[2] + approachDir[2] * boundedOffset,
    ]
    candidates.push({
      id: `${strategy}-c${closingAxis + 1}-a${approachAxis + 1}${approachSign > 0 ? '+' : '-'}-d${Math.round(boundedOffset * 1000)}`,
      order,
      strategy,
      closingAxis,
      approachAxis,
      approachSign,
      depthOffset: boundedOffset,
      width: widths[closingAxis],
      aperture,
      toolQuaternion: q,
      graspPosition,
      approachDir,
    })
    order += 1
  }

  const apertureFor = (axis: 0 | 1 | 2): number | null => {
    const aperture = gripperApertureForWidth(robot, widths[axis])
    if (aperture === null) {
      rejections.push({
        strategy: 'side-approach',
        closingAxis: axis,
        approachAxis: null,
        approachSign: null,
        reason: `跨 ${AXIS_NAMES[axis]} 轴对面宽度 ${widths[axis].toFixed(3)} m 超出 ${robot.shortName} 夹爪开度范围`,
      })
    }
    return aperture
  }

  // 1) 上方接近（世界 +Y 方向进入）：按可夹持对面枚举偏航；仅当该对面轴接近水平时有意义。
  const topDir: Vec3 = [0, 1, 0]
  for (const closing of [0, 1, 2] as const) {
    if (Math.abs(dot(axes[closing], topDir)) > 0.7) continue
    const aperture = apertureFor(closing)
    if (aperture === null) continue
    for (const depth of DEPTH_OFFSETS) pushCandidate('top-approach', closing, 1, 1, topDir, aperture, depth)
  }

  // 2) 侧向接近：沿局部轴被旋到水平的方向进入（正反两向），夹持另一个可夹对面。
  for (const approachAxis of [0, 1, 2] as const) {
    if (Math.abs(dot(axes[approachAxis], [0, 1, 0])) > 0.3) continue
    const base = axes[approachAxis]
    for (const sign of [1, -1] as const) {
      const approachDir: Vec3 = [base[0] * sign, base[1] * sign, base[2] * sign]
      for (const closing of [0, 1, 2] as const) {
        if (closing === approachAxis) continue
        const aperture = apertureFor(closing)
        if (aperture === null) continue
        for (const depth of DEPTH_OFFSETS) {
          pushCandidate('side-approach', closing, approachAxis, sign, approachDir, aperture, depth)
        }
      }
    }
  }

  if (candidates.length === 0) {
    notes.push('长方体在当前姿态 / 开度下没有可枚举的夹持对面或接近方向；需要人工示教')
  } else {
    notes.push(
      `枚举有限候选 ${candidates.length} 个（上限 ${limit}）：上方接近 ${candidates.filter((c) => c.strategy === 'top-approach').length}，侧向接近 ${candidates.filter((c) => c.strategy === 'side-approach').length}`,
    )
  }
  return { version: GRASP_SEARCH_VERSION, strategy: 'finite-box', candidates, rejections, notes }
}
