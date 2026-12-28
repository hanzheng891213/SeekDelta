/**
 * V2.0 G04 · 手动抓取示教领域模型。
 *
 * 人工给定：夹持对面宽度、夹爪目标开度、夹持工具四元数、抓取中心、接近方向与安全间隙。
 * 这里只做“可入参”的静态校验（开度是否在夹爪范围、开度是否与宽度匹配、四元数 / 方向是否有效），
 * 真正的 IK、碰撞、接近 / 脱离与整体验证仍由规划器 / 验证器执行，人工示教不绕过任何检查。
 */
import { gripperApertureForWidth, type RobotDefinition } from './robot'
import type { Quat, Vec3 } from './math'

export const MANUAL_GRASP_VERSION = 'seekdelta.manual-grasp/1'
/** 目标开度与按宽度推导开度的允许偏差（占满开度的比例）。 */
export const MANUAL_GRASP_APERTURE_TOLERANCE = 0.02

export interface ManualGraspTeaching {
  /** 示教条目 ID（写入候选 / 诊断，便于追溯原值与新值）。 */
  id: string
  label?: string
  /** 夹持对面宽度（m）——用于按夹爪模型推导应有开度。 */
  width: number
  /** 夹爪目标开度（0..1，沿用领域层归一化约定）。 */
  aperture: number
  /** 抓取时工具坐标系姿态（四元数 x,y,z,w）。 */
  toolQuaternion: Quat
  /** 抓取中心（TCP 目标，世界坐标 / 米）；缺省取活动工件中心。 */
  graspPosition?: Vec3
  /** 接近方向（单位向量，从该方向靠近抓取点）；缺省 +Y（自上而下）。 */
  approachDir?: Vec3
  /** 接近 / 脱离安全间隙（m）；缺省沿用规划器 clearance 列表。 */
  clearance?: number
  /** 可选的放置工具姿态覆盖（人工指定放置时的工具朝向；缺省由抓取姿态与目标姿态推导）。 */
  placeToolQuaternion?: Quat
}

export interface ManualGraspIssue {
  field: string
  code: 'aperture-width-range' | 'aperture-mismatch' | 'quaternion-invalid' | 'direction-invalid' | 'clearance-invalid' | 'width-invalid'
  message: string
}

export interface ManualGraspValidation {
  ok: boolean
  issues: ManualGraspIssue[]
  /** 按 `width` 从夹爪模型推导的应有开度（宽度超范围时为 null）。 */
  expectedAperture: number | null
  ruleVersion: string
}

function finite(value: unknown): value is number {
  return typeof value === 'number' && Number.isFinite(value)
}

/** 校验手动示教输入；错误开度（过小 / 过大 / 与宽度不匹配）在此被拒绝。 */
export function validateManualGraspTeaching(
  robot: RobotDefinition,
  teaching: ManualGraspTeaching,
): ManualGraspValidation {
  const issues: ManualGraspIssue[] = []
  let expectedAperture: number | null = null

  if (!finite(teaching.width) || teaching.width <= 0) {
    issues.push({ field: 'width', code: 'width-invalid', message: `夹持宽度必须为正数（收到 ${String(teaching.width)}）` })
  } else {
    expectedAperture = gripperApertureForWidth(robot, teaching.width)
    if (expectedAperture === null) {
      issues.push({
        field: 'width',
        code: 'aperture-width-range',
        message: `夹持宽度 ${(teaching.width * 1000).toFixed(1)} mm 超出 ${robot.shortName} 夹爪开度范围`,
      })
    }
  }

  if (!finite(teaching.aperture) || teaching.aperture <= 0 || teaching.aperture > 1) {
    issues.push({ field: 'aperture', code: 'aperture-mismatch', message: `目标开度必须位于 (0, 1]（收到 ${String(teaching.aperture)}）` })
  } else if (expectedAperture !== null && Math.abs(teaching.aperture - expectedAperture) > MANUAL_GRASP_APERTURE_TOLERANCE) {
    issues.push({
      field: 'aperture',
      code: 'aperture-mismatch',
      message: `目标开度 ${teaching.aperture.toFixed(3)} 与夹持宽度 ${(teaching.width * 1000).toFixed(1)} mm 对应的开度 ${expectedAperture.toFixed(3)} 不匹配（容差 ±${MANUAL_GRASP_APERTURE_TOLERANCE}）；夹爪会夹空或撞到工件`,
    })
  }

  const q = teaching.toolQuaternion
  if (!Array.isArray(q) || q.length !== 4 || !q.every(finite)) {
    issues.push({ field: 'toolQuaternion', code: 'quaternion-invalid', message: '工具四元数必须是 4 个有限数（x,y,z,w）' })
  } else {
    const norm = Math.hypot(q[0], q[1], q[2], q[3])
    if (Math.abs(norm - 1) > 0.01) {
      issues.push({ field: 'toolQuaternion', code: 'quaternion-invalid', message: `工具四元数未归一化（|q|=${norm.toFixed(4)}）` })
    }
  }

  const dir = teaching.approachDir
  if (dir !== undefined) {
    if (!Array.isArray(dir) || dir.length !== 3 || !dir.every(finite) || Math.hypot(dir[0], dir[1], dir[2]) < 0.5) {
      issues.push({ field: 'approachDir', code: 'direction-invalid', message: '接近方向必须是非零三维向量' })
    }
  }
  if (teaching.clearance !== undefined && (!finite(teaching.clearance) || teaching.clearance < 0)) {
    issues.push({ field: 'clearance', code: 'clearance-invalid', message: '安全间隙必须为非负有限数' })
  }

  return { ok: issues.length === 0, issues, expectedAperture, ruleVersion: MANUAL_GRASP_VERSION }
}

function multiply(a: Quat, b: Quat): Quat {
  const [ax, ay, az, aw] = a
  const [bx, by, bz, bw] = b
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ]
}

function invert(q: Quat): Quat {
  const norm = q[0] ** 2 + q[1] ** 2 + q[2] ** 2 + q[3] ** 2
  if (!(norm > 1e-12)) return [0, 0, 0, 1]
  return [-q[0] / norm, -q[1] / norm, -q[2] / norm, q[3] / norm]
}

/**
 * 反推“让放置工具姿态 = 期望 qToolPlace”的抓取工具姿态：
 * 规划器放置姿态公式 `qToolPlace = targetQ × qObjectPick⁻¹ × qToolPick`，
 * 因此 `qToolPick = qObjectPick × targetQ⁻¹ × qToolPlace`。
 */
export function deriveManualGraspToolQuaternion(
  qObjectPick: Quat,
  targetQuaternion: Quat,
  qToolPlace: Quat,
): Quat {
  return multiply(multiply(qObjectPick, invert(targetQuaternion)), qToolPlace)
}
