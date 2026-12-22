import type { RobotDefinition } from './robot'

export type Point2 = readonly [number, number]

/**
 * 6R 基准尺寸（m）。robotRig 用它们把轮廓按关节偏移等比缩放；
 * collision 用同一组基准重建凸包，保证“看见的连杆”和“碰撞体”不各画一套。
 */
export const BASE6R = {
  upper: 0.41,
  forearm: 0.355,
  wrist: 0.115,
  pitch: 0.085,
  tool: 0.115,
  shoulderY: 0.34,
  gripperTip: 0.117,
} as const

/** 肘端收窄参数：靠近肘关节的连杆外形变薄，让 120° 折叠时外壳不再互穿。 */
export const ELBOW_TIP_TAPER_LENGTH = 0.18
export const ELBOW_TIP_SCALE = 0.18

function taperElbowTip(profile: readonly Point2[], jointX: number): Point2[] {
  return profile.map(([x, y]) => {
    const distance = Math.abs(jointX - x)
    const ratio = Math.min(1, Math.max(0, distance / ELBOW_TIP_TAPER_LENGTH))
    const widthScale = ELBOW_TIP_SCALE + (1 - ELBOW_TIP_SCALE) * ratio
    return [x, y * widthScale] as Point2
  })
}

/** 大臂外壳轮廓（x 沿臂向，y 为宽度；肘端已收窄，渲染与碰撞共用）。 */
export const UPPER_ARM_PROFILE: readonly Point2[] = taperElbowTip(
  [
    [0.03, -0.068],
    [0.085, -0.092],
    [0.175, -0.082],
    [0.285, -0.059],
    [0.365, -0.045],
    [0.397, -0.02],
    [0.397, 0.02],
    [0.365, 0.045],
    [0.285, 0.059],
    [0.175, 0.082],
    [0.085, 0.092],
    [0.03, 0.068],
    [0.008, 0.03],
    [0.008, -0.03],
  ],
  0.41,
)

/** 小臂外壳轮廓（x 从肘部向腕部；肘端已收窄，渲染与碰撞共用）。 */
export const FOREARM_PROFILE: readonly Point2[] = taperElbowTip(
  [
    [0.022, -0.052],
    [0.065, -0.07],
    [0.145, -0.065],
    [0.245, -0.054],
    [0.318, -0.04],
    [0.342, -0.022],
    [0.342, 0.022],
    [0.318, 0.04],
    [0.245, 0.054],
    [0.145, 0.065],
    [0.065, 0.07],
    [0.022, 0.052],
    [0.002, 0.026],
    [0.002, -0.026],
  ],
  0,
)

export interface LinkProfileScale {
  upperThickness: number
  forearmThickness: number
}

/**
 * 四套机械臂的连杆厚度系数。必须与 robotRig 中各 addUpperArm / addForearm 的 t 参数一致；
 * robotRig 也直接读取这里，避免两处常量漂移。
 */
export function linkProfileScale(robot: RobotDefinition): LinkProfileScale {
  switch (robot.family) {
    case '3r-level':
      return { upperThickness: 0.8, forearmThickness: 0.8 }
    case '7r':
      return { upperThickness: 0.94, forearmThickness: 0.86 }
    case '6r-wide':
      return { upperThickness: 1.08, forearmThickness: 1.08 }
    default:
      return { upperThickness: 1, forearmThickness: 1 }
  }
}

/**
 * 相邻铰接连杆共享关节处的“结构遮挡半径”：关节壳体绕轴旋转，半径以内的外形重叠
 * 被关节鼓包遮挡，不是可见穿模。该值取自 robotRig 同一关节的 addElbowHousing /
 * addWristPitch / addPassiveHub 尺寸（含最外圈密封环）。
 * 非俯仰（滚转）关节返回 0：它们不改变相对折叠关系。
 */
export function jointHousingRadius(robot: RobotDefinition, chainJointIndex: number): number {
  switch (robot.family) {
    case '3r-level':
      if (chainJointIndex === 1) return 0.092 * 0.8
      if (chainJointIndex === 2) return 0.0775 * 0.8
      // 被动调平腕的轴承座 + 横向凸台的最大径向包络。
      if (chainJointIndex === 3) return 0.063
      return 0
    case '7r':
      if (chainJointIndex === 1) return 0.092 * 0.9
      if (chainJointIndex === 2) return 0.0775 * 0.88
      if (chainJointIndex === 3) return 0.0775 * 0.72
      if (chainJointIndex === 5) return 0.052 * 0.85
      return 0
    case '6r-wide':
      if (chainJointIndex === 1) return 0.092 * 1.08
      if (chainJointIndex === 2) return 0.0775 * 1.08
      if (chainJointIndex === 4) return 0.052 * 1.08
      return 0
    default:
      if (chainJointIndex === 1) return 0.092
      if (chainJointIndex === 2) return 0.0775
      if (chainJointIndex === 4) return 0.052
      return 0
  }
}
