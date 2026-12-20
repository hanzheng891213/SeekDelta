/**
 * 走查脚本共用的场景常量与视觉探针区域。
 *
 * - 场景常量来自 WORKCELL / cell.ts 的契约值（基座、台面、工件半高、目标圆环几何）。
 * - 视觉区域是 1440×900 / DPR=1 截图下的图像像素框，按默认 ISO / TOP 相机投影换算；
 *   集成后按实际渲染几何校准区域（只调区域，不放宽业务断言）。
 * - 滚轮方向符号按 WorkcellScene 的 wheel 实现校准；可用环境变量临时覆盖验证。
 */
export const SCENE = {
  BASE: { x: -0.58, y: 0.96, z: 0.08 },
  TABLE_TOP: 0.78,
  CUBE_HALF: 0.026,
  RING_RADIUS: 0.071,
  RING_OFFSET_Y: -0.026 + 0.004,
  /** 向上滚轮（deltaY < 0）时 yaw 增量符号：+1 → +15°，-1 → -15°。 */
  WHEEL_UP_YAW_SIGN: Number(process.env.WALK_WHEEL_YAW_SIGN || 1),
  /** Shift+向上滚轮时 roll 增量符号。 */
  WHEEL_UP_ROLL_SIGN: Number(process.env.WALK_WHEEL_ROLL_SIGN || 1),
}

export const VISUAL = {
  /** 选中工作台无遮罩：桌腿/台面左前区域（避开机器人、目标箭头、皮带）。 */
  workbenchMaskRegion: { x: 320, y: 520, w: 330, h: 200 },
  /** 选中机械臂无遮罩：机械臂主体区域（避开目标箭头与料箱）。 */
  robotMaskRegion: { x: 500, y: 240, w: 160, h: 190 },
  /** TOP 视下料箱内底区域（阴影/共面稳定性 + 条纹检查；1.5 m 台面 TOP 相机）。 */
  binTopViewRegion: { x: 560, y: 280, w: 135, h: 105 },
  /** ISO 下作业区标签（SAFE WORK ENVELOPE / A-01）区域：播放中应隐藏。 */
  workAreaLabelRegion: { x: 390, y: 635, w: 140, h: 50 },
  /** ISO 下目标悬浮箭头区域（默认传送带目标上方 y≈377–420；下缘 422 避开料箱顶边）：目标色像素质心应居中于圆环。 */
  targetArrowRegion: { x: 660, y: 364, w: 64, h: 58 },
  /** 箭头本体紧致区域（683..700 × 377..419）：原始平均亮度用于闪烁判定（不受颜色阈值影响）。 */
  targetArrowCoreRegion: { x: 683, y: 377, w: 18, h: 43 },
  /** ISO 下目标标签区域（T-01 / TARGET 位于 (692,358) 附近）：播放中应保持可见。 */
  targetLabelRegion: { x: 636, y: 350, w: 100, h: 30 },
  /** 障碍物 O-01 及其标签区域（旋转后检查标签世界朝上、不穿模）。 */
  obstacleLabelRegion: { x: 720, y: 375, w: 90, h: 90 },
}
