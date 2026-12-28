export type ThemeName = 'blueprint' | 'paper'

/**
 * 三维材质角色 → 主题 token 的唯一映射。
 * 色值只存在于 css/theme.css；这里只记录“哪个材质读取哪个 token”。
 */
export const SCENE_PALETTE_TOKENS = {
  stageBg: '--scene-stage-bg',
  stageFg: '--scene-stage-fg',
  stageAccent: '--scene-stage-accent',
  robot: '--scene-robot',
  robotSecondary: '--scene-robot-secondary',
  robotJoint: '--scene-robot-joint',
  robotAccent: '--scene-robot-accent',
  metal: '--scene-metal',
  rubber: '--scene-rubber',
  belt: '--scene-belt',
  beltRib: '--scene-belt-rib',
  workpiece: '--scene-workpiece',
  workpieceEmissive: '--scene-workpiece-emissive',
  assetAlt: '--scene-asset-alt',
  assetWarm: '--scene-asset-warm',
  selection: '--scene-selection',
  invalid: '--scene-invalid',
  target: '--scene-target',
  targetDim: '--scene-target-dim',
  trajectory: '--scene-trajectory',
  trajectoryHalo: '--scene-trajectory-halo',
  trajectoryUnvalidated: '--scene-trajectory-unvalidated',
  trajectoryVerified: '--scene-trajectory-verified',
  lastValid: '--scene-last-valid',
  failedTarget: '--scene-failed-target',
  diagnostic: '--scene-diagnostic',
  workspace: '--scene-workspace',
  hazard: '--scene-hazard',
  hazardInk: '--scene-hazard-ink',
  bin: '--scene-bin',
  binInside: '--scene-bin-inside',
  benchTop: '--scene-bench-top',
  benchEdge: '--scene-bench-edge',
  benchFrame: '--scene-bench-frame',
  floor: '--scene-floor',
  grid: '--scene-grid',
  gridMajor: '--scene-grid-major',
  area: '--scene-area',
  areaFill: '--scene-area-fill',
  obstacle: '--scene-obstacle',
  label: '--scene-label',
  labelMuted: '--scene-label-muted',
  white: '--scene-white',
  shadow: '--scene-shadow',
  keyLight: '--scene-key-light',
} as const

export type PaletteKey = keyof typeof SCENE_PALETTE_TOKENS
export type ScenePalette = Record<PaletteKey, string>

/**
 * 读取当前 <html data-theme> 下的三维主题。
 * 不在运行时混色，也不提供硬编码回退；缺少 token 时直接报出变量名，便于定位主题契约缺口。
 */
export function resolveScenePalette(): ScenePalette {
  if (typeof document === 'undefined') {
    throw new Error('resolveScenePalette 只能在浏览器文档中读取主题')
  }
  const style = getComputedStyle(document.documentElement)
  const palette = {} as ScenePalette
  for (const key of Object.keys(SCENE_PALETTE_TOKENS) as PaletteKey[]) {
    const token = SCENE_PALETTE_TOKENS[key]
    const value = style.getPropertyValue(token).trim()
    if (!value) throw new Error(`主题缺少三维 token：${token}`)
    palette[key] = value
  }
  return palette
}
