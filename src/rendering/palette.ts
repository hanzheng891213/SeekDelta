import { Color } from 'three'

export type ThemeName = 'blueprint' | 'paper'

export interface ScenePalette {
  stageBg: string
  stageFg: string
  stageAccent: string
  robot: string
  robotSecondary: string
  robotJoint: string
  robotAccent: string
  metal: string
  rubber: string
  belt: string
  beltRib: string
  workpiece: string
  workpieceEmissive: string
  target: string
  targetDim: string
  hazard: string
  hazardInk: string
  bin: string
  binInside: string
  benchTop: string
  benchEdge: string
  benchFrame: string
  floor: string
  grid: string
  gridMajor: string
  area: string
  areaFill: string
  obstacle: string
  axisX: string
  axisY: string
  axisZ: string
  label: string
  labelMuted: string
  white: string
  shadow: string
}

export type PaletteKey = keyof ScenePalette

interface ThemeFallback {
  stageBg: string
  stageFg: string
  stageAccent: string
  robot: string
  highlight: string
}

const FALLBACK: Record<ThemeName, ThemeFallback> = {
  blueprint: {
    stageBg: '#06171B',
    stageFg: '#ECF4FF',
    stageAccent: '#55D6E6',
    robot: '#D8E7F8',
    highlight: '#4CF3FF',
  },
  paper: {
    stageBg: '#11110E',
    stageFg: '#F4F1E7',
    stageAccent: '#67B397',
    robot: '#ECE8DD',
    highlight: '#E6FF3A',
  },
}

function mixHex(a: string, b: string, t: number): string {
  const parse = (value: string): [number, number, number] | null => {
    const clean = value.trim().replace('#', '')
    const expanded = clean.length === 3 ? clean.split('').map((part) => part + part).join('') : clean
    if (!/^[0-9a-fA-F]{6}$/.test(expanded)) return null
    const number = Number.parseInt(expanded, 16)
    return [(number >> 16) & 255, (number >> 8) & 255, number & 255]
  }
  const first = parse(a)
  const second = parse(b)
  if (!first || !second) {
    return `#${new Color(a).lerp(new Color(b), t).getHexString()}`
  }
  const channels = first.map((channel, index) =>
    Math.round(channel + (second[index] - channel) * t)
      .toString(16)
      .padStart(2, '0'),
  )
  return `#${channels.join('')}`
}

/**
 * 从目录下的 css/theme-blueprint.css 与 css/theme-paper.css 读取语义 token，
 * 再派生 3D 材质色。画面始终处于暗色舞台，强调与目标色随主题整组切换。
 */
export function resolveScenePalette(theme: ThemeName): ScenePalette {
  const fallback = FALLBACK[theme]
  const style = typeof document !== 'undefined' ? getComputedStyle(document.documentElement) : null
  const read = (token: string, fallbackValue: string): string => style?.getPropertyValue(token).trim() || fallbackValue

  const stageBg = read('--stage-bg', fallback.stageBg)
  const stageFg = read('--stage-fg', fallback.stageFg)
  const stageAccent = read('--stage-accent', fallback.stageAccent)
  const robotMain = read('--stage-robot', fallback.robot)
  const warning = theme === 'blueprint' ? read('--color-warning-solid', '#E7B84A') : read('--color-highlight', fallback.highlight)

  return {
    stageBg,
    stageFg,
    stageAccent,
    robot: robotMain,
    robotSecondary: mixHex(robotMain, stageBg, 0.3),
    robotJoint: mixHex(robotMain, '#02060A', 0.8),
    robotAccent: stageAccent,
    metal: mixHex(robotMain, stageBg, 0.48),
    rubber: mixHex(stageBg, robotMain, 0.06),
    belt: mixHex(stageBg, robotMain, 0.09),
    beltRib: mixHex(stageBg, stageAccent, 0.24),
    workpiece: mixHex(stageAccent, robotMain, 0.1),
    workpieceEmissive: stageAccent,
    target: warning,
    targetDim: mixHex(warning, stageBg, 0.48),
    hazard: warning,
    hazardInk: theme === 'blueprint' ? '#071018' : '#11110E',
    bin: mixHex(robotMain, stageBg, 0.7),
    binInside: mixHex(stageBg, robotMain, 0.12),
    benchTop: mixHex(robotMain, stageBg, 0.8),
    benchEdge: mixHex(robotMain, stageBg, 0.28),
    benchFrame: mixHex(robotMain, stageBg, 0.62),
    floor: mixHex(stageBg, '#000000', 0.25),
    grid: mixHex(stageBg, stageAccent, 0.16),
    gridMajor: mixHex(stageBg, stageAccent, 0.32),
    area: stageAccent,
    areaFill: mixHex(stageBg, stageAccent, 0.07),
    obstacle: mixHex(robotMain, stageBg, 0.75),
    axisX: stageAccent,
    axisY: stageFg,
    axisZ: warning,
    label: stageFg,
    labelMuted: mixHex(stageFg, stageBg, 0.36),
    white: '#FFFFFF',
    shadow: '#000000',
  }
}
