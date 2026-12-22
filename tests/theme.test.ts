import { existsSync, readFileSync, readdirSync, statSync } from 'node:fs'
import { join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { describe, expect, it } from 'vitest'
import { SCENE_PALETTE_TOKENS } from '../src/rendering/palette'

const root = fileURLToPath(new URL('..', import.meta.url))
const themeCss = readFileSync(join(root, 'css', 'theme.css'), 'utf8')

type Rgba = { r: number; g: number; b: number; a: number }

function block(name: 'blueprint' | 'paper'): string {
  const start = themeCss.indexOf(`html[data-theme="${name}"] {`)
  expect(start).toBeGreaterThanOrEqual(0)
  const end = themeCss.indexOf('\n}', start)
  expect(end).toBeGreaterThan(start)
  return themeCss.slice(start, end)
}

function parseTokens(name: 'blueprint' | 'paper'): Map<string, string> {
  const body = block(name).replace(/\/\*[\s\S]*?\*\//g, '')
  return new Map([...body.matchAll(/--([\w-]+):\s*([^;]+);/g)].map((match) => [match[1], match[2].trim()]))
}

function resolveToken(tokens: Map<string, string>, name: string): string {
  const seen = new Set<string>()
  let value = tokens.get(name)
  while (value) {
    const alias = /^var\(--([\w-]+)\)$/.exec(value)
    if (!alias) return value
    expect(seen.has(alias[1])).toBe(false)
    seen.add(alias[1])
    value = tokens.get(alias[1])
  }
  throw new Error(`主题缺少 token：${name}`)
}

function parseColor(value: string): Rgba {
  const raw = value.trim()
  if (raw.startsWith('#')) {
    let hex = raw.slice(1)
    if (hex.length === 3) hex = hex.split('').map((part) => part + part).join('')
    if (hex.length === 8) {
      return {
        r: parseInt(hex.slice(0, 2), 16),
        g: parseInt(hex.slice(2, 4), 16),
        b: parseInt(hex.slice(4, 6), 16),
        a: parseInt(hex.slice(6, 8), 16) / 255,
      }
    }
    if (hex.length === 6) {
      return {
        r: parseInt(hex.slice(0, 2), 16),
        g: parseInt(hex.slice(2, 4), 16),
        b: parseInt(hex.slice(4, 6), 16),
        a: 1,
      }
    }
  }
  const rgba = /^rgba?\(\s*([\d.]+)[,\s]+([\d.]+)[,\s]+([\d.]+)(?:[,\s/]+([\d.]+))?\s*\)$/.exec(raw)
  if (rgba) {
    return {
      r: Number(rgba[1]),
      g: Number(rgba[2]),
      b: Number(rgba[3]),
      a: rgba[4] === undefined ? 1 : Number(rgba[4]),
    }
  }
  throw new Error(`无法解析主题颜色：${raw}`)
}

function composite(foreground: Rgba, background: Rgba): Rgba {
  return {
    r: foreground.r * foreground.a + background.r * (1 - foreground.a),
    g: foreground.g * foreground.a + background.g * (1 - foreground.a),
    b: foreground.b * foreground.a + background.b * (1 - foreground.a),
    a: 1,
  }
}

function luminance(color: Rgba): number {
  const channel = (value: number): number => {
    const unit = value / 255
    return unit <= 0.04045 ? unit / 12.92 : ((unit + 0.055) / 1.055) ** 2.4
  }
  return 0.2126 * channel(color.r) + 0.7152 * channel(color.g) + 0.0722 * channel(color.b)
}

function contrast(foreground: Rgba, background: Rgba): number {
  const first = luminance(foreground)
  const second = luminance(background)
  return (Math.max(first, second) + 0.05) / (Math.min(first, second) + 0.05)
}

const THEME_NAMES = ['blueprint', 'paper'] as const

describe('统一主题色源', () => {
  it('两套主题导出完全相同的 token 集合，三维角色均有对应 token', () => {
    const blueprint = parseTokens('blueprint')
    const paper = parseTokens('paper')
    expect([...paper.keys()].sort()).toEqual([...blueprint.keys()].sort())
    for (const token of Object.values(SCENE_PALETTE_TOKENS)) {
      expect(blueprint.has(token.slice(2)), `blueprint 缺少 ${token}`).toBe(true)
      expect(paper.has(token.slice(2)), `paper 缺少 ${token}`).toBe(true)
    }
  })

  it('两套主题按各自明暗选择目标金色：blueprint #F7DD4E / #DFBB57，paper #FFC853 / #CEBD73', () => {
    const expected: Record<(typeof THEME_NAMES)[number], Record<string, string>> = {
      blueprint: { 'scene-target': '#f7dd4e', 'scene-target-dim': '#dfbb57' },
      paper: { 'scene-target': '#ffc853', 'scene-target-dim': '#cebd73' },
    }
    for (const theme of THEME_NAMES) {
      const tokens = parseTokens(theme)
      for (const [name, value] of Object.entries(expected[theme])) {
        expect(resolveToken(tokens, name).toLowerCase(), `${theme} --${name}`).toBe(value)
      }
    }
    // 2026-12-21 外部配色更新后不再要求两主题同色：深色舞台用亮金，浅色舞台用暖金。
    expect(resolveToken(parseTokens('paper'), 'scene-target')).not.toBe(resolveToken(parseTokens('blueprint'), 'scene-target'))
  })

  it('轨迹使用独立于目标的青绿主线 + 反明暗描边；每个主题的关键场景底色上至少有一层达到 3:1', () => {
    const expected: Record<(typeof THEME_NAMES)[number], { line: string; halo: string }> = {
      blueprint: { line: '#5fffd7', halo: '#10171b' },
      paper: { line: '#00b38c', halo: '#10171b' },
    }
    const backgrounds = [
      'scene-stage-bg',
      'scene-robot',
      'scene-robot-secondary',
      'scene-metal',
      'scene-bench-top',
      'scene-bench-edge',
      'scene-floor',
      'scene-bin',
      'scene-robot-joint',
      'scene-belt',
    ]
    for (const theme of THEME_NAMES) {
      const tokens = parseTokens(theme)
      expect(resolveToken(tokens, 'scene-trajectory').toLowerCase(), `${theme} --scene-trajectory`).toBe(expected[theme].line)
      expect(resolveToken(tokens, 'scene-trajectory-halo').toLowerCase(), `${theme} --scene-trajectory-halo`).toBe(expected[theme].halo)
      // 轨迹已与目标分色：不再是旧的 palette.target 金色。
      expect(resolveToken(tokens, 'scene-trajectory')).not.toBe(resolveToken(tokens, 'scene-target'))
      const line = parseColor(resolveToken(tokens, 'scene-trajectory'))
      const halo = parseColor(resolveToken(tokens, 'scene-trajectory-halo'))
      for (const name of backgrounds) {
        const background = parseColor(resolveToken(tokens, name))
        const best = Math.max(contrast(line, background), contrast(halo, background))
        expect(best, `${theme} --scene-trajectory/halo on --${name} = ${best.toFixed(2)}`).toBeGreaterThanOrEqual(3)
      }
    }
  })

  it('桌面坐标轴 token 已移除（palette 与两套主题）', () => {
    const tokens = Object.values(SCENE_PALETTE_TOKENS)
    for (const removed of ['--scene-axis-x', '--scene-axis-y', '--scene-axis-z']) {
      expect(tokens).not.toContain(removed)
    }
    for (const theme of THEME_NAMES) {
      const parsed = parseTokens(theme)
      expect([...parsed.keys()].filter((key) => key.startsWith('scene-axis')), theme).toEqual([])
    }
    // 源码不再引用坐标轴颜色变量（配色已随坐标轴一起删除）。
    expect(themeCss).not.toContain('--scene-axis-')
  })

  it('除去主题文件，组件、三维代码、入口 HTML 与静态资源不再保存颜色字面量', () => {
    const targets = ['src', 'css', 'public', 'index.html']
    const files: string[] = []
    const walk = (relative: string): void => {
      const absolute = join(root, relative)
      const stat = statSync(absolute)
      if (stat.isDirectory()) {
        for (const name of readdirSync(absolute)) walk(join(relative, name))
      } else {
        files.push(relative.replaceAll('\\', '/'))
      }
    }
    // 静态资源目录可能不存在（例如 favicon 改为运行时生成），跳过缺失目标但仍检查其余源码。
    for (const target of targets) if (existsSync(join(root, target))) walk(target)
    const allowed = new Set(['css/theme.css'])
    const literal = /#[0-9a-fA-F]{3,8}\b|rgba?\(|hsla?\(|0x[0-9a-fA-F]{6}\b/g
    const offenders = files
      .filter((file) => !allowed.has(file) && /\.(css|ts|vue|html|svg|json)$/.test(file))
      .flatMap((file) => {
        const content = readFileSync(join(root, file), 'utf8')
        return [...content.matchAll(literal)].map((match) => `${file}: ${match[0]}`)
      })
    expect(offenders).toEqual([])
  })

  it.each(THEME_NAMES)('%s：文字、强调、状态与 HUD 对比度达到 WCAG AA（>= 4.5:1）', (theme) => {
    const tokens = parseTokens(theme)
    const color = (name: string): Rgba => parseColor(resolveToken(tokens, name))
    const ratio = (foreground: string, background: Rgba | string): number =>
      contrast(color(foreground), typeof background === 'string' ? color(background) : background)

    const textPairs: Array<[string, string]> = [
      ['color-text-primary', 'color-surface'],
      ['color-text-primary', 'color-surface-raised'],
      ['color-text-primary', 'color-surface-sunken'],
      ['color-text-primary', 'color-surface-hover'],
      ['color-text-primary', 'color-surface-active'],
      ['color-text-secondary', 'color-surface'],
      ['color-text-secondary', 'color-surface-raised'],
      ['color-text-secondary', 'color-surface-sunken'],
      ['color-text-tertiary', 'color-surface'],
      ['color-text-tertiary', 'color-surface-raised'],
      ['color-text-tertiary', 'color-surface-sunken'],
      ['color-accent', 'color-surface'],
      ['color-accent', 'color-surface-raised'],
      ['color-accent', 'color-surface-sunken'],
      ['color-accent', 'color-accent-subtle'],
      ['color-on-accent', 'color-accent'],
      ['color-on-accent', 'color-accent-hover'],
      ['color-on-accent', 'color-accent-active'],
      ['color-on-highlight', 'color-highlight'],
      ['color-on-success', 'color-success-solid'],
      ['color-on-warning', 'color-warning-solid'],
      ['color-on-danger', 'color-danger-solid'],
      ['color-on-info', 'color-info-solid'],
      ['color-selection-fg', 'color-selection-bg'],
      ['color-success', 'color-surface'],
      ['color-success', 'color-success-surface'],
      ['color-warning', 'color-surface'],
      ['color-warning', 'color-warning-surface'],
      ['color-danger', 'color-surface'],
      ['color-danger', 'color-danger-surface'],
      ['color-info', 'color-surface'],
      ['color-info', 'color-info-surface'],
      ['color-text-secondary', 'color-success-surface'],
      ['color-text-secondary', 'color-warning-surface'],
      ['color-text-secondary', 'color-danger-surface'],
      ['color-text-secondary', 'color-info-surface'],
      ['stage-fg', 'stage-bg'],
      ['stage-accent', 'stage-bg'],
      ['stage-on-accent', 'stage-accent'],
    ]
    for (const [foreground, background] of textPairs) {
      const value = ratio(foreground, background)
      expect(value, `${theme} ${foreground} on ${background} = ${value.toFixed(2)}`).toBeGreaterThanOrEqual(4.5)
    }

    const hudBackground = composite(color('hud-surface'), color('stage-bg'))
    for (const foreground of ['stage-fg', 'hud-muted', 'hud-warning', 'hud-success']) {
      const value = ratio(foreground, hudBackground)
      expect(value, `${theme} ${foreground} on HUD = ${value.toFixed(2)}`).toBeGreaterThanOrEqual(4.5)
    }

    for (const [foreground, background] of [
      ['color-focus-ring', 'color-surface'],
      ['color-border-default', 'color-surface'],
      ['color-border-default', 'color-surface-sunken'],
      ['hud-border', hudBackground],
    ] as const) {
      const value = ratio(foreground, background)
      expect(value, `${theme} ${foreground} boundary = ${value.toFixed(2)}`).toBeGreaterThanOrEqual(3)
    }
  })
})
