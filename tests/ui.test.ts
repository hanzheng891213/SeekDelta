import { existsSync, readFileSync } from 'node:fs'
import { join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { describe, expect, it } from 'vitest'

const root = fileURLToPath(new URL('..', import.meta.url))
const read = (relative: string): string => readFileSync(join(root, relative), 'utf8')

describe('响应式面板与控件契约', () => {
  it('字体按钮已移除，排版采用固定字族', () => {
    const topbar = read('src/components/TopBar.vue')
    const messages = read('src/i18n/messages.ts')
    expect(topbar).not.toContain('font-switch')
    expect(topbar).not.toContain('setCjkFont')
    expect(messages).not.toContain('topbar.fontKai')
    expect(read('src/styles/app.css')).not.toContain('data-cjk-font')
    expect(existsSync(join(root, 'src/composables/useTypeface.ts'))).toBe(false)
  })

  it('三类范围滑块都使用旋转后的方形手柄', () => {
    const files = [
      'src/components/JointPanel.vue',
      'src/components/InspectorPanel.vue',
      'src/components/ObjectPanel.vue',
    ]
    for (const file of files) {
      expect(read(file), file).toMatch(/-webkit-slider-thumb\s*\{[^}]*transform:\s*rotate\(45deg\)/s)
      expect(read(file), file).toMatch(/-webkit-slider-thumb\s*\{[^}]*border-radius:\s*0;/s)
    }
  })

  it('移动端顺序为顶栏、舞台、时间轴、IK 检查器、场景与关节，面板断点一致', () => {
    const css = read('src/styles/app.css').slice(read('src/styles/app.css').indexOf('/* ------------------------------------------------------------ mobile / tablet */'))
    expect(css).toMatch(/\.left-rail\s*\{[^}]*order:\s*4;/s)
    expect(css).toMatch(/\.inspector\s*\{[^}]*order:\s*3;/s)
    expect(read('src/components/TimelineDock.vue')).toMatch(/@media \(max-width: 1024px\)\s*\{[\s\S]*?\.timeline-dock\s*\{[\s\S]*?order:\s*2;/)
    expect(read('src/composables/useMobileDisclosure.ts')).toMatch(/MOBILE_QUERY = '\(max-width: 1024px\)'/)
    expect(read('src/composables/useMobileDisclosure.ts')).toContain('expanded = ref(!isMobile.value)')
  })
})
