import { existsSync, readFileSync } from 'node:fs'
import { join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { describe, expect, it } from 'vitest'
import { en, zh } from '../src/i18n/messages'

const root = fileURLToPath(new URL('..', import.meta.url))
const read = (relative: string): string => readFileSync(join(root, relative), 'utf8')

function expectBetween(haystack: string, first: string, second: string, message: string): void {
  const firstIndex = haystack.indexOf(first)
  const secondIndex = haystack.indexOf(second)
  expect(firstIndex, `${message}（缺少 ${first}）`).toBeGreaterThanOrEqual(0)
  expect(secondIndex, `${message}（缺少 ${second}）`).toBeGreaterThanOrEqual(0)
  expect(firstIndex, message).toBeLessThan(secondIndex)
}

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
    expect(css).toMatch(/\.workspace \.left-rail > \.object-panel\s*\{[^}]*order:\s*1;/s)
    expect(css).toMatch(/\.workspace \.left-rail > \.joint-panel\s*\{[^}]*position:\s*static;[^}]*order:\s*2;/s)
    expect(read('src/components/TimelineDock.vue')).toMatch(/@media \(max-width: 1024px\)\s*\{[\s\S]*?\.timeline-dock\s*\{[\s\S]*?order:\s*2;/)
    expect(read('src/composables/useMobileDisclosure.ts')).toMatch(/MOBILE_QUERY = '\(max-width: 1024px\)'/)
    expect(read('src/composables/useMobileDisclosure.ts')).toContain('expanded = ref(!isMobile.value)')
  })
})

describe('左栏：关节点动置顶、双列场景对象与机械臂选择器', () => {
  const objectPanel = read('src/components/ObjectPanel.vue')
  const jointPanel = read('src/components/JointPanel.vue')
  const css = read('src/styles/app.css')

  it('桌面端 JointPanel 粘附置顶，场景对象在其下滚动；移动端取消粘附', () => {
    expect(css).toMatch(/\.workspace \.left-rail > \.joint-panel\s*\{[^}]*position:\s*sticky;[^}]*top:\s*0;/s)
    expect(css).toMatch(/\.workspace \.left-rail > \.joint-panel\s*\{[^}]*background:\s*var\(--color-surface\);[^}]*border-bottom:/s)
    expect(css).toMatch(/\.workspace \.left-rail > \.object-panel\s*\{[^}]*flex:\s*none;/s)
    const mobile = css.slice(css.indexOf('/* ------------------------------------------------------------ mobile / tablet */'))
    expect(mobile).toMatch(/\.workspace \.left-rail > \.joint-panel\s*\{[^}]*position:\s*static;/s)
  })

  it('左栏压缩：单行关节 + 紧凑桌面视口折叠脚注，1440/1366 首屏可见障碍物与宽度滑块', () => {
    expect(jointPanel).not.toContain('joint-row-head')
    expect(jointPanel).toMatch(/\.joint-row\s*\{[^}]*display:\s*grid;[^}]*height:\s*27px;/s)
    expect(jointPanel).toContain('(max-width: 1380px)')
    expect(jointPanel).toContain('(max-height: 820px)')
    expect(jointPanel).toContain('is-seven-axis')
    expect(objectPanel).toContain('(max-width: 1380px)')
    expect(objectPanel).toContain('(max-height: 820px)')
    expect(objectPanel).toMatch(/\.object-footnote\s*\{[^}]*overflow:\s*hidden;[^}]*text-overflow:\s*ellipsis;[^}]*white-space:\s*nowrap;/s)
    expect(objectPanel).toContain('class="panel-section object-panel"')
    expect(objectPanel).toMatch(/\.object-panel\s*\{[^}]*padding:\s*7px 14px 5px;/s)
  })

  it('工件与障碍物使用两列网格，作业中只保留不占宽的小圆点', () => {
    expect(objectPanel).toMatch(/\.asset-grid\s*\{[^}]*display:\s*grid;[^}]*grid-template-columns:\s*repeat\(2, minmax\(0, 1fr\)\);/s)
    expect(objectPanel).toContain('class="active-dot"')
    expect(objectPanel).toContain("t('objects.activeTag')")
    expect(objectPanel).not.toContain('class="active-tag"')
  })

  it('R-01 左键打开机械臂选择器，含四个候选、当前高亮与“仅一台”提示', () => {
    expect(objectPanel).toContain('data-testid="robot-picker"')
    expect(objectPanel).toContain('robot-option-${option.id}')
    for (const id of ['axis-3r', 'axis-6r', 'axis-6rw', 'axis-7r']) expect(objectPanel).toContain(`id: '${id}'`)
    expect(objectPanel).toContain('data-testid="robot-current-name"')
    expect(objectPanel).toContain('aria-haspopup="dialog"')
    expect(objectPanel).toContain('robot-option.is-current')
    expect(objectPanel).toContain('aria-selected')
    expect(objectPanel).toContain("t('objects.robotPickerNote')")
    expect(objectPanel).toContain('robots.${fallback.id}.tagline')
    expect(zh['objects.robotPickerNote']).toContain('场上仅保留一台机械臂')
    expect(en['objects.robotPickerNote']).toContain('Only one robot')
    expect(objectPanel).toContain("emit('select-robot', id)")
    expect(objectPanel).toContain("(event: 'select-robot', id: string): void")
  })

  it('C-01 / B-01 行内锁定指示、右键菜单与容器计数镜像齐备', () => {
    expect(objectPanel).toContain('lock-${item.id}')
    expect(objectPanel).toContain('data-locked')
    expect(objectPanel).toContain('data-testid="context-toggle-lock"')
    expect(objectPanel).toContain('data-testid="container-count"')
    expect(objectPanel).toContain('OUT {{ containerLabel }}')
    expect(objectPanel).toContain('(event: \'toggle-lock\', id: LockableId): void')
    expect(objectPanel).toContain('(event: \'rotate-asset\', id: string): void')
    expect(objectPanel).toContain("emit('toggle-lock', id)")
  })

  it('资产行右键菜单为旋转 / 删除，组标题右键为新增 / 删除', () => {
    expect(objectPanel).toContain('data-testid="context-add"')
    expect(objectPanel).toContain('data-testid="context-rotate"')
    expect(objectPanel).toContain('data-testid="context-delete"')
    expect(objectPanel).toContain("t('objects.contextRotate'")
    expect(objectPanel).toContain("emit('rotate-asset', targetId)")
    expect(objectPanel).toContain('10 + itemCount * 32')
    expect(objectPanel).toContain('getBoundingClientRect()')
    expect(objectPanel).toContain('to="body"')
  })

  it('工作台宽度滑块 1.5–4.0，提示改为前后对称扩展且保持 2.80 m', () => {
    expect(objectPanel).toContain(':min="MIN_WORKBENCH_WIDTH"')
    expect(objectPanel).toContain(':max="MAX_WORKBENCH_WIDTH"')
    expect(objectPanel).toContain('data-testid="workbench-width-note"')
    expect(objectPanel).toContain("t('objects.widthNote')")
    expect(zh['objects.widthNote']).toContain('向前后对称扩展')
    expect(zh['objects.widthNote']).toContain('2.80 m')
    expect(en['objects.widthNote']).toContain('2.80 m')
    expect(objectPanel).toContain('{{ workbenchWidth.toFixed(2) }} m')
    expect(objectPanel).toContain('data-testid="workbench-width-value"')
  })

  it('关节点动支持任意关节数、J7 与 3R/7R 特殊标签', () => {
    expect(jointPanel).toContain('data-testid="joints-panel"')
    expect(jointPanel).toContain('robotDef.value.joints.map')
    expect(jointPanel).toContain('joints.J7.label')
    expect(jointPanel).toContain("J4: 'joints.7r.J4.label'")
    expect(jointPanel).toContain("J5: 'joints.7r.J5.label'")
    expect(jointPanel).toContain("J6: 'joints.7r.J6.label'")
    expect(jointPanel).toContain('data-testid="joints-robot-badge"')
    expect(jointPanel).toContain('joint-${joint.id}-number')
    expect(jointPanel).toContain('joint-${joint.id}-range')
    expect(jointPanel).toContain("t('joints.3r.passiveNote')")
    expect(jointPanel).toContain("t('joints.7r.note')")
    expect(zh['joints.J7.label']).toBeTruthy()
    expect(en['joints.J7.label']).toBeTruthy()
    expect(zh['joints.7r.J4.label']).not.toBe(zh['joints.J4.label'])
    expect(en['joints.7r.J4.label']).not.toBe(en['joints.J4.label'])
  })
})

describe('右栏：目标位姿 → 选中对象 → 末端位姿', () => {
  const inspector = read('src/components/InspectorPanel.vue')
  const css = read('src/styles/app.css')

  it('DOM 顺序固定为目标置顶、选中对象居中、末端位姿末尾', () => {
    expectBetween(inspector, 'data-testid="target-panel"', 'data-testid="selection-panel"', '目标面板应在选中对象之前')
    expectBetween(inspector, 'data-testid="selection-panel"', 'data-testid="pose-panel"', '选中对象应在末端位姿之前')
    expect(inspector).toContain('data-testid="inspector"')
    expect(inspector).not.toContain('order: -1')
  })

  it('删除左旋 / 右旋按钮与 rotate-selected 事件/prop 依赖', () => {
    expect(inspector).not.toContain('rotate-selected')
    expect(inspector).not.toContain('selection-actions')
    expect(inspector).not.toContain('selection-rotate')
    expect(inspector).not.toContain('rotateLeft') // 仅剩旋转提示图标以外的旧按钮依赖已移除
    expect(css).not.toContain('.selection-actions')
    expect(css).not.toContain('.selection-rotate')
    expect((zh as Record<string, string>)['selection.rotateLeft']).toBeUndefined()
    expect((en as Record<string, string>)['selection.rotateLeft']).toBeUndefined()
  })

  it('选中对象含朝向、锁定状态、容器计数与滚轮 / 方向键旋转提示', () => {
    for (const id of ['selection-orientation', 'selection-lock-state', 'selection-container-count', 'selection-hint', 'selection-badge', 'selection-name', 'selection-position']) {
      expect(inspector, `缺少 ${id}`).toContain(`data-testid="${id}"`)
    }
    expect(inspector).toContain("'selection.rotateHint'")
    expect(inspector).toContain("'selection.rotateHintTarget'")
    expect(inspector).toContain("t('selection.rotateModeHint')")
    expect(inspector).toContain('rotatable')
    expect(inspector).toContain('selectionInfo.lockState')
    expect(inspector).toContain('selectionInfo.containerCount')
    expect(inspector).toContain('isRotating')
    expect(inspector).toContain('data-testid="selection-rotation-mode"')
    expect(inspector).toContain(':data-rotation-mode="isRotating ? \'true\' : \'false\'"')
    expect(inspector).toContain('is-rotating')
  })

  it('目标面板保留 4 个字段 / 预设 / 求解 / 反馈，并在 3R 下提示 YAW 自动对齐', () => {
    for (const token of ['preset-${preset.key}', 'target-${field.key}', 'target-${field.key}-range', 'solve-ik', 'ik-status', 'target-auto-yaw']) {
      expect(inspector, `缺少 ${token}`).toContain(token)
    }
    expect(inspector).toContain("t('selection.yawAutoHint')")
    expect(inspector).toMatch(/orientationMode === 'yaw-coupled'/)
    expect(inspector).toContain("t('selection.yawAutoShort')")
    expect(zh['selection.yawAutoHint']).toContain('3R')
    expect(en['selection.yawAutoHint']).toContain('3R')
  })

  it('末端位姿压缩为位置 / 姿态两行内联，保留 tcp-* testid 且不换行', () => {
    for (const id of ['tcp-x', 'tcp-y', 'tcp-z', 'tcp-rx', 'tcp-ry', 'tcp-rz']) {
      expect(inspector, `缺少 ${id}`).toContain(`data-testid="${id}"`)
    }
    expect((inspector.match(/class="pose-row"/g) ?? []).length).toBe(2)
    expect(inspector).toMatch(/\.pose-values\s*\{[^}]*white-space:\s*nowrap;/s)
    expect(inspector).toMatch(/\.pose-row\s*\{[^}]*align-items:\s*center;/s)
    expect(inspector).not.toContain('class="coord-grid"')
  })

  it('目标面板 DOM 在选中对象前，移动端折叠逻辑保留', () => {
    expect(inspector).toContain('useMobileDisclosure()')
    expect(inspector).toContain('data-testid="ik-panel-toggle"')
    expect(inspector).toContain('data-testid="selection-panel-toggle"')
    expect(inspector).toContain('data-testid="pose-panel-toggle"')
  })
})

describe('顶栏：动态机械臂品牌与极简等高线主题按钮', () => {
  const topbar = read('src/components/TopBar.vue')

  it('品牌显示 robot.shortName，SOLVER 显示 robot.dof DOF', () => {
    expect(topbar).toContain('data-testid="robot-brand"')
    expect(topbar).toContain('robot.shortName')
    expect(topbar).toContain('robotDof')
    expect(topbar).toContain('DLS · {{ robotDof }} DOF')
    expect(topbar).toContain('robot-brand')
  })

  it('主题按钮为 34px 极简方形，保留 switch 语义，移除拨块 / 回弹 / 肋条', () => {
    expect(topbar).toContain('data-testid="theme-switch"')
    expect(topbar).toContain('role="switch"')
    expect(topbar).toContain(':aria-checked="theme === \'paper\'"')
    expect(topbar).toMatch(/\.theme-switch\s*\{[^}]*width:\s*34px;[^}]*height:\s*34px;/s)
    expect(topbar).toContain('repeating-radial-gradient')
    expect(topbar).not.toContain('theme-switch-thumb')
    expect(topbar).not.toContain('theme-switch-ribs')
    expect(topbar).not.toContain('theme-switch-track')
    expect(topbar).not.toContain('theme-switch-rail')
    expect(topbar).not.toContain('theme-detent')
    expect(topbar).not.toContain('@keyframes')
  })

  it('语言切换简化视觉但保留 lang-zh / lang-en', () => {
    expect(topbar).toContain('data-testid="lang-zh"')
    expect(topbar).toContain('data-testid="lang-en"')
    expect(topbar).not.toContain('lang-switch::before')
    expect(topbar).not.toContain('translateX(var(--lang-cell))')
  })
})

describe('舞台：机械臂切换、标签可见性、容器计数与滚轮旋转回调', () => {
  const stage = read('src/components/SimulationStage.vue')

  it('props / emits 与场景调用按契约接线', () => {
    expect(stage).toContain('robot?: RobotDefinition')
    expect(stage).toContain('labelsVisible?: boolean')
    expect(stage).toContain('containerCount?: number')
    expect(stage).toContain("(event: 'rotate', axis: RotateAxis, deltaDeg: number): void")
    expect(stage).toContain('onRotate: (axis, deltaDeg) => emit(\'rotate\', axis, deltaDeg)')
    expect(stage).toContain('setRobot')
    expect(stage).toContain('setLabelsVisible')
    expect(stage).toContain('setContainerCount')
    expect(stage).toContain('callbacks')
    expect(stage).toContain('robot: activeRobot.value')
    expect(stage).toContain('labelsVisible: props.labelsVisible')
    expect(stage).toContain('containerCount: props.containerCount')
    expect(stage).toContain(':data-labels-visible="labelsVisible"')
    expect(stage).toContain('setRobot?.(robot ?? AXIS_6R)')
  })
})

describe('i18n：新增交互文案与 plan 错误码', () => {
  it('机器人选择器、锁定、旋转、容器、校验与新 plan 错误码中英文齐全', () => {
    const required = [
      'plan.codes.validation-failed',
      'plan.codes.scene-changed',
      'plan.codes.workpiece-collected',
      'plan.collectedDetail',
      'objects.switchRobot',
      'objects.robotPickerTitle',
      'objects.robotPickerNote',
      'robots.axis-3r.tagline',
      'robots.axis-6r.tagline',
      'robots.axis-6rw.tagline',
      'robots.axis-7r.tagline',
      'objects.lock',
      'objects.unlock',
      'objects.locked',
      'objects.unlocked',
      'selection.rotateHint',
      'selection.rotateModeHint',
      'selection.orientation',
      'selection.lockLocked',
      'selection.lockUnlocked',
      'selection.containerCount',
      'selection.yawAutoHint',
      'app.hintRotateSelected',
      'app.planValidated',
      'app.planValidationFailed',
      'app.titleForRobot',
      'app.robotTitle',
      'app.hudKickerTail',
      'joints.J7.label',
      'joints.7r.J4.label',
      'joints.7r.J5.label',
      'joints.7r.J6.label',
      'joints.3r.passiveNote',
      'joints.7r.note',
      'joints.robotBadge',
    ] as const
    for (const key of required) {
      expect(zh[key], `zh.${key}`).toBeTruthy()
      expect(en[key], `en.${key}`).toBeTruthy()
    }
    expect(zh['plan.collectedDetail']).toContain('{count}')
    expect(en['plan.collectedDetail']).toContain('{count}')
    expect(zh['app.titleForRobot']).toContain('{robot}')
    expect(en['app.titleForRobot']).toContain('{robot}')
    expect(zh['app.planValidated']).toBe('碰撞校验通过')
    expect(zh['app.planValidationFailed']).toBe('碰撞校验失败')
    expect(en['app.planValidated']).toContain('Collision check passed')
    expect(en['app.planValidationFailed']).toContain('Collision check failed')
    expect(zh['objects.locked']).toBe('已锁定')
    expect(zh['objects.locked']).not.toBe(zh['objects.unlocked'])
  })
})
