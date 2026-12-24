import { describe, expect, it } from 'vitest'
import { en, zh } from '../src/i18n/messages'

describe('双语标签表', () => {
  it('中英文 key 完全一致，且没有空文案', () => {
    expect(Object.keys(en).sort()).toEqual(Object.keys(zh).sort())
    for (const [key, value] of Object.entries(zh)) {
      expect(value.trim(), `zh.${key}`).not.toBe('')
      expect(en[key as keyof typeof en].trim(), `en.${key}`).not.toBe('')
    }
  })

  it('编号型标签（10 条动作）中英文都齐全', () => {
    for (let index = 1; index <= 10; index += 1) {
      const key = `steps.${String(index).padStart(2, '0')}.label` as keyof typeof zh
      expect(zh[key]).toBeTruthy()
      expect(en[key]).toBeTruthy()
    }
  })

  it('机器人与关节扩展（3R / 6R WIDE / 7R）标签中英文齐全', () => {
    const robotKeys = [
      'robots.axis-3r.tagline',
      'robots.axis-6r.tagline',
      'robots.axis-6rw.tagline',
      'robots.axis-7r.tagline',
      'joints.J7.label',
      'joints.7r.J4.label',
      'joints.7r.J5.label',
      'joints.7r.J6.label',
      'joints.3r.passiveNote',
      'joints.7r.note',
      'joints.robotBadge',
    ] as const
    for (const key of robotKeys) {
      expect(zh[key], `zh.${key}`).toBeTruthy()
      expect(en[key], `en.${key}`).toBeTruthy()
    }
    expect(zh['joints.7r.J4.label']).not.toBe(zh['joints.J4.label'])
    expect(en['joints.7r.J4.label']).not.toBe(en['joints.J4.label'])
  })

  it('锁定 / 旋转 / 容器 / 校验 / 新 plan 错误码中英文齐全且占位符可用', () => {
    const interactionKeys = [
      'plan.codes.validation-failed',
      'plan.codes.scene-changed',
      'plan.codes.workpiece-collected',
      'plan.collectedDetail',
      'objects.switchRobot',
      'objects.robotPickerTitle',
      'objects.robotPickerNote',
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
    ] as const
    for (const key of interactionKeys) {
      expect(zh[key], `zh.${key}`).toBeTruthy()
      expect(en[key], `en.${key}`).toBeTruthy()
    }
    expect(zh['plan.collectedDetail']).toContain('{count}')
    expect(en['plan.collectedDetail']).toContain('{count}')
    expect(zh['app.titleForRobot']).toContain('{robot}')
    expect(en['app.titleForRobot']).toContain('{robot}')
    expect(zh['app.planValidated']).toBe('碰撞校验通过')
    expect(zh['app.planValidationFailed']).toBe('碰撞校验失败')
    expect(zh['objects.robotPickerNote']).toContain('场上仅保留一台机械臂')
  })

  it('已移除的旧旋转按钮与坐标轴文案不再保留', () => {
    const removed = [
      'selection.rotateLeft',
      'selection.rotateRight',
      'selection.rotateAria',
      'app.axes',
      'app.axesTitle',
    ] as const
    for (const key of removed) {
      expect(key in zh, `zh.${key}`).toBe(false)
      expect(key in en, `en.${key}`).toBe(false)
    }
  })

  it('手动求解 / stale 徽标 / 舞台右键菜单 / 传送带与目标提示中英文齐全且占位符可用', () => {
    const keys = [
      'plan.solve',
      'plan.solveTitle',
      'plan.statusStale',
      'plan.staleTitle',
      'stage.contextRotate',
      'stage.contextDelete',
      'stage.contextMenuAria',
      'stage.contextCloseTitle',
      'stage.contextHint',
      'stage.contextRotateAria',
      'stage.contextRotateTitle',
      'stage.contextDeleteAria',
      'stage.contextDeleteTitle',
      'app.hintRotateConveyor',
      'app.hintRotateTarget',
      'selection.rotateHintConveyor',
    ] as const
    for (const key of keys) {
      expect(zh[key], `zh.${key}`).toBeTruthy()
      expect(en[key], `en.${key}`).toBeTruthy()
    }
    expect(zh['plan.solve']).toBe('任务求解')
    expect(en['plan.solve']).toBe('Task solve')
    expect(zh['plan.statusStale']).toBe('场景已变更 · 点击求解')
    expect(en['plan.statusStale']).toBe('Scene changed · solve manually')
    expect(zh['plan.statusStale']).not.toBe(zh['plan.statusPlanning'])
    expect(zh['stage.contextRotate']).toContain('旋转 90°')
    expect(en['stage.contextRotate']).toContain('Rotate 90°')
    expect(zh['stage.contextDelete']).toBe('删除')
    expect(en['stage.contextDelete']).toBe('Delete')
    expect(zh['stage.contextMenuAria']).toContain('{code}')
    expect(zh['stage.contextMenuAria']).toContain('{name}')
    expect(en['stage.contextMenuAria']).toContain('{code}')
    expect(en['stage.contextMenuAria']).toContain('{name}')
    for (const key of ['stage.contextRotateAria', 'stage.contextDeleteAria'] as const) {
      expect(zh[key], `zh.${key} 缺少 {name}`).toContain('{name}')
      expect(en[key], `en.${key} 缺少 {name}`).toContain('{name}')
    }
    expect(zh['selection.rotateHintConveyor']).toContain('绕 Y')
    expect(zh['selection.rotateHintConveyor']).toContain('90°')
    expect(en['selection.rotateHintConveyor']).toContain('about Y')
    expect(en['selection.rotateHintConveyor']).toContain('90°')
    // 传送带只有“旋转 90°”，提示中不得出现删除。
    expect(zh['selection.rotateHintConveyor']).not.toContain('删除')
    expect(en['selection.rotateHintConveyor']).not.toContain('delete')
    expect(zh['app.hintRotateConveyor']).toContain('绕 Y')
    expect(zh['app.hintRotateConveyor']).toContain('右键')
    expect(zh['app.hintRotateConveyor']).not.toContain('删除')
    expect(en['app.hintRotateConveyor']).toContain('about Y')
    expect(en['app.hintRotateConveyor']).not.toContain('delete')
  })

  it('旋转提示改为 90° 新键位并含右键入口；左栏菜单文案为“旋转 90°”', () => {
    expect(zh['selection.rotateHint']).toContain('滚轮绕 Y 15°')
    expect(zh['selection.rotateHint']).toContain('Shift+滚轮绕 Z 15°')
    expect(zh['selection.rotateHint']).toContain('←→ 90° 绕 Z')
    expect(zh['selection.rotateHint']).toContain('↑↓ 90° 绕 X')
    expect(zh['selection.rotateHint']).toContain('右键旋转 / 删除')
    expect(zh['selection.rotateHint']).not.toContain('±15°')
    expect(zh['selection.rotateHint']).not.toContain('Shift+←→')
    expect(en['selection.rotateHint']).toContain('Wheel 15° about Y')
    expect(en['selection.rotateHint']).toContain('←→ 90° about Z')
    expect(en['selection.rotateHint']).toContain('↑↓ 90° about X')
    expect(en['selection.rotateHint']).not.toContain('±15°')
    // 目标点维持仅偏航 15°；不进入舞台旋转 / 删除菜单。
    expect(zh['selection.rotateHintTarget']).toContain('偏航 ±15°')
    expect(zh['selection.rotateHintTarget']).not.toContain('90°')
    expect(en['selection.rotateHintTarget']).toContain('yaw ±15°')
    expect(en['selection.rotateHintTarget']).not.toContain('90°')
    // 左栏菜单旋转项与对象标题、脚注不再出现旧“±15° / 右栏旋转”描述。
    expect(zh['objects.contextRotate']).toBe('旋转 90°')
    expect(en['objects.contextRotate']).toBe('Rotate 90°')
    expect(zh['objects.footnote']).toContain('旋转 90°')
    expect(zh['objects.footnote']).not.toContain('±15°')
    expect(en['objects.footnote']).toContain('rotate 90°')
    expect(zh['objects.assetRowTitle']).toContain('旋转 90°')
    expect(en['objects.assetRowTitle']).toContain('rotate 90°')
    expect(zh['app.hintRotateSelected']).toContain('90°')
    expect(zh['app.hintRotateSelected']).toContain('右键旋转 / 删除')
    expect(en['app.hintRotateSelected']).toContain('90°')
    // 切臂后不再自动规划。
    expect(zh['objects.robotPickerNote']).toContain('任务求解')
    expect(en['objects.robotPickerNote']).toContain('Task solve')
  })
})
