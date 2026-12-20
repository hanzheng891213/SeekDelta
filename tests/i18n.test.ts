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

  it('已移除的旧旋转按钮文案不再保留', () => {
    const removed = ['selection.rotateLeft', 'selection.rotateRight', 'selection.rotateAria'] as const
    for (const key of removed) {
      expect(key in zh, `zh.${key}`).toBe(false)
      expect(key in en, `en.${key}`).toBe(false)
    }
  })
})
