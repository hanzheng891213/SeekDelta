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
})
