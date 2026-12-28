import assert from 'node:assert/strict'
import { launchBrowser, openPage, DEFAULT_APP_URL } from './lib/walkthrough-kit.mjs'

const browser = await launchBrowser()
try {
  const { page } = await openPage(browser)
  const errors = []
  page.on('pageerror', error => errors.push(error.message))
  const byId = id => page.getByTestId(id)
  const click = id => byId(id).click()
  const visible = async id => assert(await byId(id).isVisible(), id)
  await page.goto(DEFAULT_APP_URL)
  await byId('page-scene').waitFor()
  const capture = async name => {
    if (process.env.WORKSPACE_SHOTS) {
      await page.waitForTimeout(350)
      await page.screenshot({ animations: 'disabled', path: process.env.WORKSPACE_SHOTS + '/' + name + '.png' })
    }
  }
  await capture('scene')
  const canvas = await page.locator('canvas.simulation-canvas').elementHandle()
  assert.equal(await byId('solve-ik').count(), 0)
  await visible('solve-plan')
  assert.equal(await byId('objects-panel-toggle').getAttribute('aria-expanded'), 'false')
  const workpiece = await byId('add-workpiece').boundingBox()
  const obstacle = await byId('add-obstacle').boundingBox()
  assert(workpiece.x < obstacle.x && Math.abs(workpiece.y - obstacle.y) < 2)
  await click('objects-panel-toggle')
  await visible('robot-current-name')
  await capture('objects')
  await click('page-solve')
  await visible('verification-panel')
  await click('solve-plan')
  await byId('ik-status').waitFor({ timeout: 90000 })
  assert.equal(await byId('plan-status').getAttribute('data-state'), 'ready')
  await click('tool-pose')
  await click('pose-sync-current')
  await click('solve-pose')
  await page.locator('[data-testid="pose-solve-status"][data-status="solved"]').waitFor()
  for (const [section, panels] of Object.entries({
    teach: { points: 'teach-point', grasp: 'manual-grasp', continue: 'continuation' },
    edit: { editor: 'plan-editor', replace: 'local-replace' },
    inspect: { diagnostic: 'diagnostic', runtime: 'workpiece-state' },
  })) {
    await click('page-' + section)
    for (const [tool, panel] of Object.entries(panels)) {
      await click('tool-' + tool)
      await visible(panel + '-panel')
      assert.equal(await page.locator('.panel-scroll > section:visible').count(), 1)
    }
  }
  await click('page-display')
  await capture('display')
  assert.equal(await page.locator('.inspector:visible, .left-rail:visible').count(), 0)
  assert(await canvas.evaluate(el => el.isConnected))
  await click('page-solve')
  await visible('pose-solve-panel')
  assert.equal(await byId('pose-solve-status').getAttribute('data-status'), 'solved')
  await capture('pose')
  await click('page-project')
  await click('project-save-draft')
  await visible('project-package-message')
  await click('project-restore-draft')
  await visible('confirm-replacement')
  await page.keyboard.press('Escape')
  assert.equal(await byId('plan-status').getAttribute('data-state'), 'ready')
  await click('page-scene')
  await visible('robot-current-name')
  await click('width-plus')
  assert.match(await byId('workbench-width-value').innerText(), /1\.55 m/)
  await click('width-minus')
  assert.match(await byId('workbench-width-value').innerText(), /1\.50 m/)
  await click('theme-switch')
  await capture('paper')
  await click('lang-en')
  for (const width of [1440, 1280, 1025, 768, 390, 360]) {
    await page.setViewportSize({ width, height: 800 })
    assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), 'overflow ' + width)
    await visible('page-display')
    await visible('add-obstacle')
  }
  assert.deepEqual(errors, [])
  console.log('Workspace navigation, task and pose solving, draft dialog, width, state and responsive layout passed')
} finally {
  await browser.close()
}
