import { test, expect, type Page, type Locator } from '@playwright/test'
import { projectsData } from '../src/data/projects'

const press = (page: Page, el: Locator) => (page.viewportSize()!.width < 500 ? el.tap() : el.click())
async function scene(page: Page, i: number) {
  const s = page.locator('[data-scene="' + i + '"]')
  await s.evaluate((el) => el.scrollIntoView({ block: 'start' }))
  await expect(s.locator('.frame')).toHaveAttribute('data-active', '')
  return s
}
test('the night is playable, remembers lights and closes with my actions', async ({ page }) => {
  const errors: string[] = []
  page.on('pageerror', (e) => errors.push(e.message))
  await page.goto('/')
  await page.waitForSelector('main[data-ready]')
  await expect(page.locator('canvas')).toHaveCount(1)
  const sound = page.locator('.sound')
  await expect(sound).toHaveText('Sound is off')
  await press(page, sound)
  await expect(sound).toHaveText('Sound is on')
  const top = await scene(page, 0)
  const hit = top.locator('.hit')
  await hit.focus()
  await page.keyboard.press('Home')
  await hit.evaluate((el) => {
    for (let i = 1; i < 144; i++) el.dispatchEvent(new KeyboardEvent('keydown', { key: 'ArrowRight' }))
  })
  await expect(top.locator('.prompt')).toContainText('Full house')
  await page.reload()
  await expect(top.locator('.prompt')).toContainText('Every light is still on')
  await hit.press('Space')
  await hit.press('ArrowRight')
  await expect(top.locator('.prompt')).toContainText('1 of 144')
  const rows = await scene(page, 1)
  await press(page, rows.locator('[data-row="1"]'))
  await expect(rows.locator('[data-row="1"]')).toHaveAttribute('aria-pressed', 'true')
  const attention = await scene(page, 2)
  await expect(attention.locator('.prompt')).toContainText('“it” to “AI”')
  await press(page, attention.locator('[data-word="4"]'))
  await expect(attention.locator('[data-word="4"]')).toHaveAttribute('aria-pressed', 'true')
  await page.keyboard.press('ArrowRight')
  await attention.locator('.hit').press('End')
  await expect(attention.locator('.prompt')).toContainText('Layer 12, head 12')
  const gate = await scene(page, 3)
  await press(page, gate.locator('.action'))
  await expect(gate.locator('.prompt')).toContainText('131 still waiting')
  await gate.locator('.action').evaluate((el) => {
    for (let i = 0; i < 131; i++) (el as HTMLElement).click()
  })
  await expect(gate.locator('.action')).toHaveText('Start again')
  const sweep = await scene(page, 4)
  await sweep.locator('.hit').press('End')
  await expect(sweep.locator('.prompt')).toContainText('All 7')
  const arcade = await scene(page, 5)
  await arcade.locator('.hit').press('ArrowRight')
  await expect(arcade.locator('.prompt')).toContainText('out.')
  const bridge = await scene(page, 6)
  for (let i = 0; i < 3; i++) await press(page, bridge.locator('.action'))
  await expect(bridge.locator('.prompt')).toContainText('Not enough')
  await press(page, bridge.locator('.action'))
  await expect(bridge.locator('.prompt')).toContainText('three')
  const form = await scene(page, 7)
  await form.locator('.hit').press('End')
  await expect(form.locator('.angle strong')).toHaveText('69°')
  await expect(form.locator('.prompt')).toContainText('stand')
  await form.locator('.hit').press('Home')
  await expect(form.locator('.prompt')).toContainText('1 rep')
  const schedule = await scene(page, 8)
  await press(page, schedule.locator('.action'))
  await expect(schedule.locator('.finish')).toHaveText('17')
  await press(page, schedule.locator('.action'))
  await expect(schedule.locator('.finish')).toHaveText('23')
  await scene(page, 9)
  const about = await scene(page, 10)
  for (const b of await about.locator('button').all()) {
    await press(page, b)
    await expect(b).toHaveAttribute('aria-pressed', 'true')
  }
  const morning = await scene(page, 11)
  await expect(page.locator('time')).toHaveText('7:12 am')
  await expect(morning.locator('.prompt')).toContainText(
    'switched on 1 window, approved 132 requests, caught 7 fake numbers',
  )
  await expect(morning.locator('.prompt')).toContainText('did 1 squat')
  expect(errors).toEqual([])
})
test('reduced motion, page handoff and history keep a single canvas', async ({ page }) => {
  await page.emulateMedia({ reducedMotion: 'reduce' })
  await page.goto('/#work')
  const gate = await scene(page, 3)
  await press(page, gate.locator('.action'))
  const canvas = await page.locator('canvas').elementHandle()
  await gate.locator('[data-case]').scrollIntoViewIfNeeded()
  const y = await page.evaluate(() => scrollY)
  await press(page, gate.locator('[data-case]'))
  await expect(page).toHaveURL(/projects\/apiloom\/$/)
  await expect(page.locator('article .prompt')).toContainText('131')
  expect(await canvas!.evaluate((c) => c === document.querySelector('canvas'))).toBeTruthy()
  await page.goBack()
  await expect(page.locator('main')).toHaveAttribute('data-page', 'home')
  await expect.poll(() => page.evaluate(() => scrollY)).toBe(y)
  await expect(gate.locator('.prompt')).toContainText('131')
  for (let i = 0; i < 12; i++) {
    const s = await scene(page, i)
    const inside = await s.locator('.copy').evaluate((el) => {
      const r = el.getBoundingClientRect()
      return (
        r.top >= document.querySelector('nav')!.getBoundingClientRect().bottom - 1 &&
        r.bottom <= innerHeight + 1 &&
        document.documentElement.scrollWidth <= innerWidth
      )
    })
    if (page.viewportSize()!.width < 500) {
      const bounds = await s.evaluate((el) => {
        const b = el.querySelector('.copy')!.getBoundingClientRect()
        const band = document.querySelector('canvas')!.getBoundingClientRect()
        return [
          Math.round(b.top - band.bottom),
          b.bottom <= el.getBoundingClientRect().bottom,
          document.documentElement.scrollWidth <= innerWidth,
        ]
      })
      expect(bounds).toEqual([18, true, true])
    } else expect(inside, 'scene ' + i).toBe(true)
    const controls = await s
      .locator('a:visible, button:visible, [tabindex="0"]:visible')
      .evaluateAll((nodes) => nodes.filter((node) => (node as HTMLElement).tabIndex >= 0).length)
    expect(controls).toBeLessThanOrEqual(6)
    if (i === 9) {
      await s.locator('.skills span').first().press('ArrowRight')
      await expect(s.locator('.skills span').nth(1)).toBeFocused()
    }
  }
})
test('old section links, filters and static project pages', async ({ page }) => {
  await page.goto('/?section=education')
  await expect(page.locator('main')).toHaveAttribute('data-current', '1')
  await page.goto('/#academic')
  await expect(page.locator('#academic details')).toHaveCount(12)
  await press(page, page.getByRole('button', { name: 'Hardware' }))
  await expect(page.locator('.work-link')).toHaveCount(0)
  await press(page, page.getByRole('button', { name: 'All', exact: true }))
  await expect(page.locator('.work-link')).toHaveCount(6)
  for (const p of projectsData) {
    await page.goto('/projects/' + p.slug + '/?tab=results')
    await expect(page.locator('#results')).toHaveAttribute('open', '')
    await expect(page.locator('h1')).toHaveText(p.title)
    await expect(page.locator('#problem')).toContainText(p.problem)
    await expect(page.locator('#interview')).toContainText(p.interview)
  }
})
test('script-free reading and résumé', async ({ browser, baseURL, page }) => {
  const reader = await browser.newPage({
    baseURL,
    viewport: page.viewportSize(),
    javaScriptEnabled: false,
  })
  await reader.goto('/')
  await expect(reader.locator('#about h2')).toBeVisible()
  await expect(reader.locator('[data-case]')).toHaveCount(6)
  await expect(reader.locator('.prompt.requires-js').first()).toBeHidden()
  const resume = await reader.request.get(
    (await reader.locator('#top .go').getAttribute('href')) as string,
  )
  expect(resume.headers()['content-type']).toBe('application/pdf')
  await reader.close()
})
