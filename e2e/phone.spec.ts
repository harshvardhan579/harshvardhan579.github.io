import { test, expect, type Page } from '@playwright/test'

async function openScene(page: Page, index: number) {
  const s = page.locator('[data-scene="' + index + '"]')
  await s.evaluate((el) => el.scrollIntoView())
  await expect(s.locator('.frame')).toHaveAttribute('data-active', '')
  return s
}
async function geometry(page: Page) {
  return page.evaluate(() => {
    const canvas = document.querySelector('canvas')!,
      bar = document.querySelector('nav')!.offsetHeight
    const stage = canvas.offsetHeight - bar
    return {
      bar,
      stage,
      x: innerWidth / 2,
      y: bar + stage / 2,
      u: Math.min(innerWidth * 0.88, stage * 0.94),
    }
  })
}
test.beforeEach(async ({ page, hasTouch }) => {
  test.skip(!hasTouch, 'Portrait phones only')
  await page.goto('/')
  await page.waitForSelector('main[data-ready]')
})
test('a toolbar resize leaves the band and every painted pixel in place', async ({ page }) => {
  const { width, height } = page.viewportSize()!
  const { bar, stage } = await geometry(page)
  expect(stage).toBe(Math.round(Math.min(380, height * 0.4, width * 0.92)))
  await openScene(page, 1)
  await page.evaluate(() => {
    const next = document.querySelector<HTMLElement>('#attention')!.offsetTop
    scrollTo(0, next - innerHeight * 0.275)
  })
  await page.waitForTimeout(690)
  const snapshot = () =>
    page.evaluate(() => {
      const canvas = document.querySelector('canvas')!
      return [scrollY, canvas.width, canvas.height, canvas.offsetHeight, canvas.toDataURL()]
    })
  const first = await snapshot()
  for (const h of [height + 90, height]) {
    await page.setViewportSize({ width, height: h })
    await page.waitForTimeout(200)
    const now = await snapshot()
    expect(now.slice(0, 4)).toEqual(first.slice(0, 4))
    expect(now[4] === first[4]).toBe(true)
  }
  await page.setViewportSize({ width, height: height + 160 })
  await expect
    .poll(async () => (await geometry(page)).stage + bar)
    .toBe(bar + Math.round(Math.min(380, (height + 160) * 0.4, width * 0.92)))
})
test('taps light a cross, select calendar slices and heads, rerun a check, launch balls and count a hold', async ({
  page,
  browserName,
}) => {
  const { x, y, u } = await geometry(page)
  const tap = (a = 0, b = 0) => page.touchscreen.tap(x + u * a, y + u * b)
  const building = await openScene(page, 0)
  await page.evaluate(() => localStorage.setItem('lights', '0'.repeat(144)))
  await page.reload()
  await expect(building.locator('.prompt')).toContainText('0 lights')
  await tap(0.035, 0.046)
  await expect(building.locator('.prompt')).toHaveText('5 of 144 on.')
  const timeline = await openScene(page, 1)
  const row = timeline.locator('[data-row="0"]')
  await row.tap()
  await expect(row).toHaveAttribute('aria-pressed', 'true')
  await row.tap()
  await expect(row).toHaveAttribute('aria-pressed', 'false')
  const q = Math.min((x * 2 - 72) / 12, u / 8.2)
  for (const i of [1, 2, 3]) {
    await page.touchscreen.tap(x + 16 - 1.5 * q, y)
    await expect(timeline.locator('[data-row="' + i + '"]')).toHaveAttribute('aria-pressed', 'true')
  }
  const ai = await openScene(page, 2)
  await tap(0.44, 0.44)
  await expect(ai.locator('.hit')).toHaveAttribute('aria-valuenow', '144')
  await page.waitForTimeout(260)
  await ai.locator('[data-word="4"]').tap()
  await expect(ai.locator('[data-word="4"]')).toHaveAttribute('aria-pressed', 'true')
  await expect(ai.locator('.prompt')).toContainText('Layer 12, head 12')
  const gate = await openScene(page, 3)
  await gate.locator('button.action').tap()
  await expect(gate.locator('.prompt')).toContainText('131')
  const checker = await openScene(page, 4)
  await expect(checker.locator('.prompt')).toContainText('Tap the windows')
  for (let j = 0; j < 2; j++) {
    await tap()
    await expect(checker.locator('.prompt')).toContainText('of 7')
    await expect(checker.locator('.prompt')).toContainText('All 7 caught')
  }
  const game = await openScene(page, 5)
  await page.waitForTimeout(980)
  await expect(game.locator('.prompt')).toHaveText('Tap to add a ball.')
  for (let i = 0; i < 6; i++) await tap()
  await expect(game.locator('.hit')).toHaveAttribute('aria-label', /^6 balls/)
  await expect(game.locator('.prompt')).toContainText('out.')
  const bridge = await openScene(page, 6)
  for (const dx of [-0.33, 0, 0.33]) await tap(dx, 0.12)
  await expect(bridge.locator('.prompt')).toContainText('Not enough')
  await bridge.locator('.action').tap()
  await expect(bridge.locator('.prompt')).toContainText('three')
  const body = await openScene(page, 7)
  const cd = browserName === 'chromium' ? await page.context().newCDPSession(page) : null
  if (cd) await cd.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [{ x: 32, y }] })
  else {
    await page.mouse.move(32, y)
    await page.mouse.down()
  }
  await expect(body.locator('.prompt')).toContainText('Let go to stand.')
  await expect(body.locator('.angle strong')).toHaveText('69°')
  if (cd) await cd.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] })
  else await page.mouse.up()
  await expect(body.locator('.prompt')).toContainText('1 rep')
  const scheduler = await openScene(page, 8)
  await scheduler.locator('.action').tap()
  await expect(scheduler.locator('.finish')).toHaveText('17')
  const skills = await openScene(page, 9)
  await skills.locator('.skills span').last().scrollIntoViewIfNeeded()
  await skills.locator('.skills span').last().tap()
  const about = await openScene(page, 10)
  for (const word of await about.locator('button').all()) {
    await word.tap()
    await expect(word).toHaveAttribute('aria-pressed', 'true')
  }
  const contact = await openScene(page, 11)
  await expect(contact.locator('a.go')).toHaveAttribute('href', /^mailto:/)
  await expect(contact.locator('.prompt')).toContainText('did 1 squat')
})
test('the band allows vertical page scrolling without playing', async ({ page, browserName }) => {
  const { x, y } = await geometry(page)
  const cd = browserName === 'chromium' ? await page.context().newCDPSession(page) : null
  for (const i of [0, 4, 5, 7]) {
    const scene = await openScene(page, i)
    const original = await scene.locator('.prompt').textContent()
    const first = await page.evaluate(() => scrollY)
    if (cd) {
      for (let j = 0; j <= 12; j++) {
        await cd.send('Input.dispatchTouchEvent', {
          type: j ? 'touchMove' : 'touchStart',
          touchPoints: [{ x: x + j, y: y + 46 - j * 10 }],
        })
        await page.waitForTimeout(20)
      }
      await page.waitForTimeout(140)
      await cd.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] })
    } else {
      // Mobile WebKit only exposes single taps through Playwright. Exercise
      // a cancelled pointer stream, then the browser's own page scroll.
      const cancelled = await page.locator('canvas').evaluate(
        (el, { x, y }) => {
          const send = (type: string, dy: number) =>
            el.dispatchEvent(
              new PointerEvent(type, {
                isPrimary: true,
                pointerType: 'touch',
                clientX: x,
                clientY: y + dy,
                bubbles: true,
                cancelable: true,
              }),
            )
          return [
            send('pointerdown', 0),
            send('pointermove', -30),
            send('pointercancel', -35),
            getComputedStyle(el).touchAction,
          ]
        },
        { x, y },
      )
      expect(cancelled).toEqual([true, true, true, 'pan-y pinch-zoom'])
      await page.keyboard.press('PageDown')
    }
    await expect.poll(() => page.evaluate(() => scrollY)).toBeGreaterThan(first + 30)
    await page.waitForTimeout(340)
    await expect(scene.locator('.prompt')).toHaveText(original!)
  }
})
