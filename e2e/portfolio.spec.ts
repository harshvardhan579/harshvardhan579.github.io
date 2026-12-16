import { expect, test, type Locator, type Page } from '@playwright/test'
import { projectsData } from '../src/data/projects'

async function ready(page: Page, url = '/') {
  await page.goto(url)
  await page.locator('main[data-ready]').waitFor()
  await page.evaluate(() => document.fonts.ready)
}
const press = (line: Locator, touch?: boolean) => (touch ? line.tap() : line.click())
const settled = async (page: Page, name: string) => {
  await expect(page.locator('.page')).toHaveCount(1)
  await expect(page.locator('.page')).toHaveAttribute('data-page', name)
}
const width = async (loc: Locator) => (await loc.boundingBox())!.width

test('essentials, native links and optional sound', async ({ page, hasTouch, request }) => {
  await ready(page)
  await expect(page.getByRole('heading', { name: 'Harshvardhan Singh' })).toBeInViewport()
  const resume = page.getByRole('link', { name: 'Résumé' })
  await expect(resume).toBeInViewport()
  await expect(page.locator('header a[href^=mailto]')).toBeInViewport()
  const response = await request.get((await resume.getAttribute('href'))!)
  expect(response.headers()['content-type']).toBe('application/pdf')
  await expect(page.locator('#work a[data-project]')).toHaveCount(6)
  const toggle = page.getByRole('button', { name: 'Sound' })
  await expect(toggle).toHaveAttribute('aria-pressed', 'false')
  await press(toggle, hasTouch)
  await expect(toggle).toHaveAttribute('aria-pressed', 'true')
  await press(toggle, hasTouch)
  await expect(toggle).toHaveAttribute('aria-pressed', 'false')
})

test('opens in place, reverses and preserves keyboard focus', async ({ page }) => {
  await ready(page)
  await page.locator('#big-vision').scrollIntoViewIfNeeded()
  const job = page.locator('#big-vision button')
  await expect(job).toBeInViewport()
  await job.focus()
  await expect(job).toBeFocused()
  await expect(job).toHaveAttribute('data-hot', '')
  const y = (await job.boundingBox())!.y
  await job.press('Enter')
  await expect(job).toHaveAttribute('aria-expanded', 'true')
  expect((await job.boundingBox())!.y).toBeCloseTo(y, 0)
  await job.press('Enter')
  await expect(page.locator('#big-vision-body')).toHaveAttribute('hidden', 'until-found')
  await job.press('Space')
  await expect(page.locator('#big-vision-body')).toBeVisible()
  await expect(job).toBeFocused()
})

test('real project URL, mid-open reversal, exact scroll and forward', async ({ page, hasTouch }) => {
  await ready(page)
  await page.locator('#civicpulse').evaluate((e) => e.scrollIntoView())
  const scroll = await page.evaluate(() => scrollY)
  const title = page.locator('#civicpulse [data-project]')
  await page.evaluate(() => {
    document.documentElement.dataset.same = 'yes'
  })
  await press(title, hasTouch)
  await expect(page).toHaveURL(/\/projects\/civicpulse\/$/)
  await page.goBack()
  await settled(page, 'home')
  expect(await page.evaluate(() => scrollY)).toBe(scroll)
  await expect(page.locator('html')).toHaveAttribute('data-same', 'yes')
  await page.goForward()
  await settled(page, 'civicpulse')
  await expect(page.getByRole('heading', { level: 1 })).toContainText('CivicPulse')
  await press(page.locator('.heading'), hasTouch)
  await settled(page, 'home')
  expect(await page.evaluate(() => scrollY)).toBe(scroll)
})

test('filter covers both groups, with no empty copy', async ({ page, hasTouch }) => {
  await ready(page, '/projects/')
  const choose = (name: string) => press(page.getByRole('button', { name, exact: true }), hasTouch)
  await choose('Hardware')
  await expect(page.locator('.row:visible,.work-item:visible')).toHaveCount(1)
  await expect(page.locator('.row:visible,.work-item:visible')).toContainText('Pipelined Processor')
  await choose('Data')
  await expect(page.locator('#database-system-development')).toBeVisible()
  await choose('AI / ML')
  await expect(page.locator('#apiloom')).toBeVisible()
  await expect(page.locator('#comprehensive-blockchain-infrastructure')).not.toBeVisible()
  await choose('All')
  await expect(page.locator('.row:visible,.work-item:visible')).toHaveCount(18)
})

test('old anchors and query strings reach content', async ({ page }) => {
  for (const [url, selector] of [
    ['/#work', '#work'],
    ['/#contact', '#contact'],
    ['/?tab=profile', '#about'],
    ['/?section=skills', '#skills'],
    ['/?tab=education', '#masters'],
    ['/projects/#academic', '#academic'],
    ['/projects/apiloom/?tab=architecture', '#architecture'],
    ['/projects/apiloom/?section=results', '#results'],
  ]) {
    await ready(page, url)
    await expect(page.locator(selector)).toBeInViewport()
  }
})

test('peak widths stay inside the viewport after rotation', async ({ page, viewport }) => {
  await ready(page)
  await page.locator('#academic > button').click()
  await page.waitForTimeout(450)
  for (const size of [viewport!, { width: viewport!.height, height: viewport!.width }]) {
    await page.setViewportSize(size)
    const target = page.locator('#bert-yelp-review-curriculum button')
    await target.focus()
    await target.press('Enter')
    await page.waitForTimeout(450)
    const overflows = await page
      .locator('.title,.name,.hint,.year')
      .evaluateAll((nodes) =>
        nodes
          .filter(
            (node) =>
              node.getBoundingClientRect().right > innerWidth || node.getBoundingClientRect().left < 0,
          )
          .map((n) => n.textContent),
      )
    expect(overflows).toEqual([])
  }
})

test('run follows focus or pointer, and reduced motion is immediate', async ({ page, hasTouch }) => {
  await ready(page)
  const first = page.locator('#big-vision .title')
  await first.scrollIntoViewIfNeeded()
  const rest = await width(first)
  if (hasTouch)
    await page.evaluate(() => {
      document.querySelector('#big-vision button')!.dispatchEvent(new KeyboardEvent('keydown'))
      ;(document.querySelector('#big-vision button') as HTMLElement).focus()
    })
  else await first.hover()
  await expect.poll(() => width(first)).toBeGreaterThan(rest * 1.25)
  await page.emulateMedia({ reducedMotion: 'reduce' })
  await expect.poll(() => first.evaluate((el) => getComputedStyle(el).fontWeight)).toBe('710')
  await expect
    .poll(() => first.evaluate((el) => new DOMMatrix(getComputedStyle(el).transform).a))
    .toBeCloseTo(20 / 27, 4)
  const line = page.locator('#masters button')
  await press(line, hasTouch)
  await expect(page.locator('#masters-body')).toHaveCSS('height', /[1-9]\d*.*px/)
  await expect(page.locator('#masters-body')).toHaveAttribute('style', /height: auto/)
})

test('all six static entries lead to the next, including wraparound', async ({ page, hasTouch }) => {
  for (const [i, p] of projectsData.entries()) {
    await ready(page, '/projects/' + p.slug + '/')
    const next = projectsData[(i + 1) % projectsData.length]
    await expect(page.locator('h1')).toHaveText(p.title)
    await expect(page.locator('.next a')).toHaveAttribute('href', '/projects/' + next.slug + '/')
    expect((await page.locator('.heading').boundingBox())!.width).toBeLessThan(
      page.viewportSize()!.width,
    )
  }
  await page.evaluate(() => scrollTo(0, document.body.scrollHeight))
  if (!hasTouch) await page.mouse.wheel(0, 1200)
  else await page.evaluate(() => scrollBy(0, 1200))
  await expect(page).toHaveURL(/hybrid-ml-scheduler\/$/)
  await press(page.locator('.next a'), hasTouch)
  await settled(page, 'apiloom')
})

test('the next project requires a fresh pull, with an early release to cancel', async ({
  page,
  hasTouch,
  browserName,
}) => {
  await ready(page, '/projects/apiloom/')
  await page.evaluate(() => scrollTo(0, document.body.scrollHeight))
  const next = page.locator('.next a')
  const rect = (await next.boundingBox())!
  const x = rect.x + 60,
    y = rect.y + rect.height / 2
  const session =
    hasTouch && browserName === 'chromium' ? await page.context().newCDPSession(page) : null
  async function drag(distance: number) {
    if (session) {
      const point = (y: number) => [{ x, y }]
      await session.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: point(y) })
      for (let i = 1; i <= 6; i++)
        await session.send('Input.dispatchTouchEvent', {
          type: 'touchMove',
          touchPoints: point(y - (distance * i) / 6),
        })
      await session.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] })
    } else if (hasTouch) {
      // Playwright WebKit supports taps only. Exercise its DOM touch handlers.
      await next.evaluate((node, distance) => {
        for (const type of ['touchstart', 'touchmove', 'touchend']) {
          const e = new Event(type, { bubbles: true, cancelable: true })
          Object.defineProperty(e, 'touches', {
            value:
              type === 'touchend'
                ? []
                : [{ clientX: 80, clientY: innerHeight - 60 - (type === 'touchmove' ? distance : 0) }],
          })
          node.dispatchEvent(e)
        }
      }, distance)
    } else {
      await page.mouse.move(x, y)
      await page.mouse.down()
      await page.mouse.move(x, y - distance, { steps: 6 })
      await page.mouse.up()
    }
  }
  await drag(44)
  await page.waitForTimeout(500)
  await settled(page, 'apiloom')
  await drag(123)
  await settled(page, 'civicpulse')
})

test('without JavaScript, details and ordinary links remain usable', async ({ browser, baseURL }) => {
  const page = await browser.newPage({ javaScriptEnabled: false, baseURL })
  await page.goto('/')
  await expect(page.getByText(/Mentored 100/)).toBeVisible()
  await page.locator('#apiloom [data-project]').click()
  await expect(page.getByText('Acyclic Plan Schema')).toBeVisible()
  await expect(page.getByRole('link', { name: 'Source' })).toBeVisible()
  await page.close()
})

test('name pressure and find-in-page disclosure', async ({ page }) => {
  await ready(page)
  const letter = page.locator('.name span span').nth(5)
  const weight = await letter.evaluate((el) => +getComputedStyle(el).fontWeight)
  const name = (await letter.boundingBox())!
  await page.mouse.move(name.x + name.width / 2, name.y + name.height / 2)
  await expect
    .poll(() => letter.evaluate((el) => +getComputedStyle(el).fontWeight))
    .toBeGreaterThan(weight + 120)
  await page.mouse.move(2, 1)
  await expect.poll(() => letter.evaluate((el) => +getComputedStyle(el).fontWeight)).toBe(weight)
  const panel = page.locator('#masters-body')
  await panel.dispatchEvent('beforematch')
  await expect(panel).toBeVisible()
  await expect(page.locator('#masters button')).toHaveAttribute('aria-expanded', 'true')
})

test('a caught project tracks a drag and can be released back to work', async ({
  page,
  hasTouch,
  browserName,
}) => {
  await ready(page)
  await page.locator('#apiloom').evaluate((e) => e.scrollIntoView())
  const scroll = await page.evaluate(() => scrollY)
  await press(page.locator('#apiloom [data-project]'), hasTouch)
  await settled(page, 'apiloom')
  const title = page.locator('.heading span')
  const box = (await title.boundingBox())!
  const x = box.x + box.width / 2,
    y = box.y + box.height / 2
  const session =
    hasTouch && browserName === 'chromium' ? await page.context().newCDPSession(page) : null
  if (session) {
    await session.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [{ x, y }] })
    await session.send('Input.dispatchTouchEvent', {
      type: 'touchMove',
      touchPoints: [{ x, y: y + 24 }],
    })
    await session.send('Input.dispatchTouchEvent', {
      type: 'touchMove',
      touchPoints: [{ x, y: y + 52 }],
    })
  } else {
    await page.mouse.move(x, y)
    await page.mouse.down()
    await page.mouse.move(x, y + 52, { steps: 4 })
  }
  const moved = (await title.boundingBox())!
  expect(moved.y + moved.height / 2 - y).toBeCloseTo(52, 0)
  if (session) {
    await session.send('Input.dispatchTouchEvent', {
      type: 'touchMove',
      touchPoints: [{ x, y: y + 140 }],
    })
    await session.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] })
  } else {
    await page.mouse.move(x, y + 140)
    await page.mouse.up()
  }
  await settled(page, 'home')
  expect(await page.evaluate(() => scrollY)).toBe(scroll)
})

test('all words and maps are reachable, without shifting the timeline', async ({ page, hasTouch }) => {
  await ready(page)
  const canvas = page.locator('canvas[data-ready]')
  await canvas.waitFor()
  const timeline = page.locator('.timeline')
  const top = () => timeline.evaluate((el) => el.getBoundingClientRect().top + scrollY)
  const initial = await top()
  await canvas.press('Home')
  await expect(canvas).toHaveAttribute('aria-valuenow', '1')
  await canvas.press('End')
  await expect(canvas).toHaveAttribute('aria-valuenow', '144')
  await canvas.press('ArrowLeft')
  await expect(canvas).toHaveAttribute('aria-valuenow', '143')
  const words = page.locator('[data-word]')
  await expect(words).toHaveCount(24)
  await words.nth(18).press('ArrowRight')
  await expect(words.nth(19)).toBeFocused()
  await press(words.nth(4), hasTouch)
  await expect(words.nth(4)).toHaveAttribute('aria-pressed', 'true')
  await expect(page.locator('.caption')).toContainText('computer-vision')
  expect(await top()).toBeCloseTo(initial, 0)
  await page.emulateMedia({ colorScheme: 'dark', reducedMotion: 'reduce' })
  await press(canvas, hasTouch)
  await expect(page.locator('.caption')).toContainText('FacebookAI/roberta-base')
  expect(await page.evaluate(() => document.documentElement.scrollWidth)).toBe(
    page.viewportSize()!.width,
  )
})
test('examples respond and preserve state through a project turn', async ({ page, hasTouch }) => {
  await ready(page)
  const tap = async (selector: string) => press(page.locator(selector), hasTouch)
  await tap('#apiloom .go')
  await tap('#apiloom .go')
  await expect(page.locator('#apiloom .mini')).toContainText('UNKNOWN_OUTCOME')
  await tap('#civicpulse .invalid')
  await expect(page.locator('#civicpulse')).toContainText('All three match')
  await tap('#civicpulse [data-case]')
  await settled(page, 'civicpulse')
  await expect(page.locator('.showcase')).toContainText('All three match')
  await expect(page.locator('.reading')).toContainText('3 of 3')
  await page.locator('.number').first().press('ArrowRight')
  await expect(page.locator('.reading')).toContainText('2 of 3')
  await page.locator('.number').first().press('ArrowLeft')
  await page.goBack()
  await settled(page, 'home')
  await expect(page.locator('#civicpulse')).toContainText('All three match')
  await tap('.game-control')
  await expect(page.locator('.game-control')).toContainText('Pause')
  await tap('.game-control')
  await tap('.graph button:last-child')
  await expect(page.locator('.evidence .bad').first()).toContainText('Cost')
  await tap('.hip')
  await expect(page.locator('.form')).toContainText('Now lift')
  await tap('.hip')
  await expect(page.locator('.reps strong')).toHaveText('1')
  await tap('.actions button:nth-child(3)')
  await expect(page.locator('.scheduler')).toContainText('Optimal across 256')
})
test('skills name the work and deep sections alone are collapsed', async ({ page, hasTouch }) => {
  await ready(page)
  await press(page.getByRole('button', { name: 'PyTorch', exact: true }), hasTouch)
  await expect(page.locator('#ai-ml .usage')).toContainText('Hybrid ML Scheduler')
  await ready(page, '/projects/apiloom/')
  for (const selector of ['#results', '#details', '#architecture figure', '#tools', '#improvements'])
    await expect(page.locator(selector)).toBeVisible()
  await expect(page.locator('#decisions-body')).not.toBeVisible()
  await page.locator('#decisions button').press('Enter')
  await expect(page.locator('#decisions-body')).toBeVisible()
})
