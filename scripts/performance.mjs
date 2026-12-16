import { chromium } from 'playwright'

const browser = await chromium.launch()
const trace = process.argv.includes('--trace')
const stats = (times) => {
  times.sort((a, b) => a - b)
  return {
    frames: times.length,
    p95: +times[Math.ceil(0.95 * times.length) - 1].toFixed(2),
    under16_7: Math.round((1000 * times.filter((ms) => ms < 16.69999).length) / times.length) / 10,
    worst: +times.at(-1).toFixed(2),
  }
}
const base = process.env.PLAYWRIGHT_TEST_BASE_URL || 'http://127.0.0.1:3000'
for (const [width, height] of [
  [390, 844],
  [320, 568],
  [1440, 900],
]) {
  const mobile = width < 500
  const page = await browser.newPage({ viewport: { width, height }, isMobile: mobile, hasTouch: mobile })
  const session = await page.context().newCDPSession(page)
  await session.send('Emulation.setCPUThrottlingRate', { rate: 4 })
  await page.addInitScript(() => {
    window.vitals = { lcp: 0, cls: 0 }
    new PerformanceObserver((list) => {
      for (const e of list.getEntries()) window.vitals.lcp = e.startTime
    }).observe({ type: 'largest-contentful-paint', buffered: true })
    new PerformanceObserver((list) => {
      for (const e of list.getEntries()) if (!e.hadRecentInput) window.vitals.cls += e.value
    }).observe({ type: 'layout-shift', buffered: true })
  })
  await page.goto(base)
  await page.waitForSelector('[data-ready]')
  await page.evaluate(() => document.fonts.ready)
  await page.waitForTimeout(750)
  console.log(width, await page.evaluate(() => window.vitals))
  for (const test of ['idle', 'run', 'inline', 'project']) {
    // Rendering task duration (including layout and paint) and rAF
    // intervals answer different questions. Collect the former separately
    // so the tracing overhead never affects the normal pacing benchmark.
    const tasks = []
    const collect = ({ value }) => {
      for (const e of value) {
        if (
          Number.isFinite(e.dur) &&
          e.name === 'ThreadControllerImpl::RunTask' &&
          e.args?.src_func === 'ScheduledActionSendBeginMainFrame'
        ) {
          tasks.push(e.dur / 1000)
        }
      }
    }
    if (trace) {
      session.on('Tracing.dataCollected', collect)
      await session.send('Tracing.start', { categories: 'toplevel,devtools.timeline' })
    }
    const times = await page.evaluate(
      async ({ test, mobile }) => {
        const samples = []
        const frame = () => new Promise(requestAnimationFrame)
        const top = test === 'inline' ? document.getElementById('experience').offsetTop : 180
        scrollTo(0, top)
        await new Promise((resolve) => setTimeout(resolve, 500))
        const x = innerWidth / 2
        let last = await frame()
        for (let i = 0; i < 180; i++) {
          if (test === 'run') {
            const y = 300 + 195 * Math.sin(0.08 * i)
            if (mobile) scrollTo(0, y)
            else
              window.dispatchEvent(
                new PointerEvent('pointermove', {
                  pointerType: 'mouse',
                  isPrimary: true,
                  clientX: x,
                  clientY: y,
                }),
              )
          } else if (test !== 'idle' && i % 30 === 0) {
            if (test === 'inline') document.querySelector('#big-vision button').click()
            else if (i % 60 === 0) document.querySelector('#apiloom a').click()
            else history.back()
          }
          const now = await frame()
          samples.push(now - last)
          last = now
        }
        return samples
      },
      { test, mobile },
    )
    if (trace) {
      const complete = new Promise((resolve) => session.once('Tracing.tracingComplete', resolve))
      await session.send('Tracing.end')
      await complete
      session.off('Tracing.dataCollected', collect)
      console.log(test, 'main thread ms', stats(tasks))
    } else console.log(test, 'frame interval ms', stats(times))
  }
  await page.close()
}
await browser.close()
