// Render the same local font, computed map and colours as the exported site.
import { chromium } from 'playwright'
import { writeFileSync } from 'node:fs'
import data from '../src/lib/attention.json' with { type: 'json' }

const browser = await chromium.launch()
try {
  const page = await browser.newPage({ viewport: { width: 1200, height: 630 }, colorScheme: 'light' })
  await page.goto(process.env.PLAYWRIGHT_TEST_BASE_URL || 'http://127.0.0.1:3000')
  await page.waitForSelector('.maps[data-ready]')
  await page.evaluate(() => document.fonts.ready)
  await page.addStyleTag({
    content:
      '.page{padding-top:80px}section,footer,.personal{display:none}.caption{font-size:17px;max-width:48ch;margin-top:26px}.hero{align-items:center;gap:42px}.role{margin-bottom:32px}',
  })
  await page.evaluate(() => {
    document.querySelector('.caption').textContent = '144 attention maps · FacebookAI/roberta-base'
  })
  await page.screenshot({ path: 'src/app/opengraph-image.png' })
  const icon = await page.evaluate((head) => {
    const canvas = document.querySelector('canvas')
    // Crop the selected square from the initial 12 by 12 lens.
    function span(index, length) {
      const widths = Array.from(
        { length: 12 },
        (_, i) => 1 + 0.55 * 1.9 * Math.exp(-((i - index) ** 2) / 2.2),
      )
      const x = (index + 0.5) / 12
      const a = widths.slice(0, index).reduce((a, b) => a + b, 0) + widths[index] / 2
      const b = widths.reduce((a, b) => a + b) - a
      const start = Math.round(x * length * (1 - widths[index] / 2 / a)) + 3
      const end = Math.round(x * length + ((1 - x) * length * widths[index]) / 2 / b) - 3
      return [start, end - start]
    }
    const [x, w] = span(head % 12, canvas.width),
      [y, h] = span(Math.floor(head / 12), canvas.height)
    const icon = document.createElement('canvas')
    icon.width = icon.height = 96
    const c = icon.getContext('2d')
    c.imageSmoothingEnabled = false
    c.drawImage(canvas, x, y, w, h, 0, 0, 96, 96)
    return icon.toDataURL().split(',')[1]
  }, data.head)
  writeFileSync('src/app/icon.png', Buffer.from(icon, 'base64'))
  for (const theme of ['dark', 'light']) {
    await page.emulateMedia({ colorScheme: theme })
    await page.waitForTimeout(100)
    await page.locator('.maps').screenshot({ path: 'public/attention-' + theme + '.png' })
  }
} finally {
  await browser.close()
}
