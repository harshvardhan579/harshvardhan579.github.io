import { chromium } from 'playwright'
import { readFileSync } from 'node:fs'

const font = readFileSync('src/app/fonts/bricolage-grotesque-latin-wght-normal.woff2').toString('base64')
const browser = await chromium.launch()
const page = await browser.newPage({ viewport: { width: 1200, height: 630 } })
const name = 'Harshvardhan Singh'
const lettering = [...name]
  .map(
    (letter, i) =>
      '<span style="font-weight:' +
      Math.round(390 + 410 * Math.exp(-((i - 8) ** 2) / 7)) +
      '">' +
      letter +
      '</span>',
  )
  .join('')
await page.setContent(`
  <style>
    @font-face{font-family:Bricolage;src:url(data:font/woff2;base64,${font});font-weight:200 800}
    body{background:#f4f5ff;color:#22213d;margin:0 76px;font:36px Bricolage;letter-spacing:-.03em}
    h1{font:111px/1.1 Bricolage;letter-spacing:-.046em;margin:210px 0 26px -6px}
    div{color:#65637e}
  </style>
  <h1>${lettering}</h1><div>AI Engineer · Software Engineer</div>
`)
await page.evaluate(() => document.fonts.ready)
await page.screenshot({ path: 'src/app/opengraph-image.png' })
await browser.close()
