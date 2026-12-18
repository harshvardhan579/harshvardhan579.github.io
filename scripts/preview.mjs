// Generate a static share image and a crop of four windows from the actual opening frame.
import { chromium } from 'playwright'
import { writeFileSync } from 'node:fs'
const browser = await chromium.launch()
try {
  const page = await browser.newPage({ viewport: { width: 1200, height: 630 } })
  await page.goto(process.env.PLAYWRIGHT_TEST_BASE_URL || 'http://127.0.0.1:3000')
  await page.waitForSelector('main[data-ready]')
  await page.evaluate(() => document.fonts.ready)
  await page.addStyleTag({
    content:
      '.topbar>*:not(.name),.links,.prompt{display:none}.name{font-size:24px}.topbar{padding:60px 7vw}.copy p{font-size:23px}.by{font-size:18px!important}.hi{font-size:66px}#top .frame{padding-top:6svh}',
  })
  await page.waitForTimeout(400)
  await page.screenshot({ path: 'src/app/opengraph-image.png' })
  const icon = await page.evaluate(() => {
    const photo = document.querySelector('canvas')
    const crop = document.createElement('canvas')
    crop.width = crop.height = 96
    const r = document.querySelector('#top .drawing').getBoundingClientRect(),
      u = r.width
    crop
      .getContext('2d')
      .drawImage(photo, r.left + u * 0.64, r.top + u * 0.355, u * 0.14, u * 0.15, 0, 0, 96, 96)
    return crop.toDataURL().split(',')[1]
  })
  writeFileSync('src/app/icon.png', Buffer.from(icon, 'base64'))
} finally {
  await browser.close()
}
