import { defineConfig } from '@playwright/test'

const baseURL = process.env.PLAYWRIGHT_TEST_BASE_URL || 'http://127.0.0.1:3000'
export default defineConfig({
  testDir: './e2e',
  workers: 3,
  use: { baseURL, trace: 'retain-on-failure' },
  webServer: process.env.PLAYWRIGHT_TEST_BASE_URL
    ? undefined
    : {
        command: 'npm start',
        url: baseURL,
      },
  projects: (['chromium', 'webkit'] as const).flatMap((browserName) =>
    [
      [1440, 900],
      [1024, 768],
      [390, 844],
      [375, 548],
      [390, 664],
      [430, 932],
      [360, 640],
    ].map(([width, height]) => ({
      name: browserName + '-' + width + 'x' + height,
      testIgnore: width >= 500 ? /phone\.spec\.ts/ : [],
      use: { browserName, viewport: { width, height }, isMobile: width < 500, hasTouch: width < 500 },
    })),
  ),
})
