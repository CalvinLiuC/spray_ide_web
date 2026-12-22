import { defineConfig } from '@playwright/test'

const baseURL = 'http://127.0.0.1:5197'
export default defineConfig({
  testDir: './e2e',
  workers: 1,
  timeout: 45000,
  use: {
    baseURL,
    channel: process.env.PW_CHANNEL || (process.platform === 'win32' ? 'msedge' : undefined),
    launchOptions: { args: ['--enable-unsafe-swiftshader'] },
    viewport: { width: 1360, height: 820 },
  },
  webServer: { command: 'npm run preview -- --port 5197 --strictPort', url: baseURL },
})
