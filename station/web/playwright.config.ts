import { defineConfig } from '@playwright/test'
import { mkdtempSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { isAbsolute, join, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

const root = fileURLToPath(new URL('../../', import.meta.url))
const web = fileURLToPath(new URL('.', import.meta.url))
const python = process.env.STATION_TEST_PYTHON
  ?? join(root, 'venv', process.platform === 'win32' ? 'Scripts' : 'bin', process.platform === 'win32' ? 'python.exe' : 'python')
const directory = process.env.STATION_TEST_DATA
  ? resolve(process.env.STATION_TEST_DATA) : mkdtempSync(join(tmpdir(), 'arm-station-test-'))

export default defineConfig({
  testDir: './tests',
  workers: 1,
  timeout: 100000,
  expect: { timeout: 12000 },
  reporter: 'list',
  use: {
    baseURL: 'http://127.0.0.1:5174',
    viewport: { width: 1440, height: 1000 },
    channel: 'chrome',
    launchOptions: { args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] },
    screenshot: 'only-on-failure',
    trace: 'retain-on-failure',
  },
  webServer: [
    {
      command: '"' + (isAbsolute(python) ? python : resolve(root, python)) + '" -B -m uvicorn robotics_arm.station.api:app --host 127.0.0.1 --port 8127',
      cwd: root,
      url: 'http://127.0.0.1:8127/api/state',
      env: { STATION_DATA: directory },
      timeout: 60000,
    },
    {
      command: 'npm run dev -- --port 5174',
      cwd: web,
      url: 'http://127.0.0.1:5174/',
      env: { STATION_API: 'http://127.0.0.1:8127' },
      timeout: 60000,
    },
  ],
})
