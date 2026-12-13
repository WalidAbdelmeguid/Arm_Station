import { test, expect, type Page } from '@playwright/test'
import type { Snapshot } from '../src/state'

const state = async (page: Page): Promise<Snapshot> => (await page.request.get('/api/state')).json()

async function open(page: Page, verify = false) {
  await page.goto(verify ? '/?verify=1' : '/')
  await expect(page.getByRole('heading', { name: 'Teach & Repeat' })).toBeVisible()
  await expect(page.getByTestId('robot-view')).toHaveAttribute('data-tcp', /,/)
}

async function enable(page: Page) {
  if (!(await state(page)).enabled) await page.getByRole('button', { name: 'Enable motion', exact: true }).click()
  await expect.poll(async () => (await state(page)).enabled).toBe(true)
}

async function simulatedController(page: Page) {
  return page.evaluateHandle(async () => {
    const ws = new WebSocket(new URL('/ws', location.href).href.replace(/^http/, 'ws'))
    await new Promise<void>((resolve, reject) => {
      ws.onopen = () => resolve()
      ws.onerror = reject
    })
    let seq = 0
    const tick = window.setInterval(() => ws.send(JSON.stringify({ seq: ++seq, action: 'heartbeat' })), 400)
    return {
      send: (action: string, payload: object) => ws.send(JSON.stringify({ seq: ++seq, action, payload })),
      close: () => { window.clearInterval(tick); ws.close() },
    }
  })
}

test('switches between Drawing and Hand Tracking without a second server', async ({ page }) => {
  await open(page)
  await page.getByRole('tab', { name: 'DH Configuration' }).click()
  await page.getByRole('tab', { name: 'Hand Tracking' }).click()
  const tracking = page.frameLocator('iframe[title="Hand Tracking controls"]')
  await expect(page.getByRole('heading', { name: 'Hand Tracking', exact: true })).toBeVisible()
  await expect(page.getByRole('button', { name: 'Robot connection' })).toBeEnabled()
  await expect(tracking.getByText('Connect using Robot connection in the Arm Station header.')).toBeVisible()
  await expect(tracking.getByRole('button', { name: 'Open camera' })).toBeEnabled()
  await expect(tracking.getByRole('button', { name: 'Arrow Control' })).toBeEnabled()
  await page.getByRole('tab', { name: 'Drawing' }).click()
  await expect(page.getByRole('heading', { name: 'DH Configuration', exact: true })).toBeVisible()
  await expect(page.locator('iframe')).toHaveCount(0)
  await page.getByRole('tab', { name: 'Hand Tracking' }).click()
  await expect(tracking.getByRole('button', { name: 'Pause' })).toHaveAttribute('aria-pressed', 'true')
  await expect(tracking.getByRole('button', { name: 'Open camera' })).toBeEnabled()
})

test('jogs, illuminates the keycap, halts on release and stops on blur', async ({ page }, info) => {
  await open(page)
  await enable(page)
  await page.screenshot({ path: info.outputPath('teach-and-repeat.png'), fullPage: true })
  const starting = (await state(page)).servos[0]
  const keycap = page.getByRole('button', { name: 'Base left key A' })
  await page.keyboard.down('a')
  await expect(keycap).toHaveAttribute('aria-pressed', 'true')
  await expect.poll(async () => (await state(page)).servos[0]).toBeGreaterThan(starting + 0.75)
  await page.keyboard.up('a')
  await expect(keycap).toHaveAttribute('aria-pressed', 'false')
  await expect.poll(async () => (await state(page)).moving).toBe(false)
  const settled = (await state(page)).servos[0]
  const delay = 450
  await page.getByLabel('Jog speed', { exact: true }).focus()
  await page.keyboard.press('d')
  await page.waitForTimeout(delay)
  expect((await state(page)).servos[0]).toBe(settled)
  await page.getByRole('heading', { name: 'Teach & Repeat' }).click()
  await enable(page)
  await page.keyboard.down('d')
  await expect.poll(async () => (await state(page)).jogging).toBe(true)
  await page.evaluate(() => window.dispatchEvent(new Event('blur')))
  await expect.poll(async () => (await state(page)).enabled).toBe(false)
  await page.keyboard.up('d')
})

test('edits DH values, keeps joint state across tabs, and captures both layouts', async ({ page }, info) => {
  await open(page)
  const prior = await state(page)
  await page.getByRole('tab', { name: 'DH Configuration' }).click()
  await expect(page.getByRole('heading', { name: 'DH Configuration', exact: true })).toBeVisible()
  const length = page.getByLabel('Shoulder pitch a · cm', { exact: true })
  await length.fill(String(prior.configuration.joints[1].a + 0.4))
  await length.press('Enter')
  await expect(page.getByText('Unsaved changes')).toBeVisible()
  await page.getByRole('button', { name: 'Apply changes' }).click()
  await expect.poll(async () => (await state(page)).configuration.joints[1].a).toBe(prior.configuration.joints[1].a + 0.4)
  expect((await state(page)).servos).toEqual(prior.servos)
  await page.getByLabel('Matrix type').selectOption('cumulative')
  await page.getByLabel('Matrix joint').selectOption('2')
  await expect(page.getByLabel('Homogeneous transformation matrix').locator('span')).toHaveCount(16)
  await page.getByRole('button', { name: 'Restore original' }).click()
  await expect.poll(async () => (await state(page)).configuration.joints[1].a).toBe(prior.configuration.joints[1].a)
  await page.locator('h1').click()
  await page.screenshot({ path: info.outputPath('dh-configuration.png'), fullPage: true })
  await page.getByRole('tab', { name: 'Teach & Repeat' }).click()
  expect((await state(page)).servos).toEqual(prior.servos)
})

test('opens and exits the upright calibration reference', async ({ page }) => {
  await open(page)
  const prior = (await state(page)).servos
  await page.getByRole('tab', { name: 'DH Configuration' }).click()
  await page.getByRole('button', { name: 'Reset upright', exact: true }).click()
  await expect(page.getByText('Upright calibration preview', { exact: true })).toBeVisible()
  await expect.poll(async () => (await state(page)).preview?.direction[2]).toBeCloseTo(1, 8)
  await expect.poll(async () => {
    const tcp = await page.getByTestId('robot-view').getAttribute('data-tcp')
    return Number(tcp?.split(',')[2])
  }).toBeCloseTo(46.5, 1)
  await page.getByRole('button', { name: 'Exit upright preview', exact: true }).click()
  await expect.poll(async () => (await state(page)).preview).toBeNull()
  expect((await state(page)).servos).toEqual(prior)
})

test('positions the paper and previews vertical contact at its center', async ({ page }) => {
  await open(page)
  const before = await state(page)
  await page.getByRole('tab', { name: 'DH Configuration' }).click()
  const height = page.getByLabel('Paper surface Z', { exact: true })
  await height.fill('11')
  await height.press('Enter')
  await page.getByRole('button', { name: 'Apply changes', exact: true }).click()
  await expect.poll(async () => (await state(page)).configuration.paper?.z_cm).toBe(11)
  await page.getByRole('button', { name: 'Preview paper center', exact: true }).click()
  await expect(page.getByText('Paper center preview', { exact: true })).toBeVisible()
  await expect(page.getByTestId('paper-contact')).toHaveText('Touching paper')
  await expect.poll(async () => (await state(page)).preview?.tcp[2]).toBeCloseTo(11, 8)
  expect((await state(page)).servos).toEqual(before.servos)
  await page.getByRole('button', { name: 'Exit paper preview', exact: true }).click()
  await page.getByRole('button', { name: 'Restore original', exact: true }).click()
  await expect.poll(async () => (await state(page)).configuration.paper?.z_cm).toBe(10)
})

test('records, previews, edits, stores, and plays a trajectory', async ({ page }) => {
  await open(page)
  await enable(page)
  const prior = await state(page)
  const rows = page.getByTestId('waypoint-row')
  await page.getByRole('button', { name: 'Record waypoint' }).click()
  await expect(rows).toHaveCount(prior.waypoints.length + 1)
  const row = rows.last()
  await row.getByRole('button', { name: /^Edit / }).click()
  await page.getByRole('dialog', { name: 'Edit waypoint' }).getByText('Name', { exact: true }).locator('input').fill('Inspection pose')
  await page.getByRole('button', { name: 'Save waypoint' }).click()
  await expect(row.getByRole('rowheader')).toHaveText('Inspection pose')
  await row.getByRole('button', { name: 'Preview Inspection pose' }).click()
  await expect(page.getByText('Waypoint preview', { exact: true })).toBeVisible()
  expect((await state(page)).servos).toEqual(prior.servos)
  await row.getByRole('button', { name: 'Duplicate Inspection pose' }).click()
  await expect(rows).toHaveCount(prior.waypoints.length + 2)
  await rows.last().getByRole('button', { name: /^Delete / }).click()
  await expect(rows).toHaveCount(prior.waypoints.length + 1)
  await page.getByRole('button', { name: 'Save trajectory', exact: true }).click()
  const save = page.getByRole('dialog', { name: 'Save trajectory' })
  await save.getByLabel('Trajectory name').fill('Verification run')
  await save.getByRole('button', { name: 'Save trajectory' }).click()
  await expect.poll(async () => (await state(page)).recordings.some(r => r.name === 'Verification run')).toBe(true)
  await page.getByRole('button', { name: 'Play', exact: true }).click()
  await expect(page.getByRole('button', { name: 'Pause', exact: true })).toBeVisible()
  await page.getByRole('button', { name: 'Pause', exact: true }).click()
  await expect(page.getByRole('button', { name: 'Resume', exact: true })).toBeVisible()
  await page.getByRole('button', { name: 'Resume', exact: true }).click()
  await expect(page.getByRole('button', { name: 'Pause', exact: true })).toBeVisible()
  await page.getByRole('button', { name: 'Stop playback' }).click()
  await expect.poll(async () => (await state(page)).enabled).toBe(false)
})

test('edits a waypoint in TCP coordinates without moving the arm', async ({ page }) => {
  await open(page)
  const prior = await state(page)
  await page.getByRole('button', { name: 'Record waypoint' }).click()
  const row = page.getByTestId('waypoint-row').last()
  await expect(page.getByTestId('waypoint-row')).toHaveCount(prior.waypoints.length + 1)
  await row.getByRole('button', { name: /^Edit / }).click()
  const dialog = page.getByRole('dialog', { name: 'Edit waypoint' })
  await dialog.getByLabel('Edit coordinates').selectOption('tcp')
  const x = dialog.getByLabel('TCP X · cm')
  await x.fill('1000')
  await dialog.getByRole('button', { name: 'Save waypoint' }).click()
  await expect(dialog.getByRole('alert')).toBeVisible()
  const target = Number((prior.model.tcp[0] + 0.25).toFixed(4))
  await x.fill(String(target))
  await dialog.getByRole('button', { name: 'Save waypoint' }).click()
  await expect(dialog).not.toBeVisible()
  await expect.poll(async () => (await state(page)).waypoints.at(-1)?.tcp[0]).toBeCloseTo(target, 4)
  expect((await state(page)).servos).toEqual(prior.servos)
})

test('all five rendered joints and TCP agree with Python at varied poses', async ({ page }) => {
  await open(page, true)
  // Use a second local client for explicitly commanded poses so the viewer has to follow WebSocket state.
  const socket = await simulatedController(page)
  await socket.evaluate(ws => ws.send('enable', { enabled: true }))
  await expect.poll(async () => (await state(page)).enabled).toBe(true)
  let seed = 19311
  const sample = () => {
    seed = (Math.imul(1664525, seed) + 1013904223) >>> 0
    return Math.floor(seed / 2 ** 32 * 13) - 6
  }
  const poses = Array.from({ length: 3 }, () => [90, 135, 93, 90, 91].map(home => home + sample()))
  for (const pose of poses) {
    await socket.evaluate((ws, servos) => ws.send('move', { servos }), pose)
    await expect.poll(async () => {
      const snapshot = await state(page)
      return !snapshot.moving && JSON.stringify(snapshot.servos) === JSON.stringify(pose)
    }).toBe(true)
    const snapshot = await state(page)
    const view = page.getByTestId('robot-view')
    await expect.poll(async () => {
      const rendered = (await view.getAttribute('data-tcp') || '').split(',').map(Number)
      return Math.max(...snapshot.model.tcp.map((value, i) => Math.abs(value - rendered[i])))
    }).toBeLessThan(0.015)
    await expect.poll(async () => {
      const apex = JSON.parse(await view.getAttribute('data-marker-tip') || '[]') as number[]
      return Math.max(...snapshot.model.tcp.map((value, i) => Math.abs(value - apex[i])))
    }).toBeLessThan(0.015)
    await expect.poll(async () => {
      const frames = JSON.parse(await view.getAttribute('data-frames') || '[]') as number[][]
      return Math.max(...snapshot.model.frames.flatMap((frame, j) => frame.flatMap((row, r) =>
        row.map((value, c) => Math.abs(value - frames[j][c * 4 + r])))))
    }).toBeLessThan(0.02)
  }
  await socket.evaluate(ws => ws.close())
})

test('simulates connection failure and reconnects disabled', async ({ page }) => {
  await open(page)
  await page.getByRole('button', { name: 'Robot connection' }).click()
  await page.getByLabel('Operating mode').selectOption('hardware')
  await expect(page.getByText('Serial port', { exact: true })).toBeVisible()
  await page.getByLabel('Operating mode').selectOption('simulation')
  await page.getByRole('button', { name: 'Test connection loss' }).click()
  await expect.poll(async () => (await state(page)).connected).toBe(false)
  await page.getByRole('button', { name: 'Robot connection' }).click()
  await page.getByRole('dialog', { name: 'Robot connection' }).getByRole('button', { name: 'Connect', exact: true }).click()
  await expect.poll(async () => (await state(page)).connected).toBe(true)
  await expect(page.getByRole('button', { name: 'Enable motion', exact: true })).toBeVisible()
})

test('jogs the pen in Cartesian space with a configurable binding', async ({ page }) => {
  await open(page)
  await enable(page)
  await page.getByRole('button', { name: 'Home', exact: true }).click()
  await expect.poll(async () => {
    const q = await state(page)
    return !q.moving && JSON.stringify(q.servos) === JSON.stringify([90, 135, 90, 90, 90])
  }).toBe(true)
  await page.getByRole('button', { name: 'Shortcuts', exact: true }).click()
  await page.getByLabel('Cartesian X + shortcut', { exact: true }).press('i')
  await page.getByRole('button', { name: 'Save shortcuts' }).click()
  await page.getByRole('button', { name: 'Cartesian', exact: true }).click()
  await expect(page.getByRole('button', { name: 'X + key I' })).toBeVisible()
  const original = (await state(page)).model.tcp
  await page.keyboard.press('i')
  await expect.poll(async () => (await state(page)).model.tcp[0]).toBeGreaterThan(original[0] + 0.18)
  await expect.poll(async () => (await state(page)).moving).toBe(false)
  const final = (await state(page)).model.tcp
  expect(final[1]).toBeCloseTo(original[1], 2)
  expect(final[2]).toBeCloseTo(original[2], 2)
})

test('shows A4 paper and distinguishes contact from above, below, and outside', async ({ page }, info) => {
  await open(page)
  await expect(page.getByText('29.7 × 21 cm', { exact: true })).toBeVisible()
  const socket = await simulatedController(page)
  try {
    await socket.evaluate(ws => ws.send('enable', { enabled: true }))
    await expect.poll(async () => (await state(page)).enabled).toBe(true)
    const status = page.getByTestId('paper-contact')
    const viewport = page.getByTestId('robot-view')
    // Allow simulated penetration to exercise the below-sheet readout.
    const original = (await state(page)).configuration
    await socket.evaluate((ws, config) => ws.send('config_apply', {
      configuration: { ...config, floor_cm: -0.25, paper: { x_cm: 20.8, y_cm: 0, z_cm: 0 } },
    }), original)
    await expect.poll(async () => (await state(page)).configuration.floor_cm).toBe(-0.25)
    // Ground contact with the perpendicular marker requires a tilt near the sheet's inner edge.
    const poses = [
      { status: 'above', servos: [90, 130.266, 138.681, 90, 91.415] },
      { status: 'contact', servos: [90, 121.173, 139.704, 90, 101.531] },
      { status: 'below', servos: [90, 120.209, 139.712, 90, 102.503] },
      { status: 'outside', servos: [135, 135, 90, 90, 90] },
    ]
    for (const pose of poses) {
      await socket.evaluate((ws, servos) => ws.send('move', { servos }), pose.servos)
      await expect.poll(async () => {
        const current = await state(page)
        return !current.moving && JSON.stringify(current.servos) === JSON.stringify(pose.servos)
      }).toBe(true)
      await expect(status).toHaveAttribute('data-status', pose.status)
      await expect(viewport).toHaveAttribute('data-paper-status', pose.status)
      if (pose.status === 'contact') {
        await expect(status).toContainText('Touching paper')
        await page.locator('.viewport').screenshot({ path: info.outputPath('a4-contact.png') })
      }
    }
    await page.getByRole('combobox', { name: 'Camera view' }).selectOption('top')
    await page.getByRole('button', { name: 'Viewport display' }).click()
    await page.getByRole('checkbox', { name: 'A4 paper' }).uncheck()
    await expect(status).toHaveCount(0)
    await expect(viewport).toHaveAttribute('data-paper-status', 'hidden')
  } finally {
    await socket.evaluate(ws => ws.send('config_restore', {}))
    await socket.evaluate(ws => ws.close())
  }
})
