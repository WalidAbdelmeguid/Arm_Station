import { create } from 'zustand'

export type Vec3 = [number, number, number]
type Matrix = number[][]
export type Joint = {
  name: string; a: number; alpha: number; d: number; offset: number
  zero: number; direction: 1 | -1; servo_min: number; servo_max: number
  joint_min: number; joint_max: number; home: number; velocity: number; acceleration: number
}
export type PaperPlacement = { x_cm: number; y_cm: number; z_cm: number }
export type Configuration = {
  version: 1 | 2; joints: Joint[]; tool_length_cm: number; pen_offset_deg: number; pen_d_cm?: number | null; floor_cm: number
  paper?: PaperPlacement | null
}
export type Telemetry = {
  theta: number[]; tcp: Vec3; direction: Vec3; pen_angle: number
  local: Matrix[]; frames: Matrix[]; end: Matrix
}
export type Waypoint = {
  id: string; name: string; servos: number[]; tcp: Vec3; direction: Vec3
  pen_angle: number; timestamp: string; speed: number; dwell: number; configuration: string
}
type Saved = { id: string; name: string; count: number; timestamp: string }
type Settings = {
  mode: 'joint' | 'cartesian'; step_deg: number; step_cm: number
  speed_deg: number; speed_cm: number; interpolation: 'joint' | 'cartesian'
  rate: number; loop: boolean; shortcuts: Record<string, string>; cartesian_keys: Record<string, string>
}
export type Snapshot = {
  sequence: number; timestamp: string; mode: 'simulation' | 'hardware'; port: string | null
  connected: boolean; enabled: boolean; moving: boolean; jogging: boolean; phase: string
  vision_shape: string | null
  servos: number[]; commanded: number[]; measured: null; state_kind: string
  motion_bounds?: [number, number][]
  tcp_waypoint_edit?: boolean
  servo_command_scale?: number
  model: Telemetry; configuration: Configuration; configuration_id: string
  configuration_revision: number; settings: Settings; waypoints: Waypoint[]; recordings: Saved[]
  selected: string | null; preview: (Telemetry & { kind?: 'calibration' | 'paper' }) | null; active: number
  planned: Vec3[]; executed: Vec3[]; playback_progress: number; estimated_seconds: number
  message: string; message_level: string
}

type Store = {
  state: Snapshot | null
  online: boolean
  alert: string
  pressed: string | null
  setPressed: (key: string | null) => void
}
export const useStation = create<Store>((set) => ({
  state: null, online: false, alert: '', pressed: null,
  setPressed: (key) => set({ pressed: key }),
}))

let connection: WebSocket | null = null
let sequence = 0
const pending = new Map<number, { resolve: () => void; reject: (error: Error) => void; timer: number }>()

export function command(action: string, payload: object = {}): Promise<void> {
  if (connection?.readyState !== WebSocket.OPEN) return Promise.reject(new Error('Station connection is unavailable.'))
  const seq = ++sequence
  const promise = new Promise<void>((resolve, reject) => {
    const timer = window.setTimeout(() => {
      pending.delete(seq)
      reject(new Error('The station did not acknowledge the command.'))
    }, 15000)
    pending.set(seq, { resolve, reject, timer })
  })
  connection.send(JSON.stringify({ seq, action, payload }))
  return promise
}

export function act(action: string, payload: object = {}) {
  return command(action, payload).catch((error: Error) => useStation.setState({ alert: error.message }))
}

export function connect() {
  let closed = false
  let retry = 0
  let heartbeat = 0
  const open = () => {
    const ws = new WebSocket(new URL('/ws', window.location.href).toString().replace(/^http/, 'ws'))
    connection = ws
    sequence = 0
    ws.onopen = () => {
      useStation.setState({ online: true, alert: '' })
      heartbeat = window.setInterval(() => {
        if (ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ seq: ++sequence, action: 'heartbeat' }))
      }, 400)
    }
    ws.onmessage = (event) => {
      const message = JSON.parse(event.data)
      if (message.type === 'state') {
        const next = message.state as Snapshot
        const old = useStation.getState().state
        if (old && next.sequence <= old.sequence) return
        if (old) {
          if (old.configuration_revision === next.configuration_revision) next.configuration = old.configuration
          for (const key of ['waypoints', 'recordings', 'planned', 'executed', 'preview', 'settings'] as const) {
            if (JSON.stringify(next[key]) === JSON.stringify(old[key])) Object.assign(next, { [key]: old[key] })
          }
        }
        useStation.setState({ state: next })
      } else {
        const item = pending.get(message.seq)
        if (item) {
          window.clearTimeout(item.timer)
          pending.delete(message.seq)
          if (message.type === 'ack') item.resolve()
          else item.reject(new Error(message.message))
        } else if (message.type === 'error') useStation.setState({ alert: message.message })
      }
    }
    ws.onclose = () => {
      window.clearInterval(heartbeat)
      for (const item of pending.values()) {
        window.clearTimeout(item.timer)
        item.reject(new Error('Station connection closed.'))
      }
      pending.clear()
      useStation.setState({ online: false, state: null, pressed: null })
      if (!closed) retry = window.setTimeout(open, 1200)
    }
  }
  open()
  return () => {
    closed = true
    window.clearInterval(heartbeat)
    window.clearTimeout(retry)
    connection?.close()
  }
}

export const JOINT_NAMES = ['Base yaw', 'Shoulder pitch', 'Elbow pitch', 'Wrist roll', 'Wrist pitch']
const JOINT_KEYS = [
  ['a', 'Base left'], ['d', 'Base right'], ['w', 'Shoulder back'], ['s', 'Shoulder forward'],
  ['r', 'Elbow up'], ['f', 'Elbow down'], ['z', 'Roll +'], ['c', 'Roll −'],
  ['u', 'Pitch up'], ['j', 'Pitch down'],
] as const
export const CARTESIAN_LABELS: Record<string, string> = {
  'x+': 'X +', 'x-': 'X −', 'y+': 'Y +', 'y-': 'Y −', 'z+': 'Z +', 'z-': 'Z −',
}
export function movementKeys(settings: Settings) {
  return settings.mode === 'joint' ? JOINT_KEYS : Object.entries(settings.cartesian_keys).map(([axis, key]) =>
    [key, CARTESIAN_LABELS[axis]] as const)
}
export const KEY_GLYPHS: Record<string, string> = {
  ArrowUp: '↑', ArrowDown: '↓', ArrowLeft: '←', ArrowRight: '→', PageUp: 'PgUp', PageDown: 'PgDn', ' ': 'Space',
}

export function displayNumber(value: number, digits = 2) {
  return (Math.abs(value) < 0.5 * 10 ** -digits ? 0 : value).toFixed(digits)
}

export function exportJson(name: string, data: unknown) {
  const href = URL.createObjectURL(new Blob([JSON.stringify(data, null, 2)], { type: 'application/json' }))
  const link = document.createElement('a')
  link.href = href
  link.download = name
  link.click()
  window.setTimeout(() => URL.revokeObjectURL(href), 1000)
}
