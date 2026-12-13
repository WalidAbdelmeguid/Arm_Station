import { useEffect, useRef, useState } from 'react'
import { createRoot } from 'react-dom/client'
import * as Tabs from '@radix-ui/react-tabs'
import { Activity, AlertTriangle, Box, Camera, CircuitBoard, Hand, PencilRuler, Plug, Radio, Settings2, Waypoints, X } from 'lucide-react'
import { ConfigurationPanel, Matrices } from './configuration'
import { RobotControls, TelemetryPanel, useKeyboard } from './controls'
import { Viewport } from './robot'
import { act, command, connect, useStation } from './state'
import { TrajectoryPanel } from './trajectory'
import { Button, Dialog, Select } from './ui'
import { VisionPanel } from './vision'
import './styles.css'

function ConnectionDialog({ close }: { close: () => void }) {
  const state = useStation(s => s.state)!
  const [mode, setMode] = useState(state.mode)
  const [port, setPort] = useState(state.port ?? '')
  const [baud, setBaud] = useState('115200')
  const [ports, setPorts] = useState<{ port: string; label: string }[]>([])
  const [pending, setPending] = useState(false)
  const [error, setError] = useState('')
  useEffect(() => {
    const controller = new AbortController()
    fetch('/api/ports', { signal: controller.signal }).then(response => response.json()).then(setPorts).catch(() => {})
    return () => controller.abort()
  }, [])
  async function submit(kind: string) {
    setPending(true)
    setError('')
    try {
      await command('connection', { mode: kind, port, baud: Number(baud) })
      close()
    } catch (e) { setError((e as Error).message) }
    finally { setPending(false) }
  }
  return <Dialog title="Robot connection" onClose={close}>
    <form onSubmit={event => { event.preventDefault(); void submit(mode) }}>
      <div className="dialog-body">
        <label className="dialog-field">Mode <Select label="Operating mode" value={mode}
          onChange={value => setMode(value as typeof mode)} options={[[ 'simulation', 'Simulation' ], [ 'hardware', 'Arduino Mega' ]]} /></label>
        {mode === 'hardware' ? <>
          <label className="dialog-field">Serial port <input required autoComplete="off" placeholder="COM5" list="available-ports"
            value={port} onChange={event => setPort(event.target.value)} /></label>
          <datalist id="available-ports">{ports.map(entry => <option key={entry.port} value={entry.port}>{entry.label}</option>)}</datalist>
          <label className="dialog-field">Baud rate <input type="number" min="1200" max="2000000" required value={baud}
            onChange={event => setBaud(event.target.value)} /></label>
          <p className="subtle-note">USB connection resets this board and may release the arm. Support the arm before connecting and enabling motion.</p>
        </> : <p className="subtle-note">Simulation runs locally. Enable motion after switching modes or reconnecting.</p>}
        {error && <p className="inline-error">{error}</p>}
      </div>
      <footer>
        {state.mode === 'simulation' && state.connected && <Button variant="ghost" onClick={() => { void act('fault'); close() }}>Test connection loss</Button>}
        {state.connected && <Button onClick={() => void submit('disconnect')} disabled={pending}>Disconnect</Button>}
        <Button type="submit" variant="primary" disabled={pending}><Plug size={15} /> {pending ? 'Connecting…' : 'Connect'}</Button>
      </footer>
    </form>
  </Dialog>
}

function TrackingPanel({ client }: { client: string }) {
  const resize = useRef<ResizeObserver>(null)
  useEffect(() => () => resize.current?.disconnect(), [])
  return <iframe
    className="tracking-frame"
    title="Hand Tracking controls"
    src={'/tracking/#' + client}
    onLoad={event => {
      const frame = event.currentTarget
      const body = frame.contentDocument?.body
      if (!body) return
      resize.current?.disconnect()
      resize.current = new ResizeObserver(() => {
        frame.style.height = Math.ceil(body.getBoundingClientRect().height) + 'px'
      })
      resize.current.observe(body)
    }}
  />
}

function StationApp() {
  const state = useStation(s => s.state)
  const online = useStation(s => s.online)
  const alert = useStation(s => s.alert)
  const [tab, setTab] = useState('teach')
  const [trackingClient, setTrackingClient] = useState<string | null>(null)
  const [switching, setSwitching] = useState(false)
  const [switchError, setSwitchError] = useState('')
  const [connection, setConnection] = useState(false)
  const [dismissed, setDismissed] = useState('')
  useEffect(connect, [])
  useKeyboard(!trackingClient && tab === 'teach')
  const teaching = tab === 'teach'
  const vision = tab === 'vision'
  const banner = alert || (state?.message_level !== 'info' ? state?.message : '') || ''
  const showBanner = banner && banner !== dismissed
  async function switchWorkspace(value: string) {
    if (switching) return
    setSwitchError('')
    if (value === 'tracking' && !trackingClient) {
      const current = useStation.getState().state
      if (current?.moving || current?.jogging || current?.phase === 'playing') {
        setSwitchError('Stop or pause drawing motion before opening Hand Tracking.')
        return
      }
      setConnection(false)
      setTrackingClient(crypto.randomUUID())
    } else if (value === 'drawing' && trackingClient) {
      setSwitching(true)
      try {
        const response = await fetch('/tracking/api/session?client=' + trackingClient, {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ action: 'close' }),
          signal: AbortSignal.timeout(12000),
        })
        if (!response.ok) throw new Error()
        setTrackingClient(null)
      } catch {
        setSwitchError('Could not close Hand Tracking. Try switching again.')
      } finally {
        setSwitching(false)
      }
    }
  }
  return <Tabs.Root value={trackingClient ? 'tracking' : 'drawing'} onValueChange={value => void switchWorkspace(value)}
    activationMode="manual">
    <header className="app-header">
      <div className="brand"><div className="brand-icon"><Box size={22} strokeWidth={1.9} /></div>
        <div><strong>Arm Station</strong></div>
      </div>
      <Tabs.List className="primary-tabs" aria-label="Station tabs">
        <Tabs.Trigger value="drawing" disabled={switching}><PencilRuler size={16} /> Drawing</Tabs.Trigger>
        <Tabs.Trigger value="tracking" disabled={switching}><Hand size={16} /> Hand Tracking</Tabs.Trigger>
      </Tabs.List>
      <div className="header-status">
        <div className="websocket" title="WebSocket connection"><Radio size={14} /><span className={'status-dot ' + (online ? 'green' : '')} /><span>{online ? 'WS online' : 'WS offline'}</span></div>
        <Button className="connection-button" onClick={() => setConnection(true)} disabled={!state} aria-label="Robot connection">
          <span className={'status-dot ' + (state?.connected ? 'orange' : '')} />
          {state?.mode === 'hardware' ? state.port || 'Arduino' : 'Simulation'}<Plug size={14} />
        </Button>
      </div>
    </header>
    {switchError && <div className="switch-error status-banner" role="alert"><AlertTriangle size={16} />{switchError}</div>}
    <Tabs.Content value="drawing">
      {state ? <Tabs.Root value={tab} onValueChange={setTab} asChild>
        <main className="workspace">
          <Tabs.List className="drawing-tabs" aria-label="Drawing sections">
            <Tabs.Trigger value="teach"><Waypoints size={16} /> Teach &amp; Repeat</Tabs.Trigger>
            <Tabs.Trigger value="dh"><Settings2 size={16} /> DH Configuration</Tabs.Trigger>
            <Tabs.Trigger value="vision"><Camera size={16} /> Vision</Tabs.Trigger>
          </Tabs.List>
          <div className="workspace-heading">
            <h1>{vision ? 'Vision' : teaching ? 'Teach & Repeat' : 'DH Configuration'}</h1>
            <div className="workspace-details"><CircuitBoard size={16} /><span>5-DOF arm</span><span className="heading-divider" /><span>Arduino Mega 2560</span></div>
          </div>
          {showBanner && <div className="status-banner" role="alert">
            <AlertTriangle size={16} /><span>{banner}</span><Button variant="ghost" aria-label="Dismiss message" onClick={() => {
              if (alert) useStation.setState({ alert: '' })
              setDismissed(banner)
            }}><X size={15} /></Button>
          </div>}
          {vision ? <Tabs.Content value="vision"><VisionPanel shortcuts={!connection} /></Tabs.Content> :
          <div className={'work-grid' + (teaching ? '' : ' dh-work-grid')}>
            <div className="shared-viewport"><Viewport /></div>
            <Tabs.Content value="teach" className="tab-body" forceMount>
              <aside className="side-panels stack"><RobotControls /><TelemetryPanel /></aside>
              <div className="lower-work"><TrajectoryPanel /></div>
            </Tabs.Content>
            <Tabs.Content value="dh" className="tab-body" forceMount>
              <aside className="side-panels stack"><TelemetryPanel /><Matrices /></aside>
              <div className="lower-work"><ConfigurationPanel /></div>
            </Tabs.Content>
          </div>}
          <footer className="workspace-footer">
            <span><Activity size={14} /> {state.mode === 'simulation' ? 'Simulation' : 'Commanded state · no position feedback'}</span>
            <span>{state.connected ? 'Robot session connected' : 'Robot session disconnected'} <span className="footer-divider">·</span> {state.enabled ? 'Motion enabled' : 'Motion disabled'}</span>
          </footer>
        </main>
      </Tabs.Root> : <main className="startup"><span className="status-dot orange" /><p>Connecting to the local station…</p></main>}
    </Tabs.Content>
    {trackingClient && <Tabs.Content value="tracking" asChild>
      <main className="workspace">
        <div className="workspace-heading"><h1>Hand Tracking</h1></div>
        <TrackingPanel client={trackingClient} />
      </main>
    </Tabs.Content>}
    {connection && state && <ConnectionDialog close={() => setConnection(false)} />}
  </Tabs.Root>
}

createRoot(document.getElementById('root')!).render(<StationApp />)
