import { useEffect, useState } from 'react'
import { Activity, CircleStop, Crosshair, Home, Keyboard, SlidersHorizontal } from 'lucide-react'
import { act, command, CARTESIAN_LABELS, displayNumber, JOINT_NAMES, KEY_GLYPHS, movementKeys, useStation } from './state'
import { Button, Dialog, Panel } from './ui'

function isEditing(element: EventTarget | null) {
  return element instanceof HTMLElement && !!element.closest('input, textarea, select, dialog, [contenteditable=true]')
}

function startKey(key: string) {
  if (useStation.getState().pressed) return
  useStation.getState().setPressed(key)
  void act('jog', { key })
}

function releaseKey(key: string) {
  if (useStation.getState().pressed === key) {
    useStation.getState().setPressed(null)
    void act('jog_stop')
  }
}

export function useKeyboard(active: boolean) {
  useEffect(() => {
    if (!active) return
    const down = (event: KeyboardEvent) => {
      const { state, online } = useStation.getState()
      if (!state || !online || isEditing(event.target) || event.repeat || event.ctrlKey || event.metaKey || event.altKey) return
      const key = event.key.length === 1 ? event.key.toLowerCase() : event.key
      const keys = movementKeys(state.settings)
      if (keys.some(([input]) => input === key)) {
        event.preventDefault()
        if (state.enabled) startKey(key)
        return
      }
      const action = Object.keys(state.settings.shortcuts).find(name => state.settings.shortcuts[name] === key)
      if (!action || key === ' ' && event.target instanceof HTMLButtonElement) return
      event.preventDefault()
      if (action === 'pause') void act(state.phase === 'paused' ? 'resume' : 'pause')
      else void act(action)
    }
    const up = (event: KeyboardEvent) => releaseKey(event.key.length === 1 ? event.key.toLowerCase() : event.key)
    const blur = () => {
      if (useStation.getState().pressed || useStation.getState().state?.jogging) {
        useStation.getState().setPressed(null)
        void act('stop')
      }
    }
    const visibility = () => { if (document.hidden) blur() }
    window.addEventListener('keydown', down)
    window.addEventListener('keyup', up)
    window.addEventListener('blur', blur)
    document.addEventListener('visibilitychange', visibility)
    return () => {
      window.removeEventListener('keydown', down)
      window.removeEventListener('keyup', up)
      window.removeEventListener('blur', blur)
      document.removeEventListener('visibilitychange', visibility)
      blur()
    }
  }, [active])
}

export function EditableNumber({ label, value, onCommit, min, max, step = 0.1, disabled }: {
  label: string; value: number; onCommit: (value: number) => void; min?: number; max?: number; step?: number; disabled?: boolean
}) {
  const [draft, setDraft] = useState<string | null>(null)
  return <input type="number" aria-label={label} value={draft ?? Number(value.toFixed(3))}
    min={min} max={max} step={step} disabled={disabled}
    onChange={event => setDraft(event.target.value)}
    onBlur={() => {
      const number = draft?.trim() ? Number(draft) : NaN
      if (Number.isFinite(number) && number !== value) onCommit(number)
      setDraft(null)
    }}
    onKeyDown={event => { if (event.key === 'Enter') event.currentTarget.blur() }}
  />
}

function JointSlider({ index }: { index: number }) {
  const online = useStation(s => s.online)
  const value = useStation(s => s.state!.servos[index])
  const joint = useStation(s => s.state!.configuration.joints[index])
  const motionBounds = useStation(s => s.state!.motion_bounds?.[index])
  const commandScale = useStation(s => s.state!.servo_command_scale ?? 1)
  const enabled = useStation(s => s.state!.enabled)
  const busy = useStation(s => s.state!.moving || s.state!.phase === 'playing' || s.state!.phase === 'paused')
  const [draft, setDraft] = useState<number | null>(null)
  const bounds = [joint.zero + (joint.joint_min - joint.offset) * joint.direction,
    joint.zero + (joint.joint_max - joint.offset) * joint.direction]
  const [modelMin, modelMax] = motionBounds ?? [Math.max(joint.servo_min, Math.min(...bounds)),
    Math.min(joint.servo_max, Math.max(...bounds))]
  const min = modelMin * commandScale
  const max = modelMax * commandScale
  const name = JOINT_NAMES[index]
  const displayed = value * commandScale
  const current = draft ?? displayed
  const move = (next: number) => {
    const servos = useStation.getState().state!.servos.slice()
    servos[index] = next / commandScale
    void act('move', { servos })
  }
  const commit = () => {
    if (draft !== null && draft !== displayed) move(draft)
    setDraft(null)
  }
  return <div className="joint-row">
    <div className="joint-label"><label htmlFor={'joint-slider-' + index}>{name}</label>
      <span className="joint-value"><EditableNumber value={current} label={name + ' command'} onCommit={move}
        min={min} max={max} disabled={!online || !enabled || busy} /><span>°</span></span>
    </div>
    <input className="range" id={'joint-slider-' + index} type="range" min={min} max={max} step={0.25}
      value={current} disabled={!online || !enabled || busy}
      style={{ '--fill': Math.max(0, Math.min(100, (current - min) / (max - min) * 100)) + '%' } as React.CSSProperties}
      onChange={event => setDraft(Number(event.target.value))}
      onPointerUp={commit} onPointerCancel={() => setDraft(null)}
      onKeyUp={commit} onBlur={commit} />
    <div className="range-bounds"><span>{min}°</span><span>{max}°</span></div>
  </div>
}

function ShortcutDialog({ onClose }: { onClose: () => void }) {
  const current = useStation(s => s.state!.settings.shortcuts)
  const currentCartesian = useStation(s => s.state!.settings.cartesian_keys)
  const [draft, setDraft] = useState(current)
  const [cartesian, setCartesian] = useState(currentCartesian)
  const [error, setError] = useState('')
  const fields = [
    ...Object.entries(draft).map(([name, key]) => ({ name, key, update: (value: string) => setDraft(old => ({ ...old, [name]: value })) })),
    ...Object.entries(cartesian).map(([axis, key]) => ({ name: 'Cartesian ' + CARTESIAN_LABELS[axis], key,
      update: (value: string) => setCartesian(old => ({ ...old, [axis]: value })) })),
  ]
  return <Dialog title="Keyboard shortcuts" onClose={onClose}>
    <div className="dialog-body">
      {fields.map(({ name, key, update }) => <label className="dialog-field" key={name}>
        <span className="capitalize">{name}</span>
        <input value={KEY_GLYPHS[key] ?? key.toUpperCase()} aria-label={name + ' shortcut'} readOnly onKeyDown={event => {
          if (event.key === 'Tab' || event.key === 'Escape') return
          event.preventDefault()
          update(event.key.length === 1 ? event.key.toLowerCase() : event.key)
        }} />
      </label>)}
      {error && <p className="inline-error">{error}</p>}
    </div>
    <footer><Button onClick={onClose}>Cancel</Button><Button variant="primary" onClick={() => {
      void command('settings', { shortcuts: draft, cartesian_keys: cartesian }).then(onClose).catch(issue => setError(issue.message))
    }}>Save shortcuts</Button></footer>
  </Dialog>
}

export function RobotControls() {
  const state = useStation(s => s.state)!
  const online = useStation(s => s.online)
  const pressed = useStation(s => s.pressed)
  const [shortcuts, setShortcuts] = useState(false)
  const cartesian = state.settings.mode === 'cartesian'
  const keys = movementKeys(state.settings)
  const showMotion = state.connected && online
  return <>
    <Panel title="Robot controls" icon={<SlidersHorizontal size={17} />} action={
      <Button variant={state.enabled ? 'secondary' : 'primary'} className="small-button"
        disabled={!showMotion} onClick={() => void act('enable', { enabled: !state.enabled })}>
        <span className={'status-dot ' + (state.enabled ? 'green' : '')} />{state.enabled ? 'Motion enabled' : 'Enable motion'}
      </Button>
    }>
      <div className="controls-body">
        <div className="segment-control" aria-label="Jogging mode">
          <button aria-pressed={!cartesian} onClick={() => void act('settings', { mode: 'joint' })}>Joint space</button>
          <button aria-pressed={cartesian} onClick={() => void act('settings', { mode: 'cartesian' })}>Cartesian</button>
        </div>
        {cartesian ? <div className="cartesian-position">
          {['X', 'Y', 'Z'].map((axis, index) => <div key={axis}><span>{axis}</span><strong>{state.model.tcp[index].toFixed(2)}</strong><small>cm</small></div>)}
        </div> : <>
          {state.servo_command_scale === 1.5 && <span className="muted metadata">0–270° command scale</span>}
          <div className="joint-grid">{JOINT_NAMES.map((name, index) => <JointSlider key={name} index={index} />)}</div>
        </>}
        <div className="motion-settings">
          <label>Step <div><EditableNumber label="Jog step" value={cartesian ? state.settings.step_cm : state.settings.step_deg}
            onCommit={value => void act('settings', { [cartesian ? 'step_cm' : 'step_deg']: value })} />
            <span>{cartesian ? 'cm' : '°'}</span></div></label>
          <label>Speed <div><EditableNumber label="Jog speed" value={cartesian ? state.settings.speed_cm : state.settings.speed_deg}
            onCommit={value => void act('settings', { [cartesian ? 'speed_cm' : 'speed_deg']: value })} />
            <span>{cartesian ? 'cm/s' : '°/s'}</span></div></label>
        </div>
        <div className="control-actions">
          <Button disabled={!showMotion || !state.enabled} onClick={() => void act('home')}><Home size={15} /> Home</Button>
          <Button variant="danger" disabled={!showMotion} onClick={() => void act('stop')}><CircleStop size={15} /> Stop motion</Button>
        </div>
      </div>
    </Panel>
    <Panel title="Keyboard" icon={<Keyboard size={17} />} action={<Button variant="ghost" className="small-button"
      onClick={() => setShortcuts(true)}>Shortcuts</Button>}>
      <div className="keyboard">
        {keys.map(([key, label]) => <button className="keycap" key={key} aria-label={label + ' key ' + key.toUpperCase()}
          aria-pressed={pressed === key} disabled={!online || !state.enabled}
          onPointerDown={event => { event.currentTarget.setPointerCapture(event.pointerId); startKey(key) }}
          onPointerUp={() => releaseKey(key)} onPointerCancel={() => releaseKey(key)} onLostPointerCapture={() => releaseKey(key)}
          onClick={event => { if (event.detail === 0) void act('step', { key }) }}>
          <kbd>{KEY_GLYPHS[key] ?? key.toUpperCase()}</kbd><span>{label}</span>
        </button>)}
      </div>
      <div className="keyboard-actions">
        {Object.entries(state.settings.shortcuts).map(([name, key]) => <button key={name}
          className="short-key" aria-label={name + ' shortcut key'} onClick={() => void act(name === 'pause' && state.phase === 'paused' ? 'resume' : name)}>
          <kbd>{KEY_GLYPHS[key] ?? key.toUpperCase()}</kbd><span>{name}</span>
        </button>)}
      </div>
    </Panel>
    {shortcuts && <ShortcutDialog onClose={() => setShortcuts(false)} />}
  </>
}

export function TelemetryPanel() {
  const state = useStation(s => s.state)!
  const telemetry = state.preview ?? state.model
  return <Panel title="TCP telemetry" icon={<Activity size={17} />} action={<span className="muted metadata" data-testid="state-kind">{state.preview ? 'Preview' : state.state_kind}</span>}>
    <div className="tcp-readout">
      {['X', 'Y', 'Z'].map((axis, index) => <div className="axis-readout" key={axis}>
        <span><i className={'axis-mark axis-' + axis.toLowerCase()} />{axis}</span>
        <strong data-testid={'tcp-' + axis.toLowerCase()}>{displayNumber(telemetry.tcp[index])}</strong>
        <small>cm</small>
      </div>)}
    </div>
    <div className="telemetry-pen"><Crosshair size={15} /><span>Pen inclination</span><strong>{telemetry.pen_angle.toFixed(1)}°</strong></div>
    <details className="servo-details">
      <summary>Commanded servo angles</summary>
      <dl>{JOINT_NAMES.map((name, i) => <div key={name}><dt>{name}</dt><dd>{state.commanded[i].toFixed(2)}°</dd></div>)}</dl>
    </details>
  </Panel>
}
