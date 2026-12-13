import { useRef, useState } from 'react'
import { ChevronDown, ChevronUp, Copy, Download, Eye, FolderOpen, GripVertical, ListOrdered, Pause,
  Pencil, Play, Plus, Repeat2, RotateCcw, Save, SkipBack, SkipForward, Square, Trash2, Upload } from 'lucide-react'
import { JOINT_NAMES, act, command, exportJson, useStation, type Waypoint } from './state'
import { Button, Dialog, Panel, Select } from './ui'

function WaypointDialog({ point, onClose }: { point: Waypoint; onClose: () => void }) {
  const [draft, setDraft] = useState(point)
  const [coordinates, setCoordinates] = useState('joint')
  const [tcp, setTcp] = useState(() => point.tcp.map(value => String(Number(value.toFixed(4)))))
  const [error, setError] = useState('')
  const [saving, setSaving] = useState(false)
  const tcpEditing = useStation(s => s.state?.tcp_waypoint_edit === true)
  const points = useStation(s => s.state!.waypoints)
  const index = points.findIndex(row => row.id === point.id)
  const waypointAction = (action: string, payload: object) => { void act(action, payload); onClose() }
  async function save() {
    setSaving(true)
    setError('')
    const { id, name, speed, dwell, servos } = draft
    const target = tcpEditing && coordinates === 'tcp' ? { target_tcp: tcp.map(Number) } : { servos }
    try {
      await command('waypoint_edit', { id, name, speed, dwell, ...target })
      onClose()
    } catch (issue) {
      setError((issue as Error).message)
    } finally {
      setSaving(false)
    }
  }
  return <Dialog title="Edit waypoint" onClose={onClose}>
    <form onSubmit={event => { event.preventDefault(); void save() }}>
      <div className="dialog-body">
        <label className="dialog-field">Name<input required maxLength={100} value={draft.name}
          onChange={event => setDraft({ ...draft, name: event.target.value })} /></label>
        {tcpEditing && <div className="dialog-field"><span>Edit coordinates</span>
          <Select label="Edit coordinates" value={coordinates} onChange={value => { setCoordinates(value); setError('') }}
            options={[[ 'joint', 'Joint angles' ], [ 'tcp', 'TCP position' ]]} />
        </div>}
        {tcpEditing && coordinates === 'tcp' ? (['X', 'Y', 'Z'] as const).map((axis, index) =>
          <label className="dialog-field" key={axis}>TCP {axis} · cm
            <input type="number" step="any" required value={tcp[index]}
              onChange={event => setTcp(tcp.map((value, i) => i === index ? event.target.value : value))} />
          </label>) : JOINT_NAMES.map((name, index) => <label className="dialog-field" key={name}>{name} · °<input type="number" step="any" required
          value={draft.servos[index]} onChange={event => setDraft({ ...draft,
            servos: draft.servos.map((value, i) => i === index ? Number(event.target.value) : value) })} /></label>)}
        <label className="dialog-field">Speed · °/s<input type="number" min="1" max="120" step="any" value={draft.speed}
          onChange={event => setDraft({ ...draft, speed: Number(event.target.value) })} /></label>
        <label className="dialog-field">Dwell · s<input type="number" min="0" max="60" step="any" value={draft.dwell}
          onChange={event => setDraft({ ...draft, dwell: Number(event.target.value) })} /></label>
        {error && <p className="inline-error" role="alert">{error}</p>}
      </div>
      <div className="mobile-waypoint-actions">
        <Button variant="ghost" onClick={() => waypointAction('record', { after: point.id })}><Plus size={15} /> Insert after</Button>
        <Button variant="ghost" onClick={() => waypointAction('waypoint_duplicate', { id: point.id })}><Copy size={15} /> Duplicate</Button>
        <Button variant="ghost" disabled={index <= 0}
          onClick={() => waypointAction('waypoint_reorder', { id: point.id, target: points[index - 1].id })}><ChevronUp size={15} /> Move earlier</Button>
        <Button variant="ghost" disabled={index < 0 || index === points.length - 1}
          onClick={() => waypointAction('waypoint_reorder', { id: point.id, target: points[index + 1].id })}><ChevronDown size={15} /> Move later</Button>
      </div>
      <footer><Button onClick={onClose}>Cancel</Button>
        <Button type="submit" variant="primary" disabled={saving}>Save waypoint</Button></footer>
    </form>
  </Dialog>
}

export function TrajectoryPanel() {
  const state = useStation(s => s.state)!
  const online = useStation(s => s.online)
  const [editing, setEditing] = useState<Waypoint | null>(null)
  const [dialog, setDialog] = useState<'clear' | 'save' | 'library' | null>(null)
  const [title, setTitle] = useState('')
  const [managed, setManaged] = useState('')
  const [libraryAction, setLibraryAction] = useState<'rename' | 'delete' | null>(null)
  const [dragged, setDragged] = useState('')
  const fileInput = useRef<HTMLInputElement>(null)
  const running = state.phase === 'playing'
  const paused = state.phase === 'paused'
  const busy = state.moving || running || paused
  const playable = online && state.enabled && !!state.waypoints.length
  const incompatible = state.waypoints.some(point => point.configuration !== state.configuration_id)
  const active = state.active >= 0 ? state.waypoints[state.active]?.name : ''
  const openDialog = (value: typeof dialog) => {
    setDialog(value)
    setTitle('')
    setManaged('')
    setLibraryAction(null)
  }
  const chooseLibrary = (id: string, action: 'rename' | 'delete') => {
    setManaged(id)
    setTitle(state.recordings.find(row => row.id === id)?.name ?? '')
    setLibraryAction(action)
  }

  return <>
    <Panel title="Trajectory" icon={<ListOrdered size={18} />} className="trajectory" action={
      <Button variant="primary" disabled={busy || !online} onClick={() => void act('record')}><Plus size={16} /> Record waypoint</Button>
    }>
      <div className="trajectory-settings">
        <span className="metadata muted">{state.waypoints.length} waypoints</span>
        <div>
          <Select label="Interpolation" value={state.settings.interpolation}
            options={[[ 'joint', 'Joint interpolation' ], [ 'cartesian', 'Cartesian linear' ]]}
            onChange={value => void act('settings', { interpolation: value })} />
          <Select label="Playback speed" value={String(state.settings.rate)}
            options={[[ '0.25', '0.25×' ], [ '0.5', '0.5×' ], [ '0.75', '0.75×' ], [ '1', '1×' ], [ '1.5', '1.5×' ], [ '2', '2×' ]]}
            onChange={value => void act('settings', { rate: Number(value) })} />
          <Button className="icon-button" variant="ghost" title="Loop playback" aria-label="Loop playback" aria-pressed={state.settings.loop}
            onClick={() => void act('settings', { loop: !state.settings.loop })}><Repeat2 size={17} /></Button>
        </div>
      </div>
      {incompatible && <div className="trajectory-warning">Some waypoints were recorded with a different DH configuration.</div>}
      <div className="table-scroll waypoint-table-scroll">
        <table className="data-table waypoint-table">
          <thead><tr><th aria-label="Order"></th><th>Waypoint</th><th>TCP (cm)</th><th>Dwell</th><th aria-label="Actions"></th></tr></thead>
          <tbody>{state.waypoints.map((point, i) => <tr key={point.id}
            data-testid="waypoint-row" data-active={state.active === i} data-selected={state.selected === point.id}
            draggable={!busy} onDragStart={event => { setDragged(point.id); event.dataTransfer.setData('text/plain', point.id) }}
            onDragEnd={() => setDragged('')} onDragOver={event => { if (!busy && dragged) event.preventDefault() }}
            onDrop={event => { event.preventDefault(); if (dragged && dragged !== point.id) void act('waypoint_reorder', { id: dragged, target: point.id }); setDragged('') }}>
            <td className="order-cell"><GripVertical size={15} /><span>{i + 1}</span></td>
            <th scope="row">{point.name}</th>
            <td className="mono">{point.tcp.map(v => v.toFixed(1)).join(' / ')}</td>
            <td className="mono">{point.dwell.toFixed(1)} s</td>
            <td><div className="row-actions">
              <Button variant="ghost" className="icon-button" title="Preview waypoint" aria-label={'Preview ' + point.name}
                disabled={busy} onClick={() => void act('preview', { id: point.id })}><Eye size={15} /></Button>
              <Button variant="ghost" className="icon-button" title="Edit waypoint" aria-label={'Edit ' + point.name}
                disabled={busy} onClick={() => setEditing(point)}><Pencil size={15} /></Button>
              <Button variant="ghost" className="icon-button extra-row" title="Insert after" aria-label={'Insert after ' + point.name}
                disabled={busy} onClick={() => void act('record', { after: point.id })}><Plus size={15} /></Button>
              <Button variant="ghost" className="icon-button extra-row" title="Duplicate waypoint" aria-label={'Duplicate ' + point.name}
                disabled={busy} onClick={() => void act('waypoint_duplicate', { id: point.id })}><Copy size={15} /></Button>
              <Button variant="ghost" className="icon-button extra-row" title="Move earlier" aria-label={'Move up ' + point.name}
                disabled={busy || i === 0} onClick={() => void act('waypoint_reorder', { id: point.id, target: state.waypoints[i - 1].id })}><ChevronUp size={14} /></Button>
              <Button variant="ghost" className="icon-button extra-row" title="Move later" aria-label={'Move down ' + point.name}
                disabled={busy || i === state.waypoints.length - 1} onClick={() => void act('waypoint_reorder', { id: point.id, target: state.waypoints[i + 1].id })}><ChevronDown size={14} /></Button>
              <Button variant="ghost" className="icon-button row-delete" title="Delete waypoint" aria-label={'Delete ' + point.name}
                disabled={busy} onClick={() => void act('waypoint_delete', { id: point.id })}><Trash2 size={15} /></Button>
            </div></td>
          </tr>)}</tbody>
        </table>
        {!state.waypoints.length && <p className="empty-state">No waypoints recorded.</p>}
      </div>
      <div className="playback">
        <div className="playback-buttons">
          <Button variant="primary" disabled={!playable || state.moving && !running && !paused}
            onClick={() => void act(running ? 'pause' : paused ? 'resume' : 'play')}>
            {running ? <Pause size={16} /> : <Play size={16} />}{running ? 'Pause' : paused ? 'Resume' : 'Play'}
          </Button>
          <Button variant="ghost" className="icon-button" title="Stop playback" aria-label="Stop playback" disabled={!busy}
            onClick={() => void act('stop')}><Square size={16} /></Button>
          <Button variant="ghost" className="icon-button" title="Restart playback" aria-label="Restart playback"
            disabled={!playable || state.moving} onClick={() => void act('restart')}><RotateCcw size={15} /></Button>
          <Button variant="ghost" className="icon-button" title="Previous waypoint" aria-label="Previous waypoint"
            disabled={!playable || busy} onClick={() => void act('goto', { delta: -1 })}><SkipBack size={16} /></Button>
          <Button variant="ghost" className="icon-button" title="Next waypoint" aria-label="Next waypoint"
            disabled={!playable || busy} onClick={() => void act('goto', { delta: 1 })}><SkipForward size={16} /></Button>
        </div>
        <div className="playback-state">
          <div><span>{active || (state.phase === 'complete' ? 'Playback complete' : 'Playback progress')}</span>
            <span className="mono">{Math.round(state.playback_progress * 100)}%{state.estimated_seconds > 0 ? ' · ' + Math.ceil(state.estimated_seconds) + ' s' : ''}</span></div>
          <progress aria-label="Playback progress" max="1" value={state.playback_progress} />
        </div>
      </div>
      <div className="trajectory-files">
        <Button variant="ghost" disabled={!state.waypoints.length} onClick={() => openDialog('save')}><Save size={15} /> Save trajectory</Button>
        <Button variant="ghost" onClick={() => openDialog('library')}><FolderOpen size={15} /> Saved</Button>
        <Button variant="ghost" disabled={busy} onClick={() => fileInput.current?.click()}><Upload size={15} /> Import</Button>
        <Button variant="ghost" disabled={!state.waypoints.length} onClick={() => exportJson('arm-trajectory.json', {
          name: 'Arm trajectory', timestamp: new Date().toISOString(), waypoints: state.waypoints,
        })}><Download size={15} /> Export</Button>
        <Button variant="ghost" className="clear-waypoints" disabled={!state.waypoints.length || busy}
          onClick={() => openDialog('clear')}><Trash2 size={15} /> Clear</Button>
        <input ref={fileInput} type="file" hidden accept=".json,application/json" aria-label="Import trajectory JSON"
          onChange={async event => {
            const file = event.target.files?.[0]
            event.target.value = ''
            if (!file) return
            try { await act('import_recording', { trajectory: JSON.parse(await file.text()) }) }
            catch { useStation.setState({ alert: 'The trajectory file is not valid JSON.' }) }
          }} />
      </div>
    </Panel>
    {editing && <WaypointDialog point={editing} onClose={() => setEditing(null)} />}
    {dialog === 'clear' && <Dialog title="Clear waypoints?" onClose={() => openDialog(null)}>
      <div className="dialog-body"><p>Remove all {state.waypoints.length} waypoints from the current trajectory.</p></div>
      <footer><Button onClick={() => openDialog(null)}>Cancel</Button><Button variant="danger" onClick={() => {
        void act('waypoint_clear'); openDialog(null)
      }}>Clear waypoints</Button></footer>
    </Dialog>}
    {dialog === 'save' && <Dialog title="Save trajectory" onClose={() => openDialog(null)}>
      <form onSubmit={event => { event.preventDefault(); void act('save_recording', { name: title }); openDialog(null) }}>
        <div className="dialog-body"><label className="dialog-field">Trajectory name<input required maxLength={100}
          value={title} onChange={event => setTitle(event.target.value)} /></label></div>
        <footer><Button onClick={() => openDialog(null)}>Cancel</Button><Button type="submit" variant="primary">Save trajectory</Button></footer>
      </form>
    </Dialog>}
    {dialog === 'library' && <Dialog title="Saved trajectories" onClose={() => openDialog(null)}>
      <div className="dialog-body library">
        {!state.recordings.length && <p>No locally saved trajectories.</p>}
        {state.recordings.map(recording => <div className="library-row" key={recording.id}>
          <span><strong>{recording.name}</strong><small>{recording.count} waypoints</small></span>
          <Button disabled={busy} onClick={() => { void act('load_recording', { id: recording.id }); openDialog(null) }}>Load</Button>
          <Button variant="ghost" aria-label={'Rename ' + recording.name} onClick={() => chooseLibrary(recording.id, 'rename')}><Pencil size={15} /></Button>
          <Button variant="ghost" aria-label={'Delete saved ' + recording.name} onClick={() => chooseLibrary(recording.id, 'delete')}><Trash2 size={15} /></Button>
        </div>)}
        {libraryAction === 'rename' && <label className="dialog-field">New name<input value={title} maxLength={100}
          onChange={event => setTitle(event.target.value)} /></label>}
        {libraryAction === 'delete' && <p>Delete “{title}” from saved trajectories?</p>}
      </div>
      <footer><Button onClick={() => openDialog(null)}>Close</Button>
        {libraryAction && <Button variant={libraryAction === 'delete' ? 'danger' : 'primary'} onClick={() => {
          void act(libraryAction === 'delete' ? 'delete_recording' : 'rename_recording', { id: managed, name: title })
          setLibraryAction(null)
        }}>{libraryAction === 'delete' ? 'Delete trajectory' : 'Rename trajectory'}</Button>}
      </footer>
    </Dialog>}
  </>
}
