import { useCallback, useEffect, useRef, useState } from 'react'
import { Camera, CircleStop, ScanLine } from 'lucide-react'
import { command, useStation } from './state'
import { Button, Panel } from './ui'

type Detection = { shape: null } | {
  shape: 'Circle' | 'Square' | 'Triangle'
  confidence: number
  bounds: [number, number, number, number]
  token: string
}

export function VisionPanel({ shortcuts }: { shortcuts: boolean }) {
  const state = useStation(s => s.state)!
  const video = useRef<HTMLVideoElement>(null)
  const canvas = useRef<HTMLCanvasElement>(null)
  const stream = useRef<MediaStream | null>(null)
  const cameraRequest = useRef(0)
  const captureRequest = useRef<AbortController | null>(null)
  const [camera, setCamera] = useState<'closed' | 'opening' | 'live'>('closed')
  const [ready, setReady] = useState(false)
  const [frozen, setFrozen] = useState(false)
  const [detecting, setDetecting] = useState(false)
  const [result, setResult] = useState<Detection | null>(null)
  const [armCommand, setArmCommand] = useState('')
  const [error, setError] = useState('')

  const releaseCamera = useCallback(() => {
    cameraRequest.current++
    captureRequest.current?.abort()
    captureRequest.current = null
    stream.current?.getTracks().forEach(track => track.stop())
    stream.current = null
  }, [])
  useEffect(() => releaseCamera, [releaseCamera])

  function closeCamera() {
    releaseCamera()
    if (video.current) video.current.srcObject = null
    setCamera('closed')
    setReady(false)
    setFrozen(false)
    setDetecting(false)
    setResult(null)
  }

  async function openCamera() {
    const request = ++cameraRequest.current
    setCamera('opening')
    setError('')
    try {
      if (!navigator.mediaDevices?.getUserMedia) throw new Error('Camera access requires the localhost station page.')
      const media = await navigator.mediaDevices.getUserMedia({ audio: false, video: {
        width: { ideal: 1280 }, height: { ideal: 720 }, facingMode: { ideal: 'environment' },
      } })
      if (request !== cameraRequest.current || !video.current) {
        media.getTracks().forEach(track => track.stop())
        return
      }
      stream.current = media
      media.getVideoTracks()[0].addEventListener('ended', () => {
        if (stream.current !== media) return
        closeCamera()
        setError('The camera disconnected. Open it again to continue.')
      })
      video.current.srcObject = media
      setCamera('live')
      await video.current.play()
    } catch (failure) {
      if (request !== cameraRequest.current) return
      closeCamera()
      setError(failure instanceof Error && failure.name === 'NotAllowedError'
        ? 'Allow camera access in your browser and open the camera again.'
        : `Could not open the camera. ${(failure as Error).message}`)
    }
  }

  const tryAgain = useCallback(() => {
    setFrozen(false)
    setResult(null)
    setError('')
  }, [])

  const capture = useCallback(async () => {
    const source = video.current
    const frame = canvas.current
    if (!source?.videoWidth || !frame || !stream.current || captureRequest.current) return
    const context = frame.getContext('2d')
    if (!context) {
      setError('Could not prepare the camera frame.')
      return
    }
    const request = new AbortController()
    captureRequest.current = request
    const scale = Math.min(1, 1280 / Math.max(source.videoWidth, source.videoHeight))
    frame.width = Math.round(source.videoWidth * scale)
    frame.height = Math.round(source.videoHeight * scale)
    setResult(null)
    setError('')
    try {
      context.drawImage(source, 0, 0, frame.width, frame.height)
      setFrozen(true)
      setDetecting(true)
      const image = await new Promise<Blob | null>(resolve => frame.toBlob(resolve, 'image/jpeg', 0.9))
      if (!image) throw new Error('Could not capture the camera frame.')
      const response = await fetch('/api/vision/detect', { method: 'POST', body: image, signal: request.signal })
      const detection = await response.json()
      if (!response.ok) throw new Error(detection.detail || 'Shape detection failed.')
      if (request.signal.aborted) return
      setResult(detection)
      if (detection.shape) {
        const [x, y, width, height] = detection.bounds
        context.strokeStyle = '#82c7a2'
        context.lineWidth = Math.max(3, frame.width / 240)
        context.strokeRect(x, y, width, height)
      }
    } catch (failure) {
      if (!request.signal.aborted) setError((failure as Error).message)
    } finally {
      if (captureRequest.current === request) {
        captureRequest.current = null
        setDetecting(false)
      }
    }
  }, [])

  useEffect(() => {
    if (!shortcuts || camera !== 'live' || !ready) return
    function onSpace(event: KeyboardEvent) {
      if (event.code !== 'Space' || event.altKey || event.ctrlKey || event.metaKey || event.shiftKey) return
      if (event.target instanceof Element && event.target.closest('dialog, input, textarea, select, [contenteditable], [role="tab"]')) return
      event.preventDefault()
      if (event.repeat || detecting || armCommand) return
      if (frozen) tryAgain()
      else void capture()
    }
    window.addEventListener('keydown', onSpace, true)
    return () => window.removeEventListener('keydown', onSpace, true)
  }, [shortcuts, camera, ready, detecting, armCommand, frozen, tryAgain, capture])

  async function send(action: string, payload?: object) {
    setError('')
    if (action !== 'stop') setArmCommand(action)
    try {
      await command(action, payload)
      if (action === 'vision_confirm') setResult(null)
    } catch (failure) {
      setError((failure as Error).message)
    } finally {
      if (action !== 'stop') setArmCommand('')
    }
  }

  const busy = state.moving || state.jogging || ['playing', 'paused'].includes(state.phase)
  const canConfirm = state.connected && state.enabled && !busy && !armCommand
  return <div className="vision-grid">
    <Panel title="Camera" icon={<Camera size={17} />} action={
      camera === 'closed'
        ? <Button onClick={() => void openCamera()}>Open camera</Button>
        : <Button onClick={closeCamera} disabled={!!armCommand}>Close camera</Button>
    }>
      <div className="vision-preview">
        <video ref={video} muted playsInline onLoadedData={() => setReady(true)} hidden={camera !== 'live' || frozen} />
        <canvas ref={canvas} aria-label="Captured camera frame" role="img" hidden={!frozen} />
        {camera !== 'live' && <div className="vision-placeholder">
          <Camera size={32} /><p>{camera === 'opening' ? 'Waiting for camera access…' : 'Camera is closed'}</p>
        </div>}
      </div>
      <div className="vision-actions">
        <p className="subtle-note">{frozen ? 'Press Space to return to the live camera.' : 'Place a shape in view and press Space to capture.'}</p>
        {frozen
          ? <Button disabled={detecting || !!armCommand} onClick={tryAgain}>Try again</Button>
          : <Button disabled={camera !== 'live' || !ready} onClick={() => void capture()}>Capture frame</Button>}
      </div>
    </Panel>
    <aside className="stack">
      <Panel title="Detection" icon={<ScanLine size={17} />}>
        <div className="vision-panel-body">
          <div aria-live="polite">
            {detecting ? <p>Detecting shape…</p> : result?.shape ? <>
              <p className="vision-shape">{result.shape}</p>
              <p className="subtle-note">{Math.round(result.confidence * 100)}% detection confidence</p>
            </> : <p className="subtle-note">{result ? 'No shape detected. Try another capture.' : 'Capture a circle, square, or triangle.'}</p>}
          </div>
          {result?.shape && <>
            <Button variant="primary" disabled={!canConfirm} onClick={() => void send('vision_confirm', { token: result.token })}>
              {armCommand === 'vision_confirm' ? 'Planning drawing…' : `Confirm and draw ${result.shape.toLowerCase()}`}
            </Button>
            {!state.enabled && <p className="subtle-note">Connect the arm and enable motion to draw.</p>}
            {busy && <p className="subtle-note">The arm is busy.</p>}
          </>}
          {error && <p className="inline-error" role="alert">{error}</p>}
        </div>
      </Panel>
      <Panel title="Arm">
        <div className="vision-panel-body">
          <p className="subtle-note">{state.mode === 'hardware' ? state.port ?? 'Arduino Mega' : 'Simulation'} · {state.enabled ? 'Motion enabled' : 'Motion disabled'}</p>
          {state.vision_shape && <div aria-live="polite">
            <p>{state.phase === 'complete' ? `${state.vision_shape} drawing complete` :
              state.phase === 'playing' ? `Drawing ${state.vision_shape.toLowerCase()}` : `${state.vision_shape} drawing ${state.phase}`}</p>
            {state.phase === 'playing' && <progress aria-label="Drawing progress" max={1} value={state.playback_progress} />}
          </div>}
          {state.connected && !state.enabled && <Button disabled={!!armCommand} onClick={() => void send('enable', { enabled: true })}>Enable motion</Button>}
          <Button variant="danger" disabled={!state.enabled && !busy} onClick={() => void send('stop')}>
            <CircleStop size={15} /> Stop motion
          </Button>
        </div>
      </Panel>
    </aside>
  </div>
}
