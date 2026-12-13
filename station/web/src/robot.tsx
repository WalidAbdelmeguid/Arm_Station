import { memo, useEffect, useMemo, useRef, useState } from 'react'
import { Canvas, useFrame, useThree } from '@react-three/fiber'
import { Html, Line, OrbitControls, RoundedBox } from '@react-three/drei'
import URDFLoader from 'urdf-loader'
import * as THREE from 'three'
import { Box, Crosshair, Expand, Focus, Layers3, RotateCcw } from 'lucide-react'
import { PAPER_CONTACT_COLORS, PaperContactReadout, PaperSurface, paperContact, paperPlacement } from './paper'
import { JOINT_NAMES, useStation, type PaperPlacement, type Snapshot, type Telemetry, type Vec3 } from './state'
import { Button, Select } from './ui'

const orange = new THREE.MeshStandardMaterial({ color: '#f46826', metalness: 0.08, roughness: 0.42 })
const dark = new THREE.MeshStandardMaterial({ color: '#282b2e', metalness: 0.24, roughness: 0.43 })
const black = new THREE.MeshStandardMaterial({ color: '#141719', metalness: 0.14, roughness: 0.52 })
const metal = new THREE.MeshStandardMaterial({ color: '#aeb4bd', metalness: 0.68, roughness: 0.28 })
const pen = new THREE.MeshStandardMaterial({ color: '#a2afd0', metalness: 0.23, roughness: 0.36 })
const markerWhite = new THREE.MeshStandardMaterial({ color: '#f3efdf', roughness: 0.38 })
const markerBlue = new THREE.MeshStandardMaterial({ color: '#103fb1', roughness: 0.3 })
const markerInk = new THREE.MeshStandardMaterial({ color: '#102761', roughness: 0.65 })
const pivot = new THREE.MeshStandardMaterial({ color: '#d64a19', roughness: 0.42 })
const wireBlack = new THREE.MeshStandardMaterial({ color: '#1b1b1e', roughness: 0.6 })
const wireBrown = new THREE.MeshStandardMaterial({ color: '#944824', roughness: 0.61 })
const wireGold = new THREE.MeshStandardMaterial({ color: '#c69537', roughness: 0.59 })
const names = ['base', 'shoulder', 'elbow', 'wrist_twist', 'wrist_tilt']
const xAxis = new THREE.Vector3(1, 0, 0)
const yAxis = new THREE.Vector3(0, 1, 0)
const zAxis = new THREE.Vector3(0, 0, 1)
const toWorld = ([x, y, z]: Vec3): [number, number, number] => [x, z, -y]
const deg = Math.PI / 180

function Round({ args, at, material, radius = 0.5 }: {
  args: [number, number, number]; at: [number, number, number]; material: THREE.Material; radius?: number
}) {
  return <RoundedBox args={args} position={at} radius={radius} smoothness={3} material={material} castShadow receiveShadow />
}

function Cylinder({ radius, height, at, material, lateral = false, sides = 40 }: {
  radius: number; height: number; at: [number, number, number]; material: THREE.Material; lateral?: boolean; sides?: number
}) {
  return <mesh position={at} rotation={lateral ? [Math.PI / 2, 0, 0] : undefined} material={material} castShadow receiveShadow>
    <cylinderGeometry args={[radius, radius, height, sides]} />
  </mesh>
}

function Bolts({ radius, axial, count = 5, lateral = false }: {
  radius: number; axial: number; count?: number; lateral?: boolean
}) {
  return Array.from({ length: count }, (_, i) => {
    const angle = i * Math.PI * 2 / count
    const a = Math.cos(angle) * radius, b = Math.sin(angle) * radius
    return <Cylinder key={i} radius={0.19} height={0.19} at={lateral ? [a, b, axial] : [a, axial, b]}
      material={metal} lateral={lateral} sides={12} />
  })
}

function Gear({ x, y }: { x: number; y: number }) {
  return <group position={[x, y, 0.5]}>
    <Cylinder radius={1.13} height={0.45} at={[0, 0, 0]} material={orange} lateral />
    {Array.from({ length: 12 }, (_, i) => <group key={i} rotation={[0, 0, i * Math.PI / 6]}>
      <Round args={[0.36, 0.48, 0.45]} at={[0, 1.12, 0]} material={orange} radius={0.07} />
    </group>)}
    <Cylinder radius={0.23} height={0.14} at={[0, 0, 0.27]} material={metal} lateral />
  </group>
}

function MarkerGripper({ reach }: { reach: number }) {
  const jaw = useMemo(() => {
    const shape = new THREE.Shape()
    shape.moveTo(1.15, -3.55)
    shape.lineTo(1.7, -2.8)
    shape.quadraticCurveTo(1.55, -1.45, 0.91, -0.6)
    shape.quadraticCurveTo(0.61, 0, 0.65, 0.93)
    shape.quadraticCurveTo(0.79, 1.22, 1.18, 1.07)
    shape.quadraticCurveTo(1.95, 0.51, 2.06, -0.69)
    shape.lineTo(2.28, -2.45)
    shape.quadraticCurveTo(2.22, -3.27, 1.15, -3.55)
    return shape
  }, [])
  const gearY = Math.max(1.7, reach - 4.55)
  return <>
    <Round args={[3.6, 3.0, 2.35]} at={[0, 1.03, 0]} material={orange} radius={0.53} />
    <Round args={[3.4, Math.max(1.2, reach - 2.5), 1.2]}
      at={[0, (reach - 2.5) / 2 + 0.65, -0.68]} material={black} radius={0.36} />
    <Round args={[1.05, 1.45, 0.6]} at={[0.86, gearY - 0.4, -1.45]} material={markerBlue} radius={0.19} />
    {[-1, 1].map(side => <group key={side}>
      <Cylinder radius={0.29} height={0.15} at={[side * 1.63, 1.4, 0.98]} material={metal} lateral />
      <Gear x={side * 1.16} y={gearY + side * 0.22} />
      <mesh position={[0, reach, -0.47]} scale={[side, 1, 1]} material={black} castShadow receiveShadow>
        <extrudeGeometry args={[jaw, { depth: 0.91, bevelEnabled: true, bevelSize: 0.08, bevelThickness: 0.08, bevelSegments: 2 }]} />
      </mesh>
      <group position={[side * 1.20, reach - 2.22, 0.57]} rotation={[0, 0, side * 0.12]}>
        <Round args={[0.63, 3.5, 0.36]} at={[0, 0, 0]} material={orange} radius={0.15} />
        {[-1.48, 1.48].map(y => <Cylinder key={y} radius={0.19} height={0.14} at={[0, y, 0.23]}
          material={metal} lateral sides={16} />)}
      </group>
      <group position={[side * 0.73, reach - 2.14, 0.61]} rotation={[0, 0, -side * 0.23]}>
        <Round args={[0.42, 2.35, 0.27]} at={[0, 0.05, 0]} material={orange} radius={0.1} />
        <Cylinder radius={0.16} height={0.12} at={[0, -0.88, 0.17]} material={metal} lateral sides={16} />
      </group>
    </group>)}
  </>
}

function MarkerBarrel({ length }: { length: number }) {
  const top = 7
  const collar = Math.min(2.7, length * 0.38)
  const nib = Math.min(0.42, length * 0.16)
  const barrelEnd = length - collar - nib
  return <>
    <Cylinder radius={0.62} height={top + barrelEnd} at={[0, (barrelEnd - top) / 2, 0]} material={markerWhite} />
    <Cylinder radius={0.64} height={0.47} at={[0, -top - 0.15, 0]} material={markerBlue} />
    <Cylinder radius={0.64} height={collar} at={[0, barrelEnd + collar / 2, 0]} material={markerBlue} />
    {Array.from({ length: 14 }, (_, i) => <group key={i} rotation={[0, i * Math.PI / 7, 0]}>
      <Round args={[0.10, collar * 0.78, 0.11]} at={[0, barrelEnd + collar * 0.56, 0.63]}
        material={markerBlue} radius={0.035} />
    </group>)}
    <mesh position={[0, length - nib / 2, 0]} material={markerInk} castShadow>
      <coneGeometry args={[0.30, nib, 24]} />
    </mesh>
  </>
}

function Wiring({ length, side }: { length: number; side: number }) {
  const curves = useMemo(() => [wireBlack, wireBrown, wireGold].map((material, i) => ({
    material,
    geometry: new THREE.TubeGeometry(new THREE.CatmullRomCurve3([
      new THREE.Vector3(-0.95 + i * 0.13, 0.06 * length, side * 1.1),
      new THREE.Vector3(-1.35 + i * 0.13, 0.23 * length, side * 1.45),
      new THREE.Vector3(-1.31 + i * 0.13, 0.74 * length, side * 1.43),
      new THREE.Vector3(-0.62 + i * 0.13, 0.97 * length, side * 1.07),
    ]), 18, 0.055, 5, false),
  })), [length, side])
  useEffect(() => () => { curves.forEach(curve => curve.geometry.dispose()) }, [curves])
  return curves.map(({ geometry, material }, i) => <mesh key={i} geometry={geometry} material={material} />)
}

const Rig = memo(function Rig({ source, stateRef, marks, overlay, debug }: {
  source: string; stateRef: React.RefObject<Snapshot>
  marks: { axes: boolean; rotationAxes: boolean; labels: boolean; dimensions: boolean; paper: boolean }
  overlay: Telemetry | null
  debug: React.RefObject<HTMLDivElement | null>
}) {
  const robot = useMemo(() => new URDFLoader().parse(source), [source])
  const base = useRef<THREE.Group>(null), shoulder = useRef<THREE.Group>(null)
  const upper = useRef<THREE.Group>(null), forearm = useRef<THREE.Group>(null)
  const roll = useRef<THREE.Group>(null), tool = useRef<THREE.Group>(null)
  const markerBody = useRef<THREE.Group>(null)
  const marker = useRef<THREE.Mesh<THREE.BufferGeometry, THREE.MeshBasicMaterial>>(null)
  const paperMarker = useRef<THREE.Mesh<THREE.BufferGeometry, THREE.MeshBasicMaterial>>(null)
  const paperGuide = useRef<THREE.Mesh>(null)
  const target = useRef<number[]>([])
  const positions = useMemo(() => Array.from({ length: 6 }, () => new THREE.Vector3()), [])
  const secondary = useMemo(() => new THREE.Vector3(), [])
  const orientation = useMemo(() => new THREE.Quaternion(), [])
  const matrix = useMemo(() => new THREE.Matrix4(), [])
  const invalidate = useThree(s => s.invalidate)
  const linkX = useMemo(() => new THREE.Vector3(), [])
  const linkY = useMemo(() => new THREE.Vector3(), [])
  const linkZ = useMemo(() => new THREE.Vector3(), [])
  const grip = useMemo(() => new THREE.Vector3(), [])
  const state = stateRef.current
  const telemetry = overlay || state.model
  const verify = new URLSearchParams(location.search).get('verify') === '1'
  const lengths = telemetry.frames.map((frame) => new THREE.Vector3(frame[0][3], frame[1][3], frame[2][3]))
  const upperLength = Math.max(0.1, lengths[1].distanceTo(lengths[0]))
  const foreLength = Math.max(0.1, lengths[3].distanceTo(lengths[1]))
  const toolLength = Math.max(0.1, lengths[3].distanceTo(new THREE.Vector3(...telemetry.tcp)))
  const markerLength = Math.abs(state.configuration.pen_d_cm ?? 0)

  function orient(group: THREE.Group, start: THREE.Vector3, end: THREE.Vector3, transverse: THREE.Vector3) {
    linkY.subVectors(end, start).normalize()
    if (linkY.lengthSq() < 0.01) linkY.copy(yAxis)
    linkX.crossVectors(linkY, transverse).normalize()
    if (linkX.lengthSq() < 0.01) linkX.crossVectors(linkY, Math.abs(linkY.z) > 0.8 ? xAxis : zAxis).normalize()
    linkZ.crossVectors(linkX, linkY).normalize()
    matrix.makeBasis(linkX, linkY, linkZ)
    group.position.copy(start)
    group.quaternion.setFromRotationMatrix(matrix)
  }

  useEffect(() => { target.current = [] }, [robot])
  useFrame((_, delta) => {
    const goal = (stateRef.current.preview || stateRef.current.model).theta
    if (!target.current.length) target.current = goal.slice()
    names.forEach((name, i) => {
      target.current[i] = THREE.MathUtils.damp(target.current[i], goal[i], 22, Math.min(delta, 0.1))
      robot.setJointValue(name, target.current[i] * deg)
      robot.links[name + '_frame'].getWorldPosition(positions[i])
    })
    if (target.current.some((value, i) => Math.abs(value - goal[i]) > 0.002)) invalidate()
    robot.links.tcp.getWorldPosition(positions[5])
    if (verify && debug.current) {
      const basis = new THREE.Matrix4().makeRotationX(Math.PI / 2)
      const frames = names.map(name => basis.clone().multiply(robot.links[name + '_frame'].matrixWorld).toArray())
      debug.current.dataset.frames = JSON.stringify(frames)
    }
    const [s, e, , w, flange, tip] = positions
    if (!base.current || !shoulder.current || !upper.current || !forearm.current || !roll.current || !tool.current || !marker.current) return
    base.current.rotation.y = target.current[0] * deg
    shoulder.current.position.copy(s)
    shoulder.current.rotation.y = target.current[0] * deg
    robot.links.base_frame.getWorldQuaternion(orientation)
    secondary.copy(zAxis).applyQuaternion(orientation)
    orient(upper.current, s, e, secondary)
    robot.links.shoulder_frame.getWorldQuaternion(orientation)
    secondary.copy(zAxis).applyQuaternion(orientation)
    orient(forearm.current, e, w, secondary)
    robot.links.wrist_twist_frame.getWorldQuaternion(orientation)
    secondary.copy(zAxis).applyQuaternion(orientation)
    const rollStart = positions[2].copy(w).lerp(e, 0.16)
    orient(roll.current, rollStart, w, secondary)
    const mount = robot.links.pen_mount
    if (mount && markerBody.current) {
      mount.getWorldPosition(grip)
      robot.links.wrist_tilt_frame.getWorldQuaternion(orientation)
      secondary.copy(yAxis).negate().applyQuaternion(orientation)
      const forward = positions[2].copy(xAxis).applyQuaternion(orientation).add(flange)
      orient(tool.current, flange, forward, secondary)
      mount.getWorldQuaternion(orientation)
      secondary.copy(xAxis).applyQuaternion(orientation)
      orient(markerBody.current, grip, tip, secondary)
      if (verify && debug.current) {
        const apex = markerBody.current.localToWorld(positions[2].set(0, markerLength, 0))
        debug.current.dataset.markerTip = JSON.stringify([apex.x, -apex.z, apex.y])
      }
    } else {
      robot.links.tcp.getWorldQuaternion(orientation)
      secondary.copy(zAxis).applyQuaternion(orientation)
      orient(tool.current, flange, tip, secondary)
    }
    marker.current.position.copy(tip)
    const tcp: Vec3 = [tip.x, -tip.z, tip.y]
    const paper = paperPlacement(stateRef.current.configuration)
    const { status, gap } = paperContact(tcp, paper)
    const color = PAPER_CONTACT_COLORS[marks.paper ? status : 'outside']
    marker.current.material.color.set(color)
    if (paperMarker.current) {
      paperMarker.current.visible = marks.paper && status !== 'outside'
      paperMarker.current.position.set(tip.x, paper.z_cm + 0.025, tip.z)
      paperMarker.current.material.color.set(color)
    }
    if (paperGuide.current) {
      paperGuide.current.visible = marks.paper && status === 'above'
      paperGuide.current.position.set(tip.x, paper.z_cm + gap / 2, tip.z)
      paperGuide.current.scale.y = gap
    }
    debug.current?.setAttribute('data-tcp', tcp.map(value => value.toFixed(4)).join(','))
    debug.current?.setAttribute('data-paper-status', marks.paper ? status : 'hidden')
  })

  const wristStart = Math.min(4.6, toolLength * 0.26)
  const penStart = Math.min(8.8, toolLength * 0.52)
  return <>
    <group rotation={[-Math.PI / 2, 0, 0]}><primitive object={robot} /></group>
    <Cylinder radius={6.0} height={0.6} at={[0, 0.32, 0]} material={black} />
    <Cylinder radius={5.46} height={5.1} at={[0, 2.9, 0]} material={dark} />
    <Bolts radius={5.72} axial={0.68} count={4} />
    <group ref={base}>
      <Cylinder radius={5.2} height={0.64} at={[0, 5.63, 0]} material={orange} />
      <Bolts radius={4.52} axial={6.02} count={4} />
      <Round args={[4.3, 1.25, 4.8]} at={[0, 6.39, 0]} material={orange} />
    </group>
    <group ref={shoulder}>
      {[-1, 1].map(side => <group key={side}>
        <Round args={[2.15, Math.max(1, lengths[0].z - 6.0), 0.8]}
          at={[0, -(lengths[0].z - 6) / 2, side * 1.7]} material={orange} radius={0.38} />
        <Cylinder radius={1.85} height={0.8} at={[0, 0, side * 1.7]} material={orange} lateral />
      </group>)}
      <Round args={[3.2, 3.4, 2.8]} at={[-0.35, -0.1, -0.1]} material={black} radius={0.32} />
    </group>
    <group ref={upper}>
      <Round args={[2.8, upperLength, 2.15]} at={[0, upperLength / 2, 0]} material={orange} radius={0.7} />
      <Wiring length={upperLength} side={-1} />
      {[0, upperLength].map((y, i) => <group key={i}>
        <Cylinder radius={1.78} height={2.65} at={[0, y, 0]} material={orange} lateral />
        <Cylinder radius={1.45} height={0.3} at={[0, y, 1.44]} material={pivot} lateral />
        <Cylinder radius={0.45} height={0.16} at={[0, y, 1.65]} material={metal} lateral />
        <Cylinder radius={0.31} height={0.13} at={[0, y, -1.41]} material={metal} lateral />
        <Bolts radius={0.94} axial={1.62} lateral count={3} />
      </group>)}
      <Round args={[2.70, 3.1, 1.45]} at={[0, upperLength - 0.65, -1.62]} material={black} radius={0.25} />
    </group>
    <group ref={forearm}>
      <Round args={[2.65, foreLength * 0.86, 2.55]} at={[0, foreLength * 0.45, 0]} material={black} radius={0.32} />
      <Wiring length={foreLength} side={-1} />
      <Round args={[1.25, foreLength * 0.57, 0.35]} at={[0, foreLength * 0.50, 1.34]} material={dark} radius={0.13} />
      {[0.22, 0.75].map(v => <Round key={v} args={[2.74, 0.48, 2.63]} at={[0, foreLength * v, 0]} material={dark} radius={0.17} />)}
    </group>
    <group ref={roll}>
      <Cylinder radius={1.46} height={1.54} at={[0, 0.76, 0]} material={orange} />
      <Round args={[2.2, 1.25, 2.4]} at={[0, 1.42, 0]} material={orange} radius={0.46} />
    </group>
    {markerLength > 0 ? <>
      <group ref={tool}><MarkerGripper reach={state.configuration.tool_length_cm} /></group>
      <group ref={markerBody}><MarkerBarrel length={markerLength} /></group>
    </> : <group ref={tool}>
      <Cylinder radius={1.35} height={2.9} at={[0, 0, 0]} material={orange} lateral />
      <Cylinder radius={0.98} height={0.25} at={[0, 0, 1.51]} material={black} lateral />
      <Cylinder radius={0.22} height={0.15} at={[0, 0, 1.68]} material={metal} lateral />
      <Round args={[2.42, wristStart, 2.24]} at={[0, wristStart / 2, 0]} material={black} radius={0.29} />
      <Round args={[3.6, 0.84, 1.8]} at={[0, wristStart, 0]} material={orange} radius={0.20} />
      {[-1, 1].map(side => <group key={side}>
        <Gear x={side * 1.09} y={wristStart + 1.12} />
        <group position={[side * 1.55, wristStart + 2.12, 0]} rotation={[0, 0, side * 0.28]}>
          <Round args={[0.75, 2.3, 0.88]} at={[0, 0.85, 0]} material={orange} radius={0.17} />
          <Round args={[0.78, 3.3, 0.88]} at={[-side * 0.33, 3.0, 0.02]} material={dark} radius={0.22} />
          <Cylinder radius={0.18} height={0.15} at={[0, 1.66, 0.51]} material={metal} lateral />
        </group>
      </group>)}
      <Cylinder radius={0.42} height={Math.max(0.1, toolLength - penStart - 0.75)}
        at={[0, (penStart + toolLength - 0.75) / 2, 0]} material={pen} sides={24} />
      <Cylinder radius={0.49} height={1.24} at={[0, penStart + 0.52, 0]} material={black} sides={24} />
      <mesh position={[0, toolLength - 0.42, 0]} material={metal} castShadow><coneGeometry args={[0.41, 0.84, 20]} /></mesh>
    </group>}
    <mesh ref={marker}><sphereGeometry args={[0.23, 14, 14]} /><meshBasicMaterial color="#ff8c4d" /></mesh>
    {marks.paper && <>
      <mesh ref={paperMarker} rotation={[-Math.PI / 2, 0, 0]} visible={false}>
        <ringGeometry args={[0.36, 0.62, 32]} /><meshBasicMaterial toneMapped={false} />
      </mesh>
      <mesh ref={paperGuide} visible={false}>
        <cylinderGeometry args={[0.035, 0.035, 1, 6]} />
        <meshBasicMaterial color={PAPER_CONTACT_COLORS.above} transparent opacity={0.45} depthWrite={false} />
      </mesh>
    </>}
    {marks.axes && telemetry.frames.map((frame, i) =>
      <group key={i} rotation={[-Math.PI / 2, 0, 0]}>
        <group matrix={new THREE.Matrix4().set(...frame.flat() as Parameters<THREE.Matrix4['set']>)} matrixAutoUpdate={false}>
          <axesHelper args={[3.2]} />
        </group>
      </group>
    )}
    {marks.rotationAxes && [null, ...telemetry.frames.slice(0, -1)].map((frame, i) => {
      const start: Vec3 = frame ? [frame[0][3], frame[1][3], frame[2][3]] : [0, 0, 0]
      const axis: Vec3 = frame ? [frame[0][2], frame[1][2], frame[2][2]] : [0, 0, 1]
      const ends = [-2.6, 2.6].map(scale => toWorld(start.map((v, j) => v + scale * axis[j]) as Vec3))
      return <Line key={i} points={ends} color="#b9b6f4" dashed dashSize={0.23} gapSize={0.17} lineWidth={1.6} />
    })}
    {marks.labels && telemetry.frames.map((frame, i) => <Html key={i}
      position={toWorld([frame[0][3], frame[1][3], frame[2][3] + 1.4])} center>
      <span className="scene-label">{JOINT_NAMES[i]}</span>
    </Html>)}
    {marks.dimensions && <>
      <Html position={toWorld([telemetry.tcp[0], telemetry.tcp[1], telemetry.tcp[2] - 1.5])} center>
        <span className="scene-label">TCP {telemetry.tcp.map(v => v.toFixed(1)).join(' / ')} cm</span>
      </Html>
      <Html position={[0, telemetry.frames[0][2][3] / 2, 3.1]} center>
        <span className="scene-label">{telemetry.frames[0][2][3].toFixed(1)} cm</span>
      </Html>
      {[[0, 1, upperLength], [1, 3, foreLength]].map(([start, end, length]) => {
        const midpoint = lengths[start].clone().lerp(lengths[end], 0.5)
        return <Html key={start} position={toWorld([midpoint.x, midpoint.y - 1, midpoint.z + 1.75])} center>
          <span className="scene-label">{length.toFixed(1)} cm</span>
        </Html>
      })}
    </>}
  </>
})

function RefreshPose({ angles }: { angles: number[] }) {
  const invalidate = useThree(s => s.invalidate)
  useEffect(() => { invalidate() }, [angles, invalidate])
  return null
}

function PathDirection({ points }: { points: [number, number, number][] }) {
  const arrow = useMemo(() => {
    const point = Math.floor(points.length * 0.65)
    const start = new THREE.Vector3(...points[point])
    const end = new THREE.Vector3(...points[Math.min(points.length - 1, point + 2)])
    const direction = end.sub(start)
    if (direction.lengthSq() < 0.001) return null
    return new THREE.ArrowHelper(direction.normalize(), start, 1.5, '#ffc898', 0.9, 0.56)
  }, [points])
  useEffect(() => () => { arrow?.dispose() }, [arrow])
  return arrow ? <primitive object={arrow} /> : null
}

const views = [['perspective', 'Perspective'], ['front', 'Front'], ['side', 'Side'], ['top', 'Top']] as const
function Camera({ view, reset, upright, paper }: { view: string; reset: number; upright: boolean; paper: PaperPlacement }) {
  const { camera } = useThree()
  const controls = useRef<React.ComponentRef<typeof OrbitControls>>(null)
  const { x_cm, y_cm, z_cm } = paper
  useEffect(() => {
    const position: Record<string, [number, number, number]> = {
      perspective: upright ? [58, 51, 80] : [54, 41, 62],
      front: upright ? [96, 32, 0] : [74, 25, 0],
      side: upright ? [10, 32, 96] : [14, 25, 78],
      top: [x_cm, z_cm + (upright ? 88 : 63), -y_cm + 0.01],
    }
    camera.position.set(...position[view])
    if (view === 'top') controls.current?.target.set(x_cm, z_cm, -y_cm)
    else if (upright) controls.current?.target.set(6, 24, 0)
    else controls.current?.target.set(16, 11.5, 0)
    controls.current?.update()
  }, [camera, view, reset, upright, x_cm, y_cm, z_cm])
  return <OrbitControls ref={controls} enableDamping dampingFactor={0.09} minDistance={17} maxDistance={140} />
}

export function Viewport() {
  const state = useStation(s => s.state)!
  const stateRef = useRef(state)
  stateRef.current = state
  const [source, setSource] = useState('')
  const [view, setView] = useState('perspective')
  const [reset, setReset] = useState(0)
  const [options, setOptions] = useState(false)
  const [marks, setMarks] = useState({ axes: false, rotationAxes: false, labels: false, dimensions: false,
    paper: true, path: true, waypoints: true, executed: true })
  const [webgl, setWebgl] = useState(true)
  const container = useRef<HTMLDivElement>(null)
  const debug = useRef<HTMLDivElement>(null)
  useEffect(() => {
    const controller = new AbortController()
    fetch('/api/urdf', { signal: controller.signal }).then(r => {
      if (!r.ok) throw new Error('Robot geometry unavailable.')
      return r.text()
    }).then(setSource).catch(error => {
      if (error.name !== 'AbortError') useStation.setState({ alert: error.message })
    })
    return () => controller.abort()
  }, [state.configuration_revision])
  useEffect(() => { setWebgl(!!document.createElement('canvas').getContext('webgl2')) }, [])
  const planned = useMemo(() => state.planned.map(toWorld), [state.planned])
  const executed = useMemo(() => state.executed.map(toWorld), [state.executed])
  const pose = state.preview || state.model
  const paper = paperPlacement(state.configuration)
  const upright = state.preview?.kind === 'calibration'
  const previewLabel = upright ? 'Upright calibration preview' : state.preview?.kind === 'paper'
    ? 'Paper center preview' : 'Waypoint preview'
  const overlay = marks.axes || marks.rotationAxes || marks.labels || marks.dimensions ? pose : null
  return <section className="panel viewport" ref={container}>
    <header className="panel-header view-header">
      <h2><Box size={17} /> Digital twin</h2>
      <div className="view-tools">
        <Select label="Camera view" value={view} onChange={setView} options={views} />
        <Button variant="ghost" className="icon-button" title="Reset camera" aria-label="Reset camera" onClick={() => setReset(n => n + 1)}><RotateCcw size={16} /></Button>
        <Button variant="ghost" className="icon-button" title="Viewport display" aria-label="Viewport display" aria-pressed={options} onClick={() => setOptions(o => !o)}><Layers3 size={16} /></Button>
        <Button variant="ghost" className="icon-button" title="Fullscreen viewport" aria-label="Fullscreen viewport" onClick={() => {
          const task = document.fullscreenElement ? document.exitFullscreen() : container.current?.requestFullscreen()
          task?.catch(() => useStation.setState({ alert: 'Fullscreen is unavailable.' }))
        }}><Expand size={16} /></Button>
      </div>
    </header>
    <div ref={debug} className="canvas-wrap" data-testid="robot-view">
      {webgl && source ? <Canvas shadows frameloop="demand" dpr={[1, 1.5]} camera={{ position: [50, 38, 57], fov: 36, near: 0.1, far: 220 }}>
        <color attach="background" args={['#212427']} />
        <fog attach="fog" args={['#212427', 74, 142]} />
        <ambientLight intensity={0.54} />
        <hemisphereLight args={['#e5ecff', '#303032', 1.28]} />
        <directionalLight castShadow position={[15, 31, 20]} intensity={2.4}
          shadow-mapSize={[1024, 1024]} shadow-camera-left={-33} shadow-camera-right={33}
          shadow-camera-top={33} shadow-camera-bottom={-33} shadow-normalBias={0.07} />
        <directionalLight position={[-16, 13, -21]} intensity={1.35} color="#e2eaff" />
        <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.09, 0]} receiveShadow>
          <planeGeometry args={[200, 200]} /><meshStandardMaterial color="#25282b" roughness={0.95} />
        </mesh>
        <gridHelper args={[120, 30, '#62646a', '#3b3e42']} position={[0, -0.04, 0]} />
        {marks.paper && <PaperSurface paper={paper} />}
        <group rotation={[-Math.PI / 2, 0, 0]} position={[-8, 0.03, 7]}><axesHelper args={[4.2]} /></group>
        <Camera view={view} reset={reset} upright={upright} paper={paper} />
        <RefreshPose angles={pose.theta} />
        <Rig source={source} stateRef={stateRef} marks={marks} overlay={overlay} debug={debug} />
        {marks.path && planned.length > 1 && <>
          <Line points={planned} color="#f68b55" lineWidth={1.25} transparent opacity={0.75} />
          <PathDirection points={planned} />
        </>}
        {marks.executed && executed.length > 1 && <Line points={executed} color="#ffd8b0" lineWidth={2} />}
        {marks.waypoints && state.waypoints.map((waypoint, i) => <group key={waypoint.id} position={toWorld(waypoint.tcp)}>
          <mesh><sphereGeometry args={[i === state.active ? 0.47 : 0.22, 12, 12]} />
            <meshBasicMaterial color={waypoint.id === state.selected ? '#ffbc79' : '#ec8458'} />
          </mesh>
          {(marks.labels || waypoint.id === state.selected) && <Html position={[0, 0.65, 0]} center>
            <span className="scene-label">{i + 1} {waypoint.name}</span>
          </Html>}
        </group>)}
      </Canvas> : <div className="canvas-fallback">{webgl ? 'Loading articulated model…' : 'WebGL 2 is unavailable. Telemetry and controls are still accessible.'}</div>}
      <div className="viewport-top"><span className="view-badge"><span className="orange-dot" />{state.preview ? previewLabel : state.state_kind === 'simulated' ? 'Simulated pose' : 'Commanded estimate'}</span></div>
      {options && <div className="display-menu">{Object.entries(marks).map(([key, value]) =>
        <label key={key}><input type="checkbox" checked={value} onChange={event => setMarks(m => ({ ...m, [key]: event.target.checked }))} />
          {{ axes: 'Joint frames', rotationAxes: 'Rotation axes', labels: 'Joint and waypoint labels', dimensions: 'Dimensions',
            paper: 'A4 paper', path: 'Planned trajectory', waypoints: 'Waypoint markers', executed: 'Executed trajectory' }[key]}
        </label>
      )}</div>}
    </div>
    <div className="viewport-bottom">
      <span><Crosshair size={13} /> X forward · Y left · Z up</span>
      {marks.paper ? <PaperContactReadout tcp={pose.tcp} paper={paper} estimated={state.mode === 'hardware' && !state.preview} />
        : <span><Focus size={13} /> TCP in cm</span>}
    </div>
  </section>
}
