import { memo } from 'react'
import { File } from 'lucide-react'
import type { Configuration, PaperPlacement, Vec3 } from './state'

export const A4_PAPER = {
  depth: 21.0,
  width: 29.7,
  contactTolerance: 0.1,
} as const

const groundPaper = { x_cm: 20.8, y_cm: 0, z_cm: 0 }

export function paperPlacement(config: Configuration): PaperPlacement {
  return config.paper ?? groundPaper
}

export const PAPER_CONTACT_COLORS = {
  outside: '#ff8c4d',
  above: '#4d93c8',
  contact: '#2eaf77',
  below: '#dd6455',
} as const

type PaperStatus = keyof typeof PAPER_CONTACT_COLORS

export function paperContact([x, y, z]: Vec3, paper: PaperPlacement) {
  const gap = z - paper.z_cm
  const inside = Math.abs(x - paper.x_cm) <= A4_PAPER.depth / 2
    && Math.abs(y - paper.y_cm) <= A4_PAPER.width / 2
  const status: PaperStatus = !inside ? 'outside' : gap > A4_PAPER.contactTolerance ? 'above'
    : gap < -A4_PAPER.contactTolerance ? 'below' : 'contact'
  return { status, gap }
}

export const PaperSurface = memo(function PaperSurface({ paper }: { paper: PaperPlacement }) {
  const thickness = 0.04
  return <group position={[paper.x_cm, paper.z_cm, -paper.y_cm]}>
    <mesh position={[0, -thickness / 2, 0]} receiveShadow>
      <boxGeometry args={[A4_PAPER.depth, thickness, A4_PAPER.width]} />
      <meshStandardMaterial color="#dcdcca" roughness={0.94}
        polygonOffset polygonOffsetFactor={-2} polygonOffsetUnits={-4} />
    </mesh>
    {paper.z_cm > 0.2 && <mesh position={[0, -0.14, 0]} castShadow receiveShadow>
      <boxGeometry args={[A4_PAPER.depth + 0.25, 0.2, A4_PAPER.width + 0.25]} />
      <meshStandardMaterial color="#62696f" roughness={0.75} />
    </mesh>}
  </group>
})

const STATUS_LABELS = {
  outside: 'Outside sheet',
  above: 'Above paper',
  contact: 'Touching paper',
  below: 'Below paper',
} as const

export function PaperContactReadout({ tcp, paper, estimated }: { tcp: Vec3; paper: PaperPlacement; estimated: boolean }) {
  const { status, gap } = paperContact(tcp, paper)
  return <div className="paper-readout">
    <span className="paper-size">
      <File size={13} /> A4 <span>{A4_PAPER.width} × {A4_PAPER.depth} cm</span>
      <span> · Z {paper.z_cm} cm</span>
    </span>
    <span className="paper-contact" data-testid="paper-contact" data-status={status}
      title={estimated ? 'Contact estimated from the commanded pose' : 'Model contact within 1 mm of the sheet'}>
      <i aria-hidden />
      <span role="status">{STATUS_LABELS[status]}</span>
      {(status === 'above' || status === 'below') && <small>{(Math.abs(gap) * 10).toFixed(1)} mm</small>}
    </span>
  </div>
}
