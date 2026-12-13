import { type ButtonHTMLAttributes, type ReactNode, useEffect, useRef } from 'react'
import { cva, type VariantProps } from 'class-variance-authority'
import { ChevronDown, X } from 'lucide-react'

const variants = cva('button', {
  variants: { variant: { primary: 'button-primary', secondary: 'button-secondary', ghost: 'button-ghost', danger: 'button-danger' } },
  defaultVariants: { variant: 'secondary' },
})

export function Button({ variant, className, type = 'button', ...props }:
  ButtonHTMLAttributes<HTMLButtonElement> & VariantProps<typeof variants>) {
  return <button type={type} className={variants({ variant, className })} {...props} />
}

export function Panel({ title, icon, action, className = '', children }: {
  title: string; icon?: ReactNode; action?: ReactNode; className?: string; children: ReactNode
}) {
  return <section className={'panel ' + className}>
    <header className="panel-header"><h2>{icon}{title}</h2>{action}</header>
    {children}
  </section>
}

export function Select({ label, value, onChange, options }: {
  label: string; value: string; onChange: (value: string) => void; options: readonly (readonly [string, string])[]
}) {
  return <span className="select-wrap">
    <select aria-label={label} value={value} onChange={(event) => onChange(event.target.value)}>
      {options.map(([key, title]) => <option key={key} value={key}>{title}</option>)}
    </select>
    <ChevronDown size={13} aria-hidden />
  </span>
}

export function Dialog({ title, onClose, children }: { title: string; onClose: () => void; children: ReactNode }) {
  const ref = useRef<HTMLDialogElement>(null)
  useEffect(() => { ref.current?.showModal() }, [])
  return <dialog ref={ref} className="dialog" aria-label={title} onCancel={(event) => { event.preventDefault(); onClose() }}>
    <header><h2>{title}</h2><Button variant="ghost" aria-label="Close dialog" onClick={onClose}><X size={18} /></Button></header>
    {children}
  </dialog>
}
