import { Fragment, useEffect, useRef, useState, type PointerEvent } from 'react'
import { contactData as person } from '@/data/contact'
import { profile } from '@/data/profile'
import data from '@/lib/attention.json'
import { mosaic, weights } from '@/lib/maps'
import { heat, onHeat, tone } from '@/lib/heat'
import { Sound } from './Lines'

const parts = profile.intro.split(' ')
const words = parts.map((w) => w.replace(/[.,]$/, ''))
function percentage(v: number) {
  return v < 0.001 ? '<0.1%' : Number((100 * v).toFixed(1)) + '%'
}

export function Intro() {
  const canvas = useRef<HTMLCanvasElement>(null)
  const [values, setValues] = useState<Float32Array>()
  const [word, setWord] = useState(data.query)
  const [head, setHead] = useState(data.head)
  const [error, setError] = useState(false)
  useEffect(() => {
    if (!window.ResizeObserver) return
    let ignore = false,
      cleanup: (() => void) | undefined
    weights()
      .then((raw) => {
        if (ignore) return
        setValues(raw)
        cleanup = mosaic(canvas.current!, raw, setHead)
      })
      .catch(() => {
        if (!ignore) setError(true)
      })
    return () => {
      ignore = true
      cleanup?.()
    }
  }, [])
  const start = (head * words.length + word) * words.length
  const row = Array.from(values?.subarray(start, start + words.length) ?? data.row)
  const best = row.reduce((i, v, j) => (j !== word && (i === word || v > row[i]) ? j : i), 0)
  function pick(i: number) {
    if (!values || i === word) return
    setWord(i)
    tone(900 * 2 ** (i / 27))
  }
  function point(e: PointerEvent) {
    const button = document.elementFromPoint(e.clientX, e.clientY)?.closest<HTMLElement>('[data-word]')
    if (button) pick(Number(button.dataset.word))
  }
  const label = 'Layer ' + (Math.floor(head / 12) + 1) + ', head ' + ((head % 12) + 1)
  return (
    <header className="hero">
      <div>
        <h1 className="name" aria-label={person.name}>
          {person.name.split(' ').map((name, j) => (
            <Fragment key={name}>
              {j > 0 ? ' ' : null}
              <span aria-hidden="true">
                {[...name].map((c, i) => (
                  <span key={i}>{c}</span>
                ))}
              </span>
            </Fragment>
          ))}
        </h1>
        <p className="role quiet">
          {person.role}
          <br />
          {person.location}
        </p>
        <p className="intro" onPointerMove={point} onPointerDown={point}>
          {words.map((w, i) => {
            const v = i === word ? 0 : Math.sqrt(row[i])
            const shade = i === best || v > 0.165 ? Math.min(1, v * 1.5) : 0
            return (
              <Fragment key={i}>
                {i > 0 ? ' ' : null}
                <button
                  data-word={i}
                  aria-pressed={i === word}
                  tabIndex={i === word ? 0 : -1}
                  aria-label={w + (i === word ? ', selected' : ', ' + percentage(row[i]))}
                  onClick={(e) => {
                    if (!e.detail) pick(i)
                  }}
                  onFocus={(e) => {
                    if (e.currentTarget.matches(':focus-visible')) pick(i)
                  }}
                  onKeyDown={(e) => {
                    const move: Record<string, number> = {
                      ArrowRight: 1,
                      ArrowLeft: -1,
                      ArrowUp: -1,
                      ArrowDown: 1,
                      Home: -24,
                      End: 24,
                    }
                    if (!(e.key in move)) return
                    e.preventDefault()
                    const j = Math.min(23, Math.max(0, i + move[e.key]))
                    e.currentTarget
                      .parentElement!.querySelectorAll('button')
                      [j].focus({ preventScroll: true })
                  }}
                  style={shade ? { backgroundColor: heat(shade), color: onHeat(shade) } : undefined}
                >
                  {w}
                </button>
                {parts[i].slice(w.length)}
              </Fragment>
            )
          })}
        </p>
        <nav className="links personal">
          <a href={person.resumeUrl}>Résumé</a>
          <a href={person.github}>GitHub</a>
          <a href={person.linkedin}>LinkedIn</a>
          <a href={person.emailHref} aria-label={'Email ' + person.email}>
            {person.email}
          </a>
          <Sound />
        </nav>
        <p className="caption quiet">
          <span aria-live="polite">
            {label}. “{words[word]}” → “{words[best]}” ({percentage(row[best])}).
          </span>{' '}
          Strongest link to another word. Try a word or map. 144 attention maps precomputed with{' '}
          <a href={'https://huggingface.co/' + data.model + '/tree/' + data.revision}>{data.model}</a>.{' '}
          {error ? 'Maps unavailable.' : ''}
        </p>
      </div>
      <span id="keys" className="reader">
        Use arrow keys to move across maps, Page Up or Page Down for layers.
      </span>
      <canvas
        ref={canvas}
        className={error ? 'maps fallback' : 'maps'}
        role="slider"
        aria-describedby="keys"
        tabIndex={0}
        aria-label="Attention map"
        aria-valuenow={head + 1}
        aria-valuemin={1}
        aria-valuemax={144}
        aria-valuetext={label}
      />
    </header>
  )
}
