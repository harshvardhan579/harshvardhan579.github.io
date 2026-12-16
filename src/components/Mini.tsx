import { useRef, useMemo, useState, useEffect, type ComponentType } from 'react'
import { loop, Spring, reduced } from '@/lib/spring'
import { heat, onHeat, tone } from '@/lib/heat'
import { coverage, errors, brief, jobs, sample, schedules, request, type Phase } from '@/lib/examples'
import { useExample } from './ExampleState'
import { Arcade, Form } from './Movement'

function Runbook({ visible }: { visible: boolean }) {
  const [phase, set] = useExample<Phase>('api', 'review')
  const sending = phase === 'sending',
    done = phase === 'confirmed',
    unknown = phase === 'unknown'
  useEffect(() => {
    if (!visible || !sending) return
    const id = setTimeout(() => {
      set((p) => request(p, 'response'))
      tone(1050)
    }, 2100)
    return () => clearTimeout(id)
  }, [visible, sending, set])
  const status = {
    sending: 'sending',
    review: 'needs approval',
    confirmed: '201',
    unknown: 'UNKNOWN_OUTCOME',
  }
  const message = {
    review: 'Only the write needs your permission.',
    sending: 'Cut the connection before the reply arrives.',
    confirmed: 'One approval spent. The invoice was created.',
    unknown: 'No reply. A retry could bill twice.',
  }
  return (
    <div className="pad runbook">
      <p className="quiet">Example runbook</p>
      {['GET /customers/42', 'GET /plans/current', 'POST /invoices', 'GET /invoices/latest'].map(
        (s, i) => {
          const label =
            i < 2 ? '200' : i === 2 ? status[phase] : done ? '200' : unknown ? 'not run' : 'waiting'
          return (
            <div className="step" key={s}>
              <code>{s}</code>
              <span className={unknown && i === 2 ? 'bad' : !isNaN(+label) ? 'success' : 'quiet'}>
                {label}
              </span>
            </div>
          )
        },
      )}
      <p className="quiet" role="status">
        {message[phase]}
      </p>
      <button
        className="go"
        onClick={() => {
          set(request(phase, sending ? 'cut' : done || unknown ? 'reset' : 'approve'))
          tone(sending ? 250 : 615)
        }}
      >
        {sending ? 'Cut connection' : done || unknown ? 'New run' : 'Approve once'}
      </button>
    </div>
  )
}

function Claims({ visible }: { visible: boolean }) {
  const [draft, set] = useExample('draft', [18, 5, 240])
  const failed = errors(draft)
  const drag = useRef({ x: 0, n: 0, moved: false, previous: 0, at: 0, speed: 0 })
  const throwFrame = useRef<ReturnType<typeof loop> | null>(null)
  useEffect(() => () => throwFrame.current?.stop(), [visible])
  function value(i: number) {
    const step = i === 2 ? 5 : 1,
      max = i === 2 ? 500 : 50
    let last = draft[i]
    function update(n: number) {
      n = Math.min(max, Math.max(step, n))
      if (n === last) return
      last = n
      set((old) => old.map((v, j) => (j === i ? n : v)))
      tone(n === brief[i] ? 1520 : 690 + n)
    }
    return (
      <button
        className={'number' + (failed[i] ? ' invalid' : '')}
        role="slider"
        aria-label={['Roads', 'Parks', 'Residents'][i]}
        aria-valuemin={step}
        aria-valuemax={max}
        aria-valuenow={draft[i]}
        onPointerDown={(e) => {
          throwFrame.current?.stop()
          drag.current = {
            x: e.clientX,
            n: draft[i],
            moved: false,
            previous: e.clientX,
            at: e.timeStamp,
            speed: 0,
          }
          e.currentTarget.setPointerCapture(e.pointerId)
        }}
        onPointerMove={(e) => {
          if (!e.currentTarget.hasPointerCapture(e.pointerId)) return
          const dx = Math.round((e.clientX - drag.current.x) / 12)
          if (dx) drag.current.moved = true
          const d = drag.current
          d.speed = ((e.clientX - d.previous) * 1000) / Math.max(8, e.timeStamp - d.at)
          d.previous = e.clientX
          d.at = e.timeStamp
          update(d.n + dx * step)
        }}
        onPointerUp={(e) => {
          const d = drag.current
          if (reduced() || !d.moved || e.timeStamp - d.at > 75 || draft[i] === brief[i]) return
          const spring = new Spring(draft[i] / step)
          spring.velocity = Math.max(-65, Math.min(65, d.speed / 12))
          const target = Math.round(spring.value + spring.velocity * 0.064)
          const crosses = (target - brief[i] / step) * (spring.value - brief[i] / step) <= 0
          spring.target = crosses ? brief[i] / step : target
          throwFrame.current = loop((dt) => {
            const moving = spring.step(dt, 30)
            update(Math.round(spring.value) * step)
            return moving
          })
          throwFrame.current.start()
        }}
        onClick={(e) => {
          if (!e.detail || !drag.current.moved)
            update(draft[i] === brief[i] ? draft[i] + 2 * step : brief[i])
        }}
        onKeyDown={(e) => {
          const movement: Record<string, number> = {
            ArrowRight: step,
            ArrowUp: step,
            ArrowDown: -step,
            ArrowLeft: -step,
            Home: -max,
            End: max,
          }
          if (e.key in movement) {
            e.preventDefault()
            throwFrame.current?.stop()
            update(draft[i] + movement[e.key])
          }
        }}
      >
        {draft[i]}
      </button>
    )
  }
  return (
    <div className="pad claim">
      <p className="quiet">Example brief · 18 roads repaired, 3 parks opened, 240 residents surveyed.</p>
      <p>
        This year we repaired {value(0)} roads and opened {value(1)} parks after hearing from {value(2)}{' '}
        residents.
      </p>
      <p role="status" className="quiet">
        {failed.some(Boolean) ? (
          <>
            <strong className="bad">Blocked.</strong> Drag or tap a red number to match the brief.
          </>
        ) : (
          <>
            <strong>All three match.</strong> Change a number to test again.
          </>
        )}
      </p>
    </div>
  )
}

function Evidence() {
  const [sources, set] = useExample('sources', [true, true, true])
  const [year, cost] = coverage(sources)
  return (
    <div className="pad evidence">
      <p>
        <strong>Example · “The bridge opened in 1932 and cost $4 million.”</strong>
      </p>
      <div className="graph">
        <span className={!year ? 'bad' : ''}>Opened in 1932</span>
        <span className={!cost ? 'bad' : ''}>Cost $4 million</span>
        <svg viewBox="0 0 100 120" preserveAspectRatio="none" aria-hidden="true">
          {['M0 20H100', 'M0 20C60 20 40 60 100 60', 'M0 60C60 60 40 100 100 100'].map(
            (path, i) =>
              sources[i] && (
                <path
                  key={path}
                  d={path}
                  stroke={heat(i === 2 ? 0.72 : 0.52 + year * 0.2)}
                  vectorEffect="non-scaling-stroke"
                />
              ),
          )}
        </svg>
        {['City archive', 'Local paper', 'Budget record'].map((name, i) => (
          <button
            key={name}
            aria-pressed={sources[i]}
            onClick={() => {
              set(sources.map((v, j) => (j === i ? !v : v)))
              tone(sources[i] ? 405 : 980)
            }}
          >
            {name}
          </button>
        ))}
      </div>
      <p role="status" className="quiet">
        {year && cost ? (
          <>
            <strong>Supported.</strong> Remove a source.
          </>
        ) : (
          <>
            <strong className="bad">
              {!year && !cost ? 'Both unsupported' : year ? 'Cost unsupported' : 'Year unsupported'}.
            </strong>{' '}
            Restore one.
          </>
        )}
      </p>
    </div>
  )
}

function Scheduler() {
  const [batch, set] = useExample('jobs', jobs)
  const [policy, choose] = useExample('policy', 0)
  const options = useMemo(() => schedules(batch), [batch])
  const width = Math.max(...options.map((o) => o.time))
  const { blocks, time } = options[policy]
  const gap = Math.round(100 * (time / options[2].time - 1))
  return (
    <div className="pad scheduler">
      <p className="quiet">Example · {batch.length} jobs</p>
      <div className="schedule">
        <span>GPU</span>
        <span>CPU</span>
        <div>
          {blocks.map(({ i, lane, start, duration }) => {
            const value = 0.32 + 0.68 * Math.min(1, batch[i][1] / batch[i][0] / 3)
            return (
              <span
                key={i}
                style={{
                  top: lane * 50 + '%',
                  left: (start / width) * 100 + '%',
                  width: (duration / width) * 100 + '%',
                  backgroundColor: heat(value),
                  color: onHeat(value),
                }}
                title={'Job ' + (i + 1) + ' · GPU ' + batch[i][0] + ' · CPU ' + batch[i][1]}
              >
                {duration}
              </span>
            )
          })}
        </div>
      </div>
      <p role="status" className="quiet">
        Finishes in <strong>{time}</strong>.{' '}
        {gap ? gap + '% longer than optimal.' : 'Optimal across 256 placements.'}
      </p>
      <div className="actions">
        {['FIFO', 'Shortest', 'Oracle'].map((name, i) => (
          <button
            key={name}
            aria-pressed={policy === i}
            onClick={() => {
              choose(i)
              tone(590 + i * 250)
            }}
          >
            {name}
          </button>
        ))}
        <button
          className="go"
          onClick={() => {
            set(sample())
            tone(800)
          }}
        >
          New jobs
        </button>
      </div>
    </div>
  )
}

const demos: Record<string, ComponentType<{ visible: boolean }>> = {
  apiloom: Runbook,
  civicpulse: Claims,
  'arcade-game': Arcade,
  'news-verify': Evidence,
  'form-eval-app': Form,
  'hybrid-ml-scheduler': Scheduler,
}
export function Mini({ slug }: { slug: string }) {
  const ref = useRef<HTMLDivElement>(null)
  const [visible, set] = useState(false)
  useEffect(() => {
    if (!window.IntersectionObserver) return
    const el = ref.current!
    let shown = false
    const update = () => set(shown && !document.hidden && !el.closest('.under'))
    const observer = new IntersectionObserver(([entry]) => {
      shown = entry.isIntersecting
      update()
    })
    const change = new MutationObserver(update)
    change.observe(el.closest('.page')!, { attributes: true, attributeFilter: ['class'] })
    observer.observe(el)
    document.addEventListener('visibilitychange', update)
    return () => {
      observer.disconnect()
      change.disconnect()
      document.removeEventListener('visibilitychange', update)
    }
  }, [])
  const Demo = demos[slug]
  return (
    <div ref={ref} className="mini" data-mini={slug}>
      <Demo visible={visible} />
    </div>
  )
}
