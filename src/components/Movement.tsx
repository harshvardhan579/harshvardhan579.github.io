import { useEffect, useRef, type PointerEvent } from 'react'
import { clamp, loop, reduced, Spring } from '@/lib/spring'
import { initialGame, advance, squat, pose } from '@/lib/examples'
import { heat, tone } from '@/lib/heat'
import { useExample } from './ExampleState'

export function Arcade({ visible }: { visible: boolean }) {
  const [game, set] = useExample('game', initialGame())
  const paddle = useRef(game.paddle)
  const drag = useRef({ start: 0, moved: false })
  const playing = game.status === 'playing'
  useEffect(() => {
    if (!visible || !playing) return
    const frame = loop((dt) => {
      set((old) => advance(old, Math.min(dt, 0.045), paddle.current))
      return true
    })
    frame.start()
    return frame.stop
  }, [playing, visible, set])
  useEffect(() => {
    if (game.points > 0 && visible) tone(710 + game.points * 5)
  }, [game.points, visible])
  function point(e: PointerEvent) {
    const r = e.currentTarget.querySelector('svg')!.getBoundingClientRect()
    if (e.buttons && Math.abs(e.clientX - drag.current.start) > 4) drag.current.moved = true
    paddle.current = 320 * clamp((e.clientX - r.left) / r.width)
  }
  function launch() {
    if (playing) set({ ...game, status: 'ready' })
    else set({ ...(game.status === 'ready' ? game : initialGame()), status: 'playing' })
  }
  return (
    <div className="pad arcade">
      <p className="quiet">
        Example · Brick breaker <strong>{game.points} pts</strong>
      </p>
      <button
        onPointerMove={point}
        onPointerDown={(e) => {
          drag.current = { start: e.clientX, moved: false }
          e.currentTarget.setPointerCapture(e.pointerId)
          point(e)
        }}
        onClick={(e) => {
          if (!e.detail || !drag.current.moved || !playing) launch()
        }}
        aria-label="Brick breaker. Start or pause, use arrow keys or drag the paddle."
        onKeyDown={(e) => {
          if (['ArrowLeft', 'ArrowRight'].includes(e.key)) {
            e.preventDefault()
            paddle.current = Math.max(
              38,
              Math.min(282, paddle.current + (e.key === 'ArrowLeft' ? -30 : 30)),
            )
            if (!playing) set({ ...game, paddle: paddle.current })
          }
        }}
      >
        <svg viewBox="0 0 320 190" aria-hidden="true">
          {game.bricks.map(
            (brick, i) =>
              brick && (
                <rect
                  key={i}
                  x={7 + (i % 11) * 28}
                  y={6 + Math.floor(i / 11) * 15}
                  width={26}
                  height={12}
                  rx="3"
                  fill={heat(1 - Math.floor(i / 11) * 0.16)}
                />
              ),
          )}
          <circle cx={game.x} cy={game.y} r="5" fill="currentColor" />
          <rect x={game.paddle - 34} y={173} width="68" height="8" rx="4" fill="currentColor" />
        </svg>
      </button>
      <button className="game-control" onClick={launch}>
        {playing
          ? 'Pause'
          : game.status === 'cleared'
            ? 'Cleared! Play again'
            : game.status === 'lost'
              ? 'Try again'
              : 'Play'}{' '}
        · Drag the paddle
      </button>
    </div>
  )
}

export function Form({ visible }: { visible: boolean }) {
  const [state, set] = useExample('squat', { depth: 0, reps: 0, down: false })
  const body = useRef<SVGSVGElement>(null),
    spring = useRef(new Spring(state.depth))
  const drag = useRef({ y: 0, z: 0, t: 0, velocity: 0, moved: false })
  const frame = useRef<ReturnType<typeof loop> | null>(null)
  useEffect(() => {
    const motor = spring.current
    const animation = loop((dt) => {
      const moving = motor.step(dt, 27)
      set((old) => squat(old, clamp(motor.value)))
      return moving
    })
    frame.current = animation
    return () => {
      frame.current = null
      animation.stop()
    }
  }, [set])
  useEffect(() => {
    if (!visible) frame.current?.stop()
  }, [visible])
  useEffect(() => {
    if (state.down || state.reps) tone(state.down ? 480 : 1300)
  }, [state.down, state.reps])
  function aim(depth: number, velocity = 0) {
    if (reduced()) {
      spring.current.jump(depth)
      set((old) => squat(old, depth))
      return
    }
    spring.current.target = depth
    if (velocity) spring.current.velocity = velocity
    frame.current?.start()
  }
  const { hip, ankle, knee, shoulder, head, elbow, wrist, angle } = pose(state.depth)
  const shade = heat(0.35 + 0.6 * clamp((166 - angle) / 98))
  const leg = [hip, knee, ankle].join(' '),
    arm = [shoulder, elbow, wrist].join(' ')
  return (
    <div className="form">
      <div className="joint-label quiet">
        Knee<strong>{Math.round(angle)}°</strong>
      </div>
      <div className="joint-label reps quiet">
        Reps<strong>{state.reps}</strong>
      </div>
      <div className="skeleton">
        <svg
          ref={body}
          viewBox="0 0 320 210"
          fill="none"
          stroke="currentColor"
          strokeWidth={4}
          strokeLinecap="round"
          strokeLinejoin="round"
          aria-hidden="true"
        >
          <path d="M132 195H246" strokeWidth={1} opacity=".35" />
          <g opacity=".25" transform="translate(13 -4)">
            <polyline points={leg} />
            <polyline points={arm} />
          </g>
          <polyline points={[hip, shoulder, elbow, wrist].join(' ')} />
          <circle cx={head[0]} cy={head[1]} r="10" />
          <path d="M172 194L178 190L196 194" />
          <polyline points={leg} stroke={shade} strokeWidth="7" />
          {[hip, knee, ankle, shoulder, elbow, wrist].map(([x, y], i) => (
            <circle key={i} cx={x} cy={y} r="4" stroke="none" fill={shade} />
          ))}
          <circle cx={hip[0]} cy={hip[1]} r="14" strokeWidth={2} stroke={shade} />
        </svg>
        <button
          className="hip"
          aria-label="Squat depth. Move the hip down and up"
          role="slider"
          aria-orientation="vertical"
          aria-valuemin={0}
          aria-valuemax={100}
          aria-valuenow={Math.round(state.depth * 100)}
          style={{ left: (hip[0] / 320) * 100 + '%', top: (hip[1] / 210) * 100 + '%' }}
          onKeyDown={(e) => {
            const delta: Record<string, number> = { ArrowDown: 0.15, ArrowUp: -0.15, Home: -1, End: 1 }
            if (e.key in delta) {
              e.preventDefault()
              aim(clamp(spring.current.target + delta[e.key]))
            }
          }}
          onClick={(e) => {
            if (!e.detail || !drag.current.moved) aim(state.down ? 0 : 1)
          }}
          onPointerDown={(e) => {
            frame.current?.stop()
            e.currentTarget.setPointerCapture(e.pointerId)
            drag.current = { y: e.clientY, z: state.depth, t: e.timeStamp, velocity: 0, moved: false }
          }}
          onPointerMove={(e) => {
            if (!e.currentTarget.hasPointerCapture(e.pointerId)) return
            const d = drag.current,
              dy = e.clientY - d.y
            if (Math.abs(dy) > 3) d.moved = true
            const target = clamp(d.z + (dy * 210) / (54 * body.current!.getBoundingClientRect().height))
            d.velocity = ((target - spring.current.value) * 1000) / Math.max(8, e.timeStamp - d.t)
            d.t = e.timeStamp
            spring.current.jump(target)
            set((old) => squat(old, target))
          }}
          onPointerUp={(e) => {
            const d = drag.current
            if (d.moved)
              aim(
                state.down || state.depth < 0.55 ? 0 : 1,
                e.timeStamp - d.t < 80 ? Math.max(-7, Math.min(7, d.velocity)) : 0,
              )
          }}
        />
      </div>
      <p className="quiet" aria-live="polite">
        Example · {state.down ? 'Now lift the hip.' : 'Drag the hip down.'}
      </p>
    </div>
  )
}
