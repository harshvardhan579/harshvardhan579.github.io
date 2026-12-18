import { timeline } from './story'
import { clamp } from './spring'

export type Band = { width: number; screen: number; stage: number }
export function measureBand(width: number, screen: number, previous?: Band): Band {
  if (previous && previous.width === width && Math.abs(previous.screen - screen) <= 140) return previous
  return { width, screen, stage: Math.round(Math.max(190, Math.min(screen * 0.4, width * 0.92, 380))) }
}
export function phoneProgress(y: number, next: number, screen: number) {
  return clamp(1 - (next - y) / (0.55 * screen))
}

// Use the same month coordinates for painting, hit testing and keyboard focus.
// May 2023 includes all three Penn State / Big Vision commitments.
export const months = timeline.flatMap((p, r) =>
  Array.from({ length: p.count }, (_, m) => ({
    r,
    year: p.year + (m + 0.5) / 12,
    cell: Math.round((p.year - 2020) * 12) + m,
  })),
)
// On a phone, release windows into the calendar in reading order.
export const phoneMonths = [...months].sort((a, b) => a.cell - b.cell)
export const calendar = Array.from({ length: 84 }, (_, i) =>
  months.filter((m) => m.cell === i).map((m) => m.r),
)
export const stepSize = (width: number, u: number) => Math.min((width - 72) / 12, u / 8.2)
export function cellAt(dx: number, dy: number, q: number) {
  const c = Math.floor((dx - 16) / q + 6),
    r = Math.floor(dy / q + 3.5)
  return c >= 0 && c < 12 && r >= 0 && r < 7 ? r * 12 + c : -1
}
export function nextRole(cell: number, current: number) {
  const roles = calendar[cell]
  if (!roles?.length || (roles.length === 1 && roles[0] === current)) return -1
  return roles[(roles.indexOf(current) + 1) % roles.length]
}
export function cross(i: number) {
  const c = i % 12,
    r = Math.floor(i / 12)
  if (i < 0 || i >= 144) return []
  return [i, c < 11 ? i + 1 : -1, c ? i - 1 : -1, r < 11 ? i + 12 : -1, r ? i - 12 : -1].filter(
    (j) => j >= 0,
  )
}

type Ball = { x: number; y: number; vx: number; vy: number }
export class Arcade {
  // These slots always correspond to windows 138 through 143, even after a miss.
  balls = Array.from<Ball | null>({ length: 6 }).fill(null)
  playing = false
  constructor() {
    this.serve()
  }
  get active() {
    return this.balls.filter(Boolean).length
  }
  serve() {
    const index = this.balls.indexOf(null)
    if (index === -1) return false
    this.balls[index] = {
      x: this.paddle,
      y: 0.385,
      vx: [0.31, -0.42, 0.54, -0.25, 0.22, -0.59][index],
      vy: -0.68,
    }
    return true
  }
  paddle = 0
  step(dt: number, cleared: Set<number>) {
    const steps = Math.ceil(dt * 160)
    const slice = dt / steps
    let bounced = false
    for (let tick = 0; tick < steps; tick++) {
      let low: Ball | null = null
      for (const b of this.balls) if (b && b.vy > 0 && (!low || b.y > low.y)) low = b
      const goal = low ? Math.max(-0.385, Math.min(0.385, low.x)) : 0
      this.paddle += (goal - this.paddle) * (1 - Math.exp(-slice * 7))
      for (let j = 0; j < this.balls.length; j++) {
        const b = this.balls[j]
        if (!b) continue
        b.x += b.vx * slice
        b.y += b.vy * slice
        if (Math.abs(b.x) > 0.483) {
          b.x = Math.sign(b.x) * 0.483
          b.vx *= -1
        }
        if (b.y < -0.483) {
          b.y = -0.483
          b.vy = Math.abs(b.vy)
        }
        if (b.vy > 0 && b.y >= 0.4 && b.y < 0.41 && Math.abs(b.x - this.paddle) < 0.127) {
          b.vy = -0.68
          const vx = 4.9 * (b.x - this.paddle) + b.vx * 0.2
          b.vx = Math.sign(vx || b.vx) * Math.min(0.72, Math.max(0.25, Math.abs(vx)))
          bounced = true
        }
        if (b.y > 0.498) {
          this.balls[j] = null
          continue
        }
        const col = Math.floor((b.x + 0.498) / 0.083),
          row = Math.floor((b.y + 0.48) / 0.04)
        const brick = row * 12 + col
        if (row >= 0 && row < 11 && !cleared.has(brick)) {
          cleared.add(brick)
          b.vy *= -1
        }
      }
      if (!this.balls.some(Boolean)) this.serve()
    }
    return bounced
  }
}
