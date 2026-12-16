import { clamp } from './spring'

export type Phase = 'review' | 'sending' | 'confirmed' | 'unknown'
export function request(phase: Phase, event: 'approve' | 'cut' | 'response' | 'reset'): Phase {
  if (phase === 'review' && event === 'approve') return 'sending'
  if (phase === 'sending') {
    if (event === 'cut') return 'unknown'
    if (event === 'response') return 'confirmed'
  }
  if (event === 'reset' && (phase === 'unknown' || phase === 'confirmed')) return 'review'
  return phase
}

export const brief = [18, 3, 240]
export const errors = (draft: number[]) => brief.map((value, i) => value !== draft[i])
export const citations = [[0, 1], [2]]
export const coverage = (sources: boolean[]) =>
  citations.map((ids) => ids.filter((i) => sources[i]).length)

export type Job = [number, number]
export const jobs: Job[] = [
  [3, 8],
  [7, 4],
  [2, 6],
  [8, 5],
  [4, 11],
  [5, 3],
  [6, 14],
  [2, 5],
]
export function sample(): Job[] {
  return jobs.map(() => {
    const t = 2 + Math.floor(Math.random() * 6)
    return Math.random() < 0.62
      ? [t, Math.floor(t * (2 + Math.random() * 1.6))]
      : [t + 3, Math.max(2, t - 1)]
  })
}
export function schedules(batch: Job[]) {
  const order = batch.map((_, i) => i)
  function place(ids: number[], mask?: number) {
    const load = [0, 0]
    const blocks = ids
      .map((i) => {
        const lane = mask === undefined ? Number(load[0] > load[1]) : (mask >> i) & 1
        const start = load[lane],
          duration = batch[i][lane]
        load[lane] += duration
        return { i, lane, start, duration }
      })
      .sort((a, b) => a.i - b.i)
    return { blocks, time: Math.max(...load) }
  }
  const fifo = place(order)
  const shortest = place([...order].sort((a, b) => Math.min(...batch[a]) - Math.min(...batch[b])))
  let oracle = place(order, 0)
  for (let mask = 1; mask < 2 ** batch.length; mask++) {
    const test = place(order, mask)
    if (test.time < oracle.time) oracle = test
  }
  return [fifo, shortest, oracle]
}

type Point = [number, number]
export function pose(depth: number) {
  const d = clamp(depth)
  const ankle: Point = [178, 190]
  const hip: Point = [178 - 34 * d, 88 + 54 * d]
  const dx = hip[0] - ankle[0],
    dy = hip[1] - ankle[1],
    length = Math.hypot(dx, dy)
  // Two fixed 52-unit bones whose intersection gives the forward knee.
  const bend = Math.sqrt(52 ** 2 - (length / 2) ** 2) / length
  const knee: Point = [ankle[0] + dx / 2 - dy * bend, ankle[1] + dy / 2 + dx * bend]
  const angle = (2 * Math.asin(length / 104) * 180) / Math.PI
  function offset(p: Point, angle: number, distance: number): Point {
    return [p[0] + Math.sin(angle) * distance, p[1] - Math.cos(angle) * distance]
  }
  const shoulder = offset(hip, 0.09 + d * 0.72, 52),
    head = offset(shoulder, 0.09 + d * 0.72, 19)
  const elbow = offset(shoulder, 3.2 - 1.8 * d, 28)
  const wrist = offset(elbow, 2.7 - 1.3 * d, 27)
  return { ankle, hip, knee, angle, shoulder, head, elbow, wrist }
}
export type Squat = { down: boolean; reps: number; depth: number }
export function squat(prev: Squat, depth: number) {
  const angle = pose(depth).angle
  const complete = prev.down && angle > 155
  return { depth, down: angle < 95 || (prev.down && !complete), reps: prev.reps + Number(complete) }
}

export function initialGame() {
  return {
    x: 160,
    y: 142,
    vx: 103,
    vy: -159,
    paddle: 160,
    bricks: Array.from({ length: 55 }, () => true),
    points: 0,
    status: 'ready' as 'ready' | 'playing' | 'lost' | 'cleared',
  }
}
export type Game = ReturnType<typeof initialGame>
export function advance(game: Game, seconds: number, paddle: number) {
  const g = { ...game }
  if (g.status !== 'playing') return g
  // Substeps prevent tunnelling when a frame stalls.
  const n = Math.ceil(seconds * 120)
  for (let step = 0; step < n; step++) {
    const dt = seconds / n
    g.paddle += (Math.min(282, Math.max(38, paddle)) - g.paddle) * (1 - Math.exp(-dt * 32))
    g.x += g.vx * dt
    g.y += g.vy * dt
    if (g.x <= 5 || g.x >= 315) {
      g.vx = Math.abs(g.vx) * (g.x <= 5 ? 1 : -1)
      g.x = Math.min(315, Math.max(5, g.x))
    }
    if (g.y <= 5) {
      g.vy = Math.abs(g.vy)
      g.y = 5
    }
    if (g.y >= 168 && g.y < 178 && Math.abs(g.x - g.paddle) < 39 && g.vy > 0) {
      g.vy = -Math.abs(g.vy)
      g.vx = (g.x - g.paddle) * 5 + g.vx * 0.21
    }
    if (g.y > 195) {
      g.status = 'lost'
      break
    }
    const col = Math.floor((g.x - 6) / 28),
      row = Math.floor((g.y - 5) / 15)
    const i = row * 11 + col
    if (col >= 0 && col < 11 && row >= 0 && row < 5 && g.bricks[i]) {
      g.bricks = [...g.bricks]
      g.bricks[i] = false
      g.points += 5 - row
      g.vy = -g.vy
      if (!g.bricks.some(Boolean)) {
        g.status = 'cleared'
        break
      }
    }
  }
  return g
}
