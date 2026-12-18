import { Arcade } from './phone'
import { clamp } from './spring'
import { squat } from './examples'
import { count, lights, wrong, words, connection, type Actions } from './story'
import data from './attention.json'

// Multiple mismatches can share a column. Let the sweep reach them
// separately within that cell so each correction has its own note.
const thresholds = wrong.map((i) => {
  const col = i % 12
  const group = wrong.filter((other) => other % 12 === col)
  return (col + 0.5 + (group.indexOf(i) - (group.length - 1) / 2) * 0.56) / 12
})

export function newGame() {
  return {
    x: 0,
    y: 0.3,
    vx: 0.31,
    vy: -0.68,
    paddle: 0,
    aim: 0,
    playing: false,
    cleared: new Set<number>(),
  }
}

type Game = ReturnType<typeof newGame>
export function advance(g: Game, delta: number) {
  // Each substep travels less than half a brick, including after a slow paint.
  const n = Math.ceil(delta * 160),
    dt = delta / n
  let bounce = false
  for (let step = 0; step < n; step++) {
    const target = g.playing ? g.aim : Math.min(0.39, Math.max(-0.39, g.x))
    g.paddle += (target - g.paddle) * (1 - Math.exp(-dt * 36))
    g.x += g.vx * dt
    g.y += g.vy * dt
    if (Math.abs(g.x) > 0.484) {
      g.vx *= -1
      g.x = Math.sign(g.x) * 0.484
    }
    if (g.y < -0.482) {
      g.y = -0.482
      g.vy = Math.abs(g.vy)
    }
    if (g.vy > 0 && g.y > 0.386 && g.y < 0.41 && Math.abs(g.x - g.paddle) < 0.127) {
      g.vy = -0.68
      const rebound = 5.3 * (g.x - g.paddle) + g.vx * 0.18
      // A dead-centre return would trap the ball in a single column.
      g.vx = Math.sign(rebound || g.vx || 1) * Math.min(0.78, Math.max(0.26, Math.abs(rebound)))
      bounce = true
    }
    if (g.y > 0.48) {
      g.x = g.paddle
      g.y = 0.31
      g.vx = g.x > 0 ? -0.31 : 0.31
      g.vy = -0.68
    }
    const col = Math.floor((g.x + 0.498) / 0.083)
    const row = Math.floor((g.y + 0.48) / 0.04)
    const i = row * 12 + col
    if (row >= 0 && row < 11 && col >= 0 && col < 12 && !g.cleared.has(i)) {
      g.cleared.add(i)
      g.vy *= -1
      if (g.cleared.size === 132) break
    }
  }
  return bounce
}

export class Play {
  lights = lights(null)
  cursor = 0
  fullAt = -Infinity
  row = -1
  word = data.query
  head = data.head
  matrix?: Float32Array
  weights = new Float32Array(count)
  approved = 0
  sent = new Float64Array(132).fill(-10000)
  scan = 0
  found = new Set<number>()
  arcade = new Arcade()
  checking = false
  game = newGame()
  supports = [true, true, true]
  pose = { down: false, depth: 0, reps: 0 }
  movedHip = false
  packed = false
  shape = 0
  chosen = false
  did: Actions = { lit: 0, approved: 0, caught: 0, bricks: 0, squats: 0 }
  rowOf(i: number) {
    const start = (i * words.length + this.word) * words.length
    return this.matrix?.subarray(start, start + words.length) ?? data.row
  }
  choose(i: number) {
    this.word = i
    if (!this.matrix) return
    for (let j = 0; j < count; j++) {
      const row = this.rowOf(j)
      this.weights[j] = Math.sqrt(row[connection(row, i)])
    }
  }
  light(i: number, now: number) {
    if (i < 0 || i >= count || this.lights[i]) return false
    this.lights[i] = true
    this.did.lit++
    if (this.lights.every(Boolean)) this.fullAt = now
    return true
  }
  approve(now: number) {
    if (this.approved === 132) {
      this.approved = 0
      return
    }
    this.sent[this.approved++] = now
    this.did.approved++
  }
  sweep(value: number, phone = false) {
    this.scan = clamp(value)
    for (const [index, i] of wrong.entries())
      if ((phone ? thresholds[index] : ((i % 12) + 0.5) / 12) <= this.scan && !this.found.has(i)) {
        this.found.add(i)
        this.did.caught++
      }
  }
  knock(index?: number) {
    const i = index ?? [1, 0, 2].find((j) => this.supports[j])
    if (i === undefined) this.supports.fill(true)
    else this.supports[i] = !this.supports[i]
  }
  bend(depth: number) {
    this.movedHip = true
    this.pose = squat(this.pose, clamp(depth))
    this.did.squats = this.pose.reps
  }
}
