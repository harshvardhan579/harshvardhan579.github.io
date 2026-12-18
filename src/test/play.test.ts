import { it, expect } from 'vitest'
import { readFileSync } from 'node:fs'
import { createHash } from 'node:crypto'
import { Play, newGame, advance } from '@/lib/play'
import { best, caption, count, connection, fifo, lights, recap, timeAt, words } from '@/lib/story'
import { flight, layout, targets } from '@/lib/windows'
import { jobs } from '@/lib/examples'
import data from '@/lib/attention.json'
import { profile } from '@/data/profile'
import { pitch } from '@/lib/sound'

it('assigns a destination to every window in both directions, including rubble and spent bricks', () => {
  const p = new Play()
  for (let i = 0; i < 132; i++) p.game.cleared.add(i)
  p.supports.fill(false)
  for (let n = 0; n <= 11; n++)
    for (let j = 0; j < (n === 10 ? 6 : 1); j++) {
      p.shape = j
      const out = targets()
      out.forEach((a) => (a.x = NaN))
      layout(out, n, { x: 195, y: 240, u: 300 }, p, 4356, 390, 844, false)
      expect(
        out.filter((a) => Object.values(a).every(Number.isFinite) && a.w > 0 && a.h > 0),
      ).toHaveLength(144)
      for (let i = 0; i < count; i++) {
        expect(flight(n, i, 0)).toBeCloseTo(0)
        expect(flight(n, i, 1)).toBeCloseTo(1)
      }
    }
  expect(timeAt(0)).toBe('11:40 pm')
  expect(timeAt(11)).toBe('7:12 am')
  expect(pitch(5)).toBe(pitch(0) * 2)
})
it('counts only new lights, checks and intentional actions', () => {
  const p = new Play()
  p.lights = lights('0'.repeat(144))
  for (let i = 0; i < 144; i++) {
    p.light(i, 5)
    p.light(i, 8)
  }
  expect(p.fullAt).toBe(5)
  expect(p.did.lit).toBe(144)
  for (let i = 0; i < 132; i++) p.approve(i)
  expect(p.approved).toBe(132)
  p.approve(133)
  expect(p.approved).toBe(0)
  p.sweep(1)
  p.sweep(0)
  p.sweep(1)
  expect(p.did.caught).toBe(7)
  for (let i = 0; i < 3; i++) p.knock()
  expect(p.supports.some(Boolean)).toBe(false)
  p.knock()
  expect(p.supports.every(Boolean)).toBe(true)
  for (const d of [0.2, 0, 0.97, 0.7, 0.94]) p.bend(d)
  expect(p.pose.reps).toBe(0)
  p.bend(0)
  p.bend(0)
  expect(recap(p.did)).toContain(
    'switched on 144 windows, approved 132 requests, caught 7 fake numbers and did 1 squat',
  )
})
it('can break the last brick on the unattended paddle without crediting the visitor', () => {
  const g = newGame()
  for (let i = 0; i < 60 * 1800 && g.cleared.size < 132; i++) advance(g, 1 / 60)
  expect(g.cleared.size).toBe(132)
})
it('packs the example optimally across all 256 assignments', () => {
  expect(fifo.time).toBe(23)
  expect(best.time).toBe(17)
  for (let mask = 0; mask < 256; mask++) {
    const cost = [0, 0]
    jobs.forEach((j, i) => {
      const lane = (mask >> i) & 1
      cost[lane] += j[lane]
    })
    expect(Math.max(...cost)).toBeGreaterThanOrEqual(best.time)
  }
})
it('uses the exact output of the pinned model and the selected attention row', () => {
  const raw = readFileSync('public/attention.f32')
  expect(createHash('sha256').update(raw).digest('hex')).toBe(data.sha256)
  expect(data.sentence).toBe(profile.intro)
  const p = new Play()
  p.matrix = new Float32Array(raw.buffer, raw.byteOffset, raw.byteLength / 4)
  expect(p.matrix.length).toBe(144 * words.length ** 2)
  expect([...p.rowOf(p.head)]).toEqual(data.row)
  expect(caption(p.head, p.word, data.row)).toContain('“it” to “AI”')
  for (let i = 0; i < words.length; i++) {
    p.choose(i)
    expect(
      p.weights.every((w, j) => Math.abs(w ** 2 - p.rowOf(j)[connection(p.rowOf(j), i)]) < 1e-6),
    ).toBe(true)
  }
})
