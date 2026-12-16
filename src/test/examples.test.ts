import { describe, it, expect } from 'vitest'
import {
  initialGame,
  advance,
  brief,
  errors,
  request,
  coverage,
  schedules,
  jobs,
  squat,
  pose,
  type Job,
} from '@/lib/examples'
import { readFileSync } from 'node:fs'
import { createHash } from 'node:crypto'
import data from '@/lib/attention.json'
import { profile } from '@/data/profile'
import { uses } from '@/components/Skills'

describe('Working examples', () => {
  it('spends the approval even if the connection is cut and ignores late replies', () => {
    expect(request('review', 'response')).toBe('review')
    const pending = request('review', 'approve')
    expect(request(pending, 'response')).toBe('confirmed')
    const cut = request(pending, 'cut')
    expect(cut).toBe('unknown')
    expect(request(cut, 'approve')).toBe('unknown')
    expect(request(cut, 'response')).toBe('unknown')
    expect(request(cut, 'reset')).toBe('review')
  })
  it('matches quantities to their own subjects', () => {
    expect(errors(brief)).toEqual([false, false, false])
    expect(errors([3, 18, 240])).toEqual([true, true, false])
  })
  it('returns a ball only over the paddle, scores a brick just once and detects a cleared board', () => {
    const g = initialGame()
    g.status = 'playing'
    g.y = 167
    g.vy = 140
    expect(advance(g, 0.03, 160).vy).toBeLessThan(0)
    expect(advance({ ...g, x: 45 }, 0.23, 160).status).toBe('lost')
    const hit = advance({ ...g, y: 81, vy: -160 }, 0.02, 160)
    expect(hit.points).toBe(1)
    expect(advance(hit, 0.05, 160).points).toBe(1)
    expect(
      advance({ ...g, y: 81, vy: -160, bricks: g.bricks.map((_, i) => i === 49) }, 0.02, 160).status,
    ).toBe('cleared')
  })
  it('withdraws a claim only when the last citation disappears', () => {
    expect(coverage([true, true, true])).toEqual([2, 1])
    expect(coverage([false, true, false])).toEqual([1, 0])
    expect(coverage([false, false, true])).toEqual([0, 1])
  })
  it('uses fixed limb lengths and counts once after a deep bend and a full extension', () => {
    let state = { depth: 0, reps: 0, down: false }
    for (const d of [0, 0.3, 0.1, 0, 0.8, 1, 0.9, 0.7, 0.3]) {
      const { knee, hip, ankle } = pose(d)
      for (const p of [hip, ankle]) expect(Math.hypot(p[0] - knee[0], p[1] - knee[1])).toBeCloseTo(52)
      state = squat(state, d)
      expect(state.reps).toBe(0)
    }
    expect(squat(squat(state, 0), 0).reps).toBe(1)
  })
  it('never beats the brute force schedule and consumes each job exactly once', () => {
    const batches = [
      jobs,
      ...Array.from({ length: 100 }, (_, n) =>
        jobs.map(([a, b], i): Job => [1 + ((a * n + i) % 13), 1 + ((b + n * i) % 17)]),
      ),
    ]
    for (const batch of batches) {
      const opts = schedules(batch)
      const times: number[] = []
      function enumerate(i: number, gpu: number, cpu: number) {
        if (i === batch.length) {
          times.push(Math.max(gpu, cpu))
          return
        }
        enumerate(i + 1, gpu + batch[i][0], cpu)
        enumerate(i + 1, gpu, cpu + batch[i][1])
      }
      enumerate(0, 0, 0)
      expect(opts[2].time).toBe(Math.min(...times))
      for (const { blocks, time } of opts) {
        expect(time).toBeGreaterThanOrEqual(opts[2].time)
        expect(blocks.map((b) => b.i)).toEqual(batch.map((_, i) => i))
        const end = [0, 0]
        for (const { start, lane, i, duration } of blocks.sort((a, b) => a.start - b.start)) {
          expect(duration).toBe(batch[i][lane])
          expect(start).toBe(end[lane])
          end[lane] += duration
        }
        expect(Math.max(...end)).toBe(time)
      }
    }
  })
})
it('ships raw attention for this exact sentence and renders the same opening row', () => {
  const raw = readFileSync('public/attention.f32')
  const matrix = new Float32Array(raw.buffer, raw.byteOffset, raw.length / 4)
  expect(data.sentence).toBe(profile.intro)
  expect(createHash('sha256').update(raw).digest('hex')).toBe(data.sha256)
  expect(matrix.length).toBe(144 * 24 * 24)
  expect(matrix.every((v) => v >= 0 && v <= 1)).toBe(true)
  const offset = (data.head * 24 + data.query) * 24
  expect([...matrix.slice(offset, offset + 24)]).toEqual(data.row)
})
it('counts explicit skill matches once per work and separates C from C++', () => {
  expect(uses('C++')).toEqual([])
  expect(uses('Vitest')).toContain('Pocket Arcade')
  expect(uses('Reinforcement Learning (DQN)')).toContain('Hybrid ML Scheduler')
  expect(uses('C').length).toBeGreaterThan(0)
  expect(uses('React (v18 / v19)')).toContain('CivicPulse')
  expect(uses('HTML5 Canvas / Web Audio')).toEqual(['Pocket Arcade'])
})
