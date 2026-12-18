import { expect, it } from 'vitest'
import {
  Arcade,
  calendar,
  cellAt,
  cross,
  measureBand,
  nextRole,
  phoneMonths,
  phoneProgress,
  stepSize,
} from '@/lib/phone'
import { Play } from '@/lib/play'
import { roleColors } from '@/lib/story'
import { layout, targets } from '@/lib/windows'

it('keeps the original stage through toolbar changes and starts a flight only in the last 55%', () => {
  const band = measureBand(375, 548)
  expect(band.stage).toBe(219)
  expect(measureBand(375, 688, band)).toBe(band)
  expect(measureBand(375, 689, band)).not.toBe(band)
  expect(measureBand(390, 548, band)).not.toBe(band)
  expect(measureBand(360, 400).stage).toBe(190)
  expect(measureBand(430, 1000).stage).toBe(380)
  expect(phoneProgress(360, 900, 548)).toBe(0)
  expect(phoneProgress(900 - 0.275 * 548, 900, 548)).toBeCloseTo(0.5)
  expect(phoneProgress(900, 900, 548)).toBe(1)
})
it('places all 79 role months, leaves 65 dots and keeps every slice separately selectable', () => {
  expect(phoneMonths.length).toBe(79)
  expect(calendar[40]).toEqual([1, 2, 3])
  expect(calendar[31]).toEqual([2, 3])
  expect(nextRole(31, -1)).toBe(2)
  expect(nextRole(31, 2)).toBe(3)
  expect(nextRole(31, 3)).toBe(2)
  expect(nextRole(7, 3)).toBe(-1)
  const p = new Play()
  for (const [width, screen] of [
    [375, 548],
    [390, 664],
    [360, 640],
    [390, 844],
    [430, 932],
  ]) {
    const height = measureBand(width, screen).stage + 58
    const b = {
      x: width / 2,
      y: (height + 58) / 2,
      u: Math.min(0.88 * width, 0.94 * (height - 58)),
      phone: true,
    }
    const tiles = targets()
    layout(tiles, 1, b, p, 0, width, height, false)
    expect(tiles.slice(79).every((t) => t.w < 2)).toBe(true)
    for (const [i, m] of phoneMonths.entries()) {
      const t = tiles[i]
      expect(t.c).toBe(roleColors[m.r])
      expect(cellAt(t.x - b.x, t.y - b.y, stepSize(width, b.u))).toBe(m.cell)
      if (i > 0 && phoneMonths[i - 1].cell === m.cell)
        expect(t.y - t.h / 2).toBeGreaterThan(tiles[i - 1].y + tiles[i - 1].h / 2)
    }
  }
})
it('lights orthogonal neighbours without wrapping around the building', () => {
  expect(cross(0)).toEqual([0, 1, 12])
  expect(cross(143)).toEqual([143, 142, 131])
  expect(cross(11)).toEqual([11, 10, 23])
  expect(cross(18)).toEqual([18, 19, 17, 30, 6])
})
it('checks the seven mismatches individually, including those sharing a column', () => {
  const p = new Play(),
    times = []
  for (let ms = 0; ms <= 1600; ms += 16) {
    const n = p.found.size
    p.sweep(ms / 1600, true)
    if (p.found.size > n) times.push(ms)
  }
  expect(times).toHaveLength(7)
  expect(p.did.caught).toBe(7)
})
it('tracks the lowest falling ball, caps at six, drops misses and serves again after the last miss', () => {
  const game = new Arcade(),
    cleared = new Set<number>()
  expect(game.active).toBe(1)
  for (let i = 0; i < 5; i++) expect(game.serve()).toBe(true)
  expect(game.serve()).toBe(false)
  game.balls[0] = { x: 0.35, y: 0.25, vx: 0.25, vy: 0.68 }
  game.balls[1] = { x: -0.4, y: 0.21, vx: 0.25, vy: 0.68 }
  game.step(0.016, cleared)
  expect(game.paddle).toBeGreaterThan(0)
  game.balls[1]!.y = 0.5
  game.step(0.016, cleared)
  expect(game.active).toBe(5)
  for (const ball of game.balls)
    if (ball) {
      ball.y = 0.5
      ball.vy = 0.68
    }
  game.step(0.016, cleared)
  expect(game.active).toBe(1)
  expect(game.balls[0]?.vy).toBeLessThan(0)
  for (let i = 0; i < 108000 && cleared.size < 132; i++) game.step(1 / 60, cleared)
  expect(cleared.size).toBe(132)
})
