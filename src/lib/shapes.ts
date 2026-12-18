import { pose } from './examples'
import { count } from './story'

export const tau = Math.PI * 2
export type Paint = (
  i: number,
  x: number,
  y: number,
  w: number,
  h: number,
  c: number,
  angle?: number,
) => void
const ink = 0x301635,
  rose = 0xb5365c,
  white = 0xfff2d6

// Parametric drawings assign exactly one destination to each window.
export function drawShape(which: number, t: number, put: Paint) {
  for (let i = 0; i < count; i++) {
    const side = i < 72 ? -1 : 1,
      j = i % 72
    if (which === 0) {
      const dy = -0.032 * Math.sin(t * 1.8)
      if (j < 18) put(i, side * (j + 0.5) * 0.027, dy, 0.023, 0.044, ink)
      else {
        const k = j - 18,
          r = k % 18,
          c = (k / 18) | 0
        put(
          i,
          side * (0.26 + c * 0.064),
          dy + (r - 8.5) * (0.023 + c * 0.006),
          0.054,
          0.019 + c * 0.006,
          c === 2 ? ink : 0x662047,
        )
      }
    } else if (which === 1) {
      if (i < 80) {
        const k = i % 40,
          u = (k / 5) | 0,
          a = (tau * (u + 0.5)) / 8,
          b = a + tau / 8,
          f = (k % 5) / 5,
          r = i < 40 ? 0.47 : 0.427
        put(
          i,
          r * ((1 - f) * Math.cos(a) + f * Math.cos(b)),
          r * ((1 - f) * Math.sin(a) + f * Math.sin(b)),
          0.036,
          0.032,
          i < 40 ? ink : 0x753053,
          (a + b) / 2,
        )
      } else {
        const k = i - 80,
          a = t * 0.65 + Math.floor(k / 32) * Math.PI,
          r = 0.19 - 0.101 * Math.max(0, Math.sin(2.2 * t + Math.floor(k / 32) * 1.8)) ** 12
        const d = Math.sqrt(((k % 32) + 0.5) / 32) * 0.112,
          b = k * 2.39996 + t
        put(
          i,
          Math.cos(a) * r + Math.cos(b) * d,
          Math.sin(a) * r + Math.sin(b) * d,
          0.032,
          0.032,
          k < 32 ? white : rose,
          b,
        )
      }
    } else if (which === 2) {
      const a = j * 2.39996,
        r = Math.sqrt((j + 0.5) / 23),
        head = j < 23
      const x = head ? 0.133 * r * Math.cos(a) : (((j - 23) % 7) - 3) * 0.061
      const y = head
        ? -0.16 + 0.133 * r * Math.sin(a)
        : 0.078 + Math.floor((j - 23) / 7) * 0.055 + 0.011 * (x / 0.06) ** 2
      put(
        i,
        0.232 * side + x,
        y + 0.03 * side + 0.012 * Math.sin(t * 1.6 + side),
        0.045,
        0.045,
        side > 0 ? rose : ink,
      )
    } else if (which === 3) {
      if (i < 120) {
        const k = i % 40,
          f = k / 39
        const peak =
          f < 0.36
            ? 0.29 - f * 1.63
            : f < 0.57
              ? -0.297 + (f - 0.36) * 1.66
              : f < 0.76
                ? 0.052 - (f - 0.57) * 0.99
                : -0.136 + (f - 0.76) * 1.77
        put(i, (f - 0.5) * 0.94, peak + Math.floor(i / 40) * 0.047, 0.021, 0.038, ink)
      } else {
        const a = i * 2.39996,
          r = Math.sqrt((i - 119.5) / 24) * 0.115
        put(i, 0.246 + Math.cos(a) * r, -0.3 + Math.sin(a) * r, 0.034, 0.034, white, a)
      }
    } else if (which === 4) {
      const heights = [6, 6, 11, 11, 11, 4, 4, 15, 15, 15, 7, 7, 7, 9, 9, 7]
      let k = i,
        c = 0
      while (c < heights.length - 1 && k >= heights[c]) k -= heights[c++]
      put(
        i,
        (c - 7.5) * 0.059,
        0.377 - 0.051 * k,
        0.05,
        0.042,
        i % 11 === 0 || i % 13 === 0 ? white : ink,
      )
    } else {
      const x = i % 12,
        y = Math.floor(i / 12)
      const height =
        5 +
        2.6 * Math.sin(t * 3 + x) +
        2.1 * Math.cos(t * 5 - x * 0.33) +
        2 * Math.exp(-((t * 2) % 1) * 6)
      put(
        i,
        (x - 5.5) * 0.077,
        0.421 - y * 0.077,
        0.065,
        y < height ? 0.059 : 0.009,
        y < height ? (y > 6 ? rose : ink) : 0xd98663,
      )
    }
  }
}

export function figure(depth: number, put: Paint, phone = false) {
  const p = pose(depth)
  const { hip, knee, ankle, shoulder, head, elbow, wrist } = p
  let i = 0
  const point = (x: number, y: number, w: number, h: number, color: number, r = 0) =>
    put(i++, (x - 174) / 235, (y - 96) / 235, w, h, color, r)
  function limb(a: number[], b: number[], n: number, w: number, shift: number, color = white) {
    const dx = b[0] - a[0],
      dy = b[1] - a[1],
      r = Math.atan2(dy, dx)
    for (let k = 0; k < n; k++) {
      const u = (k + 0.5) / n
      point(
        a[0] + dx * u - Math.sin(r) * shift,
        a[1] + dy * u + Math.cos(r) * shift,
        (Math.hypot(dx, dy) / 235 / n) * 0.84,
        w,
        color,
        r,
      )
    }
  }
  limb(ankle, knee, 15, 0.045, 0, 0xffcc8f)
  limb(knee, hip, 14, 0.051, 0, 0xffcc8f)
  limb(hip, shoulder, 12, 0.049, 6)
  limb(hip, shoulder, 12, 0.049, -6)
  limb(shoulder, elbow, 7, 0.033, 0)
  limb(elbow, wrist, 7, 0.032, 0)
  // Reserve one bright joint at the actual drag origin.
  if (phone) point(hip[0], hip[1], 0.049, 0.04, white)
  else point(hip[0], hip[1], 0.077, 0.077, 0xffffff)
  for (let j = 0; j < 20; j++) {
    const d = Math.sqrt(j + 0.5) * 3,
      a = j * 2.39996
    point(head[0] + Math.cos(a) * d, head[1] + Math.sin(a) * d, 0.021, 0.021, white, a)
  }
  for (let j = 0; j < 6; j++) point(ankle[0] - 5 + 4 * j, ankle[1] + 4, 0.016, 0.022, white)
  while (i < count) put(i, (i++ - 118.5) * 0.018, 0.442, 0.014, 0.009, 0xd797b1)
  return { x: (hip[0] - 174) / 235, y: (hip[1] - 96) / 235, angle: Math.round(p.angle) }
}
