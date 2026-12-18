import { months, phoneMonths, calendar, stepSize } from './phone'
import type { Play } from './play'
import { clamp } from './spring'
import { count, skies, random, roleColors, best, fifo } from './story'
import { drawShape, figure, tau, type Paint } from './shapes'

const sky = skies.map((s) => parseInt(s.slice(1), 16))
const lamp = [0xffe2a6, 0xffc985, 0xfff1d2, 0xffb596, 0xb4d8ff]
const white = 0xffffff
const jobColors = [0xffe2a6, 0xffb596, 0xfff1d2, 0xffc985, 0xffd0c2, 0xf7a8b8, 0xffe9c7, 0xffbe7a]
const heights = [
  2, 4, 4, 3, 6, 6, 2, 3, 5, 5, 5, 2, 7, 3, 3, 4, 6, 2, 5, 5, 3, 4, 4, 8, 3, 2, 5, 5, 3, 4, 6, 3, 2, 4,
  3, 3, 2,
]
const roofs = heights.flatMap((h, x) => Array.from({ length: h }, (_, y) => [x, y])).slice(0, count)
const blocks = roofs.at(-1)![0] + 1
const light = Array.from(
  { length: count },
  (_, i) => lamp[[0, 0, 0, 1, 1, 2, 2, 3, 4][Math.floor(random(i + 74) * 9)]],
)
const seed = light.map((_, i) => random(i + 143)),
  noise = light.map((_, i) => random(i + 377))
const lerp = (a: number, b: number, f: number) => a + (b - a) * f
export function smooth(f: number) {
  const u = clamp(f)
  return u * u * (3 - 2 * u)
}
export const blend = (a: number, b: number, f: number) =>
  (Math.round(lerp(a >> 16, b >> 16, f)) << 16) |
  (Math.round(lerp((a >> 8) & 255, (b >> 8) & 255, f)) << 8) |
  Math.round(lerp(a & 255, b & 255, f))
export const css = (c: number) => '#' + c.toString(16).padStart(6, '0')

export type Box = { x: number; y: number; u: number; phone?: boolean }
export type Tile = { x: number; y: number; w: number; h: number; c: number; r: number }
export const targets = () =>
  Array.from({ length: count }, () => ({ x: 0, y: 0, w: 1, h: 1, c: 0, r: 0 }))

// All layouts write the same 144 slots. Broken bricks join the bottom row
// and fallen supports stay in the rubble until they rise into the next shape.
export function layout(
  out: Tile[],
  n: number,
  box: Box,
  p: Play,
  t: number,
  width: number,
  height: number,
  still: boolean,
) {
  const { x, y, u } = box
  const put: Paint = (i, dx, dy, w, h, c, r = 0) => {
    const a = out[i]
    a.x = x + dx * u
    a.y = y + dy * u
    a.w = w * u
    a.h = h * u
    a.c = c
    a.r = r % tau
  }
  if (n === 10) {
    drawShape(p.shape, still ? 0 : t / 1000, put)
    return
  }
  if (n === 7) {
    figure(p.pose.depth, put, box.phone)
    return
  }
  const muted = blend(sky[n], white, box.phone && (n === 3 || n === 4) ? 0.25 : 0.15)
  const sources = p.supports.filter(Boolean).length
  const elapsed = (t - p.fullAt) / 1000
  for (let i = 0; i < count; i++) {
    const col = i % 12,
      row = (i / 12) | 0
    if (n === 0) {
      const d = Math.hypot(col - 5.5, row - 5.5)
      const wave = still ? 0 : Math.max(0, 1 - Math.abs(elapsed * 8 - d - 1) / 1.8)
      put(
        i,
        (col - 5.5) * 0.07,
        (row - 5.4) * 0.076,
        0.036 + 0.014 * wave,
        0.05 + 0.012 * wave,
        p.lights[i] ? blend(light[i], white, wave) : 0x0f1740,
      )
    } else if (n === 1) {
      if (box.phone) {
        const pitch = stepSize(width, u)
        const q = pitch / u
        if (i >= months.length) {
          const dot = (i - months.length + 0.5) / (count - months.length)
          put(i, 16 / u + (dot - 0.5) * 12 * q, 3.8 * q, 1.5 / u, 1.5 / u, 0x737e9e)
        } else {
          const { r, cell } = phoneMonths[i],
            group = calendar[cell]
          const height = (0.84 - (group.length - 1) * 0.075) / group.length
          const position = -0.42 + height / 2 + group.indexOf(r) * (height + 0.075)
          const color = p.row < 0 || p.row === r ? roleColors[r] : blend(sky[n], roleColors[r], 0.3)
          put(
            i,
            16 / u + ((cell % 12) - 5.5) * q,
            (Math.floor(cell / 12) - 3 + position) * q,
            0.84 * q,
            height * q,
            color,
          )
        }
      } else if (i >= months.length)
        put(i, (i - months.length + 0.5) / (count - months.length) - 0.5, 0.378, 0.007, 0.007, 0x878ead)
      else {
        const { year, r } = months[i],
          selected = p.row === r
        put(
          i,
          (year - 2020.4) / 6.2 - 0.5,
          -0.288 + r * 0.19,
          0.0106,
          selected ? 0.108 : 0.078,
          p.row < 0 || selected ? roleColors[r] : blend(sky[n], roleColors[r], 0.42),
        )
      }
    } else if (n === 2) {
      const v = clamp(p.weights[i]),
        active = p.head === i
      const s = active ? 0.079 : 0.031 + 0.037 * v
      put(
        i,
        (col - 5.5) * 0.08,
        (row - 5.5) * 0.08,
        s,
        s,
        active ? white : blend(0x424f78, 0xffdb91, clamp(v * 1.52)),
      )
    } else if (n === 3) {
      if (i >= 132) {
        const j = i - 132
        put(i, 0, (j - 5.5) * 0.073 + Math.sign(j - 5.5) * 0.05, 0.022, 0.057, white)
      } else {
        const passed = i < p.approved,
          idx = passed ? i : i - p.approved,
          j = idx % 11
        const through = passed && !still && t - p.sent[i] < 135
        put(
          i,
          through ? 0 : (passed ? 1 : -1) * (0.077 + Math.floor(idx / 11) * 0.036),
          through ? 0 : (j % 2 ? -1 : 1) * Math.ceil(j / 2) * 0.07,
          through ? 0.044 : 0.027,
          through ? 0.044 : 0.027,
          passed ? light[i] : idx ? muted : lamp[0],
        )
      }
    } else if (n === 4) {
      const hit = p.found.has(i),
        done = (col + 0.5) / 12 < p.scan
      const s = hit ? 0.066 : done ? 0.048 : 0.043
      put(
        i,
        (col - 5.5) * 0.08,
        (row - 5.5) * 0.08,
        s,
        s,
        hit ? 0xff806e : done ? 0xffefd4 : muted,
        hit ? 0.18 : 0,
      )
    } else if (n === 5) {
      const g = p.game
      if (i < 132) {
        if (g.cleared.has(i))
          put(
            i,
            ((i % 66) - 32.5) * 0.014,
            0.462 + Math.floor(i / 66) * 0.017,
            0.011,
            0.012,
            blend(lamp[0], 0xf08fb0, row / 10),
          )
        else
          put(
            i,
            (col - 5.5) * 0.083,
            -0.46 + row * 0.04,
            0.073,
            0.03,
            blend(lamp[2], 0xf08fb0, row / 10),
          )
      } else if (box.phone) {
        const { balls, paddle } = p.arcade
        const b = balls[i - 138]
        if (i < 138) put(i, paddle + (i - 134.5) * 0.038, 0.43, 0.036, 0.026, white)
        else if (b) put(i, b.x, b.y, 0.034, 0.034, lamp[0])
        else put(i, paddle + (i - 140.5) * 0.038, 0.43, 0.018, 0.015, 0x988bc0)
      } else if (i < 143) put(i, g.paddle + (i - 137) * 0.019, 0.417, 0.018, 0.023, white)
      else put(i, g.x, g.y, 0.032, 0.032, lamp[0])
    } else if (n === 6) {
      if (i < 44) {
        const a = ((i % 22) - 10.5) * 0.044,
          b = ((i / 22) | 0) * 0.044
        const pivot = (p.supports.indexOf(true) - 1) * 0.33
        const r = sources > 1 ? 0 : pivot === 0 ? 0.14 : pivot > 0 ? -0.34 : 0.34
        if (sources)
          put(
            i,
            pivot + (a - pivot) * Math.cos(r) - b * Math.sin(r),
            -0.2 + (a - pivot) * Math.sin(r) + b * Math.cos(r),
            0.04,
            0.039,
            b ? lamp[0] : lamp[2],
            r,
          )
        else
          put(
            i,
            a + (seed[i] - 0.5) * 0.035,
            0.253 - noise[i] * 0.07,
            0.039,
            0.039,
            0xf3a68a,
            (seed[i] - 0.5) * 2.6,
          )
      } else if (i < 128) {
        const j = i - 44,
          k = Math.floor(j / 28),
          m = j % 28
        if (p.supports[k])
          put(
            i,
            (k - 1) * 0.33 + ((m % 4) - 1.5) * 0.037,
            -0.096 + ((m / 4) | 0) * 0.054,
            0.032,
            0.048,
            0xc5abd2,
          )
        else
          put(
            i,
            (k - 1) * 0.33 + (seed[i] - 0.5) * 0.27,
            0.31 - noise[i] * 0.05,
            0.031,
            0.045,
            0xa27db1,
            (noise[i] - 0.5) * 2.6,
          )
      } else put(i, (i - 135.5) * 0.062, 0.35, 0.056, 0.012, 0xb692bf)
    } else if (n === 8) {
      const j = (i / 18) | 0,
        k = i % 18,
        { lane, start, duration } = (p.packed ? best : fifo).blocks[j]
      const len = (0.96 * duration) / fifo.time
      put(
        i,
        -0.48 + (start / fifo.time) * 0.96 + (((k % 6) + 0.5) / 6) * (len - 0.012) + 0.005,
        -0.17 + lane * 0.3 + (((k / 6) | 0) - 1) * 0.065,
        (len - 0.012) / 6 - 0.003,
        0.057,
        jobColors[j],
      )
    } else if (n === 9) {
      const [c, r] = roofs[i],
        w = width / blocks,
        h = box.u
      put(
        i,
        ((c + 0.5) * w - x) / u,
        (height - (r + 0.5) * h - y) / u,
        (w - Math.min(3, w * 0.18)) / u,
        0.84,
        seed[i] < 0.18 ? 0xffd39b : 0x55233c,
      )
    } else {
      const r = Math.sqrt((i + 0.5) / count) * 0.457,
        a = i * 2.399963 + (still ? 0 : t / 19500)
      const size = 0.029 + 0.02 * (1 - i / count)
      put(
        i,
        Math.cos(a) * r,
        Math.sin(a) * r,
        size,
        size,
        blend(white, 0xff8845, (i / count) ** 0.91),
        a,
      )
    }
  }
}

// Each passage has a different departure order. The path has the same
// endpoints in either direction, including when the visitor reverses.
export function flight(n: number, i: number, f: number) {
  const a = seed[i],
    row = Math.floor(i / 12) / 11,
    col = (i % 12) / 11
  const order =
    n === 0
      ? row * 0.78 + Math.abs(col - 0.5) * 0.28 + a * 0.08
      : n === 1
        ? col
        : n === 2
          ? 1 - col
          : n === 3
            ? row
            : n === 4
              ? 1 - row
              : n === 5
                ? Math.abs(col - 0.5) * 2
                : n === 6
                  ? a
                  : n === 7
                    ? Math.floor(i / 18) / 7
                    : n === 8
                      ? noise[i]
                      : n === 9
                        ? 1 - a
                        : i / 144
  const spread = n === 0 ? 0.48 : n === 10 ? 0.42 : 0.27
  return smooth((f - order * spread) / (1 - spread))
}

export function facade(
  c: CanvasRenderingContext2D,
  b: Box,
  width: number,
  height: number,
  mobile: boolean,
  progress: number,
) {
  const { x, y, u } = b
  const t = smooth(progress / 0.88),
    base = height,
    top = y - 0.53 * u
  c.globalAlpha = 1 - t
  c.fillStyle = '#111a44'
  for (const [cx, w, h] of mobile
    ? [
        [-0.6, 0.3, 0.5],
        [0.6, 0.3, 0.68],
      ]
    : [
        [-0.56, 0.16, 0.2],
        [0.57, 0.22, 0.62],
        [0.83, 0.34, 0.36],
      ]) {
    const Y = y + (0.5 - h) * u
    c.fillRect(x + (cx - w / 2) * u, Y, w * u, base - Y)
  }
  c.fillStyle = '#1c2960'
  c.beginPath()
  c.roundRect(x - 0.48 * u, top, 0.96 * u, base - top, [8, 8, 0, 0])
  c.fill()
  c.fillRect(x + 0.22 * u, top - 0.05 * u, 0.12 * u, 0.06 * u)
  if (mobile) c.fillRect(0, base, width, 2)
  c.fillStyle = whiteColor
  for (let i = 0; i < 56; i++) {
    const sx = seed[i] * width,
      sy = noise[i] * height * (mobile ? 0.13 : 0.26)
    c.globalAlpha = (1 - t) * (0.28 + seed[i] * 0.5)
    if (mobile) {
      if (Math.abs(sx - x) > u * 0.5) c.fillRect(sx, 2 * y - height + 8 + noise[i] * u * 0.25, 1.5, 1.5)
    } else if (sx < x - u * 0.6 || sy < top - u * 0.1) c.fillRect(sx, sy, 1.5, 1.5)
  }
  c.globalAlpha = 1
}
const whiteColor = '#fff'
export function skyAt(n: number, p: number) {
  return blend(sky[n], sky[Math.min(n + 1, 11)], p)
}
export function particles() {
  const tiles = targets().map((t) => ({ ...t, vx: 0, vy: 0 }))
  const starts = targets(),
    ends = targets()
  let fresh = true
  function render(
    c: CanvasRenderingContext2D,
    scale: number,
    k: number,
    progress: number,
    boxes: Box[],
    play: Play,
    time: number,
    dt: number,
    width: number,
    height: number,
    still: boolean,
    pointer: number[],
  ) {
    layout(starts, k, boxes[k], play, time, width, height, still)
    if (progress > 0) layout(ends, k + 1, boxes[k + 1], play, time, width, height, still)
    const unit = boxes[k].u
    const phone = boxes[k].phone
    const reach = Math.min(width * 0.045, 65)
    let moving = false
    for (let i = 0; i < count; i++) {
      const a = starts[i],
        b = progress > 0 ? ends[i] : a,
        t = progress ? flight(k, i, progress) : 0
      const arc = 4 * t * (1 - t)
      const curve = k === 0 ? -0.102 : k === 5 ? 0.052 : k === 8 ? -0.019 : k === 10 ? 0.092 : 0.032
      let x = lerp(a.x, b.x, t),
        y = lerp(a.y, b.y, t)
      if (arc) {
        x += arc * Math.min(width, height) * (seed[i] - 0.5) * (k === 0 ? 0.19 : k === 10 ? 0.16 : 0.052)
        y += arc * Math.min(width, height) * curve * (0.35 + noise[i])
      }
      let w = lerp(a.w, b.w, t),
        h = lerp(a.h, b.h, t),
        angle = a.r + (((b.r - a.r + tau * 2.5) % tau) - Math.PI) * t
      let color = blend(a.c, b.c, t)
      if (k === 0 && arc) {
        color = blend(color, light[i], arc ** 2)
        angle += arc * (noise[i] - 0.5) * 1.25
        w *= 1 + 0.24 * arc
        h *= 1 + 0.24 * arc
      }
      if ((k === 8 || k === 9) && arc) {
        // Keep a broad fan of warm windows as the two lanes become rooftops.
        x += arc * (seed[i] - 0.5) * width * 0.12
        y += arc * (noise[i] - 0.5) * height * 0.12
        color = blend(color, phone && k === 9 ? 0x52213f : 0xffe5ad, arc * 0.72)
      }
      if (k === 10 && arc) {
        color = blend(color, 0xfff6c9, Math.min(1, arc * 1.25))
        w *= 1 + 0.46 * arc
        h *= 1 + 0.46 * arc
        const radius = Math.min(width, height) * 0.075 * arc
        x += Math.cos((i * tau) / 12 + t * 3) * radius
        y += Math.sin((i * tau) / 12 + t * 3) * radius
      }
      if (phone && arc) {
        // The phone stage is wide and shallow. Spend more of the arc sideways.
        x += arc * Math.sin(i * 2.4 + t * 2) * width * (k < 2 ? 0.022 : 0.045)
        if (k < 2) {
          w *= 1 - 0.32 * arc
          h *= 1 - 0.32 * arc
        }
        if (k === 3) color = blend(color, light[i], arc * 0.43)
        const nav = 2 * boxes[k].y - height
        y = Math.min(height - h / 2, Math.max(nav + h / 2, y))
      }
      const s = tiles[i]
      const direct =
        still || fresh || (k === 5 && i >= 132 && !progress && Math.abs(s.y - y) < unit * 0.08)
      const omega =
        phone && progress
          ? 48 + noise[i] * 16
          : k === 8 || k === 9
            ? 96
            : progress
              ? 56 + noise[i] * 14
              : k === 3
                ? 26
                : k === 6
                  ? 19 + seed[i] * 11
                  : k === 7
                    ? 46
                    : 29
      const decay = direct ? 0 : Math.exp(-dt * omega)
      const dx = s.x - x,
        dy = s.y - y
      const ax = s.vx + omega * dx,
        ay = s.vy + omega * dy
      s.x = x + (dx + ax * dt) * decay
      s.y = y + (dy + ay * dt) * decay
      s.vx = (s.vx - omega * ax * dt) * decay
      s.vy = (s.vy - omega * ay * dt) * decay
      const ease = direct ? 1 : 1 - Math.exp(-dt * 24)
      s.w = lerp(s.w, w, ease)
      s.h = lerp(s.h, h, ease)
      const spin = ((angle - s.r + tau * 2.5) % tau) - Math.PI
      s.r = (s.r + spin * ease) % tau
      s.c = color
      if (
        Math.abs(dx) + Math.abs(dy) + Math.abs(s.w - w) + Math.abs(s.h - h) + Math.abs(spin) * 20 >
        0.16
      )
        moving = true
      let X = s.x,
        Y = s.y
      if (pointer[0] > -1 && !still && !progress) {
        const vx = X - pointer[0],
          vy = Y - pointer[1],
          d = vx * vx + vy * vy
        if (d < reach * reach * 4) {
          const g = Math.exp(-d / (reach * reach * 0.55))
          X += vx * g * 0.42
          Y += vy * g * 0.42
          w = s.w * (1 + g * 0.36)
          h = s.h * (1 + g * 0.36)
        } else {
          w = s.w
          h = s.h
        }
      } else {
        w = s.w
        h = s.h
      }
      if (Math.abs(s.r) > 0.002) {
        const cos = Math.cos(s.r) * scale,
          sin = Math.sin(s.r) * scale
        c.setTransform(cos, sin, -sin, cos, X * scale, Y * scale)
      } else c.setTransform(scale, 0, 0, scale, X * scale, Y * scale)
      c.fillStyle = css(color)
      if (Math.min(w, h) < 4) c.fillRect(-w / 2, -h / 2, w, h)
      else {
        c.beginPath()
        c.roundRect(-w / 2, -h / 2, w, h, Math.min(5, w * 0.22, h * 0.22))
        c.fill()
      }
    }
    fresh = false
    return moving
  }
  return { render, tiles }
}
