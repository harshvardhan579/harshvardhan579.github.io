import { loop, Spring, clamp } from './spring'
import { rgb, tone } from './heat'
import data from './attention.json'

let cache: Promise<Float32Array> | undefined
export function weights() {
  return (cache ??= fetch('/attention.f32?v=' + data.sha256.slice(0, 8)).then(async (r) => {
    if (!r.ok) throw Error('Attention weights unavailable')
    const matrix = new Float32Array(await r.arrayBuffer())
    if (matrix.length !== 144 * 24 * 24) throw Error('Incomplete weights')
    return matrix
  }))
}

function axis(n: number, length: number, f: number, strength: number) {
  const sizes = Array.from(
    { length: n },
    (_, i) => 1 + 1.9 * strength * Math.exp(-((i + 0.5 - f) ** 2) / 2.2),
  )
  // Keep the point under the finger fixed. Apportion the space on
  // either side separately so the lens cannot slide off its selection.
  const total = sizes.reduce((a, b) => a + b)
  const split = Math.floor(f)
  const focus = sizes.slice(0, split).reduce((a, b) => a + b, 0) + (f - split) * sizes[split]
  const left = (f / n) * length
  let pos = 0
  const edges = [0]
  for (const size of sizes) {
    pos += size
    edges.push(
      Math.round(
        pos <= focus ? (left * pos) / focus : left + ((length - left) * (pos - focus)) / (total - focus),
      ),
    )
  }
  return edges
}

// The only interpolation is spatial. Each attention cell retains its own value.
export function mosaic(canvas: HTMLCanvasElement, values: Float32Array, choose: (i: number) => void) {
  const c = canvas.getContext('2d')!
  const atlas = document.createElement('canvas')
  atlas.width = atlas.height = 288
  const source = atlas.getContext('2d')!
  const scheme = matchMedia('(prefers-color-scheme:dark)')
  const calm = matchMedia('(prefers-reduced-motion:reduce)')
  function prepare() {
    const image = source.createImageData(288, 288)
    const lut = Array.from({ length: 1025 }, (_, i) => [...rgb(i / 1024, scheme.matches), 255])
    values.forEach((v, i) => {
      const h = Math.floor(i / 576)
      const p = (Math.floor(h / 12) * 24 + (Math.floor(i / 24) % 24)) * 288 + (h % 12) * 24 + (i % 24)
      image.data.set(lut[Math.round(Math.sqrt(v) * 1024)], 4 * p)
    })
    source.putImageData(image, 0, 0)
  }
  let cols = 12,
    selected = data.head,
    visible = true
  const x = new Spring(),
    y = new Spring(),
    depth = new Spring()
  function draw(dt: number) {
    const a = x.step(dt, 60),
      b = y.step(dt, 60),
      z = depth.step(dt, 31)
    const w = canvas.width,
      h = canvas.height
    const X = axis(cols, w, x.value, depth.value),
      Y = axis(144 / cols, h, y.value, depth.value)
    c.imageSmoothingEnabled = false
    c.clearRect(0, 0, w, h)
    for (let i = 0; i < 144; i++) {
      const j = i % cols,
        k = Math.floor(i / cols),
        dx = X[j] + 1,
        dy = Y[k] + 1
      const dw = X[j + 1] - dx - 1,
        dh = Y[k + 1] - dy - 1
      c.drawImage(atlas, (i % 12) * 24, Math.floor(i / 12) * 24, 24, 24, dx, dy, dw, dh)
      if (i === selected) {
        c.lineWidth = 2
        c.strokeStyle = scheme.matches ? '#eef5f1' : '#16131d'
        c.strokeRect(dx + 1, dy + 1, dw - 2, dh - 2)
      }
    }
    return a || b || z
  }
  const animation = loop(draw)
  function target(px: number, py: number, d: number, snap = false) {
    x.target = px
    y.target = py
    depth.target = calm.matches ? 0 : d
    if (snap || calm.matches) {
      x.jump(px)
      y.jump(py)
      depth.jump(depth.target)
      draw(0)
    } else if (visible) animation.start()
  }
  function rest(snap = false) {
    target((selected % cols) + 0.5, Math.floor(selected / cols) + 0.5, 0.55, snap)
  }
  function resize() {
    const factor = Math.max(2, window.devicePixelRatio)
    canvas.width = Math.round(canvas.clientWidth * factor)
    canvas.height = Math.round(canvas.clientHeight * factor)
    cols = canvas.width / canvas.height > 1.4 ? 18 : 12
    rest(true)
  }
  const controller = new AbortController()
  const opts = { signal: controller.signal }
  function select(i: number) {
    if (i === selected) return
    selected = i
    tone(590 * 2 ** (i / 98))
    choose(i)
  }
  function point(e: PointerEvent) {
    if (!e.isPrimary) return
    const r = canvas.getBoundingClientRect()
    const u = Math.min(0.99999, clamp((e.clientX - r.x) / r.width)) * cols
    const v = (Math.min(0.99999, clamp((e.clientY - r.y) / r.height)) * 144) / cols
    select(Math.floor(v) * cols + Math.floor(u))
    target(u, v, 1)
  }
  canvas.addEventListener('pointerdown', point, opts)
  canvas.addEventListener('pointermove', point, opts)
  for (const name of ['pointerleave', 'pointercancel', 'pointerup'])
    canvas.addEventListener(name, () => rest(), opts)
  canvas.addEventListener(
    'keydown',
    (e) => {
      const step: Record<string, number> = {
        ArrowRight: 1,
        ArrowLeft: -1,
        ArrowUp: -cols,
        ArrowDown: cols,
        PageUp: -12,
        PageDown: 12,
        Home: -144,
        End: 144,
      }
      if (!(e.key in step)) return
      e.preventDefault()
      select(Math.max(0, Math.min(143, selected + step[e.key])))
      target((selected % cols) + 0.5, Math.floor(selected / cols) + 0.5, 1)
    },
    opts,
  )
  canvas.addEventListener('blur', () => rest(), opts)
  scheme.addEventListener(
    'change',
    () => {
      prepare()
      draw(0)
    },
    opts,
  )
  calm.addEventListener('change', () => rest(true), opts)
  const observer = new ResizeObserver(resize)
  const visibility = new IntersectionObserver(([entry]) => {
    visible = entry.isIntersecting
    if (!visible) {
      animation.stop()
      rest(true)
    }
  })
  prepare()
  resize()
  observer.observe(canvas)
  visibility.observe(canvas)
  canvas.dataset.ready = ''
  return () => {
    controller.abort()
    observer.disconnect()
    visibility.disconnect()
    animation.stop()
  }
}
