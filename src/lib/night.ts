import { clamp, loop, reduced, Spring } from './spring'
import { Play, advance, newGame } from './play'
import { particles, facade, skyAt, smooth, css, type Box } from './windows'
import { best, fifo, ids, timeAt, plural, caption, prompts, recap, count, words } from './story'
import { figure } from './shapes'
import { Sound } from './sound'
import attention from './attention.json'

export const session = () => ({
  play: new Play(),
  windows: particles(),
  audio: new Sound(),
  loaded: false,
  finale: false,
  departed: false,
})
type Session = ReturnType<typeof session>
type Scene = {
  n: number
  section: HTMLElement
  frame: HTMLElement
  copy: HTMLElement
  art: HTMLElement
  hit: HTMLElement | null
  labels: HTMLElement
  stamp: HTMLElement | null
  button: HTMLElement | null
  top: number
  box: Box
  edge: number
}
const setText = (el: HTMLElement | null, text: string) => {
  if (el && el.textContent !== text) el.textContent = text
}
const pct = (v: number) => v * 100 + '%'

type Origin = { copy: DOMRect; drawing: DOMRect }

export function mount(root: HTMLElement, state: Session, view: string, origin?: Origin) {
  const { play: p, audio, windows } = state
  const abort = new AbortController()
  const opts = { signal: abort.signal }
  const one = <T extends HTMLElement = HTMLElement>(selector: string) => root.querySelector<T>(selector)!
  const canvas = one<HTMLCanvasElement>('canvas')
  const context = canvas.getContext('2d', { alpha: false })!
  const home = view === 'home',
    detail = !home && view !== 'work'
  const toggle = one('button.sound'),
    clock = one('time')
  const scenes: Scene[] = [...root.querySelectorAll<HTMLElement>('.scene')].map((section) => ({
    n: Number(section.dataset.scene),
    section,
    frame: section.querySelector('.frame')!,
    copy: section.querySelector('.copy')!,
    art: section.querySelector('.drawing')!,
    hit: section.querySelector('.hit'),
    labels: section.querySelector('.visual-labels')!,
    button: section.querySelector('button.action'),
    stamp: section.querySelector('.prompt'),
    top: 0,
    edge: 0,
    box: { x: 0, y: 0, u: 1 },
  }))
  const byId = (n: number) => scenes.find((s) => s.n === n)
  const boxes: Box[] = ids.map(() => ({ x: 0, y: 0, u: 1 }))
  const wordButtons = [...root.querySelectorAll<HTMLElement>('[data-word]')]
  const shapes = [...root.querySelectorAll<HTMLElement>('[data-shape]')]
  const rows = [...root.querySelectorAll<HTMLElement>('[data-row]')]
  const barLabels = [...root.querySelectorAll<HTMLElement>('.bar-label')]
  const pointer = [-1, -1]
  const calm = matchMedia('(prefers-reduced-motion:reduce)')
  let still = reduced(),
    mobile = false,
    W = 0,
    H = 0,
    scale = 1,
    focus = home ? 0 : ids.indexOf(view)
  let autoTime = 0,
    dragging = false,
    hipStart = 0,
    hipDepth = 0
  let lastIndex = -1,
    lastScene = -1,
    lastX = 0,
    lastY = 0
  let before = -1,
    awake = true,
    settling = true
  const icon = one('.hi'),
    angle = one('.angle strong'),
    finish = one('.finish')
  function syncSound() {
    setText(toggle, audio.enabled ? 'Sound is on' : 'Sound is off')
    toggle.ariaPressed = String(audio.enabled)
  }
  syncSound()
  toggle.addEventListener(
    'click',
    () => {
      audio.toggle()
      syncSound()
    },
    opts,
  )
  if (!scenes.length) {
    root.dataset.ready = ''
    clock.hidden = true
    return () => {
      clock.hidden = false
      abort.abort()
    }
  }
  function message(n: number, text: string) {
    const scene = byId(n)
    if (scene) setText(scene.stamp, text)
  }
  function value(n: number, v: number) {
    byId(n)?.hit?.setAttribute('aria-valuenow', String(Math.round(v)))
  }
  function wordsChanged() {
    if (!home) return
    const row = p.rowOf(p.head)
    message(2, caption(p.head, p.word, row))
    value(2, p.head + 1)
    wordButtons.forEach((b, j) => {
      b.tabIndex = j === p.word ? 0 : -1
      b.ariaPressed = String(j === p.word)
      const a = Math.sqrt(row[j])
      b.style.backgroundColor =
        j !== p.word && a > 0.22 ? 'rgb(255 201 133 / ' + Math.min(1, a * 1.17) + ')' : ''
      b.style.color = j !== p.word && a > 0.5 ? '#1a1030' : ''
    })
  }
  function lightMessage(back = false) {
    const n = p.lights.filter(Boolean).length
    message(
      0,
      back
        ? n === count
          ? 'Welcome back. Every light is still on.'
          : 'Welcome back. You left ' + plural(n, 'light') + ' on.'
        : n === count
          ? 'Full house. Tap to start over.'
          : n
            ? n + ' of 144 on.'
            : 'Lights out. Start again?',
    )
  }
  if (home) {
    if (!state.loaded) {
      try {
        const saved = localStorage.getItem('lights')
        if (saved && /^[01]{144}$/.test(saved)) {
          p.lights = p.lights.map((_, i) => saved[i] === '1')
          lightMessage(true)
        }
      } catch {}
      state.loaded = true
    } else if (p.did.lit) lightMessage()
    if (!p.matrix)
      void fetch('/attention.f32?v=' + attention.sha256.slice(0, 10), opts)
        .then((response) => response.arrayBuffer())
        .then((data) => {
          if (abort.signal.aborted) return
          const raw = new Float32Array(data)
          if (raw.length !== words.length ** 2 * count) throw Error('Incomplete attention')
          p.matrix = raw
          p.choose(p.word)
          wordsChanged()
          wake()
        })
        .catch(() => {
          if (!abort.signal.aborted) message(2, 'The attention data is unavailable.')
        })
    wordsChanged()
  }
  function describe(n: number) {
    const scene = byId(n)
    if (!scene) return
    let text = prompts[n]
    if (n === 3) {
      if (p.approved) text = p.approved + ' let through, ' + (132 - p.approved) + ' still waiting.'
      setText(scene.button, p.approved === 132 ? 'Start again' : 'Let one through')
    }
    if (n === 4) {
      if (p.found.size)
        text =
          p.found.size === 7
            ? 'All 7 caught. Clean draft.'
            : p.found.size + ' of 7 made-up numbers caught.'
      value(n, p.scan * 100)
      scene.labels.style.setProperty('--sweep', pct(0.02 + p.scan * 0.96))
    }
    if (n === 5) {
      if (p.game.cleared.size === 132) text = 'All 132 down. Tap to play again.'
      else if (p.did.bricks) text = plural(p.did.bricks, 'window') + ' out.'
    }
    if (n === 6) {
      const k = p.supports.filter(Boolean).length
      text = [
        'Not enough evidence.',
        'One source left. Shaky.',
        'Two sources. Still standing.',
        prompts[6],
      ][k]
      setText(scene.button, k ? 'Knock one out' : 'Put them back')
    }
    if (n === 7) {
      if (p.pose.down) text = 'Now stand back up.'
      else if (p.pose.reps)
        text =
          plural(p.pose.reps, 'rep') +
          '. ' +
          ['Good depth.', 'Nice. One more?', 'You could do this all day.'][Math.min(p.pose.reps - 1, 2)]
    }
    if (n === 8) {
      if (p.packed) text = 'The best of all 256 ways. Done in ' + best.time + ' steps.'
      setText(scene.button, p.packed ? 'Mix them up again' : 'Pack them better')
      setText(finish, String(p.packed ? best.time : fifo.time))
      scene.labels.style.setProperty(
        '--finish',
        pct(0.02 + 0.96 * (p.packed ? best.time / fifo.time : 1)),
      )
    }
    if (n === 11) text = recap(p.did)
    message(n, text)
  }
  for (const s of scenes) if (s.n >= 3) describe(s.n)

  function sizes() {
    mobile = matchMedia('(max-width:819px) and (orientation:portrait)').matches
    still = calm.matches
    W = document.documentElement.clientWidth
    H = home ? document.documentElement.clientHeight : scenes[0].frame.offsetHeight
    scale = Math.min(devicePixelRatio || 1, 2)
    if (canvas.width !== Math.round(W * scale)) canvas.width = Math.round(W * scale)
    if (canvas.height !== Math.round(H * scale)) canvas.height = Math.round(H * scale)
    const nav = one('.topbar').offsetHeight
    const bounds = scenes.map((s) => [
      s.section.offsetTop,
      s.copy.offsetHeight,
      s.frame.clientHeight,
      s.copy.offsetTop,
    ])
    scenes.forEach((s, i) => {
      const [top, ch, h] = bounds[i]
      s.top = top
      const avail = h - ch - nav
      let u = mobile
        ? Math.min(W * 0.84, h * (h < 700 ? 0.36 : 0.39), Math.max(78, (avail - 44) / 1.16))
        : Math.min(W * 0.44, h * 0.7)
      if (s.n === 10 && mobile) u = Math.min(u, W * 0.59)
      if (s.n === 1 && mobile) u = Math.min(W * 0.84, Math.max(120, (avail - 40) / 0.87))
      const b =
        (s.box =
        boxes[s.n] =
          {
            x: mobile ? W / 2 : W * 0.715,
            y: mobile
              ? nav + u * (s.n === 1 ? 0.41 : 0.57) + (s.n === 0 ? 10 : s.n === 1 ? 10 : 3)
              : h * 0.53,
            u: s.n === 9 ? Math.max(3, Math.min((h - ch - nav - 24) / 8, mobile ? 13 : 19)) : u,
          })
      if (mobile && s.n !== 9) {
        const bottom = b.y + u * (s.n === 1 ? 0.46 : 0.54)
        s.copy.style.setProperty('--below', Math.max(10, (h - ch - bottom) * 0.48) + 'px')
      } else s.copy.style.removeProperty('--below')
      s.art.style.width = s.art.style.height = u + 'px'
      s.art.style.left = b.x - u / 2 + 'px'
      s.art.style.top = b.y - u / 2 + 'px'
    })
    for (const s of scenes) {
      const b = s.copy.getBoundingClientRect()
      s.edge = s.n === 9 ? s.copy.offsetTop + b.height : mobile ? s.copy.offsetTop : b.right
    }
    settling = true
    if (icon) measureName()
    wake()
  }

  const letters = [...root.querySelectorAll<HTMLElement>('.hi span span')].map((el) => ({
    el,
    x: 0,
    f: 0,
  }))
  let nameX = -1
  function measureName() {
    for (const l of letters) {
      const r = l.el.getBoundingClientRect()
      l.x = r.x + r.width / 2
    }
  }
  function greeting(dt: number) {
    let busy = false
    for (const l of letters) {
      const target = still || nameX < 0 ? 0 : Math.exp(-((nameX - l.x) ** 2) / (mobile ? 1500 : 4700))
      if (Math.abs(target - l.f) < 0.002 && l.f === target) continue
      l.f += (target - l.f) * (1 - Math.exp(-dt * 19))
      if (Math.abs(l.f - target) < 0.002) l.f = target
      else busy = true
      l.el.style.fontWeight = String(Math.round(650 + l.f * 230))
      l.el.style.fontStretch = 108 + l.f * 17 + '%'
    }
    return busy
  }
  function place() {
    if (!home) return scenes[0].n
    const y = Math.max(0, scrollY)
    let k = 0
    while (k < 11 && y >= scenes[k + 1].top) k++
    return k === 11 ? 11 : k + clamp((y - scenes[k].top) / (scenes[k + 1].top - scenes[k].top))
  }
  function updateText(f: number, k: number) {
    for (const s of scenes) {
      const d = f - s.n,
        a = Math.abs(d)
      // A fast reversal can leave the skyline travelling through the text column.
      // Reveal each block only when the last trailing window clears it.
      let fade = still ? Number(s.n === k) : 1 - smooth((a - 0.25) / 0.25)
      if (!still && fade > 0 && home) {
        let gap = Infinity
        for (const w of windows.tiles) {
          const edge =
            s.n === 9
              ? w.y - w.h / 2 - s.edge
              : mobile
                ? s.edge - (w.y + w.h / 2)
                : w.x - w.w / 2 - s.edge
          gap = Math.min(gap, edge)
        }
        fade *= smooth(gap / 14)
      }
      if (!fade && s.frame.style.opacity === '0' && !s.frame.hasAttribute('data-active')) continue
      const shown = fade > 0.005
      s.frame.style.opacity = String(fade)
      s.frame.toggleAttribute('data-active', s.n === k && fade > 0.1)
      if (shown) {
        s.copy.style.transform = still ? '' : 'translateY(' + -d * (mobile ? 10 : 36) + 'px)'
        s.labels.style.opacity = String(still ? 1 : 1 - smooth((a - 0.16) / 0.13))
      }
    }
    root.classList.toggle('day', f > 8.52)
    const label = timeAt(f)
    setText(clock, label)
  }
  function progressAt(k: number, q: number) {
    if (k === 8 || k === 9) return smooth((q - 0.35) / 0.3)
    if (k === 0) return smooth((q - 0.17) / 0.66)
    if (k === 10) return smooth((q - 0.15) / 0.77)
    return smooth((q - 0.19) / 0.62)
  }
  // Keep the heading, notes and diagram labels on the same spring as the windows.
  // The new document positions are already measured, so this never moves scrollY.
  let handoff: ((dt: number) => boolean) | undefined
  function carry(scene: Scene, from: Origin) {
    const copy = scene.copy.getBoundingClientRect()
    const art = scene.art.getBoundingClientRect()
    const notes = one('.story-notes')
    const spring = new Spring(1)
    spring.target = 0
    return (dt: number) => {
      if (still) spring.jump(0)
      const active = spring.step(dt, scene.n === 3 ? 26 : scene.n === 7 ? 46 : 29)
      const t = spring.value
      const shift = active ? '0 ' + (from.copy.top - copy.top) * t + 'px' : ''
      scene.copy.style.translate = shift
      if (notes) notes.style.translate = shift
      const dy = from.drawing.top - art.top + (from.drawing.height - art.height) * 0.5
      const zoom = 1 + (from.drawing.width / art.width - 1) * t
      scene.art.style.transform = active ? 'translateY(' + dy * t + 'px) scale(' + zoom + ')' : ''
      return active
    }
  }
  function frame(dt: number) {
    if (!awake || document.hidden) return false
    const time = performance.now()
    dt = Math.min(0.045, dt)
    const f = place()
    focus = Math.round(f)
    if (f !== before) {
      settling = true

      if (home && f > 0.27 && !state.departed) {
        state.departed = true
        audio.phrase([0, 3, 5, 7, 10], 0.11, 1.2)
      }
      if (home && f > 10.56 && !state.finale) {
        state.finale = true
        audio.phrase([0, 2, 4, 7, 9, 12], 0.15, 1.65)
      }
      if (focus !== lastScene) {
        if (focus === 11) describe(11)
        pointer[0] = -1
        lastScene = focus
        lastIndex = -1
        root.dataset.current = String(focus)
      }
      before = f
    }
    const k = still ? focus : Math.floor(f),
      q = still ? 0 : f - k
    const flight = progressAt(k, q)
    const rest = Math.abs(f - focus) < 0.25
    let running = greeting(dt)
    if (handoff) {
      if (handoff(dt)) running = true
      else handoff = undefined
    }
    if (!still && rest && focus === 11) running = true
    if (!still && rest && focus === 0 && time - p.fullAt < 1500) running = true
    if (focus === 5 && rest && p.game.cleared.size < 132 && (p.game.playing || !still)) {
      const old = p.game.cleared.size
      if (advance(p.game, dt) && p.game.playing) audio.note(0)
      if (p.game.cleared.size === 132) describe(5)
      if (p.game.cleared.size > old && p.game.playing) {
        p.did.bricks += p.game.cleared.size - old
        audio.note(4 + (old % 9))
        describe(5)
      }
      running = true
    }
    if (focus === 7) {
      if (!p.movedHip && !still && rest) {
        p.pose.depth = 0.44 * (1 - Math.cos(autoTime))
        autoTime += dt * 1.6
        running = true
      }
      const { angle: deg, x, y } = figure(p.pose.depth, () => {})
      const hip = byId(7)!.hit!
      hip.style.left = pct(0.5 + x)
      hip.style.top = pct(0.5 + y)
      setText(angle, deg + '°')
      value(7, 100 * p.pose.depth)
    }
    if (focus === 10 && rest && !still) {
      running = running || [0, 1, 2, 5].includes(p.shape)
    }
    const c = context
    c.setTransform(scale, 0, 0, scale, 0, 0)
    c.fillStyle = css(skyAt(k, q))
    c.fillRect(0, 0, W, H)
    if (k === 0 && flight < 1) facade(c, boxes[0], W, H, mobile, flight)
    const moving = windows.render(c, scale, k, flight, boxes, p, time, dt, W, H, still, pointer)
    if (settling || moving || still) updateText(f, focus)
    settling = moving
    if (focus === 0 && byId(0)?.hit?.matches(':focus-visible')) {
      const a = windows.tiles[p.cursor]
      c.setTransform(scale, 0, 0, scale, 0, 0)
      c.strokeStyle = '#fff'
      c.lineWidth = 2
      c.strokeRect(a.x - a.w / 2 - 3, a.y - a.h / 2 - 3, a.w + 6, a.h + 6)
    }
    return running || (!still && moving)
  }
  const motion = loop(frame)
  function wake() {
    if (awake) motion.start()
  }
  function shape(i: number, user = true) {
    p.chosen = user
    if (i !== p.shape && user) audio.note(i * 2, 0.08, 0.86)
    p.shape = i
    shapes.forEach((s, j) => (s.ariaPressed = String(i === j)))
    wake()
  }
  if (home) shape(p.shape, p.chosen)
  function save() {
    try {
      localStorage.setItem('lights', p.lights.map(Number).join(''))
    } catch {}
  }
  function light(i: number) {
    if (!p.light(i, performance.now())) return
    audio.note(11 - Math.floor(i / 12) + (i % 3))
    if (p.lights.every(Boolean)) audio.phrase([0, 2, 4, 5, 7, 9, 10, 12], 0.098, 1.13)
    lightMessage()
    save()
    wake()
  }
  function choose(i: number) {
    if (i === p.word || !p.matrix) return
    p.choose(i)
    p.head = attention.head
    audio.note(i % 10)
    wordsChanged()
    wake()
  }
  function select(i: number) {
    if (i === p.head || !p.matrix || i < 0 || i >= count) return
    p.head = i
    audio.note(Math.floor(i / 12) + (i % 3))
    wordsChanged()
    wake()
  }
  function action(n: number, index?: number) {
    if (n === 3) {
      p.approve(performance.now())
      audio.note(2 + (p.approved % 8), 0.075)
    }
    if (n === 6) {
      p.knock(index)
      audio.note(p.supports.filter(Boolean).length * 2, 0.085, 0.86)
    }
    if (n === 8) {
      p.packed = !p.packed
      audio.phrase(p.packed ? [2, 4, 6, 9] : [6, 3, 1])
    }
    describe(n)
    wake()
  }
  function sweep(x: number) {
    const old = p.found.size
    p.sweep(x)
    if (old !== p.found.size) audio.note(10 - p.found.size, 0.075, 0.6)
    describe(4)
    wake()
  }
  function paddle(x: number) {
    if (p.game.cleared.size === 132) return
    p.game.playing = true
    p.game.aim = Math.min(0.39, Math.max(-0.39, x))
    value(5, (p.game.aim / 0.78 + 0.5) * 100)
    wake()
  }
  function bend(value: number) {
    const old = p.pose
    p.bend(value)
    if (p.pose.down !== old.down) audio.note(old.down ? 10 : 1, 0.08, 0.58)
    describe(7)
    wake()
  }
  function point(e: PointerEvent) {
    if (!e.isPrimary) return
    if (dragging) {
      bend(hipDepth + (e.clientY - hipStart) / boxes[7].u / 0.23)
      return
    }
    const el = e.target as HTMLElement
    nameX = el.closest('.hi') ? e.clientX : -1
    const word = el.closest<HTMLElement>('[data-word]')
    if (word) choose(Number(word.dataset.word))
    const down = e.type === 'pointerdown'
    const cur = place()
    const n = Math.round(cur)
    const b = boxes[n],
      x = e.clientX,
      y = e.clientY + (detail ? scrollY : 0)
    const X = (x - b.x) / b.u,
      Y = (y - b.y) / b.u
    wake()
    if (
      Math.abs(n - cur) > 0.32 ||
      Math.abs(X) > 0.54 ||
      Math.abs(Y) > 0.56 ||
      el.closest('a,button,.copy,.topbar')
    ) {
      pointer[0] = -1
      lastIndex = -1
      return
    }
    if ([0, 1, 2, 3, 6, 8, 10, 11].includes(n)) {
      pointer[0] = x
      pointer[1] = y
    }
    if (n === 0) {
      if (down && p.lights.every(Boolean) && performance.now() - p.fullAt > 1450) {
        p.lights.fill(false)
        save()
        lightMessage()
        return
      }
      const steps =
        lastIndex < 0 || down ? 1 : Math.max(1, Math.ceil(Math.hypot(X - lastX, Y - lastY) * 20))
      for (let i = 1; i <= steps; i++) {
        const col = Math.round((lastX + ((X - lastX) * i) / steps) / 0.07 + 5.5)
        const row = Math.round((lastY + ((Y - lastY) * i) / steps) / 0.076 + 5.4)
        if (col >= 0 && col < 12 && row >= 0 && row < 12) light(row * 12 + col)
      }
      lastX = X
      lastY = Y
      lastIndex = 1
    }
    if (n === 2) {
      const c = Math.floor(X / 0.08 + 6),
        r = Math.floor(Y / 0.08 + 6)
      if (c >= 0 && c < 12 && r >= 0 && r < 12) select(r * 12 + c)
    }
    if (n === 4) sweep(X / 0.96 + 0.5)
    if (n === 5) {
      if (down && p.game.cleared.size === 132) {
        p.game = newGame()
        describe(5)
      }
      paddle(X)
    }
    if (n === 6 && down && Y > -0.25 && Y < 0.4)
      action(6, Math.min(2, Math.max(0, Math.round(X / 0.33) + 1)))
  }
  function release() {
    dragging = false
    lastIndex = -1
    pointer[0] = -1
    nameX = -1
    wake()
  }
  for (const s of scenes) {
    s.button?.addEventListener('click', () => action(s.n), opts)
    s.hit?.addEventListener(
      'keydown',
      (e) => {
        const key = e.key,
          step: Record<string, number> = {
            ArrowRight: 1,
            ArrowLeft: -1,
            ArrowUp: -12,
            ArrowDown: 12,
            Home: -144,
            End: 144,
          }
        if (!(key in step) && key !== ' ' && key !== 'Enter') return
        e.preventDefault()
        const dx = step[key] ?? 0
        if (s.n === 0) {
          if (!dx && p.lights.every(Boolean)) {
            p.lights.fill(false)
            lightMessage()
            save()
          } else {
            p.cursor = Math.max(0, Math.min(143, p.cursor + dx))
            value(0, p.cursor + 1)
            light(p.cursor)
          }
        }
        if (s.n === 2) select(Math.min(143, Math.max(0, p.head + dx)))
        if (s.n === 4) sweep(p.scan + (dx || 1) / 12)
        if (s.n === 5) {
          if (p.game.cleared.size === 132) p.game = newGame()
          paddle(p.game.aim + dx * 0.057)
        }
        if (s.n === 7)
          bend(dx ? p.pose.depth + (Math.abs(dx) === 12 ? dx / 60 : dx * 0.2) : p.pose.down ? 0 : 1)
        wake()
      },
      opts,
    )
    if (s.n === 7)
      s.hit?.addEventListener(
        'pointerdown',
        (e) => {
          if (!e.isPrimary) return
          s.hit!.setPointerCapture(e.pointerId)
          dragging = true
          hipStart = e.clientY
          hipDepth = p.pose.depth
          p.movedHip = true
        },
        opts,
      )
  }
  wordButtons.forEach((b, i) => {
    b.addEventListener('click', () => choose(i), opts)
    b.addEventListener(
      'keydown',
      (e) => {
        const deltas: Record<string, number> = {
          ArrowLeft: -1,
          ArrowRight: 1,
          ArrowUp: -1,
          ArrowDown: 1,
          End: 20,
          Home: -20,
        }
        if (!(e.key in deltas)) return
        e.preventDefault()
        const j = Math.min(words.length - 1, Math.max(0, i + deltas[e.key]))
        choose(j)
        wordButtons[j].focus({ preventScroll: true })
      },
      opts,
    )
  })
  function highlight(i: number) {
    if (p.row === i) return
    p.row = i
    if (i !== -1) audio.note(4 + 2 * i)
    rows.forEach((r, j) => {
      r.ariaPressed = String(i === j)
      r.classList.toggle('quiet', i >= 0 && i !== j)
      barLabels[j].classList.toggle('quiet', i >= 0 && i !== j)
    })
    wake()
  }
  rows.forEach((r, i) => {
    for (const name of ['focus', 'pointerenter', 'click'])
      r.addEventListener(name, () => highlight(i), opts)
    r.addEventListener(
      'pointerleave',
      (e) => {
        if (e.pointerType === 'mouse') highlight(-1)
      },
      opts,
    )
    r.addEventListener('blur', () => highlight(-1), opts)
  })
  shapes.forEach((b, i) => {
    for (const event of ['pointerenter', 'click', 'focus'])
      b.addEventListener(event, () => shape(i), opts)
  })
  const skills = one('.skills')
  let note = 0
  if (skills) {
    const names = [...skills.querySelectorAll('span')]
    names[0].tabIndex = 0
    skills.addEventListener(
      'keydown',
      (e) => {
        const delta: Record<string, number> = { ArrowLeft: -1, ArrowRight: 1, ArrowDown: 1, ArrowUp: -1 }
        if (!(e.key in delta)) return
        e.preventDefault()
        const current = e.target as HTMLSpanElement
        const next = names[(names.indexOf(current) + delta[e.key] + names.length) % names.length]
        current.tabIndex = -1
        next.tabIndex = 0
        next.focus({ preventScroll: true })
      },
      opts,
    )
    for (const type of ['pointerover', 'focusin'])
      skills.addEventListener(
        type,
        (e) => {
          if ((e.target as HTMLElement).tagName === 'SPAN') audio.note(4 + ((note++ * 3) % 10), 0.04)
        },
        opts,
      )
  }
  root.addEventListener(
    'focusin',
    (e) => {
      const target = (e.target as HTMLElement).closest<HTMLElement>('.scene')
      if (target && home && Math.abs(place() - Number(target.dataset.scene)) > 0.23)
        target.scrollIntoView()
      wake()
    },
    opts,
  )
  window.addEventListener('pointerdown', point, { ...opts, passive: true })
  window.addEventListener('pointermove', point, { ...opts, passive: true })
  window.addEventListener('pointerup', release, opts)
  window.addEventListener('pointercancel', release, opts)
  window.addEventListener('blur', release, opts)
  window.addEventListener(
    'scroll',
    () => {
      lastIndex = -1
      pointer[0] = -1
      wake()
    },
    { ...opts, passive: true },
  )
  window.addEventListener('resize', sizes, opts)
  document.addEventListener('visibilitychange', wake, opts)
  calm.addEventListener('change', sizes, opts)
  root.dataset.ready = ''
  const observer = new ResizeObserver(sizes)
  for (const s of scenes) observer.observe(s.copy)
  sizes()
  if (origin && !still) handoff = carry(byId(Math.round(place()))!, origin)
  frame(1 / 60)
  void document.fonts.ready.then(() => {
    if (awake) sizes()
  })
  return () => {
    awake = false
    motion.stop()
    observer.disconnect()
    abort.abort()
  }
}
