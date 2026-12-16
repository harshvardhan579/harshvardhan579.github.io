import { Spring, bell, clamp, loop, reduced } from './spring'

export type Tick = (low?: boolean, speed?: number) => void

export function run(page: HTMLElement, tick: Tick) {
  const controller = new AbortController()
  const options = { signal: controller.signal, passive: true }
  const points = [...page.querySelectorAll<HTMLElement>('.line,.group')].map((line) => ({
    line,
    face: line.querySelector<HTMLElement>('.face') ?? line,
    title: line.querySelector<HTMLElement>('.title'),
    next: line.parentElement?.classList.contains('next'),
    open: false,
    lift: new Spring(),
    size: new Spring(),
    y: 0,
    sigma: 0,
    max: 0,
    visible: true,
  }))
  const name = page.querySelector<HTMLElement>('.name')
  const letters = [...page.querySelectorAll<HTMLElement>('.name span span')].map((span) => ({
    span,
    x: 0,
    y: 0,
    pressure: new Spring(),
  }))
  const links = [
    ...page.querySelectorAll<HTMLElement>('.links a,.links button,.group a,address a,.prose > a'),
  ].map((el) => ({ el, size: new Spring(), shift: new Spring() }))
  let touched: HTMLElement | undefined
  let radius = 0
  let nameWidth = 0
  let focal = NaN
  let lastAt = 0
  let mouse: { x: number; y: number } | undefined
  let keyboard: HTMLElement | undefined
  let scrolling = false
  let peak: HTMLElement | undefined
  let pressing = false
  let maxScroll = 0
  let bounds = { left: 0, right: 0 }
  let still = reduced()

  for (const point of points) {
    point.line.removeAttribute('data-hot')
    point.face.style.transform = ''
    if (point.title) point.title.style.transform = ''
  }

  const animation = loop((dt) => {
    let moving = false
    for (const { size, lift, title, face } of points) {
      if (size.value === size.target && lift.value === lift.target && !size.velocity && !lift.velocity)
        continue
      moving = size.step(dt, 41) || moving
      moving = lift.step(dt, 35) || moving
      face.style.transform = lift.value ? 'translateY(' + lift.value + 'px)' : ''
      if (title) title.style.transform = size.value ? 'scale(' + (20 / 27 + size.value) + ')' : ''
    }
    for (const { el, size, shift } of links) {
      if (
        size.value === size.target &&
        shift.value === shift.target &&
        !size.velocity &&
        !shift.velocity
      )
        continue
      moving = size.step(dt, 37) || moving
      moving = shift.step(dt, 33) || moving
      el.style.transform =
        size.value || shift.value
          ? 'translateX(' + shift.value + 'px) scale(' + (1 + size.value) + ')'
          : ''
    }
    for (const { pressure, span } of letters) {
      if (pressure.value === pressure.target && !pressure.velocity) continue
      moving = pressure.step(dt, pressure.target > pressure.value ? 48 : 23) || moving
      span.style.letterSpacing = pressure.value ? -0.035 + 0.04 * clamp(pressure.value) + 'em' : ''
      span.style.fontWeight = pressure.value ? String(Math.round(500 + 300 * clamp(pressure.value))) : ''
    }
    return moving
  })

  function aim(y: number, silent = false) {
    const now = performance.now()
    const speed = (y - focal) / Math.max(1, now - lastAt) || 0
    focal = y
    lastAt = now
    let hot: HTMLElement | undefined
    let nearest = Infinity
    for (const p of points) {
      if (!p.visible || !p.title) continue
      const distance = Math.abs(y - p.y)
      if (distance <= p.sigma * 0.61 && distance < nearest) {
        hot = p.line
        nearest = distance
      }
    }
    if (hot !== peak) {
      peak?.removeAttribute('data-hot')
      hot?.setAttribute('data-hot', '')
      if (hot && !silent) tick(false, speed)
      peak = hot
    }
    for (const p of points) {
      const d = (p.y - y) / p.sigma
      const { open, next } = p
      const pressure = hot && p.visible && Math.abs(d) < 4 ? bell(d) : 0
      const push = pressure ? 14 * d * bell(d / 1.32) : 0
      p.size.target = Math.max(open ? 0.83 : 0, next ? 0.45 * pressure : pressure) * p.max
      p.lift.target = open || (pressing && p.line === hot) ? 0 : push
      if (still) {
        p.size.jump(0)
        p.lift.jump(0)
        p.face.style.transform = ''
        if (p.title) p.title.style.transform = ''
      }
    }
    if (!still) animation.start()
  }

  function wave(x = Infinity, y = Infinity) {
    for (const letter of letters) {
      const distance = Math.hypot(letter.x - x, (letter.y - y) * 0.8) / radius
      const weight = distance < 3.2 ? bell(distance) : 0
      if (!still && letter.pressure.target === weight) continue
      letter.pressure.target = weight
      letter.span.toggleAttribute('data-hot', weight > 0.65)
      if (still) {
        letter.span.style.letterSpacing = ''
        letter.pressure.jump(0)
        letter.span.style.fontWeight = weight > 0.65 ? '800' : ''
      }
    }
    if (!still) animation.start()
  }

  function follow(silent = false) {
    if (keyboard) aim(points.find((p) => p.line === keyboard)?.y ?? NaN, silent)
    else if (mouse) {
      const { x, y } = mouse
      wave(x, y + scrollY)
      aim(x >= bounds.left && x <= bounds.right ? y + scrollY : NaN, silent)
    } else if (scrolling && maxScroll > 0) {
      const progress = clamp(scrollY / maxScroll)
      const active = points.filter((p) => p.title && p.visible)
      const first = active[0]?.y ?? 0
      const last = active[active.length - 1]?.y ?? maxScroll
      const center = innerHeight * (0.18 + 0.64 * progress)
      const start = Math.min(center, first)
      aim(scrollY + start + (last - maxScroll - start) * progress ** 5, silent)
    } else aim(NaN, silent)
  }

  function measure() {
    if (controller.signal.aborted) return
    still = reduced()
    maxScroll = document.documentElement.scrollHeight - innerHeight
    bounds = page.getBoundingClientRect()
    for (const p of points) {
      // The button never moves. Only its inner face and title are transformed.
      const rect = p.line.getBoundingClientRect()
      p.open = p.line.ariaExpanded === 'true'
      p.visible = !!rect.height
      p.y = rect.top + scrollY + rect.height / 2
      p.sigma = Math.max(48, rect.height * 0.94)
      if (p.title && p.visible) {
        const width = p.title.parentElement!.clientWidth
        p.max = Math.max(0, Math.min(1, (width - 2) / p.title.offsetWidth) - 20 / 27)
      }
    }
    if (name && nameWidth !== innerWidth) {
      nameWidth = innerWidth
      for (const { span, pressure } of letters) {
        span.style.fontWeight = span.style.letterSpacing = ''
        pressure.jump(0)
      }
      radius = letters[0].span.offsetHeight * 0.56
      for (const letter of letters) {
        const rect = letter.span.getBoundingClientRect()
        letter.x = rect.left + rect.width / 2
        letter.y = rect.top + scrollY + rect.height / 2
      }
    }
    follow(true)
  }

  function touchLink(target: EventTarget | null) {
    const anchor = target instanceof Element ? target.closest<HTMLElement>('a,button') : null
    const hit = links.find((item) => item.el === anchor)?.el
    if (hit === touched) return
    touched = hit
    for (const { el, size, shift } of links) {
      size.target = hit === el && !still ? Math.min(0.135, 24 / el.offsetWidth) : 0
      shift.target =
        still || !hit
          ? 0
          : hit.nextElementSibling === el
            ? 4
            : hit.previousElementSibling === el
              ? -4
              : 0
    }
    animation.start()
  }

  function leave() {
    touchLink(null)
    pressing = scrolling = false
    keyboard = mouse = undefined
    wave()
    aim(NaN)
  }
  function move(event: PointerEvent) {
    if (!event.isPrimary || (event.pointerType === 'touch' && !pressing)) return
    scrolling = false
    keyboard = undefined
    touchLink(event.target)
    mouse = { x: event.clientX, y: event.clientY }
    follow()
  }
  window.addEventListener(
    'pointerdown',
    (event) => {
      pressing = true
      move(event)
    },
    options,
  )
  window.addEventListener('pointermove', move, options)
  window.addEventListener(
    'pointerup',
    (event) => {
      pressing = false
      if (event.pointerType !== 'mouse') leave()
    },
    options,
  )
  window.addEventListener('pointercancel', leave, options)
  document.documentElement.addEventListener('pointerleave', leave, options)
  window.addEventListener('blur', leave, options)
  window.addEventListener(
    'scroll',
    () => {
      if (!keyboard && !mouse && !pressing) scrolling = matchMedia('(pointer:coarse)').matches
      follow()
    },
    options,
  )
  page.addEventListener(
    'focusin',
    (e) => {
      const el = e.target as HTMLElement
      if (el.matches(':focus-visible')) touchLink(el)
      if (el.matches('.line:focus-visible')) {
        keyboard = el
        wave()
        follow()
      }
    },
    options,
  )
  page.addEventListener(
    'focusout',
    () => {
      if (keyboard || touched) leave()
    },
    options,
  )
  const observer = new ResizeObserver(measure)
  observer.observe(page)
  window.addEventListener('resize', measure, options)
  matchMedia('(prefers-reduced-motion: reduce)').addEventListener('change', measure, options)
  void document.fonts.ready.then(() => {
    nameWidth = 0
    measure()
  })
  measure()
  return {
    measure,
    dispose() {
      controller.abort()
      observer.disconnect()
      animation.stop()
    },
  }
}
