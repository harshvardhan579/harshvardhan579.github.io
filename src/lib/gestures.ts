import { clamp, loop, reduced, Spring } from './spring'

type Drag = {
  move(dy: number): void
  end(dy: number, vy: number, cancel: boolean): void
}

export function gestures(
  root: HTMLElement,
  open: (link: HTMLAnchorElement, speed: number) => void,
  close: (el: HTMLElement) => Drag | undefined,
) {
  const controller = new AbortController()
  const { signal } = controller
  let drag: Drag | undefined
  let element: HTMLElement | undefined
  let pointer: number | undefined
  let startX = 0,
    startY = 0,
    lastY = 0,
    lastAt = 0,
    velocity = 0
  let suppress = false

  const pull = new Spring()
  let next: HTMLAnchorElement | undefined
  const rebound = loop((dt) => {
    const busy = pull.step(dt, 24)
    paint()
    return busy
  })

  let maxScale = 1
  function paint() {
    if (!next) return
    const amount = Math.max(0, pull.value)
    const group = next.parentElement!.parentElement!
    const slot = next.querySelector<HTMLElement>('.slot')!
    const moving = amount && !reduced()
    group.style.transform = moving ? 'translateY(' + -amount * 40 + 'px)' : ''
    slot.style.transformOrigin = 'left center'
    slot.style.transform = moving ? 'scale(' + (1 + maxScale * amount) + ')' : ''
    next.toggleAttribute('data-hot', !!amount)
  }
  function pullNext(link: HTMLAnchorElement): Drag {
    next = link
    maxScale = Math.max(
      0,
      Math.min(
        0.55,
        (link.querySelector('.slot')!.clientWidth - 4) /
          (link.querySelector<HTMLElement>('.title')!.offsetWidth * 0.858) -
          1,
      ),
    )
    rebound.stop()
    const start = pull.value
    return {
      move(dy) {
        pull.jump(clamp(start + (1.5 * -dy) / (Math.abs(dy) + 58)))
        paint()
      },
      end(dy, vy, cancel) {
        if (!cancel && -dy >= 96) {
          open(link, -vy)
          pull.jump(0)
        } else {
          pull.target = 0
          pull.velocity = Math.max(-5, Math.min(5, -vy / 180))
          rebound.start()
        }
      },
    }
  }

  function begin(x: number, y: number, target: HTMLElement) {
    suppress = false
    if (x < 24 || x > innerWidth - 24 || (window.visualViewport?.scale ?? 1) > 1) return
    startX = x
    lastY = startY = y
    lastAt = performance.now()
    velocity = 0
    element = target.closest<HTMLElement>('.heading, .line[aria-expanded=true]') ?? undefined
    if (!element && scrollY + innerHeight >= document.documentElement.scrollHeight - 1) {
      element = root.querySelector<HTMLElement>('.page:not(.under) .next a') ?? undefined
    }
  }

  function move(x: number, y: number) {
    if (!element || reduced()) return
    const dy = y - startY
    if (!drag) {
      if (Math.abs(x - startX) > Math.max(6, Math.abs(dy))) {
        element = undefined
        return
      }
      if (Math.abs(dy) < 5) return
      if (element.closest('.next')) {
        if (dy > 0 || !window.getSelection()?.isCollapsed) {
          element = undefined
          return
        }
        drag = pullNext(element as HTMLAnchorElement)
      } else {
        if (element.matches('.heading') && dy < 0) {
          element = undefined
          return
        }
        drag = close(element)
      }
      if (!drag) return
      suppress = true
    }
    const now = performance.now()
    velocity = ((y - lastY) * 1000) / Math.max(8, now - lastAt)
    lastAt = now
    lastY = y
    drag.move(dy)
  }

  function end(cancel: boolean) {
    root.removeEventListener('touchmove', onTouchMove)
    drag?.end(lastY - startY, performance.now() - lastAt < 85 ? velocity : 0, cancel)
    drag = element = pointer = undefined
  }

  // A pull must begin with a new contact *after* the end was reached.
  // No wheel or scroll event (including a trackpad's momentum tail) can arm it.
  function onTouchMove(e: TouchEvent) {
    if (e.touches.length !== 1 || !e.cancelable) return end(true)
    const t = e.touches[0]
    move(t.clientX, t.clientY)
    if (drag) e.preventDefault()
  }
  root.addEventListener(
    'touchstart',
    (e) => {
      if (e.touches.length !== 1) return end(true)
      const t = e.touches[0]
      begin(t.clientX, t.clientY, e.target as HTMLElement)
      if (element) root.addEventListener('touchmove', onTouchMove, { signal, passive: false })
    },
    { signal, passive: true },
  )
  root.addEventListener('touchend', () => end(false), { signal })
  root.addEventListener('touchcancel', () => end(true), { signal })
  root.addEventListener(
    'pointerdown',
    (e) => {
      if (e.pointerType === 'touch' || e.button !== 0) return
      pointer = e.pointerId
      begin(e.clientX, e.clientY, e.target as HTMLElement)
      if (!(e.target as Element).closest('.next a, .heading, .line')) element = undefined
    },
    { signal },
  )
  window.addEventListener(
    'pointermove',
    (e) => {
      if (e.pointerId === pointer) move(e.clientX, e.clientY)
    },
    { signal },
  )
  window.addEventListener(
    'pointerup',
    (e) => {
      if (e.pointerId === pointer) end(false)
    },
    { signal },
  )
  window.addEventListener(
    'pointercancel',
    (e) => {
      if (e.pointerId === pointer) end(true)
    },
    { signal },
  )
  root.addEventListener(
    'click',
    (e) => {
      if (suppress && e.detail) {
        e.preventDefault()
        e.stopImmediatePropagation()
      }
      suppress = false
    },
    { signal, capture: true },
  )
  return () => {
    controller.abort()
    rebound.stop()
  }
}
