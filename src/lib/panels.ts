import { loop, reduced, Spring } from './spring'
import type { Tick } from './run'

export function panels(page: HTMLElement, tick: Tick, changed: () => void) {
  const items = [...page.querySelectorAll<HTMLElement>('.panel')].map((panel) => ({
    panel,
    button: panel.previousElementSibling as HTMLButtonElement,
    body: panel.firstElementChild as HTMLElement,
    height: new Spring(),
    dragging: false,
  }))
  type Item = (typeof items)[number]
  const animation = loop((dt) => {
    let moving = false
    for (const item of items) {
      const { height, panel, button, dragging } = item
      if (dragging || (height.value === height.target && !height.velocity)) continue
      if (button.ariaExpanded === 'true') height.target = item.body.offsetHeight
      if (height.step(dt, 26)) {
        moving = true
        panel.style.height = Math.max(0, height.value) + 'px'
      } else finish(item)
    }
    return moving
  })

  function finish(item: Item) {
    const open = item.button.ariaExpanded === 'true'
    item.panel.style.height = open ? 'auto' : ''
    if (!open) item.panel.setAttribute('hidden', 'until-found')
  }

  function set(item: Item, open: boolean, instant = false, speed = 0) {
    const { panel, height, button, body } = item
    if (button.ariaExpanded === 'true' && !item.dragging)
      height.value = panel.getBoundingClientRect().height
    item.dragging = false
    button.ariaExpanded = String(open)
    panel.removeAttribute('hidden')
    height.target = open ? body.offsetHeight : 0
    if (speed) height.velocity = speed
    if (instant || reduced() || (height.target === height.value && !height.velocity)) {
      height.jump(height.target)
      finish(item)
    } else {
      panel.style.height = height.value + 'px'
      animation.start()
    }
    if (!instant) {
      tick(true, speed / 1000)
      changed()
    }
  }

  function reveal(e: Event) {
    const item = items.find((i) => i.panel === e.target)
    if (item) {
      set(item, true, true)
      changed()
    }
  }
  for (const item of items) finish(item)
  page.addEventListener('beforematch', reveal, true)

  return {
    toggle(button: HTMLElement) {
      const item = items.find((i) => i.button === button)
      if (item) set(item, button.ariaExpanded !== 'true')
    },
    open(id: string) {
      const item = items.find((i) => i.button.parentElement?.id === id)
      if (item) set(item, true, true)
    },
    drag(button: HTMLElement) {
      const item = items.find((i) => i.button === button)
      if (!item) return
      const start = item.panel.getBoundingClientRect().height
      item.dragging = true
      return {
        move(dy: number) {
          item.height.jump(Math.max(0, start - Math.abs(dy)))
          item.panel.style.height = item.height.value + 'px'
        },
        end(dy: number, vy: number, cancel: boolean) {
          const velocity = -Math.sign(dy) * vy
          const close = Math.abs(dy) - velocity * 0.09 > Math.min(80, start * 0.4)
          set(item, cancel || !close, false, velocity)
        },
      }
    },
    dispose() {
      page.removeEventListener('beforematch', reveal, true)
      animation.stop()
    },
  }
}
