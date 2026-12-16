import { clamp, loop, reduced, Spring } from './spring'

export type Visit = {
  page: string
  scroll: number
  open: string[]
  filter: string
  title: string
}

// Both pages share one title during a turn. The lower page keeps its scroll
// coordinates while its two halves part around the link. The upper page
// already has its final layout, so reversing needs no second layout pass.
export function turn(
  lower: HTMLElement,
  upper: HTMLElement,
  from: Visit,
  to: Visit,
  forward: boolean,
  done: (opened: boolean) => void,
) {
  const progress = new Spring(forward ? 0 : 1)
  const offset = new Spring()
  const line = lower.querySelector<HTMLElement>('[data-project="' + to.page + '"]')!
  const label = line.querySelector<HTMLElement>('.title')!
  const heading = upper.querySelector<HTMLElement>('.heading span')!
  const below: HTMLElement[] = []
  for (let node = line.parentElement; node && node !== lower; node = node.parentElement) {
    for (let el = node.nextElementSibling; el; el = el.nextElementSibling) below.push(el as HTMLElement)
  }
  lower.classList.add('under')
  lower.inert = true
  lower.style.top = -from.scroll + 'px'
  upper.classList.add('over')
  window.scrollTo(0, to.scroll)
  const a = label.getBoundingClientRect()
  const b = heading.getBoundingClientRect()
  const origin = a.top + a.height / 2
  const dest = b.top + b.height / 2
  const center = dest + scrollY
  const ratio = a.width / b.width
  const viewport = innerHeight
  const travel = origin - dest
  line.style.visibility = 'hidden'

  function paint() {
    const t = clamp(progress.value)
    const rest = 1 - t
    const y = rest * travel + offset.value
    const top = (center - a.height * 0.55) * rest
    const bottom = center + a.height * 0.55 + (viewport + to.scroll - center) * t
    upper.style.transform = 'translateY(' + y + 'px)'
    upper.style.clipPath = 'inset(' + top + 'px 0 max(0px, 100% - ' + bottom + 'px))'
    heading.style.transform =
      'translateX(' + (a.x - b.x) * rest + 'px) scale(' + (ratio * rest + t) + ')'
    lower.style.transform = 'translateY(' + (-origin - 48) * t + 'px)'
    for (const node of below) node.style.transform = 'translateY(' + (viewport + 96) * t + 'px)'
  }

  function finish(open: boolean) {
    animation.stop()
    lower.inert = false
    lower.classList.remove('under')
    lower.style.top = lower.style.transform = ''
    for (const node of below) node.style.transform = ''
    line.style.visibility = ''
    if (line.closest('.next')) {
      line.closest('section')!.style.transform = ''
      line.querySelector<HTMLElement>('.slot')!.style.transform = ''
    }
    upper.classList.remove('over')
    upper.style.transform = upper.style.clipPath = heading.style.transform = ''
    done(open)
  }

  const animation = loop((dt) => {
    const moving = progress.step(dt, 26)
    if (!offset.step(dt, 26) && !moving) {
      finish(progress.target === 1)
      return false
    }
    paint()
    return true
  })

  function settle(open: boolean, velocity?: number) {
    progress.target = open ? 1 : 0
    offset.target = 0
    if (velocity !== undefined) progress.velocity = velocity
    if (reduced()) finish(open)
    else animation.start()
  }
  paint()
  return {
    from,
    to,
    settle,
    finish,
    grab() {
      animation.stop()
      const start = progress.value
      // An origin near or above the heading needs extra travel for a drag.
      // Keep that travel independent so the heading still follows the finger 1:1.
      const initialY = (1 - start) * travel + offset.value
      const distance = Math.max(160, travel)
      return {
        move(dy: number) {
          progress.jump(clamp(start - dy / distance))
          offset.jump(initialY + dy - (1 - progress.value) * travel)
          paint()
        },
        end(dy: number, vy: number, cancel: boolean) {
          progress.velocity = -vy / distance
          offset.velocity = vy + progress.velocity * travel
          if (!cancel && dy + vy * 0.12 > Math.min(110, distance * 0.4)) history.back()
          else settle(true)
        },
      }
    },
    dispose: animation.stop,
  }
}
