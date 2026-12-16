import { contactData } from '@/data/contact'
import { getProjectBySlug } from '@/data/projects'
import { feedback } from './feedback'
import { gestures } from './gestures'
import { panels } from './panels'
import { run } from './run'
import { turn, type Visit } from './turn'

const categories: Record<string, RegExp> = {
  'AI / ML': /\bAI\b|ML|Vision|NLP|Learning|Reinforcement/i,
  Systems: /Systems|Operating|Architecture|File|Infrastructure|Backend/i,
  Data: /Data|Analytics|SQL/i,
  Web: /Web|Frontend|Full Stack|Blockchain|Interactive/i,
  Hardware: /Hardware|Processor|Verilog|Computer Architecture/i,
}

export function filter(page: HTMLElement, category: string) {
  const match = categories[category]
  page.querySelectorAll<HTMLElement>('[data-filter]').forEach((button) => {
    button.ariaPressed = String(button.dataset.filter === category)
  })
  page.querySelectorAll<HTMLElement>('[data-category]').forEach((row) => {
    row.hidden = !!match && !match.test(row.dataset.category!)
  })
  const earlier = page.querySelector<HTMLElement>('#academic')
  if (earlier) earlier.hidden = !earlier.querySelector('.row:not([hidden])')
}

const pagesForHash: Record<string, string> = {
  profile: 'about',
  selected: 'work',
  experience: 'big-vision',
  education: 'masters',
}

export function interact(root: HTMLElement, render: (pages: string[]) => void) {
  const events = new AbortController()
  const { signal } = events
  const sound = feedback()
  document.addEventListener('pitch', (e) => sound.tick(false, 0, (e as CustomEvent<number>).detail), {
    signal,
  })
  const view = (key: string) => root.querySelector<HTMLElement>('[data-page="' + key + '"]')!
  const entry = (page: string, title: string): Visit => ({
    page,
    title,
    scroll: 0,
    open: [],
    filter: 'All',
  })
  const stack = [entry(root.firstElementChild!.getAttribute('data-page')!, document.title)]
  let index = 0
  let active = stack[0]
  let page = view(active.page)
  let motion: ReturnType<typeof run> | undefined
  let folds: ReturnType<typeof panels>
  let transition: ReturnType<typeof turn> | undefined
  let focusOnReturn = false
  const previousRestoration = history.scrollRestoration
  history.scrollRestoration = 'manual'
  history.replaceState({ ...history.state, visit: 0 }, '', location.href)
  console.info('Harshvardhan Singh · ' + contactData.email)

  function measure() {
    motion?.measure()
  }
  function syncSound() {
    root
      .querySelectorAll<HTMLElement>('.sound')
      .forEach((el) => (el.ariaPressed = String(sound.enabled())))
  }
  function restore(visit: Visit) {
    const node = view(visit.page)
    const details = panels(node, sound.tick, measure)
    for (const id of visit.open) details.open(id)
    if (visit.page === 'work') filter(node, visit.filter)
    syncSound()
    return details
  }
  function deepLink() {
    const query = new URLSearchParams(location.search)
    const key = location.hash.slice(1) || query.get('tab') || query.get('section')
    if (!key) return
    const id = pagesForHash[key] || key
    const destination = document.getElementById(id)
    if (!destination || !page.contains(destination)) return
    if (destination.closest('#academic') && id !== 'academic') folds.open('academic')
    folds.open(id)
    destination.scrollIntoView({ block: 'start' })
    measure()
  }
  function save() {
    active.scroll = scrollY
    active.open = [...page.querySelectorAll('.line[aria-expanded=true]')].map(
      (el) => el.parentElement!.id,
    )
  }
  function deactivate() {
    motion?.dispose()
    motion = undefined
    folds.dispose()
  }
  function begin(from: Visit, to: Visit, forward: boolean) {
    save()
    deactivate()
    render([from.page, to.page])
    const other = restore(forward ? to : from)
    other.dispose()
    transition = turn(view(from.page), view(to.page), from, to, forward, (opened) => {
      transition = undefined
      active = opened ? to : from
      const y = opened ? scrollY : active.scroll
      render([active.page])
      page = view(active.page)
      document.title = active.title
      folds = restore(active)
      window.scrollTo(0, y)
      motion = run(page, sound.tick)
      if (focusOnReturn) {
        const focus = opened ? '.heading' : '[data-project="' + to.page + '"]'
        page.querySelector<HTMLElement>(focus)?.focus({ preventScroll: true })
      }
    })
    return transition
  }
  function open(link: HTMLAnchorElement, speed = 0) {
    if (transition) return
    const slug = link.dataset.project ?? link.dataset.case!
    const project = getProjectBySlug(slug)!
    const next = entry(slug, project.title + ' — ' + contactData.name)
    stack.splice(++index, stack.length, next)
    history.pushState({ visit: index }, '', link.href)
    document.title = next.title
    sound.tick(true, speed / 1000)
    begin(active, next, true).settle(true, Math.min(5, speed / innerHeight))
  }

  folds = restore(active)
  deepLink()
  motion = run(page, sound.tick)
  root.dataset.ready = ''
  const stopGestures = gestures(root, open, (el) => {
    if (el.matches('button')) return folds.drag(el)
    if (!index) return
    return (transition ?? begin(stack[index - 1], active, false)).grab()
  })

  root.addEventListener(
    'click',
    (event) => {
      const el = (event.target as Element).closest<HTMLElement>('button,a')
      if (
        !el ||
        event.defaultPrevented ||
        event.metaKey ||
        event.ctrlKey ||
        event.shiftKey ||
        event.altKey
      )
        return
      focusOnReturn = event.detail === 0
      if (el.matches('[data-project],[data-case]')) {
        event.preventDefault()
        open(el as HTMLAnchorElement)
      } else if (el.matches('[data-close]') && index) {
        event.preventDefault()
        history.back()
      } else if (el.matches('.sound')) {
        sound.toggle()
        syncSound()
      } else if (el.matches('[data-filter]')) {
        active.filter = el.dataset.filter!
        filter(page, active.filter)
        measure()
      } else if (el.matches('button.line')) {
        if (transition) transition.finish(index === stack.indexOf(transition.to))
        folds.toggle(el)
      }
    },
    { signal },
  )
  window.addEventListener(
    'keydown',
    (event) => {
      if (event.key === 'Tab' || event.key === 'Escape') focusOnReturn = true
      if (event.key === 'Escape' && index && !event.defaultPrevented) history.back()
    },
    { signal },
  )
  window.addEventListener('hashchange', deepLink, { signal })
  window.addEventListener(
    'popstate',
    (e) => {
      const target = e.state?.visit
      if (!stack[target] || target === index) return
      const forward = target > index
      index = target
      sound.tick(true)
      if (transition && (transition.to === stack[index] || transition.from === stack[index])) {
        transition.settle(transition.to === stack[index])
        return
      }
      if (transition) transition.finish(!forward)
      const destination = stack[index]
      const from = forward ? active : destination
      const to = forward ? destination : active
      if (Math.abs(stack.indexOf(active) - index) !== 1) {
        save()
        deactivate()
        active = destination
        render([destination.page])
        page = view(destination.page)
        document.title = destination.title
        folds = restore(destination)
        window.scrollTo(0, destination.scroll)
        motion = run(page, sound.tick)
      } else begin(from, to, forward).settle(forward)
    },
    { signal },
  )
  window.addEventListener(
    'resize',
    () => {
      if (transition) transition.finish(transition.to === stack[index])
    },
    { signal },
  )

  return () => {
    events.abort()
    stopGestures()
    deactivate()
    transition?.dispose()
    sound.dispose()
    history.scrollRestoration = previousRestoration
  }
}
