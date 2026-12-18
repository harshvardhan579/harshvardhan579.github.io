'use client'

import { useEffect, useRef, useState } from 'react'
import { flushSync } from 'react-dom'
import { getProjectBySlug, projectsData } from '@/data/projects'
import { contactData as me } from '@/data/contact'
import { academicProjectsData } from '@/data/academicProjects'
import { Story } from './Story'
import { Bar, ProjectPage, Work } from './Pages'
import { skies, ids } from '@/lib/story'
import { mount, session } from '@/lib/night'

const homeIds: Record<string, string> = {
  profile: 'about',
  selected: 'work',
  education: 'experience',
  masters: 'experience',
  bachelors: 'experience',
  'big-vision': 'experience',
  'penn-state': 'experience',
  'ai-ml': 'skills',
  'backend-distributed': 'skills',
  'frontend-product': 'skills',
  'infra-devops': 'skills',
  'testing-reliability': 'skills',
  languages: 'skills',
}
const detailIds: Record<string, string> = {
  aiml: 'decisions',
  challenges: 'decisions',
  details: 'architecture',
  summary: 'overview',
}
function deepLink(view: string) {
  const query = new URLSearchParams(location.search)
  const key = location.hash.slice(1) || query.get('section') || query.get('tab')
  if (!key) return
  if (view === 'home' && (key === 'academic' || academicProjectsData.some((p) => p.slug === key))) {
    location.replace('/projects/#' + key)
    return
  }
  const alias = view === 'home' ? homeIds : view === 'work' ? ({} as Record<string, string>) : detailIds
  const id = alias[key] ?? (/^s\d+$/.test(key) ? ids[Number(key.slice(1))] : key)
  const el = document.getElementById(id === 'work' && view === 'home' ? 'apiloom' : id)
  if (!el) return
  if (el instanceof HTMLDetailsElement) el.open = true
  el.scrollIntoView()
}

export function Site({ initial }: { initial: string }) {
  const [page, setPage] = useState(initial)
  const root = useRef<HTMLElement>(null)
  const project = getProjectBySlug(page)
  const n = project ? projectsData.indexOf(project) + 3 : 0
  useEffect(() => {
    const el = root.current!
    const state = session()
    const controller = new AbortController()
    const options = { signal: controller.signal }
    const title = document.title
    let view = initial,
      homeY = 0,
      returning = false
    let stop = mount(el, state, view)
    const restore = history.scrollRestoration
    history.scrollRestoration = 'manual'
    function visit(next: string, y: number) {
      const previous = el.querySelector('.scene .frame[data-active]')
      const origin =
        previous && Math.abs(previous.getBoundingClientRect().top) < 2
          ? {
              copy: previous.querySelector('.copy')!.getBoundingClientRect(),
              drawing: previous.querySelector('.drawing')!.getBoundingClientRect(),
            }
          : undefined
      stop()
      view = next
      flushSync(() => setPage(next))
      document.title = next === 'home' ? title : getProjectBySlug(next)!.title + ' | ' + me.name
      window.scrollTo(0, y)
      stop = mount(el, state, next, origin)
    }
    el.addEventListener(
      'click',
      (event) => {
        const a = (event.target as Element).closest('a')
        if (
          !a ||
          event.defaultPrevented ||
          event.altKey ||
          event.metaKey ||
          event.shiftKey ||
          event.ctrlKey
        )
          return
        if (a.hasAttribute('data-return') && initial === 'home') {
          event.preventDefault()
          history.back()
        } else if (a.dataset.case && view === 'home') {
          event.preventDefault()
          homeY = scrollY
          history.pushState({ scene: a.dataset.case }, '', a.href)
          visit(a.dataset.case, 0)
          if (event.detail === 0) {
            const h = el.querySelector('h1')!
            h.tabIndex = -1
            h.focus({ preventScroll: true })
          }
        }
      },
      options,
    )
    window.addEventListener(
      'popstate',
      (e) => {
        if (initial !== 'home') return
        const next = e.state?.scene ?? 'home'
        if (next !== view) {
          returning = next === 'home' && !!location.hash
          visit(next, next === 'home' ? homeY : 0)
          if (returning)
            requestAnimationFrame(() => {
              returning = false
            })
        }
      },
      options,
    )
    window.addEventListener(
      'hashchange',
      () => {
        if (!returning) deepLink(view)
      },
      options,
    )
    deepLink(view)
    return () => {
      stop()
      state.audio.close()
      controller.abort()
      history.scrollRestoration = restore
    }
  }, [initial])
  return (
    <main ref={root} data-page={page} style={{ backgroundColor: skies[n] }}>
      <canvas aria-hidden="true" />
      <Bar home={page === 'home'} />
      {page === 'home' ? <Story /> : project ? <ProjectPage p={project} /> : <Work />}
    </main>
  )
}
