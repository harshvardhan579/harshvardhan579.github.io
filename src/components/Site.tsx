'use client'

import { memo, useEffect, useRef, useState } from 'react'
import { flushSync } from 'react-dom'
import { getProjectBySlug } from '@/data/projects'
import { interact } from '@/lib/interact'
import { ExampleState } from './ExampleState'
import { Home } from './Home'
import { Project } from './Project'
import { Earlier, Navigation, Work, Footer } from './Lines'

const Page = memo(function Page({ page }: { page: string }) {
  const project = getProjectBySlug(page)
  return (
    <div className="page" data-page={page}>
      {project ? (
        <Project project={project} />
      ) : page === 'work' ? (
        <>
          <Navigation index />
          <h1 className="display">Projects</h1>
          <Work all />
          <Earlier />
          <Footer />
        </>
      ) : (
        <Home />
      )}
    </div>
  )
})

export function Site({ initial }: { initial: string }) {
  const [pages, setPages] = useState([initial])
  const root = useRef<HTMLElement>(null)
  useEffect(() => interact(root.current!, (keys) => flushSync(() => setPages(keys))), [])
  return (
    <main ref={root}>
      <ExampleState>
        {pages.map((page) => (
          <Page key={page} page={page} />
        ))}
      </ExampleState>
    </main>
  )
}
