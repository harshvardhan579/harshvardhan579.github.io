import { Mini } from './Mini'
import type { ReactNode } from 'react'
import { projectsData } from '@/data/projects'
import { academicProjectsData } from '@/data/academicProjects'
import { contactData as person } from '@/data/contact'

type LineProps = {
  title: string
  hint?: ReactNode
  lane?: ReactNode
  year?: string | number
  id: string
  category?: string
  children?: ReactNode
  next?: boolean
}

export function Line({ title, hint, lane, year, id, category, children, next }: LineProps) {
  const face = (
    <span className={lane ? 'face time' : 'face'}>
      <span className="description">
        <span className="slot">
          <span className="title">{title}</span>
        </span>
        {hint && <span className="hint">{hint}</span>}
      </span>
      {lane}
      {year && <span className="year">{year}</span>}
    </span>
  )
  return (
    <div className={'row' + (next ? ' next' : '')} id={id} data-category={category}>
      {children ? (
        <>
          <button className="line" aria-controls={id + '-body'} aria-expanded="false">
            {face}
          </button>
          <div className="panel" id={id + '-body'}>
            <div className="prose">{children}</div>
          </div>
        </>
      ) : (
        <a
          className="line"
          draggable={next ? false : undefined}
          data-project={id}
          href={'/projects/' + id + '/'}
        >
          {face}
        </a>
      )}
    </div>
  )
}

export function Words({ items }: { items: string[] }) {
  return <p className="quiet">{items.join(' · ')}</p>
}

export function Paragraphs({ items }: { items: string[] }) {
  return (
    <ul>
      {items.map((item) => (
        <li key={item}>{item}</li>
      ))}
    </ul>
  )
}

export function Sound() {
  return (
    <button type="button" className="sound enhanced" aria-pressed="false">
      Sound
    </button>
  )
}

export function Navigation({ index = false }: { index?: boolean }) {
  return (
    <nav className="links">
      <a href="/">{person.name}</a>
      {!index && <a href="/projects/">Work</a>}
      <Sound />
    </nav>
  )
}

export function Work({ all = false }: { all?: boolean }) {
  return (
    <section id="work" data-filter-group="">
      {all ? (
        <div className="filters links enhanced" aria-label="Filter projects" role="group">
          {['All', 'AI / ML', 'Systems', 'Data', 'Web', 'Hardware'].map((name) => (
            <button key={name} data-filter={name} aria-pressed={name === 'All'}>
              {name}
            </button>
          ))}
        </div>
      ) : (
        <div className="group">
          <h2>Work</h2>
          <a href="/projects/">All projects</a>
        </div>
      )}
      <div className="projects">
        {projectsData.map((p, i) => {
          const metric = p.metrics?.[[0, 1, 0, 0, 0, 1][i]]
          return (
            <article className="work-item" key={p.slug} id={p.slug} data-category={p.category}>
              <Mini slug={p.slug} />
              <h3>
                <a href={'/projects/' + p.slug + '/'} data-project={p.slug}>
                  <span className="title">{p.title}</span>
                </a>
              </h3>
              <p className="quiet">{p.subtitle}</p>
              {metric && (
                <p className="metric">
                  <strong>{metric.value}</strong> {metric.label}
                </p>
              )}
              <nav className="links">
                <a href={'/projects/' + p.slug + '/'} data-case={p.slug}>
                  Case study
                </a>
                {p.github && <a href={p.github}>Source</a>}
                {p.live && <a href={p.live}>Live</a>}
                <span className="year">{p.year}</span>
              </nav>
            </article>
          )
        })}
      </div>
    </section>
  )
}

export function Earlier({ nested = false }: { nested?: boolean }) {
  const items = academicProjectsData.map((p) => (
    <Line key={p.slug} id={p.slug} title={p.title} year={p.year} category={p.category}>
      <p className="quiet">{[p.category, p.institution, p.period].filter(Boolean).join(' · ')}</p>
      <p>{p.summary}</p>
      <Paragraphs items={p.highlights} />
      <Words items={p.technologies} />
      {p.github && <a href={p.github}>Source</a>}
    </Line>
  ))
  return nested ? (
    <>{items}</>
  ) : (
    <section id="academic" data-filter-group="">
      <h2 className="group">Earlier work</h2>
      {items}
    </section>
  )
}
export function Footer() {
  const hash = process.env.NEXT_PUBLIC_COMMIT
  return (
    <footer className="quiet">
      <a href={person.github + '/harshvardhan579.github.io/commit/' + hash}>
        Built <time>{process.env.NEXT_PUBLIC_BUILT}</time> · {hash?.slice(0, 8)}
      </a>
    </footer>
  )
}
