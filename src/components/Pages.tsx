import { useState } from 'react'
import { projectsData, type Project } from '@/data/projects'
import { academicProjectsData as earlier } from '@/data/academicProjects'
import { educationData } from '@/data/education'
import { experienceData } from '@/data/experience'
import { contactData as me } from '@/data/contact'
import { Case, Scene } from './Story'

export function Bar({ home }: { home: boolean }) {
  const link = home ? '' : '/'
  return (
    <nav className="topbar" aria-label="Site">
      <a className="name" href={home ? '#top' : '/'}>
        {me.name}
      </a>
      <a className="wide" href="/projects/">
        Work
      </a>
      <a className="wide" href={link + '#about'}>
        About
      </a>
      {!home && (
        <a className="wide" href={me.resumeUrl}>
          Résumé
        </a>
      )}
      <button className="sound requires-js" aria-pressed="false">
        Sound is off
      </button>
      <time className="clock requires-js">11:40 pm</time>
    </nav>
  )
}

export function ProjectPage({ p }: { p: Project }) {
  const i = projectsData.indexOf(p),
    next = projectsData[(i + 1) % 6]
  return (
    <article id="overview">
      <Scene n={i + 3}>
        <Case n={i + 3} p={p} detail />
      </Scene>
      <div className="story-notes">
        <div className="lead">
          <section id="problem">
            <h2>Why it was hard</h2>
            <p>{p.problem}</p>
          </section>
          <section id="interview">
            <h2>What I&apos;d show in an interview</h2>
            <p>{p.interview}</p>
          </section>
        </div>
        <div className="folds">
          {(
            [
              ['architecture', 'How it works', p.steps],
              ['decisions', 'Choices I made', p.decisions],
              ['results', 'What I measured', p.results],
              ['tools', 'What I used', [p.technologies.join(', ')]],
            ] as const
          ).map(([id, label, items]) => (
            <details key={id} id={id}>
              <summary>
                {id === 'results' && p.slug === 'news-verify' ? 'What I can guarantee' : label}
              </summary>
              {items.map((item) => (
                <p key={item}>{item}</p>
              ))}
            </details>
          ))}
          {!!p.code.length && (
            <details id="code">
              <summary>A little code</summary>
              {p.code.map((c) => (
                <div key={c.filename}>
                  <h3>{c.caption}</h3>
                  <p>{c.filename}</p>
                  <pre>
                    <code>{c.code}</code>
                  </pre>
                </div>
              ))}
            </details>
          )}
          <details id="improvements">
            <summary>What I&apos;d try next</summary>
            <p>{p.next}</p>
          </details>
        </div>
        <footer>
          <a href={'/#' + p.slug} data-return>
            Back to the night
          </a>
          <a href={'/projects/' + next.slug + '/'}>Next · {next.title}</a>
        </footer>
      </div>
    </article>
  )
}

const filters: Record<string, RegExp> = {
  All: /.*/,
  'AI / ML': /\bAI\b|ML|Vision|NLP|Learning|Reinforcement/i,
  Systems: /Systems|Operating|Architecture|File|Infrastructure|Backend/i,
  Data: /Data|Analytics|SQL/i,
  Web: /Web|Frontend|Full Stack|Blockchain|Interactive/i,
  Hardware: /Hardware|Processor|Verilog|Computer Architecture/i,
}
export function Work() {
  const [category, choose] = useState('All')
  const match = filters[category]
  const list = earlier.filter((p) => match.test(p.category))
  return (
    <article className="work-list" id="work">
      <h1>Work</h1>
      <div className="filters requires-js" role="group" aria-label="Filter projects">
        {Object.keys(filters).map((k) => (
          <button key={k} aria-pressed={category === k} onClick={() => choose(k)}>
            {k}
          </button>
        ))}
      </div>
      {projectsData
        .filter((p) => match.test(p.category))
        .map((p) => (
          <a className="work-link" id={p.slug} key={p.slug} href={'/projects/' + p.slug + '/'}>
            <h2>{p.title}</h2>
            <p>{p.summary}</p>
          </a>
        ))}
      {!!list.length && (
        <section id="academic" className="folds">
          <h2>Earlier work</h2>
          {list.map((p) => (
            <details id={p.slug} key={p.slug}>
              <summary>{p.title}</summary>
              <p>
                {p.institution} · {p.period}
              </p>
              <p>{p.summary}</p>
              <p>{p.technologies.join(', ')}</p>
              {'github' in p && p.github && <a href={p.github}>Code</a>}
            </details>
          ))}
        </section>
      )}
      <section className="folds" id="experience">
        <h2>Where I&apos;ve been</h2>
        {experienceData.map((j, i) => (
          <details key={j.role} id={i ? 'penn-state' : 'big-vision'}>
            <summary>
              {j.company} · {j.role}
            </summary>
            <p>
              {j.period} · {j.location}
            </p>
            <p>{j.summary}</p>
            {j.bullets.map((b) => (
              <p key={b}>{b}</p>
            ))}
            <p>{j.technologies.join(', ')}</p>
          </details>
        ))}
        {educationData.map((d, i) => (
          <details key={d.degree} id={i ? 'bachelors' : 'masters'}>
            <summary>
              {d.institution} · {d.degree}
            </summary>
            <p>
              {d.major} · {d.period} · {d.location}
            </p>
            <p>{d.focus}</p>
            <p>{d.coursework.join(', ')}</p>
          </details>
        ))}
      </section>
      <footer>
        <a href="/">Back to the night</a>
        <a href={me.emailHref}>{me.email}</a>
        <a href={me.phoneHref}>{me.phone}</a>
      </footer>
    </article>
  )
}
