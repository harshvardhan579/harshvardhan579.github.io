import { projectsData } from '@/data/projects'
import type { Project as ProjectData } from '@/types/portfolio'
import { Diagram } from './Diagram'
import { Line, Navigation, Paragraphs, Words } from './Lines'

function Decisions({
  id,
  title,
  items,
}: {
  id: string
  title: string
  items: ProjectData['aiDecisions']
}) {
  if (!items?.length) return null
  return (
    <Line id={id} title={title}>
      {items.map((d) => (
        <div key={d.title}>
          <h3>{d.title}</h3>
          <p>{d.rationale}</p>
          {d.tradeOff && <p className="quiet">{d.tradeOff}</p>}
        </div>
      ))}
    </Line>
  )
}

export function Project({ project: p }: { project: ProjectData }) {
  const next = projectsData[(projectsData.indexOf(p) + 1) % projectsData.length]
  return (
    <>
      <Navigation />
      <article id="overview">
        <h1>
          <a
            draggable={false}
            className="heading"
            data-close=""
            href="/#work"
            aria-label={p.title + ', back to work'}
          >
            <span>{p.title}</span>
          </a>
        </h1>
        <div className="content">
          <p className="subtitle">{p.subtitle}</p>
          <nav className="links">
            {p.github && <a href={p.github}>Source</a>}
            {p.live && <a href={p.live}>Live</a>}
            <span className="year">{p.year}</span>
          </nav>
          <div className="prose overview">
            <p>{p.problem}</p>
            <p>{p.summary}</p>
            {!!p.metrics?.length && (
              <dl id="results">
                {p.metrics.map((m) => (
                  <div key={m.label}>
                    <dt>
                      <strong>{m.value}</strong> {m.label}
                    </dt>
                    <dd className="quiet">{m.context}</dd>
                  </div>
                ))}
              </dl>
            )}
          </div>
          <section>
            <Line id="details" title="How it works">
              <p>{p.motivation}</p>
              <Paragraphs items={p.whatItDoes} />
              <h3>Highlights</h3>
              <Paragraphs items={p.highlights} />
            </Line>
            <Line id="architecture" title="Architecture">
              <Diagram slug={p.slug} />
              {p.architectureLayers?.map((layer) => (
                <div key={layer.name}>
                  <h3>{layer.name}</h3>
                  <p>{layer.description}</p>
                  <Words items={layer.components} />
                </div>
              ))}
            </Line>
            <Decisions id="aiml" title="AI / ML" items={p.aiDecisions} />
            <Decisions id="decisions" title="System design" items={p.systemDesignDecisions} />
            {!!p.challenges?.length && (
              <Line id="challenges" title="Challenges">
                {p.challenges.map((c) => (
                  <div key={c.title}>
                    <h3>{c.title}</h3>
                    <p>{c.problem}</p>
                    <p>{c.solution}</p>
                    <p className="quiet">{c.takeaway}</p>
                  </div>
                ))}
              </Line>
            )}
            {!!p.codeSnippets?.length && (
              <Line id="code" title="Code">
                {p.codeSnippets.map((s) => (
                  <div key={s.filename}>
                    <h3>{s.filename}</h3>
                    <p>
                      {s.caption} · {s.language}
                    </p>
                    <pre>
                      <code>{s.code}</code>
                    </pre>
                  </div>
                ))}
              </Line>
            )}
            <Line id="tools" title="Technologies">
              <p>{p.category}</p>
              <Words items={p.technologies} />
            </Line>
            {!!p.improvements?.length && (
              <Line id="improvements" title="Improvements">
                <Paragraphs items={p.improvements} />
              </Line>
            )}
          </section>
          <section>
            <h2 className="group">Next</h2>
            <Line next id={next.slug} title={next.title} year={next.year} />
          </section>
        </div>
      </article>
    </>
  )
}
