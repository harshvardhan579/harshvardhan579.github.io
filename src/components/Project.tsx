import { Reading } from './Reading'
import { Mini } from './Mini'
import { projectsData } from '@/data/projects'
import type { Project as ProjectData } from '@/types/portfolio'
import { Diagram } from './Diagram'
import { Line, Footer, Navigation, Paragraphs, Words } from './Lines'

const notes: Record<string, string> = {
  apiloom:
    'Try both paths. Let the response arrive, then run again and cut the connection after approval.',
  civicpulse:
    'Each quantity is checked against its own subject. Even a number from the brief can fail in the wrong place.',
  'arcade-game':
    'This separate brick breaker example scores one point on the bottom row and five on the top. Hit near the edge of the paddle to change the angle.',
  'news-verify':
    'Each line connects a claim to a source. Can you remove one source and still support both claims?',
  'form-eval-app':
    'This example uses joint geometry. Bend below 95° and extend past 155° to complete a rep.',
  'hybrid-ml-scheduler':
    'Block width is time. Colour shows the CPU to GPU time ratio. Oracle compares all 256 placements for the same eight jobs.',
}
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
    <Line id={id} title={title} hint={items[0].title}>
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
        <div className="showcase">
          <Mini slug={p.slug} />
          <div>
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

            <p className="subtitle">{p.subtitle}</p>
            <nav className="links">
              {p.github && <a href={p.github}>Source</a>}
              {p.live && <a href={p.live}>Live</a>}
              <span className="year">{p.year}</span>
            </nav>
            <p className="example-note">{notes[p.slug]}</p>
            <Reading slug={p.slug} />
          </div>
        </div>
        <div className="columns overview">
          <div>
            <h2>Problem</h2>
            <p>{p.problem}</p>
          </div>
          <div>
            <h2>What it does</h2>
            <p>{p.summary}</p>
          </div>
        </div>
        {!!p.metrics?.length && (
          <section id="results">
            <h2>Results</h2>
            <dl>
              {p.metrics.map((m) => (
                <div key={m.label}>
                  <dt>
                    <strong>{m.value}</strong> {m.label}
                  </dt>
                  <dd className="quiet">{m.context}</dd>
                </div>
              ))}
            </dl>
          </section>
        )}

        <section id="architecture">
          <h2>Architecture</h2>
          <div className="columns">
            <Diagram slug={p.slug} />
            <div className="layers">
              {p.architectureLayers?.map((layer) => (
                <div key={layer.name}>
                  <h3>{layer.name}</h3>
                  <p>{layer.description}</p>
                  <Words items={layer.components} />
                </div>
              ))}
            </div>
          </div>
        </section>
        <section className="columns" id="details">
          <div>
            <h2>How it works</h2>
            <p>{p.motivation}</p>
            <Paragraphs items={p.whatItDoes} />
          </div>
          <div>
            <h2>Highlights</h2>
            <Paragraphs items={p.highlights} />
          </div>
        </section>
        <section className="deeper">
          <Decisions id="aiml" title="AI / ML" items={p.aiDecisions} />
          <Decisions id="decisions" title="System design" items={p.systemDesignDecisions} />
          {!!p.challenges?.length && (
            <Line id="challenges" title="Challenges" hint={p.challenges[0].title}>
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
            <Line id="code" title="Code" hint={p.codeSnippets[0].filename}>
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
        </section>
        <section className="columns">
          <div id="tools">
            <h2>Technologies</h2>
            <p>{p.category}</p>
            <Words items={p.technologies} />
          </div>
          {!!p.improvements?.length && (
            <div id="improvements">
              <h2>Improvements</h2>
              <Paragraphs items={p.improvements} />
            </div>
          )}
        </section>
        <Footer />
        <section>
          <h2 className="group">Next</h2>
          <Line next id={next.slug} title={next.title} year={next.year} />
        </section>
      </article>
    </>
  )
}
