import { Fragment, type ReactNode, type CSSProperties } from 'react'
import { contactData as me } from '@/data/contact'
import { educationData as school } from '@/data/education'
import { experienceData as jobs } from '@/data/experience'
import { projectsData, type Project } from '@/data/projects'
import { skillsData } from '@/data/skills'
import { profile } from '@/data/profile'
import attention from '@/lib/attention.json'
import { calendar } from '@/lib/phone'
import { ids, skies, prompts, words, goals, timeline, roleColors } from '@/lib/story'

function Greeting() {
  return (
    <>
      <h1 className="hi" aria-label="Hi, I'm Harsh.">
        {"Hi, I'm Harsh.".split(' ').map((word, i) => (
          <Fragment key={i}>
            {i ? ' ' : null}
            <span aria-hidden="true">
              {[...word].map((c, j) => (
                <span key={j}>{c}</span>
              ))}
            </span>
          </Fragment>
        ))}
      </h1>
      <p>{profile.intro}</p>
      <p className="by">
        MS in Computer Science, RIT. Interned at Big Vision. Dallas, happy to relocate.
      </p>
      <p className="links">
        <a className="go" href={me.resumeUrl}>
          Résumé
        </a>
        <a href={me.emailHref} aria-label={'Email ' + me.email}>
          Email
        </a>
        <a href="/projects/" className="quick">
          Work
        </a>
        <a href={me.github}>GitHub</a>
        <a href={me.linkedin} className="wide">
          LinkedIn
        </a>
      </p>
      <Prompt n={0} />
    </>
  )
}
function Prompt({ n }: { n: number }) {
  return (
    <p className={'prompt' + (n !== 11 ? ' requires-js' : '')} aria-live="polite">
      {prompts[n]}
    </p>
  )
}
function Timeline() {
  const rows = [
    [school[0].institution, 'MS in Computer Science, ' + school[0].period],
    [jobs[0].company, jobs[0].role + ', summer 2023. ' + jobs[0].summary],
    [jobs[1].company, jobs[1].role + ', 2022 to 2023'],
    [school[1].institution, 'BS in Computer Science, ' + school[1].period],
  ]
  return (
    <>
      <h2>Where I&apos;ve been</h2>
      <div className="rows">
        {rows.map(([name, text], i) => (
          <button
            data-row={i}
            key={i}
            style={{ '--role': '#' + roleColors[i].toString(16) } as CSSProperties}
          >
            <strong>{name}</strong>
            {text}
          </button>
        ))}
      </div>
      <Prompt n={1} />
    </>
  )
}
function Sentence() {
  return (
    <>
      <h2>How AI reads me</h2>
      <p className="sentence" role="group" aria-label="Choose a word with the arrow keys">
        {profile.intro.split(' ').map((part, i) => (
          <Fragment key={i}>
            {i ? ' ' : null}
            <button
              data-word={i}
              aria-pressed={attention.query === i}
              tabIndex={attention.query === i ? 0 : -1}
            >
              {words[i]}
            </button>
            {part.slice(words[i].length)}
          </Fragment>
        ))}
      </p>
      <p>
        These windows are the 144 attention heads inside{' '}
        <a href={'https://huggingface.co/' + attention.model + '/tree/' + attention.revision}>
          {attention.model}
        </a>
        . I ran the model on this sentence. Touch a word to see which heads light up.
      </p>
      <Prompt n={2} />
    </>
  )
}
function Skills() {
  return (
    <>
      <h2>What I work with</h2>
      <div className="skills" role="group" aria-label="Skills. Use the arrows to move between them.">
        {skillsData.map((group) => (
          <div key={group.title}>
            <h3>{group.title}</h3>
            <p>
              {group.skills.map((s, i) => (
                <Fragment key={i}>
                  {i ? ' ' : null}
                  <span>
                    {s}
                    {i + 1 < group.skills.length ? ',' : ''}
                  </span>
                </Fragment>
              ))}
            </p>
          </div>
        ))}
      </div>
    </>
  )
}
function About() {
  return (
    <>
      <h2>When the laptop&apos;s shut</h2>
      <p>
        I&apos;ve been{' '}
        <button data-shape="0" aria-pressed="true">
          lifting
        </button>{' '}
        for five years. I like how honest it is. The weight goes up or it doesn&apos;t. I&apos;m into{' '}
        <button data-shape="1" aria-pressed="false">
          combat sports
        </button>{' '}
        too, and the UFC is the one sport I&apos;ll stay up late for.
      </p>
      <p>
        I&apos;m fascinated by{' '}
        <button data-shape="2" aria-pressed="false">
          people
        </button>{' '}
        and why we do what we do. It&apos;s a big reason my projects are about trust, like an AI that
        waits for your yes or one that can&apos;t make up a number. It&apos;s also why I enjoy talking
        with people who don&apos;t write code and working out what they need.
      </p>
      <p>
        On a free weekend I&apos;m{' '}
        <button data-shape="3" aria-pressed="false">
          hiking
        </button>
        ,{' '}
        <button data-shape="4" aria-pressed="false">
          exploring a city
        </button>
        , or at a{' '}
        <button data-shape="5" aria-pressed="false">
          techno night
        </button>
        . I&apos;d take a few close friends over a big contact list, but I still love meeting someone new
        along the way.
      </p>
    </>
  )
}
function Morning() {
  return (
    <>
      <h2>It&apos;s morning. Say hi.</h2>
      <p>
        I&apos;m looking for an AI or software engineering job, and I&apos;ll move for the right one.
      </p>
      <p className="links">
        <a className="go" href={me.emailHref}>
          {me.email}
        </a>
      </p>
      <p className="links">
        <a href={me.linkedin}>LinkedIn</a>
        <a href={me.github}>GitHub</a>
        <a href={me.resumeUrl}>Résumé</a>
      </p>
      <Prompt n={11} />
    </>
  )
}
export function Case({ p, n, detail = false }: { p: Project; n: number; detail?: boolean }) {
  const Tag = detail ? 'h1' : 'h2'
  return (
    <>
      <Tag>{p.title}</Tag>
      <p>{p.summary}</p>
      {goals[n] && (
        <button type="button" className="go action requires-js">
          {goals[n]}
        </button>
      )}
      <Prompt n={n} />
      {!detail && <p className="by">{p.shortTools}</p>}
      <p className="links">
        {!detail && (
          <a href={'/projects/' + p.slug + '/'} data-case={p.slug}>
            How I built it
          </a>
        )}
        {p.live && <a href={p.live}>{n === 5 ? 'Play the real ones' : 'Try it'}</a>}
        <a href={p.github}>Code</a>
        {detail && <span className="by">{p.year}</span>}
      </p>
    </>
  )
}
const sliders: Record<number, [string, number, number]> = {
  0: ['Lights. Use the arrows to move and Space to switch on a window.', 144, 1],
  2: ['Attention head. Use the arrows to explore.', 144, attention.head + 1],
  4: ['Sweep the checker', 100, 0],
  5: ['Paddle. Use left and right to play.', 100, 50],
  7: ['Squat depth. Pull the hips down and up or use the arrow keys.', 100, 0],
}
export function Scene({ n, children }: { n: number; children: ReactNode }) {
  const slider = sliders[n]
  return (
    <section className="scene" id={ids[n]} data-scene={n} style={{ '--sky': skies[n] } as CSSProperties}>
      {n === 3 && <span id="work" />}
      <div className="frame">
        <div className="copy">{children}</div>
        <div className="drawing">
          {(n === 1 || n === 6) && (
            <div
              tabIndex={0}
              className="hit phone-only requires-js"
              role="slider"
              aria-label={
                n === 1
                  ? 'Calendar. Move between months with the arrows and press Space to cycle roles.'
                  : 'Choose a pillar with the arrows. Press Space to remove or replace it.'
              }
              aria-valuemin={1}
              aria-valuemax={n === 1 ? 84 : 3}
              aria-valuenow={n === 1 ? 8 : 2}
            />
          )}
          {slider && (
            <div
              className="hit requires-js"
              tabIndex={0}
              role="slider"
              aria-label={slider[0]}
              aria-valuemin={n === 0 || n === 2 ? 1 : 0}
              aria-valuemax={slider[1]}
              aria-valuenow={slider[2]}
              aria-orientation={n === 7 ? 'vertical' : 'horizontal'}
            />
          )}
          <div className="visual-labels" aria-hidden="true">
            {n === 1 && (
              <>
                <div className="calendar phone-only">
                  {[...'JFMAMJJASOND'].map((m, j) => (
                    <span key={j} style={{ left: j - 5.5 + 'em', top: '-3.84em' }}>
                      <b>{m}</b>
                    </span>
                  ))}
                  {Array.from({ length: 7 }, (_, j) => (
                    <span className="cal-year" key={j} style={{ top: j - 3 + 'em' }}>
                      <b>{2020 + j}</b>
                    </span>
                  ))}
                  {calendar.map(
                    (roles, j) =>
                      !roles.length && (
                        <span
                          className="empty"
                          key={j}
                          style={{ left: (j % 12) - 5.5 + 'em', top: Math.floor(j / 12) - 3 + 'em' }}
                        />
                      ),
                  )}
                </div>
                {timeline.map((t, i) => (
                  <span
                    className="bar-label"
                    key={i}
                    style={{ top: 10 + i * 19 + '%', left: ((t.year - 2020.4) / 6.2) * 100 + '%' }}
                  >
                    {t.label}
                  </span>
                ))}
                {[2021, 2022, 2023, 2024, 2025, 2026].map((y) => (
                  <span className="year" key={y} style={{ left: ((y - 2020.4) / 6.2) * 100 + '%' }}>
                    {y}
                  </span>
                ))}
              </>
            )}
            {n === 7 && (
              <span className="angle">
                <strong>157°</strong>knee angle
              </span>
            )}
            {n === 8 && (
              <>
                <span className="gpu">GPU</span>
                <span className="cpu">CPU</span>
                <span className="finish">23</span>
              </>
            )}
          </div>
        </div>
      </div>
    </section>
  )
}
export function Story() {
  return (
    <>
      <Scene n={0}>
        <Greeting />
      </Scene>
      <Scene n={1}>
        <Timeline />
      </Scene>
      <Scene n={2}>
        <Sentence />
      </Scene>
      {projectsData.map((p, i) => (
        <Scene key={p.slug} n={i + 3}>
          <Case n={i + 3} p={p} />
        </Scene>
      ))}
      <Scene n={9}>
        <Skills />
      </Scene>
      <Scene n={10}>
        <About />
      </Scene>
      <Scene n={11}>
        <Morning />
      </Scene>
    </>
  )
}
