import { useState } from 'react'
import { experienceData } from '@/data/experience'
import { educationData } from '@/data/education'
import { academicProjectsData as builds } from '@/data/academicProjects'
import { Line, Paragraphs, Words, Earlier } from './Lines'
import { heat, tone } from '@/lib/heat'

function interval(period: string) {
  const [start, end] = period.split(' — ').map((s, i) => {
    if (!s.includes(' ')) return Number(s)
    const [month, year] = s.split(' ')
    return Number(year) + ('JanFebMarAprMayJunJulAugSepOctNovDec'.indexOf(month) / 3 + i) / 12
  })
  return { start, end }
}
const axis = (year: number) => ((year - 2020) / 6) * 100 + '%'
const bars = builds.map((p) => interval(p.period))
// Separate overlapping coursework on subtracks, including identical date ranges.
const tracks: number[] = []
const levels = bars.map(({ start, end }) => {
  let lane = tracks.findIndex((t) => end <= t)
  if (lane < 0) lane = tracks.length
  tracks[lane] = start
  return lane
})
function bar({ start, end }: ReturnType<typeof interval>) {
  return {
    left: axis(start),
    width: axis(2020 + end - start),
    backgroundColor: heat(0.32 + (0.62 * (end - 2020)) / 6),
  }
}
function Range({ period }: { period: string }) {
  return (
    <span className="lane" aria-hidden="true">
      <i style={bar(interval(period))} />
    </span>
  )
}
function Degree({ index }: { index: number }) {
  const d = educationData[index]
  return (
    <Line
      id={index ? 'bachelors' : 'masters'}
      title={d.institution}
      hint={
        <>
          {index ? 'BS' : 'MS'}, {d.major}, <span className="quiet">{d.period}</span>
        </>
      }
      lane={<Range period={d.period} />}
    >
      <p>
        {d.degree} · {d.location}
      </p>
      <p>{d.focus}</p>
      {d.coursework && <Words items={d.coursework} />}
    </Line>
  )
}
function Job({ index }: { index: number }) {
  const j = experienceData[index]
  return (
    <Line
      id={index ? 'penn-state' : 'big-vision'}
      title={j.company}
      hint={
        <>
          {j.role}, <span className="quiet">{j.period}</span>
        </>
      }
      lane={<Range period={j.period} />}
    >
      <p className="quiet">
        {j.type} · {j.location}
      </p>
      <p>{j.summary}</p>
      <Paragraphs items={j.bullets} />
      {j.verifiedMetrics?.map((m) => (
        <p key={m.label}>
          <strong>{m.value}</strong> {m.label}
        </p>
      ))}
      <Words items={j.technologies} />
    </Line>
  )
}
export function Timeline() {
  const [selected, setSelected] = useState(-1)
  return (
    <section className="timeline" aria-label="Education and experience">
      <Degree index={0} />
      <Job index={0} />
      <Job index={1} />
      <Degree index={1} />
      <Line
        id="academic"
        title={builds.length + ' earlier builds'}
        hint={
          <span className="quiet">
            {builds.at(-1)?.year} — {builds[0].year}
          </span>
        }
        lane={
          <span
            className="lane builds"
            onPointerLeave={() => setSelected(-1)}
            onPointerCancel={() => setSelected(-1)}
            onPointerMove={(e) => {
              const r = e.currentTarget.getBoundingClientRect()
              const year = 2020 + ((e.clientX - r.x) / r.width) * 6
              const level = ((e.clientY - r.y) / r.height) * tracks.length
              const dist = bars.map(
                ({ start, end }, i) =>
                  Math.abs((start + end) / 2 - year) + Math.abs(level - levels[i] - 0.5) * 0.07,
              )
              const i = dist.indexOf(Math.min(...dist))
              if (i !== selected) {
                tone(1500 - i * 55)
                setSelected(i)
              }
            }}
          >
            {bars.map((b, i) => (
              <i
                key={i}
                data-selected={selected === i}
                style={{
                  ...bar(b),
                  top: (100 * levels[i]) / tracks.length + '%',
                  height: 90 / tracks.length + '%',
                }}
              />
            ))}
            {selected >= 0 && (
              <span className="preview">
                {builds[selected].title} · {builds[selected].period}
              </span>
            )}
          </span>
        }
      >
        <Earlier nested />
      </Line>
      <div className="axis quiet" aria-hidden="true">
        <div>
          {[2020, 2021, 2022, 2023, 2024, 2025, 2026].map((y) => (
            <span key={y} style={{ left: axis(y) }}>
              {y}
            </span>
          ))}
        </div>
      </div>
    </section>
  )
}
