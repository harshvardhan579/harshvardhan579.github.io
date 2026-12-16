import { useState } from 'react'
import { skillsData } from '@/data/skills'
import { projectsData } from '@/data/projects'
import { academicProjectsData } from '@/data/academicProjects'
import { experienceData } from '@/data/experience'
import { heat } from '@/lib/heat'

const work = [
  ...projectsData,
  ...academicProjectsData,
  ...experienceData.map((j) => ({ ...j, title: j.company + ' · ' + j.role })),
]
const aliases: Record<string, string[]> = {
  'LLM APIs (OpenAI / Anthropic)': ['OpenAI API', 'GPT Integration', 'GPT-4o'],
  'Structured Outputs (Pydantic)': ['Pydantic'],
  'Pydantic Contracts': ['Pydantic'],
  'Kafka / Event Queues': ['Kafka'],
  'REST & WebSockets': ['REST', 'WebSockets'],
  'SQLAlchemy / Alembic': ['SQLAlchemy', 'Alembic'],
  'HTML5 Canvas / Web Audio': ['HTML5 Canvas', 'Web Audio API'],
  'Phaser Game Engine': ['Phaser'],
  'Linux / Bash': ['Linux', 'Bash'],
  'Bash / Shell': ['Bash', 'Shell'],
  Docker: ['Docker', 'Docker Compose'],
}
// Match implemented features only. Do not infer usage from alternatives,
// rejected designs, planned improvements or loose substrings (C vs C++).
const evidence: Record<string, RegExp> = {
  Vitest: /\bVitest\b/i,
  'Playwright E2E': /\bPlaywright\b/i,
  'Regression Testing': /\bregression (?:suite|test)|deadline regression/i,
  'Reinforcement Learning (DQN)': /\bDQNs?\b/,
  'RAG Pipelines': /\bRAG\b/,
  'Pydantic Contracts': /\bPydantic\b/,
  'Structured Outputs (Pydantic)': /\bPydantic\b/,
  'Asyncio Concurrency': /\basyncio\b/i,
  'LLM APIs (OpenAI / Anthropic)': /\bOpenAI\b/,
}
const key = (s: string) => s.replace(/ (?:v?\d+(?:\.\d+)*|\(.*?\))$/, '').toLowerCase()
export function uses(skill: string) {
  const names = (aliases[skill] ?? [skill]).map(key)
  return work
    .filter((p) => {
      if (p.technologies.some((t) => names.includes(key(t)))) return true
      if (!('architectureLayers' in p)) return false
      return evidence[skill]?.test(
        JSON.stringify([
          p.category,
          p.summary,
          p.highlights,
          p.whatItDoes,
          p.architectureLayers,
          p.metrics,
        ]),
      )
    })
    .map((p) => p.title)
}
const counts = new Map(skillsData.flatMap((s) => s.skills.map((skill) => [skill, uses(skill)] as const)))
const max = Math.max(...Array.from(counts.values(), (names) => names.length))

export function Skills() {
  const [current, set] = useState({ id: '', skill: '' })
  const names = counts.get(current.skill)
  return (
    <section id="skills">
      <h2>Skills</h2>
      <p className="quiet">
        Colour tracks how many projects and roles use each technology. Point or tap to see where.
      </p>
      <div className="skills">
        {skillsData.map((s) => (
          <div
            id={s.id}
            key={s.id}
            onPointerLeave={(e) => e.pointerType === 'mouse' && set({ id: '', skill: '' })}
            onBlur={() => set({ id: '', skill: '' })}
          >
            <h3>{s.title}</h3>
            <div>
              {s.skills.map((skill) => {
                const n = counts.get(skill)!.length
                return (
                  <button
                    key={skill}
                    onPointerEnter={() => set({ id: s.id, skill })}
                    onFocus={() => set({ id: s.id, skill })}
                    onClick={() => set({ id: s.id, skill })}
                    style={{ color: n ? heat(0.655 + 0.345 * Math.sqrt(n / max)) : undefined }}
                  >
                    {skill}
                  </button>
                )
              })}
            </div>
            <p aria-live="polite" className="quiet usage">
              {s.id === current.id && names ? (
                <>
                  <strong>
                    {current.skill} · {names.length}
                  </strong>{' '}
                  {names.length
                    ? names.join(' · ')
                    : 'No named examples in the project or role descriptions.'}
                </>
              ) : (
                s.description
              )}
            </p>
          </div>
        ))}
      </div>
    </section>
  )
}
