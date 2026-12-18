import { jobs, schedules } from './examples'
import { clamp } from './spring'
import { projectsData } from '@/data/projects'
import data from './attention.json'
export const ids = [
  'top',
  'experience',
  'attention',
  ...projectsData.map((p) => p.slug),
  'skills',
  'about',
  'contact',
]
export const skies = [
  '#0b1029',
  '#0e1840',
  '#142459',
  '#1b2c6c',
  '#2a3179',
  '#413783',
  '#663e88',
  '#8f4280',
  '#b4476c',
  '#f48f62',
  '#ffb87d',
  '#ffdc94',
]
export const roleColors = [0xffd27a, 0xffffff, 0xff9e8a, 0x8fb8ff]
export const timeline = [
  { label: 'RIT', year: 2024 + 7 / 12, count: 21 },
  { label: 'Big Vision', year: 2023 + 4 / 12, count: 3 },
  { label: 'Penn State', year: 2022 + 7 / 12, count: 10 },
  { label: 'Penn State', year: 2020 + 7 / 12, count: 45 },
]
export const words = data.sentence.split(' ').map((w) => w.replace(/[.,]$/, ''))
export function connection(row: ArrayLike<number>, source: number) {
  let best = -1
  for (let j = 0; j < row.length; j++)
    if (Math.abs(source - j) > 1 && (best < 0 || row[j] > row[best])) best = j
  return best
}
export function caption(head: number, word: number, row: ArrayLike<number>) {
  const best = connection(row, word)
  const name = 'Layer ' + (1 + Math.floor(head / 12)) + ', head ' + (1 + (head % 12))
  return (
    name +
    (row[best] < 0.03
      ? ' finds no strong distant link for “' + words[word] + '”.'
      : ' connects “' + words[word] + '” to “' + words[best] + '”.')
  )
}
export function timeAt(progress: number) {
  const minutes = (1420 + Math.round(clamp(progress / 11) * 452)) % 1440
  return (
    (Math.floor(minutes / 60) % 12 || 12) +
    ':' +
    String(minutes % 60).padStart(2, '0') +
    (minutes < 720 ? ' am' : ' pm')
  )
}
export const count = 144
export function random(i: number) {
  const n = Math.sin(i * 982.73 + 7) * 43758.5453
  return n - Math.floor(n)
}

export function lights(saved: string | null) {
  return Array.from({ length: count }, (_, i) =>
    saved && /^[01]{144}$/.test(saved) ? saved[i] === '1' : random(i) < 0.13,
  )
}
export function checkNumbers() {
  const original = Array.from({ length: count }, (_, i) => Math.floor(random(i + 9) * 980) + 1)
  const draft = original.slice()
  for (const i of [17, 38, 55, 74, 92, 109, 126]) draft[i] += 1
  return original.flatMap((n, i) => (n !== draft[i] ? [i] : []))
}
export const wrong = checkNumbers()
export const [fifo, , best] = schedules(jobs)
export const prompts = [
  "It's late. Switch some lights on.",
  'Every window is one month.',
  caption(data.head, data.query, data.row),
  '132 waiting. Nothing moves without you.',
  'Sweep across the windows to check them.',
  'Move to take over the paddle.',
  'Standing on three sources.',
  'Grab the hips and pull down.',
  'First come, first served. Done in ' + fifo.time + ' steps.',
  '',
  '',
  'Thanks for staying up with me.',
]
export const drawings = [
  'lifting',
  'combat sports',
  'people',
  'hiking',
  'exploring a city',
  'techno night',
]
export const plural = (n: number, noun: string) => n + ' ' + noun + (n === 1 ? '' : 's')
export type Actions = { lit: number; approved: number; caught: number; bricks: number; squats: number }
export function recap(a: Actions) {
  const events = [
    a.lit && 'switched on ' + plural(a.lit, 'window'),
    a.approved && 'approved ' + plural(a.approved, 'request'),
    a.caught && 'caught ' + plural(a.caught, 'fake number'),
    a.bricks && 'broke ' + plural(a.bricks, 'brick'),
    a.squats && 'did ' + plural(a.squats, 'squat'),
  ].filter(Boolean)
  if (!events.length) return prompts[11]
  return (
    'Tonight you ' +
    (events.length > 1 ? events.slice(0, -1).join(', ') + ' and ' : '') +
    events.at(-1) +
    '. Thanks for staying up.'
  )
}
export const goals = ['', '', '', 'Let one through', '', '', 'Knock one out', '', 'Pack them better']
