import {
  coverage,
  errors,
  schedules,
  jobs,
  pose,
  type Game,
  type Job,
  type Squat,
  type Phase,
} from '@/lib/examples'
import { useReading } from './ExampleState'

function describe(slug: string, state: Map<string, unknown>) {
  switch (slug) {
    case 'apiloom': {
      const phase = (state.get('api') as Phase) ?? 'review'
      return {
        review: '2 reads · 0 writes attempted',
        sending: '2 reads · 1 write pending',
        confirmed: '3 reads · 1 write confirmed',
        unknown: '2 reads · 1 write unconfirmed',
      }[phase]
    }
    case 'civicpulse': {
      const failed = errors((state.get('draft') as number[]) ?? [18, 5, 240])
      return failed.filter((x) => !x).length + ' of ' + failed.length + ' quantities verified'
    }
    case 'arcade-game': {
      const game = state.get('game') as Game | undefined
      return (game?.bricks.filter(Boolean).length ?? 55) + ' bricks left'
    }
    case 'news-verify': {
      const [year, cost] = coverage((state.get('sources') as boolean[]) ?? [true, true, true])
      return 'Sources for year · ' + year + ' / cost · ' + cost
    }
    case 'form-eval-app': {
      const squat = state.get('squat') as Squat | undefined
      const d = pose(squat?.depth ?? 0).angle
      return squat?.down
        ? 'Extend another ' + Math.floor(156 - d) + '°'
        : 'Bend another ' + Math.floor(d - 94) + '°'
    }
    default: {
      const [fifo, shortest, oracle] = schedules((state.get('jobs') as Job[]) ?? jobs)
      return 'FIFO ' + fifo.time + ' · Shortest ' + shortest.time + ' · Oracle ' + oracle.time
    }
  }
}
export function Reading({ slug }: { slug: string }) {
  const reading = useReading((state) => describe(slug, state))
  return (
    <p className="reading">
      <strong>{reading}</strong>
    </p>
  )
}
