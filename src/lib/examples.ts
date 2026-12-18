import { clamp } from './spring'

export type Job = [number, number]
export const jobs: Job[] = [
  [3, 8],
  [7, 4],
  [2, 6],
  [8, 5],
  [4, 11],
  [5, 3],
  [6, 14],
  [2, 5],
]
export function schedules(batch: Job[]) {
  const order = batch.map((_, i) => i)
  function place(ids: number[], mask?: number) {
    const load = [0, 0]
    const blocks = ids
      .map((i) => {
        const lane = mask === undefined ? Number(load[0] > load[1]) : (mask >> i) & 1
        const start = load[lane],
          duration = batch[i][lane]
        load[lane] += duration
        return { i, lane, start, duration }
      })
      .sort((a, b) => a.i - b.i)
    return { blocks, time: Math.max(...load) }
  }
  const fifo = place(order)
  const shortest = place([...order].sort((a, b) => Math.min(...batch[a]) - Math.min(...batch[b])))
  let oracle = place(order, 0)
  for (let mask = 1; mask < 2 ** batch.length; mask++) {
    const test = place(order, mask)
    if (test.time < oracle.time) oracle = test
  }
  return [fifo, shortest, oracle]
}

type Point = [number, number]
export function pose(depth: number) {
  const d = clamp(depth)
  const ankle: Point = [178, 190]
  const hip: Point = [178 - 34 * d, 88 + 54 * d]
  const dx = hip[0] - ankle[0],
    dy = hip[1] - ankle[1],
    length = Math.hypot(dx, dy)
  // Two fixed 52-unit bones whose intersection gives the forward knee.
  const bend = Math.sqrt(52 ** 2 - (length / 2) ** 2) / length
  const knee: Point = [ankle[0] + dx / 2 - dy * bend, ankle[1] + dy / 2 + dx * bend]
  const angle = (2 * Math.asin(length / 104) * 180) / Math.PI
  function offset(p: Point, angle: number, distance: number): Point {
    return [p[0] + Math.sin(angle) * distance, p[1] - Math.cos(angle) * distance]
  }
  const shoulder = offset(hip, 0.09 + d * 0.72, 52),
    head = offset(shoulder, 0.09 + d * 0.72, 19)
  const elbow = offset(shoulder, 3.2 - 1.8 * d, 28)
  const wrist = offset(elbow, 2.7 - 1.3 * d, 27)
  return { ankle, hip, knee, angle, shoulder, head, elbow, wrist }
}
export type Squat = { down: boolean; reps: number; depth: number }
export function squat(prev: Squat, depth: number) {
  const angle = pose(depth).angle
  const complete = prev.down && angle > 155
  return { depth, down: angle < 95 || (prev.down && !complete), reps: prev.reps + Number(complete) }
}
