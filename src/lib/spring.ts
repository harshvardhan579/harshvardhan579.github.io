// Closed form of a critically damped spring. Retargeting preserves velocity,
// even when a frame takes longer than expected or the user reverses direction.
export class Spring {
  velocity = 0
  target: number

  constructor(public value = 0) {
    this.target = value
  }

  jump(value: number) {
    this.target = this.value = value
    this.velocity = 0
  }

  step(seconds: number, frequency = 25) {
    const distance = this.value - this.target
    const impulse = this.velocity + frequency * distance
    const decay = Math.exp(-frequency * seconds)
    this.value = this.target + (distance + impulse * seconds) * decay
    this.velocity = (this.velocity - frequency * impulse * seconds) * decay
    const active = Math.abs(this.value - this.target) > 0.0006 || Math.abs(this.velocity) > 0.015
    if (!active) this.jump(this.target)
    return active
  }
}

export function loop(draw: (seconds: number) => boolean) {
  let frame = 0
  let last = 0
  function tick(now: number) {
    frame = 0
    const seconds = last ? Math.max(0, now - last) / 1000 : 1 / 60
    last = now
    if (draw(seconds)) start()
    else last = 0
  }
  function start() {
    if (!frame) frame = requestAnimationFrame(tick)
  }
  function stop() {
    cancelAnimationFrame(frame)
    frame = last = 0
  }
  return { start, stop }
}

export const clamp = (x: number) => Math.min(1, Math.max(0, x))
export const bell = (x: number) => Math.exp(-0.5 * x * x)
export const reduced = () => matchMedia('(prefers-reduced-motion: reduce)').matches
