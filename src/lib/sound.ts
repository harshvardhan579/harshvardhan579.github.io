// All voices share a pentatonic scale. A short attack keeps a fast sweep soft.
export const pitch = (key: number) =>
  196 * 2 ** (([0, 3, 5, 7, 10][((key % 5) + 5) % 5] + 12 * Math.floor(key / 5)) / 12)
export class Sound {
  enabled = false
  private context?: AudioContext
  private output?: GainNode
  private last = -Infinity
  toggle() {
    if (!window.AudioContext) return
    const ac = (this.context ??= new AudioContext())
    void ac.resume()
    this.enabled = !this.enabled
    const now = ac.currentTime
    if (this.enabled) {
      this.output = ac.createGain()
      this.output.gain.value = 0.65
      this.output.connect(ac.destination)
      this.phrase([0, 2, 4, 7])
    } else if (this.output) {
      this.output.gain.setTargetAtTime(0, now, 0.012)
      const old = this.output
      setTimeout(() => old.disconnect(), 180)
    }
  }
  note(key: number, level = 0.058, tail = 0.54, delay = 0) {
    const ac = this.context
    if (!this.enabled || !ac || !this.output) return
    const t = ac.currentTime + delay
    if (!delay && t - this.last < 0.03) return
    if (!delay) this.last = t
    const f = pitch(key)
    for (const [ratio, gain, duration] of [
      [1, 1, tail],
      [2, 0.21, tail * 0.58],
      [3, 0.046, tail * 0.23],
    ]) {
      const osc = ac.createOscillator(),
        env = ac.createGain()
      osc.frequency.value = f * ratio
      env.gain.setValueAtTime(0, t)
      env.gain.linearRampToValueAtTime(level * gain * Math.min(1, 630 / f), t + 0.009)
      env.gain.exponentialRampToValueAtTime(0.00008, t + duration)
      osc.connect(env).connect(this.output)
      osc.start(t)
      osc.stop(t + duration + 0.01)
    }
  }
  phrase(keys: number[], beat = 0.094, tail = 0.85) {
    keys.forEach((n, i) => this.note(n, 0.063, tail, 0.012 + i * beat))
  }
  close() {
    void this.context?.close()
  }
}
