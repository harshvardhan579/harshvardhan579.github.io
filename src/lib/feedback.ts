export function feedback() {
  let audio: AudioContext | undefined
  let enabled = false
  function tick(low = false, speed = 0, frequency?: number) {
    if (!enabled) return
    navigator.vibrate?.(low ? 8 : 4)
    if (!audio) return
    const tone = audio.createOscillator()
    const gain = audio.createGain()
    const now = audio.currentTime
    const pitch = (frequency ?? (low ? 345 : 815)) + Math.min(140, Math.abs(speed) * 20)
    tone.frequency.setValueAtTime(pitch, now)
    tone.frequency.exponentialRampToValueAtTime(pitch * 0.6, now + 0.025)
    gain.gain.setValueAtTime(0, now)
    gain.gain.linearRampToValueAtTime(low ? 0.045 : 0.026, now + 0.002)
    gain.gain.exponentialRampToValueAtTime(0.0001, now + 0.038)
    tone.connect(gain).connect(audio.destination)
    tone.start(now)
    tone.stop(now + 0.04)
  }
  function toggle() {
    enabled = !enabled
    if (enabled && window.AudioContext) {
      audio ??= new AudioContext()
      void audio.resume()
    }
    tick()
  }
  return { tick, toggle, enabled: () => enabled, dispose: () => audio?.close() }
}
