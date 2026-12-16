import { clamp } from './spring'
const scales = [
  [0xe6f1ed, 0xa9dfcf, 0x4fbfa8, 0x3497a9, 0x395d9c, 0x2a1b3d],
  [0x17151f, 0x382a54, 0x395d9c, 0x3497a9, 0x60ceac, 0xdef5e5],
]
export function rgb(v: number, dark = false) {
  const stops = scales[Number(dark)]
  const x = clamp(v) * 5,
    i = Math.min(4, Math.floor(x)),
    f = x - i
  return [16, 8, 0].map((shift) =>
    Math.round(((stops[i] >> shift) & 255) * (1 - f) + ((stops[i + 1] >> shift) & 255) * f),
  )
}
export function heat(v: number) {
  return 'light-dark(rgb(' + rgb(v) + '),rgb(' + rgb(v, true) + '))'
}
export function onHeat(v: number) {
  return 'light-dark(' + (v > 0.64 ? 'white' : '#0c0b10') + ',' + (v > 0.54 ? '#0c0b10' : 'white') + ')'
}
export function tone(pitch: number) {
  document.dispatchEvent(new CustomEvent('pitch', { detail: pitch }))
}
