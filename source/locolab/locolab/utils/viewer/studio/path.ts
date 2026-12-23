import { MathUtils, Spherical, Vector3 } from "three"

export interface Key {
  time: number
  target: number[]
  radius: number
  theta: number
  phi: number
  fov: number
  relative: boolean
}

// The clipboard is in timeline order. Preserve spacing, even after a duration change.
export function pasteKeys(keys: Key[], clipboard: Key[], time: number) {
  const pasted = clipboard.map(k => ({...k, target: [...k.target], time: time + (k.time - clipboard[0].time)}))
  if (pasted.at(-1)!.time > 600) return []
  const keep = keys.filter(k => !pasted.some(p => Math.abs(k.time - p.time) < .005))
  keys.splice(0, keys.length, ...keep, ...pasted)
  return pasted
}

// Match velocity across unevenly spaced keys without overshooting a zoom or a hold.
function tangent(left: number, right: number) {
  return left * right > 0 ? 2 * left * right / (left + right) : 0
}

// Smooth short input jitter without blending across a change of reference frame.
export function simplifyTake(samples: Key[]) {
  for (let i = 1; i < samples.length; i++) {
    const prev = samples[i - 1], turn = samples[i].theta - prev.theta
    samples[i].theta = prev.theta + Math.atan2(Math.sin(turn), Math.cos(turn))
  }
  samples = samples.map((k, i) => {
    const a = samples[i - 1], b = samples[i + 1]
    if (!a || !b || a.relative !== k.relative || b.relative !== k.relative || b.time - a.time > .6) return k
    const u = (k.time - a.time) / (b.time - a.time)
    const smooth = (x: number, y: number, z: number) => (y + MathUtils.lerp(x, z, u)) / 2
    return {...k, theta: smooth(a.theta, k.theta, b.theta), phi: smooth(a.phi, k.phi, b.phi),
      radius: smooth(a.radius, k.radius, b.radius), fov: smooth(a.fov, k.fov, b.fov),
      target: k.target.map((v, j) => smooth(a.target[j], v, b.target[j]))}
  })
  // Leave room for a turn even on a short take.
  const minGap = MathUtils.clamp((samples[samples.length - 1].time - samples[0].time) / 3, .45, .9)
  const keep = new Set([0, samples.length - 1])
  for (let i = 1; i < samples.length; i++) {
    if (samples[i].relative !== samples[i - 1].relative) keep.add(i - 1).add(i)
  }
  const ends = [...keep].sort((a, b) => a - b)
  const spans = ends.slice(1).map((end, i) => [ends[i], end])
  while (spans.length) {
    const [from, to] = spans.pop()!
    const a = samples[from], b = samples[to]
    let split = Math.abs(b.theta - a.theta) >= Math.PI ? Math.floor((from + to) / 2) : from
    let worst = .075
    for (let i = from + 1; i < to; i++) {
      const k = samples[i], u = (k.time - a.time) / (b.time - a.time)
      if (k.time - a.time < minGap || b.time - k.time < minGap) continue
      const error = (x: number, y: number, z: number) => Math.abs(y - MathUtils.lerp(x, z, u))
      const delta = Math.max(error(a.theta, k.theta, b.theta), error(a.phi, k.phi, b.phi),
        error(a.fov, k.fov, b.fov) / 50, error(a.radius, k.radius, b.radius) / k.radius,
        ...k.target.map((v, j) => error(a.target[j], v, b.target[j]) / k.radius))
      if (delta > worst) { worst = delta; split = i }
    }
    if (split > from) {
      keep.add(split)
      spans.push([from, split], [split, to])
    }
  }
  return samples.filter((_, i) => keep.has(i))
}

export function cameraPath(keys: Key[], orbit: boolean, smoothing = 1) {
  const spherical = new Spherical()
  let theta = 0
  const shots = keys.map(k => {
    const turn = k.theta - theta
    theta += Math.atan2(Math.sin(turn), Math.cos(turn))
    const target = new Vector3().fromArray(k.target)
    const eye = new Vector3().setFromSpherical(spherical.set(k.radius, k.phi, theta)).add(target)
    return {...k, theta, target, eye}
  })

  let i = 0
  return (time: number, anchor: Vector3, eye: Vector3, target: Vector3) => {
    while (i > 0 && shots[i].time > time) i--
    while (i + 1 < shots.length && shots[i + 1].time < time) i++
    const a = shots[i], b = shots[i + 1] ?? a
    const prev = shots[i - 1], next = shots[i + 2]
    const dt = b.time - a.time
    const u = dt ? MathUtils.clamp((time - a.time) / dt, 0, 1) : 0
    const ease = u * u * (3 - 2 * u)
    function sample(get: (shot: typeof a) => number) {
      if (u === 0) return get(a)
      if (u === 1) return get(b)
      const x = get(a), y = get(b), slope = (y - x) / dt
      const m0 = prev ? tangent((x - get(prev)) / (a.time - prev.time), slope) : 0
      const m1 = next ? tangent(slope, (get(next) - y) / (next.time - b.time)) : 0
      const curve = MathUtils.lerp(x, y, ease) + dt * u * (1 - u) * ((1 - u) * m0 - u * m1)
      return MathUtils.lerp(MathUtils.lerp(x, y, u), curve, smoothing)
    }
    // Resolve each key in the current frame so a tracking shot can become a fixed wide shot.
    function point(out: Vector3, field: "target" | "eye") {
      for (const axis of ["x", "y", "z"] as const) {
        out[axis] = sample(k => k[field][axis] + (k.relative ? anchor[axis] : 0))
      }
    }
    point(target, "target")
    if (orbit) {
      spherical.set(sample(k => k.radius), sample(k => k.phi), sample(k => k.theta))
      eye.setFromSpherical(spherical).add(target)
    } else {
      point(eye, "eye")
    }
    return sample(k => k.fov)
  }
}
