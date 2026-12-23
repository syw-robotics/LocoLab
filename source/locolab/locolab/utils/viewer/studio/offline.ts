import { Spherical, Vector3 } from "three"
import { cameraPath } from "./path"
import { createScene, type Frame, type SceneInfo, type Style } from "./scene"

interface Shot {
  t: number
  position: number[]
  target: number[]
  fov: number
  relative: boolean
}

interface Plan {
  trajectory?: "orbit" | "spline"
  keyframes: Shot[]
  env?: number
  all?: boolean
  scene?: SceneInfo["appearance"] & {layers?: Record<string, Partial<Style> & {
    point_cloud?: boolean, origin?: boolean, frustum?: boolean
  }>}
}

function point(xyz: number[]) {
  if (!Array.isArray(xyz) || xyz.length !== 3 || !xyz.every(Number.isFinite)) {
    throw new Error("Expected a finite [x, y, z] camera coordinate")
  }
  return new Vector3(xyz[0], xyz[2], -xyz[1])
}

export function shotPath({keyframes, trajectory = "orbit"}: Plan) {
  if (!Array.isArray(keyframes) || !keyframes.length || !["orbit", "spline"].includes(trajectory)) {
    throw new Error("Provide keyframes and an orbit or spline trajectory")
  }
  const keys = keyframes.map(({t, position, target, fov, relative}, i) => {
    const aim = point(target)
    const pose = new Spherical().setFromVector3(point(position).sub(aim))
    if (!Number.isFinite(t) || t < 0 || (i && t <= keyframes[i - 1].t) || pose.radius < .001 ||
        !Number.isFinite(fov) || fov < 15 || fov > 85 || typeof relative !== "boolean") {
      throw new Error(`Invalid keyframe ${i}. Check ascending times, position, target, fov (15–85) and relative`)
    }
    return {time: t, target: aim.toArray(), radius: pose.radius, theta: pose.theta, phi: pose.phi, fov, relative}
  })
  return cameraPath(keys, trajectory === "orbit")
}

type Recording = {links: number, step: number, count?: number, cuts: number[] | number[][]}
type Debug = {index: [string, string, number[], number, number[], number][][], data: Float32Array}

// Use the simulation clock for smoothing so arbitrary seeks match sequential playback.
export function motion(data: Float32Array, {links, cuts, step, count = 1}: Recording,
                       {env = 0, all = count > 1, scene}: Partial<Plan> = {}, debug?: Debug) {
  const stride = links * 7
  const size = stride * (all ? count : 1)
  const resets = (count === 1 ? [cuts as number[]] : cuts as number[][]).map(ticks => new Set(ticks))
  const roots: Vector3[] = []
  const alpha = 1 - Math.exp(-step / .13)
  for (let i = 0; i * count * stride < data.length; i++) {
    const p = (i * count + env) * stride
    const root = new Vector3(data[p], data[p + 2], -data[p + 1])
    roots.push(i && !resets[env].has(i) ? root.lerp(roots[i - 1], 1 - alpha) : root)
  }

  // Assemble only the requested pair of frames. Both use this tick's sparse events and sensor hits.
  function interval(i: number, j: number) {
    const start = (i * count + (all ? 0 : env)) * stride
    const pose = data.subarray(start, start + size)
    const batches: Frame["batches"] = []
    const parts = [pose]
    let length = size
    for (const [name, kind, color, opacity, lengths, base] of debug?.index[i] ?? []) {
      const single = !all && lengths.length > 1
      const offset = base + (single ? lengths.slice(0, env).reduce((a, b) => a + b, 0) : 0)
      const n = single ? lengths[env] : lengths.reduce((a, b) => a + b, 0)
      if (!n) continue
      const sensor = name.match(/^(.+)\/(points|origin|frustum)(?:\/|$)/)
      if (sensor) {
        const options = scene?.layers?.[sensor[1]]
        const key = sensor[2] === "points" ? "point_cloud" : sensor[2] as "origin" | "frustum"
        if (options?.[key] === false) continue
      }
      batches.push([name, kind, color, opacity, n])
      parts.push(debug!.data.subarray(offset, offset + n))
      length += n
    }
    const buffer = batches.length ? new Float32Array(length) : pose
    let offset = 0
    if (batches.length) for (const part of parts) { buffer.set(part, offset); offset += part.length }
    const before: Frame = {tick: i, data: buffer, env, all, batches, enabled: {}, sensors: {},
                           revision: 0, epoch: 0, speed: 1, paused: false}

    // A reset holds only that robot and its reference ghost. Other environments keep moving.
    const end = buffer.slice()
    function advance(from: number, src: Float32Array, to: number) {
      for (let k = 0; k < size; k += stride) {
        if (resets[all ? k / stride : env].has(j)) continue
        end.set(src.subarray(to + k, to + k + stride), from + k)
      }
    }
    advance(0, data, start + (j - i) * count * stride)
    offset = size
    for (const [name, kind, , , n] of batches) {
      if (kind === "ghost" && n === size) {
        const next = debug!.index[j].find(b => b[0] === name)
        if (next) advance(offset, debug!.data, next[5] + (all ? 0 : env * stride))
      }
      offset += n
    }
    return {before, frame: {...before, data: end}}
  }

  let pair: ReturnType<typeof interval>
  const anchor = new Vector3()
  return (time: number) => {
    const tick = Math.min(time / step, roots.length - 1)
    const i = Math.floor(tick + 1e-9)
    const j = Math.min(i + 1, roots.length - 1)
    const blend = Math.max(0, tick - i)
    anchor.lerpVectors(roots[i], roots[j], resets[env].has(j) ? 0 : blend)
    if (pair?.before.tick !== i) pair = interval(i, j)
    return {...pair, blend, anchor}
  }
}

export async function offline(info: SceneInfo & Recording & {debug: boolean, enabled?: Frame["enabled"]}, plan: Plan) {
  const sample = shotPath(plan)
  const floats = async (file: string) => new Float32Array(await (await fetch(file)).arrayBuffer())
  const debug = info.debug ? {index: await (await fetch("debug.json")).json(), data: await floats("debug.bin")} : undefined
  const at = motion(await floats("motion.bin"), info, plan, debug)
  const {layers, ...appearance} = plan.scene ?? {}
  const studio = await createScene({...info, appearance})
  const {camera, controls, canvas} = studio
  for (const {name, ghost} of info.layers) {
    studio.styles.set(name, {visible: info.enabled?.[name] ?? false, opacity: ghost ? .3 : 1, ...layers?.[name]})
  }
  studio.applyAppearance()
  studio.view.follow = false
  const gl = canvas.getContext("webgl2")!
  const pixel = new Uint8Array(4)
  return (time: number) => {
    const {before, frame, blend, anchor} = at(time)
    studio.update(frame, before, blend, 0, true)
    camera.fov = sample(time, anchor, camera.position, controls.target)
    camera.lookAt(controls.target)
    camera.updateProjectionMatrix()
    studio.render(0, true)
    // The backdrop always fills the canvas. Reject a lost context before encoding a transparent frame.
    gl.readPixels(0, 0, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, pixel)
    if (gl.isContextLost() || !pixel[3]) throw new Error(`Empty WebGL frame at ${time}s`)
    return canvas.toDataURL("image/png").split(",")[1]
  }
}
