import { MathUtils, Spherical, Vector3 } from "three"
import { cameraPath, pasteKeys, type Key } from "./path"
import { curveEditor } from "./curve"
import { manualCamera } from "./take"
import type { Studio } from "./scene"

const input = (id: string) => document.getElementById(id) as HTMLInputElement
const button = (id: string) => document.getElementById(id) as HTMLButtonElement
const spherical = new Spherical(), offset = new Vector3(), target = new Vector3()

export function cameraEditor(studio: Studio, task: string, icon: (el: HTMLElement, name: string) => void) {
  const {camera, controls, anchor, view} = studio
  const scrub = input("scrub"), duration = input("duration")
  const space = document.getElementById("space") as HTMLSelectElement
  const trajectory = document.getElementById("trajectory") as HTMLSelectElement
  const smoothing = input("smoothing")
  const coordinates = document.getElementById("coordinates") as HTMLDetailsElement
  const fields = coordinates.querySelectorAll("input")
  const fov = input("fov"), preview = button("preview"), add = button("add")
  const track = document.getElementById("keys")!
  const storage = "locolab.camera.v1." + task
  const stored = JSON.parse(localStorage.getItem(storage) || "null")
  const keys: Key[] = stored?.keys ?? []
  duration.value = stored?.duration ?? 8
  trajectory.value = stored?.trajectory ?? "orbit"
  smoothing.value = stored?.smoothing ?? 100
  for (const k of keys) k.relative ??= stored.relative ?? true
  let sample: ReturnType<typeof cameraPath>
  let time = 0, playing = false, seeking = false
  const selection = new Set<Key>()
  let clipboard: Key[] = []
  let rangeStart: Key | undefined
  const curve = curveEditor(keys, selection, anchor, pick, refreshCurve, save)
  const manual = manualCamera(studio, capture, shots => {
    playback(false)
    if (shots) {
      keys.splice(0, keys.length, ...shots)
      time = shots[shots.length - 1].time
      duration.value = String(time)
      view.orbit = input("orbit").checked = false
    }
    rebuild()
  })
  const atPlayhead = () => keys.find(k => Math.abs(k.time - time) < 0.005)
  type Edit = {data: string, time: number}
  const undo: Edit[] = [], redo: Edit[] = []
  let saved = "", savedTime = 0
  function save() {
    const data = JSON.stringify({
      keys, duration: duration.value, trajectory: trajectory.value, smoothing: smoothing.value,
    })
    if (data !== saved) {
      if (saved) undo.push({data: saved, time: savedTime})
      if (undo.length > 64) undo.shift()
      redo.length = 0
      saved = data
    }
    savedTime = time
    button("undo").disabled = !undo.length
    button("redo").disabled = !redo.length
    localStorage.setItem(storage, saved)
  }
  function restore(from: Edit[], to: Edit[]) {
    const edit = from.pop()
    if (!edit) return
    to.push({data: saved, time})
    saved = edit.data
    const path = JSON.parse(saved)
    keys.splice(0, keys.length, ...path.keys)
    duration.value = path.duration
    trajectory.value = path.trajectory
    smoothing.value = path.smoothing
    time = edit.time
    rebuild()
    apply()
  }
  button("undo").onclick = () => restore(undo, redo)
  button("redo").onclick = () => restore(redo, undo)
  // Display LocoLab's Z-up coordinates. Robot offsets use the same world axes.
  const axes = ["x", "z", "y"] as const
  function syncCoordinates() {
    if (!coordinates.open || input("camera").hidden) return
    fields.forEach((field, i) => {
      if (document.activeElement === field) return
      const axis = axes[i % 3]
      const point = i < 3 ? camera.position : controls.target
      const value = (point[axis] - (view.follow ? anchor[axis] : 0)) * (axis === "z" ? -1 : 1)
      const text = String(+value.toFixed(3))
      if (field.value !== text) field.value = text
    })
  }
  function reference(relative: boolean) {
    view.follow = relative
    space.value = relative ? "robot" : "world"
    syncCoordinates()
  }
  function angle() {
    fov.value = String(Math.round(camera.fov))
    input("angle").value = fov.value + "°"
  }
  function display(keepSelection = false) {
    const key = atPlayhead()
    if (!keepSelection) {
      rangeStart = key
      selection.clear()
      if (key) selection.add(key)
    }
    scrub.value = String(time)
    input("time").value = selection.size > 1 ? selection.size + " selected" : time.toFixed(2) + " / " + duration.value + "s"
    add.textContent = key ? "Update key" : "+ Keyframe"
    button("copy").disabled = button("remove").disabled = !selection.size
    curve.select(sample, time)
    keys.forEach((k, i) => track.children[i]?.classList.toggle("selected", selection.has(k)))
  }
  function apply() {
    if (!keys.length) return
    camera.fov = sample(time, anchor, camera.position, controls.target)
    camera.lookAt(controls.target)
    camera.updateProjectionMatrix()
    const next = keys.findIndex(k => k.time > time + .005)
    reference(keys[next < 0 ? keys.length - 1 : Math.max(0, next - 1)].relative)
    angle()
  }
  function playback(on: boolean) {
    playing = on
    seeking = false
    preview.title = on ? "Pause camera path" : "Preview camera path"
    icon(preview, on ? "pause" : "play")
    if (on) {
      view.orbit = input("orbit").checked = false
      if (time >= keys[keys.length - 1].time) time = 0
    }
  }
  function seek(t: number) {
    playback(false)
    savedTime = time = t
    apply()
    display()
  }
  // Only a plain press starts a drag. Modifier clicks leave the playhead in place.
  function pick(key: Key, e?: PointerEvent) {
    if (e?.shiftKey && rangeStart) {
      const a = keys.indexOf(rangeStart), b = keys.indexOf(key)
      selection.clear()
      for (let i = Math.min(a, b); i <= Math.max(a, b); i++) selection.add(keys[i])
    } else if (e?.ctrlKey || e?.metaKey) {
      if (!selection.delete(key)) selection.add(key)
      rangeStart = key
    } else {
      seek(key.time)
      return true
    }
    playback(false)
    display(true)
    return false
  }
  function refreshCurve() {
    sample = cameraPath(keys, trajectory.value === "orbit", +smoothing.value / 100)
    input("smooth-value").value = smoothing.value + "%"
    curve.draw(sample, time)
  }
  function rebuild() {
    playback(false)
    keys.sort((a, b) => a.time - b.time)
    refreshCurve()
    save()
    preview.disabled = keys.length < 2
    button("clear").disabled = !keys.length
    scrub.max = duration.value
    track.replaceChildren()
    for (const key of keys) {
      const dot = document.createElement("button")
      dot.classList.toggle("world", !key.relative)
      const position = () => {
        dot.style.left = (100 * key.time / +duration.value) + "%"
        dot.title = (key.relative ? "Robot" : "World") + " key at " + key.time.toFixed(2) + "s"
      }
      position()
      dot.onpointerdown = e => {
        if (pick(key, e)) dot.setPointerCapture(e.pointerId)
      }
      dot.onpointermove = e => {
        if (!dot.hasPointerCapture(e.pointerId)) return
        const rect = track.parentElement!.getBoundingClientRect()
        const t = Math.round(100 * MathUtils.clamp((e.clientX - rect.left) / rect.width, 0, 1) * +duration.value) / 100
        if (keys.some(k => k !== key && Math.abs(k.time - t) < .01)) return
        key.time = time = t
        position()
        display()
      }
      dot.onlostpointercapture = rebuild
      dot.onclick = e => { if (!e.detail) seek(key.time) }
      track.append(dot)
    }
    display()
  }
  function capture(t: number): Key {
    spherical.setFromVector3(offset.subVectors(camera.position, controls.target))
    target.copy(controls.target)
    if (view.follow) target.sub(anchor)
    return {time: t, relative: view.follow, target: target.toArray(), radius: spherical.radius,
      theta: spherical.theta, phi: spherical.phi, fov: camera.fov}
  }
  add.onclick = () => {
    if (input("path").inert) return
    const key = atPlayhead()
    if (key) Object.assign(key, capture(key.time))
    else keys.push(capture(time))
    rebuild()
  }
  button("copy").onclick = () => {
    clipboard = structuredClone(keys.filter(key => selection.has(key)))
    button("paste").disabled = false
    button("paste").title = `Paste ${clipboard.length} at playhead (Ctrl/⌘ V)`
  }
  button("paste").onclick = () => {
    const pasted = pasteKeys(keys, clipboard, time)
    if (!pasted.length) return alert("Move the playhead earlier. Camera paths are limited to 600 seconds.")
    const end = pasted.at(-1)!.time
    if (end > +duration.value) duration.value = String(Math.ceil(end * 100) / 100)
    rebuild()
    apply()
    for (const key of pasted) selection.add(key)
    display(true)
  }
  button("remove").onclick = () => {
    keys.splice(0, keys.length, ...keys.filter(key => !selection.has(key)))
    rebuild()
  }
  button("clear").onclick = () => {
    if (keys.length && confirm("Clear this camera path?")) {
      keys.length = 0
      time = 0
      rebuild()
    }
  }
  duration.onchange = () => {
    const d = MathUtils.clamp(Math.round(+duration.value * 100) / 100, 1, 600)
    for (const k of keys) k.time = k.time * d / +scrub.max
    time *= d / +scrub.max
    duration.value = String(d)
    rebuild()
  }
  preview.onclick = () => playback(!playing)
  scrub.oninput = () => seek(+scrub.value)
  document.addEventListener("keydown", e => {
    if (input("path").hidden || input("path").inert || e.altKey || document.querySelector(":popover-open") ||
        e.target instanceof HTMLInputElement && e.target.type === "number") return
    if (e.ctrlKey || e.metaKey) {
      const key = e.key.toLowerCase()
      if (!e.shiftKey && (key === "c" || key === "v")) {
        const action = button(key === "c" ? "copy" : "paste")
        if (action.disabled) return
        e.preventDefault()
        if (!e.repeat) action.click()
        return
      }
      if (key !== "z" && key !== "y") return
      e.preventDefault()
      button(key === "y" || e.shiftKey ? "redo" : "undo").click()
      return
    }
    if (e.key === "Delete" || e.key === "Backspace") {
      e.preventDefault()
      if (!e.repeat) button("remove").click()
      return
    }
    if (e.target instanceof HTMLInputElement && e.target !== scrub || e.target instanceof HTMLSelectElement) return
    if (e.key !== "ArrowLeft" && e.key !== "ArrowRight") return
    e.preventDefault()
    const next = e.key === "ArrowLeft" ? keys.slice().reverse().find(k => k.time < time - .005)
                                      : keys.find(k => k.time > time + .005)
    if (next) seek(next.time)
  })
  fov.oninput = () => {
    playback(false)
    camera.fov = +fov.value
    camera.updateProjectionMatrix()
    angle()
  }
  input("orbit").onchange = () => { playback(false); view.orbit = input("orbit").checked }
  space.onchange = () => { playback(false); reference(space.value === "robot") }
  smoothing.oninput = () => { refreshCurve(); apply() }
  smoothing.onchange = save
  trajectory.onchange = () => { refreshCurve(); apply(); save() }
  coordinates.ontoggle = syncCoordinates
  fields.forEach((field, i) => {
    field.onfocus = () => playback(false)
    field.onkeydown = e => {
      if (e.key === "Enter" || e.key.toLowerCase() === "k") {
        e.stopPropagation()
        field.blur()
        if (e.key !== "Enter") add.click()
      }
    }
    field.onchange = () => {
      const axis = axes[i % 3]
      const point = i < 3 ? camera.position : controls.target
      if (field.value) point[axis] = +field.value * (axis === "z" ? -1 : 1) + (view.follow ? anchor[axis] : 0)
      controls.update()
    }
    field.onblur = syncCoordinates
  })
  button("home").onclick = () => { playback(false); reference(true); studio.home(); angle() }
  button("wide").onclick = () => {
    playback(false)
    reference(false)
    view.orbit = input("orbit").checked = false
    studio.wide()
    angle()
  }
  controls.addEventListener("start", () => playback(false))
  controls.addEventListener("change", syncCoordinates)
  reference(keys[0]?.relative ?? true)
  rebuild()
  return (dt: number, clipTime: number | null) => {
    if (manual(dt)) {
      if (playing) playback(false)
      return false
    }
    if (clipTime !== null && input("sync").checked && keys.length >= 2) {
      playback(false)
      time = Math.min(+duration.value, clipTime)
      seeking = true
    }
    if (!playing && !seeking) return false
    if (playing) time = Math.min(+duration.value, time + dt)
    apply()
    display()
    if (time >= +duration.value) playback(false)
    seeking = false
    return true
  }
}
