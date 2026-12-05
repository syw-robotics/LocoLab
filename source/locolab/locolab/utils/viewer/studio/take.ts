import { Vector3 } from "three"
import { simplifyTake, type Key } from "./path"
import type { Studio } from "./scene"

// Preview and recording share the same controls. A take stores poses, not input events.
export function manualCamera(studio: Studio, capture: (t: number) => Key, finish: (keys?: Key[]) => void) {
  const {camera, controls} = studio
  const take = document.getElementById("take") as HTMLButtonElement
  const cancel = document.getElementById("cancel-take")!
  const timeline = document.getElementById("path")!
  const speed = document.getElementById("move-speed") as HTMLInputElement
  const speedValue = document.getElementById("move-speed-value")!
  const speedKey = "locolab.camera.moveSpeed"
  speed.value = localStorage.getItem(speedKey) ?? speed.value
  const showSpeed = () => speedValue.textContent = speed.value + "×"
  speed.oninput = showSpeed
  speed.onchange = () => localStorage.setItem(speedKey, speed.value)
  showSpeed()
  const pressed = new Set<string>()
  const move = new Vector3(), right = new Vector3()
  let samples: Key[] = [], start = 0
  function active(on: boolean) {
    timeline.inert = on
    document.getElementById("take-help")!.hidden = cancel.hidden = !on
    document.getElementById("path-help")!.hidden = document.getElementById("edit-curve")!.hidden = on
    take.ariaPressed = String(on)
    take.textContent = on ? "Stop & use" : "Record path"
    for (const id of ["duration", "trajectory", "smoothing"]) {
      (document.getElementById(id) as HTMLInputElement).disabled = on
    }
  }
  function timestamp() {
    return Math.min(600, Math.round((performance.now() - start) / 10) / 100)
  }
  function stop(save: boolean) {
    active(false)
    if (save) {
      const t = Math.max(1, timestamp())
      if (samples[samples.length - 1].time !== t) samples.push(capture(t))
      finish(simplifyTake(samples))
    } else finish()
    samples = []
  }
  take.onclick = () => {
    if (samples.length) return stop(true)
    active(true)
    start = performance.now()
    samples.push(capture(0))
  }
  cancel.onclick = () => stop(false)
  document.addEventListener("keydown", e => {
    if (e.ctrlKey || e.metaKey || e.altKey || e.repeat || e.isComposing) return
    if (samples.length && e.key === "Escape") { e.stopPropagation(); stop(false); return }
    if (!["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE"].includes(e.code)) return
    if (e.target instanceof HTMLInputElement && e.target.type === "number" ||
        e.target instanceof HTMLSelectElement || document.querySelector(":popover-open")) return
    e.stopPropagation()
    e.preventDefault()
    pressed.add(e.code)
  })
  window.addEventListener("keyup", e => pressed.delete(e.code))
  window.addEventListener("blur", () => pressed.clear())
  const axis = (a: string, b: string) => Number(pressed.has(a)) - Number(pressed.has(b))
  return (dt: number) => {
    if (pressed.size) {
      camera.getWorldDirection(move)
      right.crossVectors(move, camera.up).normalize()
      move.multiplyScalar(axis("KeyW", "KeyS")).addScaledVector(right, axis("KeyD", "KeyA"))
      move.y += axis("KeyE", "KeyQ")
      move.normalize().multiplyScalar(controls.getDistance() * .55 * speed.valueAsNumber * Math.min(.1, dt))
      camera.position.add(move)
      controls.target.add(move)
    }
    if (!samples.length) return pressed.size > 0
    const last = samples[samples.length - 1].time
    if (last === 600) return true
    const t = timestamp()
    if (t === 600 || t - last >= .2) {
      samples.push(capture(t))
      document.getElementById("time")!.textContent = t === 600 ? "Limit reached · 600s" : "Recording · " + t.toFixed(1) + "s"
    }
    return true
  }
}
