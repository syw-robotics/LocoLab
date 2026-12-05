import { Spherical, Vector3 } from "three"
import type { cameraPath, Key } from "./path"

// Orthographic projections use simulation axes. Freeze the reference while dragging.
export function curveEditor(keys: Key[], selection: Set<Key>, anchor: Vector3,
                            pick: (key: Key, e?: PointerEvent) => boolean, rebuild: () => void, save: () => void) {
  const panel = document.getElementById("curve-editor")!
  const toggle = document.getElementById("edit-curve") as HTMLButtonElement
  const plane = document.getElementById("plane") as HTMLSelectElement
  const svg = document.querySelector<SVGSVGElement>("#curve")!
  const frame = new Vector3(), eye = new Vector3(), target = new Vector3()
  const basis = {x: new Vector3(1, 0, 0), y: new Vector3(0, 0, -1), z: new Vector3(0, 1, 0)}
  let originX = 0, originY = 0, scale = 1
  let drag: {key: Key, start: Vector3, x: number, y: number} | undefined
  const axis = (i: number) => basis[plane.value[i] as keyof typeof basis]
  function draw(sample: ReturnType<typeof cameraPath>, time: number) {
    toggle.disabled = keys.length < 2
    if (toggle.disabled) panel.hidden = true
    toggle.ariaPressed = String(!panel.hidden)
    if (panel.hidden) return
    if (!drag) frame.copy(anchor)
    const path: number[][] = [], handles: number[][] = []
    const x = axis(0), y = axis(1)
    keys.forEach((k, i) => {
      const steps = i ? Math.min(16, Math.ceil(1500 / keys.length)) : 1
      for (let j = 1; j <= steps; j++) {
        const t = i ? keys[i - 1].time + (k.time - keys[i - 1].time) * j / steps : k.time
        sample(t, frame, eye, target)
        path.push([eye.dot(x), -eye.dot(y)])
      }
      handles.push(path[path.length - 1])
    })
    if (!drag) {
      const xs = path.map(p => p[0]), ys = path.map(p => p[1])
      const left = Math.min(...xs), top = Math.min(...ys)
      const width = Math.max(...xs) - left, height = Math.max(...ys) - top
      scale = Math.min(448 / Math.max(.5, width), 106 / Math.max(.5, height))
      originX = 250 - (left + width / 2) * scale
      originY = 70 - (top + height / 2) * scale
    }
    const px = (x: number) => x * scale + originX, py = (y: number) => y * scale + originY
    svg.innerHTML = '<path d="M' + path.map(([x, y]) => px(x) + ',' + py(y)).join(' L') + '"/>' +
      handles.map(([x, y], i) => `<circle data-i="${i}" cx="${px(x)}" cy="${py(y)}" r="5"><title>${keys[i].time.toFixed(2)}s</title></circle>`).join("") +
      '<rect width="16" height="16" rx="8" x="-8" y="-8"/>'
    select(sample, time)
  }
  function select(sample: ReturnType<typeof cameraPath>, time: number) {
    if (panel.hidden) return
    keys.forEach((key, i) => svg.children[i + 1].classList.toggle("selected", selection.has(key)))
    sample(time, frame, eye, target)
    const x = eye.dot(axis(0)) * scale + originX, y = -eye.dot(axis(1)) * scale + originY
    svg.lastElementChild!.setAttribute("transform", `translate(${x} ${y})`)
  }
  toggle.onclick = () => { panel.hidden = !panel.hidden; rebuild() }
  plane.onchange = rebuild
  svg.onpointerdown = e => {
    if (!(e.target instanceof SVGCircleElement)) return
    const key = keys[Number(e.target.dataset.i)]
    if (!pick(key, e)) return
    const start = new Vector3().setFromSphericalCoords(key.radius, key.phi, key.theta)
    drag = {key, start, x: e.clientX, y: e.clientY}
    svg.setPointerCapture(e.pointerId)
  }
  svg.onpointermove = e => {
    if (!drag || !svg.hasPointerCapture(e.pointerId)) return
    const {key, start, x, y} = drag
    const units = 500 / svg.getBoundingClientRect().width / scale
    const delta = start.clone().addScaledVector(axis(0), (e.clientX - x) * units)
      .addScaledVector(axis(1), (y - e.clientY) * units)
    const pose = new Spherical().setFromVector3(delta)
    if (pose.radius < .15 || pose.radius > 120) return
    Object.assign(key, pose)
    rebuild()
    pick(key)
  }
  svg.onlostpointercapture = () => { drag = undefined; rebuild(); save() }
  return {draw, select}
}
