import { createScene, decode, markerColor, themes, type SceneInfo, type Frame, type Studio, type Style, type Theme } from "./scene"
import { cameraEditor } from "./camera"

const $ = (id: string) => document.getElementById(id)!
const input = (id: string) => $(id) as HTMLInputElement
const button = (id: string) => $(id) as HTMLButtonElement
const icons: Record<string, string> = {
  close: "M6 6l12 12M18 6L6 18",
  pause: "M7 5h3v14H7zm7 0h3v14h-3z",
  play: "M7 4l12 8-12 8z",
  reset: "M3 11a9 9 0 1 1 2 7M3 4v7h7",
  history: "M3 12a9 9 0 1 0 2-6L3 9M3 3v6h6m3-2v5l4 2",
  camera: "M4 6h10q2 0 2 2v8q0 2-2 2H4q-2 0-2-2V8q0-2 2-2M16 10l6-4v12l-6-4",
  layers: "M2 8l10-5 10 5-10 5zM2 12l10 5 10-5M2 16l10 5 10-5",
  settings: "M3 7h4m4 0h10M3 17h10m4 0h4M11 7a2 2 0 1 1-4 0 2 2 0 1 1 4 0M17 17a2 2 0 1 1-4 0 2 2 0 1 1 4 0",
  record: "M22 12a10 10 0 1 1-20 0 10 10 0 1 1 20 0M17 12a5 5 0 1 1-10 0 5 5 0 1 1 10 0",
  stop: "M5 5h14v14H5z",
  full: "M3 9V4h5m8 0h5v5m0 6v5h-5m-8 0H3v-5",
  trash: "M4 6h16M9 6V3h6v3M6 6l1 15h10l1-15M10 10v7m4-7v7",
  copy: "M9 9h12v12H9zM15 6V3H3v12h3",
  paste: "M9 5H5v16h14V5h-4M9 3h6v4H9zM9 12h6m-6 4h4",
  undo: "M9 5l-5 5 5 5M4 10h10a6 6 0 0 1 6 6v2",
  redo: "M15 5l5 5-5 5M20 10H10a6 6 0 0 0-6 6v2",
}
function icon(el: HTMLElement, name: string) {
  el.setAttribute("aria-label", el.title)
  if (el.dataset.drawn === name) return
  el.dataset.drawn = name
  const solid = ["play", "pause", "stop"].includes(name) ? 'fill="currentColor"' : ""
  el.querySelector("svg")?.remove()
  el.insertAdjacentHTML("afterbegin", `<svg aria-hidden="true" viewBox="0 0 24 24"><path ${solid} d="${icons[name]}"/></svg>`)
}
document.querySelectorAll<HTMLElement>("[data-icon]").forEach(el => icon(el, el.dataset.icon!))
function status(text: string) {
  $("status").textContent = text
  $("status").hidden = !text
}
const panels = document.querySelectorAll<HTMLButtonElement>("[data-panel]")
const pathPanel = $("camera-path") as HTMLDetailsElement
pathPanel.ontoggle = () => {
  $("path").hidden = !pathPanel.open
  if (pathPanel.open) pathPanel.scrollIntoView({block: "nearest"})
}
button("add").addEventListener("click", () => {
  if (!$("camera").hidden) pathPanel.open = true
})
function openPanel(name = "") {
  $("inspector").hidden = !name
  $("appearance").hidden = name !== "settings" && name !== "layers"
  if (name !== "camera") pathPanel.open = false
  else if ($("path").inert) pathPanel.open = true
  $("panel-title").textContent = ({layers: "Debug layers", camera: "Camera", settings: "Scene"} as Record<string,string>)[name]
  panels.forEach(b => {
    b.setAttribute("aria-pressed", String(b.dataset.panel === name))
    $(b.dataset.panel!).hidden = b.dataset.panel !== name
  })
}
panels.forEach(b => b.onclick = () => openPanel(b.ariaPressed === "true" ? "" : b.dataset.panel))
button("close").onclick = () => openPanel()
button("hide").onclick = () => {
  document.querySelector<HTMLElement>(":popover-open")?.hidePopover()
  document.body.classList.toggle("clean")
}
button("full").onclick = () => document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen()

function appearance(studio: Studio, info: SceneInfo, persist: (message: string) => void) {
  const {defaults, look, applyAppearance} = studio
  const tone = $("tone") as HTMLSelectElement
  const gridStyle = $("grid-style") as HTMLSelectElement
  const terrain = input("terrain-color")
  $("all-row").hidden = info.count === 1
  function save() {
    const changes = Object.entries(look).filter(([key, value]) => defaults[key as keyof typeof defaults] !== value)
    persist("appearance " + JSON.stringify(Object.fromEntries(changes)))
  }
  const sliders = [
    ["exposure", "Exposure", "lighting", "0.25"],
    ["key", "Key light", "lights"], ["fill", "Fill light", "lights"],
    ["rim", "Rim light", "lights"], ["environment", "Environment", "lights"],
    ["roughness", "Roughness", "material"], ["metalness", "Metalness", "material"],
    ["floorRoughness", "Roughness", "floor-material"],
    ["gridSize", "Cell size (m)", "grid-spacing", "0.1", "5"],
    ["gridRadius", "Grid radius (m)", "grid-spacing", "1", "50", "0.25"],
  ] as const
  const refresh = sliders.map(([key, title, group, min, max, step]) => {
    const multiplier = group === "lighting" || group === "lights"
    const row = document.createElement("div")
    row.className = "slider"
    const label = document.createElement("label")
    label.htmlFor = key
    label.textContent = title
    const field = document.createElement("input")
    field.type = "range"
    field.min = min ?? "0"
    field.max = max ?? (multiplier ? "2" : "1")
    field.step = step ?? "0.01"
    const number = field.cloneNode() as HTMLInputElement
    number.type = "number"
    const name = group === "floor-material" ? "Ground " + title.toLowerCase() : title
    number.setAttribute("aria-label", name + " value")
    number.title = name + (multiplier ? " multiplier" : "") + " (" + field.min + "–" + field.max + ")"
    field.id = key
    row.append(label, field, number)
    $(group).append(row)
    const show = () => {
      field.value = String(look[key])
      number.value = look[key].toFixed(2)
    }
    const preview = () => { look[key] = field.valueAsNumber; show(); applyAppearance() }
    field.oninput = preview
    field.onchange = save
    number.onchange = () => {
      if (!number.value) return show()
      field.value = number.value // The range input clamps and rounds both controls identically.
      preview()
      save()
    }
    number.onkeydown = e => {
      if (e.key === "Escape") show()
      if (e.key === "Enter" || e.key === "Escape") number.blur()
    }
    return show
  })
  function display() {
    applyAppearance()
    for (const el of $("themes").children) el.setAttribute("aria-pressed", String(el.textContent === look.theme))
    tone.value = look.tone
    refresh.forEach(show => show())
    input("shadows").checked = look.shadows
    const colors = themes[look.theme]
    terrain.value = look.terrainColor ?? "#" + (info.terrain ? colors.floor : colors.center).toString(16).padStart(6, "0")
    button("terrain-reset").disabled = !look.terrainColor
    input("grid").checked = look.grid
    gridStyle.value = look.gridStyle
    $("grid-range").hidden = !look.grid
  }
  input("shadows").onchange = () => { look.shadows = input("shadows").checked; save() }
  input("grid").onchange = () => { look.grid = input("grid").checked; display(); save() }
  gridStyle.onchange = () => { look.gridStyle = gridStyle.value as typeof look.gridStyle; applyAppearance(); save() }
  tone.onchange = () => { look.tone = tone.value as typeof look.tone; applyAppearance(); save() }
  terrain.oninput = () => { look.terrainColor = terrain.value; button("terrain-reset").disabled = false; applyAppearance() }
  terrain.onchange = save
  button("terrain-reset").onclick = () => { look.terrainColor = undefined; display(); save() }
  const reset = () => { Object.assign(look, defaults); display() }
  button("restore").onclick = () => { reset(); save() }
  for (const name of Object.keys(themes) as Theme[]) {
    const swatch = document.createElement("button")
    swatch.textContent = name
    const color = document.createElement("span")
    const {center, edge, top} = themes[name]
    const stops = [top ?? center, center, edge].map(c => "#" + c.toString(16).padStart(6,"0"))
    color.style.background = "linear-gradient(160deg," + stops.join(",") + ")"
    swatch.prepend(color)
    swatch.onclick = () => { look.theme = name; display(); save() }
    $("themes").append(swatch)
  }
  display()
  return reset
}

function recording(studio: Studio, task: string) {
  const record = button("record")
  const panel = $("video"), start = button("start-video")
  const [resolution, bitrate, fps] = panel.querySelectorAll("select")
  let recorder: MediaRecorder | undefined
  const mime = "MediaRecorder" in window && ["video/mp4", "video/webm"].find(t => MediaRecorder.isTypeSupported(t))
  if (!mime || !studio.canvas.captureStream) {
    record.disabled = start.disabled = true
    record.title = "Canvas video recording is unavailable"
    return
  }
  record.popoverTargetElement = panel
  const dimensions = () => {
    const {width, height} = studio.canvas
    const scale = +resolution.value ? +resolution.value / Math.min(width, height) : 1
    return [width, height].map(v => 2 * Math.round(v * scale / 2))
  }
  const describe = () => {
    $("video-info").textContent = dimensions().join(" × ") + " · " + mime.split("/")[1].toUpperCase() + " · Auto-download"
  }
  panel.onbeforetoggle = describe
  for (const field of [resolution, bitrate, fps]) {
    const key = "locolab.video." + field.id
    field.value = localStorage.getItem(key) ?? field.value
    field.onchange = () => { localStorage.setItem(key, field.value); describe() }
  }
  record.onclick = () => { if (recorder?.state === "recording") recorder.stop() }
  start.onclick = () => {
    if (recorder) return record.click()
    panel.hidePopover()
    studio.videoSize(...dimensions())
    const stream = studio.canvas.captureStream(+fps.value)
    const chunks: Blob[] = []
    function reset() {
      stream.getTracks().forEach(t => t.stop())
      studio.videoSize()
      recorder = undefined
      record.popoverTargetElement = panel
      record.title = "Video settings (V to record)"
      record.ariaPressed = "false"
      icon(record, "record")
    }
    const failed = () => status("Recording failed. Try a lower resolution or frame rate.")
    try {
      recorder = new MediaRecorder(stream, {mimeType: mime, videoBitsPerSecond: +bitrate.value * 1_000_000})
      recorder.start(1000)
    } catch {
      reset()
      failed()
      return
    }
    status("")
    recorder.ondataavailable = e => { if (e.data.size) chunks.push(e.data) }
    recorder.onerror = failed
    recorder.onstop = () => {
      reset()
      if (!chunks.length) return failed()
      const link = document.createElement("a")
      link.href = URL.createObjectURL(new Blob(chunks, {type: mime}))
      link.download = task + "-" + Date.now() + "." + mime.split("/")[1]
      link.click()
      setTimeout(() => URL.revokeObjectURL(link.href), 30000)
    }
    record.popoverTargetElement = null
    record.title = "Stop video (V)"
    record.ariaPressed = "true"
    icon(record, "stop")
  }
}

function layerStyle(panel: HTMLElement, layer: SceneInfo["layers"][number], style: Style, save: (patch: object) => void) {
  const row = document.createElement("div")
  row.className = "row"
  const swatches = document.createElement("div")
  swatches.className = "colors"
  const colors = Object.entries(layer.colors ?? {})
  const multi = colors.length > 1
  const defaults = colors.map(([key, rgb]) => {
    const color = markerColor(rgb, layer.kind === "velocity", layer.name.includes("height_scan"))
    return [key, "#" + color.getHexString()] as const
  })
  if (!defaults.length) defaults.push(["", layer.ghost ? "#3c9aff" : "#9099aa"])
  const refresh = defaults.map(([key, original]) => {
    const input = document.createElement("input")
    input.type = "color"
    if (multi) {
      const label = document.createElement("label")
      label.textContent = key[0].toUpperCase() + key.slice(1).replaceAll("_", " ")
      label.append(input)
      swatches.append(label)
    } else {
      input.setAttribute("aria-label", layer.sensor ? "Point color" : "Color")
      row.append(input)
    }
    input.oninput = () => {
      if (multi) (style.colors ??= {})[key] = input.value
      else style.color = input.value
    }
    input.onchange = () => save(multi ? {colors: style.colors} : {color: style.color})
    return () => { input.value = style.colors?.[key] ?? style.color ?? original }
  })
  if (multi) panel.append(swatches)
  if (layer.kind !== "push") {
    row.insertAdjacentHTML("beforeend", '<input type="range" aria-label="Opacity" min="0" max="100"><output></output>')
    const opacity = row.querySelector<HTMLInputElement>('[type="range"]')!
    const output = row.querySelector("output")!
    const show = () => {
      opacity.value = String(Math.round(style.opacity * 100))
      output.value = opacity.value + "%"
    }
    opacity.oninput = () => { style.opacity = +opacity.value / 100; show() }
    opacity.onchange = () => save({opacity: style.opacity})
    refresh.push(show)
  }
  panel.append(row)
  const reset = document.createElement("button")
  reset.textContent = "Reset"
  reset.title = "Restore original style"
  row.append(reset)
  const display = () => refresh.forEach(show => show())
  const restore = () => {
    style.color = style.colors = undefined
    style.opacity = layer.ghost ? .3 : 1
    display()
  }
  reset.onclick = () => {
    restore()
    save({color: null, colors: {}, opacity: style.opacity})
  }
  display()
  return restore
}

function layers(info: SceneInfo, studio: Studio, send: (msg: string) => void, persist: (msg: string) => void) {
  $("empty").hidden = info.layers.length !== 0
  return info.layers.map((layer, index) => {
    const {name, ghost, sensor, kind} = layer
    const saved = kind === "terrain" ? undefined : info.layerSettings[name]
    const style: Style = {visible: false, opacity: kind === "push" ? 1 : saved?.opacity ?? (ghost ? 0.3 : 1),
                          color: saved?.color ?? undefined, colors: saved?.colors}
    studio.styles.set(name, style)
    const panel = document.createElement("div")
    const title = ghost ? "Motion ghost" : name.replace(/^(command|event)\//, "").replaceAll("_", " ")
    const caption = title[0].toUpperCase() + title.slice(1)
    panel.innerHTML = `<label><span></span><input type="checkbox"></label>
      <div class="options"></div><div class="style" hidden></div>`
    panel.querySelector("span")!.textContent = caption
    panel.title = name
    const visible = panel.querySelector("input")!
    const options = panel.querySelector<HTMLElement>(".options")!
    const controls = panel.querySelector<HTMLElement>(".style")!
    visible.setAttribute("aria-label", caption)
    const save = (settings: object) => persist("layer " + index + " " + JSON.stringify(settings))
    const restore = kind === "terrain" ? undefined : layerStyle(controls, layer, style, save)
    const switches = new Map<string, HTMLInputElement>()
    const display = () => {
      options.hidden = !style.visible || !$("replay").hidden
      controls.hidden = !style.visible || !!sensor && !switches.get("point_cloud")!.checked
    }
    const command = (key: string, value: boolean) => {
      if (!$("replay").hidden) return
      send("debug " + index + " " + key + " " + Number(value))
      save({[key]: value})
    }
    visible.onchange = () => {
      style.visible = visible.checked
      display()
      command("visible", style.visible)
    }
    if (sensor) {
      for (const key of ["point_cloud", "origin", ...(sensor === "camera" ? ["frustum"] : [])]) {
        const label = document.createElement("label")
        label.textContent = key.replace("_"," ")
        const box = document.createElement("input")
        box.type = "checkbox"
        box.onchange = () => { display(); command(key, box.checked) }
        label.append(box)
        options.append(label)
        switches.set(key, box)
      }
    }
    $("terms").append(panel)
    return (frame?: Frame) => {
      if (!frame) restore?.()
      style.visible = visible.checked = frame?.enabled[name] ?? false
      switches.forEach((box, key) => box.checked = frame?.sensors[name][key] ?? key === "point_cloud")
      display()
    }
  })
}

async function main() {
  const info: SceneInfo = await (await fetch("scene.json")).json()
  $("task").textContent = info.task
  const studio = await createScene(info)
  studio.canvas.ondblclick = () => document.body.classList.remove("clean")
  recording(studio, info.task)
  const direct = cameraEditor(studio, info.task, icon)
  const env = $("env") as HTMLSelectElement
  for (let i = 0; i < info.count; i++) env.add(new Option("Env " + i, String(i)))
  const speed = $("speed") as HTMLSelectElement
  for (const v of info.speeds) speed.add(new Option((v < 1 ? "1/" + (1 / v) : v) + "×", String(v)))
  const url = new URL("stream", location.href)
  url.protocol = location.protocol === "https:" ? "wss:" : "ws:"
  const socket = new WebSocket(url)
  socket.binaryType = "arraybuffer"
  const feedback = $("save-status")
  feedback.textContent = info.project ? "Auto-save · Project" : "Auto-save · Cache"
  button("project").hidden = info.project
  const persist = (message: string) => {
    if (socket.readyState !== WebSocket.OPEN) {
      feedback.textContent = "Not saved · Disconnected"
      return
    }
    feedback.textContent = "Saving…"
    socket.send(message)
  }
  button("project").onclick = () => persist("project")
  button("clear-settings").onclick = () => {
    const location = button("project").hidden ? "project" : "cache"
    if (confirm(`Clear saved Scene and Layers for ${info.task} in this ${location}? Camera paths are kept.`)) persist("clear")
  }
  const resetScene = appearance(studio, info, persist)
  const send = (msg: string) => { if (socket.readyState === WebSocket.OPEN) socket.send(msg) }
  const sync = layers(info, studio, send, persist)
  let latest: Frame | undefined, prev: Frame | undefined, shown: Frame | undefined
  let received = 0, last = performance.now(), seconds = 0
  let history: Frame[] = [], bytes = 0
  let replay = false, playing = false, seek = false
  const clip = input("clip")
  const clipTime = (index: number) => (history[index].tick - history[0].tick) * info.step
  const compatible = (a: Frame, b: Frame) => a.env === b.env && a.all === b.all && a.epoch === b.epoch
  function controls(frame: Frame) {
    const state = replay ? "Replay" : frame.paused ? "Paused" : "Live"
    $("state").textContent = state
    $("state").dataset.live = String(state === "Live")
    env.value = String(frame.env)
    $("env-menu").textContent = (frame.all ? "All · " : "") + "Env " + frame.env
    speed.value = String(frame.speed)
    input("all").checked = frame.all
    button("play").title = frame.paused ? "Play (Space)" : "Pause (Space)"
    icon(button("play"), frame.paused ? "play" : "pause")
    sync.forEach(f => f(frame))
  }
  function toggleReplay(on: boolean) {
    if (!latest || on && history.length < 2) return
    replay = on
    playing = false
    $("replay").hidden = $("sync-row").hidden = !on
    button("history").ariaPressed = String(on)
    env.disabled = speed.disabled = input("all").disabled = button("play").disabled = button("reset").disabled = on
    if (on) {
      seconds = 0
      clip.max = String(history.length - 1)
      clip.value = "0"
      seek = true
      const recorded = new Set(history.flatMap(frame => frame.batches.map(batch => batch[0])))
      info.layers.forEach(({name, link}, i) => {
        const panel = $("terms").children[i]
        const available = link != null || [...recorded].some(id => id === name || id.startsWith(name + "/"))
        panel.querySelector("input")!.disabled = !available
        panel.querySelector<HTMLElement>(".options")!.hidden = true
        panel.setAttribute("title", available ? name : "No samples in this replay. Enable this layer before recording.")
      })
    } else {
      for (const panel of $("terms").children) {
        panel.querySelector("input")!.disabled = false
        panel.removeAttribute("title")
      }
      history = []
      bytes = 0
      controls(latest)
    }
    $("state").textContent = on ? "Replay" : latest.paused ? "Paused" : "Live"
    $("state").dataset.live = String(!on && !latest.paused)
  }
  button("history").onclick = () => toggleReplay(!replay)
  button("live").onclick = () => toggleReplay(false)
  button("clip-play").onclick = () => {
    if (+clip.value === history.length - 1) seconds = 0
    playing = !playing
  }
  clip.oninput = () => { playing = false; seconds = clipTime(+clip.value); seek = true }
  env.onchange = () => send("env " + env.value)
  input("all").onchange = () => send("all " + Number(input("all").checked))
  speed.onchange = () => send("speed " + speed.value)
  button("play").onclick = () => send(latest?.paused ? "play" : "pause")
  button("reset").onclick = () => send("reset")
  window.onkeydown = e => {
    if ((e.target instanceof HTMLInputElement && e.target.type === "number") || e.altKey || e.ctrlKey || e.metaKey) return
    if (e.key === "Escape" && document.querySelector(":popover-open")) return
    if (e.key === "Escape") {
      openPanel()
      document.body.classList.remove("clean")
    }
    const shortcut = ({" ": replay ? "clip-play" : "play", h: "hide", k: "add", f: "home", r: "reset", v: "start-video"} as Record<string,string>)[e.key.toLowerCase()]
    if (shortcut) { e.preventDefault(); if (!e.repeat) button(shortcut).click() }
    if (e.key === "c") openPanel("camera")
    if (e.key === "l") openPanel("layers")
  }
  socket.onclose = () => {
    status("Disconnected · Reconnecting…")
    setTimeout(async function reconnect() {
      try {
        const res = await fetch("scene.json")
        if (res.ok) { location.reload(); return }
      } catch { /* server is restarting */ }
      setTimeout(reconnect, 1800)
    }, 1800)
  }
  socket.onmessage = e => {
    if (typeof e.data === "string") {
      if (e.data === "cleared") {
        resetScene()
        sync.forEach(f => f())
        feedback.textContent = button("project").hidden ? "Project cleared" : "Cache cleared"
      } else if (e.data === "project saved") {
        button("project").hidden = true
        feedback.textContent = "Saved to project"
      } else {
        feedback.textContent = e.data === "saved" ? "Saved to cache" : "Could not save settings"
      }
      return
    }
    const frame = decode(e.data)
    if (!latest) status("")
    prev = latest && compatible(latest, frame) ? latest : undefined
    latest = frame
    received = performance.now()
    if (replay) return
    if (!prev) { history = []; bytes = 0 }
    if (!prev || frame.tick !== prev.tick) {
      history.push(frame)
      bytes += frame.data.byteLength
      while (history.length > 1 && (bytes > 96 * 1024 ** 2 || clipTime(history.length - 1) > 30 || history.length > 1800)) {
        bytes -= history.shift()!.data.byteLength
      }
    } else if (history.length) {
      bytes += frame.data.byteLength - history[history.length - 1].data.byteLength
      history[history.length - 1] = frame
    }
    button("history").disabled = history.length < 2
    if (!prev || frame.revision !== prev.revision) controls(frame)
  }
  rendererLoop()
  function rendererLoop() {
    requestAnimationFrame(rendererLoop)
    const now = performance.now()
    const dt = (now - last) / 1000
    last = now
    if (!latest) return
    let frame = latest, before = prev, alpha = Math.min(1, Math.max(0, (now - received) / 20))
    let pathTime: number | null = null
    if (replay) {
      const end = clipTime(history.length - 1)
      if (playing) seconds = Math.min(seconds + dt, end)
      if (playing || seek) pathTime = seconds
      if (seconds >= end) playing = false
      let index = +clip.value
      if (seconds < clipTime(index)) index = 0
      while (index < history.length - 1 && clipTime(index + 1) <= seconds) index++
      clip.value = String(index)
      before = history[index]
      frame = history[index + 1] ?? before
      alpha = before === frame ? 1 : (seconds - clipTime(index)) / (clipTime(index + 1) - clipTime(index))
      if (!alpha) frame = before
      input("clip-time").value = seconds.toFixed(2) + " / " + end.toFixed(2) + "s"
      button("clip-play").title = playing ? "Pause replay" : "Play replay"
      icon(button("clip-play"), playing ? "pause" : "play")
    }
    studio.update(frame, before, alpha, dt, seek || !shown || !compatible(shown, frame))
    const directed = direct(dt, pathTime)
    studio.render(dt, directed)
    shown = frame
    seek = false
  }
}
export { offline } from "./offline"

if (location.hash !== "#offline") main().catch(error => { status("Could not open Studio · " + error.message); console.error(error) })
