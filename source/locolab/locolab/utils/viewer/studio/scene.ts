import * as T from "three"
import { OrbitControls } from "three/addons/controls/OrbitControls.js"
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js"
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js"

export interface SceneInfo {
  robot: string
  terrain: string | null
  gridEnv: number | null
  count: number
  links: number
  extent: number
  task: string
  appearance: Partial<ReturnType<typeof sceneDefaults>>
  project: boolean
  layerSettings: Record<string, {opacity?: number, color?: string | null, colors?: Record<string, string>}>
  step: number
  speeds: number[]
  layers: {name: string, ghost: boolean, sensor: string | null, link?: number,
           kind?: "terrain" | "velocity" | "push", colors?: Record<string, number[]>}[]
}

export interface Frame {
  tick: number
  revision: number
  env: number
  all: boolean
  epoch: number
  speed: number
  paused: boolean
  enabled: Record<string, boolean>
  sensors: Record<string, Record<string, boolean>>
  batches: [string, string, number[], number, number][]
  data: Float32Array
}

export function decode(packet: ArrayBuffer): Frame {
  const n = new DataView(packet).getUint32(0, true)
  const frame = JSON.parse(new TextDecoder().decode(new Uint8Array(packet, 4, n)))
  frame.data = new Float32Array(packet, 4 + n)
  return frame
}

export const themes = {
  Pearl: {center: 0xfdfdfe, edge: 0xeeeef2, top: null, floor: 0xacaeb3, line: 0x858994,
          shade: 0.17, light: 0.45, key: 0xfffcf7, rim: 0xe4efff},
  Onyx:  {center: 0x111316, edge: 0x000000, top: 0x010102, floor: 0x0d0e10, line: 0x737b87,
          shade: 0.72, light: 0.32, key: 0xf9f9f9, rim: 0xe6e6e6},
  Sky:   {center: 0xdeeaf2, edge: 0xa7bece, top: 0x98b5cd, floor: 0x80909b, line: 0x90a4b2,
          shade: 0.19, light: 0.42, key: 0xf9fcff, rim: 0xd7e9fa},
  Sand:  {center: 0xf8f2e9, edge: 0xcebdab, top: 0xdfd0bf, floor: 0xa59a8e, line: 0xb99f86,
          shade: 0.18, light: 0.42, key: 0xfff6eb, rim: 0xffefdf},
}
export type Theme = keyof typeof themes
const tones = {Neutral: T.NeutralToneMapping, ACES: T.ACESFilmicToneMapping, Linear: T.LinearToneMapping}
export function sceneDefaults(extent: number, terrain: boolean) {
  return {
    theme: "Pearl" as Theme, tone: "Neutral" as keyof typeof tones,
    exposure: 1, key: 1, fill: 1, rim: 1, environment: 1, roughness: 0.54, metalness: 0.02,
    floorRoughness: 0.92,
    shadows: true, terrainColor: undefined as string | undefined,
    grid: !terrain, gridRadius: 10, gridSize: extent > 1.1 ? 1 : 0.5, gridStyle: "square" as "square" | "cross",
  }
}
export type Style = {color?: string, colors?: Record<string, string>, opacity: number, visible: boolean}

export function markerColor(rgb: number[], velocity: boolean, scan: boolean) {
  // Velocity arrows use linear RGB in Viser. The other markers and pickers use sRGB.
  const color = new T.Color().setRGB(rgb[0] / 255, rgb[1] / 255, rgb[2] / 255,
    velocity ? T.LinearSRGBColorSpace : T.SRGBColorSpace)
  if (scan && color.getHex() === 0x3333e5) color.setHex(0x3467d8)
  return color
}

export function layerColor(layer: SceneInfo["layers"][number], name: string, style: Style) {
  if (layer.kind === "terrain" || layer.sensor && !name.startsWith("/points/", layer.name.length)) return
  if (!layer.colors) return style.color
  const key = layer.kind === "velocity" ? name.slice(layer.name.length + 1, name.lastIndexOf("/"))
                                       : name.slice(name.lastIndexOf("/") + 1)
  return style.colors?.[key] ?? style.color
}

const p = new T.Vector3(), q = new T.Quaternion(), s = new T.Vector3()
const m = new T.Matrix4(), nextP = new T.Vector3(), nextQ = new T.Quaternion()
const one = new T.Vector3(1, 1, 1)
const axis = new T.Vector3(0, 1, 0)

function pose(data: Float32Array, i: number, prev?: Float32Array, t = 1) {
  p.fromArray(data, i)
  q.fromArray(data, i + 3)
  if (prev && t < 1) {
    p.lerp(nextP.fromArray(prev, i), 1 - t)
    q.slerp(nextQ.fromArray(prev, i + 3), 1 - t)
  }
}

function setupLight(scene: T.Scene, renderer: T.WebGLRenderer) {
  const room = new RoomEnvironment()
  // Keep the bright left panels away from cubemap seams, then undo the tilt for lighting.
  room.rotation.z = 0.24
  room.position.applyEuler(room.rotation)
  scene.environmentRotation.z = -room.rotation.z
  const pmrem = new T.PMREMGenerator(renderer)
  scene.environment = pmrem.fromScene(room).texture
  room.dispose()
  pmrem.dispose()
  const key = new T.DirectionalLight()
  const rim = new T.DirectionalLight()
  // Diffuse fill reaches back faces without adding another specular highlight.
  const fill = new T.AmbientLight()
  rim.position.set(-2, 3, -4)
  key.castShadow = true
  key.shadow.mapSize.set(1024, 1024)
  key.shadow.camera.near = 0.1
  key.shadow.normalBias = 0.003
  key.shadow.blurSamples = 12
  scene.add(key, key.target, rim, fill)
  return {key, rim, fill}
}

// A full-canvas background is captured with the scene by MediaRecorder.
function backdrop(scene: T.Scene) {
  const material = new T.ShaderMaterial({
    uniforms: {center: {value: new T.Color()}, edge: {value: new T.Color()}, zenith: {value: new T.Vector4()}},
    depthWrite: false, depthTest: false,
    vertexShader: `varying vec2 coord;
      void main() { coord = position.xy; gl_Position = vec4(coord, 0., 1.); }`,
    fragmentShader: `varying vec2 coord;
      uniform vec3 center, edge;
      uniform vec4 zenith;
      void main() {
        float r = length((coord - vec2(.16 * zenith.a, .18)) * vec2(.66, .88));
        vec3 base = mix(center, edge, smoothstep(0., 1.35, r));
        float rise = smoothstep(-.2, 1., coord.y - .13 * coord.x);
        gl_FragColor = vec4(mix(base, zenith.rgb, rise * zenith.a), 1.);
        #include <colorspace_fragment>
      }`,
  })
  const sky = new T.Mesh(new T.PlaneGeometry(2, 2), material)
  sky.frustumCulled = false
  sky.renderOrder = -10
  scene.add(sky)
  return material.uniforms
}

function gridMaterial(root: T.Vector3) {
  return new T.ShaderMaterial({
    transparent: true, depthWrite: false, side: T.DoubleSide, forceSinglePass: true,
    polygonOffset: true, polygonOffsetFactor: -0.25, polygonOffsetUnits: -1,
    uniforms: {
      ink: {value: new T.Color()}, root: {value: root},
      size: {value: 1}, radius: {value: 10}, crosses: {value: false},
    },
    vertexShader: `varying vec2 world;
      void main() {
        vec4 pos = modelMatrix * vec4(position, 1.);
        world = pos.xz;
        gl_Position = projectionMatrix * (modelViewMatrix * vec4(position, 1.));
      }`,
    fragmentShader: `varying vec2 world;
      uniform vec3 ink, root;
      uniform float size, radius;
      uniform bool crosses;
      void main() {
        vec2 uv = world / size;
        vec2 edge = abs(fract(uv + .5) - .5);
        vec2 d = edge / max(fwidth(uv), vec2(.0001));
        float line = 1. - smoothstep(.15, 1.12, min(d.x, d.y));
        if (crosses) line *= 1. - smoothstep(.10, .13, max(edge.x, edge.y));
        float fade = smoothstep(max(0., radius - 5.25 * size), radius, distance(world, root.xz));
        gl_FragColor = vec4(ink, .27 * line * (1. - fade));
        #include <colorspace_fragment>
      }`,
  })
}

function groundMaterial(terrain: boolean) {
  const material = new T.MeshPhysicalMaterial({
    flatShading: terrain, side: terrain ? T.DoubleSide : T.FrontSide,
    // The flat floor shares its depth with the contact shadows and grid.
    transparent: !terrain, depthWrite: terrain,
  })
  // Roll off ground highlights before tone mapping. Scale RGB together to preserve the tint.
  material.onBeforeCompile = shader => {
    shader.fragmentShader = shader.fragmentShader.replace("#include <opaque_fragment>", `
      outgoingLight = totalDiffuse + totalSpecular / (1. + 5. * max3(totalSpecular));
      #ifdef TONE_MAPPING
        float peak = max3(outgoingLight) * toneMappingExposure;
        if (peak > .6) {
          float excess = peak - .6;
          outgoingLight *= (.6 + .35 * excess / (.35 + excess)) / peak;
        }
      #endif
      #include <opaque_fragment>
    `)
  }
  return material
}

export function applyGroundMaterial(material: T.MeshPhysicalMaterial, look: ReturnType<typeof sceneDefaults>,
                                    defaults: ReturnType<typeof sceneDefaults>, terrain: boolean) {
  const colors = themes[look.theme]
  material.color.set(look.terrainColor ?? (terrain ? colors.floor : colors.center))
  // Keep the room's bright rectangular light panels out of the glossy end of the range.
  material.roughness = T.MathUtils.lerp(.45, 1, look.floorRoughness)
  material.specularIntensity = 1 - look.floorRoughness
  // Fade in gloss over the seamless backdrop on uncolored planes.
  material.opacity = terrain || look.terrainColor ? 1 : Math.max(0, defaults.floorRoughness - look.floorRoughness)
}

function floor(scene: T.Scene, size: number, count: number, material: T.MeshPhysicalMaterial, lines: T.ShaderMaterial) {
  // Smaller triangles keep world-space grid coordinates stable as the camera moves.
  const plane = new T.PlaneGeometry(220, 220, 16, 16)
  const surface = new T.Mesh(plane, material)
  surface.renderOrder = -1
  surface.rotation.x = -Math.PI / 2
  const shade = new T.Mesh(plane, new T.ShadowMaterial({depthWrite: false}))
  shade.rotation.x = -Math.PI / 2
  shade.receiveShadow = true
  const grid = new T.Mesh(plane, lines)
  grid.rotation.x = -Math.PI / 2
  grid.renderOrder = 1
  // Draw a small contact patch per robot in one pass, independent of the grid.
  const contacts = new T.InstancedMesh(new T.PlaneGeometry(3 * size, 3 * size), new T.ShaderMaterial({
    transparent: true, depthWrite: false, uniforms: {opacity: {value: 0}, size: {value: size}},
    vertexShader: `varying vec2 coord;
      varying float lift;
      uniform float size;
      void main() {
        vec3 root = instanceMatrix[3].xyz;
        coord = position.xy / size;
        lift = clamp(root.y / size, 0., 1.6);
        gl_Position = projectionMatrix * modelViewMatrix * vec4(root.x + position.x, 0., root.z - position.y, 1.);
      }`,
    fragmentShader: `varying vec2 coord;
      varying float lift;
      uniform float opacity;
      void main() {
        float a = opacity * exp(-5. * dot(coord, coord) / (.58 + lift)) * (1. - .55 * lift);
        gl_FragColor = vec4(0., 0., 0., a);
      }`,
  }), count)
  contacts.frustumCulled = false
  contacts.instanceMatrix.setUsage(T.DynamicDrawUsage)
  scene.add(surface, shade, contacts, grid)
  return {surface, grid, shade, contacts}
}

type Part = {link: number, mesh: T.InstancedMesh}
export function parts(asset: T.Group, count: number, parent: T.Object3D, override?: T.Material) {
  const result: Part[] = []
  const converted = new Set<T.BufferAttribute | T.InterleavedBufferAttribute>()
  asset.traverse(obj => {
    if (!(obj instanceof T.Mesh)) return
    const [, index] = obj.name.split("_")
    const g = obj.geometry as T.BufferGeometry
    const mat = obj.material as T.MeshStandardMaterial
    if (!override) {
      if (!g.attributes.normal) g.computeVertexNormals()
      mat.flatShading = false
      // Interpret source MJCF and untextured DAE colors as display RGB.
      // Different links can share a glTF color accessor as well as a material.
      const rgb = g.attributes.color
      if (rgb && !converted.has(rgb)) {
        converted.add(rgb)
        const color = new T.Color()
        for (let i = 0; i < rgb.count; i++) {
          color.fromBufferAttribute(rgb, i).convertSRGBToLinear()
          rgb.setXYZ(i, color.r, color.g, color.b)
        }
      }
      if (!rgb && !mat.map && !mat.userData.studioColor) {
        mat.color.convertSRGBToLinear()
        mat.userData.studioColor = true
      }
    }
    const mesh = new T.InstancedMesh(g, override ?? mat, count)
    mesh.castShadow = !override
    mesh.frustumCulled = false
    mesh.instanceMatrix.setUsage(T.DynamicDrawUsage)
    mesh.visible = false
    parent.add(mesh)
    result.push({link: Number(index), mesh})
  })
  return result
}

function updateRobot(items: Part[], links: number, data: Float32Array, offset: number, count: number,
                     prev?: Float32Array, t = 1) {
  for (const {link, mesh} of items) {
    mesh.visible = count > 0
    mesh.count = count
    for (let j = 0; j < count; j++) {
      pose(data, offset + 7 * (j * links + link), prev, t)
      mesh.setMatrixAt(j, m.compose(p, q, one))
    }
    if (mesh.instanceMatrix.count > 1) mesh.instanceMatrix.addUpdateRange(0, count * 16)
    mesh.instanceMatrix.needsUpdate = true
  }
}

const shapes = {
  shaft: new T.CylinderGeometry(1, 1, 1, 12).rotateX(Math.PI / 2).translate(0, 0, 0.5),
  head: new T.ConeGeometry(1, 1, 12).rotateX(Math.PI / 2).translate(0, 0, 0.5),
  box: new T.BoxGeometry(),
  point: new T.IcosahedronGeometry(1, 1),
}

// Bake the profile width into the mesh. Only length varies with speed in the shared Viser scales.
function arrowPart(width: number, profile: number[][]) {
  return new T.LatheGeometry(profile.map(([r, z]) => new T.Vector2(width * r, z)), 64).rotateX(Math.PI / 2)
}
const arrow = {
  shaft: arrowPart(.22, [[0, 0], [.75, 0], [.94, .005], [1, .015], [1, 1]]),
  head: arrowPart(.34, [[0, 0], [.92, 0], [.98, .008], [1, .025], [.98, .05], [0, 1]]),
}

function scanPoints() {
  const material = new T.ShaderMaterial({
    transparent: true, depthWrite: false,
    uniforms: {ink: {value: new T.Color()}, opacity: {value: 1}, height: {value: 1}},
    vertexShader: `attribute float radius;
      uniform float height;
      void main() {
        vec4 center = modelViewMatrix * vec4(position, 1.);
        float scale = radius / max(.01, -center.z);
        gl_PointSize = clamp(height * projectionMatrix[1][1] * scale, 3., 40.);
        // Pull the depth toward the eye without shifting the projected hit.
        center.xyz *= 1. - min(1.4 * scale, .1);
        gl_Position = projectionMatrix * center;
      }`,
    fragmentShader: `uniform vec3 ink;
      uniform float opacity;
      void main() {
        float r = length(gl_PointCoord * 2. - 1.);
        float aa = max(.5 * fwidth(r), .001);
        float coverage = 1. - smoothstep(.43 - aa, .43 + aa, r);
        gl_FragColor = vec4(ink, opacity * coverage);
        #include <colorspace_fragment>
      }`,
  })
  return new T.Points(new T.BufferGeometry(), material)
}

type Drawing = T.InstancedMesh<T.BufferGeometry, T.MeshBasicMaterial | T.MeshStandardMaterial> |
               T.Points<T.BufferGeometry, T.ShaderMaterial> |
               T.LineSegments<T.BufferGeometry, T.LineBasicMaterial>

export function styleDebugMaterial(material: T.MeshStandardMaterial, original: T.MeshStandardMaterial, style: Style) {
  material.opacity = style.opacity
  const transparent = style.opacity < 1
  const vertexColors = !style.color && original.vertexColors
  // Three's opaque shader forces alpha to 1 until the program is refreshed.
  if (material.transparent !== transparent || material.vertexColors !== vertexColors) {
    material.transparent = transparent
    material.vertexColors = vertexColors
    material.needsUpdate = true
  }
  if (style.color) material.color.set(style.color)
  else material.color.copy(original.color)
}

export async function createScene(info: SceneInfo) {
  const renderer = new T.WebGLRenderer({antialias: true, preserveDrawingBuffer: false})
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = info.terrain ? T.PCFShadowMap : T.VSMShadowMap
  const canvas = renderer.domElement
  document.body.prepend(canvas)
  const scene = new T.Scene()
  const camera = new T.PerspectiveCamera(40, 1, 0.02, 350)
  const controls = new OrbitControls(camera, canvas)
  controls.enableDamping = true
  controls.minDistance = 0.15
  controls.maxDistance = 120
  const portrait = () => Math.max(1, 0.78 / camera.aspect)
  let recording = false
  const resize = () => {
    if (recording) return
    const old = portrait()
    renderer.setDrawingBufferSize(innerWidth, innerHeight, Math.min(devicePixelRatio, 2))
    camera.aspect = innerWidth / innerHeight
    camera.position.sub(controls.target).multiplyScalar(portrait() / old).add(controls.target)
    camera.updateProjectionMatrix()
  }
  resize()
  window.addEventListener("resize", resize)
  function videoSize(width?: number, height?: number) {
    recording = !!width && !!height
    if (!width || !height) return resize()
    // Freeze the encoded frame dimensions even if the browser window changes.
    renderer.setDrawingBufferSize(width, height, 1)
  }
  const {key: lights, rim, fill} = setupLight(scene, renderer)
  const background = backdrop(scene)
  const world = new T.Group()
  world.rotation.x = -Math.PI / 2 // Z-up simulation space to Three's Y-up camera.
  scene.add(world)
  const loader = new GLTFLoader()
  const [robot, terrain] = await Promise.all([
    loader.loadAsync(info.robot), info.terrain ? loader.loadAsync(info.terrain) : null,
  ])
  const defaults = sceneDefaults(info.extent, !!terrain)
  const gridOrigin = new T.Vector3()
  const lines = gridMaterial(gridOrigin)
  const rock = groundMaterial(!!terrain)
  const ground = terrain ? null : floor(scene, defaults.gridSize, info.count, rock, lines)
  if (terrain) {
    for (const obj of terrain.scene.getObjectsByProperty("isMesh", true)) {
      if (!(obj instanceof T.Mesh)) continue
      if (!obj.geometry.attributes.normal) obj.geometry.computeVertexNormals()
      obj.receiveShadow = true
      obj.material = rock
      obj.add(new T.Mesh(obj.geometry, lines))
    }
    world.add(terrain.scene)
    scene.fog = new T.Fog(0xffffff, 7, 46)
  }
  const body = parts(robot.scene, info.count, world)
  // Link poses already travel in every frame, including replay. Isolate their materials for styling.
  const debugLinks = info.layers.flatMap(({name, link}) => link == null ? [] :
    body.filter(part => part.link === link).map(({mesh}) => {
      const original = mesh.material as T.MeshStandardMaterial
      const material = original.clone()
      mesh.material = material
      return {name, mesh, material, original}
    }))
  const ghostMaterial = new T.MeshStandardMaterial({transparent: true, depthWrite: false, roughness: 0.58})
  const ghosts = new Map<string, Part[]>()
  const ghostDepth = new T.MeshBasicMaterial({colorWrite: false, transparent: true})
  const drawings = new Map<string, Drawing>()
  const styles = new Map<string, Style>()
  const anchor = new T.Vector3(), root = new T.Vector3()
  const keyDirection = new T.Vector3(3, 7, 2).normalize()
  const bounds = new T.Box3()
  const size = info.extent
  let initialized = false
  let lastFrame: Frame | undefined
  const view = {follow: true, orbit: false}
  const look = {...defaults, ...info.appearance}
  const materials = new Set(body.map(({mesh}) => mesh.material as T.MeshStandardMaterial))
  function applyAppearance() {
    const name = look.theme
    const colors = themes[name]
    document.body.dataset.theme = name
    renderer.toneMapping = tones[look.tone]
    renderer.toneMappingExposure = look.exposure
    for (const material of materials) {
      material.metalness = look.metalness
      material.roughness = look.roughness
    }
    background.center.value.set(colors.center)
    background.edge.value.set(colors.edge)
    const top = new T.Color(colors.top ?? colors.center)
    background.zenith.value.set(top.r, top.g, top.b, colors.top === null ? 0 : 1)
    lights.color.set(colors.key)
    rim.color.set(colors.rim)
    lights.intensity = 1.35 * look.key
    fill.intensity = 1.05 * look.fill
    rim.intensity = (name === "Onyx" ? 1.6 : 1.1) * look.rim
    scene.environmentIntensity = colors.light * look.environment
    applyGroundMaterial(rock, look, defaults, !!terrain)
    lines.visible = look.grid
    lines.uniforms.ink.value.set(colors.line)
    lines.uniforms.size.value = look.gridSize
    lines.uniforms.radius.value = look.gridRadius
    lines.uniforms.crosses.value = look.gridStyle === "cross"
    scene.fog?.color.set(colors.center)
    if (ground) {
      ground.surface.visible = rock.opacity > 0
      ground.shade.material.opacity = colors.shade
      ground.contacts.material.uniforms.opacity.value = colors.shade
    }
  }
  function home() {
    controls.target.copy(anchor)
    controls.target.y -= size * 0.05
    camera.position.set(1.13, 0.47, 1.7).multiplyScalar(size * 1.12 * portrait()).add(anchor)
    camera.fov = 40
    camera.updateProjectionMatrix()
    controls.update()
  }
  function wide() {
    if (bounds.isEmpty()) return
    bounds.getCenter(controls.target)
    camera.fov = 45
    const halfAngle = Math.atan(Math.tan(Math.PI / 8) * Math.min(camera.aspect, 1))
    const distance = (bounds.getSize(p).length() / 2 + size) / Math.sin(halfAngle)
    camera.position.setFromSphericalCoords(distance, Math.PI / 4, controls.getAzimuthalAngle()).add(controls.target)
    camera.updateProjectionMatrix()
    controls.update()
  }
  function overlay(frame: Frame, offset: number, previous?: Frame, t = 1) {
    for (const {name, mesh, material, original} of debugLinks) {
      const style = styles.get(name)!
      const visible = style.visible && style.opacity > 0
      if (mesh.visible !== visible) {
        mesh.visible = visible
        renderer.shadowMap.needsUpdate = true
      }
      styleDebugMaterial(material, original, style)
    }
    for (const drawing of drawings.values()) drawing.visible = false
    for (const items of ghosts.values()) for (const {mesh} of items) mesh.visible = false
    for (const [name, kind, rgb, opacity, length] of frame.batches) {
      const start = offset
      offset += length
      const layer = info.layers.find(l => name === l.name || name.startsWith(l.name + "/"))!
      const style = styles.get(layer.name)!
      const alpha = layer.sensor && kind === "lines" ? opacity : style.opacity * opacity
      if (!style.visible || alpha === 0) continue
      const velocity = layer.kind === "velocity" && (kind === "shaft" || kind === "head")
      const scan = kind === "point" && layer.name.includes("height_scan")
      const override = layerColor(layer, name, style)
      const color = override ? new T.Color(override) : markerColor(rgb, velocity, scan)
      if (kind === "ghost") {
        if (!ghosts.has(name)) {
          const items = parts(robot.scene, info.count, world, ghostMaterial.clone())
          // A depth-only pass keeps rear links from showing through the shell.
          for (const {mesh} of items) {
            const depth = new T.InstancedMesh(mesh.geometry, ghostDepth, 0)
            depth.instanceMatrix = mesh.instanceMatrix
            depth.frustumCulled = false
            depth.renderOrder = 2
            depth.onBeforeRender = () => { depth.count = mesh.count }
            mesh.renderOrder = 3
            mesh.add(depth)
          }
          ghosts.set(name, items)
        }
        const items = ghosts.get(name)!
        const mat = items[0].mesh.material as T.MeshStandardMaterial
        mat.color.copy(color)
        mat.opacity = style.opacity
        const old = previous?.batches.find(b => b[0] === name)
        const blend = old && old[4] === length && previous!.batches.every((b, i) =>
          b[0] === frame.batches[i]?.[0] && b[4] === frame.batches[i][4])
        updateRobot(items, info.links, frame.data, start, length / (info.links * 7), blend ? previous?.data : undefined, t)
        continue
      }
      const data = frame.data
      let obj = drawings.get(name)
      if (scan) {
        if (!(obj instanceof T.Points)) obj = scanPoints()
        const geo = obj.geometry
        if (!geo.attributes.position || geo.attributes.position.array.length < length) {
          geo.dispose()
          const hits = new T.InterleavedBuffer(new Float32Array(length), 4).setUsage(T.DynamicDrawUsage)
          geo.setAttribute("position", new T.InterleavedBufferAttribute(hits, 3, 0))
          geo.setAttribute("radius", new T.InterleavedBufferAttribute(hits, 1, 3))
        }
        geo.attributes.position.array.set(data.subarray(start, offset))
        geo.attributes.position.needsUpdate = true
        geo.setDrawRange(0, length / 4)
        obj.material.uniforms.height.value = canvas.height
        obj.material.uniforms.ink.value.copy(color)
        obj.material.uniforms.opacity.value = alpha
      } else if (kind === "lines") {
        if (!(obj instanceof T.LineSegments)) {
          obj = new T.LineSegments(new T.BufferGeometry(), new T.LineBasicMaterial({transparent: true}))
        }
        if (obj.geometry.attributes.position?.array.length !== length) {
          obj.geometry.dispose()
          obj.geometry.setAttribute("position", new T.BufferAttribute(new Float32Array(length), 3))
        }
        obj.geometry.attributes.position.array.set(data.subarray(start, offset))
        obj.geometry.attributes.position.needsUpdate = true
      } else {
        const stride = kind === "point" ? 4 : 10
        const count = length / stride
        if (!(obj instanceof T.InstancedMesh) || obj.instanceMatrix.count < count) {
          if (obj instanceof T.InstancedMesh) {
            world.remove(obj)
            obj.dispose()
            obj.material.dispose()
          }
          const geometry = velocity ? arrow[kind] : shapes[kind as keyof typeof shapes]
          const material = velocity
            ? new T.MeshStandardMaterial({transparent: true, depthWrite: false})
            : new T.MeshBasicMaterial({transparent: true, depthWrite: false, toneMapped: false})
          obj = new T.InstancedMesh(geometry, material, count)
          if (velocity) obj.renderOrder = name.includes("/current/") ? 5 : 4
        }
        obj.count = count
        for (let i = 0; i < count; i++) {
          const base = start + stride * i
          if (stride === 4) {
            p.fromArray(data, base)
            q.identity()
            s.setScalar(data[base + 3])
          } else {
            pose(data, base)
            s.fromArray(data, base + 7)
          }
          obj.setMatrixAt(i, m.compose(p, q, s))
        }
        obj.instanceMatrix.needsUpdate = true
      }
      if (!obj.parent) {
        world.add(obj)
        drawings.set(name, obj)
        obj.frustumCulled = false
      }
      obj.visible = true
      if (!(obj instanceof T.Points)) {
        obj.material.color.copy(color)
        obj.material.opacity = alpha
      }
    }
  }

  function updateLighting(frame: Frame, count: number, prev: Frame | undefined, blend: number) {
    bounds.makeEmpty()
    const gridEnv = frame.all ? info.gridEnv : 0
    for (let i = 0; i < count; i++) {
      const offset = i * info.links * 7
      p.fromArray(frame.data, offset)
      if (prev && blend < 1) p.lerp(nextP.fromArray(prev.data, offset), 1 - blend)
      bounds.expandByPoint(p.set(p.x, p.z, -p.y))
      ground?.contacts.setMatrixAt(i, m.makeTranslation(p))
      if (i === gridEnv) gridOrigin.set(p.x, 0, p.z)
    }
    if (ground) {
      ground.contacts.count = count
      ground.contacts.instanceMatrix.clearUpdateRanges()
      ground.contacts.instanceMatrix.addUpdateRange(0, count * 16)
      ground.contacts.instanceMatrix.needsUpdate = true
    }
    // Fit one directional shadow map to every visible root plus room for the limbs.
    const radius = Math.max(2.6, bounds.getSize(p).length() / 2 + size)
    const {shadow, target} = lights
    bounds.getCenter(target.position)
    if (gridEnv == null) gridOrigin.set(target.position.x, 0, target.position.z)
    // Only the fade center needs to move until the grid approaches the plane edge.
    if (ground && ground.grid.position.distanceTo(gridOrigin) > 50) ground.grid.position.copy(gridOrigin)
    lights.position.copy(target.position).addScaledVector(keyDirection, radius + 5)
    if (!initialized || shadow.camera.right !== radius) {
      Object.assign(shadow.camera, {left: -radius, right: radius, top: radius, bottom: -radius, far: 2 * radius + 10})
      shadow.camera.updateProjectionMatrix()
      shadow.radius = Math.max(1, (terrain ? 4 : 7) * 2.6 / radius)
      // The half-float VSM needs a fixed depth bias even when the robots spread out.
      shadow.bias = terrain ? -0.006 / shadow.camera.far : -0.001
      if (ground) ground.shade.scale.setScalar(Math.max(1, 2 * radius / ground.shade.geometry.parameters.width))
    }
  }
  function update(frame: Frame, prev: Frame | undefined, blend: number, dt: number, cut: boolean) {
    const count = frame.all ? info.count : 1
    const offset = frame.all ? frame.env * info.links * 7 : 0
    const changed = lastFrame !== frame || blend < 1
    if (changed) {
      updateRobot(body, info.links, frame.data, 0, count, prev?.data, blend)
      updateLighting(frame, count, prev, blend)
    }
    lastFrame = blend < 1 ? undefined : frame
    overlay(frame, info.links * 7 * count, prev, blend)
    pose(frame.data, offset, prev?.data, blend)
    root.set(p.x, p.z, -p.y)
    const delta = p.subVectors(root, anchor)
    const jump = !initialized || cut || delta.length() > 2 * size
    if (!jump) delta.multiplyScalar(1 - Math.exp(-dt / 0.13))
    if (view.follow && initialized) {
      controls.target.add(delta)
      camera.position.add(delta)
    }
    anchor.add(delta)
    if (!initialized) {
      initialized = true
      home()
    }
    renderer.shadowMap.autoUpdate = changed || lights.castShadow !== look.shadows
    lights.castShadow = look.shadows
    if (ground) {
      ground.shade.position.set(lights.target.position.x, 0, lights.target.position.z)
      if (ground.surface.visible) ground.surface.position.copy(ground.shade.position)
      ground.shade.visible = ground.contacts.visible = look.shadows
    }
  }
  function render(dt: number, directed: boolean) {
    if (!directed) {
      if (view.orbit) {
        camera.position.sub(controls.target).applyAxisAngle(axis, dt * 0.25).add(controls.target)
      }
      controls.update()
    }
    renderer.render(scene, camera)
  }
  return {camera, controls, canvas, view, anchor, styles, home, wide, defaults, look, applyAppearance, update, render, videoSize}
}
export type Studio = Awaited<ReturnType<typeof createScene>>
