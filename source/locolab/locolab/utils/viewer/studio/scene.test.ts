import assert from "node:assert/strict"
import test from "node:test"
import * as T from "three"
import {applyGroundMaterial, layerColor, parts, sceneDefaults, styleDebugMaterial} from "./scene"

test("a single ground slider step preserves the seamless backdrop", () => {
  const floor = new T.MeshPhysicalMaterial()
  const defaults = sceneDefaults(1, false)
  applyGroundMaterial(floor, defaults, defaults, false)
  assert.equal(floor.opacity, 0)
  applyGroundMaterial(floor, {...defaults, floorRoughness: .91}, defaults, false)
  assert.ok(floor.opacity > 0 && floor.opacity < .02)
  applyGroundMaterial(floor, {...defaults, terrainColor: "#48525d"}, defaults, false)
  assert.equal(floor.opacity, 1)
})

test("terrain roughness ranges from soft highlights to matte", () => {
  const floor = new T.MeshPhysicalMaterial()
  const defaults = sceneDefaults(1, true)
  applyGroundMaterial(floor, {...defaults, floorRoughness: 0}, defaults, true)
  assert.ok(floor.roughness >= .4 && floor.roughness < defaults.floorRoughness)
  assert.equal(floor.specularIntensity, 1)
  applyGroundMaterial(floor, {...defaults, floorRoughness: 1}, defaults, true)
  assert.equal(floor.opacity, 1)
  assert.equal(floor.specularIntensity, 0)
  assert.equal(floor.metalness, 0)
})

test("goal and current velocity overrides follow both halves of each arrow", () => {
  const layer = {name: "command/base", kind: "velocity" as const, ghost: false, sensor: null}
  const colors = {goal: "#abcdef", current: "#123456"}
  const style = {visible: true, opacity: .5, colors}
  for (const part of ["shaft", "head"]) {
    assert.equal(layerColor({...layer, colors: {goal: [], current: []}}, "command/base/goal/" + part, style), colors.goal)
    assert.equal(layerColor({...layer, colors: {goal: [], current: []}}, "command/base/current/" + part, style), colors.current)
  }
})

test("a saved color cannot recolor terrain or sensor reference axes", () => {
  const terrain = {name: "floor", kind: "terrain" as const, ghost: false, sensor: null}
  const sensor = {name: "ray", ghost: false, sensor: "ray"}
  const style = {visible: true, opacity: .5, color: "#123456"}
  assert.equal(layerColor(terrain, "floor/origin/0", style), undefined)
  assert.equal(layerColor(sensor, "ray/origin/1", style), undefined)
  assert.equal(layerColor(sensor, "ray/points/hit", style), style.color)
})

test("first opacity edit switches an opaque debug link to a transparent shader", () => {
  const original = new T.MeshStandardMaterial({vertexColors: true})
  const material = original.clone()
  const setOpacity = (opacity: number) => styleDebugMaterial(material, original, {visible: true, opacity})
  setOpacity(1)
  const initial = material.version
  setOpacity(0.4)
  assert.equal(material.version, initial + 1)
  assert.equal(material.transparent, true)
  assert.equal(material.opacity, 0.4)
  setOpacity(0.25)
  assert.equal(material.version, initial + 1)
  setOpacity(1)
  assert.equal(material.version, initial + 2)
  assert.equal(material.transparent, false)
  assert.equal(original.opacity, 1)
})

test("links sharing a glTF color accessor are linearized only once", () => {
  const asset = new T.Group()
  const colors = new T.Uint8BufferAttribute([12, 76, 25, 255], 4, true)
  for (const name of ["link_0_cube", "link_1_target"]) {
    const geometry = new T.BufferGeometry()
    geometry.setAttribute("color", colors)
    geometry.setAttribute("normal", new T.Float32BufferAttribute([0, 0, 1], 3))
    const mesh = new T.Mesh(geometry, new T.MeshStandardMaterial({vertexColors: true}))
    mesh.name = name
    asset.add(mesh)
  }
  parts(asset, 1, new T.Group())
  assert.deepEqual([...colors.array], [1, 18, 2, 255])
})
