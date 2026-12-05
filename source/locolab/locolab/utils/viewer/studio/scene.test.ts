import assert from "node:assert/strict"
import test from "node:test"
import * as T from "three"
import {parts, styleDebugMaterial} from "./scene"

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
