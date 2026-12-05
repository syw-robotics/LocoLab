import assert from "node:assert/strict"
import test from "node:test"
import {Vector3} from "three"
import {cameraPath, simplifyTake} from "./path"

function shot(time: number, x: number, relative = false) {
  return {time, target: [x, 0, 0], radius: 2, theta: 0, phi: Math.PI / 2, fov: 40, relative}
}

test("a tracking close-up can end at a fixed world shot", () => {
  const eye = new Vector3(), target = new Vector3()
  const path = cameraPath([shot(0, 1, true), shot(4, 8)], false)
  for (const x of [2, 7]) {
    const anchor = new Vector3(x, 0, 0)
    path(0, anchor, eye, target)
    assert.equal(eye.x, x + 1)
    path(4, anchor, eye, target)
    assert.equal(eye.x, 8)
    assert.equal(target.x, 8)
  }
})

test("unevenly timed keys maintain a continuous velocity and a final hold", () => {
  const keys = [shot(0, 0), shot(1, 1), shot(5, 3), shot(6, 3)]
  const eye = new Vector3(), path = cameraPath(keys, false)
  function x(t: number) {
    path(t, new Vector3(), eye, new Vector3())
    return eye.x
  }
  assert.equal(x(1), 1)
  const left = (1 - x(.9999)) * 10000, right = (x(1.0001) - 1) * 10000
  assert.ok(left > .5 && Math.abs(left - right) < .001)
  assert.equal(x(5.5), 3)
  cameraPath(keys, false, 0)(.25, new Vector3(), eye, new Vector3())
  assert.equal(eye.x, .25)
})

test("simplification keeps pauses and a full turn across the angle boundary", () => {
  const pause = [0, 1, 2, 2, 2, 3].map((x, i) => shot(i, x))
  assert.deepEqual(simplifyTake(pause).map(k => k.time), [0, 2, 4, 5])
  const turn = Array.from({length: 33}, (_, i) => {
    const angle = i * Math.PI / 16
    return {...shot(i, 0), theta: Math.atan2(Math.sin(angle), Math.cos(angle))}
  })
  const keys = simplifyTake(turn)
  assert.ok(keys.length < turn.length)
  const eye = new Vector3()
  cameraPath(keys, true)(16, new Vector3(), eye, new Vector3())
  assert.ok(eye.z < -1.99)
})

test("a shaky recorded pan keeps its endpoints and main change of direction", () => {
  const samples = Array.from({length: 41}, (_, i) => {
    const jitter = i % 2 ? .06 : -.06
    return {...shot(i / 5, Math.min(i, 40 - i) / 5 + jitter), theta: jitter}
  })
  const keys = simplifyTake(samples)
  assert.deepEqual(keys.map(k => k.time), [0, 4, 8])
  assert.deepEqual(keys[0], samples[0])
  assert.deepEqual(keys.at(-1), samples.at(-1))
  assert.ok(keys.some(k => Math.abs(k.time - 4) <= .2 && k.target[0] > 3.8))
})

test("a short out-and-back take keeps the turnaround", () => {
  const samples = [0, 1, 2, 3, 2, 1, 0].map((x, i) => shot(i / 5, x))
  assert.deepEqual(simplifyTake(samples).map(k => k.time), [0, .6, 1.2])
})

test("recording keeps both sides of a switch between robot and world space", () => {
  const samples = [shot(0, 0, true), shot(.2, 0, true), shot(.4, 8), shot(.6, 8)]
  assert.deepEqual(simplifyTake(samples), samples)
})
