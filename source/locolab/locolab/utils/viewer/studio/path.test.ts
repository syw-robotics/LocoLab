import assert from "node:assert/strict"
import test from "node:test"
import {Vector3} from "three"
import {motion, shotPath} from "./offline"
import {cameraPath, pasteKeys, simplifyTake} from "./path"

function shot(time: number, x: number, relative = false) {
  return {time, target: [x, 0, 0], radius: 2, theta: 0, phi: Math.PI / 2, fov: 40, relative}
}

test("paste keeps spacing and reference frames, replacing only coincident keys", () => {
  const clipboard = [shot(1, 1, true), shot(3.25, 2)]
  const keys = [shot(4, 9), shot(5, 3)]
  const pasted = pasteKeys(keys, clipboard, 4)
  assert.deepEqual(pasted, [shot(4, 1, true), shot(6.25, 2)])
  assert.equal(keys.length, 3)
  assert.ok(keys.some(k => k.time === 5))
  pasted[0].target[0] = 42
  assert.equal(clipboard[0].target[0], 1)
  assert.deepEqual(pasteKeys(keys, clipboard, 599), [])
  assert.equal(keys.length, 3)
})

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

test("offline keys use Z-up metres and follow only when relative", () => {
  const key = {t: 0, position: [2, -3, 1], target: [0, 1, .5], fov: 32, relative: true}
  const anchor = new Vector3(4, 1, 7), eye = new Vector3(), target = new Vector3()
  const sample = shotPath({keyframes: [key, {...key, t: 2, relative: false}]})
  assert.equal(sample(0, anchor, eye, target), 32)
  assert.ok(eye.distanceTo(new Vector3(6, 2, 10)) < 1e-6)
  assert.deepEqual(target.toArray(), [4, 1.5, 6])
  sample(2, anchor, eye, target)
  assert.ok(eye.distanceTo(new Vector3(2, 1, 3)) < 1e-6)
  assert.throws(() => shotPath({keyframes: [key, key]}))
  assert.throws(() => shotPath({keyframes: [{...key, target: key.position}]}))
})

test("offline playback seeks reproducibly and never blends across a reset", () => {
  const data = new Float32Array([0, 1, 20, 21].flatMap(x => [x, 2, 3, 0, 0, 0, 1]))
  const at = motion(data, {links: 1, step: .02, cuts: [2]})
  const first = at(.01)
  assert.equal(first.blend, .5)
  const x = first.anchor.x
  assert.ok(x > 0 && x < .5)
  assert.equal(at(.03).frame.data[0], 1)
  assert.deepEqual(at(.04).anchor.toArray(), [20, 3, -2])
  assert.equal(at(.01).anchor.x, x)
})

test("output times on a reset tick start the new episode despite floating-point rounding", () => {
  const data = new Float32Array(30 * 7)
  data[29 * 7] = 9
  const at = motion(data, {links: 1, step: .02, cuts: [29]})
  assert.equal(at(.58).anchor.x, 9)
})

test("offline selection isolates sparse sensor hits and preserves shared geometry", () => {
  const poses = new Float32Array([1, 2].flatMap(x => [x, 0, 0, 0, 0, 0, 1]))
  const scene = {links: 1, count: 2, step: .02, cuts: [[], []]}
  const at = motion(poses, scene, {env: 1, all: false, scene: {layers: {scan: {origin: false}}}}, {
    index: [[["scan/points/hit", "point", [], 1, [8, 4], 0], ["scan/origin/0", "lines", [], 1, [6, 6], 12],
             ["terrain/origin/0", "lines", [], 1, [6], 24]]],
    data: Float32Array.from({length: 30}, (_, i) => i)
  })
  const {before, anchor} = at(0)
  assert.equal(anchor.x, 2)
  assert.equal(before.data[0], 2)
  assert.deepEqual(Array.from(before.data.slice(7)), [8, 9, 10, 11, 24, 25, 26, 27, 28, 29])
  assert.equal(before.batches.length, 2)
})

test("only the resetting robot and its ghost hold between ticks", () => {
  const poses = (xs: number[]) => new Float32Array(xs.flatMap(x => [x, 0, 0, 0, 0, 0, 1]))
  const scene = {links: 1, count: 2, step: .02, cuts: [[1], []]}
  const at = motion(poses([1, 10, 100, 12]), scene, {env: 1, all: true}, {
    index: [0, 14].map(start => [["command/motion", "ghost", [], 1, [7, 7], start]]),
    data: poses([2, 11, 101, 13])
  })
  const {frame, anchor} = at(.01)
  assert.deepEqual([0, 7, 14, 21].map(i => frame.data[i]), [1, 12, 2, 13])
  assert.ok(anchor.x > 10 && anchor.x < 11)
  assert.equal(at(.02).before.data[0], 100)
  assert.equal(at(.01).frame.data[0], 1)
})
