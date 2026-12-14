
import fs from 'node:fs'
import * as THREE from 'three'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'
import { RobotArm } from '../src/robot.js'
import { IKController } from '../src/ik.js'
import { bus } from '../src/events.js'
import { forwardKinematics } from '../src/kinematics.js'

const config = JSON.parse(fs.readFileSync(new URL('../public/config/robot.json', import.meta.url)))
const loader = new STLLoader()
const robot = new RobotArm(config, {
  geometryLoader: async (file) => {
    const b = fs.readFileSync(new URL('../public/models/centralization_arm/' + file, import.meta.url))
    return loader.parse(b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength))
  },
})
await robot.load()
let fail = 0
const check = (name, ok, extra = '') => { console.log(ok ? 'OK  ' : 'FAIL', name, extra); if (!ok) fail++ }

// точна најниска точка од сите темиња (за споредба со брзата проверка)
const inv = new THREE.Matrix4().copy(robot.root.matrixWorld).invert()
const exactLowest = () => {
  robot.root.updateMatrixWorld(true)
  let low = Infinity
  const v = new THREE.Vector3()
  for (const m of robot.meshes) {
    if (m.parent === robot.tree.baseGroup || m.parent === robot.tree.joints[0]) continue
    const M = new THREE.Matrix4().multiplyMatrices(inv, m.matrixWorld)
    const p = m.geometry.attributes.position
    for (let i = 0; i < p.count; i++) low = Math.min(low, v.fromBufferAttribute(p, i).applyMatrix4(M).z)
  }
  return low
}
const floorZ = config.collision.floorZ, margin = config.collision.margin


for (const p of config.presets) check(`preset "${p.name}" above floor`, robot.floorClearance(p.q) >= 0, `clearance ${robot.floorClearance(p.q).toFixed(1)} mm`)


let maxDev = 0
for (const q of [[0, 0, 0, 0, 0, 0], [30, 80, -20, 40, 60, 10], [-90, -95, -30, 90, -80, 20], [120, 70, 60, -45, 100, 5]]) {
  robot.applyAngles(q, false, { checkFloor: false })
  maxDev = Math.max(maxDev, Math.abs(robot.floorClearance(q) + floorZ + margin - exactLowest()))
}
check('fast floor check == exact vertices', maxDev < 1.0, `max deviation ${maxDev.toFixed(3)} mm`)


robot.applyAngles([0, 0, 0, 0, 0, 0], false)
robot.applyAngles([0, 110, 0, 0, 0, 0], false)
const low3 = exactLowest()
check('J2 slider stops at floor', robot.floorBlocked && robot.q[1] < 110 && low3 >= floorZ - 0.5 && low3 < floorZ + margin + 3,
  `J2 = ${robot.q[1].toFixed(2)}°, lowest point ${low3.toFixed(2)} mm`)

robot.applyAngles([0, 0, 0, 0, 0, 0], false)
robot.applyAngles([0, 110, 150, 0, 0, 0], false)
check('large jump blocked at first contact', robot.floorBlocked && exactLowest() >= floorZ - 0.5, `q = ${robot.q.map((v) => v.toFixed(1)).join(', ')}`)

robot.applyAngles([0, 0, 0, 0, 0, 0], false)
robot.animateTo([0, 100, 90, 0, 0, 0], 600)
for (let i = 0; i < 60 && robot.anim; i++) robot.update(20)
check('animation stops at floor', !robot.anim && robot.floorBlocked && exactLowest() >= floorZ - 0.5, `stopped at J2=${robot.q[1].toFixed(1)}°, J3=${robot.q[2].toFixed(1)}°`)

robot.applyAngles([0, 0, 0, 0, 0, 0], false)
check('moving back up is allowed', !robot.floorBlocked && robot.q[1] === 0)

const ik = new IKController(robot)
let res
bus.on('ik:result', (r) => (res = r))
bus.emit('ui:ik-solve', { pos: [200, 0, -30], rpy: [0, 0, 0], useOri: false })
check('IK target below floor rejected', !res.reachable, res.floorBlocked ? '(floorBlocked)' : '')
bus.emit('ui:ik-solve', { pos: [200, 0, 60], rpy: [0, 0, 0], useOri: false })
const okAll = res.solutions.every((s) => robot.floorClearance([...s.q, robot.q[5]]) >= 0)
check('IK low target: all solutions clear the floor', res.reachable && okAll, `${res.solutions.length} solutions, err ${res.solutions[0].posErr.toFixed(3)} mm`)

const fingers = ['fingerL', 'fingerR'].map((r) => robot.assemblyParts.find((p) => p.role === r).mesh)
const worldPts = (m) => {
  const M = new THREE.Matrix4().multiplyMatrices(inv, m.matrixWorld)
  const p = m.geometry.attributes.position, out = []
  for (let i = 0; i < p.count; i++) out.push(new THREE.Vector3().fromBufferAttribute(p, i).applyMatrix4(M))
  return out
}
for (const open of [0, 10, 20]) {
  robot.applyAngles([0, 0, 0, 0, 0, open], false)
  robot.root.updateMatrixWorld(true)
  const [a, b] = fingers.map(worldPts)
  let best = Infinity, pa, pb
  for (const u of a) for (const w of b) { const d = u.distanceToSquared(w); if (d < best) { best = d; pa = u; pb = w } }
  const gap = Math.sqrt(best)
  check(`gripper gap @ ${open} mm`, Math.abs(gap - open) < 1.0, `measured ${gap.toFixed(2)} mm`)
  if (open === 0) {
    const tcp = new THREE.Vector3(...forwardKinematics(config, robot.q.slice(0, 5)).position)
    const dmin = (pts) => Math.min(...pts.map((u) => u.distanceTo(tcp)))
    const dL = dmin(a), dR = dmin(b)
    check('TCP between the closed jaws', Math.abs(dL - dR) < 1.5 && Math.max(dL, dR) < 8, `dist to left ${dL.toFixed(2)} mm, right ${dR.toFixed(2)} mm`)
  }
}
process.exit(fail ? 1 : 0)
