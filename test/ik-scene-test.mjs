// IKController + 3D сцена: по решавање и анимација TCP од сцената мора да е на целта
import fs from 'node:fs'
import { RobotArm } from '../src/robot.js'
import { IKController } from '../src/ik.js'
import { bus } from '../src/events.js'
const config = JSON.parse(fs.readFileSync(new URL('../public/config/robot.json', import.meta.url)))
const robot = new RobotArm(config, { geometryLoader: async () => { throw new Error('no') } })
const ik = new IKController(robot)
let result
bus.on('ik:result', (r) => (result = r))
const target = { pos: [150, 40, 250], rpy: [0, 0, 0], useOri: false }
bus.emit('ui:ik-solve', target)
for (let i = 0; i < 100; i++) robot.update(20)
const s = robot.sceneTcpMm()
const err = Math.hypot(...s.map((v, i) => v - target.pos[i]))
console.log('reachable', result.reachable, 'solutions', result.solutions.length, '| scene TCP', s.map((v) => v.toFixed(2)).join(', '), '| err', err.toFixed(4), 'mm | trace samples', robot.trace.length)
bus.emit('ui:ik-select', { index: 1 })
for (let i = 0; i < 100; i++) robot.update(20)
console.log('2nd solution TCP err', Math.hypot(...robot.sceneTcpMm().map((v, i) => v - target.pos[i])).toFixed(4))
process.exit(err < 0.5 && result.reachable ? 0 : 1)
