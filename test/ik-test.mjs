// node test/ik-test.mjs — проверка на Јакобијан, IK, повеќе решенија, сингуларитети
import fs from 'node:fs'
import { forwardKinematics, jacobian, jacobianAnalysis, solveIK, solveIKMulti, rpyToMatrix, matrixToRPY } from '../src/kinematics.js'
const config = JSON.parse(fs.readFileSync(new URL('../public/config/robot.json', import.meta.url)))
let fail = 0
const check = (name, ok, extra = '') => { console.log(ok ? 'OK  ' : 'FAIL', name, extra); if (!ok) fail++ }

// 1) RPY ↔ матрица
const m = rpyToMatrix(20, -35, 70); const r = matrixToRPY(m)
check('rpy round-trip', Math.abs(r.roll - 20) + Math.abs(r.pitch + 35) + Math.abs(r.yaw - 70) < 1e-9)

// 2) Јакобијан vs нумеричка дериватива
const q = [30, 40, -50, 20, 60]
const { J } = jacobian(config, q)
let maxd = 0
for (let i = 0; i < 5; i++) {
  const q2 = q.slice(); q2[i] += 1e-4
  const p0 = forwardKinematics(config, q).position, p1 = forwardKinematics(config, q2).position
  for (let k = 0; k < 3; k++) maxd = Math.max(maxd, Math.abs((p1[k] - p0[k]) / (1e-4 * Math.PI / 180) - J[k][i]))
}
check('Jacobian == finite differences', maxd < 0.05, `max dev ${maxd.toExponential(2)} mm/rad`)

// 3) IK ја враќа позицијата на случајни пози
let worst = 0, s = 7
const rnd = () => ((s = (s * 1664525 + 1013904223) >>> 0) / 4294967296)
for (let t = 0; t < 25; t++) {
  const qt = config.joints.map((j) => j.limits.min * 0.8 + rnd() * (j.limits.max - j.limits.min) * 0.8)
  const target = { pos: forwardKinematics(config, qt).position, rpy: [0, 0, 0], useOri: false }
  const res = solveIKMulti(config, target, [0, 0, 0, 0, 0])
  worst = Math.max(worst, res.best.posErr)
  if (!res.reachable) { fail++; console.log('unreachable?!', qt) }
}
check('IK position (25 random targets)', worst < 0.5, `worst error ${worst.toFixed(4)} mm`)

// 4) Позиција + ориентација (достижна цел)
const qt = [25, 35, -60, 40, 50]
const f = forwardKinematics(config, qt)
const rr = solveIKMulti(config, { pos: f.position, rpy: [f.rpy.roll, f.rpy.pitch, f.rpy.yaw], useOri: true }, [0, 0, 0, 0, 0])
check('IK position+orientation', rr.reachable, `pos ${rr.best.posErr.toFixed(3)} mm, ori ${rr.best.oriErr.toFixed(3)}°, ${rr.solutions.length} solutions`)

// 5) Недостижна цел
const far = solveIKMulti(config, { pos: [900, 0, 300], rpy: [0, 0, 0], useOri: false }, [0, 0, 0, 0, 0])
check('unreachable target detected', !far.reachable, `closest error ${far.best.posErr.toFixed(1)} mm`)

// 6) Повеќе решенија
const ms = solveIKMulti(config, { pos: [150, 40, 250], rpy: [0, 0, 0], useOri: false }, [0, 0, 0, 0, 0])
check('multiple solutions', ms.solutions.length >= 2, `${ms.solutions.length} found`)
ms.solutions.forEach((x, i) => console.log('   #' + (i + 1), x.q.map((v) => v.toFixed(0)).join(', '), 'err', x.posErr.toFixed(3)))

// 7) Сингуларитет: поза на работниот простор (прилагање до границата) е сингуларна, свиткана не е
const edge = solveIKMulti(config, { pos: [600, 0, 200], rpy: [0, 0, 0], useOri: false }, [0, 0, 0, 0, 0]).best.q
const a0 = jacobianAnalysis(jacobian(config, edge).J)
const a1 = jacobianAnalysis(jacobian(config, [0, 45, -90, 0, 0]).J)
console.log('   sigmaMin boundary', a0.sigmaMin.toFixed(2), a0.nearSingular, '| bent', a1.sigmaMin.toFixed(2), a1.nearSingular)
check('singularity: boundary pose flagged, bent pose not', a0.nearSingular && !a1.nearSingular)
process.exit(fail ? 1 : 0)
