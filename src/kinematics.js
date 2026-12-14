
export const deg2rad = (d) => (d * Math.PI) / 180
export const rad2deg = (r) => (r * 180) / Math.PI

export function identity() {
  return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
}

/** C = A · B  (4x4, row-major) */
export function mul(A, B) {
  const C = new Array(16).fill(0)
  for (let r = 0; r < 4; r++) {
    for (let c = 0; c < 4; c++) {
      let s = 0
      for (let k = 0; k < 4; k++) s += A[r * 4 + k] * B[k * 4 + c]
      C[r * 4 + c] = s
    }
  }
  return C
}

/** Инверзна на крута трансформација (ротација + транслација). */
export function invertRigid(M) {
  const Rt = [M[0], M[4], M[8], M[1], M[5], M[9], M[2], M[6], M[10]]
  const t = [M[3], M[7], M[11]]
  const tn = [
    -(Rt[0] * t[0] + Rt[1] * t[1] + Rt[2] * t[2]),
    -(Rt[3] * t[0] + Rt[4] * t[1] + Rt[5] * t[2]),
    -(Rt[6] * t[0] + Rt[7] * t[1] + Rt[8] * t[2]),
  ]
  return [Rt[0], Rt[1], Rt[2], tn[0], Rt[3], Rt[4], Rt[5], tn[1], Rt[6], Rt[7], Rt[8], tn[2], 0, 0, 0, 1]
}

/** Една DH трансформација (модифицирана конвенција). Аглите во радијани. */
export function dhMatrix(alpha, a, d, theta) {
  const ca = Math.cos(alpha), sa = Math.sin(alpha)
  const ct = Math.cos(theta), st = Math.sin(theta)
  return [
    ct, -st, 0, a,
    st * ca, ct * ca, -sa, -sa * d,
    st * sa, ct * sa, ca, ca * d,
    0, 0, 0, 1,
  ]
}

/** Транслација. */
export function translateXYZ(x, y, z) {
  return [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1]
}

/** Локална DH матрица на зглоб за агол q (степени). */
export function jointLocalMatrix(joint, qDeg) {
  const { alpha, a, d, offset } = joint.dh
  return dhMatrix(deg2rad(alpha), a, d, deg2rad(qDeg + offset))
}

/**
 * Директна кинематика.
 * @returns {{frames:number[][], tcp:number[], position:number[], rpy:{roll,pitch,yaw}}}
 *   frames[i] = рамка i+1 во координатите на основата, tcp = крајниот ефектор
 */
export function forwardKinematics(config, qDeg) {
  const frames = []
  let T = identity()
  config.joints.forEach((joint, i) => {
    T = mul(T, jointLocalMatrix(joint, qDeg[i] ?? 0))
    frames.push(T)
  })
  const tcp = mul(T, config.tool.matrix)
  return { frames, tcp, position: [tcp[3], tcp[7], tcp[11]], rpy: matrixToRPY(tcp) }
}

/**
 * Ориентација како Roll-Pitch-Yaw (степени).
 * Конвенција: R = Rz(yaw) · Ry(pitch) · Rx(roll).
 */
export function matrixToRPY(M) {
  const r20 = M[8]
  const pitch = Math.asin(Math.max(-1, Math.min(1, -r20)))
  let roll, yaw
  if (Math.abs(r20) < 1 - 1e-9) {
    roll = Math.atan2(M[9], M[10])
    yaw = Math.atan2(M[4], M[0])
  } else {
    yaw = 0 // гимбал-лок
    roll = Math.atan2(-M[6], M[5])
  }
  return { roll: rad2deg(roll), pitch: rad2deg(pitch), yaw: rad2deg(yaw) }
}

/** Ограничување на аглите според robot.json. */
export function clampToLimits(config, qDeg) {
  return qDeg.map((q, i) => {
    const lim = (config.joints[i] ?? config.gripper).limits
    return Math.min(lim.max, Math.max(lim.min, q))
  })
}

/** Матрица од Roll-Pitch-Yaw (степени): R = Rz(yaw)·Ry(pitch)·Rx(roll). */
export function rpyToMatrix(rollDeg, pitchDeg, yawDeg, pos = [0, 0, 0]) {
  const r = deg2rad(rollDeg), p = deg2rad(pitchDeg), y = deg2rad(yawDeg)
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y)
  return [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, pos[0],
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, pos[1],
    -sp, cp * sr, cp * cr, pos[2],
    0, 0, 0, 1,
  ]
}

/** Решава A·x = b (A е n×n, низа од редови) со Гаусова елиминација. */
function solveLinear(A, b) {
  const n = b.length
  const M = A.map((row, i) => [...row, b[i]])
  for (let c = 0; c < n; c++) {
    let p = c
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r
    ;[M[c], M[p]] = [M[p], M[c]]
    const d = M[c][c] || 1e-12
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / d
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k]
    }
  }
  const x = new Array(n).fill(0)
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n]
    for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k]
    x[r] = s / (M[r][r] || 1e-12)
  }
  return x
}

/** Сопствени вредности на симетрична матрица (Јакоби метод). */
function symEigenvalues(A) {
  const n = A.length
  const a = A.map((r) => r.slice())
  for (let sweep = 0; sweep < 60; sweep++) {
    let off = 0
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) off += a[i][j] * a[i][j]
    if (off < 1e-18) break
    for (let p = 0; p < n; p++) {
      for (let q = p + 1; q < n; q++) {
        if (Math.abs(a[p][q]) < 1e-18) continue
        const th = (a[q][q] - a[p][p]) / (2 * a[p][q])
        const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1))
        const c = 1 / Math.sqrt(t * t + 1), s = t * c
        for (let k = 0; k < n; k++) {
          const akp = a[k][p], akq = a[k][q]
          a[k][p] = c * akp - s * akq
          a[k][q] = s * akp + c * akq
        }
        for (let k = 0; k < n; k++) {
          const apk = a[p][k], aqk = a[q][k]
          a[p][k] = c * apk - s * aqk
          a[q][k] = s * apk + c * aqk
        }
      }
    }
  }
  return a.map((r, i) => r[i])
}

/**
 * Геометриски Јакобијан 6×n (редови: vx,vy,vz [mm/rad], wx,wy,wz [rad/rad]).
 * За ротационен зглоб i со оска z_i и почеток p_i:  Jv = z_i × (p_tcp − p_i),  Jw = z_i.
 */
export function jacobian(config, qDeg) {
  const fk = forwardKinematics(config, qDeg)
  const pe = fk.position
  const n = config.joints.length
  const J = Array.from({ length: 6 }, () => new Array(n).fill(0))
  for (let i = 0; i < n; i++) {
    const F = fk.frames[i]
    const z = [F[2], F[6], F[10]]
    const r = [pe[0] - F[3], pe[1] - F[7], pe[2] - F[11]]
    J[0][i] = z[1] * r[2] - z[2] * r[1]
    J[1][i] = z[2] * r[0] - z[0] * r[2]
    J[2][i] = z[0] * r[1] - z[1] * r[0]
    J[3][i] = z[0]; J[4][i] = z[1]; J[5][i] = z[2]
  }
  return { J, fk }
}

/**
 * Анализа на сингуларитети преку позицискиот Јакобијан Jv (3×n):
 *  - manipulability w = sqrt(det(Jv·Jvᵀ))
 *  - сингуларни вредности σ (од сопствените вредности на Jv·Jvᵀ)
 *  - близу до сингуларитет кога σ_min е мал (mm/rad).
 */
export function jacobianAnalysis(J, sigmaThreshold = 15) {
  const Jv = J.slice(0, 3)
  const A = Jv.map((ri) => Jv.map((rj) => ri.reduce((s, v, k) => s + v * rj[k], 0)))
  const eig = symEigenvalues(A).map((l) => Math.sqrt(Math.max(0, l))).sort((a, b) => a - b)
  const w = eig[0] * eig[1] * eig[2]
  return {
    sigma: eig, sigmaMin: eig[0], sigmaMax: eig[2], manipulability: w,
    condition: eig[0] > 1e-9 ? eig[2] / eig[0] : Infinity,
    nearSingular: eig[0] < sigmaThreshold,
  }
}

/** Грешка на ориентација (вектор, rad): rotvec на R_target · R_currentᵀ. */
function orientationError(Rt, Rc) {
  const Re = new Array(9)
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++) {
      let s = 0
      for (let k = 0; k < 3; k++) s += Rt[i * 4 + k] * Rc[j * 4 + k]
      Re[i * 3 + j] = s
    }
  const v = [Re[7] - Re[5], Re[2] - Re[6], Re[3] - Re[1]]
  const s = Math.hypot(...v) / 2
  const c = (Re[0] + Re[4] + Re[8] - 1) / 2
  const ang = Math.atan2(s, c)
  if (s < 1e-9) return [0, 0, 0]
  const k = ang / (2 * s)
  return [v[0] * k, v[1] * k, v[2] * k]
}

const ORI_WEIGHT = 100 // mm/rad — тежина на грешката на ориентација

export function solveIK(config, target, q0, opts = {}) {
  const { maxIter = 300, tolPos = 0.02, tolOri = 0.1, lambda = 6, maxStep = 0.35 } = opts
  const n = config.joints.length
  const Rt = rpyToMatrix(...target.rpy)
  let q = clampToLimits(config, q0.slice(0, n))
  let posErr = Infinity, oriErr = 0, it = 0
  for (; it < maxIter; it++) {
    const { J, fk } = jacobian(config, q)
    const ep = target.pos.map((t, i) => t - fk.position[i])
    posErr = Math.hypot(...ep)
    const eo = target.useOri ? orientationError(Rt, fk.tcp) : [0, 0, 0]
    oriErr = rad2deg(Math.hypot(...eo))
    if (posErr < tolPos && (!target.useOri || oriErr < tolOri)) break
    const rows = target.useOri ? 6 : 3
    const Jt = J.slice(0, rows).map((r, i) => (i < 3 ? r : r.map((v) => v * ORI_WEIGHT)))
    const e = target.useOri ? [...ep, ...eo.map((v) => v * ORI_WEIGHT)] : ep
    const A = Jt.map((ri, a) => Jt.map((rj, b) => ri.reduce((s, v, k) => s + v * rj[k], 0) + (a === b ? lambda * lambda : 0)))
    const y = solveLinear(A, e)
    let dq = new Array(n).fill(0).map((_, k) => Jt.reduce((s, row, r) => s + row[k] * y[r], 0))
    const m = Math.max(...dq.map(Math.abs))
    if (m > maxStep) dq = dq.map((v) => (v * maxStep) / m)
    q = clampToLimits(config, q.map((v, k) => v + rad2deg(dq[k])))
  }
  const fk = forwardKinematics(config, q)
  posErr = Math.hypot(...target.pos.map((t, i) => t - fk.position[i]))
  if (target.useOri) oriErr = rad2deg(Math.hypot(...orientationError(Rt, fk.tcp)))
  return { q, posErr, oriErr, iterations: it }
}

/**
 * @returns {{solutions:Array, best:object, reachable:boolean, floorBlocked:boolean}}
 */
export function solveIKMulti(config, target, qCurrent, { max = 6, reachTol = 0.5, oriTol = 2, valid = () => true } = {}) {
  const n = config.joints.length
  const base = Math.atan2(target.pos[1], target.pos[0]) * (180 / Math.PI)
  const seeds = [qCurrent.slice(0, n)]
  for (const q1 of [base, base + 180])
    for (const q2 of [-60, 0, 60])
      for (const q3 of [-100, 0, 100])
        for (const q4 of [-90, 0, 90]) seeds.push([q1, q2, q3, q4, qCurrent[4] ?? 0])
  const all = seeds.map((s) => solveIK(config, target, s))
  const ok = (r) => r.posErr < reachTol && (!target.useOri || r.oriErr < oriTol)
  all.forEach((r) => (r.valid = valid(r.q)))
  const good = all.filter((r) => ok(r) && r.valid)
  const blocked = !good.length && all.some((r) => ok(r) && !r.valid)
  const okPool = all.filter((r) => r.valid)
  const dist = (a, b) => Math.hypot(...a.map((v, i) => v - b[i]))
  const pool = (good.length ? good : okPool.length ? okPool : all).sort((a, b) => (good.length ? dist(a.q, qCurrent) - dist(b.q, qCurrent) : a.posErr + a.oriErr * 0.5 - (b.posErr + b.oriErr * 0.5)))
  const solutions = []
  for (const r of pool) {
    if (solutions.every((s) => dist(s.q, r.q) > 15)) solutions.push(r)
    if (solutions.length >= max) break
  }
  return { solutions, best: solutions[0], reachable: good.length > 0, floorBlocked: blocked }
}

/** Облак од достижни точки (Monte-Carlo) за визуелизација на работниот простор. */
export function sampleWorkspace(config, count = 6000, seed = 12345, valid = () => true) {
  let s = seed >>> 0
  const rnd = () => ((s = (s * 1664525 + 1013904223) >>> 0) / 4294967296)
  const pts = []
  for (let tries = 0; pts.length < count * 3 && tries < count * 4; tries++) {
    const q = config.joints.map((j) => j.limits.min + rnd() * (j.limits.max - j.limits.min))
    if (!valid(q)) continue // пози што би удриле во подот не се дел од работниот простор
    const p = forwardKinematics(config, q).position
    pts.push(p[0], p[1], p[2])
  }
  return new Float32Array(pts)
}
