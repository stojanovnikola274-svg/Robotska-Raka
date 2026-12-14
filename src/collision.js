/**
collision.js — ограничување со подот (чиста математика, без Three.js).
 */


export function supportPoints(positions, nDirs = 300) {
  const n = positions.length / 3
  const best = new Int32Array(nDirs).fill(-1)
  const bestVal = new Float64Array(nDirs).fill(-Infinity)
  const dirs = new Float64Array(nDirs * 3)
  const ga = Math.PI * (3 - Math.sqrt(5))
  for (let k = 0; k < nDirs; k++) {
    const z = 1 - (2 * (k + 0.5)) / nDirs, r = Math.sqrt(1 - z * z)
    dirs[k * 3] = Math.cos(ga * k) * r; dirs[k * 3 + 1] = Math.sin(ga * k) * r; dirs[k * 3 + 2] = z
  }
  for (let i = 0; i < n; i++) {
    const x = positions[i * 3], y = positions[i * 3 + 1], z = positions[i * 3 + 2]
    for (let k = 0; k < nDirs; k++) {
      const v = x * dirs[k * 3] + y * dirs[k * 3 + 1] + z * dirs[k * 3 + 2]
      if (v > bestVal[k]) { bestVal[k] = v; best[k] = i }
    }
  }
  const idx = [...new Set(best)].filter((i) => i >= 0)
  const out = new Float64Array(idx.length * 3)
  idx.forEach((i, j) => { out[j * 3] = positions[i * 3]; out[j * 3 + 1] = positions[i * 3 + 1]; out[j * 3 + 2] = positions[i * 3 + 2] })
  return out
}

export function minZ(M, pts) {
  const a = M[8], b = M[9], c = M[10], d = M[11]
  let m = Infinity
  for (let i = 0; i < pts.length; i += 3) {
    const z = a * pts[i] + b * pts[i + 1] + c * pts[i + 2] + d
    if (z < m) m = z
  }
  return m
}
