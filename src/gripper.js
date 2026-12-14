
import { mul } from './kinematics.js'

const T = (x = 0, y = 0, z = 0) => [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1]
const Rz = (a) => {
  const c = Math.cos(a), s = Math.sin(a)
  return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
}
const FLIP = [1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1] // 180° околу x (превртен дел)
const chain = (...ms) => ms.reduce((a, b) => mul(a, b))
const sub = (a, b) => [a[0] - b[0], a[1] - b[1]]
const ang = (v) => Math.atan2(v[1], v[0])

/** Должина на рачката на запчаникот (mm). */
export function leverLength(mech) {
  return Math.hypot(...sub(mech.gearLeverHole, mech.gearCentre))
}

/** Агол на левата рачка (rad) за дадено отворање (mm). */
export function leverAngle(mech, openMm) {
  const L = leverLength(mech)
  const c = Math.cos((mech.closedLeverDeg * Math.PI) / 180) - openMm / (2 * L)
  return -Math.acos(Math.max(-1, Math.min(1, c)))
}

/**
 * Локални матрици (row-major 4x4) на секој дел од фаќачот во системот на плочата.
 * @returns {{gearL,gearR,linkL,linkR,fingerL,fingerR,sleeve}}
 */
export function gripperPartMatrices(mech, openMm) {
  const L = leverLength(mech)
  const phi0 = ang(sub(mech.gearLeverHole, mech.gearCentre)) // правец на рачката во STL
  const thL = leverAngle(mech, openMm)
  const thR = Math.PI - thL // огледално
  const [GL, GR, K1, K2] = [mech.gearPivotL, mech.gearPivotR, mech.linkPivotL, mech.linkPivotR]
  const gc = mech.gearCentre, A = mech.fingerHole, h1 = mech.linkHole
  const P1L = [GL[0] + L * Math.cos(thL), GL[1] + L * Math.sin(thL)]
  const P1R = [GR[0] + L * Math.cos(thR), GR[1] + L * Math.sin(thR)]
  const aL = ang(sub(K1, GL)), aR = ang(sub(K2, GR))
  if (mech.side === 'bottom') {
    const zb = mech.mountZ // долна површина на која се закачени запчаниците и врските
    const gt = mech.gearThickness, ft = mech.fingerBarThickness
    return {
      gearL: chain(T(GL[0], GL[1], zb - gt), Rz(thL - phi0), T(-gc[0], -gc[1], 0)),
      gearR: chain(T(GR[0], GR[1], zb - gt), Rz(thR - phi0), T(-gc[0], -gc[1], 0)), // главчината нагоре кон серво-моторот
      linkL: chain(T(K1[0], K1[1], zb - mech.linkThickness), Rz(thL), T(-h1[0], -h1[1], 0)),
      linkR: chain(T(K2[0], K2[1], zb - mech.linkThickness), Rz(thR), T(-h1[0], -h1[1], 0)),
      // вдлабнатиот раб на двата прста гледа навнатре; дебелиот дел од вилицата е кон плочата
      fingerL: chain(T(P1L[0], P1L[1], zb - gt - ft), Rz(aL), T(-A[0], -A[1], 0)),
      fingerR: chain(T(P1R[0], P1R[1], zb - gt), Rz(aR), FLIP, T(-A[0], -A[1], 0)),
      sleeve: T(GL[0], GL[1], zb - gt - mech.sleeveHeight),
    }
  }
  const z0 = mech.plateTop
  const zTop = z0 + mech.gearThickness // горна површина на запчаниците/рачките
  return {
    gearL: chain(T(GL[0], GL[1], z0), Rz(thL - phi0), T(-gc[0], -gc[1], 0)),
    gearR: chain(T(GR[0], GR[1], zTop), Rz(thR + phi0), FLIP, T(-gc[0], -gc[1], 0)),
    linkL: chain(T(K1[0], K1[1], z0), Rz(thL), T(-h1[0], -h1[1], 0)),
    linkR: chain(T(K2[0], K2[1], z0), Rz(thR), T(-h1[0], -h1[1], 0)),
    fingerL: chain(T(P1L[0], P1L[1], zTop + mech.fingerBarThickness), Rz(aL), FLIP, T(-A[0], -A[1], 0)),
    fingerR: chain(T(P1R[0], P1R[1], zTop), Rz(aR), T(-A[0], -A[1], 0)),
    sleeve: T(GL[0], GL[1], zTop),
  }
}
