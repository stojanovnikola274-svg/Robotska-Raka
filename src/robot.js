
import * as THREE from 'three'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'
import {
  jointLocalMatrix, forwardKinematics, mul, invertRigid, clampToLimits,
} from './kinematics.js'
import { gripperPartMatrices } from './gripper.js'
import { supportPoints, minZ } from './collision.js'
import { bus } from './events.js'

const m4 = (arr) => new THREE.Matrix4().set(...arr) // set() прима row-major

/** Гради хиерархија од групи според DH-табелата (без STL). */
export function buildKinematicTree(config, { frameAxes = 40 } = {}) {
  const root = new THREE.Group()
  root.name = 'robot-root'
  root.rotation.x = -Math.PI / 2 // роботот е Z-нагоре, Three.js е Y-нагоре
  root.scale.setScalar(config.modelScale)

  const baseGroup = new THREE.Group()
  baseGroup.name = 'base'
  root.add(baseGroup)

  const frameHelpers = []
  const addAxes = (parent, size, name) => {
    const ax = new THREE.AxesHelper(size)
    ax.name = name
    ax.material.depthTest = false
    ax.renderOrder = 10
    parent.add(ax)
    frameHelpers.push(ax)
    return ax
  }
  addAxes(baseGroup, frameAxes * 1.5, 'frame-base')

  const joints = []
  let parent = root
  config.joints.forEach((j, i) => {
    const g = new THREE.Group()
    g.name = `joint-${i + 1}`
    g.matrixAutoUpdate = false
    g.matrix.set(...jointLocalMatrix(j, 0))
    g.matrixWorldNeedsUpdate = true
    parent.add(g)
    addAxes(g, frameAxes, `frame-${j.id}`)
    joints.push(g)
    parent = g
  })

  const tool = new THREE.Group()
  tool.name = 'tcp'
  tool.matrixAutoUpdate = false
  tool.matrix.set(...config.tool.matrix)
  tool.matrixWorldNeedsUpdate = true
  parent.add(tool)
  addAxes(tool, frameAxes * 0.8, 'frame-tcp')

  root.updateMatrixWorld(true)
  return { root, baseGroup, joints, tool, frameHelpers }
}

export class RobotArm {
  /**
   * @param {object} config robot.json
   * @param {{geometryLoader?:(file:string)=>Promise<THREE.BufferGeometry>}} opts
   */
  constructor(config, opts = {}) {
    this.config = config
    // состојба = [q1..q5 (°), отворање на фаќач (mm)]
    this.q = [...config.joints.map((j) => j.home ?? 0), config.gripper?.home ?? 0]
    this.tree = buildKinematicTree(config)
    this.root = this.tree.root
    this.anim = null
    this.zeroFrames = forwardKinematics(config, config.joints.map(() => 0)).frames
    this.assemblyParts = [] // делови на фаќачот што се движат со отворањето
    this.colliders = [] // {frame, local|base+role, pts} — за проверка со подот
    this.floorBlocked = false
    this.trace = []
    this.lastFk = null
    this.geometryLoader =
      opts.geometryLoader ??
      ((file) => new STLLoader().loadAsync(`${import.meta.env.BASE_URL}${config.modelsPath}${file}`))
    this.meshes = []
    this.applyAngles(this.q, false)
  }

  /** Вчитува сите STL делови и ги прикачува на соодветната рамка. */
  async load() {
    const parts = this.config.parts
    let loaded = 0
    bus.emit('robot:loading', { loaded, total: parts.length })
    await Promise.all(
      parts.map(async (p) => {
        const geometry = await this.geometryLoader(p.file)
        this.attachPart(p, geometry)
        loaded++
        bus.emit('robot:loading', { loaded, total: parts.length, file: p.file })
      }),
    )
    // деловите на фаќачот се прикачени во „суров“ положај; примени го механизмот (запчаници, врски, прсти)
    // за тековното отворање веднаш по вчитувањето, не дури кога ќе се помести лизгачот
    this.applyAngles(this.q, false, { checkFloor: false })
  }

  attachPart(part, geometry) {
    const mat = new THREE.MeshStandardMaterial({
      color: new THREE.Color(part.color ?? '#888888'),
      metalness: 0.2,
      roughness: 0.55,
    })
    const mesh = new THREE.Mesh(geometry, mat)
    mesh.name = part.file
    mesh.castShadow = true
    mesh.receiveShadow = true
    // world(нулта поза) → локално во рамката на зглобот
    let local = part.matrix
    let host = this.tree.baseGroup
    if (part.frame != null) {
      local = mul(invertRigid(this.zeroFrames[part.frame - 1]), part.matrix)
      host = this.tree.joints[part.frame - 1]
    }
    mesh.matrixAutoUpdate = false
    mesh.matrix.set(...local)
    mesh.matrixWorldNeedsUpdate = true
    host.add(mesh)
    this.meshes.push(mesh)
    const pts = supportPoints(geometry.attributes.position.array)
    if (part.assembly) {
      this.assemblyParts.push({ mesh, base: local, role: part.assembly })
      this.colliders.push({ frame: part.frame, base: local, role: part.assembly, pts })
    } else {
      this.colliders.push({ frame: part.frame, local, pts })
    }
  }

  /** Растојание (mm) од најниската точка на подвижната рака до дозволената висина над подот. */
  floorClearance(qDeg) {
    const col = this.config.collision
    if (!col || !this.colliders.length) return Infinity
    const n = this.config.joints.length
    const frames = forwardKinematics(this.config, qDeg.slice(0, n)).frames
    const gm = this.config.gripper?.mechanism ? gripperPartMatrices(this.config.gripper.mechanism, qDeg[n] ?? 0) : null
    let low = Infinity
    for (const c of this.colliders) {
      if (c.frame == null || c.frame < 2) continue // основата и ротирачката плоча не одат надолу
      const local = c.role ? mul(c.base, gm[c.role]) : c.local
      low = Math.min(low, minZ(mul(frames[c.frame - 1], local), c.pts))
    }
    return low - (col.floorZ + (col.margin ?? 0))
  }

  /**
   * Од валидна поза `from` кон барана поза `to`: го враќа најдалечното место по патот
   * пред раката да удри во подот (патот се проверува во чекори ≤ 2°, па бисекција).
   */
  limitToFloor(from, to) {
    const c0 = this.floorClearance(from)
    if (c0 < 0) {
      // веќе под подот (пр. стара поза): дозволи само движење што ја зголемува височината
      return this.floorClearance(to) >= c0 ? { q: to, blocked: false } : { q: from, blocked: true }
    }
    const lerp = (t) => from.map((f, i) => f + (to[i] - f) * t)
    const span = Math.max(...to.map((v, i) => Math.abs(v - from[i])))
    const steps = Math.max(1, Math.ceil(span / 2))
    let lo = 0
    for (let k = 1; k <= steps; k++) {
      const t = k / steps
      if (this.floorClearance(lerp(t)) >= 0) { lo = t; continue }
      let hi = t
      for (let it = 0; it < 18; it++) {
        const mid = (lo + hi) / 2
        if (this.floorClearance(lerp(mid)) >= 0) lo = mid
        else hi = mid
      }
      return { q: lerp(lo), blocked: true }
    }
    return { q: to, blocked: false }
  }

  /** Поставува агли (степени), ги ограничува и ја ажурира сцената. */
  applyAngles(qDeg, emit = true, { checkFloor = true } = {}) {
    let q = clampToLimits(this.config, qDeg)
    this.floorBlocked = false
    if (checkFloor && this.colliders.length) {
      const r = this.limitToFloor(this.q, q)
      q = r.q
      this.floorBlocked = r.blocked
    }
    this.q = q
    this.config.joints.forEach((j, i) => {
      const g = this.tree.joints[i]
      g.matrix.set(...jointLocalMatrix(j, this.q[i]))
      g.matrixWorldNeedsUpdate = true
    })
    // фаќач: запчаници, врски и прсти според механизмот (gripper.js)
    const open = this.q[this.config.joints.length] ?? 0
    if (this.assemblyParts.length) {
      const gm = gripperPartMatrices(this.config.gripper.mechanism, open)
      for (const p of this.assemblyParts) {
        p.mesh.matrix.set(...mul(p.base, gm[p.role]))
        p.mesh.matrixWorldNeedsUpdate = true
      }
    }
    this.root.updateMatrixWorld(true)
    if (emit) this.emitChanged()
  }

  /** TCP позиција измерена од 3D сцената (mm, во координатите на роботот). */
  sceneTcpMm() {
    this.root.updateMatrixWorld(true)
    const v = new THREE.Vector3().setFromMatrixPosition(this.tree.tool.matrixWorld)
    return v.applyMatrix4(new THREE.Matrix4().copy(this.root.matrixWorld).invert()).toArray()
  }

  emitChanged() {
    const fk = forwardKinematics(this.config, this.q.slice(0, this.config.joints.length))
    this.lastFk = fk
    bus.emit('robot:changed', {
      q: this.q.slice(),
      fk,
      sceneTcp: this.sceneTcpMm(),
      floorClearance: this.floorClearance(this.q),
      floorBlocked: this.floorBlocked,
    })
  }

  /** Мазна анимација до нови агли. */
  animateTo(qDeg, ms = 900) {
    this.anim = { from: this.q.slice(), to: clampToLimits(this.config, qDeg), t: 0, ms }
    this.trace = [] // снимање на траекторијата (за извоз)
    this.pushTrace(0)
  }

  pushTrace(tSec) {
    const fk = this.lastFk ?? (this.lastFk = forwardKinematics(this.config, this.q.slice(0, this.config.joints.length)))
    this.trace.push({ t: tSec, q: this.q.slice(), pos: fk.position.slice(), rpy: { ...fk.rpy } })
  }

  update(dtMs) {
    if (!this.anim) return
    const a = this.anim
    a.t = Math.min(1, a.t + dtMs / a.ms)
    const e = a.t < 0.5 ? 2 * a.t * a.t : 1 - Math.pow(-2 * a.t + 2, 2) / 2 // ease in-out
    this.applyAngles(a.from.map((f, i) => f + (a.to[i] - f) * e))
    this.pushTrace(a.t * (a.ms / 1000))
    if (a.t >= 1 || this.floorBlocked) this.anim = null // стоп кога ќе стигне до подот
  }

  setFramesVisible(v) {
    this.tree.frameHelpers.forEach((h) => (h.visible = v))
  }
}
