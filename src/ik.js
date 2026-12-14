
import * as THREE from 'three'
import { bus } from './events.js'
import { solveIKMulti, rpyToMatrix, sampleWorkspace } from './kinematics.js'

export class IKController {
  constructor(robot) {
    this.robot = robot
    this.config = robot.config
    this.target = { pos: [150, 40, 250], rpy: [0, 0, 0], useOri: false }
    this.solutions = []

    // маркер на целта (во системот на роботот, mm)
    this.marker = new THREE.Group()
    this.marker.matrixAutoUpdate = false
    this.sphere = new THREE.Mesh(
      new THREE.SphereGeometry(7, 20, 14),
      new THREE.MeshBasicMaterial({ color: 0xffb020, depthTest: false, transparent: true, opacity: 0.9 }),
    )
    this.sphere.renderOrder = 20
    this.axes = new THREE.AxesHelper(35)
    this.axes.material.depthTest = false
    this.axes.renderOrder = 20
    this.marker.add(this.sphere, this.axes)
    robot.root.add(this.marker)
    this.workspace = null
    this.updateMarker()

    bus.on('ui:ik-target', (t) => this.setTarget(t))
    bus.on('ui:ik-solve', (t) => this.solve(t))
    bus.on('ui:ik-select', ({ index }) => this.select(index))
    bus.on('ui:ik-fromcurrent', () => this.fromCurrent())
    bus.on('ui:export', ({ format }) => this.exportTrajectory(format))
    bus.on('ui:toggle', ({ name, value }) => {
      if (name === 'target') this.marker.visible = value
      if (name === 'workspace') this.showWorkspace(value)
    })
  }

  setTarget(t) {
    this.target = { pos: t.pos.slice(), rpy: t.rpy.slice(), useOri: !!t.useOri }
    this.updateMarker()
  }

  updateMarker(reachable = null) {
    const { pos, rpy, useOri } = this.target
    this.marker.matrix.set(...rpyToMatrix(rpy[0], rpy[1], rpy[2], pos))
    this.marker.matrixWorldNeedsUpdate = true
    this.axes.visible = useOri
    if (reachable != null) this.sphere.material.color.set(reachable ? 0x4cd964 : 0xff5a5a)
    else this.sphere.material.color.set(0xffb020)
  }

  fromCurrent() {
    const fk = this.robot.lastFk
    bus.emit('ik:target-set', { pos: fk.position, rpy: [fk.rpy.roll, fk.rpy.pitch, fk.rpy.yaw] })
  }

  solve(t) {
    this.setTarget(t)
    const n = this.config.joints.length
    const grip = this.robot.q[n] ?? 0
    const res = solveIKMulti(this.config, this.target, this.robot.q.slice(0, n), {
      valid: (q) => this.robot.floorClearance([...q, grip]) >= 0, // без судир со подот
    })
    this.solutions = res.solutions
    this.updateMarker(res.reachable)
    bus.emit('ik:result', {
      reachable: res.reachable,
      floorBlocked: res.floorBlocked,
      solutions: res.solutions.map((s) => ({ q: s.q, posErr: s.posErr, oriErr: s.oriErr })),
      useOri: this.target.useOri,
    })
    this.select(0)
  }

  select(i) {
    const s = this.solutions[i]
    if (!s) return
    const grip = this.robot.q[this.config.joints.length]
    this.robot.animateTo([...s.q, grip], 1200)
    bus.emit('ik:selected', { index: i })
  }

  showWorkspace(v) {
    if (v && !this.workspace) {
      const g = new THREE.BufferGeometry()
      g.setAttribute('position', new THREE.BufferAttribute(sampleWorkspace(this.config, 7000, 12345, (q) => this.robot.floorClearance([...q, 0]) >= 0), 3))
      this.workspace = new THREE.Points(
        g,
        new THREE.PointsMaterial({ color: 0x6fd0ff, size: 4, transparent: true, opacity: 0.35, depthWrite: false }),
      )
      this.robot.root.add(this.workspace)
    }
    if (this.workspace) this.workspace.visible = v
  }

  exportTrajectory(format) {
    const tr = this.robot.trace
    if (!tr.length) { bus.emit('ik:message', { text: 'Нема снимена траекторија — прво помести го роботот (IK или позиција).', kind: 'err' }); return }
    const names = [...this.config.joints.map((j) => j.id), this.config.gripper.id]
    let text, mime, ext
    if (format === 'json') {
      text = JSON.stringify(tr.map((s) => ({ t: +s.t.toFixed(4), q: s.q.map((v) => +v.toFixed(3)), tcp_mm: s.pos.map((v) => +v.toFixed(3)), rpy_deg: [s.rpy.roll, s.rpy.pitch, s.rpy.yaw].map((v) => +v.toFixed(3)) })), null, 1)
      mime = 'application/json'; ext = 'json'
    } else {
      text = ['t_s,' + names.join(',') + ',x_mm,y_mm,z_mm,roll_deg,pitch_deg,yaw_deg',
        ...tr.map((s) => [s.t.toFixed(4), ...s.q.map((v) => v.toFixed(3)), ...s.pos.map((v) => v.toFixed(3)), s.rpy.roll.toFixed(3), s.rpy.pitch.toFixed(3), s.rpy.yaw.toFixed(3)].join(','))].join('\n')
      mime = 'text/csv'; ext = 'csv'
    }
    const a = document.createElement('a')
    a.href = URL.createObjectURL(new Blob([text], { type: mime }))
    a.download = `trajectory.${ext}`
    a.click()
    URL.revokeObjectURL(a.href)
  }
}
