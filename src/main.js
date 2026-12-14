import './style.css'
import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { RobotArm } from './robot.js'
import { buildControls, buildDataPanel } from './ui.js'
import { bus } from './events.js'
import { IKController } from './ik.js'

// ---------- Сцена, камера, рендерер ----------
const viewport = document.getElementById('viewport')
const statusEl = document.getElementById('status')

const scene = new THREE.Scene()
scene.background = new THREE.Color(0x1b2027)

const camera = new THREE.PerspectiveCamera(45, innerWidth / innerHeight, 0.01, 50)
camera.position.set(0.75, 0.55, 0.85)

const renderer = new THREE.WebGLRenderer({ antialias: true })
renderer.setSize(innerWidth, innerHeight)
renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
renderer.shadowMap.enabled = true
viewport.appendChild(renderer.domElement)

// ротирање / зумирање / панорамирање
const controls = new OrbitControls(camera, renderer.domElement)
controls.enableDamping = true
controls.target.set(0, 0.17, 0)
controls.update()

// ---------- Осветлување, под, мрежа ----------
scene.add(new THREE.HemisphereLight(0xffffff, 0x445066, 1.1))
const sun = new THREE.DirectionalLight(0xffffff, 2.2)
sun.position.set(1.2, 2, 1.4)
sun.castShadow = true
sun.shadow.mapSize.set(2048, 2048)
Object.assign(sun.shadow.camera, { left: -0.7, right: 0.7, top: 0.7, bottom: -0.7, near: 0.1, far: 5 })
sun.shadow.bias = -0.0004
scene.add(sun)

const grid = new THREE.GridHelper(2, 40, 0x5a6577, 0x2d3542)
scene.add(grid)
const floor = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.ShadowMaterial({ opacity: 0.35 }))
floor.rotation.x = -Math.PI / 2
floor.position.y = 0.0005
floor.receiveShadow = true
scene.add(floor)

// ---------- Робот ----------
function setStatus(text, cls = '') { statusEl.textContent = text; statusEl.className = cls; statusEl.style.display = text ? '' : 'none' }

async function start() {
  setStatus('Се вчитува конфигурацијата…')
  const config = await (await fetch(`${import.meta.env.BASE_URL}config/robot.json`)).json()

  buildControls(config, document.getElementById('panel-controls'))
  buildDataPanel(config, document.getElementById('panel-data'))

  const robot = new RobotArm(config)
  scene.add(robot.root)
  new IKController(robot)

  bus.on('robot:loading', ({ loaded, total }) => {
    if (loaded < total) setStatus(`Се вчитуваат STL-моделите… ${loaded}/${total}`)
    else { setStatus(`Сите ${total} STL-делови се вчитани`, 'ok'); setTimeout(() => setStatus(''), 2500) }
  })
  bus.on('ui:angles', ({ q, animate }) => (animate ? robot.animateTo(q) : (robot.anim = null, robot.applyAngles(q))))
  bus.on('ui:toggle', ({ name, value }) => {
    if (name === 'frames') robot.setFramesVisible(value)
    if (name === 'grid') grid.visible = value
  })

  robot.emitChanged() // почетни податоци
  try { await robot.load() } catch (e) { console.error(e); setStatus('Грешка при вчитување на STL: ' + e.message, 'err') }
  robot.emitChanged()

  let last = performance.now()
  renderer.setAnimationLoop((now) => {
    robot.update(now - last); last = now
    controls.update()
    renderer.render(scene, camera)
  })
}
start().catch((e) => { console.error(e); setStatus('Грешка: ' + e.message, 'err') })

addEventListener('resize', () => {
  camera.aspect = innerWidth / innerHeight
  camera.updateProjectionMatrix()
  renderer.setSize(innerWidth, innerHeight)
})
