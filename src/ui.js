
import { bus } from './events.js'
import { jacobian, jacobianAnalysis } from './kinematics.js'

const f = (v, n = 2) => (Math.abs(v) < 5e-3 ? 0 : v).toFixed(n)

export function buildControls(config, container) {
  const acts = [...config.joints, config.gripper] // 5 ротациони зглобови + фаќач
  const q = acts.map((j) => j.home ?? 0)
  const sliders = [], numbers = []

  container.innerHTML = `<h2>${config.name}</h2>
    <div class="tabs"><button id="tab-fk" class="tab active">Директна (FK)</button><button id="tab-ik" class="tab">Инверзна (IK)</button></div>
    <div id="pane-fk"></div><div id="pane-ik" hidden></div>`
  const paneFk = container.querySelector('#pane-fk')
  const paneIk = container.querySelector('#pane-ik')
  const showTab = (ik) => {
    paneFk.hidden = ik; paneIk.hidden = !ik
    container.querySelector('#tab-fk').classList.toggle('active', !ik)
    container.querySelector('#tab-ik').classList.toggle('active', ik)
  }
  container.querySelector('#tab-fk').onclick = () => showTab(false)
  container.querySelector('#tab-ik').onclick = () => showTab(true)
  buildIKPane(config, paneIk)
  const list = document.createElement('div')
  list.innerHTML = '<h3>Зглобови</h3>'
  paneFk.appendChild(list)

  acts.forEach((j, i) => {
    const el = document.createElement('div')
    el.className = 'joint'
    el.innerHTML = `
      <div class="joint-head">
        <span class="joint-name" title="${j.description}">${j.id} · ${j.name}</span>
        <span class="joint-value"><input type="number" step="1" min="${j.limits.min}" max="${j.limits.max}"><span>${j.unit}</span></span>
      </div>
      <input type="range" min="${j.limits.min}" max="${j.limits.max}" step="1" value="${q[i]}">
      <div class="range-lims"><span>${j.limits.min}${j.unit}</span><span>${j.limits.max}${j.unit}</span></div>`
    const range = el.querySelector('input[type=range]')
    const num = el.querySelector('input[type=number]')
    const push = (val) => {
      if (Number.isNaN(val)) return
      q[i] = val
      bus.emit('ui:angles', { q: q.slice() })
    }
    range.addEventListener('input', () => push(Number(range.value)))
    num.addEventListener('change', () => push(Number(num.value)))
    sliders.push(range); numbers.push(num)
    list.appendChild(el)
  })

  const presets = document.createElement('div')
  presets.innerHTML = '<h3>Позиции</h3>'
  const row = document.createElement('div'); row.className = 'btn-row'
  config.presets.forEach((p) => {
    const b = document.createElement('button')
    b.textContent = p.name
    b.className = p.name === 'Нулта поза' ? '' : 'secondary'
    b.onclick = () => bus.emit('ui:angles', { q: p.q, animate: true })
    row.appendChild(b)
  })
  presets.appendChild(row)
  paneFk.appendChild(presets)

  const opts = document.createElement('div')
  opts.innerHTML = `<h3>Приказ</h3>
    <label class="toggle"><input type="checkbox" id="t-frames" checked> Координатни системи на зглобовите</label>
    <label class="toggle"><input type="checkbox" id="t-grid" checked> Мрежа</label>`
  paneFk.appendChild(opts)
  opts.querySelector('#t-frames').onchange = (e) => bus.emit('ui:toggle', { name: 'frames', value: e.target.checked })
  opts.querySelector('#t-grid').onchange = (e) => bus.emit('ui:toggle', { name: 'grid', value: e.target.checked })

  const hint = document.createElement('div')
  hint.className = 'hint'
  hint.innerHTML = 'Лев клик + влечење: ротирање · Тркалце: зумирање · Десен клик + влечење: поместување.<br>Рамки: црвено = X, зелено = Y, сино = Z (на DH-рамката на зглобот).'
  paneFk.appendChild(hint)

  // синхронизација кога аглите се менуваат однадвор (пресети / анимација)
  bus.on('robot:changed', ({ q: nq }) => {
    nq.forEach((v, i) => {
      q[i] = v
      sliders[i].value = v
      numbers[i].value = Math.round(v * 10) / 10
    })
  })
  numbers.forEach((el, i) => (el.value = q[i]))
}

export function buildDataPanel(config, container) {
  const rows = (items) => items.map(([id, label, unit]) =>
    `<tr><td>${label}</td><td class="val" id="${id}">–</td><td class="unit">${unit}</td></tr>`).join('')
  container.innerHTML = `
    <h2>Податоци</h2>
    <h3>Агли на зглобовите</h3>
    <table>${rows([...config.joints, config.gripper].map((j, i) => [`d-q${i}`, `${j.id} ${j.name}`, j.unit]))}</table>
    <h3>Крајен ефектор — позиција</h3>
    <table>${rows([['d-x', 'X', 'mm'], ['d-y', 'Y', 'mm'], ['d-z', 'Z', 'mm']])}</table>
    <h3>Крајен ефектор — ориентација</h3>
    <table>${rows([['d-roll', 'Roll', '°'], ['d-pitch', 'Pitch', '°'], ['d-yaw', 'Yaw', '°']])}</table>
    <h3>Јакобијан (6×5)</h3>
    <table class="jac" id="d-jac"></table>
    <div id="d-sing" class="sing"></div>
    <h3>Под</h3>
    <div id="d-floor" class="sing"></div>
    <div class="check" id="d-check"></div>
    <div class="hint">Координати во системот на основата (Z нагоре, X напред). RPY: R = Rz(yaw)·Ry(pitch)·Rx(roll).</div>`
  const set = (id, v, n = 2) => (container.querySelector('#' + id).textContent = f(v, n))
  bus.on('robot:changed', ({ q, fk, sceneTcp, floorClearance, floorBlocked }) => {
    q.forEach((v, i) => set(`d-q${i}`, v, 1))
    const fl = container.querySelector('#d-floor')
    const margin = config.collision?.margin ?? 0
    if (!Number.isFinite(floorClearance)) { fl.className = 'sing'; fl.textContent = 'Проверката со подот е активна откако ќе се вчитаат STL-деловите.' }
    else {
      fl.className = 'sing ' + (floorBlocked ? 'bad' : 'good')
      fl.innerHTML = `Најниска точка на раката: ${(floorClearance + margin).toFixed(1)} mm над подот<br>` +
        (floorBlocked ? '⚠ Движењето е запрено: раката би удрила во подот.' : '✔ Нема судир со подот')
    }
    set('d-x', fk.position[0]); set('d-y', fk.position[1]); set('d-z', fk.position[2])
    set('d-roll', fk.rpy.roll); set('d-pitch', fk.rpy.pitch); set('d-yaw', fk.rpy.yaw)
    const { J } = jacobian(config, q.slice(0, config.joints.length))
    container.querySelector('#d-jac').innerHTML = J.map((r, i) =>
      `<tr><td class="jl">${['vx','vy','vz','ωx','ωy','ωz'][i]}</td>${r.map((v) => `<td class="jv">${Math.abs(v) < 5e-3 ? '0' : v.toFixed(i < 3 ? 0 : 2)}</td>`).join('')}</tr>`).join('')
    const A = jacobianAnalysis(J)
    const s = container.querySelector('#d-sing')
    s.className = 'sing ' + (A.nearSingular ? 'bad' : 'good')
    s.innerHTML = `σ<sub>min</sub> = ${A.sigmaMin.toFixed(1)} · σ<sub>max</sub> = ${A.sigmaMax.toFixed(0)} · w = ${A.manipulability.toExponential(2)}<br>` +
      (A.nearSingular ? '⚠ Блиску до сингуларитет (губење на слобода на движење)' : '✔ Далеку од сингуларитет')
    const err = Math.hypot(...fk.position.map((p, i) => p - sceneTcp[i]))
    container.querySelector('#d-check').textContent =
      `Проверка модел ↔ 3D сцена: Δ = ${err.toFixed(4)} mm`
  })
}

function buildIKPane(config, pane) {
  const num = (id, label, unit, v, step = 1) => `<label class="ikf"><span>${label}</span><input type="number" id="${id}" value="${v}" step="${step}"><i>${unit}</i></label>`
  pane.innerHTML = `
    <h3>Цел (во системот на основата)</h3>
    <div class="ikgrid">${num('ik-x', 'X', 'mm', 150)}${num('ik-y', 'Y', 'mm', 40)}${num('ik-z', 'Z', 'mm', 250)}</div>
    <label class="toggle"><input type="checkbox" id="ik-ori"> Користи и ориентација (Roll/Pitch/Yaw)</label>
    <div class="ikgrid" id="ik-oriBox">${num('ik-r', 'Roll', '°', 0)}${num('ik-p', 'Pitch', '°', 0)}${num('ik-w', 'Yaw', '°', 0)}</div>
    <div class="btn-row" style="margin-top:10px">
      <button id="ik-solve">Реши IK и помести</button>
      <button id="ik-cur" class="secondary">Од тековната поза</button>
    </div>
    <div id="ik-msg" class="ikmsg"></div>
    <h3>Решенија</h3>
    <div id="ik-sols" class="sols"><span class="hint">Притисни „Реши IK“.</span></div>
    <h3>Приказ</h3>
    <label class="toggle"><input type="checkbox" id="ik-t-target" checked> Маркер на целта</label>
    <label class="toggle"><input type="checkbox" id="ik-t-ws"> Работен простор (облак од точки)</label>
    <h3>Траекторија</h3>
    <div class="btn-row"><button class="secondary" id="ik-csv">Извези CSV</button><button class="secondary" id="ik-json">Извези JSON</button></div>
    <div class="hint">Се извезува последното анимирано движење (време, агли, TCP). Роботот има 5 ротациони зглоба: позицијата е секогаш точна ако е достижна, ориентацијата само ако е можна.</div>`
  const $ = (id) => pane.querySelector('#' + id)
  const read = () => ({
    pos: [Number($('ik-x').value), Number($('ik-y').value), Number($('ik-z').value)],
    rpy: [Number($('ik-r').value), Number($('ik-p').value), Number($('ik-w').value)],
    useOri: $('ik-ori').checked,
  })
  const push = () => bus.emit('ui:ik-target', read())
  pane.querySelectorAll('input[type=number]').forEach((el) => el.addEventListener('input', push))
  $('ik-ori').onchange = () => { $('ik-oriBox').style.opacity = $('ik-ori').checked ? 1 : 0.4; push() }
  $('ik-oriBox').style.opacity = 0.4
  $('ik-solve').onclick = () => bus.emit('ui:ik-solve', read())
  $('ik-cur').onclick = () => bus.emit('ui:ik-fromcurrent')
  $('ik-csv').onclick = () => bus.emit('ui:export', { format: 'csv' })
  $('ik-json').onclick = () => bus.emit('ui:export', { format: 'json' })
  $('ik-t-target').onchange = (e) => bus.emit('ui:toggle', { name: 'target', value: e.target.checked })
  $('ik-t-ws').onchange = (e) => bus.emit('ui:toggle', { name: 'workspace', value: e.target.checked })

  bus.on('ik:target-set', ({ pos, rpy }) => {
    ;[$('ik-x').value, $('ik-y').value, $('ik-z').value] = pos.map((v) => v.toFixed(1))
    ;[$('ik-r').value, $('ik-p').value, $('ik-w').value] = rpy.map((v) => v.toFixed(1))
    push()
  })
  bus.on('ik:message', ({ text, kind }) => { $('ik-msg').textContent = text; $('ik-msg').className = 'ikmsg ' + (kind ?? '') })
  bus.on('ik:result', ({ reachable, floorBlocked, solutions, useOri }) => {
    const b = solutions[0]
    const msg = $('ik-msg')
    if (floorBlocked) {
      msg.className = 'ikmsg err'
      msg.textContent = '✖ Целта е преблиску до подот: секое решение би удрило во подот. Роботот оди до најблиската безбедна поза.'
    } else if (reachable) {
      msg.className = 'ikmsg ok'
      msg.textContent = `✔ Целта е достижна (грешка ${b.posErr.toFixed(3)} mm${useOri ? ', ориентација ' + b.oriErr.toFixed(2) + '°' : ''}). Најдени решенија: ${solutions.length}.`
    } else {
      msg.className = 'ikmsg err'
      msg.textContent = `✖ Целта не е достижна (најблиска поза: грешка ${b.posErr.toFixed(1)} mm${useOri ? ', ' + b.oriErr.toFixed(1) + '°' : ''}). Роботот оди до најблиската достапна поза.`
    }
    $('ik-sols').innerHTML = ''
    solutions.forEach((s, i) => {
      const bt = document.createElement('button')
      bt.className = 'secondary sol'
      bt.dataset.i = i
      bt.innerHTML = `<b>#${i + 1}</b> ${s.q.map((v) => Math.round(v) + '°').join(' · ')}`
      bt.onclick = () => bus.emit('ui:ik-select', { index: i })
      $('ik-sols').appendChild(bt)
    })
  })
  bus.on('ik:selected', ({ index }) => pane.querySelectorAll('.sol').forEach((b) => b.classList.toggle('active', Number(b.dataset.i) === index)))
}
