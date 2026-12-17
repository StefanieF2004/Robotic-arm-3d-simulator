/**
 * main.js — оркестрација: 3D сцена, UI, анимации, IK, експорт и API (REST + WebSocket).
 *
 * Комуникацијата UI ↔ сцена ↔ API е event-based (src/core/events.js):
 *   'angles'  – конфигурацијата на зглобовите се променила (од лизгач, анимација, IK или API)
 *   'ik'      – пресметано е IK решение
 *   'gripper' – променето е отворањето на челустите
 *
 * Два начина на управување:
 *   • FK  — по еден лизгач за секој актуатор на реалниот модел: 5 зглоба (Основа, Рамо, Лакот, Зглоб 1, Зглоб 2)
 *           + 6-ти актуатор „Зглоб 3 · Грипер“ (SG90 што ги отвора/затвора прстите);
 *   • IK  — лизгачи за X/Y/Z (и Roll/Pitch/Yaw): IK ги пресметува аглите и ги движи ВСИТЕ зглобови.
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { CONFIG, applyConfig } from './robot/RobotConfig.js';
import * as RC from './robot/RobotConfig.js';
import { RobotArm } from './robot/RobotArm.js';
import { DEG, RAD, rpyToMatrix, matrixToRpy, wrapPi } from './kinematics/Math3D.js';
import { bus } from './core/events.js';
import './style.css';

const $ = id => document.getElementById(id);
const M = () => RC.model;                       // жив модел (се менува при вчитување нова конфигурација)

/* ============================== СОСТОЈБА ============================== */
const N = () => CONFIG.joints.length;           // број на зглобови (реален модел: 5)
const homeQ = () => (CONFIG.home ?? CONFIG.joints.map(() => 0)).map(a => a * DEG);   // „работна поза“ од JSON
let q = homeQ();                                // агли (rad)
let grip = 0;                                   // отворање на грипер 0–100 % (6-ти актуатор)
let trajectory = [], t0 = performance.now();    // забележана траекторија
let anim = null;                                // тековна анимација
let ik = null, ikIndex = 0, targetMarker = null;
let ikDriving = false;                          // true додека IK го движи роботот (за да не се пребришат лизгачите)
let pointsObj = null, envelopeObj = null, wsData = null;

/* ============================== 3D СЦЕНА ============================== */
const scene = new THREE.Scene();
scene.background = new THREE.Color('#0c1424'); scene.up.set(0, 0, 1);
const camera = new THREE.PerspectiveCamera(42, 1, 0.1, 10000); camera.up.set(0, 0, 1);
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));   // перформанси: ограничен pixel ratio
renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.localClippingEnabled = true;                            // (кружната плоча е сечена под рамнина)
renderer.outputColorSpace = THREE.SRGBColorSpace; renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.1;
const viewport = $('viewport'); viewport.prepend(renderer.domElement);
const controls = new OrbitControls(camera, renderer.domElement);   // ротирање / зумирање / панорамирање
controls.enableDamping = true; controls.dampingFactor = 0.07;

scene.add(new THREE.HemisphereLight(0xdbe8ff, 0x2a3446, 2.1));
const key = new THREE.DirectionalLight(0xffffff, 3.0); key.position.set(350, -300, 700); key.castShadow = true; key.shadow.mapSize.set(2048, 2048);
Object.assign(key.shadow.camera, { left: -600, right: 600, top: 600, bottom: -600, far: 2500 }); scene.add(key);
const fill = new THREE.DirectionalLight(0x80b0ff, 1.2); fill.position.set(-400, 300, 250); scene.add(fill);
const grid = new THREE.GridHelper(1200, 48, 0x456080, 0x24364e); grid.rotation.x = Math.PI / 2; grid.position.z = -0.5; scene.add(grid);
const ground = new THREE.Mesh(new THREE.PlaneGeometry(3000, 3000), new THREE.ShadowMaterial({ opacity: 0.2 })); ground.position.z = -0.2; ground.receiveShadow = true; scene.add(ground);
scene.add(new THREE.AxesHelper(110));                              // светски координатен систем

const robot = new RobotArm(scene);

// траг на TCP (Line со претходно алоциран бафер)
const TRAIL_MAX = 6000, trailPos = new Float32Array(TRAIL_MAX * 3); let trailN = 0;
const trailGeo = new THREE.BufferGeometry(); trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPos, 3)); trailGeo.setDrawRange(0, 0);
const trail = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0x56d6d0 })); trail.frustumCulled = false; scene.add(trail);

// линија на грешка TCP → цел (црвена кога целта не е достигната)
const errGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
const errLine = new THREE.Line(errGeo, new THREE.LineDashedMaterial({ color: 0xff4d6d, dashSize: 6, gapSize: 4 })); errLine.frustumCulled = false; errLine.visible = false; scene.add(errLine);

function resize() {
  const w = viewport.clientWidth, h = Math.max(viewport.clientHeight, 400);
  camera.aspect = w / h; camera.updateProjectionMatrix(); renderer.setSize(w, h, false);
}
new ResizeObserver(resize).observe(viewport);
function cam(pos, target) { camera.position.set(...pos); controls.target.set(...target); controls.update(); }
const homeCamera = () => cam([390, -430, 360], [30, 0, 190]);
const topCamera = () => cam([1, 0, 900], [0, 0, 150]);
const sideCamera = () => cam([0, -900, 260], [0, 0, 220]);

let frames = 0, lastFps = performance.now();
(function loop() {
  requestAnimationFrame(loop); controls.update(); renderer.render(scene, camera);
  if (++frames % 30 === 0) { const n = performance.now(); $('fps').textContent = `${(30000 / (n - lastFps)).toFixed(0)} FPS`; lastFps = n; }
})();

/* ============================== ПОМОШНИ: ЛИЗГАЧИ ============================== */
function sliderRow(id, label, min, max, step, unit, sub = '') {
  return `<div class="joint"><div class="joint-head"><span>${label}${sub ? ` <small style="color:#6f849e">${sub}</small>` : ''}</span>
    <span><input class="num" id="${id}N" type="number" step="${step}" min="${min}" max="${max}" value="0">${unit}</span></div>
    <input type="range" id="${id}" min="${min}" max="${max}" step="${step}" value="0">
    <div class="joint-limits"><span>${min}${unit}</span><strong id="${id}V">0${unit}</strong><span>${max}${unit}</span></div></div>`;
}
/** Поврзува range + number поле; callback(value) се вика при секоја промена. */
function bindSlider(id, onChange) {
  const r = $(id), n = $(id + 'N');
  const apply = v => { v = Number(v); if (!Number.isFinite(v)) return; v = Math.min(Number(r.max), Math.max(Number(r.min), v)); onChange(v); };
  r.addEventListener('input', e => apply(e.target.value)); n.addEventListener('change', e => apply(e.target.value));
}
function setSlider(id, v, digits = 1) { $(id).value = v; $(id + 'N').value = Number(v).toFixed(digits); const e = $(id + 'V'); if (e) e.textContent = Number(v).toFixed(digits) + (e.dataset.unit ?? ''); }

/* ============================== FK ЛИЗГАЧИ ============================== */
function buildJointControls() {
  const holder = $('jointControls'); holder.innerHTML = '';
  CONFIG.joints.forEach((j, i) => {
    const w = document.createElement('div'); w.id = `jointWrap${i}`;
    w.innerHTML = sliderRow(`joint${i}`, `<span style="color:${j.color}">●</span> ${j.name}`, j.min, j.max, 0.1, '°', `(оска ${j.axis.toUpperCase()})`)
      + `<div class="role">${j.role ?? ''}</div>`;
    holder.appendChild(w);
    $(`joint${i}V`).dataset.unit = '°';
    bindSlider(`joint${i}`, a => { stopAnim(); setQ(q.map((x, k) => k === i ? a * DEG : x)); });
  });
  // 6-ти актуатор: серво SG90 на грипер (не е зглоб на раката, но е посебен лизгач според спецификацијата)
  const g = CONFIG.gripper ?? {}, w = document.createElement('div'); w.id = 'gripWrap';
  w.innerHTML = sliderRow('gripSlider', `<span style="color:${g.color ?? '#ff6f91'}">●</span> ${g.name ?? 'Грипер'}`, 0, 100, 1, ' %', '(отворање)')
    + `<div class="role">${g.role ?? ''}</div>`;
  holder.appendChild(w); $('gripSliderV').dataset.unit = ' %';
  bindSlider('gripSlider', v => setGripper(v));
}

/* ============================== ГРИПЕР ============================== */
function buildGripperControls() {
  $('gripperControls').innerHTML = `
    <div class="analysis-row"><span>Отворање</span><strong id="gripPct">0 %</strong></div>
    <div class="analysis-row"><span>Растојание меѓу челустите</span><strong id="gripWidth">—</strong></div>
    <p class="hint">Еден SG90 мотор го врти десниот запченик; левиот запченик се врти спротивно (1:1), а спојките (паралелограм)
      ги водат прстите паралелно — затоа двата прста секогаш се движат заедно и симетрично.</p>
    <div class="button-row"><button id="gripOpen" class="secondary">Отвори</button><button id="gripHalf" class="secondary">50 %</button><button id="gripClose" class="secondary">Затвори</button></div>`;
  $('gripOpen').addEventListener('click', () => animateGripper(100)); $('gripHalf').addEventListener('click', () => animateGripper(50));
  $('gripClose').addEventListener('click', () => animateGripper(0));
}
let gripAnim = null;
function animateGripper(target) {
  if (gripAnim) cancelAnimationFrame(gripAnim);
  const start = grip, begin = performance.now(), dur = Math.max(250, Math.abs(target - start) * 8);
  const step = now => { const t = Math.min(1, (now - begin) / dur), s = t * t * (3 - 2 * t); setGripper(start + (target - start) * s); gripAnim = t < 1 ? requestAnimationFrame(step) : null; };
  gripAnim = requestAnimationFrame(step);
}
function setGripper(pct) {
  grip = Math.max(0, Math.min(100, Number(pct) || 0));
  robot.setGripper(grip);
  setSlider('gripSlider', grip, 0);
  $('gripPct').textContent = grip.toFixed(0) + ' %';
  $('gripWidth').textContent = robot.gripperWidth().toFixed(1) + ' mm';
  bus.emit('gripper', { opening: grip });
  updateHud(M().fk(q)); scheduleSync();
}
const setFingers = (a) => setGripper(a);        // компатибилност со постари скрипти/API

/* ============================== ПОСТАВУВАЊЕ НА АГЛИ ============================== */
function clampQ(a) { const m = M(); return a.map((x, i) => Math.min(m.limits(i)[1], Math.max(m.limits(i)[0], x))); }
/**
 * Поставува нови агли. Ако новата поза би ја однела раката надвор од работниот простор
 * (дел од раката под подот или во основата), движењето запира на последната дозволена поза
 * меѓу тековната и бараната (бинарно пребарување) и се прикажува предупредување.
 * Враќа false кога движењето е запрено.
 */
function setQ(next, { record = true } = {}) {
  const m = M(), goal = clampQ(next);
  let ok = true, chk = m.checkCollision(goal);
  if (!chk.ok && m.isValid(q)) {
    ok = false;
    let lo = 0, hi = 1;
    for (let k = 0; k < 14; k++) { const mid = (lo + hi) / 2; if (m.isValid(q.map((v, i) => v + (goal[i] - v) * mid))) lo = mid; else hi = mid; }
    q = q.map((v, i) => v + (goal[i] - v) * lo);
    showLimitWarning(chk.reason);
  } else q = goal;
  bus.emit('angles', { record });
  return ok;
}
let warnTimer = null;
function showLimitWarning(reason) {
  const e = $('limitWarn'); if (!e) return;
  e.textContent = `⛔ Граница на работниот простор: ${reason}. Движењето е запрено.`;
  e.style.display = 'block'; clearTimeout(warnTimer); warnTimer = setTimeout(() => { e.style.display = 'none'; }, 2500);
  bus.emit('limit', { reason });
}

bus.on('angles', ({ record }) => {
  robot.setAngles(q);                                              // 3D сцена
  q.forEach((a, i) => {                                            // лизгачи + бројки
    const d = a * RAD, j = CONFIG.joints[i];
    setSlider(`joint${i}`, d, 1);
    $(`jointWrap${i}`).firstElementChild.classList.toggle('limit', d <= j.min + 0.05 || d >= j.max - 0.05);
  });
  updateReadouts(record);
  if (!ikDriving) syncIkFromPose();                                // IK лизгачите ја следат тековната поза
  scheduleSync();
});

/* ============================== ПРИКАЗ НА ПОДАТОЦИ ============================== */
const f1 = (v, n = 1) => (Math.abs(v) < 0.05 && n === 1 ? 0 : v).toFixed(n);
function updateHud(fk, s) {
  s = s ?? M().singularity(q);
  $('hud').textContent = `TCP  X ${f1(fk.position[0])}  Y ${f1(fk.position[1])}  Z ${f1(fk.position[2])} mm\nRPY  ${f1(fk.rpy[0] * RAD)}°  ${f1(fk.rpy[1] * RAD)}°  ${f1(fk.rpy[2] * RAD)}°\nГрипер  ${grip.toFixed(0)} % · ${robot.gripperWidth().toFixed(1)} mm${s.near ? '\n⚠ близу сингуларитет' : ''}`;
}
function updateReadouts(record) {
  const m = M(), fk = m.fk(q);
  $('posX').textContent = f1(fk.position[0]); $('posY').textContent = f1(fk.position[1]); $('posZ').textContent = f1(fk.position[2]);
  $('roll').textContent = f1(fk.rpy[0] * RAD) + '°'; $('pitch').textContent = f1(fk.rpy[1] * RAD) + '°'; $('yaw').textContent = f1(fk.rpy[2] * RAD) + '°';
  const T = fk.matrix; $('tmatrix').textContent = [0, 1, 2, 3].map(r => '[ ' + [0, 1, 2, 3].map(c => T[r * 4 + c].toFixed(3).padStart(9)).join(' ') + ' ]').join('\n');
  $('angleTable').textContent = ['Зглоб           q (°)     q (rad)', ...q.map((a, i) => `${('J' + (i + 1) + ' ' + CONFIG.joints[i].name).padEnd(14)} ${(a * RAD).toFixed(2).padStart(8)} ${a.toFixed(4).padStart(9)}`),
    `${'Грипер'.padEnd(14)} ${grip.toFixed(0).padStart(6)} %  ${robot.gripperWidth().toFixed(1).padStart(6)} mm`].join('\n');
  const J = m.jacobian(q); $('jacobian').textContent = J.map(r => '[ ' + r.map(v => v.toFixed(2).padStart(8)).join(' ') + ' ]').join('\n');
  const s = m.singularity(q);
  $('singularity').textContent = Number.isFinite(s.detJ) ? s.detJ.toExponential(3) : '—'; $('sigmaMin').textContent = s.min.toExponential(3);
  $('conditionNumber').textContent = Number.isFinite(s.cond) ? s.cond.toExponential(2) : '∞';
  $('singularityText').textContent = s.near ? 'БЛИСКУ СИНГУЛАРИТЕТ' : 'Нормална состојба'; $('singularityText').className = s.near ? 'warning' : 'ok';
  $('singTypes').innerHTML = s.types.map(t => '⚠ ' + t).join('<br>');
  renderDH(fk); updateHud(fk, s); updateErrLine(fk.position);
  if (record) {
    trajectory.push({ t: +((performance.now() - t0) / 1000).toFixed(3), angles: q.map(a => +(a * RAD).toFixed(3)), gripper: +grip.toFixed(1), width: +robot.gripperWidth().toFixed(2),
      x: +fk.position[0].toFixed(3), y: +fk.position[1].toFixed(3), z: +fk.position[2].toFixed(3),
      roll: +(fk.rpy[0] * RAD).toFixed(3), pitch: +(fk.rpy[1] * RAD).toFixed(3), yaw: +(fk.rpy[2] * RAD).toFixed(3), sigmaMin: +s.min.toFixed(5), cond: Number.isFinite(s.cond) ? +s.cond.toFixed(2) : null });
    if (trajectory.length > 20000) trajectory.shift();
    if (trailN < TRAIL_MAX) { trailPos.set(fk.position, trailN * 3); trailN++; trailGeo.attributes.position.needsUpdate = true; trailGeo.setDrawRange(0, trailN); }
    $('trajInfo').textContent = `Траекторија: ${trajectory.length} примероци`;
  }
}
function renderDH(fk) {
  const m = M(), rows = m.dh.map((r, i) => `${String(i + 1).padStart(2)} | ${r.a.toFixed(1).padStart(6)} | ${(r.alpha * RAD).toFixed(0).padStart(6)} | ${r.d.toFixed(1).padStart(6)} | ${(q[i] * RAD + r.off * RAD).toFixed(1).padStart(7)}`);
  $('dhTable').textContent = [' i | a(mm)  | α(°)   | d(mm)  | θ=q+off(°)', ...rows, '', 'T_base (свет → рамка 0) и T_tool (рамка 5 → TCP) се константни.'].join('\n');
  const c = m.fkChain(q).matrix; let d = 0; for (let k = 0; k < 16; k++) d = Math.max(d, Math.abs(c[k] - fk.matrix[k]));
  $('dhCheck').textContent = d.toExponential(1) + ' mm'; $('dhCheck').className = d < 1e-6 ? 'ok' : 'err';
}

/* ============================== АНИМАЦИЈА ============================== */
function stopAnim() { if (anim) { cancelAnimationFrame(anim); anim = null; } }
/** Линеарна интерполација во просторот на зглобовите со smoothstep; времетраење според брзината (°/s). */
function animateTo(target, done, { sync = true } = {}) {
  stopAnim();
  const start = q.slice(), goal = clampQ(target), maxDelta = Math.max(...goal.map((g, i) => Math.abs(g - start[i]) * RAD));
  const dur = Math.max(400, maxDelta / Number($('speed').value) * 1000), begin = performance.now();
  const step = now => {
    const t = Math.min(1, (now - begin) / dur), s = t * t * (3 - 2 * t);
    ikDriving = true; const ok = setQ(start.map((v, i) => v + (goal[i] - v) * s)); ikDriving = false;
    if (!ok) { anim = null; syncIkFromPose(); return; }        // граница на работниот простор → стоп
    if (t < 1) anim = requestAnimationFrame(step); else { anim = null; if (sync) syncIkFromPose(); done?.(); }
  };
  anim = requestAnimationFrame(step);
}

/* ============================== IK: ЛИЗГАЧИ X/Y/Z + Roll/Pitch/Yaw ============================== */
const IK_IDS = ['ikX', 'ikY', 'ikZ', 'ikRoll', 'ikPitch', 'ikYaw'];
function buildIkControls() {
  const ws = CONFIG.workspaceSliders ?? { x: [-380, 380], y: [-380, 380], z: [0, 480] };
  $('ikPos').innerHTML = sliderRow('ikX', 'X', ws.x[0], ws.x[1], 1, ' mm') + sliderRow('ikY', 'Y', ws.y[0], ws.y[1], 1, ' mm') + sliderRow('ikZ', 'Z', ws.z[0], ws.z[1], 1, ' mm');
  $('ikOri').innerHTML = sliderRow('ikRoll', 'Roll', -180, 180, 1, '°') + sliderRow('ikPitch', 'Pitch', -180, 180, 1, '°') + sliderRow('ikYaw', 'Yaw', -180, 180, 1, '°');
  IK_IDS.forEach(id => { $(id + 'V').dataset.unit = id.length <= 3 ? ' mm' : '°'; bindSlider(id, v => { setSlider(id, v, 0); onIkInput(); }); });
}
const posOnlyMode = () => $('modePos').checked;
function readTarget() {
  const v = IK_IDS.map(id => Number($(id).value));
  if (!v.every(Number.isFinite)) return null;
  return { position: v.slice(0, 3), rpy: v.slice(3).map(x => x * DEG), R: rpyToMatrix(v[3] * DEG, v[4] * DEG, v[5] * DEG) };
}
function writeTarget(position, rpyRad, { pos = true, ori = true } = {}) {
  if (pos) ['ikX', 'ikY', 'ikZ'].forEach((id, i) => setSlider(id, position[i], 0));
  if (ori) ['ikRoll', 'ikPitch', 'ikYaw'].forEach((id, i) => setSlider(id, rpyRad[i] * RAD, 0));
}
/** IK лизгачите ја покажуваат тековната поза на крајната точка (кога движењето не доаѓа од IK). */
function syncIkFromPose() {
  if (!M()) return; const fk = M().fk(q);
  writeTarget(fk.position, fk.rpy);
  if (targetMarker && !gizmoDragging) { showTarget(readTarget(), true); }
}
function updateOriInputsState() { ['ikRoll', 'ikPitch', 'ikYaw'].forEach(id => { $(id).disabled = $(id + 'N').disabled = posOnlyMode(); $(id).closest('.joint').style.opacity = posOnlyMode() ? 0.45 : 1; }); }

// Целен маркер што корисникот го влече во 3D (TransformControls): стрелки = поместување, прстени = ротација.
const gizmo = new TransformControls(camera, renderer.domElement); scene.add(gizmo.getHelper());
let gizmoDragging = false;
gizmo.addEventListener('dragging-changed', e => { gizmoDragging = e.value; controls.enabled = !e.value; if (!e.value && !$('liveIk').checked) solveIK(); });
gizmo.addEventListener('objectChange', () => {                    // маркерот → лизгачите → (опц.) живо следење
  const p = targetMarker.position, mm = targetMarker.matrixWorld.elements;
  const R = [mm[0], mm[4], mm[8], mm[1], mm[5], mm[9], mm[2], mm[6], mm[10]], rpy = matrixToRpy(R);
  writeTarget([p.x, p.y, p.z], rpy, { ori: !posOnlyMode() });
  if ($('liveIk').checked) liveSolve(readTarget());
});
/** Состојба на целта: 'ok' (зелено) · 'pose' (килибарно: позицијата е достижна, ориентацијата не) · 'bad' (црвено: надвор од досег). true/false се мапираат на ok/bad. */
const TARGET_COLORS = { ok: 0x4bd49a, pose: 0xf2a33a, bad: 0xff4d6d };
function targetState(t, res, posOnly) {
  if (res.reachable) return 'ok';
  return !posOnly && M().solveLive(t, q, { positionOnly: true }).reachable ? 'pose' : 'bad';
}
function setTargetColor(state) {
  const c = TARGET_COLORS[state === true ? 'ok' : state === false ? 'bad' : state] ?? TARGET_COLORS.bad;
  targetMarker?.userData.mats.forEach(m => m.color.set(c)); errLine.material.color.set(c);
}
function showTarget(t, ok) {
  if (!targetMarker) {
    targetMarker = new THREE.Group();
    const mats = [new THREE.MeshBasicMaterial(), new THREE.MeshBasicMaterial()]; targetMarker.userData.mats = mats;
    targetMarker.add(new THREE.Mesh(new THREE.SphereGeometry(7, 24, 16), mats[0]), new THREE.Mesh(new THREE.TorusGeometry(14, 1.2, 8, 40), mats[1]), new THREE.AxesHelper(48));
    scene.add(targetMarker); gizmo.attach(targetMarker);
  }
  if (!gizmoDragging) {                                           // не го ресетирај маркерот додека се влече
    const R = t.R; targetMarker.position.set(...t.position);
    targetMarker.quaternion.setFromRotationMatrix(new THREE.Matrix4().set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1));
    targetMarker.updateMatrixWorld(true);
  }
  setTargetColor(ok);
}
function updateErrLine(tcp) {
  if (!targetMarker) return;
  const p = targetMarker.position, d = Math.hypot(p.x - tcp[0], p.y - tcp[1], p.z - tcp[2]);
  errLine.visible = d > 0.5; errGeo.setFromPoints([new THREE.Vector3(...tcp), p.clone()]); errLine.computeLineDistances();
}
/** Кај 5-DOF рака: насоката на прстите е точна, а ротацијата околу нив (twist) е одредена од конструкцијата. */
const twistNote = (r, posOnly) => (!posOnly && M().approachOnly && (r?.errTwist ?? 0) > DEG)
  ? ` Насоката на прстите е постигната; ротацијата околу оската на прстите се разликува за ${(r.errTwist * RAD).toFixed(0)}° (5 зглоба → таа ротација не е слободна).` : '';
function setStatus(text, ok = false) { const e = $('ikStatus'); e.textContent = text; e.style.color = ok ? '#82d9a8' : '#ff9bb0'; }

/**
 * Порака за недостижна цел. Разликува два случаја што корисникот лесно ги меша:
 *  а) ПОЗИЦИЈАТА е во работниот простор, но не со избраната ориентација (Roll/Pitch/Yaw);
 *  б) и самата позиција е надвор од досегот на раката.
 */
function unreachableText(t, res, posOnly) {
  const errA = posOnly ? '' : ' / ' + (res.errAng * RAD).toFixed(1) + '°';
  const posOk = !posOnly && M().solveLive(t, q, { positionOnly: true }).reachable;
  if (posOk) return `⚠ Позицијата е во работниот простор, но не и со избраната ориентација (Roll/Pitch/Yaw). ${res.reason ?? ''} Избери „Само позиција“ или промени ја ориентацијата. Најблиска поза: грешка ${res.errPos.toFixed(1)} mm${errA}.`;
  return `⚠ ЦЕЛТА Е НАДВОР ОД РАБОТНИОТ ПРОСТОР. ${res.reason ?? ''} Најблиска поза: грешка ${res.errPos.toFixed(1)} mm${errA}.`;
}
/** Живо IK: на секоја промена на X/Y/Z (или Roll/Pitch/Yaw) ги пресметува аглите и веднаш го движи роботот. */
function liveSolve(t) {
  if (!t) return; stopAnim();
  const posOnly = posOnlyMode(); let res = M().solveLive(t, q, { positionOnly: posOnly });
  ikDriving = true; const free = setQ(res.q, { record: true }); ikDriving = false;
  if (!free) {                                          // запрено на границата → вистинската грешка од тековната поза
    const e = M().poseError(q, t, posOnly);
    res = { ...res, reachable: false, errPos: e.pos, errAng: e.ang ?? res.errAng, reason: res.reason ?? 'Раката би влегла под подот или во основата — движењето е запрено на границата.' };
  }
  if (posOnly) { const fk = M().fk(q); writeTarget(fk.position, fk.rpy, { pos: false }); }   // ориентацијата е слободна → само се прикажува
  const st = targetState(t, res, posOnly); setTargetColor(st); showTarget(posOnly ? { ...t, R: M().fk(q).R } : t, st);
  if (res.reachable) setStatus(`✓ Достижно (${res.method}). Грешка: ${res.errPos.toExponential(1)} mm${posOnly ? '' : ' / ' + (res.errAng * RAD).toExponential(1) + '°'}.` + twistNote(res, posOnly), true);
  else { setStatus(unreachableText(t, res, posOnly));
    $('hud').classList.add('bad'); setTimeout(() => $('hud').classList.remove('bad'), 300); }
}
function onIkInput() {
  const t = readTarget(); if (!t) return;
  if (posOnlyMode()) { const R = M().fk(q).R; t.R = R; }
  showTarget(t, true);
  if ($('liveIk').checked) liveSolve(readTarget()); else setStatus('Притисни „Пресметај“ за да го придвижиш роботот до целта.', true);
}

/** „Пресметај“: сите IK решенија (повеќе конфигурации) + анимирано движење до избраното. */
function solveIK() {
  const t = readTarget(); if (!t) return setStatus('Внеси валидни нумерички вредности.');
  const posOnly = posOnlyMode(), res = M().solveIK(t, q, { positionOnly: posOnly });
  ik = res; ikIndex = 0; showTarget(t, targetState(t, res, posOnly));
  const sel = $('ikSolutions'); sel.innerHTML = '';
  $('approxBtn').disabled = !res.best;
  if (res.reachable) {
    res.solutions.forEach((s, i) => { const o = document.createElement('option'); o.value = i; o.textContent = `Решение ${i + 1} · ${s.labels.join(', ')}`; sel.appendChild(o); });
    sel.disabled = false; $('prevSol').disabled = $('nextSol').disabled = res.solutions.length < 2;
    setStatus(`Пронајдени ${res.solutions.length} решенија (${res.solutions[0].method}). Грешка: ${res.solutions[0].errPos.toExponential(1)} mm.` + twistNote(res.solutions[0], posOnly), true);
    renderSolTable(); animateTo(res.solutions[0].q); bus.emit('ik', res);
  } else {
    sel.disabled = true; sel.innerHTML = '<option>Нема валидно решение</option>'; $('prevSol').disabled = $('nextSol').disabled = true; $('solTable').textContent = '';
    const b = res.best, err = b ? ` Најблиска достижна конфигурација: грешка ${b.errPos.toFixed(1)} mm${posOnly ? '' : ' / ' + (b.errAng * RAD).toFixed(1) + '°'}.` : '';
    setStatus(b ? unreachableText(t, { ...b, reason: res.reason }, posOnly) : '⚠ ЦЕЛТА Е НАДВОР ОД РАБОТНИОТ ПРОСТОР. ' + res.reason);
    $('hud').classList.add('bad'); setTimeout(() => $('hud').classList.remove('bad'), 1800);
    if (b) animateTo(b.q, null, { sync: false });
  }
}
function selectSolution(i) {
  if (!ik?.solutions.length) return; ikIndex = (i + ik.solutions.length) % ik.solutions.length;
  $('ikSolutions').value = ikIndex; renderSolTable(); animateTo(ik.solutions[ikIndex].q);
}
function renderSolTable() {
  const head = 'Бр. ' + q.map((_, i) => ('q' + (i + 1)).padStart(6)).join(' ') + '  |Δ|°';
  const rows = ik.solutions.map((s, i) => `${i === ikIndex ? '▶' : ' '}${String(i + 1).padStart(2)} ` + s.q.map(a => (a * RAD).toFixed(1).padStart(6)).join(' ') + ` ${(Math.hypot(...s.q.map((a, k) => wrapPi(a - q[k]))) * RAD).toFixed(0).padStart(4)}`);
  $('solTable').textContent = [head, ...rows].join('\n');
}

/* ============================== ДОСТИЖЛИВИ ТОЧКИ + РАБОТЕН ПРОСТОР ============================== */
function computeWorkspace() {
  if (wsData) return wsData;
  wsData = M().sampleWorkspace(30000, 10); return wsData;
}
function disposeObj(o) { o?.traverse(x => { x.geometry?.dispose?.(); x.material?.dispose?.(); }); }
/** „Прикажи достижливи точки“: облак од 30 000 семплирани достижливи позиции на TCP (боја = висина). */
function togglePoints(show) {
  if (pointsObj) { scene.remove(pointsObj); disposeObj(pointsObj); pointsObj = null; }
  if (!show) return;
  const ws = computeWorkspace(), n = ws.points.length / 3, col = new Float32Array(ws.points.length), c = new THREE.Color();
  const zmax = Math.max(...Array.from({ length: n }, (_, i) => ws.points[i * 3 + 2]));
  for (let i = 0; i < n; i++) { c.setHSL(0.62 - Math.min(1, Math.max(0, ws.points[i * 3 + 2] / zmax)) * 0.55, 0.85, 0.58); col.set([c.r, c.g, c.b], i * 3); }
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(ws.points, 3)); g.setAttribute('color', new THREE.BufferAttribute(col, 3));
  pointsObj = new THREE.Points(g, new THREE.PointsMaterial({ size: 2.4, vertexColors: true, transparent: true, opacity: 0.4, depthWrite: false })); scene.add(pointsObj);
}
/** „Прикажи workspace“: надворешна и внатрешна граница на работниот простор (ротациска површина од профилот rmax/rmin по висина). */
function toggleEnvelope(show) {
  if (envelopeObj) { scene.remove(envelopeObj); disposeObj(envelopeObj); envelopeObj = null; }
  if (!show) return;
  const prof = computeWorkspace().profile, smooth = (arr, k) => arr.map((_, i) => { let s = 0, n = 0; for (let d = -1; d <= 1; d++) if (arr[i + d] !== undefined) { s += arr[i + d][k]; n++; } return s / n; });
  const rmax = smooth(prof, 'rmax');
  envelopeObj = new THREE.Group();
  const lathe = (pts, color, op) => {
    const g = new THREE.LatheGeometry(pts.map(p => new THREE.Vector2(Math.max(0.01, p[0]), p[1])), 40); g.rotateX(Math.PI / 2);
    const g2 = new THREE.Group();
    g2.add(new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color, transparent: true, opacity: op, side: THREE.DoubleSide, depthWrite: false })));
    g2.add(new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color, wireframe: true, transparent: true, opacity: op * 1.6, depthWrite: false })));
    return g2;
  };
  envelopeObj.add(lathe(prof.map((b, i) => [rmax[i], b.z]), 0x4b9cff, 0.07));
  scene.add(envelopeObj);
}

/* ============================== ЕКСПОРТ ============================== */
function download(name, text, type) {
  const a = Object.assign(document.createElement('a'), { href: URL.createObjectURL(new Blob([text], { type })), download: name });
  document.body.appendChild(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}
function exportCSV() {
  const head = ['t_s', ...CONFIG.joints.map((_, i) => `q${i + 1}_deg`), 'gripper_pct', 'gripper_width_mm', 'x_mm', 'y_mm', 'z_mm', 'roll_deg', 'pitch_deg', 'yaw_deg', 'sigma_min', 'cond'].join(',');
  download('robot-trajectory.csv', [head, ...trajectory.map(s => [s.t, ...s.angles, s.gripper, s.width, s.x, s.y, s.z, s.roll, s.pitch, s.yaw, s.sigmaMin, s.cond ?? ''].join(','))].join('\n'), 'text/csv;charset=utf-8');
}
function exportJSON() {
  download('robot-trajectory.json', JSON.stringify({ robot: CONFIG.robotName, units: CONFIG.units, exportedAt: new Date().toISOString(), joints: CONFIG.joints.map(j => ({ name: j.name, axis: j.axis, min: j.min, max: j.max, origin: j.origin })),
    dh: M().dh.map(r => ({ a: r.a, alphaDeg: r.alpha * RAD, d: r.d, thetaOffsetDeg: r.off * RAD })), tcp: CONFIG.tcp, sampleCount: trajectory.length, samples: trajectory }, null, 2), 'application/json');
}
const stateJSON = () => { const fk = M().fk(q); return { angles: q.map(a => a * RAD), gripperOpening: grip, gripperWidth: robot.gripperWidth(), position: fk.position, orientation: fk.rpy.map(a => a * RAD) }; };

/* ============================== API: REST + WebSocket ============================== */
let ws = null, wsOpen = false, syncTimer = null;
// API серверот е опционален: на GitHub Pages (или „npm run dev“) симулаторот работи сам во прелистувачот.
let apiOnline = false;
async function probeApi() {
  try {
    const r = await fetch('/api/health', { cache: 'no-store' });
    const d = r.ok && (r.headers.get('content-type') || '').includes('json') ? await r.json() : null;
    if (d?.status === 'ok') { if (!apiOnline) { apiOnline = true; $('wsStatus').textContent = 'API: REST'; if (d.websocket) connectWS(); } return; }
  } catch { /* нема сервер */ }
  apiOnline = false; $('wsStatus').textContent = 'Без API (само прелистувач)'; $('wsStatus').title = 'Симулаторот работи целосно во прелистувачот. За REST/WebSocket пушти „npm start“ локално.';
}
function scheduleSync() {                       // ограничено на ~10 Hz (перформанси)
  if (syncTimer || !apiOnline) return;
  syncTimer = setTimeout(() => { syncTimer = null; const s = stateJSON();
    if (wsOpen) ws.send(JSON.stringify({ type: 'state', ...s }));
    else fetch('/api/state', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(s) }).catch(() => {}); }, 100);
}
function handleRemote(msg) {
  if (msg.type === 'joints' && Array.isArray(msg.angles) && msg.angles.length >= N()) {
    animateTo(msg.angles.slice(0, N()).map(a => Number(a) * DEG));
    if (msg.angles.length > N()) animateGripper(Number(msg.angles[N()]) || 0);     // 6-та вредност = грипер (%)
  }
  if (msg.type === 'target' && msg.position) {
    writeTarget(msg.position.map(Number), (msg.rpy || [0, 0, 0]).map(v => Number(v) * DEG));
    solveIK();
  }
  if (msg.type === 'gripper') animateGripper(Number(msg.value) || 0);
}
function connectWS() {
  try {
    ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
    ws.onopen = () => { wsOpen = true; $('wsStatus').textContent = 'API: WS ●'; };
    ws.onmessage = e => { try { handleRemote(JSON.parse(e.data)); } catch { /* игнорирај */ } };
    ws.onclose = () => { wsOpen = false; ws = null; if (apiOnline) { $('wsStatus').textContent = 'API: REST'; setTimeout(connectWS, 3000); } };
    ws.onerror = () => ws.close();
  } catch { /* WS недостапен */ }
}
let lastCmd = 0;                                // резервен REST polling кога WS не е врзан
setInterval(async () => {
  if (wsOpen || !apiOnline) return;
  try { const d = await (await fetch('/api/command')).json();
    if (d.updatedAt > lastCmd) { lastCmd = d.updatedAt; if (d.angles?.length >= N()) handleRemote({ type: 'joints', angles: d.angles }); if (d.gripper != null) handleRemote({ type: 'gripper', value: d.gripper }); } } catch { /* API не работи */ }
}, 400);

/* ============================== КОНФИГУРАЦИЈА / STL ОД КОРИСНИК ============================== */
function fillPartSelect() { $('partSelect').innerHTML = [...new Set(CONFIG.parts.map(p => p.file))].map(f => `<option>${f}</option>`).join(''); }
function rebuildAll() {
  wsData = null; buildJointControls(); buildIkControls(); fillPartSelect(); robot.build();
  if (pointsObj) togglePoints(true); if (envelopeObj) toggleEnvelope(true);
  q = CONFIG.joints.map((_, i) => q[i] ?? 0); setQ(q); setGripper(grip);
}

/* ============================== КОПЧИЊА ============================== */
$('solveBtn').addEventListener('click', solveIK);
$('modeMove').addEventListener('click', () => { gizmo.setMode('translate'); $('modeMove').classList.add('active'); $('modeRot').classList.remove('active'); });
$('modeRot').addEventListener('click', () => { gizmo.setMode('rotate'); $('modeRot').classList.add('active'); $('modeMove').classList.remove('active'); });
$('ikSolutions').addEventListener('change', e => selectSolution(Number(e.target.value)));
$('nextSol').addEventListener('click', () => selectSolution(ikIndex + 1));
$('prevSol').addEventListener('click', () => selectSolution(ikIndex - 1));
$('approxBtn').addEventListener('click', () => { if (ik?.best) animateTo(ik.best.q, null, { sync: false }); });
$('fromCurrentBtn').addEventListener('click', () => { syncIkFromPose(); setStatus('Целта е поставена на тековната положба на крајната точка.', true); });
['modePos', 'modeFixed'].forEach(id => $(id).addEventListener('change', () => { updateOriInputsState(); syncIkFromPose(); onIkInput(); }));
$('showPoints').addEventListener('change', e => togglePoints(e.target.checked));
$('showWorkspace').addEventListener('change', e => toggleEnvelope(e.target.checked));
$('speed').addEventListener('input', e => { $('speedVal').textContent = e.target.value; });
const zero = () => { stopAnim(); setQ(CONFIG.joints.map(() => 0)); };
const home = () => { stopAnim(); setQ(homeQ()); };
$('resetBtn').addEventListener('click', () => { home(); setGripper(0); });
$('resetIkBtn').addEventListener('click', () => { home(); ik = null; $('solTable').textContent = ''; setStatus('Ресетирано на работна поза.', true); });
$('zeroBtn').addEventListener('click', zero); $('homeBtn').addEventListener('click', home);
// демо: завртување, спуштање до „предмет“, фаќање и подигање (секвенца од пози во зглобниот простор)
const DEMO = [[45, 20, 70, 0, 80, 100], [45, 45, 70, 0, 60, 100], [45, 45, 70, 0, 60, 15], [-40, 15, 60, 60, 70, 15], [-40, 40, 75, 60, 55, 100], [0, 30, 60, 0, 60, 0]];
function runDemo(i = 0) {
  if (i >= DEMO.length) return;
  const p = DEMO[i], qq = p.slice(0, N()).map(a => a * DEG);
  animateTo(qq, () => { animateGripper(p[5]); setTimeout(() => runDemo(i + 1), 450); });
}
$('animateBtn').addEventListener('click', () => runDemo());
$('axesBtn').addEventListener('click', () => { $('axesBtn').classList.toggle('active'); robot.setAxesVisible($('axesBtn').classList.contains('active')); });
$('trailBtn').addEventListener('click', () => { $('trailBtn').classList.toggle('active'); trail.visible = $('trailBtn').classList.contains('active'); });
$('homeCameraBtn').addEventListener('click', homeCamera); $('topCameraBtn').addEventListener('click', topCamera); $('sideCameraBtn').addEventListener('click', sideCamera);
$('exportBtn').addEventListener('click', exportCSV); $('exportJsonBtn').addEventListener('click', exportJSON);
$('clearTrajBtn').addEventListener('click', () => { trajectory = []; trailN = 0; trailGeo.setDrawRange(0, 0); t0 = performance.now(); $('trajInfo').textContent = 'Траекторија: 0 примероци'; });
$('copyStateBtn').addEventListener('click', () => navigator.clipboard.writeText(JSON.stringify(stateJSON(), null, 2)).then(() => setStatus('JSON состојбата е копирана.', true)).catch(() => setStatus('Clipboard не е достапен.')));
$('cfgFile').addEventListener('change', async e => {
  try { applyConfig(JSON.parse(await e.target.files[0].text())); rebuildAll(); setStatus('Конфигурацијата е вчитана.', true); } catch (err) { setStatus('Грешка во конфигурацијата: ' + err.message); }
});
$('stlFile').addEventListener('change', async e => {
  try { await robot.replacePart($('partSelect').value, await e.target.files[0].arrayBuffer()); setQ(q); setStatus('STL делот е заменет.', true); } catch (err) { setStatus('Грешка при STL: ' + err.message); }
});
$('legend').innerHTML = '<span class="dot" style="background:#4bd49a"></span> достижна &nbsp; <span class="dot" style="background:#f2a33a"></span> само позицијата &nbsp; <span class="dot" style="background:#ff4d6d"></span> недостижна &nbsp; <span class="dot" style="background:#56d6d0"></span> траг на TCP';

/* ============================== СТАРТ ============================== */
buildJointControls(); buildGripperControls(); buildIkControls(); fillPartSelect(); updateOriInputsState(); homeCamera(); resize(); probeApi(); setInterval(() => { if (!apiOnline) probeApi(); }, 15000);
robot.load((n, total) => { $('loadStatus').textContent = `Се вчитуваат STL делови ${n}/${total}...`; })
  .then(() => { $('loadStatus').textContent = `${robot.files().length} STL датотеки вчитани (${Object.keys(robot.meshes).length} делови)`; $('loadStatus').previousElementSibling.style.background = '#4bd49a'; robot.setAxesVisible(true); setGripper(0); setQ(q); showTarget(readTarget(), true); window.__ready = true; })
  .catch(err => { $('loadStatus').textContent = 'Грешка при вчитување STL'; setStatus('Не може да се вчита STL: ' + err.message); console.error(err); });
window.__cam = cam;
window.__robot = { get q() { return q; }, setQ, liveSolve, readTarget, solveIK, M, setGripper, setFingers, onIkInput, robot };   // за дебагирање/тестирање
