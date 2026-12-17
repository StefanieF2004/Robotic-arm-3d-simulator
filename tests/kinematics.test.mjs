// Автоматски тестови на кинематиката и склопот: npm test
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { createModel, deriveDH, DEG, RAD, rpyToMatrix, matrixToRpy, mulV, cross } from '../src/kinematics/Math3D.js';
import * as GK from '../src/robot/GripperKinematics.js';

const cfg = JSON.parse(fs.readFileSync(new URL('../src/robot/robot-config.json', import.meta.url), 'utf8'));
const m = createModel(cfg);
let seed = 12345; const rnd = () => (seed = (seed * 1664525 + 1013904223) % 4294967296) / 4294967296; // детерминистички
const randQ = () => cfg.joints.map(j => (j.min + rnd() * (j.max - j.min)) * DEG);
const HOME = cfg.home.map(a => a * DEG);

test('Склоп: сите делови се STL датотеки што постојат, без примитивни облици', () => {
  assert.equal(cfg.shapes, undefined, 'нема "shapes" (цилиндри/кутии) во конфигурацијата');
  const need = ['base_link', 'base_link_upper', 'arm_link_1', 'arm_link_2', 'arm_link_3', 'gripper_base', 'gripper_sleeve',
    'gripper_link', 'gripper_gear_left', 'gripper_gear_right', 'gripper_part_left', 'gripper_part_right'].map(f => f + '.stl');
  const files = new Set(cfg.parts.map(p => p.file));
  need.forEach(f => assert.ok(files.has(f), `недостасува ${f}`));
  files.forEach(f => assert.ok(fs.existsSync(new URL(`../public/models/${f}`, import.meta.url)), `не постои public/models/${f}`));
  cfg.parts.filter(p => p.group !== 'gripper').forEach(p => {
    assert.equal(p.quaternion.length, 4); assert.ok(Math.abs(Math.hypot(...p.quaternion) - 1) < 1e-6, 'единичен кватернион');
  });
});
test('Структура на реалниот модел: 5 зглоба z,y,y,z,y + грипер', () => {
  assert.deepEqual(cfg.joints.map(j => j.axis), ['z', 'y', 'y', 'z', 'y']);
  assert.ok(cfg.gripper && cfg.gripper.closedArmAngle !== cfg.gripper.openArmAngle);
});
test('Невалидна конфигурација се одбива', () => {
  const bad = structuredClone(cfg); bad.joints[3].axis = 'w';
  assert.throws(() => createModel(bad));
  const bad2 = structuredClone(cfg); bad2.joints[1].min = 50; bad2.joints[1].max = 10;
  assert.throws(() => createModel(bad2));
});
test('DH (изведени параметри) == генерализиран ланец (3D хиерархија)', () => {
  for (let k = 0; k < 500; k++) {
    const q = randQ(), a = m.fkDH(q).matrix, b = m.fkChain(q).matrix;
    a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < 1e-9));
  }
  const d = deriveDH(cfg.joints, cfg.tcp);
  assert.equal(d.rows.length, 5);
  assert.ok(Math.abs(d.rows[1].a - 113.12) < 1e-6, 'надлактица = 113.12 mm (растојание меѓу оските на рамото и лактот)');
});
test('Директна кинематика: нулта поза = исправена рака, TCP според измерениот склоп', () => {
  const f = m.fk([0, 0, 0, 0, 0]);
  [-38.145, -26.05, 432.145].forEach((v, i) => assert.ok(Math.abs(f.position[i] - v) < 1e-6));
  f.rpy.forEach(a => assert.ok(Math.abs(Math.sin(a)) < 1e-9));
});
test('RPY ↔ матрица', () => {
  for (let k = 0; k < 200; k++) {
    const r = [rnd() * 6 - 3, rnd() * 3 - 1.5, rnd() * 6 - 3], R = rpyToMatrix(...r), R2 = rpyToMatrix(...matrixToRpy(R));
    R.forEach((v, i) => assert.ok(Math.abs(v - R2[i]) < 1e-9));
  }
});
test('Јакобијан = нумерички извод на FK (позиција и насока на прстите)', () => {
  for (let k = 0; k < 100; k++) {
    const q = randQ(), J = m.jacobian(q), f = m.fk(q), a = [f.R[2], f.R[5], f.R[8]];
    for (let j = 0; j < q.length; j++) {
      const q2 = q.slice(); q2[j] += 1e-6; const f2 = m.fk(q2);
      for (let r = 0; r < 3; r++) assert.ok(Math.abs((f2.position[r] - f.position[r]) / 1e-6 - J[r][j]) < 1e-3);
      const da = [f2.R[2] - a[0], f2.R[5] - a[1], f2.R[8] - a[2]].map(x => x / 1e-6), w = [J[3][j], J[4][j], J[5][j]], pred = cross(w, a);
      for (let r = 0; r < 3; r++) assert.ok(Math.abs(da[r] - pred[r]) < 1e-4);
    }
  }
});
test('IK (позиција + насока на прстите): секоја достижна поза од FK се решава', () => {
  let n = 0;
  for (let k = 0; k < 80; k++) {
    const q = randQ(), f = m.fk(q); if (!m.isValid(q)) continue; n++;
    const target = { position: f.position, R: f.R }, r = m.solveIK(target, HOME);
    assert.ok(r.reachable, 'мора да има решение за ' + q.map(x => (x * RAD).toFixed(0)));
    r.solutions.forEach(s => { const e = m.poseError(s.q, target); assert.ok(e.pos < 0.05 && e.ang < 5e-4); });
  }
  assert.ok(n > 50);
});
test('IK само позиција: повеќе решенија (гранки рамо/лакот/зглоб)', () => {
  let maxSols = 0;
  for (let k = 0; k < 40; k++) {
    const q = randQ(), f = m.fk(q); if (!m.isValid(q)) continue;
    const r = m.solveIK({ position: f.position, R: f.R }, HOME, { positionOnly: true });
    assert.ok(r.reachable); maxSols = Math.max(maxSols, r.solutions.length);
    r.solutions.forEach(s => assert.ok(m.poseError(s.q, { position: f.position }, true).pos < 0.05));
  }
  assert.ok(maxSols >= 2, 'барем две различни конфигурации');
});
test('Недостижна цел → reachable=false, причина и најблиска конфигурација', () => {
  const r = m.solveIK({ position: [600, 0, 200], R: rpyToMatrix(0, 0, 0) }, HOME, { positionOnly: true });
  assert.equal(r.reachable, false); assert.ok(r.reason && r.best);
  const live = m.solveLive({ position: [600, 0, 200], R: rpyToMatrix(0, 0, 0) }, HOME, { positionOnly: true });
  assert.equal(live.reachable, false); assert.ok(live.errPos > 100);
});
test('Живо IK е непрекинато: мали поместувања на целта → мали промени на аглите', () => {
  let q = HOME.slice(); const p0 = m.fk(q).position;
  for (let s = 1; s <= 40; s++) {
    const t = { position: [p0[0] + s, p0[1] - s * 0.5, p0[2] + s * 0.3] }, r = m.solveLive(t, q, { positionOnly: true });
    assert.ok(r.reachable); assert.ok(Math.max(...r.q.map((x, i) => Math.abs(x - q[i]))) < 5 * DEG); q = r.q;
  }
});
test('Сингуларитет: испружен лакот (q3=0) се детектира', () => {
  assert.ok(m.singularity([0, 0, 0, 0, 0.8]).near);
  assert.ok(!m.singularity(HOME).near);
});
test('Работен простор: семплирање враќа точки над подот', () => {
  const ws = m.sampleWorkspace(2000, 10, rnd);
  assert.ok(ws.profile.length > 10);
  for (let i = 0; i < 2000; i++) assert.ok(ws.points[i * 3 + 2] >= 0);
});
test('Грипер: затворен ≈ 0 mm, отворен > 25 mm, монотоно отворање, симетрично', () => {
  const g = cfg.gripper;
  assert.ok(GK.gripperWidth(g, 0) < 1.5);
  assert.ok(GK.gripperWidth(g, 100) > 25);
  let prev = -1; for (let p = 0; p <= 100; p += 5) { const w = GK.gripperWidth(g, p); assert.ok(w >= prev - 1e-9); prev = w; }
  for (const p of [0, 50, 100]) {   // паралелограм: прстите не се вртат (речиси константен агол)
    const a = GK.linkage(g, GK.armAngle(g, p), true).psi * RAD, b = GK.linkage(g, GK.armAngle(g, 0), true).psi * RAD;
    assert.ok(Math.abs(a - b) < 6);
  }
  const mid = (GK.jawPoint(g, 60, true)[0] + GK.jawPoint(g, 60, false)[0]) / 2;
  assert.ok(Math.abs(mid - cfg.gripper.tcpLocal[0]) < 1.5, 'центарот меѓу прстите е на оската на TCP');
});
test('Должини на спојките одговараат на STL отворите', () => {
  const g = cfg.gripper;
  for (const p of [0, 30, 70, 100]) for (const left of [true, false]) {
    const s = GK.linkage(g, GK.armAngle(g, p), left);
    assert.ok(Math.abs(Math.hypot(s.B[0] - s.P[0], s.B[1] - s.P[1]) - g.linkLength) < 1e-6);
    assert.ok(Math.abs(Math.hypot(s.B[0] - s.A[0], s.B[1] - s.A[1]) - 22) < 1e-6);
  }
  void mulV;
});
test('Граница на работниот простор: судир со подот/основата се детектира', () => {
  assert.ok(m.isValid(HOME), 'работната поза е дозволена');
  assert.ok(m.isValid([0, 0, 0, 0, 0]), 'исправена рака е дозволена');
  const down = [0, 90, 90, 0, 90].map(a => a * DEG);
  const c = m.checkCollision(down);
  assert.equal(c.ok, false); assert.match(c.reason, /подот/); assert.ok(c.minZ < 0);
  // бинарно пребарување до границата (исто како во setQ): последната дозволена поза е над подот
  let lo = 0, hi = 1; for (let k = 0; k < 14; k++) { const mid = (lo + hi) / 2; if (m.isValid(HOME.map((v, i) => v + (down[i] - v) * mid))) lo = mid; else hi = mid; }
  const stop = HOME.map((v, i) => v + (down[i] - v) * lo), cs = m.checkCollision(stop);
  assert.ok(cs.ok && cs.minZ >= 0 && cs.minZ < 2, `запира точно на подот (minZ=${cs.minZ.toFixed(2)})`);
});
test('IK решенијата и работниот простор никогаш не одат под подот', () => {
  const r = m.solveIK({ position: [200, 0, 40], R: rpyToMatrix(0, 0, 0) }, HOME, { positionOnly: true });
  for (const s of r.solutions) assert.ok(m.isValid(s.q));
  const low = m.solveIK({ position: [150, -26, 5], R: rpyToMatrix(0, 0, 0) }, HOME, { positionOnly: true });
  for (const s of low.solutions) assert.ok(m.isValid(s.q));
  const ws = m.sampleWorkspace(2000, 10);
  assert.equal(ws.points.length, 6000);
  for (let i = 2; i < ws.points.length; i += 3) assert.ok(ws.points[i] >= 0);
});
