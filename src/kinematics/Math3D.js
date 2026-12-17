/**
 * Math3D.js — кинематичко јадро (чист JavaScript, без Three.js).
 * Работи и во прелистувач (симулатор) и во Node.js (REST/WebSocket сервер, тестови).
 *
 * Конвенции:  должини = mm, агли = радијани, матрици = 4x4 по редови (row-major, низа од 16).
 * RPY (Roll-Pitch-Yaw) = ZYX конвенција:  R = Rz(yaw) · Ry(pitch) · Rx(roll).
 *
 * Содржина:
 *   1. Алгебра на 4x4 матрици
 *   2. Директна кинематика: (а) класичен Денавит–Хартенберг (параметрите се изведуваат автоматски од
 *      геометријата — deriveDH), (б) генерализиран ланец (идентичен со Three.js хиерархијата)
 *   3. Геометриски Јакобијан 6×n, задачен Јакобијан + анализа на сингуларности
 *   4. Инверзна кинематика: нумеричка Levenberg–Marquardt / Damped Least Squares со повеќе почетни точки
 *      → сите различни решенија (рамо напред/назад, лакот +/−, зглоб +/−)
 *   5. Работен простор
 *
 * Кинематичка структура на реалниот робот (OmArm, од STL деловите):
 *   J1 (z) основа · J2 (y) рамо · J3 (y) лакот · J4 (z) ротација на подлактицата · J5 (y) навалување на грипер
 *   + грипер (посебен SG90 актуатор, не влијае на кинематиката на TCP).
 * Рамото е поместено 23.1 mm од оската на основата, а подлактицата/грипер се поместени странично, па раката
 * НЕМА сферичен зглоб → IK се решава нумерички. Со 5 зглоба TCP може да ја достигне позицијата и насоката на
 * прстите, но не и произволна ротација околу оската на прстите (тоа е физичко ограничување, не грешка).
 */

export const DEG = Math.PI / 180;
export const RAD = 180 / Math.PI;

/* ------------------------------------------------------------------ 1. МАТРИЦИ */
export const identity = () => [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1];
export function mul(A, B) {
  const C = new Array(16).fill(0);
  for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) {
    let s = 0; for (let k = 0; k < 4; k++) s += A[r*4+k] * B[k*4+c]; C[r*4+c] = s;
  }
  return C;
}
export const trans = (x, y, z) => [1,0,0,x, 0,1,0,y, 0,0,1,z, 0,0,0,1];
export function rotAxis(axis, t) {
  const c = Math.cos(t), s = Math.sin(t);
  if (axis === 'x') return [1,0,0,0, 0,c,-s,0, 0,s,c,0, 0,0,0,1];
  if (axis === 'y') return [c,0,s,0, 0,1,0,0, -s,0,c,0, 0,0,0,1];
  if (axis === 'z') return [c,-s,0,0, s,c,0,0, 0,0,1,0, 0,0,0,1];
  throw new Error(`Непозната оска: ${axis}`);
}
export const axisVec = (axis) => (axis === 'x' ? [1,0,0] : axis === 'y' ? [0,1,0] : [0,0,1]);
export const posOf = (T) => [T[3], T[7], T[11]];
export const rotOf = (T) => [T[0],T[1],T[2], T[4],T[5],T[6], T[8],T[9],T[10]]; // 3x3
export const mulV = (R, v) => [R[0]*v[0]+R[1]*v[1]+R[2]*v[2], R[3]*v[0]+R[4]*v[1]+R[5]*v[2], R[6]*v[0]+R[7]*v[1]+R[8]*v[2]];
export const mul3 = (A, B) => { const C = new Array(9).fill(0);
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) for (let k = 0; k < 3; k++) C[r*3+c] += A[r*3+k]*B[k*3+c]; return C; };
export const transpose3 = (R) => [R[0],R[3],R[6], R[1],R[4],R[7], R[2],R[5],R[8]];
export const fromRot = (R, p = [0,0,0]) => [R[0],R[1],R[2],p[0], R[3],R[4],R[5],p[1], R[6],R[7],R[8],p[2], 0,0,0,1];
export const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
export const wrapPi = (a) => { a = (a + Math.PI) % (2*Math.PI); if (a < 0) a += 2*Math.PI; return a - Math.PI; };

/** Класична DH матрица: Rz(theta)·Tz(d)·Tx(a)·Rx(alpha). */
export function dhMatrix(a, alpha, d, theta) {
  const ct = Math.cos(theta), st = Math.sin(theta), ca = Math.cos(alpha), sa = Math.sin(alpha);
  return [ct, -st*ca,  st*sa, a*ct,
          st,  ct*ca, -ct*sa, a*st,
          0,   sa,     ca,    d,
          0,   0,      0,     1];
}

/** Ориентација (Roll,Pitch,Yaw) → ротациона матрица 3x3, R = Rz(y)·Ry(p)·Rx(r). */
export function rpyToMatrix(roll, pitch, yaw) {
  const cr = Math.cos(roll), sr = Math.sin(roll), cp = Math.cos(pitch), sp = Math.sin(pitch), cy = Math.cos(yaw), sy = Math.sin(yaw);
  return [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr,
          sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr,
          -sp,   cp*sr,            cp*cr];
}
/** Ротациона матрица 3x3 → [roll, pitch, yaw] (ZYX). Во гимбал-лок yaw = 0. */
export function matrixToRpy(R) {
  const sp = -R[6];
  if (Math.abs(sp) < 1 - 1e-9) return [Math.atan2(R[7], R[8]), Math.asin(sp), Math.atan2(R[3], R[0])];
  return [Math.atan2(-R[5], R[4]), sp > 0 ? Math.PI/2 : -Math.PI/2, 0];
}
/** Агол (rad) и вектор на грешка (ротациски вектор) од R1 до R2 во светски координати. */
export function rotationError(Rcur, Rtar) {
  const E = mul3(Rtar, transpose3(Rcur)); // Rtar · Rcurᵀ
  const c = Math.max(-1, Math.min(1, (E[0]+E[4]+E[8]-1)/2)), ang = Math.acos(c);
  let v = [E[7]-E[5], E[2]-E[6], E[3]-E[1]];
  const s = Math.hypot(...v);
  if (s < 1e-9) { if (c > 0) return { angle: 0, vec: [0,0,0] };
    // ~180°: оската од дијагоналата
    const k = [Math.sqrt(Math.max(0,(E[0]+1)/2)), Math.sqrt(Math.max(0,(E[4]+1)/2)), Math.sqrt(Math.max(0,(E[8]+1)/2))];
    return { angle: Math.PI, vec: k.map(x => x*Math.PI) }; }
  return { angle: ang, vec: v.map(x => x/s*ang) };
}

/* ------------------------------------------------------------------ 2. МОДЕЛ */
const v3 = {
  add: (a, b) => [a[0]+b[0], a[1]+b[1], a[2]+b[2]], sub: (a, b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]],
  mul: (a, s) => [a[0]*s, a[1]*s, a[2]*s], dot: (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2],
  norm: (a) => Math.hypot(a[0], a[1], a[2]), unit: (a) => { const n = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0]/n, a[1]/n, a[2]/n]; },
};
/** Хомогена матрица од три оски (колони) и потекло. */
const frameOf = (x, y, z, o) => [x[0], y[0], z[0], o[0], x[1], y[1], z[1], o[1], x[2], y[2], z[2], o[2], 0, 0, 0, 1];
/** Инверзна на крута трансформација (R,p) → (Rᵀ, −Rᵀp). */
export function invRigid(T) {
  const Rt = transpose3(rotOf(T)), p = mulV(Rt, posOf(T));
  return fromRot(Rt, [-p[0], -p[1], -p[2]]);
}

/**
 * Автоматско изведување на класичните DH параметри од геометријата на ланецот.
 *
 * Во нулта поза (сите q=0) рамките на зглобовите се паралелни со светскиот систем, па оската на секој зглоб
 * е права (точка pᵢ + правец zᵢ). За секој пар соседни оски се бара заедничката нормала (xᵢ), а од неа
 *   dᵢ = (Oᵢ−Oᵢ₋₁)·zᵢ₋₁,  aᵢ = (Oᵢ−Oᵢ₋₁)·xᵢ,  αᵢ = ∠(zᵢ₋₁→zᵢ) околу xᵢ,  θᵢ,офсет = ∠(xᵢ₋₁→xᵢ) околу zᵢ₋₁.
 * Последната „оска“ е оската на алатката (насока на прстите низ TCP). Се враќаат и константните
 * трансформации T_base (свет → рамка 0) и T_tool (рамка n → TCP), така што
 *   T₀ᵀᶜᴾ(q) = T_base · Π Aᵢ(qᵢ+θᵢ,офсет) · T_tool   е ИДЕНТИЧНО со 3D хиерархијата (проверено во тестовите).
 */
export function deriveDH(joints, tcp) {
  const n = joints.length, P = [], Zs = [];
  let o = [0, 0, 0];
  joints.forEach(j => { o = v3.add(o, j.origin); P.push(o); Zs.push(axisVec(j.axis)); });
  const tcpW = v3.add(o, tcp);
  P.push(tcpW); Zs.push([0, 0, 1]);                  // оска на алатката (во нулта поза = светско Z)
  const EPS = 1e-9, O = [P[0]], X = [null], rows = [];
  for (let k = 1; k <= n; k++) {
    const z0 = Zs[k-1], z1 = Zs[k], c = cross(z0, z1), o0 = O[k-1];
    let A, B, xk;
    if (v3.norm(c) > 1e-9) {                         // оските не се паралелни → најблиски точки
      const w = v3.sub(o0, P[k]), b = v3.dot(z0, z1), d = v3.dot(z0, w), e = v3.dot(z1, w), den = 1 - b*b;
      const s = (b*e - d) / den, t = (e - b*d) / den;
      A = v3.add(o0, v3.mul(z0, s)); B = v3.add(P[k], v3.mul(z1, t));
      xk = v3.norm(v3.sub(B, A)) > 1e-6 ? v3.unit(v3.sub(B, A)) : v3.unit(c);
    } else {                                          // паралелни оски → нормала од Oₖ₋₁
      const t = v3.dot(v3.sub(o0, P[k]), z1); A = o0; B = v3.add(P[k], v3.mul(z1, t));
      xk = v3.norm(v3.sub(B, A)) > 1e-6 ? v3.unit(v3.sub(B, A)) : (X[k-1] ?? v3.unit(cross(z0, Math.abs(z0[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0])));
    }
    O.push(B); X.push(xk);
    if (k === 1) X[0] = xk;                           // рамка 0: x₀ = x₁ → θ₁,офсет = 0
    const dO = v3.sub(B, o0);
    rows.push({ a: v3.dot(dO, xk), d: v3.dot(dO, z0),
      alpha: Math.atan2(v3.dot(cross(z0, z1), xk), v3.dot(z0, z1)),
      off: Math.atan2(v3.dot(cross(X[k-1], xk), z0), v3.dot(X[k-1], xk)) });
    if (Math.abs(v3.dot(xk, z0)) > 1e-6 || Math.abs(v3.dot(xk, z1)) > 1e-6) throw new Error('DH: заедничката нормала не е нормална на оските.');
    void EPS;
  }
  const base = frameOf(X[0], cross(Zs[0], X[0]), Zs[0], O[0]);
  const frameN = frameOf(X[n], cross(Zs[n], X[n]), Zs[n], O[n]);
  const tool = mul(invRigid(frameN), trans(...tcpW));
  return { rows, base, tool };
}

export function createModel(cfg) {
  const joints = cfg.joints, n = joints?.length ?? 0;
  if (!n) throw new Error('Конфигурацијата нема зглобови.');
  joints.forEach((j, i) => {
    if (!['x', 'y', 'z'].includes(j.axis) || !(j.min < j.max) || !Array.isArray(j.origin) || j.origin.length !== 3)
      throw new Error(`Зглоб ${i + 1}: невалидни axis/min/max/origin.`);
  });
  const tcp = cfg.tcp || [0, 0, 0];
  const lim = (i) => [joints[i].min*DEG, joints[i].max*DEG];
  const tolPos = cfg.ik?.positionTolerance ?? 0.05, tolAng = cfg.ik?.orientationTolerance ?? 5e-4;

  /* ---------------------------------------------------------- ДИРЕКТНА КИНЕМАТИКА */
  const DH = deriveDH(joints, tcp);
  const dh = DH.rows;
  /** (а) FK по класичен DH: T = T_base · A₁(q₁+θ₁)·…·Aₙ(qₙ+θₙ) · T_tool. Враќа и меѓу-рамки. */
  function fkDH(q) {
    let T = DH.base; const frames = [T];
    for (let i = 0; i < n; i++) { T = mul(T, dhMatrix(dh[i].a, dh[i].alpha, dh[i].d, (q[i] ?? 0) + dh[i].off)); frames.push(T); }
    return pack(mul(T, DH.tool), frames);
  }
  /** (б) FK по генерализиран ланец Trans(originᵢ)·Rot(axisᵢ,qᵢ) — идентично на Three.js хиерархијата. */
  function fkChain(q) {
    let T = identity(); const frames = [];
    for (let i = 0; i < n; i++) {
      T = mul(T, trans(...joints[i].origin)); frames.push(T);
      T = mul(T, rotAxis(joints[i].axis, q[i] ?? 0));
    }
    return pack(mul(T, trans(tcp[0], tcp[1], tcp[2])), frames);
  }
  function pack(T, frames) { const R = rotOf(T); return { matrix: T, position: posOf(T), R, rpy: matrixToRpy(R), frames }; }
  const fk = fkDH;                                     // главна FK = DH модел (ист резултат како fkChain)

  /** Геометриски Јакобијан 6×n во светски координати: [Jv; Jω] (Jv: mm/rad, Jω: rad/rad). */
  function jacobian(q) {
    let T = identity(); const zs = [], ps = [];
    for (let i = 0; i < n; i++) {
      T = mul(T, trans(...joints[i].origin));
      zs.push(mulV(rotOf(T), axisVec(joints[i].axis))); ps.push(posOf(T));
      T = mul(T, rotAxis(joints[i].axis, q[i] ?? 0));
    }
    const pe = posOf(mul(T, trans(tcp[0], tcp[1], tcp[2])));
    const J = Array.from({ length: 6 }, () => new Array(n).fill(0));
    for (let i = 0; i < n; i++) {
      const v = cross(zs[i], [pe[0]-ps[i][0], pe[1]-ps[i][1], pe[2]-ps[i][2]]);
      for (let r = 0; r < 3; r++) { J[r][i] = v[r]; J[r+3][i] = zs[i][r]; }
    }
    return J;
  }
  /**
   * „Задачен“ Јакобијан (квадратен кога n = 5): позиција (3 реда) + двете ротации што ја менуваат НАСОКАТА на прстите
   * (околу x и y на алатката). Ротацијата околу оската на прстите не може да се контролира со 5 зглобови.
   * Аголните редови се множат со L_REF за да имаат иста единица (mm) како позицијата.
   */
  const L_REF = 100;
  function taskJacobian(q, J = jacobian(q)) {
    if (n >= 6) return J.map((r, i) => i < 3 ? r : r.map(v => v * L_REF));
    const Rt = transpose3(fk(q).R), Jw = [J[3], J[4], J[5]];
    const Jt = [J[0], J[1], J[2]];
    for (const row of [0, 1]) Jt.push(Array.from({ length: n }, (_, c) => (Rt[row*3]*Jw[0][c] + Rt[row*3+1]*Jw[1][c] + Rt[row*3+2]*Jw[2][c]) * L_REF));
    return Jt.slice(0, Math.max(3, n));
  }

  /** Анализа на сингуларности: σmin, σmax, κ, det (на квадратниот задачен Јакобијан) и тип на сингуларитет. */
  function singularity(q) {
    const J = jacobian(q), Jt = taskJacobian(q, J), s = singularValues(Jt);
    const detJ = Jt.length === n ? determinant(Jt) : NaN;
    const types = [];
    if (n >= 3 && Math.abs(Math.sin(q[2])) < 0.06) types.push('сингуларитет на лактот (надлактицата и подлактицата се во права линија — раката е испружена)');
    if (n >= 5 && Math.abs(Math.sin(q[4])) < 0.06) types.push('сингуларитет на зглобот (q5≈0: оската на J4 е паралелна со насоката на прстите)');
    if (n >= 2) { const w = wristCenter(q); const base = posOf(fkChain(q).frames[1]);
      if (Math.hypot(w[0] - base[0], w[1] - base[1]) < 8) types.push('сингуларитет на рамото (центарот на зглобот е над оската на основата)'); }
    return { ...s, detJ, types, near: types.length > 0 || s.min < 2 || s.cond > 400 };
  }
  /** Центар на зглобот = потекло на последниот зглоб (пресек на оските J4 и J5). */
  const wristCenter = (q) => posOf(fkChain(q).frames[n - 1]);

  /* ---------------------------------------------------------- СУДИР СО ПОДОТ И СО ОСНОВАТА (граница на работниот простор) */
  // За секој линк (2..n) во JSON има опкружувачки точки измерени од STL деловите ("collision.points").
  // Конфигурацијата е дозволена само ако ниту една точка не е под подот (z < floorZ) и ниту една точка од
  // подлактицата/зглобот/грипер не влегува во кутијата на основата.
  const coll = cfg.collision;
  /** Рамки на линковите (по ротацијата на зглобот) во светски координати. */
  function linkFrames(q) {
    let T = identity(); const out = [T];
    for (let i = 0; i < n; i++) { T = mul(mul(T, trans(...joints[i].origin)), rotAxis(joints[i].axis, q[i] ?? 0)); out.push(T); }
    return out;
  }
  function checkCollision(q) {
    if (!coll?.points) return { ok: true, minZ: Infinity };
    const F = linkFrames(q), floor = coll.floorZ ?? 0, box = coll.baseKeepOut?.box, from = coll.baseKeepOut?.fromLink ?? 99;
    let minZ = Infinity, hit = null;
    for (const [k, pts] of Object.entries(coll.points)) {
      const T = F[Number(k)]; if (!T) continue;
      for (const p of pts) {
        const x = T[0]*p[0] + T[1]*p[1] + T[2]*p[2] + T[3], y = T[4]*p[0] + T[5]*p[1] + T[6]*p[2] + T[7], z = T[8]*p[0] + T[9]*p[1] + T[10]*p[2] + T[11];
        if (z < minZ) minZ = z;
        if (!hit && z < floor - 1e-6) hit = { type: 'floor', link: Number(k) };
        if (!hit && box && Number(k) >= from && x > box[0][0] && x < box[1][0] && y > box[0][1] && y < box[1][1] && z > box[0][2] && z < box[1][2]) hit = { type: 'base', link: Number(k) };
      }
    }
    const names = { 2: 'надлактица', 3: 'подлактица', 4: 'зглоб', 5: 'грипер' };
    return { ok: !hit, minZ, hit, reason: hit ? `судир со ${hit.type === 'floor' ? 'подот' : 'основата'} (${names[hit.link] ?? 'линк ' + hit.link})` : null };
  }
  const isValid = (q) => checkCollision(q).ok;

  /* ---------------------------------------------------------- ИНВЕРЗНА КИНЕМАТИКА (нумеричка, Levenberg–Marquardt / DLS) */
  const clampQ = (q) => q.map((x, i) => Math.max(lim(i)[0], Math.min(lim(i)[1], x)));
  const ORI_W = 100;                                   // mm/rad — тежина на ориентацијата во грешката
  /**
   * Кај рака со помалку од 6 зглоба „ориентација“ = НАСОКАТА на прстите (оската z на алатката, зададена со Roll/Pitch/Yaw).
   * Ротацијата околу самата оска на прстите („twist“) не е слободна → само се пресметува и прикажува (errTwist).
   */
  const approachOnly = cfg.ik?.approachOnly ?? n < 6;
  /** Грешка [dx,dy,dz,(wx,wy,wz)·ORI_W] до целта; ang = аголна грешка што се решава, twist = целосна ротациска разлика. */
  function poseError(q, target, positionOnly = false) {
    const f = fk(q), ep = [target.position[0]-f.position[0], target.position[1]-f.position[1], target.position[2]-f.position[2]];
    if (positionOnly || !target.R) return { vec: ep, pos: Math.hypot(...ep), ang: 0, twist: 0 };
    const full = rotationError(f.R, target.R);
    if (!approachOnly) return { vec: [...ep, ...full.vec.map(x => x * ORI_W)], pos: Math.hypot(...ep), ang: full.angle, twist: full.angle };
    const ac = [f.R[2], f.R[5], f.R[8]], at = [target.R[2], target.R[5], target.R[8]];
    const c = cross(ac, at), sn = Math.hypot(...c), cs = v3.dot(ac, at), ang = Math.atan2(sn, cs);
    let w = [0, 0, 0];
    if (sn > 1e-12) w = c.map(x => x / sn * ang);
    else if (cs < 0) w = v3.mul(v3.unit(cross(ac, Math.abs(ac[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0])), Math.PI);
    return { vec: [...ep, ...w.map(x => x * ORI_W)], pos: Math.hypot(...ep), ang, twist: full.angle };
  }
  const cost = (e) => Math.hypot(...e.vec);
  /**
   * Damped Least Squares со адаптивно придушување (Levenberg–Marquardt) и ограничувања на зглобовите:
   *   Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e,  λ се намалува при успешен чекор и се зголемува при неуспешен.
   * positionOnly → само X/Y/Z (3 реда од J); инаку целосна поза (6 реда, ориентацијата со тежина ORI_W).
   */
  function ikNumeric(target, q0, { iterations = 150, positionOnly = false } = {}) {
    let q = clampQ(q0.slice()), lambda = 0.5, e = poseError(q, target, positionOnly), it = 0, stall = 0;
    for (; it < iterations && (e.pos > tolPos*0.2 || (!positionOnly && e.ang > tolAng*0.2)); it++) {
      let J = jacobian(q);
      if (positionOnly) J = J.slice(0, 3);
      else {
        if (approachOnly) {                            // само насоката a: аголните редови се проектираат нормално на a (Jω ← (I − a aᵀ)·Jω)
          const R = fk(q).R, a = [R[2], R[5], R[8]];
          const Jw = [J[3], J[4], J[5]].map(r => r.slice());
          for (let c = 0; c < n; c++) { const d = a[0]*Jw[0][c] + a[1]*Jw[1][c] + a[2]*Jw[2][c]; for (let r = 0; r < 3; r++) J[3+r][c] = Jw[r][c] - a[r]*d; }
        }
        for (let r = 3; r < 6; r++) J[r] = J[r].map(x => x*ORI_W);
      }
      const dq = dampedLeastSquares(J, e.vec, lambda); if (!dq) break;
      const qn = clampQ(q.map((x, i) => x + Math.max(-0.35, Math.min(0.35, dq[i]))));
      const en = poseError(qn, target, positionOnly);
      if (cost(en) < cost(e) - 1e-12) { stall = cost(e) - cost(en) < 1e-7 ? stall + 1 : 0; q = qn; e = en; lambda = Math.max(1e-3, lambda*0.5); }
      else { lambda = Math.min(1e3, lambda*3); stall++; }
      if (stall > 25) break;
    }
    return { q, errPos: e.pos, errAng: e.ang, errTwist: e.twist, iterations: it, success: e.pos <= tolPos && (positionOnly || e.ang <= tolAng) };
  }
  /** Ознаки на конфигурацијата (гранка на решението). */
  const labelsOf = (q) => [
    q[1] >= 0 ? 'рамо напред' : 'рамо назад',
    q[2] >= 0 ? 'лакот +' : 'лакот −',
    ...(n >= 5 ? [q[4] >= 0 ? 'зглоб +' : 'зглоб −'] : []),
  ];
  const dist = (a, b) => Math.hypot(...a.map((x, i) => wrapPi(x - b[i])));
  const maxReach = (() => { let s = 0; for (let i = 2; i < n; i++) s += Math.hypot(...joints[i].origin); return s + Math.hypot(...tcp); })();
  const shoulderPos = () => joints.slice(0, Math.min(2, n)).reduce((o, j) => v3.add(o, j.origin), [0, 0, 0]);

  /**
   * Решение за една почетна точка (seed). За целосна поза кај 5-DOF рака:
   * 1) тежински LM за позиција+ориентација (најблиска изводлива ориентација),
   * 2) доправка „само позиција“ од тоа решение → позицијата е точна, ориентацијата најблиска можна.
   */
  function solveFrom(target, seed, positionOnly, iterations = 150) {
    let r = ikNumeric(target, seed, { positionOnly, iterations });
    r.valid = isValid(r.q); if (!r.valid) r.success = false;
    if (!positionOnly && !r.success) {
      const r2 = ikNumeric(target, r.q, { positionOnly: true, iterations: 60 });
      const e = poseError(r2.q, target);
      const v2 = isValid(r2.q);
      if (v2 && (r2.errPos < r.errPos || !r.valid)) r = { ...r2, errAng: e.ang, errTwist: e.twist, success: false, positionReached: r2.success, valid: true };
      else r.positionReached = r.errPos <= tolPos;
    } else r.positionReached = r.errPos <= tolPos && r.valid;
    return r;
  }
  /** Почетни точки: тековна конфигурација + мрежа од гранки (рамо/лакот/зглоб) насочени кон целта. */
  function seedsFor(target, q0) {
    const az = Math.atan2(target.position[1], target.position[0]);
    const out = [q0.slice()];
    for (const a1 of [az, q0[0], az + Math.PI, az - Math.PI])
      for (const [a2, a3] of [[0.5, 0.9], [-0.3, 1.2], [0.9, -0.6], [0.2, -1.2], [1.2, 0.4], [-0.8, 1.4], [0.6, 0.3]])
        for (const a5 of (n >= 5 ? [0.9, -0.9] : [0])) {
          const s = new Array(n).fill(0); s[0] = a1; if (n > 1) s[1] = a2; if (n > 2) s[2] = a3; if (n > 4) s[4] = a5;
          out.push(clampQ(s.map(wrapPi)));
        }
    return out;
  }
  /**
   * Целосна IK: враќа { solutions[], reachable, reason, best } — сите различни конфигурации
   * (рамо напред/назад, лакот +/−, зглоб +/−) што ја достигнуваат целта во границите на зглобовите.
   */
  function solveIK(target, currentQ, { positionOnly = false } = {}) {
    const sols = []; let best = null;
    let rs = 987654321; const rnd = () => (rs = (rs * 1664525 + 1013904223) % 4294967296) / 4294967296;
    const randomSeeds = Array.from({ length: 60 }, () => joints.map((_, i) => lim(i)[0] + rnd() * (lim(i)[1] - lim(i)[0])));
    const grid = seedsFor(target, currentQ);
    for (const [k, s] of [...grid, ...randomSeeds].entries()) {
      if (k >= grid.length && sols.length) break;      // случајни почетни точки само ако мрежата не најде ништо
      const r = solveFrom(target, s, positionOnly);
      const score = r.errPos + (positionOnly ? 0 : r.errAng * ORI_W) + (r.valid ? 0 : 1e6);
      if (!best || score < best.score) best = { ...r, score };
      if (r.success && !sols.some(o => Math.max(...o.q.map((x, i) => Math.abs(wrapPi(x - r.q[i])))) < 2*DEG))
        sols.push({ q: r.q, withinLimits: true, violated: [], labels: labelsOf(r.q), errPos: r.errPos, errAng: r.errAng, errTwist: r.errTwist ?? 0,
          method: positionOnly ? 'нумеричка LM/DLS (позиција)' : approachOnly ? 'нумеричка LM/DLS (позиција + насока на прстите)' : 'нумеричка LM/DLS (позиција + ориентација)' });
    }
    sols.sort((a, b) => dist(a.q, currentQ) - dist(b.q, currentQ));
    if (positionOnly) {                                // редундантно (5 зглоба, 3 услови) → по едно решение за секоја гранка
      const seen = new Set();
      const kept = []; for (const s of sols) { const k = s.labels.join('|'); if (!seen.has(k)) { seen.add(k); kept.push(s); } }
      sols.length = 0; sols.push(...kept);
    }
    let reason = null;
    if (!sols.length) reason = reasonFor(target, best, positionOnly);
    return { solutions: sols, reachable: sols.length > 0, reason, best: sols.length ? null : { q: best.q, errPos: best.errPos, errAng: best.errAng, errTwist: best.errTwist ?? 0, method: 'најблиска приближна' }, info: { maxReach, approachOnly } };
  }
  function reasonFor(target, best, positionOnly) {
    const sh = shoulderPos(), d = Math.hypot(...v3.sub(target.position, sh));
    if (best && best.positionReached && !positionOnly)
      return approachOnly ? 'Позицијата е достижна, но не и со бараната насока на прстите (во границите од ±90° на серво моторите). Прикажана е најблиската можна насока.'
        : 'Позицијата е достижна, но не и со бараната ориентација (прикажана е најблиската можна).';
    if (d > maxReach) return `Целта е на ${d.toFixed(0)} mm од рамото, а максималниот досег е ≈ ${maxReach.toFixed(0)} mm.`;
    if (target.position[2] < 0) return 'Целта е под подот (Z < 0).';
    if (best && !best.valid) return 'За да ја стигне целта, раката би влегла под подот или во основата — движењето е запрено.';
    return 'Целта не е достижна во границите на зглобовите (±90° за серво моторите).';
  }

  /**
   * Брза IK за „живо“ влечење (се повикува десетици пати во секунда): топол старт од тековните агли,
   * а ако не успее — неколку почетни точки. Враќа { q, reachable, errPos, errAng, method, reason }.
   */
  function solveLive(target, q0, { positionOnly = false } = {}) {
    let r = solveFrom(target, q0, positionOnly, 80), method = 'нумеричка LM/DLS (топол старт)';
    if (!r.success) {
      for (const s of seedsFor(target, q0).slice(1, 24)) {
        const t = solveFrom(target, s, positionOnly, 60);
        const sc = (x) => x.errPos + x.errAng*ORI_W + (x.valid ? 0 : 1e6);
        const better = (t.success && !r.success) || (t.success === r.success && sc(t) < sc(r));
        if (better) { r = t; method = 'нумеричка LM/DLS (повеќе почетни точки)'; }
        if (r.success) break;
      }
    }
    return { q: r.q, reachable: r.success, errPos: r.errPos, errAng: positionOnly ? 0 : r.errAng, errTwist: positionOnly ? 0 : (r.errTwist ?? 0), method,
      reason: r.success ? null : reasonFor(target, r, positionOnly) };
  }

  /* ---------------------------------------------------------- РАБОТЕН ПРОСТОР */
  /** Семплира достижни позиции на TCP. Враќа точки + радијален профил (rmin/rmax по висина z). */
  function sampleWorkspace(count = 20000, binSize = 10, rand = Math.random) {
    const pts = new Float32Array(count*3), bins = new Map(); let k = 0;
    for (let tries = 0; k < count && tries < count*20; tries++) {
      const q = joints.map((_, i) => lim(i)[0] + rand()*(lim(i)[1]-lim(i)[0]));
      const p = fkChain(q).position;
      if (p[2] < 0 || !isValid(q)) continue;       // под подот или во основата → не е дел од работниот простор
      pts[k*3] = p[0]; pts[k*3+1] = p[1]; pts[k*3+2] = p[2]; k++;
      const key = Math.round(p[2]/binSize), r = Math.hypot(p[0], p[1]), b = bins.get(key) || { z: key*binSize, rmin: Infinity, rmax: 0, n: 0 };
      b.rmin = Math.min(b.rmin, r); b.rmax = Math.max(b.rmax, r); b.n++; bins.set(key, b);
    }
    const profile = [...bins.values()].filter(b => b.n >= 8).sort((a, b) => a.z - b.z);
    return { points: pts.subarray(0, k*3), profile, binSize };
  }
  function inWorkspace(profile, p, binSize = 10) {
    const b = profile.find(x => Math.abs(x.z - p[2]) <= binSize/2 + 1e-9); if (!b) return false;
    const r = Math.hypot(p[0], p[1]); return r <= b.rmax + 2 && r >= Math.max(0, b.rmin - 2);
  }

  return { n, joints, tcp, dh, dhBase: DH.base, dhTool: DH.tool, fk, fkDH, fkChain, jacobian, taskJacobian, singularity, wristCenter,
    ikNumeric, solveIK, solveLive, approachOnly, checkCollision, isValid, sampleWorkspace, inWorkspace, poseError, limits: lim, labelsOf, maxReach };
}

/* ------------------------------------------------------------------ ЛИНЕАРНА АЛГЕБРА */
export function solveLinear(A, b) {
  const n = b.length, M = A.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c; for (let r = c+1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-14) return null;
    [M[c], M[p]] = [M[p], M[c]];
    const d = M[c][c]; for (let k = c; k <= n; k++) M[c][k] /= d;
    for (let r = 0; r < n; r++) if (r !== c) { const f = M[r][c]; for (let k = c; k <= n; k++) M[r][k] -= f*M[c][k]; }
  }
  return M.map(r => r[n]);
}
export function determinant(A) {
  const M = A.map(r => r.slice()); let det = 1;
  for (let c = 0; c < M.length; c++) {
    let p = c; for (let r = c+1; r < M.length; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-14) return 0;
    if (p !== c) { [M[c], M[p]] = [M[p], M[c]]; det = -det; }
    det *= M[c][c];
    for (let r = c+1; r < M.length; r++) { const f = M[r][c]/M[c][c]; for (let k = c; k < M.length; k++) M[r][k] -= f*M[c][k]; }
  }
  return det;
}
/** Δq = Jᵀ (J Jᵀ + λ²I)⁻¹ e  (Damped Least Squares). */
export function dampedLeastSquares(J, e, lambda = 0.1) {
  const m = J.length, n = J[0].length;
  const A = Array.from({ length: m }, (_, i) => Array.from({ length: m }, (_, j) => { let s = 0; for (let k = 0; k < n; k++) s += J[i][k]*J[j][k]; return s + (i === j ? lambda*lambda : 0); }));
  const y = solveLinear(A, e); if (!y) return null;
  return Array.from({ length: n }, (_, k) => { let s = 0; for (let i = 0; i < m; i++) s += J[i][k]*y[i]; return s; });
}
/** Сингуларни вредности преку Јакоби-ев метод врз симетричната JᵀJ. */
export function singularValues(J) {
  const n = J[0].length;
  const A = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => { let s = 0; for (let k = 0; k < J.length; k++) s += J[k][i]*J[k][j]; return s; }));
  for (let it = 0; it < 60*n*n; it++) {
    let p = 0, q = 1, big = 0;
    for (let i = 0; i < n; i++) for (let j = i+1; j < n; j++) if (Math.abs(A[i][j]) > big) { big = Math.abs(A[i][j]); p = i; q = j; }
    if (big < 1e-12) break;
    const th = 0.5*Math.atan2(2*A[p][q], A[q][q]-A[p][p]), c = Math.cos(th), s = Math.sin(th);
    for (let k = 0; k < n; k++) { const kp = A[k][p], kq = A[k][q]; A[k][p] = c*kp - s*kq; A[k][q] = s*kp + c*kq; }
    for (let k = 0; k < n; k++) { const pk = A[p][k], qk = A[q][k]; A[p][k] = c*pk - s*qk; A[q][k] = s*pk + c*qk; }
  }
  const vals = A.map((r, i) => Math.sqrt(Math.max(0, r[i]))).sort((a, b) => a - b);
  const min = vals[0], max = vals[vals.length-1];
  return { values: vals, min, max, cond: min > 1e-9 ? max/min : Infinity };
}
