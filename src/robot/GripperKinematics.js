/**
 * GripperKinematics.js — кинематика на паралелниот грипер (чист JS, без Three.js → се тестира и во Node).
 *
 * Механизам (сите мерки се од STL деловите, во рамката на gripper_base.stl, mm):
 *   • SG90 го врти ДЕСНИОТ запченик; ЛЕВИОТ запченик е на осовина и се врти спротивно (24 заби, 1:1).
 *   • Секој запченик има рачка (должина ≈31.1 mm) → задниот отвор на прстот (A).
 *   • Спојка (gripper_link, 31 mm) од осовината P на основата → предниот отвор на прстот (B).
 *   • G–A–B–P е (речиси) паралелограм → прстот се поместува паралелно, без да се врти.
 * Отворање 0–100 % → агол на рачката од closedArmAngle до openArmAngle.
 */
const D2R = Math.PI / 180;

export function armAngle(g, pct) {
  const t = Math.max(0, Math.min(100, Number(pct) || 0)) / 100;
  return (g.closedArmAngle + (g.openArmAngle - g.closedArmAngle) * t) * D2R;
}
/** Агол β на рачката во самата STL датотека на запченикот (од центарот до отворот на рачката). */
export const armBeta = (g) => Math.atan2(g.gearArmHoleLocal[1] - g.gearCenterLocal[1], g.gearArmHoleLocal[0] - g.gearCenterLocal[0]);

/** Пресек на две кружници (центар c, радиус r); се враќа точката поблиску до ref. */
export function circleIntersect(c1, r1, c2, r2, ref) {
  const dx = c2[0] - c1[0], dy = c2[1] - c1[1], d = Math.hypot(dx, dy);
  const a = (r1 * r1 - r2 * r2 + d * d) / (2 * d), h = Math.sqrt(Math.max(0, r1 * r1 - a * a));
  const mx = c1[0] + a * dx / d, my = c1[1] + a * dy / d, px = -dy / d, py = dx / d;
  const s1 = [mx + h * px, my + h * py], s2 = [mx - h * px, my - h * py];
  return Math.hypot(s1[0] - ref[0], s1[1] - ref[1]) <= Math.hypot(s2[0] - ref[0], s2[1] - ref[1]) ? s1 : s2;
}

/** Една страна на механизмот: A = крај на рачката, B = преден отвор на прстот, P = осовина на спојката, psi = агол на прстот. */
export function linkage(g, theta, left) {
  const G = left ? g.gearLeftPivot : g.gearRightPivot, P = left ? g.linkPivotLeft : g.linkPivotRight;
  const gc = g.gearCenterLocal, ah = g.gearArmHoleLocal, L = Math.hypot(ah[0] - gc[0], ah[1] - gc[1]);
  const ang = left ? theta : Math.PI - theta;                      // десната страна е огледална
  const A = [G[0] + L * Math.cos(ang), G[1] + L * Math.sin(ang)];
  const fAB = Math.hypot(g.fingerHoleFront[0] - g.fingerHoleRear[0], g.fingerHoleFront[1] - g.fingerHoleRear[1]);
  const B = circleIntersect(A, fAB, P, g.linkLength, [A[0] + P[0] - G[0], A[1] + P[1] - G[1]]);
  return { A, B, P, psi: Math.atan2(B[1] - A[1], B[0] - A[0]) };
}

/** Точка на внатрешната (запчеста) страна на челуста, во XY на gripper_base. */
export function jawPoint(g, pct, left) {
  const s = linkage(g, armAngle(g, pct), left), j = g.jawPointLocal, f = g.fingerHoleRear;
  const lx = j[0] - f[0], ly = (left ? 1 : -1) * (j[1] - f[1]), c = Math.cos(s.psi), sn = Math.sin(s.psi);
  return [s.A[0] + c * lx - sn * ly, s.A[1] + sn * lx + c * ly];
}
/** Растојание меѓу челустите (mm). */
export function gripperWidth(g, pct) {
  const a = jawPoint(g, pct, true), b = jawPoint(g, pct, false);
  return Math.max(0, b[0] - a[0]);
}
