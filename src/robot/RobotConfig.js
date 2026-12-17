import config from './robot-config.json';
import { createModel } from '../kinematics/Math3D.js';

/** Активна конфигурација (може да се замени со вчитан JSON преку applyConfig). */
export const CONFIG = structuredClone(config);
export let model = createModel(CONFIG);

/**
 * Заменува конфигурација (JSON датотека од корисникот) и го прави кинематичкиот модел одново.
 * Дозволено е да се сменат само дел од полињата (на пр. само "joints" за други граници) — останатото се задржува.
 * DH параметрите НЕ се внесуваат рачно: се изведуваат автоматски од "joints" + "tcp" (deriveDH во Math3D.js).
 */
export function applyConfig(next) {
  if (next.joints !== undefined) {
    if (!Array.isArray(next.joints) || next.joints.length < 1) throw new Error('"joints" мора да е низа со барем еден зглоб.');
    next.joints.forEach((j, i) => {
      if (!['x', 'y', 'z'].includes(j.axis) || !(j.min < j.max) || !Array.isArray(j.origin) || j.origin.length !== 3)
        throw new Error(`Зглоб ${i + 1}: невалидни axis/min/max/origin.`);
    });
  }
  if (next.parts !== undefined && !Array.isArray(next.parts)) throw new Error('"parts" мора да е низа.');
  const merged = { ...CONFIG, ...next };
  const m = createModel(merged);                 // прво провери — ако падне, старата конфигурација останува
  Object.keys(CONFIG).forEach(k => delete CONFIG[k]);
  Object.assign(CONFIG, merged);
  model = m;
  return model;
}
