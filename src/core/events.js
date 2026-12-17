/** Мала event-bus архитектура: UI, 3D сцената и API комуницираат преку настани (без директни зависности). */
export class EventBus {
  constructor() { this.h = new Map(); }
  on(type, fn) { (this.h.get(type) || this.h.set(type, []).get(type)).push(fn); return () => this.off(type, fn); }
  off(type, fn) { this.h.set(type, (this.h.get(type) || []).filter(f => f !== fn)); }
  emit(type, payload) { (this.h.get(type) || []).forEach(fn => fn(payload)); }
}
export const bus = new EventBus();
