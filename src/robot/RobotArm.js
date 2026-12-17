import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { CONFIG } from './RobotConfig.js';
import * as GK from './GripperKinematics.js';

/**
 * RobotArm — 3D претстава на роботот во Three.js, составена ИСКЛУЧИВО од STL деловите во public/models.
 *
 * Хиерархија (секој зглоб го носи сè што е по него):
 *   root (link 0)  base_link.stl                         — фиксна основа (серво MG996R за J1)
 *    └ Joint_1 (Z)  base_link_upper.stl                  — ротирачка плоча + куќиште на рамото
 *       └ Joint_2 (Y)  arm_link_1.stl                    — надлактица (носи серво за лактот)
 *          └ Joint_3 (Y)  arm_link_2.stl                 — подлактица (носи SG90 за ротација)
 *             └ Joint_4 (Z)  arm_link_3.stl              — зглоб (носи SG90 за навалување)
 *                └ Joint_5 (Y)  Gripper (gripper_base.stl)
 *                     ├ gripper_gear_right.stl  (на вратилото на SG90)  ┐ запченици 1:1
 *                     ├ gripper_gear_left.stl   (+ gripper_sleeve.stl)  ┘
 *                     ├ gripper_part_left/right.stl  — прсти
 *                     ├ gripper_link.stl ×2          — спојки од осовините на плочата до прстите (паралелограм)
 *                     └ gripper_sleeve.stl ×3        — дистанцери
 *
 * Положбата на секој дел е во robot-config.json: "link" (0 = основа, 1..5 = зглоб), "position" (mm) и
 * "quaternion" [x,y,z,w] во рамката на тој зглоб. Вредностите се добиени со мерење на STL геометријата
 * (центри на дупките за серво-рогчињата, лежиштата и осовините) — види CALIBRATION-GUIDE-MK.md.
 * Нема примитивни (замена) облици: секој видлив дел на роботот е STL.
 */
export class RobotArm {
  constructor(scene) {
    this.scene = scene;
    this.loader = new STLLoader();
    this.root = new THREE.Group(); this.root.name = 'RobotArmRoot';
    scene.add(this.root);
    this.jointGroups = []; this.axes = []; this.meshes = {};
    this.tcp = new THREE.Group(); this.tcp.name = 'TCP';
    this.geometries = {}; this.ready = false;
    this.grip = 0;                                  // отворање на грипер, 0–100 %
    this.q = [];
  }

  /** Сите различни STL датотеки од конфигурацијата. */
  files() { return [...new Set(CONFIG.parts.map(p => p.file))]; }

  /** Вчитува STL од public/models (или од ArrayBuffer на корисник: replacePart). */
  async load(onProgress) {
    const files = this.files(); let done = 0;
    await Promise.all(files.map(async (file) => {
      const g = await this.loader.loadAsync(`models/${file}`);
      g.computeBoundingBox(); g.computeBoundingSphere();
      this.geometries[file] = g;
      onProgress?.(++done, files.length);
    }));
    this.build();
    this.ready = true;
    return this;
  }

  mat(o) {
    return new THREE.MeshStandardMaterial({ color: o.color ?? '#aaaaaa', metalness: o.metalness ?? 0.25, roughness: o.roughness ?? 0.55, side: THREE.DoubleSide });
  }
  mesh(part, name = part.file) {
    const m = new THREE.Mesh(this.geometries[part.file], this.mat(part));
    m.name = name; m.castShadow = m.receiveShadow = true;
    return m;
  }
  /** Поставување на STL меш во рамката на зглобот: position (mm) + quaternion [x,y,z,w]. */
  static place(obj, part) {
    if (part.position) obj.position.set(...part.position);
    if (part.quaternion) obj.quaternion.set(...part.quaternion);
    else if (part.rotation) obj.rotation.set(...part.rotation.map(d => d * Math.PI / 180));
  }

  /* ---------------------------------------------------------------- градење на сцената */
  build() {
    this.root.clear(); this.tcp.clear(); this.jointGroups = []; this.axes = []; this.meshes = {};
    let parent = this.root;
    CONFIG.joints.forEach((j, i) => {
      const g = new THREE.Group(); g.name = `Joint_${i + 1}`;
      g.position.set(...j.origin); parent.add(g);
      const ax = new THREE.AxesHelper(45); ax.name = `Axes_${i + 1}`;      // координатен систем на зглобот
      ax.material.depthTest = false; ax.renderOrder = 10;
      g.add(ax); this.axes.push(ax); this.jointGroups.push(g); parent = g;
    });
    const host = (link) => link === 0 ? this.root : this.jointGroups[link - 1];

    const gc = CONFIG.gripper ?? {};
    this.gripperGroup = null; this.gripperParts = {}; this.gp = null;
    for (const part of CONFIG.parts) {
      if (!this.geometries[part.file]) continue;
      if (part.group === 'gripper') { this.gripperParts[part.role] = part; continue; }
      const m = this.mesh(part); RobotArm.place(m, part);
      host(part.link).add(m); this.meshes[part.file] = m;
      if (part.file === gc.frame) this.gripperGroup = m;     // рамка на грипер = gripper_base.stl
    }
    if (this.gripperGroup) this.buildGripper();

    this.tcp.position.set(...CONFIG.tcp);               // крајна точка (TCP) во рамката на последниот зглоб
    this.jointGroups[this.jointGroups.length - 1].add(this.tcp);
    const tcpAxes = new THREE.AxesHelper(32); tcpAxes.name = 'TCP_Axes'; tcpAxes.material.depthTest = false; tcpAxes.renderOrder = 10;
    this.tcp.add(tcpAxes); this.axes.push(tcpAxes);
    this.setAngles(this.q.length === CONFIG.joints.length ? this.q : CONFIG.joints.map(() => 0)); this.setGripper(this.grip);
  }

  /** Подвижни делови на грипер: секој е во група „pivot“ (осовина) што се врти околу Z на gripper_base. */
  buildGripper() {
    const P = this.gripperParts, G = this.gripperGroup;
    const pivot = (part, name, localPivot, flip = null) => {
      const grp = new THREE.Group(); grp.name = name + '_pivot';
      const m = this.mesh(part, name);
      if (flip) m.quaternion.setFromEuler(new THREE.Euler(...flip));
      const lp = new THREE.Vector3(...localPivot).applyQuaternion(m.quaternion);
      m.position.copy(lp).negate(); grp.add(m); G.add(grp); this.meshes[name] = m; return grp;
    };
    const gc = CONFIG.gripper, gcL = [...gc.gearCenterLocal, 0], fA = [...gc.fingerHoleRear, 0], h0 = [...gc.linkHoles[0], 0];
    this.gp = {
      gearL: P.gearLeft && pivot(P.gearLeft, 'gripper_gear_left', gcL),
      gearR: P.gearRight && pivot(P.gearRight, 'gripper_gear_right', gcL, [0, Math.PI, 0]),      // превртен: рогчето на SG90 влегува во џебот
      fingerL: P.fingerLeft && pivot(P.fingerLeft, 'gripper_part_left', fA),
      fingerR: P.fingerRight && pivot(P.fingerRight, 'gripper_part_right', fA, [Math.PI, 0, 0]),  // огледален прст
      links: P.links ? ['L', 'R'].map(k => pivot(P.links, 'gripper_link_' + k, h0)) : [],
      sleeves: P.sleeves ? ['g', 'L', 'R'].map(k => pivot(P.sleeves, 'gripper_sleeve_' + k, [0, 0, 0])) : [],
    };
    const z = gc.z;
    if (this.gp.sleeves.length) {
      this.gp.sleeves[0].position.set(...gc.gearLeftPivot, z.sleeve);
      this.gp.sleeves[1].position.set(...gc.linkPivotLeft, z.sleeve);
      this.gp.sleeves[2].position.set(...gc.linkPivotRight, z.sleeve);
    }
  }

  /* ---------------------------------------------------------------- кинематика на грипер (GripperKinematics.js) */
  setGripper(pct) {
    this.grip = Math.max(0, Math.min(100, Number(pct) || 0));
    if (!this.gp) return;
    const g = CONFIG.gripper, z = g.z, th = GK.armAngle(g, this.grip), beta = GK.armBeta(g);
    const L = GK.linkage(g, th, true), R = GK.linkage(g, th, false);
    if (this.gp.gearL) { this.gp.gearL.position.set(...g.gearLeftPivot, z.gearLeft); this.gp.gearL.rotation.z = th - beta; }
    if (this.gp.gearR) { this.gp.gearR.position.set(...g.gearRightPivot, z.gearRightTop); this.gp.gearR.rotation.z = -th + beta; }
    if (this.gp.fingerL) { this.gp.fingerL.position.set(...L.A, z.finger); this.gp.fingerL.rotation.z = L.psi; }
    if (this.gp.fingerR) { this.gp.fingerR.position.set(...R.A, z.fingerRight); this.gp.fingerR.rotation.z = R.psi; }
    const links = this.gp.links;
    if (links.length) [[L, z.linkBottom], [R, z.linkBottom]].forEach(([s, zz], i) => {
      links[i].position.set(...s.P, zz); links[i].rotation.z = Math.atan2(s.B[1] - s.P[1], s.B[0] - s.P[0]);
    });
    if (this.gripperGroup) this.gripperGroup.userData.width = this.gripperWidth();
  }
  /** Растојание меѓу челустите (mm) за дадено отворање. */
  gripperWidth(pct = this.grip) { return CONFIG.gripper?.gearLeftPivot ? GK.gripperWidth(CONFIG.gripper, pct) : 0; }

  /** Замени еден STL дел со датотека што ја избрал корисникот. */
  async replacePart(file, arrayBuffer) {
    const g = this.loader.parse(arrayBuffer); g.computeBoundingBox(); g.computeBoundingSphere();
    this.geometries[file] = g; this.build();
  }

  setAngles(q) {
    this.q = q.slice();
    if (this.jointGroups.length !== CONFIG.joints.length) return;   // моделот уште не е вчитан
    CONFIG.joints.forEach((j, i) => { const g = this.jointGroups[i]; g.rotation.set(0, 0, 0); g.rotation[j.axis] = q[i] || 0; });
    this.root.updateMatrixWorld(true);
  }
  setAxesVisible(v) { this.axes.forEach(a => { a.visible = v; }); }
  getTCPWorld() { this.root.updateMatrixWorld(true); return this.tcp.getWorldPosition(new THREE.Vector3()); }
}
