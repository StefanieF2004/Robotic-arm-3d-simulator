// Статичка проверка на проектот: npm run validate
import fs from 'node:fs'; import path from 'node:path'; import { fileURLToPath } from 'node:url';
const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const read = f => fs.readFileSync(path.join(root, f), 'utf8');
const cfg = JSON.parse(read('src/robot/robot-config.json')); const ok = [], bad = [];
const check = (c, m) => (c ? ok : bad).push(m);
check(cfg.joints?.length === 5, '5 зглоба во конфигурацијата (реален модел)'); check(!cfg.shapes, 'нема примитивни облици (само STL)'); check(Array.isArray(cfg.tcp), 'TCP офсет дефиниран'); check(!!cfg.gripper, 'грипер конфигурација');
cfg.joints.forEach((j, i) => check(['x','y','z'].includes(j.axis) && j.min < j.max && j.origin?.length === 3, `Зглоб ${i+1}: оска/граници/origin`));
cfg.parts.forEach(p => check(fs.existsSync(path.join(root, 'public/models', p.file)), `STL: ${p.file}`));
fs.readdirSync(path.join(root, 'public/models')).filter(f => f.endsWith('.stl')).forEach(f => check(cfg.parts.some(p => p.file === f), `STL се користи во сцената: ${f}`));
const html = read('index.html'), main = read('src/main.js'), math = read('src/kinematics/Math3D.js'), api = read('server.js');
['viewport','jointControls','gripperControls','ikPos','ikOri','modeFixed','modePos','showPoints','showWorkspace','solveBtn','resetIkBtn','ikSolutions','jacobian','dhTable','exportBtn','exportJsonBtn','speed','angleTable'].forEach(id => check(html.includes(`id="${id}"`), `UI: #${id}`));
['ikX','ikY','ikZ','ikRoll','ikPitch','ikYaw'].forEach(id => check(main.includes(`'${id}'`), `UI: лизгач #${id}`));
['solveIK','liveSolve','animateTo','togglePoints','toggleEnvelope','setGripper','exportJSON','connectWS'].forEach(f => check(main.includes(f), `main.js: ${f}`));
['dhMatrix','deriveDH','fkDH','fkChain','jacobian','taskJacobian','singularity','ikNumeric','solveIK','solveLive','sampleWorkspace','dampedLeastSquares'].forEach(f => check(math.includes(f), `Math3D.js: ${f}`));
['/api/health','/api/config','/api/state','/api/joints','/api/fk','/api/ik','/ws'].forEach(r => check(api.includes(r), `API: ${r}`));
console.log(`✓ ${ok.length} успешни проверки`); bad.forEach(b => console.error('✗', b)); if (bad.length) process.exitCode = 1;
