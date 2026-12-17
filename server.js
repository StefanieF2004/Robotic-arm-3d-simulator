/**
 * server.js — REST API + WebSocket за надворешна контрола на симулаторот.
 *
 * REST (http://localhost:3001):
 *   GET  /api/health | /api/config | /api/state | /api/command
 *   POST /api/joints   {angles:[q1..q5 во °], gripper?:0-100}   → симулаторот го движи роботот
 *                      (може и 6 вредности: шестата = отворање на грипер во %)
 *   POST /api/fk       {angles:[q1..q5 во °]}                   → позиција/ориентација на TCP
 *   POST /api/ik       {position:[x,y,z], rpy:[r,p,y во °], positionOnly?, apply?:true}  → сите IK решенија
 * WebSocket (ws://localhost:3001/ws):
 *   клиент → сервер: {type:'joints',angles:[…]} | {type:'target',position:[…],rpy:[…]} | {type:'gripper',value}
 *   симулатор → сите: {type:'state', angles, position, orientation, gripperOpening}
 */
import express from 'express';
import cors from 'cors';
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createModel, DEG, RAD, rpyToMatrix } from './src/kinematics/Math3D.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const robotConfig = JSON.parse(fs.readFileSync(path.join(__dirname, 'src/robot/robot-config.json'), 'utf8'));
const model = createModel(robotConfig);                         // истото кинематичко јадро како во прелистувачот
const PORT = Number(process.env.API_PORT || 3001);

const app = express();
app.use(cors());
app.use(express.json({ limit: '1mb' }));

const N = robotConfig.joints.length;                           // реален модел: 5 зглоба (+ грипер)
let command = { angles: new Array(N).fill(0), gripper: null, updatedAt: 0 };
let robotState = { angles: new Array(N).fill(0), gripperOpening: 0, position: [0, 0, 0], orientation: [0, 0, 0], updatedAt: Date.now() };

/** N агли (°), или N+1 каде последната вредност е отворањето на грипер (%). */
const validAngles = (a) => Array.isArray(a) && (a.length === N || a.length === N + 1) && a.every(v => Number.isFinite(Number(v)));
const clampDeg = (a) => a.slice(0, N).map((v, i) => Math.min(robotConfig.joints[i].max, Math.max(robotConfig.joints[i].min, Number(v))));
const gripperOf = (body) => body.gripper ?? (body.angles?.length === N + 1 ? Math.max(0, Math.min(100, Number(body.angles[N]))) : null);

/* --- WebSocket (опционално: работи ако е инсталиран пакетот "ws") --- */
let wss = null;
function broadcast(msg, except = null) {
  if (!wss) return;
  const text = JSON.stringify(msg);
  wss.clients.forEach(c => { if (c !== except && c.readyState === 1) c.send(text); });
}
function pushCommand(angles, gripper = null) {
  command = { angles, gripper, updatedAt: Date.now() };
  broadcast({ type: 'joints', angles });
  if (gripper != null) broadcast({ type: 'gripper', value: gripper });
}

app.get('/api/health', (_req, res) => res.json({ status: 'ok', service: 'OmArm Robot Arm API (5 зглоба + грипер)', websocket: !!wss, timestamp: Date.now() }));
app.get('/api/config', (_req, res) => res.json(robotConfig));
app.get('/api/state', (_req, res) => res.json(robotState));
app.post('/api/state', (req, res) => {
  const b = req.body || {};
  if (b.angles && !validAngles(b.angles)) return res.status(400).json({ error: `angles мора да содржи ${N} (или ${N + 1} со грипер) нумерички вредности.` });
  robotState = { ...robotState, ...b, updatedAt: Date.now() };
  res.json({ ok: true });
});
app.get('/api/command', (_req, res) => res.json(command));

app.post('/api/joints', (req, res) => {
  if (!validAngles(req.body?.angles)) return res.status(400).json({ error: `Испрати JSON со angles низа од ${N} броеви во степени (+ опционално gripper 0–100).` });
  const a = clampDeg(req.body.angles), chk = model.checkCollision(a.map(v => v * DEG));
  if (!chk.ok) return res.status(422).json({ error: `Позата е надвор од работниот простор: ${chk.reason}. Командата е одбиена.`, minZ: chk.minZ });
  pushCommand(a, gripperOf(req.body));
  res.json({ ok: true, command });
});

app.post('/api/fk', (req, res) => {
  if (!validAngles(req.body?.angles)) return res.status(400).json({ error: `Потребни се ${N} агли (°).` });
  const fk = model.fk(clampDeg(req.body.angles).map(a => a * DEG));
  const chk = model.checkCollision(clampDeg(req.body.angles).map(a => a * DEG));
  res.json({ position: fk.position, rpy: fk.rpy.map(a => a * RAD), matrix: fk.matrix, inWorkspace: chk.ok, collision: chk.reason });
});

app.post('/api/ik', (req, res) => {
  const { position, rpy = [0, 0, 0], positionOnly = false, apply = false } = req.body || {};
  if (!Array.isArray(position) || position.length !== 3 || ![...position, ...rpy].every(v => Number.isFinite(Number(v))))
    return res.status(400).json({ error: 'Потребно е position:[x,y,z] (mm) и опционално rpy:[roll,pitch,yaw] (°).' });
  const target = { position: position.map(Number), R: rpyToMatrix(...rpy.map(v => Number(v) * DEG)) };
  const current = (robotState.angles?.length === N ? robotState.angles : (robotConfig.home ?? new Array(N).fill(0))).map(a => a * DEG);
  const r = model.solveIK(target, current, { positionOnly });
  const solutions = r.solutions.map(s => ({ angles: s.q.map(a => a * RAD), labels: s.labels, errorMm: s.errPos, method: s.method }));
  if (apply && solutions.length) pushCommand(clampDeg(solutions[0].angles));
  res.json({ reachable: r.reachable, reason: r.reason, solutions, note: r.info?.approachOnly ? 'Со 5 зглоба се постигнуваат позицијата и насоката на прстите (оска z на алатката).' : undefined,
    closest: r.best ? { angles: r.best.q.map(a => a * RAD), errorMm: r.best.errPos, errorDeg: r.best.errAng * RAD } : null });
});

app.use(express.static(path.join(__dirname, 'dist')));

const server = http.createServer(app);
try {
  const { WebSocketServer } = await import('ws');
  wss = new WebSocketServer({ server, path: '/ws' });
  wss.on('connection', (socket) => {
    socket.send(JSON.stringify({ type: 'state', ...robotState }));
    socket.on('message', (raw) => {
      let msg; try { msg = JSON.parse(raw.toString()); } catch { return; }
      if (msg.type === 'state') { robotState = { ...robotState, ...msg, updatedAt: Date.now() }; delete robotState.type; broadcast(msg, socket); }
      else if (msg.type === 'joints' && validAngles(msg.angles)) pushCommand(clampDeg(msg.angles), gripperOf(msg));
      else if (msg.type === 'target' || msg.type === 'gripper') broadcast(msg, socket);
    });
  });
} catch { console.warn('Пакетот "ws" не е инсталиран — WebSocket е исклучен (REST работи). Изврши: npm install'); }

server.listen(PORT, () => console.log(`Robot Arm API: http://localhost:${PORT}  ${wss ? '(+ WebSocket /ws)' : ''}`));
