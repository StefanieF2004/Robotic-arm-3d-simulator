import sys, json; import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from assemble import parts, axes, T
from gripper import *
def quat(R):
    w = np.sqrt(max(0, 1 + R[0,0] + R[1,1] + R[2,2])) / 2
    x = np.sqrt(max(0, 1 + R[0,0] - R[1,1] - R[2,2])) / 2
    y = np.sqrt(max(0, 1 - R[0,0] + R[1,1] - R[2,2])) / 2
    z = np.sqrt(max(0, 1 - R[0,0] - R[1,1] + R[2,2])) / 2
    x = np.copysign(x, R[2,1] - R[1,2]); y = np.copysign(y, R[0,2] - R[2,0]); z = np.copysign(z, R[1,0] - R[0,1])
    q = np.array([x, y, z, w]); q /= np.linalg.norm(q)
    # verify
    X,Y,Z,W = q
    R2 = np.array([[1-2*(Y*Y+Z*Z), 2*(X*Y-Z*W), 2*(X*Z+Y*W)],[2*(X*Y+Z*W), 1-2*(X*X+Z*Z), 2*(Y*Z-X*W)],[2*(X*Z-Y*W), 2*(Y*Z+X*W), 1-2*(X*X+Y*Y)]])
    assert np.allclose(R, R2, atol=1e-9), (R, R2); return [round(float(v), 9) for v in q]
r = lambda v, n=3: [round(float(x), n) + 0.0 for x in v]
# joint frames (world, q=0, axes aligned with world)
def on(k, **fix):
    p, d = axes[k]; p = p.copy()
    for ax, val in fix.items():
        i = 'xyz'.index(ax); p = p + d * (val - p[i]) / d[i]
    return np.round(p, 4)
F = [np.zeros(3), on('J1'), on('J2', y=0), on('J3', y=0), None, None]
F[4] = on('J4', z=F[3][2]); F[5] = on('J5'); F[5][1] = F[4][1]
print('frames', F)
for k, (p, d) in axes.items():   # sanity: frame origin lies on joint axis
    i = int(k[1]); v = F[i] - p; assert np.linalg.norm(np.cross(v, d)) < 1e-3, (k, v, d)
Rz180 = np.diag([-1, -1, 1.])
parts['base_link'] = T(Rz180, np.zeros(3)) @ parts['base_link']   # кутијата за електроника позади (−X)
link_of = {'base_link': 0, 'base_link_upper': 1, 'arm_link_1': 2, 'arm_link_2': 3, 'arm_link_3': 4, 'gripper_base': 5}
style = {
 'base_link':       dict(color='#3d4a5f', metalness=0.25, roughness=0.65, label='Основа (фиксна, серво MG996R за J1)'),
 'base_link_upper': dict(color='#d94a2b', metalness=0.2, roughness=0.55, label='Ротирачка плоча + куќиште на рамото (серво MG996R за J2)'),
 'arm_link_1':      dict(color='#e0e4ea', metalness=0.15, roughness=0.6, label='Надлактица (серво MG996R за J3)'),
 'arm_link_2':      dict(color='#d94a2b', metalness=0.2, roughness=0.55, label='Подлактица (серво SG90 за J4)'),
 'arm_link_3':      dict(color='#e0e4ea', metalness=0.15, roughness=0.6, label='Зглоб (серво SG90 за J5)'),
 'gripper_base':    dict(color='#3d4a5f', metalness=0.25, roughness=0.6, label='Основа на грипер (серво SG90 за грипер)'),
}
out_parts = []
for name, link in link_of.items():
    M = parts[name].copy(); M[:3, 3] -= F[link]
    out_parts.append(dict(file=name + '.stl', link=link, position=r(M[:3, 3]), quaternion=quat(M[:3, :3]), **style[name]))
gp = [
 dict(file='gripper_gear_left.stl', role='gearLeft', color='#f1c40f', metalness=0.2, roughness=0.5, label='Лев запченик (пасивен)'),
 dict(file='gripper_gear_right.stl', role='gearRight', color='#f1c40f', metalness=0.2, roughness=0.5, label='Десен запченик (на вратилото на SG90)'),
 dict(file='gripper_part_left.stl', role='fingerLeft', color='#d94a2b', metalness=0.2, roughness=0.55, label='Лев прст'),
 dict(file='gripper_part_right.stl', role='fingerRight', color='#d94a2b', metalness=0.2, roughness=0.55, label='Десен прст'),
 dict(file='gripper_link.stl', role='links', color='#c9ced6', metalness=0.3, roughness=0.5, label='Спојки на прстите (4×)'),
 dict(file='gripper_sleeve.stl', role='sleeves', color='#9aa3b0', metalness=0.3, roughness=0.5, label='Дистанцери (3×)'),
]
for p in gp: p['link'] = 5; p['group'] = 'gripper'
cfg_old = {}
# ---- точки за проверка на судир (под + основа): опкружувачки точки на секој линк во неговата рамка
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'geo.py')).read())
from grip_pose import gripper_parts
def verts(name, Mw):
    v = load(M + name.split('#')[0] + '.stl')['v'].reshape(-1, 3).astype(float)
    return v @ Mw[:3, :3].T + Mw[:3, 3]
def support(P, k=96):
    rng = np.random.default_rng(7); D = rng.normal(size=(k, 3)); D /= np.linalg.norm(D, axis=1)[:, None]
    idx = np.unique(np.argmax(P @ D.T, axis=0)); return P[idx]
coll = {}
for name, link in link_of.items():
    if link < 2: continue
    P = verts(name, parts[name])
    if name == 'gripper_base':
        for th in (-108, -150):
            for k, Mw in gripper_parts(th).items(): P = np.vstack([P, verts(k, Mw)])
    coll[str(link)] = [r(p, 1) for p in support(P - F[link])]
Pb = verts('base_link', parts['base_link'])
base_keep = {'box': [r(Pb.min(0) - [3, 3, 0], 1), r(Pb.max(0) + [3, 3, 3], 1)], 'fromLink': 3}
cfg = {
 'robotName': 'OmArm — 5-DOF роботска рака + грипер (реален модел од STL)',
 'units': {'length': 'mm', 'angle': 'deg'},
 'jointCount': 5,
 'joints': [
  dict(name='Основа', role='J1 · ротација на основата (оска Z) · полн круг 360°', axis='z', min=-180, max=180, origin=r(F[1] - F[0]), color='#38a1ff'),
  dict(name='Рамо', role='J2 · навалување на надлактицата (оска Y) · MG996R', axis='y', min=-90, max=90, origin=r(F[2] - F[1]), color='#ff9d42'),
  dict(name='Лакот', role='J3 · свиткување на лактот (оска Y) · MG996R', axis='y', min=-90, max=90, origin=r(F[3] - F[2]), color='#50d890'),
  dict(name='Зглоб 1', role='J4 · ротација на подлактицата (roll, оска на раката) · SG90', axis='z', min=-90, max=90, origin=r(F[4] - F[3]), color='#b58cff'),
  dict(name='Зглоб 2', role='J5 · навалување на грипер (pitch, оска Y) · SG90', axis='y', min=-90, max=90, origin=r(F[5] - F[4]), color='#ffd166'),
 ],
 'tcp': [-15.0, -10.8, 102.0],
 'home': [0, 30, 60, 0, 60],
 'ik': cfg_old.get('ik', {'positionTolerance': 0.05, 'orientationTolerance': 0.0005}),
 'workspaceSliders': {'x': [-400, 400], 'y': [-400, 400], 'z': [0, 500]},
 'gripper': {
  'name': 'Зглоб 3 · Грипер', 'role': '6-ти актуатор · SG90 → запченици → паралелни прсти (0 % = затворен, 100 % = отворен)',
  'color': '#ff6f91',
  'frame': 'gripper_base.stl',
  'gearLeftPivot': r(G_L), 'gearRightPivot': r(G_R), 'linkPivotLeft': r(P_L), 'linkPivotRight': r(P_R),
  'gearCenterLocal': [-13.45, 2.84], 'gearArmHoleLocal': [17.49, -0.42],
  'fingerHoleRear': r(F_A, 2), 'fingerHoleFront': r(F_B, 2), 'linkHoles': [[-15.14, 0], [15.86, 0]],
  'linkLength': 31.0,
  'jawPointLocal': [52.0, -8.6],
  'closedArmAngle': -108, 'openArmAngle': -150,
  'z': {'plateTop': 3.0, 'sleeve': 3.0, 'gearLeft': 5.5, 'gearRightTop': 9.5, 'linkBottom': 5.5, 'finger': 9.5, 'fingerRight': 15.0},
  'tcpLocal': [-2.24, -76.1, 8.5]
 },
 'parts': out_parts + gp,
 'collision': {'floorZ': 0.0, 'baseKeepOut': base_keep, 'points': coll},
}
json.dump(cfg, open(sys.argv[1] if len(sys.argv) > 1 else 'robot-config.generated.json', 'w'), ensure_ascii=False, indent=2)
print(json.dumps(cfg['joints'], ensure_ascii=False)); print(out_parts)
