"""Assemble OmArm STL parts: computes world pose (at q=0) of each part + joint axes."""
import numpy as np, json, sys
np.set_printoptions(precision=3, suppress=True)
def R_cols(x, y, z):  # columns = images of local x,y,z axes
    R = np.array([x, y, z], float).T
    assert abs(np.linalg.det(R) - 1) < 1e-9, np.linalg.det(R); return R
def T(R, t): M = np.eye(4); M[:3, :3] = R; M[:3, 3] = t; return M
def place(R, local_pt, world_pt):  # translation so that R*local+t = world
    return T(R, np.array(world_pt, float) - R @ np.array(local_pt, float))
def ap(M, p): return M[:3, :3] @ np.array(p, float) + M[:3, 3]
X, Y, Z = np.eye(3)
s2 = np.sqrt(0.5)
parts = {}
# ---- base_link: y_b up, ears plane y=-30.5 on floor, yaw axis at (x=0, z=18.18)
Rb = R_cols(X, Z, -Y)
parts['base_link'] = place(Rb, [0, -30.5, 18.18], [0, 0, 0])
# ---- base_link_upper: disk normal n=(1,0,1)/√2 points DOWN (to the base); disk underside (bearing seat bottom) at y_b=20.5
GAP_DISK = 0.13
up_u = -np.array([1, 0, 1]) * s2
e1 = np.array([1, 0, -1]) * s2
# local axes images: need R with R@up_u = Z, R@Y = Y, R@e1 = -X
Ru = np.column_stack([np.zeros(3)] * 3)
Minv = np.column_stack([e1, Y, up_u]); Mimg = np.column_stack([-X, Y, Z])
Ru = Mimg @ np.linalg.inv(Minv); assert abs(np.linalg.det(Ru) - 1) < 1e-9
disk_axis_pt = np.array([-25.4558 + s2 * 52.58, 20, 25.4558 + s2 * 52.58])   # (-36,20,52.58) in 45°-rotated frame
z_disk = ap(parts['base_link'], [0, 20.37 + GAP_DISK, 18.18])[2]
parts['base_link_upper'] = place(Ru, disk_axis_pt, [0, 0, z_disk])
# shoulder axis: upper's line (x=0,z=18.18) along +Y_u
Mu = parts['base_link_upper']
sh_dir = Mu[:3, :3] @ Y
# ---- arm_link_1: x1->X, y1->-Y, z1->-Z ; horn (0, y1, 131.3); face y1=20 <-> y_u = 21
R1 = R_cols(X, -Y, -Z)
p_u = ap(Mu, [0, 21.0, 18.18])          # point on shoulder axis at y_u=21
parts['arm_link_1'] = place(R1, [0, 20.0, 131.30], p_u)
M1 = parts['arm_link_1']
# ---- arm_link_2: x2->-X, y2->Y, z2->-Z ; horn (0,y2,89.55), face y2=20 <-> y1 = 21 on elbow axis (x1=0,z1=18.18)
R2 = R_cols(-X, Y, -Z)
p_1 = ap(M1, [0, 21.0, 18.18])
parts['arm_link_2'] = place(R2, [0, 20.0, 89.55], p_1)
M2 = parts['arm_link_2']
# ---- arm_link_3: x3->X, y3->-Z, z3->Y ; roll axis: link3 (x=0,z=7.75) along Y3  <->  link2 (x=0,y=4.75) along Z2 ; y3=20.5 <-> z2=-11.5
R3 = R_cols(X, -Z, Y)
p_2 = ap(M2, [0, 4.75, -11.5])
parts['arm_link_3'] = place(R3, [0, 20.5, 7.75], p_2)
M3 = parts['arm_link_3']
# ---- gripper_base: Xg = Z3, Yg = Y3, Zg = -X3 ; pitch axis gripper (y=25.9,z=-6.5) along Xg <-> link3 (x=0,y=-4.75) along Z3 ; x_g = z3 + 0.81
Rg = R3 @ R_cols(Z, Y, -X)
p_3 = ap(M3, [0, -4.75, -14.41 - 0.81])
parts['gripper_base'] = place(Rg, [-14.41, 25.9, -6.5], p_3)
Mg = parts['gripper_base']

# joint axes in world
def line(M, p, d): return ap(M, p), M[:3, :3] @ np.array(d, float)
axes = {
 'J1': (np.array([0, 0, z_disk]), Z.copy()),
 'J2': line(Mu, [0, 21.0, 18.18], [0, 1, 0]),
 'J3': line(M1, [0, 21.0, 18.18], [0, 1, 0]),
 'J4': line(M2, [0, 4.75, -11.5], [0, 0, 1]),
 'J5': line(M3, [0, -4.75, 7.75], [0, 0, 1]),
}
if __name__ == '__main__':
    for k, (p, d) in axes.items(): print(k, 'point', p, 'dir', d)
    for k, M in parts.items(): print(k, '\n', M)

def dump(path, extra=None):
    out = {k: M.T.flatten().tolist() for k, M in parts.items()}   # column-major for THREE.Matrix4.fromArray
    if extra: out.update(extra)
    json.dump(out, open(path, 'w'))
if __name__ == '__main__' and len(sys.argv) > 1: dump(sys.argv[1])
