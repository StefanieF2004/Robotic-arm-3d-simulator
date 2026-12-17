"""Gripper linkage (gripper_base frame). Units mm, angles deg."""
import numpy as np
G_L = np.array([-15.70, 0.82]); G_R = np.array([12.05, 0.82])     # gear pivots (left pin, SG90 shaft)
P_L = np.array([-7.45, -20.07]); P_R = np.array([3.05, -20.07])    # link pivots (base pins)
GEAR_C = np.array([-13.45, 2.84]); ARM_HOLE = np.array([17.49, -0.42])   # in gear STL
ARM_LEN = np.linalg.norm(ARM_HOLE - GEAR_C); ARM_BETA = np.degrees(np.arctan2(*(ARM_HOLE - GEAR_C)[::-1]))
LINK_LEN = 31.0; F_A = np.array([-0.61, -13.38]); F_B = np.array([21.39, -13.38]); F_AB = 22.0
def rot(a): a = np.radians(a); return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
def circ(c1, r1, c2, r2, ref):
    d = np.linalg.norm(c2 - c1); a = (r1*r1 - r2*r2 + d*d) / (2*d); h = np.sqrt(max(0, r1*r1 - a*a))
    m = c1 + a*(c2 - c1)/d; perp = np.array([-(c2-c1)[1], (c2-c1)[0]])/d
    s = [m + h*perp, m - h*perp]; return min(s, key=lambda p: np.linalg.norm(p - ref))
def side(theta, left=True):
    """theta = left-arm world angle (deg). right side mirrored about x=c."""
    G, P = (G_L, P_L) if left else (G_R, P_R)
    ang = theta if left else 180 - theta
    A = G + ARM_LEN*np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))])
    B = circ(A, F_AB, P, LINK_LEN, A + (P - G))
    psi = np.degrees(np.arctan2(*(B - A)[::-1]))
    return A, B, psi
def jaw(theta, left=True):
    A, B, psi = side(theta, left)
    loc = np.array([52.0, -8.6]) if left else np.array([52.0, 8.6])
    loc_hole = F_A if left else F_A*np.array([1, -1])
    return A + rot(psi) @ (loc - loc_hole)
if __name__ == '__main__':
    print('arm len', ARM_LEN, 'beta', ARM_BETA)
    for th in range(-130, -40, 5):
        jl, jr = jaw(th, True), jaw(th, False)
        A, B, psi = side(th)
        print(th, 'gap %.1f' % (jr[0] - jl[0]), 'jawL', jl.round(1), 'psi %.1f' % psi, 'A', A.round(1), 'B', B.round(1))
