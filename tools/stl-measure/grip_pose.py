import sys; import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from gripper import *
from assemble import parts, T, dump
def Rz(a): a=np.radians(a); c,s=np.cos(a),np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
RY180=np.diag([-1,1,-1.]); RX180=np.diag([1,-1,-1.])
def pose(Rot, local_pt, world_pt): return T(Rot, np.array(world_pt)-Rot@np.array(local_pt))
def gripper_parts(theta):
    Mg=parts['gripper_base']; out={}
    beta=ARM_BETA
    out['gripper_gear_left']=pose(Rz(theta-beta),[-13.45,2.84,0],[*G_L,5.5])
    out['gripper_gear_right']=pose(Rz(-theta+beta)@RY180,[-13.45,2.84,0],[*G_R,9.5])
    out['gripper_sleeve#g']=pose(np.eye(3),[0,0,0],[*G_L,3.0])
    for left,key in [(True,'L'),(False,'R')]:
        A,B,psi=side(theta,left); P=P_L if left else P_R
        if left: out['gripper_part_left']=pose(Rz(psi),[*F_A,0],[*A,9.5])
        else: out['gripper_part_right']=pose(Rz(psi)@RX180,[*F_A,0],[*A,15.0])
        la=np.degrees(np.arctan2(*(B-P)[::-1]))
        out['gripper_link#b'+key]=pose(Rz(la),[-15.14,0,0],[*P,5.5])
        out['gripper_sleeve#'+key]=pose(np.eye(3),[0,0,0],[*P,3.0])
    return {k: Mg@v for k,v in out.items()}
if __name__=='__main__':
    th=float(sys.argv[2]) if len(sys.argv)>2 else -130
    gp=gripper_parts(th); allp=dict(parts); allp.update(gp)
    import json; json.dump({k:M.T.flatten().tolist() for k,M in allp.items()},open(sys.argv[1],'w'))
