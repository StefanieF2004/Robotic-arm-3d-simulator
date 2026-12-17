import sys, struct, numpy as np
def load(p):
    b=open(p,'rb').read(); n=struct.unpack('<I',b[80:84])[0]
    dt=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')])
    return np.frombuffer(b,dt,count=n,offset=84)
def fit(pts):  # algebraic circle fit 2D
    A=np.c_[2*pts[:,0],2*pts[:,1],np.ones(len(pts))]; b=(pts**2).sum(1)
    c=np.linalg.lstsq(A,b,rcond=None)[0]; r=np.sqrt(c[2]+c[0]**2+c[1]**2); return c[0],c[1],r
import os
M=os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','public','models')+os.sep
