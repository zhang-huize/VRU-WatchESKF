"""Watch-only odd-harmonic rod fit and phase-orthogonal 2f projection."""
import numpy as np
from scipy.optimize import least_squares
def unit(x):return x/np.maximum(np.linalg.norm(x,axis=-1,keepdims=True),1e-9)
def dot(a,b):return (a*b).sum(-1)
deg=np.rad2deg
rad=np.deg2rad
def wrap(a):return (a+90)%180-90


def angle(v):return wrap(deg(np.arctan2(v[1],v[0])))

gphase=np.arange(128)*np.pi/64
def H(p):
 return np.column_stack([np.ones(len(p))]+[f(j*p) for j in range(1,5) for f in (np.cos,np.sin)])
G=H(gphase)
F=np.linalg.pinv(G)
def harmonics(x):
 y=np.roll(x,64,axis=0)
 odd=F@((x-y)/2);even=F@((x+y)/2)
 return np.array([odd[1:3],even[3:5],odd[5:7]])
def fit(pack,order,penalty=1,weights=(1,.5,1)):
 Y,predict,c,s,freq=pack
 def loss(x):
  z=(predict(x)-Y)[[0,2]]*weights
  return np.r_[z.ravel(),penalty*x[2:]/.05]
 init=np.r_[np.sign(Y[0,:,0]@Y[0,:,2])*.3,.4,np.zeros(order*2)]
 sol=least_squares(loss,init,bounds=(-np.r_[1.,-.15,np.full(order*2,.15)],np.r_[1.,.9,np.full(order*2,.15)]))
 return sol.x
def unpack(row):
 Y=row[9:27].astype(float).reshape(3,2,3)
 c,s,w=row[6:9]
 th=row[27:].astype(float)
 T=(-w*w*np.repeat([1,4,9],2)[:,None])*F[1:7]
 sn=T@(np.sin(th)[:,None]*G[:,:5])
 cs=T@(np.cos(th)[:,None]*G[:,:5])
 def pred(x):
  a,b=np.cos(x[0]),np.sin(x[0])
  u,v=sn[:,:len(x)-1]@x[1:],cs[:,:len(x)-1]@x[1:]
  z=b*-u+a*v
  return np.column_stack((a*u+b*v,c*z,-s*z)).reshape(3,2,3)
 pred.turn=0
 return Y,pred,c,s,w
def axes(b):
 t=np.deg2rad(b)
 return np.array([np.cos(t),np.sin(t)]),np.array([-np.sin(t),np.cos(t)])
