import numpy as np,pandas as pd
from pathlib import Path
from scipy.spatial.transform import Rotation
b=Path(__file__).resolve().parent
def unit(v):return v/max(1e-8,np.linalg.norm(v))
def motion(dt,w,a,i,j):
 k=unit(a[i-14:i].mean(0));R=Rotation.identity();B=[];W=[]
 for z in range(i,j+1):
  half=Rotation.from_rotvec(.5*w[z]*dt[z]);Q=R*half;R=Q*half
  W.append(Q.apply(w[z]));B.append(Q.apply(a[z]))
 W=np.array(W);B=np.array(B);H=W-np.outer(W@k,k);l,D=np.linalg.eigh(H.T@H);n=D[:,-1]*np.sign(D[2,-1])
 e=unit(np.cross(k,n));o=W@n
  # Difference of lever-arm speeds integrates the tangential and radial terms
 f=e*np.cos(np.pi/12)+np.cross(e,k)*np.sin(np.pi/12)
 theta=.21+np.cumsum(o*dt[i:j+1])
 va=.45*min(1,np.max(abs(o))/1.5)*o*np.cos(theta)*np.cos(np.pi/12)
 acc=B@f-np.diff(np.r_[0,va])/dt[i:j+1]
 v=acc@dt[i:j+1]
 return np.array([v,l[-1]/max(l.sum(),1e-9),np.linalg.norm(H[-1]),*n,o[-1],(B@e)@dt[i:j+1],np.std(B@k),np.max(abs(o))])

