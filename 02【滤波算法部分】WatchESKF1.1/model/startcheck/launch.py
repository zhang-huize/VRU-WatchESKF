from candidate import *
import subprocess,io,sys
sys.path.insert(0,str(b.parent))

rc=b.parents[1]/'baseline'
def estimate(i,j,dt,w,a,par):
 k=unit(a[i-14:i].mean(0));R=Rotation.identity();B=[];W=[]
 for z in range(i,j+1):
  half=Rotation.from_rotvec(.5*w[z]*dt[z]);Q=R*half;R=Q*half
  W.append(Q.apply(w[z]));B.append(Q.apply(a[z]))
 W=np.array(W);B=np.array(B);H=W-np.outer(W@k,k);l,D=np.linalg.eigh(H.T@H);n=D[:,-1]*np.sign(D[2,-1])
 b0=.2618;th=.21;L=np.array([.45,0,0,0,0]);fr=1
 if par:
  g,N=par;N=unit(N-k*(k@N))
  if N@n>.7:
   n=unit(.65*N+.35*n);b0=np.deg2rad(g.beta);th=g.theta0;fr=g.hz;L=g.L
  else:par=None
 e=unit(np.cross(k,n));f=e*np.cos(b0)+np.cross(e,k)*np.sin(b0)
 o=W@n;step=dt[i:j+1];u=np.cumsum(o*step);p=np.arctan2(2*np.pi*fr*u,o)
 strength=min(1,max(abs(o))/1.5)
 length=L@[np.ones(len(o)),np.cos(p),np.sin(p),np.cos(2*p),np.sin(2*p)]
 dl=2*np.pi*fr*L@[np.zeros(len(o)),-np.sin(p),np.cos(p),-2*np.sin(2*p),2*np.cos(2*p)]
 va=(length*o*np.cos(th+u)+dl*np.sin(th+u))*np.cos(b0)*strength
 return (B@f)@step-va[-1],bool(par)
