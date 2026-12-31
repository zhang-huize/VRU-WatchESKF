"""Causal watch calibration. Each capture owns a fresh tracker."""
import numpy as np
import pandas as pd
import rod_fit as m
from rod_fit import unpack, axes
from scipy.spatial.transform import Rotation
from numpy.linalg import norm
from collections import deque
def ang(x,y):return np.degrees(np.arccos(np.clip(x@y,-1,1)))
def harmonic(p,t):return np.c_[m.H(p),t-t.mean()]
def extract(t,b,w,R,geometry=None):
 w0=w-w.mean(0);lam,N=np.linalg.eigh(w0.T@w0/len(w))
 n=N[:,-1]*np.sign(N[2,-1])
 if lam[-1]<.18 or lam[-1]<.76*lam.sum():return
 z=w0@n
 power=abs(np.fft.rfft(z*np.hanning(len(z)),2048))
 j=power[1:].argmax()+1;hz=j*10/2048
 if not .62<hz<1.23:return
 freq=hz*2*np.pi
 p=t*freq
 v=np.linalg.lstsq(np.c_[np.cos(p),np.sin(p)],z,rcond=None)[0]
 p-=np.arctan2(v[1],v[0])
 # Refine phase by interpolating descending zero crossings within completed block
 a=np.flatnonzero((z[:-1]>0)&(z[1:]<=0))
 u=t[a]+.1*z[a]/(z[a]-z[a+1])
 if len(a)<3 or abs(np.diff(u)*hz-1).max()>.24:return
 p+=np.interp(t,u,np.pi/2+2*np.pi*np.round((np.interp(u,t,p)-np.pi/2)/(2*np.pi))-np.interp(u,t,p))
 freq=np.polyfit(t,p,1)[0]
 corr=np.corrcoef(np.cos(p),z)[0,1]
 if corr<.91:return
 B=R.apply(b)
 D=harmonic(p,t);pinv=np.linalg.pinv(D)
 gravity=pinv[0]@B
 if geometry is not None:geometry.append((gravity,np.tensordot(pinv[0],R.as_matrix(),axes=1)))
 axis=R.apply(n);n0=m.unit(axis.mean(0))
 dev=np.degrees(np.arccos(np.clip(axis@n0,-1,1)))
 if not 8.9<norm(gravity)<10.7 or np.sqrt(np.mean(dev**2))>13:return
 def project(k):
  c=n0@k;s=np.sqrt(max(0,1-c*c))
  if s<.55:return
  e=m.unit(np.cross(k,n0));h=np.cross(e,k)
  omega=m.dot(w,n-c*R.inv().apply(k))/(s*s)
  coef=pinv@np.c_[B@e,B@h,B@k,omega]
  Y=m.harmonics(m.G@coef[:-1,:3])
  def theta(phi):return sum((coef[2*j-1,3]*np.sin(j*phi)-coef[2*j,3]*np.cos(j*phi))/(freq*j) for j in (1,2,3))
  th=theta(p);maps=[]
  for aa in [th,th+np.pi/2]:
   rod=np.sin(aa)[:,None]*e+np.cos(aa)[:,None]*(c*h-s*k)
   side=R.apply(R.inv().apply(rod).mean(0))@n0
   maps.append(-4*freq**2*pinv[3:5]@((side-side.mean())[:,None]*D[:,:5]))
  return np.r_[c,s,freq,Y.ravel(),theta(m.gphase),np.ravel(maps)]
 k=m.unit(gravity);simple=m.unit(B.mean(0))
 a=project(k);alt=project(simple)
 if a is None or alt is None:return
 return np.r_[n,corr,ang(k,simple),norm(gravity),np.sqrt(np.mean(dev**2)),a,alt,p[-1]]
class Blocks:
 def __init__(self,hop=60):
  self.g=deque();self.a=deque();self.t0=None;self.tick=60;self.hop=hop
 def push(self,t,gyro,xyz):
  (self.g if gyro else self.a).append((t,*xyz))
  if not self.g or not self.a:return
  if self.t0 is None:self.t0=max(self.g[0][0],self.a[0][0])
  self.end=self.tick/10
  if min(self.g[-1][0],self.a[-1][0])<self.t0+self.end:return
  end=self.end;self.tick+=self.hop
  start=self.t0+end-6
  t=np.arange(60)*.1
  for buf in (self.g,self.a):
   while len(buf)>1 and buf[1][0]<=start:buf.popleft()
  G,A=map(np.array,(self.g,self.a))
  if any(np.max(np.diff(v[:,0]))>.23 for v in (G,A)):return end,max(G[-1,0],A[-1,0])-self.t0,None
  def interp(X,T):return np.column_stack([np.interp(T,X[:,0],y) for y in X[:,1:].T])
  grid=t+start
  gt=np.union1d(grid,G[(G[:,0]>start)&(G[:,0]<grid[-1]),0])
  gw=interp(G,gt)
  step=Rotation.from_rotvec(np.diff(gt)[:,None]*(gw[1:]+gw[:-1])/2).as_matrix()
  Q=np.concatenate([np.eye(3)[None],step]);j=1
  while j<len(Q):
   Q[j:]=Q[:-j]@Q[j:];j*=2
  return end,max(G[-1,0],A[-1,0])-self.t0,extract(t,interp(A,grid),interp(G,grid),Rotation.from_matrix(Q[np.searchsorted(gt,grid)]))
def samples(raw):
 groups={s.lower():v.sort_values('elapsedRealtimeNanos').drop_duplicates('elapsedRealtimeNanos') for s,v in raw.groupby('sensor')}
 def get(names,gyro):
  x=max((groups[s] for s in names.split() if s in groups),key=len)
  a=x[['x','y','z']].to_numpy(dtype=float,copy=True)
  if 'uncal' in x.sensor.iloc[0].lower():a-=x[['biasX','biasY','biasZ']].fillna(0).values
  start=x.iloc[0]
  return np.c_[x.elapsedRealtimeNanos.values*1e-9,np.full(len(x),gyro),a],start
 gyro,gs=get('gyroscope gyr gyr_uncal gyroscope_uncalibrated',1)
 acc,as_=get('acc accelerometer accelerometer_uncalibrated',0)
 origin=max([gs,as_],key=lambda x:x.elapsedRealtimeNanos)
 data=np.vstack([gyro,acc])
 return origin.utcTimeMillis/1000,data[data[:,0].argsort(kind='stable')]
def replay(data):
 buf=Blocks()
 for t,g,x,y,z in data:
  r=buf.push(t,g,(x,y,z))
  if r is not None:yield r
def decode(v,alt=False):
 a=v[7+169*int(alt):][:169]
 pack=unpack(np.r_[np.zeros(6),a[:149]])
 x=m.fit(pack,2)
 return pack,x,a[149:].reshape(2,2,5)
def parts(pack,x,M):
 Y,A,c,s,w=pack
 arm=A(x);q=np.linalg.svd(arm[1])[0][:,1];R=Y[1]-arm[1]
 B=(np.cos(x[0])*M[0]+np.sin(x[0])*M[1])@x[1:]
 return q@R[:,:2],R[:,:2],(B-q*(q@B))*s,Y[1,:,:2],q
class Tracker:
 def __init__(self,alt=False,forget=.94):
  self.alt=alt;self.forget=forget
  self.blocks=Blocks()
  self.clear()
 def clear(self):
  self.ref=None;self.C=np.zeros((2,2));self.x=None;self.n=0
  self.num=self.den=0.;self.pending=0;self.last=None;self.beta=None
 def push(self,t,gyro,xyz):
  block=self.blocks.push(t,gyro,xyz)
  if block is not None:return self.step(*block)
 def step(self,end,at,v):
  z=dict(end=end,at=at,event='skip',ready=False)
  if v is None:return z
  pack,x,M=decode(v,self.alt)
  U,*_=parts(pack,x,M)
  feat=np.r_[v[:3],np.degrees(np.arccos(pack[2])),x[1]]
  z.update(single=m.angle(U),amp=norm(U),L=x[1],delta=feat[3],tilt=v[4])
  if not (.2<x[1]<.65 and norm(U)>.45 and norm(pack[0][0]-pack[1](x)[0])<2.6):return z
  event='use'
  if self.last is not None and end-self.last>30:
   self.clear();event='resume'
  if self.ref is not None:
   dn=ang(feat[:3],m.unit(self.ref[:3]));dd,dl=abs(feat[3:]-self.ref[3:])
   z.update(dn=dn,dd=dd,dl=dl)
   # Detect a persistent direction change even when the arm axis stays fixed.
   gap=abs(m.wrap(m.angle(U)-self.beta)) if self.beta is not None else 0
   if gap>35 or abs(x[0]-self.x[0])>.35 or dn>13 or dl>.082 or int(dn>8)+int(dd>7)+int(dl>.045)>=2:
    self.pending+=1
    if self.pending<2:
     z['event']='suspect';return z
    self.clear();event='change'
   else:self.pending=0
  if self.ref is None:self.ref=feat
  self.last=end
  self.ref=.88*self.ref+.12*feat
  if self.beta is not None:
   f,h=axes(self.beta)
   u,R,B,Y,q=parts(pack,self.x,M)
   gain=self.num/(self.den+1e-8)
   V=R.copy();V[:,1]-=gain*B
   z.update(prior=self.beta,raw=norm(Y@h),plane=norm(R@h),lat=norm(V@h),front=norm(V@f),fcos=(V@f)[0],fsin=(V@f)[1],dF=norm((R-V)@f),priorGap=abs(m.wrap(self.beta-m.angle(U))))
  self.n+=1
  eta=max(1/self.n,.12)
  self.x=x if self.x is None else (1-eta)*self.x+eta*x
  u,R,B,Y,q=parts(pack,self.x,M)
  weight=min(1.,(1.6/max(norm(u),1e-6))**2)
  if self.beta is not None:weight*=min(1.,15/max(.01,abs(m.wrap(m.angle(u)-self.beta))))
  if self.forget is not None or self.beta is None:
   self.C=(self.forget or .94)*self.C+weight*np.outer(u,u)
  val,vec=np.linalg.eigh(self.C)
  b=m.angle(vec[:,-1]);conf=(val[1]-val[0])/max(val.sum(),1e-9)
  h=axes(b)[1];a=B*h[1]
  self.num=.92*self.num+a@(R@h)
  self.den=.92*self.den+a@a+.25
  self.num=np.clip(self.num,0,2.5*self.den)
  self.beta=b if self.n>=3 and conf>=.75 else None
  z.update(beta=b,conf=conf,n=self.n,ready=self.beta is not None,event=event,theta=np.degrees(self.x[0]),length=self.x[1],gain=self.num/self.den)
  return z



from dataclasses import dataclass

@dataclass(frozen=True)
class Pose:
    at: float
    axis: np.ndarray
    c: float
    hz: float
    beta: float
    theta0: float
    L: np.ndarray
    locked: bool
    segment: int

def calibrate(path, utc, stop):
    """Consume completed windows only. Retain a separate, bounded restart prior."""
    raw = pd.read_csv(path)
    anchor, data = samples(raw)
    stream = replay(data)
    block = next(stream, None)
    tr = Tracker(forget=.94)
    current = saved = None
    segment = 0
    frames, starts, log = [], [], []
    for i, now in enumerate(utc):
        while block is not None and anchor + block[1] <= now:
            end, at, v = block
            info = tr.step(end, at, v)
            event = info['event']
            if event in ('suspect','change','resume'):
                segment += 1
                current = saved = None
            if event in ('use','resume','change'):
                lock = info['ready']
                params = tr.x if lock else np.array([.21,.45,0,0,0,0])
                current = Pose(anchor+at, v[:3].copy(), v[7], v[9]/(2*np.pi),
                               tr.beta if lock else 15., params[0], params[1:].copy(), lock, segment)
                if lock:
                    saved = current
                else:
                    saved = None
            row = dict(info, available_utc=anchor+at, frame=i, segment=segment)
            row["active"] = current is not None and current.locked and now-current.at<=30
            if current is not None:
                row.update(zip('nx ny nz c hz beta_used theta0 l0 lc ls lc2 ls2'.split(),
                               [*current.axis,current.c,current.hz,current.beta,current.theta0,*current.L]))
            log.append(row)
            block = next(stream, None)
        if current is not None and now-current.at>30:
            current = None
            segment += 1
        if saved is not None and (now-saved.at>180 or (current is None and not stop[i])):
            saved = None
        frames.append(current)
        starts.append(saved)
    return frames, starts, pd.DataFrame(log)
