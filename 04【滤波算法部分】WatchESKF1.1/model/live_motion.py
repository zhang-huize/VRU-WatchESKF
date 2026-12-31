"""Causal motion frontend. SI units, ENU up for gravity, clockwise from north for course."""
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
from arm_calibration import Tracker, Pose
from candidate import motion, unit
from launch import estimate
from step_length import StepLength

def wrap(a):
    return (a+np.pi)%(2*np.pi)-np.pi

class Motion:
    def __init__(self):
        self.tr=Tracker()
        self.stride=StepLength()
        self.pose=self.prior=None
        self.segment=0
        self.history=deque(maxlen=40)
        self.rates=deque(maxlen=12)
        self.yaw_bias=0.
        self.up=self.course=None
    def sample(self,t,gyro,v):
        block=self.tr.blocks.push(t,gyro,v)
        if block is None:return
        end,at,x=block
        r=self.tr.step(end,at,x)
        if r['event'] in ('suspect','resume','change'):
            self.segment+=1
            self.stride=StepLength()
            self.pose=self.prior=None
        if r['event'] in ('use','resume','change'):
            lock=r['ready']
            z=self.tr.x if lock else np.array([.21,.45,0,0,0,0])
            self.pose=Pose(t,x[:3],x[7],x[9]/(2*np.pi),self.tr.beta if lock else 15.,
                           z[0],z[1:].copy(),lock,self.segment)
            self.prior=self.pose if lock else None

    def step(self,t,w,a,held,speed,bearing):
        if self.pose and t-self.pose.at>30:
            self.pose=None
        if self.prior and (t-self.prior.at>180 or (not held and not self.pose)):
            self.prior=None
        if held:
            self.history.clear()
            self.rates.clear()
        self.history.append([*w,np.linalg.norm(a)])
        h=np.array(self.history)
        if self.up is None:self.up=unit(a)
        # Transport the previous gravity estimate into the current watch frame.
        k=Rotation.from_rotvec(-.1*w).apply(self.up)
        self.up=k=unit(k+(.2 if held else .035)*(a/9.81-k))
        p=self.pose
        n=None
        if p is not None:n=p.axis
        elif len(h)>=10:
            val,vec=np.linalg.eigh(np.cov(h[:,:3].T))
            if val[-1]>.18 and val[-1]>.76*sum(val):
                n=vec[:,-1]*(1 if vec[2,-1]>=0 else -1)
        rate=-w@k
        if n is not None and abs(k@n)<.85 and not held:
            c=k@n
            rate=-w@(k-c*n)/(1-c*c)
        self.rates.append(np.clip(rate,-3,3))
        yaw=np.mean(self.rates)-self.yaw_bias
        turn=not held and abs(yaw)>.34
        step=.1*yaw*np.clip((abs(yaw)-.13)/.23,0,1) if not held else 0.
        if self.course is not None:self.course=wrap(self.course+step)
        if speed>=.35 and np.isfinite(bearing):
            if self.course is None:self.course=bearing
            else:
                err=wrap(bearing-self.course)
                if not turn and abs(err)<.4:
                    self.yaw_bias=np.clip(.98*self.yaw_bias-.04*err,-.20,.20)
                corr=np.clip((.66 if turn else .42)*err,-.9,.9)
                self.course=wrap(self.course+corr)
                step+=corr
        if turn or held:self.stride.break_path()
        return step,turn

    def observation(self,speed,turn,fix=None):
        self.stride.weight=0.
        self.stride.source='raw'
        if speed<0:
            self.stride.break_path()
            return 0.,0.
        obs=speed
        sigma=.20 if speed>=.65 else .30
        h=np.array(self.history)
        w=np.linalg.norm(h[:,:3],axis=1)
        hz=None
        prior=None
        if len(h)>=10 and speed>.35 and w.mean()>1.6 and h[:,3].std()>1.5 and w[-6:].mean()>.85:
            prior=1.05
            if len(h)>=25:
                power=np.sum(abs(np.fft.rfft(h[:,:3],1000,axis=0))**2,axis=1)
                hz=(70+power[70:131].argmax())/100
                prior=1.31+.11*(w.mean()-3.6)+np.clip(3*(hz-.97),-.32,.32)
        if fix is not None:
            obs=self.stride.measure(*fix,speed,hz,turn,prior)
        elif prior is not None:
            obs+=.60*np.clip(prior-speed,-.85,.85)
        if prior is not None:sigma=.09 if turn else .13
        if speed<.4 and w[-6:].mean()<.55:sigma=.04
        return max(0.,obs),sigma

class Launch:
    def __init__(self):
        self.buf=deque(maxlen=45)
        self.clear()

    def clear(self):
        self.age=0
        self.P=np.zeros((2,2))
        self.v=self.s=self.early=self.peak=0.
        self.hist=[]

    def step(self,w,a,held,prior):
        self.buf.append([*w,*a])
        if not held:
            self.clear()
            return 0.,[0]*5
        X=np.asarray(self.buf)
        W,A=X[:,:3],X[:,3:]
        mag=np.linalg.norm(W,axis=1)
        if not self.age and len(X)>=17 and min(mag[-2:])>.55:
            self.age=1
            self.par=(prior,prior.axis) if prior else None
        if not self.age:return 0.,[0]*5
        j=len(X)-1
        i=j-self.age
        dt=np.full(len(X),.1)
        u,q,_,_,_,nz,_,_,sd,peak=motion(dt,W,A,i,j)
        self.hist.append(u)
        if mag[-1]>8 or self.age>20 or (self.age>3 and max(mag[-3:])<.4):
            self.clear()
            return 0.,[0]*5
        med=np.median(self.hist[-5:])
        if self.age>=3 and q>.78 and nz>.65 and sd>.38 and peak>.45 and med>.18:
            self.early=min(.85,self.early+.24,max(self.early-.02,med))
        else:self.early=max(0,self.early-.025)
        u,reuse=estimate(i,j,dt,W,A,self.par)
        self.peak=max(self.peak,u)
        old=self.v
        target=min(1.3,max(self.early,.8*self.peak+.2*u))
        self.v=min(old+.25,max(old-.04,target)) if self.early>.03 else max(0,old-.1)
        self.s+=.05*(old+self.v)
        F=np.array([[1,.1],[0,1]])
        self.P=F@self.P@F.T+np.outer([.005,.1],[.005,.1])*(1.1 if reuse else 1.6)**2
        self.age+=1
        return self.v,([self.v,self.s,self.P[0,0]+.04,self.P[0,1],self.P[1,1]+.09] if self.v>.15 else [0]*5)

