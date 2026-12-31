"""Causal, per-session step length. Inputs are raw fixes, never filter outputs."""
from collections import deque
import numpy as np

class StepLength:
    def __init__(self):
        self.path=[]
        self.samples=deque(maxlen=5)
        self.last=None
        self.weight=0.
        self.source='raw'

    def break_path(self):
        self.path.clear()

    @property
    def length(self):
        return float(np.median(self.samples)) if self.samples else None

    def measure(self,t,lat,lon,sd,speed,hz,turn,prior):
        self.source='raw'
        self.weight=0.
        if self.last is not None and not 0<t-self.last<=2.5:
            self.break_path()
        self.last=t
        if self.samples and t-self.updated>180:
            self.samples.clear()
        if prior is None:
            self.break_path()
            return speed
        # This fix can change only later priors, never its own correction.
        self.source='fallback'
        L=self.length
        if hz is not None and L is not None and speed<=3:
            spread=float(np.median(np.abs(np.asarray(self.samples)-L)))
            self.weight=.6*min(1.,len(self.samples)/3)/(1+(spread/.08)**2)
            if turn:self.weight*=.5
            prior+=self.weight*(2*hz*L-prior)
            self.source='distance'
        z=float(speed+.60*np.clip(prior-speed,-.85,.85))
        if hz is None or turn or speed>3 or not (0<sd<=10 and np.isfinite([lat,lon]).all()):
            self.break_path()
            return z
        self.path.append((t,lat,lon,hz,speed))
        if t-self.path[0][0]>=14:
            self.fit()
            self.path=self.path[-1:]
        return float(z)

    def fit(self):
        t,b,l,f,v=np.array(self.path).T
        if len(t)<10 or np.ptp(f)>.20:return
        xy=111195*np.column_stack((b-b[0],(l-l[0])*np.cos(np.radians(b[0]))))
        steps=np.r_[0.,np.cumsum(np.diff(t)*(f[1:]+f[:-1]))]
        x=steps-steps.mean()
        slope=x@xy/(x@x)
        length=np.linalg.norm(slope)
        err=xy-xy.mean(axis=0)-np.outer(x,slope)
        rms=np.sqrt(np.mean(np.sum(err**2,axis=1)))
        if rms>2.5 or not .25<=length<=1.25:return
        if abs(2*length*np.median(f)-np.median(v))>.40:return
        self.samples.append(float(length))
        self.updated=t[-1]
