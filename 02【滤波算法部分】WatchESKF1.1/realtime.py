"""WatchESKF 1.1. One persistent engine per capture, no offline navigation inputs."""
import argparse, csv, json, subprocess, sys, time
from pathlib import Path
from collections import deque
import numpy as np
ROOT=Path(__file__).resolve().parent
START=ROOT/'model/startcheck'
sys.path[:0]=list(map(str,[ROOT/'model',START,ROOT/'baseline']))
from live_inputs import incoming,ordered,capture,velocity
from live_motion import Motion,Launch
from doppler import navigation

def send(pipe,x):
    if not np.isfinite(x).all(): raise ValueError('Non-finite ESKF input')
    pipe.write(' '.join(map(str,x))+'\n')
    pipe.flush()

class Navigator:
    def __init__(self,nav=None):
        self.engine=subprocess.Popen([str(START/'WatchESKF1.1.exe'),'--stream'],
                                     stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,bufsize=1)
        self.nav=nav or {}
        self.motion=Motion()
        self.launch=Launch()
        self.samples={'acc':deque(maxlen=128),'gyr':deque(maxlen=128)}
        self.sats=deque(maxlen=512)
        self.last=-1
        self.lastfix=-1
        self.fix=None
        self.pos=None
        self.held=False
        self.origin=None
        self.work=0.
        self.doppler_epochs=0
        self.late=0

    def close(self):
        self.engine.stdin.close()
        self.engine.stdout.close()
        if self.engine.wait(timeout=5):raise RuntimeError('Navigation engine failed')

    def push(self,t,kind,value):
        """Input time-ordered single sensor events. Return zero or more 10 Hz rows."""
        begin=time.perf_counter()
        if t<self.last:
            self.late+=1
            return []
        self.last=t
        rows=[]
        if self.origin is not None and t-self.next>2:
            raise ValueError('Sensor time gap >2 s. Restart the session.')
        while self.origin is not None and self.next<t-1e-7:
            rows.append(self.tick())
            self.index+=1
            self.next=self.origin+.1*self.index
        if kind in self.samples:
            q=self.samples[kind]
            if q and q[-1][0]==t:return rows
            q.append((t,value))
            self.motion.sample(t,kind=='gyr',value)
        elif kind=='sat':
            self.sats.append((t,*value))
        elif kind=='fix' and t>self.lastfix:
            self.fix=value
            self.lastfix=t
        if self.origin is None and self.fix and all(self.samples.values()) and t-self.lastfix<.5:
            self.origin=self.next=t
            self.index=0
            self.offset=self.fix[-1]-self.lastfix
            a=np.mean([v for _,v in list(self.samples['acc'])[-15:]],axis=0)
            x,y,z=a
            send(self.engine.stdin,[-.1,*np.radians(self.fix[:2]),self.fix[2],
                                    np.arctan2(-y,-z),np.arctan2(x,np.hypot(y,z)),0])
        self.work+=(time.perf_counter()-begin)*1000
        if rows:
            rows[-1]['compute_ms']=round(self.work,4)
            self.work=0.
        return rows

    def average(self,kind):
        q=self.samples[kind]
        if self.next-q[-1][0]>.35:raise ValueError('IMU gap: '+kind)
        recent=[v for t,v in reversed(q) if t>self.next-.1+1e-7]
        return np.mean(recent,axis=0) if recent else q[-1][1]

    def tick(self):
        w,a=self.average('gyr'),self.average('acc')
        fix,self.fix=self.fix,None
        speed=-1.
        bearing=np.nan
        if fix:
            lat,lon,alt,sd,speed,deg,_=fix
            previous=self.pos
            self.pos=(lat,lon,alt)
            bearing=np.radians(deg)
            if not 0<=speed<=5:speed=-1.
            if speed<0 or (speed>=.35 and not np.isfinite(bearing)):
                sats=[r for r in self.sats if abs(r[0]-self.lastfix)<.45]
                if sats:
                    epoch=min(sats,key=lambda r:abs(r[0]-self.lastfix))[0]
                    v=velocity([r for r in sats if r[0]==epoch],self.nav,self.pos)
                    if v is not None:
                        self.doppler_epochs+=1
                        if speed<0:speed=np.linalg.norm(v)
                        if not np.isfinite(bearing):bearing=np.arctan2(v[1],v[0])
            if not np.isfinite(bearing) and previous and speed>=.35:
                dn=111195*(lat-previous[0])
                de=111195*(lon-previous[1])*np.cos(np.radians(lat))
                if .25<np.hypot(dn,de)<3.5:
                    bearing=np.arctan2(de,dn)
        m=self.motion
        step,turn=m.step(self.next,w,a,self.held,speed,bearing)
        frame=[self.index*.1,*(.1*w),*(.1*a),int(bool(fix)),step,int(turn)]
        if fix:
            obs,sigma=m.observation(speed,turn,(self.lastfix,lat,lon,sd))
            frame.extend([*np.radians([lat,lon]),alt,sd,obs,int(speed>.65 and sd<=10),sigma,
                          m.course or 0.,2.1,.13 if m.course is not None else 0.,speed])
        preview,data=self.launch.step(w,a,self.held,m.prior)
        send(self.engine.stdin,[*frame,*data])
        line=self.engine.stdout.readline()
        y=np.fromstring(line,sep=' ')
        if len(y)!=15 or not np.isfinite(y).all() or abs(y[0]-frame[0])>1e-5:
            raise RuntimeError('Unexpected ESKF output: '+line[:150])
        self.held=bool(y[12])
        if self.held and speed<.35:m.course=None
        pose=m.pose
        return dict(t=round(frame[0],1),utc=self.next+self.offset,lat_deg=np.degrees(y[1]),
                    lon_deg=np.degrees(y[2]),speed_mps=preview if self.held else np.hypot(y[4],y[5]),
                    heading_deg=None if m.course is None else np.degrees(m.course)%360,
                    gnss_speed=None if speed<0 else speed,
                    step_length_m=m.stride.length,step_windows=len(m.stride.samples),
                    speed_source=m.stride.source if fix else 'none',
                    personal_weight=m.stride.weight if fix else 0.,
                    speed_obs_mps=obs if fix and speed>=0 else None,
                    state=int(y[11]),turn=int(turn),locked=int(bool(pose and pose.locked)),
                    beta_deg=pose.beta if pose else 15.,compute_ms=0.)

def run(events,nav,output):
    n=Navigator(nav)
    writer=None
    count=0
    try:
        for e in events:
            for row in n.push(*e):
                if output is None:print(json.dumps(row,allow_nan=False),flush=True)
                else:
                    if writer is None:
                        writer=csv.DictWriter(output,fieldnames=row)
                        writer.writeheader()
                    writer.writerow(row)
                    output.flush()
                count+=1
    finally:n.close()
    if not count:raise ValueError('No output. Check IMU, GPS fix and elapsed timestamps.')
    print('frames',count,'late',n.late,'raw WLS used',n.doppler_epochs,file=sys.stderr)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('source',help='watch capture directory or - for JSON lines')
    p.add_argument('--nav',type=Path,help='preloaded RINEX 3 navigation file')
    p.add_argument('--out',type=Path)
    p.add_argument('--reorder-ms',default=120,type=float,help='stdin reorder window; use 0 for sorted events')
    args=p.parse_args()
    if not 0<=args.reorder_ms<=1000:p.error('Invalid reorder window')
    path=Path(args.source)
    eph=args.nav or path/'broadcast.nav'
    if not args.nav and not eph.exists():eph=path/'watch.nav'
    nav=navigation(eph) if args.nav or eph.exists() else {}
    events=ordered(incoming(sys.stdin),args.reorder_ms/1000) if args.source=='-' else capture(path)
    if args.out:
        if args.out.exists() and args.out.name in ('watch_imu.csv','watch_fix.csv','watch_raw.ndjson','broadcast.nav','watch.nav'):
            p.error('Choose a different output name')
        args.out.parent.mkdir(parents=True,exist_ok=True)
        with args.out.open('w',newline='') as out:run(events,nav,out)
    else:run(events,nav,None)

