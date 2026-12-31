"""Streaming adapters. All timestamps use the watch's monotonic seconds."""
import csv, json, heapq
import numpy as np
import pandas as pd
from doppler import velocities

def imu(row):
    name=row['sensor'].lower()
    if name.startswith(('gyr','acc')):
        v=np.array([float(row[k]) for k in 'xyz'])
        if 'uncal' in name:
            v-=np.array([float(row.get('bias'+k) or 0) for k in 'XYZ'])
        if np.isfinite(v).all():
            yield int(row['elapsedRealtimeNanos'])*1e-9, name[:3], v

def fix(r):
    if r['provider'].lower()!='gps': return
    def num(k,default):
        value=r.get(k)
        x=float(default if value in ('',None) else value)
        return x if np.isfinite(x) else default
    lat,lon=float(r['lat_deg']),float(r['lon_deg'])
    if abs(lat)<=90 and abs(lon)<=180:
        yield int(r['elapsed_ns'])*1e-9,'fix',(lat,lon,num('alt_m',0),max(2,num('accuracy_m',20)),
            num('speed_mps',-1),num('bearing_deg',np.nan) if num('bearing_accuracy_deg',45)<90 else np.nan,int(r['unix_ms'])/1000)

def raw(row):
    if 'line' in row:
        x=row['line'].split(',')
        if not x[5] or not x[-1].isdigit(): return
        gps=(int(x[2])-int(x[5])-float(x[6] or 0))*1e-9
        if gps>1e9 and gps<2e9:
            yield int(x[-1])*1e-9,'sat',(gps,int(x[28]),int(x[11]),*map(float,x[16:19]))
    else:
        c=row['clock']
        if 'fullBiasNanos' not in c or 'elapsedRealtimeNanos' not in c:return
        gps=(c['timeNanos']-c['fullBiasNanos']-c.get('biasNanos',0))*1e-9
        for m in row['measurements']:
            yield c['elapsedRealtimeNanos']*1e-9,'sat',(gps,m['constellationType'],m['svid'],m['cn0DbHz'],
                m['pseudorangeRateMetersPerSecond'],m['pseudorangeRateUncertaintyMetersPerSecond'])

def read(path, parse):
    if not path.exists() and parse is raw:return
    with path.open(encoding='utf-8-sig',newline='') as f:
        rows=map(json.loads,f) if parse is raw else csv.DictReader(f)
        for row in rows:yield from parse(row)

def ordered(source, margin=.12):
    queue=[]
    latest=-1
    for i,e in enumerate(source):
        latest=max(latest,e[0])
        heapq.heappush(queue,(e[0],i,e))
        while queue and queue[0][0]<=latest-margin:
            yield heapq.heappop(queue)[2]
    while queue:yield heapq.heappop(queue)[2]

def capture(folder):
    sources=[ordered(read(folder/filename,parser)) for filename,parser in
        [('watch_imu.csv',imu),('watch_fix.csv',fix),('watch_raw.ndjson',raw)]]
    yield from heapq.merge(*sources,key=lambda e:e[0])

def incoming(stream):
    for line in stream:
        row=json.loads(line)
        parser=imu if 'sensor' in row else fix if 'provider' in row else raw
        yield from parser(row)

def velocity(sats,nav,pos):
    if not nav or len(sats)<6:return None
    d=pd.DataFrame(sats,columns='time gps sys prn cn rate sig'.split()).dropna()
    d=d.sort_values('sig').drop_duplicates(['sys','prn'])
    if len(d)<6:return None
    v=velocities(d,nav,pos)
    if v.empty:return None
    x=v.iloc[0]
    if np.isfinite(x.vn+x.ve) and np.hypot(x.vn,x.ve)<5:
        return np.array([x.vn,x.ve])

