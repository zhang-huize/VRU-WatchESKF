"""Broadcast Kepler orbits and Android raw pseudorange-rate WLS. Times in GPST seconds."""
from datetime import datetime, timezone
import numpy as np
import pandas as pd

C = 299792458.
GPS0 = 315964800
WE = 7.2921151467e-5


def navigation(path):
    lines = iter(path.read_text(errors='replace').splitlines())
    next(line for line in lines if 'END OF HEADER' in line)
    nav = {}
    for line in lines:
        if not line.strip():
            continue
        if line[0] not in 'GEC' or line[1:2] == ' ':
            continue
        sat = line[:3]
        rows = [next(lines) for _ in range(7)]
        if sat[0] == 'C' and not 6 <= int(sat[1:]) <= 58:
            continue  # GEO needs different transformation
        toc = datetime(*map(int, line[3:23].split()), tzinfo=timezone.utc).timestamp()-GPS0
        fields = [line[23:]]+[s[4:] for s in rows]
        v = [float(x[j:j+19].replace('D','E').strip() or 0)
             for i,x in enumerate(fields) for j in range(0,57 if i==0 else 76,19)]
        if v[24] == 0 and v[10] > 0:
            nav.setdefault(sat, []).append([toc+14*(sat[0]=='C'), *v])
    return nav


def orbit(t, eph, gps):
    toc, a0,a1,a2,_,crs,dn,m0,cuc,e,cus,root,toe,cic,node,cis,i0,crc,w,rate,idot = eph[:21]
    dt = t-toc
    tk = (t-14*(eph[-1]==5)-toe+302400)%604800-302400
    mu = np.where(gps,3.986005e14,3.986004418e14)
    earth = np.where(eph[-1]==5,7.292115e-5,WE)
    M = m0+(np.sqrt(mu)/root**3+dn)*tk
    E = M.copy()
    for _ in range(7):
        E = M+e*np.sin(E)
    phi = np.arctan2(np.sqrt(1-e*e)*np.sin(E), np.cos(E)-e)+w
    s,c = np.sin(2*phi),np.cos(2*phi)
    u = phi+cus*s+cuc*c
    r = root**2*(1-e*np.cos(E))+crs*s+crc*c
    inc = i0+idot*tk+cis*s+cic*c
    om = node+(rate-earth)*tk-earth*toe
    x,y = r*np.cos(u), r*np.sin(u)
    xyz = np.array([x*np.cos(om)-y*np.cos(inc)*np.sin(om),
                    x*np.sin(om)+y*np.cos(inc)*np.cos(om),y*np.sin(inc)]).T
    clk = a0+a1*dt+a2*dt**2-2*np.sqrt(mu)*root*e*np.sin(E)/C**2
    return xyz,clk


def frame(lat,lon,h):
    p,l = np.radians([lat,lon])
    s,c = np.sin(p),np.cos(p)
    a,b = np.sin(l),np.cos(l)
    e2 = 0.00669437999014
    N = 6378137/np.sqrt(1-e2*s*s)
    return (np.array([(N+h)*c*b,(N+h)*c*a,(N*(1-e2)+h)*s]),
            np.array([[-a,b,0],[-s*b,-s*a,c],[c*b,c*a,s]]))


def solve(H,z,sigma):
    weights = 1/sigma
    for _ in range(4):
        A = H*weights[:,None]
        x = np.linalg.lstsq(A,z*weights,rcond=None)[0]
        res = z-H@x
        weights = np.sqrt(np.minimum(1,2.5*sigma/(abs(res)+1e-9)))/sigma
    if np.linalg.cond(A)>100 or np.sum(abs(res)<3*sigma)<6:
        return [np.nan]*9
    cov = np.linalg.inv(A.T@A)*max(1, np.sum((res*weights)**2)/(len(z)-4))
    return [*x,cov[0,0],cov[0,1],cov[1,1],np.sqrt(np.mean(res**2)),len(z)]


def velocities(raw,nav,origin):
    rx,R = frame(*origin)
    ids,rows = [],[]
    for i,(t,sys,prn,cn,sig) in enumerate(raw[['gps','sys','prn','cn','sig']].values):
        if sys not in (1,5,6) or cn<20 or not 0<sig<1.5:
            continue
        sat = {1:'G',5:'C',6:'E'}[sys]+f'{int(prn):02}'
        if sat in nav:
            ep = min(nav[sat],key=lambda v:abs(t-v[0]))
            if abs(t-ep[0])<7200:
                ids.append(i)
                rows.append(ep+[sys])
    cols = 've vn vu clock_mps var_e cov_en var_n residual_rms nsat'.split()
    if not rows:
        return pd.DataFrame(columns=cols,dtype=float)
    d = raw.iloc[ids].copy()
    ep = np.array(rows).T
    t = d.gps.to_numpy()
    # Iterate geometric light time, rotating transmit ECEF into receive ECEF.
    def at(time):
        tau = .075
        for _ in range(3):
            pos,clk = orbit(time-tau,ep,ep[-1]==1)
            pos[:,:2] += (WE*tau*np.array([pos[:,1],-pos[:,0]])).T
            dist = np.linalg.norm(pos-rx,axis=1)
            tau = dist/C
        return (pos-rx)/dist[:,None],dist-C*clk
    los,plus = at(t+.05)
    _,minus = at(t-.05)
    enu = los@R.T
    H = np.column_stack((-enu,np.ones(len(t))))
    z = d.rate.to_numpy()-(plus-minus)/.1
    sig = np.maximum(d.sig.to_numpy(),.10)/np.sqrt(np.clip(enu[:,2],.15,1))
    out = {}
    for ts,ii in d.groupby('time').indices.items():
        ii = ii[enu[ii,2]>.12]
        if len(ii)>=6:
            out[ts] = solve(H[ii],z[ii],sig[ii])
    return pd.DataFrame.from_dict(out,orient='index',columns=cols)
