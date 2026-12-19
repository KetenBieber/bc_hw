import struct, csv
import sys
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
root = Path(__file__).parent
from collections import defaultdict
trials = defaultdict(list)
if len(sys.argv) > 1:
    paths = sorted(Path(sys.argv[1]).glob("*.bin"))
    if not paths:
        raise ValueError("no trial files")
    for p in paths:
        axis,level,rep=p.stem.split("_")
        data=p.read_bytes()
        phase,fault,cmd,size=struct.unpack_from("<4I",data)
        assert (phase,fault,size)==(3,0,260+64*int(level))
        trials[p.stem] = list(struct.iter_unpack("<Iiii",data[16:]))
    with (root/"trials.csv").open("w",newline="") as f:
        w=csv.writer(f,lineterminator="\n")
        w.writerow("trial time_us left right raw_drive".split())
        for trial, rows in trials.items():
            for r in rows:
                w.writerow([trial,*r])
else:
    with (root/"trials.csv").open() as f:
        reader = csv.reader(f)
        next(reader)
        for trial, *row in reader:
            trials[trial].append(tuple(map(int,row)))
with (root/"model.csv").open("w",newline="") as g:
    m=csv.writer(g,lineterminator="\n")
    m.writerow("trial duty_pct final100_rpm gain_rpm_per_permille tau_ms residual_counts".split())
    for trial, rows in trials.items():
        axis,level,rep=trial.split("_")
        n=int(level)
        t,l,r,u=np.array(rows).T
        assert np.all((np.diff(t)>=4000)&(np.diff(t)<=6000))
        assert not np.any(r if axis[0]=="l" else l)
        x=(l if axis[0]=="l" else r)*(1 if axis[1]=="f" else -1)
        for i in range(n):
            k=40+i*64
            end=k+64
            assert np.all(u[k:end]==(-1 if axis[1]=="f" else 1)*100*(i+1))
            sec=(t[k:end+1]-t[k])*1e-6
            y=x[k:end+1]-x[k]
            v0=(x[k]-x[k-20])*1e6/(t[k]-t[k-20])
            v1=(x[end]-x[end-20])*1e6/(t[end]-t[end-20])
            def err(params):
                steady,tau=params
                return steady*sec+(steady-v0)*tau*np.expm1(-sec/tau)-y
            fit=least_squares(err,[max(v1,0),0.07],bounds=([0,.005],[12000,.3]))
            m.writerow([trial,10*(i+1),round(v1/26,3),round((v1-v0)/2600,4),
                        round(fit.x[1]*1000,2),round(np.mean(fit.fun**2)**.5,3)])
