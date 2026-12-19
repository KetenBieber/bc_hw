"""Fit piecewise drive maps and compare common versus per-wheel PI offline."""
from pathlib import Path
import csv
import numpy as np

root = Path(__file__).parent
with (root/'model.csv').open() as f:
    rows = list(csv.DictReader(f))
models = {}
for axis in ('lf','lb','rf','rb'):
    data = [r for r in rows if r["trial"].startswith(axis+'_10_1')]
    if len(data) != 10:
        raise ValueError("need 10 operating points for "+axis)
    speeds = np.array([float(r["final100_rpm"]) for r in data])
    times = np.array([float(r["tau_ms"])*.001 for r in data])
    if np.any(np.diff(speeds)<=0) or np.any(times>=.299):
        raise ValueError("check monotonicity or fit bounds")
    models[axis] = (np.r_[0,speeds],np.r_[times[0],times])

# Quantised feedback, 5 ms inner loop, 20 ms action hold, limited duty slew.
pairs = [(kp,ki) for kp in (2,3,4,5) for ki in (15,30,45,60)]
kp,ki = np.array(pairs).T
grid = np.arange(0,1001,100)
def run(axis, task):
    speed, tau = models[axis]
    rpm = np.zeros(len(kp))
    integ = rpm.copy()
    u = rpm.copy()
    counts = [rpm.copy() for _ in range(5)]
    cost = rpm.copy()
    for j,ref in enumerate(task):
        measured = (np.rint(counts[-1])-np.rint(counts[-5]))*60/(1560*.02)
        error = ref-measured
        ff = np.interp(ref,speed,grid)
        base = ff+kp*error
        request = base+integ
        upper = np.minimum(u+10,1000)
        lower = np.maximum(u-10,0)
        accept = (abs(error)<12)&((request<upper)|(error<0))&((request>lower)|(error>0))
        integ = np.clip(integ+accept*ki*error*.005,-60,60)
        u = np.rint(np.clip(base+integ,lower,upper))
        rpm += (np.interp(u,grid,speed)-rpm)*(1-np.exp(-.005/np.interp(u,grid,tau)))
        counts.append(counts[-1]+rpm*1560*.005/60)
        cost += abs(rpm-ref)
    return cost/len(task)

train=np.repeat([40,100,160,220,280,180,80],120)
test=np.repeat(145+95*np.sin(2*np.pi*.6*np.arange(200)*.02),4)
a=np.array([run(axis,train) for axis in models])
b=np.array([run(axis,test) for axis in models])
common=np.argmin(a.mean(axis=0))
for i,side in enumerate(('left','right')):
    sel=slice(2*i,2*i+2)
    choice=np.argmin(a[sel].mean(axis=0))
    print(side,'shared',pairs[common],'split',pairs[choice],
          'validation MAE',b[sel,common].mean(),b[sel,choice].mean())
with (root/'gain_grid.csv').open('w',newline='') as f:
    out=csv.writer(f,lineterminator='\n')
    out.writerow(['axis','kp','ki','step_mae','sine_mae'])
    for i,axis in enumerate(models):
        for k,pair in enumerate(pairs):
            out.writerow([axis,*pair,round(a[i,k],4),round(b[i,k],4)])
