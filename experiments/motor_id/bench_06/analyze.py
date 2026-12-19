"""Reproduce supply and tracking metrics from the synchronised PA6 capture."""
from pathlib import Path
import csv
from collections import defaultdict
import numpy as np
import matplotlib.pyplot as plt

root = Path(__file__).parent
groups = defaultdict(list)
with (root/"trials.csv").open() as f:
    for r in csv.DictReader(f):
        groups[r["trial"]].append(r)

def reference(profile, j):
    i = j - j % 4
    if profile in (1,2):
        return [40,100,160,220,280,180,80][i//80]
    if profile in (3,4):
        return 145 + 95*np.sin(0.018849556*i)
    if profile == 5:
        return 40+240*(1-abs(i-280)/280)
    return 40 if i < 160 else 0 if i < 360 else -40 if i < 520 else 0

series = {}
with (root/"summary.csv").open("w",newline="") as f:
    out = csv.writer(f,lineterminator="\n")
    out.writerow("trial idle_code min_code drop_percent max_100ms_rpm mean_abs_error_rpm last100_rpm_by_level".split())
    for trial, rows in sorted(groups.items()):
        axis, profile, rep = trial.split("_")
        mode = int(profile)
        t, l, r, u, adc = np.array([[int(row[k]) for k in ("us","left","right","raw_drive","adc")] for row in rows]).T
        assert np.max(np.abs(r if axis[0]=="l" else l)) <= 1
        assert np.all((np.diff(t)>=4000)&(np.diff(t)<=6000))
        x = (l if axis[0]=="l" else r)*(1 if axis[1]=="f" else -1)
        idle = adc[5:40].mean()
        drop = 100*(1-adc/idle)
        speed = np.r_[np.zeros(4),(x[4:]-x[:-4])*60e6/1560/(t[4:]-t[:-4])]
        def avg(i):
            return (x[i]-x[i-20])*60e6/1560/(t[i]-t[i-20])
        peak = max(abs(avg(i)) for i in range(20,len(rows)))
        target = np.zeros(len(t))
        if mode <= 6:
            target[40:600] = [reference(mode,j) for j in range(560)]
            mae = round(np.mean(abs(target[40:600]-speed[40:600])),3)
            ends = range(120,601,80) if mode in (1,2) else []
        else:
            mae = ""
            ends = range(104,41+64*mode,64)
        final = " ".join(f"{avg(i):.2f}" for i in ends)
        series[trial] = ((t-t[40])*1e-6,speed,target,drop,u)
        out.writerow([trial,round(idle,2),adc.min(),round(max(drop),3),round(peak,2),mae,final])

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei"]
plt.rcParams["axes.unicode_minus"] = False
fig, axes = plt.subplots(3, 2, figsize=(13,10),layout="constrained")
for ax in axes.flat:
    ax.grid(alpha=.18)
    ax.spines[["right","top"]].set_visible(False)
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("轮速 (rpm)")
for axis, label, color in [("lf","左轮前进","#006493"),("rf","右轮前进","#d35c27"),
                           ("lb","左轮后退","#439caa"),("rb","右轮后退","#aa7870")]:
    t,speed,_,drop,u=series[axis+"_10_1"]
    for ax,y in zip(axes[0],[speed,drop]):
        ax.plot(t,y,lw=1.25,label=label,color=color)
    for ax,p in zip(axes.flat[2:],[2,4,5,6]):
        if p==6 and axis.endswith("b"):
            continue
        if p in (2,4) and axis.startswith("r"):
            p-=1
        t,speed,target,drop,u=series[f"{axis}_{p}_1"]
        m=(t<2.8)&(t>=-.01)
        ax.plot(t[m],speed[m],label=label,color=color,lw=1.1)
        if axis=="lf":
            ax.plot(t[m],target[m],"--",lw=1.7,color="#18232e",label="目标",zorder=6)
axes[0,1].set_ylabel("相对静止压降 (%)")
for ax,name in zip(axes.flat,["10% 至 100% 占空比扫描","PA6 同步测量 · 每 5 ms 平均",
                           "阶跃 · 最高 280 rpm","正弦 · 0.6 Hz","斜坡 · 40 至 280 rpm","停稳后换向 · ±40 rpm"]):
    ax.set_title(name,loc="left",weight="bold")
fig.legend(*axes[1,0].get_legend_handles_labels(),loc="outside lower center",ncol=5)
fig.suptitle("MG513P30   /   12 V 架空实测     各轮单独运行，按命令时刻对齐",fontsize=15)
fig.savefig(root/"results.png",dpi=140)
