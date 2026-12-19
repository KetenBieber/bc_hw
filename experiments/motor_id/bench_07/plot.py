"""Recreate the figure after replay.py."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np
from analyse import ROOT, FREQ, load, response

if any(f.name == 'Microsoft YaHei' for f in font_manager.fontManager.ttflist):
    plt.rcParams['font.family'] = 'Microsoft YaHei'
plt.rcParams.update({'axes.unicode_minus':False,'axes.spines.top':False,
                     'axes.spines.right':False,'font.size':10,'axes.titlepad':12})
fig, ((a,b),(c,d)) = plt.subplots(2,2,figsize=(13,7.6),layout="constrained")
blue, red, gray, teal = '#1358a6','#bf4833','#545e70','#00776b'
trials = {k:rows for k,*rows in load()}
for ax in (a,b,c,d):
    ax.grid(True,alpha=.17)
    ax.set_axisbelow(True)
for ax,mode in [(a,3),(b,4)]:
    t,u,w,v,pwm = trials[f'ff_{mode}_1']
    i = slice(40,600)
    ax.step(t[i]-.2,u[i],where='post',color=gray,ls='--',label='目标')
    ax.plot(t[i]-.2,trials[f'fs_{mode}_1'][2][i].mean(1),color='#af99c6',label='原斜率双轮均值')
    ax.plot(t[i]-.2,w[i,0],color=blue,lw=1.5,label='新左轮')
    ax.plot(t[i]-.2,w[i,1],color=red,lw=1.3,label='新右轮')
    ax.set(xlabel='时间 (s)', ylabel='轮速 (rpm)',xlim=(0,2.8),ylim=(-5,345))
    ax.legend(ncol=4,frameon=False,fontsize=9,loc='upper center')
a.set_title('双轮阶跃   |   每档 0.4 s，PWM 斜率从 10 提至 15 ‰ / 拍')
b.set_title('正弦跟踪   |   145 ± 95 rpm，0.6 Hz')
z = np.array([response(f,*trials[f'ff_{i+7}_1'][:3]) for i,f in enumerate(FREQ)])
db = 20*np.log10(abs(z/z[0]))
phase = np.unwrap(np.angle(z),axis=0)*180/np.pi
c.axhline(-3,ls='--',color=gray)
for j, color in enumerate([blue,red]):
    cross = np.interp(-3,db[5:7,j][::-1],[8,6])
    print('Hz',cross)
    c.plot(FREQ,db[:,j],'-o',color=color,label=('左轮' if j==0 else '右轮')+f'  {cross:.1f} Hz',ms=4)
c.set(xlabel='指令频率 (Hz)',ylabel='相对 0.5 Hz 的增益 (dB)',title='小信号带宽   |   120 ± 12 rpm，虚线为 −3 dB')
c.legend(frameon=False)
x = np.arange(560)*.005
ys = np.loadtxt(ROOT/'gym_forward.csv',delimiter=',',skiprows=1)
d.plot(x,ys[:,:2].mean(1),color='#af99c6',label='原 Gym')
d.plot(x,trials['ff_6_1'][2][40:600].mean(1),color=gray,lw=2.5,label='实测')
d.plot(x,ys[:,2:].mean(1),color=teal,ls='--',label='新 Gym')
d.set(xlabel='时间 (s)',ylabel='双轮均速 (rpm)',title='未参与拟合的阶跃   |   固定车体 PhysX 回放',xlim=(0,2.8),ylim=(-10,265))
d.legend(ncol=3,loc='upper center',frameon=False)
fig.savefig(ROOT/'results.png',dpi=155)
np.savetxt(ROOT/'frequency.csv',np.column_stack([FREQ,abs(z),db,phase]),delimiter=',',
           header='Hz,gain_L,gain_R,dB_L,dB_R,phase_L_deg,phase_R_deg',comments='',fmt='%.5f')
