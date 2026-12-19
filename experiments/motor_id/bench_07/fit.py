"""Fit same-direction closed-loop responses. SI internally. Delay in 5 ms steps."""
import json
import sys
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares
from analyse import load, ROOT

RAD = np.pi/30


def predict(u, gain, cap, delay):
    v = ref = 0.
    history = [0.]*4
    out = []
    for i in range(len(u)):
        out.append(sum(history)*.25)
        target = u[i-delay] if i >= delay else 0.
        old = v
        ref += max(-.005*cap, min(.005*cap, target-ref))
        v += .005*gain*(ref-v)
        history[i%4] = (old+v)*.5
    return np.array(out)


def fit(urdf):
    robot = ET.parse(urdf)
    trials = {key: ((u[:600]*RAD).tolist(), w[:600]*RAD)
              for key, _, u, w, _, _ in load() if key[1]=='f'}
    result = {}
    for j, side in enumerate(['left', 'right']):
        name = 'wheel_'+side+'_joint'
        joint = robot.find(f"joint[@name='{name}']")
        assert joint.find('axis').get('xyz') == '0 1 0'
        link = joint.find('child').get('link')
        inertia = float(robot.find(f"link[@name='{link}']/inertial/inertia").get('iyy'))

        def errors(p, delay, modes):
            return np.concatenate([(predict(u, *p, delay)-w[:,j])[40:]
                                   for k,(u,w) in trials.items() if int(k.split('_')[1]) in modes])/RAD

        options = []
        for delay in range(11):
            opt = least_squares(errors, [55, 110], bounds=([1, 10],[200, 400]),
                                args=(delay,[3,4]), x_scale='jac')
            options.append((opt.cost, delay, opt.x))
        _, delay, p = min(options)
        result[name] = dict(inertia=inertia, gain_per_s=p[0], cap_rad_s2=p[1],
                            delay_steps=delay, velocity_p=inertia*p[0], ramp_torque=inertia*p[1])
        print(name, result[name])
        for modes in [[3,4],[5],[6],range(7,17)]:
            e = errors(p,delay,modes)
            print(modes, 'MAE %.2f RMSE %.2f rpm' % (abs(e).mean(), np.sqrt(np.mean(e**2))))
    (ROOT/'model.json').write_text(json.dumps(result, indent=2)+'\n')


if __name__ == '__main__':
    fit(sys.argv[1])
