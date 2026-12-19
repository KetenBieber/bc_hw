"""Run from any directory. Optional --decode PATH takes dual report binary dumps."""
import csv
import struct
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
CSV = ROOT / 'trials.csv'
FREQ = [.5, 1, 2, 3, 4, 6, 8, 10, 12, 15]


def decode(folder):
    data = []
    for file in sorted(folder.glob('*.bin')):
        raw = file.read_bytes()
        tag, mode, rep = file.stem.split('_')
        cmd = 0x4D440000 + 256*(tag[1]=='f') + 512*(tag[0]=='b') + int(mode)
        if len(raw) != 14416 or struct.unpack_from('<4I', raw) != (3, 0, cmd, 900):
            raise ValueError(file)
        data.extend((file.stem, *row) for row in struct.iter_unpack('<IhhhhHh', raw[16:]))
    if not data:
        raise ValueError(folder)
    with CSV.open('w', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow('trial us left right left_drive right_drive adc target_centirpm'.split())
        writer.writerows(data)


def load():
    trials = {}
    with CSV.open() as f:
        reader = csv.reader(f)
        next(reader)
        for name, *row in reader:
            trials.setdefault(name, []).append(list(map(float, row)))
    for name, rows in trials.items():
        t, l, r, a, b, v, u = np.array(rows).T
        if len(t) != 900 or np.max(abs(np.diff(t)-5000)) > 1000:
            raise ValueError(name)
        x = np.stack([l, r], axis=1)
        w = np.zeros_like(x)
        w[4:] = (x[4:] - x[:-4])*60e6/1560/(t[4:]-t[:-4])[:, None]
        yield name, t*1e-6, u/100, w, v, np.stack([a,b], axis=1)


def response(freq, t, u, w):
    phase = 2*np.pi*freq*t[200:600]
    basis = np.stack([np.ones_like(phase), np.sin(phase), np.cos(phase)], axis=1)
    dc, s, c = np.linalg.lstsq(basis, np.column_stack((u,w))[200:600], rcond=None)[0]
    z = s + 1j*c
    return z[1:] / z[0]


if __name__ == '__main__':
    if sys.argv[1:2] == ['--decode']:
        decode(Path(sys.argv[2]))
    for name, t, u, w, v, pwm in load():
        mode = int(name.split('_')[1])
        err = abs(w-u[:, None])
        slew = 15 if name[1]=='f' else 10
        pct = (abs(np.diff(pwm[39:600], axis=0)) >= slew).mean(0)*100
        print(name, 'drop %.2f%%' % (100*(1-v.min()/v[:40].mean())),
              'MAE', err[40:600].mean(0).round(2), 'slew%', pct.round(1),
              'gap %.2f' % abs(w[40:600,0]-w[40:600,1]).mean())
        if mode >= 7:
            freq = FREQ[mode-7]
            z = response(freq,t,u,w)
            print(freq, abs(z).round(3), np.angle(z, deg=True).round(1))
