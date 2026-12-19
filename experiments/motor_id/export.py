"""Decode a stopped demo_motor_identification Report saved by SWD."""
import argparse
import csv
import math
from pathlib import Path
import struct


def export(path, vm):
    data = path.read_bytes()
    phase, fault, cmd, size = struct.unpack_from("<4I", data)
    mode = cmd & 0xFC00
    profile = (cmd & 255) if mode == 0x8000 else 0
    scan = mode == 0x4000
    speed = mode == 0x2000
    descending = mode == 0x800
    lengths = {0: 320, 0x400: 150, 0x1000: 440, 0x2000: 440}
    valid = (320 < size <= 770 and (cmd & 255) == 100) if descending else lengths.get(mode) == size
    if profile:
        valid = 1 <= profile <= 6 and size == 900
    if scan:
        valid = 1 <= (cmd & 255) <= 10 and size == 260 + 64*(cmd & 255)
    end = size - (200 if mode in (0x800, 0x1000, 0x2000) else 80)
    if (phase != 3 or fault or cmd & 0xFFFF0000 != 0x4D490000 or
            not valid or len(data) < 16 + 16*size or not math.isfinite(vm) or vm <= 0):
        raise ValueError(f"invalid trial: state={phase}, fault={fault}, size={size}")
    right = bool(cmd & 0x100)
    wheel = "right" if right else "left"
    raw = (cmd & 255) * (-1 if cmd & 0x200 else 1)
    rows = []
    for i in range(size):
        us, left_count, right_count, drive, adc = struct.unpack_from("<IiihH", data, 16 + 16*i)
        expected = raw if 40 <= i < end else 0
        if descending and 120 <= i < end:
            expected = (1 if raw > 0 else -1) * 10 * (5 - (i-120)//90)
        if scan:
            ramp = size - 220
            expected = 0
            if 40 <= i < ramp:
                expected = (1 if raw > 0 else -1) * (1+(i-40)//64) * 100
            elif ramp <= i < size-60:
                expected = int(raw*100*(size-60-i)/160)
        target = -raw if speed and 40 <= i < end else 0
        if profile:
            if abs(drive) > 1000 or ((i < 40 or i >= 760) and drive):
                raise ValueError("invalid profile drive")
            if 40 <= i < 600:
                j = ((i-40)//4)*4
                if profile <= 2:
                    target = (40,100,160,220,280,180,80)[j//80]
                elif profile <= 4:
                    target = 145 + 95*math.sin(0.018849556*j)
                elif profile == 5:
                    target = 40 + 240*(1-abs(j-280)/280)
                else:
                    target = 40 if j < 160 else 0 if j < 360 else -40 if j < 520 else 0
                target *= 1 if raw < 0 else -1
            if 600 <= i < 760:
                target = ""  # 退出闭环，按末值线性减 PWM
        elif speed and 40 <= i < end:
            if not 10 <= abs(raw) <= 40 or abs(drive) > 200 or drive * raw < 0:
                raise ValueError("invalid speed trial")
        elif drive != expected:
            raise ValueError("inconsistent command history")
        if (not i and us) or (i and not 4000 <= us - rows[-1][0] <= 6000):
            raise ValueError("inconsistent timestamps")
        # Both physical bridges move backwards for a positive SetDrive command.
        rows.append((us, wheel, -drive, right_count if right else left_count,
                     vm, drive, left_count, right_count,
                     target, adc if 0 < adc <= 4095 else ""))
    with path.with_suffix(".csv").open("x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow("time_us wheel applied_permille forward_count vm_v raw_drive left_count right_count target_rpm adc_code".split())
        writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vm", type=float, required=True, help="observed VM voltage")
    parser.add_argument("files", nargs="+", type=Path)
    args = parser.parse_args()
    for file in args.files:
        export(file, args.vm)
