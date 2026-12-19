"""Record Vehicle Release snapshots via J-Link without halting the MCU.
Run from repository root with matching firmware and map. Python 3 x64.
"""
import csv
import ctypes as c
import re
import shutil
import struct
import sys
import time
from pathlib import Path

def record(link, seconds, output):
    def read(address, size):
        data = c.create_string_buffer(size)
        n = link.JLINKARM_ReadMemEx(address, size, data, 4)
        if n != size:
            print(n, data.raw)
            raise RuntimeError("SWD read failed")
        return data.raw

    mapping = Path("build/Release/bc_hw.map").read_text()
    def addr(name):
        return int(re.search(r"(?m)^([0-9a-f]+)\s+\w+\s+\w+\s+\d+\s+" + name + r"\s*$", mapping)[1], 16)

    gyro = addr("gyro")
    imu = addr("imu_data")
    if any(read(0x40012C34, 16)):
        raise RuntimeError("Check TIM1 PWM")
    fields = ("updates gaps qw qx qy qz wx wy wz bx by bz roll pitch yaw "
              "acc_error recovery_trigger calibration valid startup ignored recovery overrange ms seq").split()
    with open(output, "x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(fields)
        end = time.monotonic() + seconds
        prev = None
        count = 0
        print("start", struct.unpack("<4I", read(imu + 32, 16)), flush=True)
        while time.monotonic() < end:
            # Only accept two identical reads of a published snapshot.
            a = read(gyro + 8, 88)
            if a == read(gyro + 8, 88):
                row = struct.unpack("<2I15fI5B3x2I", a)
                if row[0] != prev:
                    writer.writerow(row)
                    prev = row[0]
                    count += 1
                    if count % 50 == 1:
                        f.flush()
            time.sleep(0.008)
        print("end", struct.unpack("<4I", read(imu + 32, 16)), "rows", count)
        if not count:
            raise RuntimeError("No snapshots")

if __name__ == "__main__":
    j = c.WinDLL(str(Path(shutil.which("JLink.exe")).with_name("JLink_x64.dll")))
    if j.JLINKARM_EMU_SelectByUSBSN(int(sys.argv[1])) < 0:
        raise RuntimeError("Probe selection failed")
    j.JLINKARM_Open.restype = c.c_char_p
    error = j.JLINKARM_Open()
    if error:
        raise RuntimeError(error)
    try:
        buf = c.create_string_buffer(256)
        if j.JLINKARM_ExecCommand(b"Device = STM32F103C8", buf, 256) < 0:
            raise RuntimeError(buf.value)
        j.JLINKARM_TIF_Select(1)
        j.JLINKARM_SetSpeed(4000)
        if j.JLINKARM_Connect() < 0 or j.JLINKARM_IsHalted():
            raise RuntimeError("Target not running")
        record(j, float(sys.argv[2]), sys.argv[3])
    finally:
        j.JLINKARM_Close()
