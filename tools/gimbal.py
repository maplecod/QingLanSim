#!/usr/bin/env python3
"""直接用 Gazebo Transport 调节机鼻相机，与 PX4 舵面输出相互独立。"""
import argparse
import math
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

LIMITS = {'yaw': (-120., 120.), 'pitch': (0., 90.)}


def commands(yaw=None, pitch=None):
    result = []
    for axis, value in (('yaw',yaw),('pitch',pitch)):
        if value is None:
            continue
        lo, hi = LIMITS[axis]
        if not lo <= value <= hi:
            raise ValueError(f'{axis} 的角度应在 {lo:g} 至 {hi:g} 度之间')
        topic = '/plane/gimbal/' + axis + '_cmd'
        result.append(['gz','topic','-t',topic,'-m','gz.msgs.Double','-p',f'data: {math.radians(value):.15g}'])
    if not result:
        raise ValueError('请给出 --yaw 或 --pitch，单位为度')
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--yaw',type=float,help='相对机头的偏航角，向左为正，±120 度')
    ap.add_argument('--pitch',type=float,help='相对机体的下俯角，水平为 0，正下方为 90 度')
    ap.add_argument('--dry-run',action='store_true',help='仅显示要发送的 Gazebo 命令')
    a = ap.parse_args()
    try:
        args = commands(a.yaw,a.pitch)
    except ValueError as e:
        ap.error(str(e))
    if a.dry_run:
        import shlex
        for line in args:print(shlex.join(line))
        return 0
    if not shutil.which('gz'):
        ap.error('未找到 gz，请在运行固定翼仿真的同一 Gazebo 环境执行')
    try:
        with ThreadPoolExecutor(max_workers=2) as pool:
            pending = [pool.submit(subprocess.run,cmd,check=True,timeout=8) for cmd in args]
            for job in pending:job.result()
    except (OSError,subprocess.SubprocessError) as e:
        print(f'云台命令未能全部发送，{e}',file=sys.stderr)
        return 1
    print('已发布角度指令。请通过 /plane/gimbal/joint_states 查看实际转角。')
    return 0


if __name__=='__main__':
    sys.exit(main())
