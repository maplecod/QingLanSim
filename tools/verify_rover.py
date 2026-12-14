#!/usr/bin/env python3
"""Ubuntu 上实际启动默认标定场，不下发车速。用独立 ROS 域及 Gazebo 分区避免串话。"""
import argparse
from pathlib import Path
import os,signal,shutil,sys,subprocess,tempfile

root=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser()
parser.add_argument('--headless',action='store_true',help='仅在支持 EGL 的显卡环境使用')
parser.add_argument('--timeout',type=float,default=75.)
args=parser.parse_args()
if sys.platform!='linux':raise SystemExit('请在目标 Ubuntu 24.04 环境运行此检查。')
gz=shutil.which('gz')
if not gz:raise SystemExit('请先加载 Gazebo Harmonic 环境。')
env=os.environ.copy()
env['GZ_PARTITION']='rover_test_'+str(os.getpid())
env['ROS_DOMAIN_ID']=str(20+os.getpid()%60)
env['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
with tempfile.TemporaryDirectory(prefix='rover_check_') as folder:
    run=[sys.executable,str(root/'run.py'),'rover','--world','bench']
    subprocess.run(run+['--generate-only',folder],env=env,check=True,cwd=root)
    subprocess.run([gz,'sdf','-k',str(Path(folder)/'sim.sdf')],env=env,check=True,timeout=90)
    proc=subprocess.Popen(run+(['--headless'] if args.headless else []),env=env,cwd=root,start_new_session=True)
    try:
        result=subprocess.run([sys.executable,str(root/'scripts/monitor.py'),'--bench','--timeout',str(args.timeout)],
                              env=env,cwd=root,timeout=args.timeout+30)
        result.check_returncode()
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGTERM)
                proc.wait(timeout=10)
