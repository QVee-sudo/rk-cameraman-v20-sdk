"""Finite Linux/ROS demonstration entry; no dependency installation or automatic SSH."""
from pathlib import Path
import os,runpy,sys
ROOT=Path(__file__).resolve().parents[2]
if sys.platform!='linux':raise SystemExit('Run in the qualified Linux ROS/MuJoCo environment; this entry does not install ROS on Windows.')
folders=['src/adapters/ros2/unified_follow','src/adapters/mujoco/camp','src/adapters/mujoco/camp_control']
for folder in folders:sys.path.insert(0,str(ROOT/folder))
# Child processes need the same adapter paths as the entry interpreter.
os.environ['PYTHONPATH']=os.pathsep.join([str(ROOT/folder) for folder in folders]+[os.environ.get('PYTHONPATH','')])
runpy.run_path(str(ROOT/'src/adapters/ros2/unified_follow/integration_run.py'),run_name='__main__')
