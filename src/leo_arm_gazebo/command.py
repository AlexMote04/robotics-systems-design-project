#!/usr/bin/env python3
"""Simulation-only joint command; degrees for six arm axes, optional gripper angle."""
import argparse, json, math, time
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import rclpy
from std_msgs.msg import Float64
p=argparse.ArgumentParser()
p.add_argument('degrees',nargs=6,type=float)
p.add_argument('--gripper',type=float,default=0.0,help='master finger angle in radians (-0.5 to 0.15)')
a=p.parse_args()
names=json.loads((Path(get_package_share_directory('leo_arm_gazebo'))/'joints.json').read_text())
limits=[2.9321,2.4434,2.6179,2.6179,2.7052,3.14159]
values=[math.radians(x) for x in a.degrees]
if any(not math.isfinite(v) or abs(v)>lim for v,lim in zip(values,limits)): p.error('Arm target outside simulation limits')
if not math.isfinite(a.gripper) or not -0.5<=a.gripper<=0.15: p.error('Gripper outside common finger limits')
values += [a.gripper,a.gripper,-a.gripper,-a.gripper,-a.gripper,a.gripper]
rclpy.init(); n=rclpy.create_node('arm_sim_command')
if n.get_namespace() != '/': raise RuntimeError('Run without namespace')
pubs=[n.create_publisher(Float64,'/arm_sim/'+j+'/target',10) for j in names]
end=time.monotonic()+2
while time.monotonic()<end:
    for pub,v in zip(pubs,values): pub.publish(Float64(data=v))
    rclpy.spin_once(n,timeout_sec=0.05)
n.destroy_node(); rclpy.shutdown()
