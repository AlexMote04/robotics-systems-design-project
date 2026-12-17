#!/usr/bin/env python3
"""Fixed-scene Gazebo pick, place and retract verification (radian commands)."""
import json
from pathlib import Path
import re
import subprocess
import time
from ament_index_python.packages import get_package_share_directory
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from leo_manipulation.pick_place_flow import run_pick_place

p=Path(get_package_share_directory('leo_arm_gazebo'))
names=json.loads((p/'joints.json').read_text())
poses=json.loads((p/'pick_place_poses.json').read_text())
rclpy.init()
n=rclpy.create_node('gazebo_pick_place_check')
feedback={}
sim_time=0.0

def update(m):
    global sim_time
    sim_time=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    feedback.update(zip(m.name,m.position))
n.create_subscription(JointState,'/arm_sim/joint_states',update,10)
pubs=[n.create_publisher(Float64,f'/arm_sim/{j}/target',10) for j in names]

def block_pose():
    data=subprocess.check_output(['gz','topic','-e','-t','/world/arm_lab/pose/info','-n','1'],text=True,timeout=5)
    match=re.search(r'name: "red_block"[^}]*?position \{([^}]+)\}',data,re.S)
    if not match:
        raise RuntimeError('No red_block pose in Gazebo')
    fields=dict(re.findall(r'([xyz]):\s*([-+\d.eE]+)',match[1]))
    return tuple(float(fields.get(key,0)) for key in 'xyz')

def phase(label, goal, gripper, seconds, settle_seconds=1.0):
    last=[feedback[j] for j in names[:6]]
    start=sim_time
    deadline=time.monotonic()+max(15,seconds*6)
    error=float('inf')
    while time.monotonic()<deadline:
        elapsed=sim_time-start
        t=min(max(elapsed/seconds,0.),1.)
        t=t*t*(3-2*t)
        q=[a+(b-a)*t for a,b in zip(last,goal)]
        for pub,v in zip(pubs,q+[gripper,gripper,-gripper,-gripper,-gripper,gripper]):
            pub.publish(Float64(data=v))
        rclpy.spin_once(n,timeout_sec=.025)
        time.sleep(.01)
        error=max(abs(feedback[j]-target) for j,target in zip(names,goal))
        if elapsed>=seconds+settle_seconds and error<=.10:
            print(label,'max arm error',round(error,3),'block',block_pose(),flush=True)
            return
    raise RuntimeError(f'{label}: trajectory timeout (error {error:.3f} rad)')

try:
    deadline=time.monotonic()+15
    while not all(j in feedback for j in names):
        if time.monotonic()>deadline: raise RuntimeError('No complete feedback')
        rclpy.spin_once(n,timeout_sec=.1)
    initial=block_pose()
    print('initial block',initial,flush=True)
    if any(abs(a-b) > .01 for a,b in zip(initial,(.22,0,.415))):
        raise RuntimeError('Reset the Gazebo world before running the pick/place check')
    timing = {
        'above': (3.2, .75),
        'descend': (3., 1.),
        'close': (1., 1.),
        'lift': (3., 1.),
        'transfer over bin': (5., 1.),
        'lower over bin': (2., 1.),
        'release': (1., 1.),
        'retract above bin': (2., 1.),
        'return home': (4.5, .75),
    }

    def execute(label, pose_key, gripper_open):
        seconds, settle = timing[label]
        phase(label, poses[pose_key], .10 if gripper_open else -.49,
              seconds, settle_seconds=settle)

    def verify_lift():
        raised=block_pose()
        time.sleep(1)
        retained=block_pose()
        if min(raised[2],retained[2])-initial[2]<=.04:
            raise RuntimeError(f'Block did not stay lifted: {raised}, {retained}')

    def verify_above_bin():
        x,y,z=block_pose()
        if abs(x)>.035 or abs(y-.23)>.035 or z<.39:
            raise RuntimeError(f'Block is not held over the bin: {(x,y,z)}')

    run_pick_place(execute, verify_lift=verify_lift,
                   verify_above_bin=verify_above_bin)
    def in_bin(p):
        x,y,z=p
        return abs(x)<.040 and abs(y-.23)<.040 and .310<z<.34
    final=block_pose()
    time.sleep(1)
    settled=block_pose()
    success=in_bin(final) and in_bin(settled) and max(abs(a-b) for a,b in zip(final,settled))<.005
    print('PASS placed in bin and returned home' if success else 'FAIL placement',final,settled,flush=True)
    raise SystemExit(0 if success else 1)
finally:
    n.destroy_node()
    rclpy.shutdown()
