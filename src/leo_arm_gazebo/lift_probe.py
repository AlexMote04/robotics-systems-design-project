"""Prototype fixed-scene Gazebo-only lift probe (radian commands)."""
import json
from pathlib import Path
import re
import subprocess
import time
from ament_index_python.packages import get_package_share_directory
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

p=Path(__file__).parent
names=json.loads((Path(get_package_share_directory('leo_arm_gazebo'))/'joints.json').read_text())
poses=json.loads((p/'poses.json').read_text())
rclpy.init()
n=rclpy.create_node('gazebo_lift_probe')
feedback={}
def update(m):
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

def phase(label, goal, gripper, seconds):
    last=[feedback[j] for j in names[:6]]
    start=time.monotonic()
    while time.monotonic()-start<seconds+1:
        t=min((time.monotonic()-start)/seconds,1.)
        t=t*t*(3-2*t)
        q=[a+(b-a)*t for a,b in zip(last,goal)]
        for pub,v in zip(pubs,q+[gripper,gripper,-gripper,-gripper,-gripper,gripper]):
            pub.publish(Float64(data=v))
        rclpy.spin_once(n,timeout_sec=.025)
        time.sleep(.01)
    error=max(abs(feedback[j]-q) for j,q in zip(names,goal))
    print(label,'max arm error',round(error,3),'block',block_pose(),flush=True)
    if error>.10: raise RuntimeError(f'{label}: arm did not reach pose')

try:
    deadline=time.monotonic()+15
    while not all(j in feedback for j in names):
        if time.monotonic()>deadline: raise RuntimeError('No complete feedback')
        rclpy.spin_once(n,timeout_sec=.1)
    initial=block_pose()
    print('initial block',initial,flush=True)
    if any(abs(a-b) > .01 for a,b in zip(initial,(.22,0,.415))):
        raise RuntimeError('Reset the Gazebo world before running the lift probe')
    phase('above',poses['above'],.10,4)
    phase('descend',poses['grasp'],.10,3)
    phase('close',poses['grasp'],-.49,1)
    phase('lift',poses['lift'],-.49,3)
    raised=block_pose()
    time.sleep(1)
    retained=block_pose()
    success=min(raised[2],retained[2])-initial[2]>.04 and max(abs(retained[i]-initial[i]) for i in (0,1))<.05
    print('PASS lifted and held' if success else 'FAIL block not lifted and held',raised,retained,flush=True)
    raise SystemExit(0 if success else 1)
finally:
    n.destroy_node()
    rclpy.shutdown()
