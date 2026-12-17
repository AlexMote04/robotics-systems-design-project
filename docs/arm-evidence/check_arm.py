"""Offline smoke checks against a local point_arm.py. Real ROS and SDK are never imported."""
import importlib.util,sys,types,json,contextlib,io
from types import SimpleNamespace as NS
from pathlib import Path
path = Path(sys.argv[1])
spec=importlib.util.spec_from_file_location('arm',path)
app=importlib.util.module_from_spec(spec)
spec.loader.exec_module(app)
def module(k,**attrs):
    m=types.ModuleType(k)
    m.__dict__.update(attrs)
    sys.modules[k]=m
    return m
class Node:
    def __init__(self,name):
        assert name=='real_point_arm'
        self.sub={}
    def create_subscription(self,t,k,cb,n):self.sub[k]=cb
    def create_publisher(self,t,k,n):
        assert k=='/arm_real/result'
        return NS(publish=lambda msg:results.append(json.loads(msg.data)))
    def get_logger(self):return NS(info=lambda s:None,warning=lambda s:None,error=lambda s:None)
    def destroy_node(self):pass
class Fake:
    def __init__(self,*a):self.xyz=[10.,20.,30.,0.,0.,0.]
    def set_fresh_mode(self,x):pass
    def get_fresh_mode(self):return 0
    def get_coords(self):return self.xyz.copy()
    def get_gripper_value(self):return 10
    def set_gripper_state(self,state,speed):events.append(('grip',state))
    def send_coords(self,target,speed,mode):
        events.append(('move',mode,tuple(target)))
        if case=='stalled':return
        self.xyz=list(target)
        if case=='offset' and len(events)==1:self.xyz[0]+=bias
    def get_error_information(self):return 0
    def is_moving(self):return 0
    def is_power_on(self):return 1
    def stop(self):events.append(('stop',))
def spin(node,timeout_sec):
    if not sent:
        sent.append(1)
        node.sub['/arm_real/'+op](NS(data=pose))
        if case=='busy':node.sub['/arm_real/move_and_place'](NS(data=pose))
    elif case=='stop' and not node.stopped:node.sub['/arm/stop'](NS(data=True))
def sleep(t):
    global clock
    clock+=t
app.time=NS(monotonic=lambda:clock,sleep=sleep)
module('rclpy',spin_once=spin,init=lambda:None,ok=lambda:len(results)<(2 if case=='busy' else 1),try_shutdown=lambda:None)
module('rclpy.node',Node=Node)
module('rclpy.executors',ExternalShutdownException=RuntimeError)
module('geometry_msgs.msg',PointStamped=NS)
module('std_msgs.msg',Bool=NS,Empty=NS,Float64MultiArray=NS,String=NS)
module('pymycobot.mycobot280',MyCobot280=Fake)
sys.argv=['point_arm.py','--move-only']
for case, bias in [(op,0) for op in ('grasp','place','stalled','busy','stop','malformed')] + [('offset',b) for b in (-8,-7.5,-4.1,4.1,7.5,8)]:
    events,results,sent,clock=[],[],[],0
    pose=[60.,70.,100.,10.,20.,30.] if case!='malformed' else [1,2]
    op='move_and_place' if case=='place' else 'move_and_grasp'
    with contextlib.redirect_stdout(io.StringIO()):app.main()
    r=results[-1]
    assert r['operation']==op
    if case in ['grasp','offset','busy']:
        assert r['ok'] and r['state']=='holding_unverified'
        assert [e[:2] for e in events]==[('move',0),('grip',0),('move',1),('grip',1),('move',1),('move',0)]
        assert events[2][-1][2]==50 and events[4][-1][2]==100
        if case=='offset':
            assert events[2][-1][0]==events[4][-1][0]==60+bias
            print(f"X bias {bias:+.1f} mm | commanded descent X {events[2][-1][0]:.1f} mm | remaining gap {7.5-abs(bias):.1f} mm |",end=' ')
        if case=='busy':assert not results[0]['ok'] and 'Busy' in results[0]['message']
    if case=='place':
        assert r['ok'] and r['state']=='idle' and [e[:2] for e in events]==[('move',0),('grip',0),('move',0)]
    if case in ('stop','stalled'):
        assert not r['ok'] and r['state']=='fault' and ('stop',) in events and all(e[0]!='grip' for e in events)
    if case=='malformed':assert not r['ok'] and not events
    print(case,'PASS',r['ok'],r['state'])
