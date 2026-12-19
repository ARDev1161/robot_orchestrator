"""Verify a real generated depth image, its features, and CMCR activity."""
import json, math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from depth_features import decode_image

class Probe(Node):
    def __init__(self):
        super().__init__('assert_cmcr_depth')
        self.depth=[];self.states=[];self.features=0
        self.create_subscription(Image,'/cmcr_sim/depth',self.read_depth,qos_profile_sensor_data)
        self.create_subscription(String,'/cmcr_shadow/features',self.read_features,10)
        self.create_subscription(String,'/cmcr_shadow/state',self.read_state,10)
    def read_depth(self,m):
        a=decode_image(m);v=float(a[a.shape[0]//2,a.shape[1]//2])
        if math.isfinite(v):self.depth.append(v)
    def read_features(self,m):
        f=json.loads(m.data)['vision']
        assert len(f)==128 and all(-1<=v<=1 for v in f)
        self.features+=1
    def read_state(self,m):
        s=json.loads(m.data)
        assert set(s['port_rms'])=={'pddl','audio','vision'}
        if s['port_rms']['vision']>0 and s['layer_rms'][-1]>0:
            self.states.append(s['tick'])

rclpy.init(); n=Probe()
try:
    end=time.monotonic()+50
    while time.monotonic()<end and min(len(n.depth),len(n.states),n.features)<3:rclpy.spin_once(n,timeout_sec=.2)
    summary=dict(depth=n.depth[:5],frames=n.features,active_ticks=n.states[:5])
    print(json.dumps(summary),flush=True)
    assert min(len(n.depth),len(n.states),n.features)>=3,summary
    assert all(1.75<v<2.25 for v in n.depth[:3]),summary
    assert n.states==sorted(set(n.states))
    assert not any(t in ('/cmd_vel','/robot_planner/goal') for t,_ in n.get_topic_names_and_types())
finally:
    n.destroy_node();rclpy.try_shutdown()
