"""End-to-end ROS preview, with typed intents and synthetic map revisions."""
import json,time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

rclpy.init();n=Node('assert_cmcr_goal_preview')
got=[]
n.create_subscription(String,'/cmcr_shadow/goal_preview',lambda m:got.append(json.loads(m.data)),10)
maps=n.create_publisher(String,'/cmcr_shadow/nav_snapshot',10)
intents=n.create_publisher(String,'/cmcr_shadow/intent',10)
def tick(t=.15):
    end=time.monotonic()+t
    while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.035)
try:
    end=time.monotonic()+20
    while (not maps.get_subscription_count() or not intents.get_subscription_count()) and time.monotonic()<end:tick()
    assert maps.get_subscription_count() and intents.get_subscription_count()
    s=dict(map_id='demo',revision=1,robot='robot',robot_zone='hall',
           zones=['hall','kitchen','office'],edges=[['hall','kitchen'],['hall','office'],['office','kitchen']],blocked_edges=[])
    def case(rev,blocked,want,want_route):
        got.clear();s.update(revision=rev,blocked_edges=blocked)
        finish=time.monotonic()+4
        while time.monotonic()<finish:
            maps.publish(String(data=json.dumps(s)));tick()
            intents.publish(String(data=json.dumps(dict(map_id='demo',revision=rev,kind='go',target='kitchen'))));tick()
            for row in got:
                if row.get('decision')==want and row['route']==want_route:return row
        raise AssertionError((rev,want,got))
    a=case(1,[],'preview',['hall','kitchen'])
    b=case(2,[['hall','kitchen']],'preview',['hall','office','kitchen'])
    c=case(3,[['hall','kitchen'],['office','kitchen']],'blocked',None)
    assert c['goal_preview'] is None
    tick()
    assert not any(t in ('/cmd_vel','/robot_planner/goal') for t,_ in n.get_topic_names_and_types())
    print(json.dumps(dict(goal_cases=[a,b,c],commands_published=False)),flush=True)
finally:
    n.destroy_node();rclpy.try_shutdown()
