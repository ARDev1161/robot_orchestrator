"""Gazebo depth image adapter. 16 × 8 ROI summaries, never camera control."""
import numpy as np


def features(depth):
    if depth.ndim != 2 or depth.shape[0]<8 or depth.shape[1]<16:
        raise ValueError('depth image too small for feature grid')
    vals=[]
    for row in np.array_split(depth,8,axis=0):
        for tile in np.array_split(row,16,axis=1):
            ok=tile[np.isfinite(tile)&(tile>0)]
            vals.append(float(np.clip(np.percentile(ok,20),0,6)/6) if ok.size else -1.)
    return vals


def decode_image(msg):
    mapping={'32FC1':('f4',1.),'16UC1':('u2',.001)}
    if msg.encoding not in mapping:
        raise ValueError(f'unsupported depth image: {msg.encoding}')
    code,scale=mapping[msg.encoding]
    dtype=np.dtype(('>' if msg.is_bigendian else '<')+code)
    width,height,step=msg.width,msg.height,msg.step
    if (width<16 or height<8 or width*height>2_100_000
            or step<width*dtype.itemsize or len(msg.data)!=step*height):
        raise ValueError('bad depth image dimensions or strides')
    return np.ndarray((height,width),dtype=dtype,buffer=bytes(msg.data),
                      strides=(step,dtype.itemsize)).astype(np.float32)*scale


def main():
    import json
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    rclpy.init()
    class Adapter(Node):
        def __init__(self):
            super().__init__('cmcr_sim_depth_features')
            self.pub=self.create_publisher(String,'/cmcr_shadow/features',10)
            self.create_subscription(Image,'/cmcr_sim/depth',self.image,qos_profile_sensor_data)
        def image(self,msg):
            try:
                self.pub.publish(String(data=json.dumps({'vision':features(decode_image(msg))})))
            except ValueError as e:
                self.get_logger().warn(str(e),throttle_duration_sec=2.)
    node=Adapter()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
if __name__=='__main__':main()
