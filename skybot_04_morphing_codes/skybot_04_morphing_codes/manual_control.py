import rclpy
from rclpy.node import Node
from mavros_msgs.msg import RCIn
from geometry_msgs.msg import Vector3
class RC(Node):
    def __init__(self):
        super().__init__('rc')
        self.sub = self.create_subscription(RCIn, '/mavros/rc/in', self.callback, 10)
        self.pub = self.create_publisher(Vector3, '/vehicle/desired_acceleration', 10)
        self.fb = 0.0
        self.lr = 0.0
        self.up = -9.82

    def callback(self, msg):
        self.fb = -(msg.channels[1]-1500)/50
        self.lr = -(msg.channels[0]-1500)/50
        self.up = -9.82 #- (msg.channels[2]-1500)/500

        msg0 = Vector3()
        msg0.x = self.fb
        msg0.y = self.lr
        msg0.z = self.up
        self.pub.publish(msg0)

def main(args=None):
    rclpy.init(args=args)
    node = RC()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


