import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from px4_msgs.msg import VehicleGlobalPosition, VehicleRatesSetpoint, OffboardControlMode, VehicleThrustSetpoint
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

best_effort_qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    depth=10
)

class ThrustController(Node):
    def __init__(self):
        super().__init__('thrust_controller')
        self.desired_height = 2.0

        self.sub0 = self.create_subscription(VehicleGlobalPosition,'/fmu/out/vehicle_global_position',self.cb_alt,best_effort_qos)

        self.pub0 = self.create_publisher(VehicleThrustSetpoint,'/fmu/in/vehicle_thrust_setpoint',best_effort_qos)
        self.pub1 = self.create_publisher(OffboardControlMode,"/fmu/in/offboard_control_mode",best_effort_qos)

    def cb_alt(self, msg):
        self.altitude = msg.alt
        self.error = self.desired_height - self.altitude
        self.p_gain = 0.025
        self.accel = 4*0.44+self.p_gain*self.error
        self.accel = 1.88

        top0 = OffboardControlMode()
        
        top0.position = False
        top0.velocity = False
        top0.acceleration = False
        top0.attitude = False
        top0.body_rate = False
        top0.thrust_and_torque = False
        top0.direct_actuator = True

        self.pub1.publish(top0)

        top1 = VehicleThrustSetpoint()
        top1.xyz[0] = float(0.0)
        top1.xyz[1] = float(0.0)
        top1.xyz[2] = float(self.accel)
        self.pub0.publish(top1)


def main(args=None):
    rclpy.init(args=args)
    node = ThrustController()
    rclpy.spin(node=node)
    node.destroy_node()
    rclpy.shutdown()
