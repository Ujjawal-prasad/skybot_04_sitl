import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Vector3
from px4_msgs.msg import VehicleAttitude, SensorCombined
import numpy as np

def quat_multiply(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2
    ])


qos_profile = QoSProfile(
    reliability = ReliabilityPolicy.BEST_EFFORT,
    durability = DurabilityPolicy.VOLATILE,
    depth=10
)

class HighLevelController(Node):
    def __init__(self):
        super().__init__('high_level_controller')
        self.sub0 = self.create_subscription(VehicleAttitude,'/fmu/out/vehicle_attitude',self.listener_callback_0,qos_profile)
        self.sub1 = self.create_subscription(Vector3,'/vehicle/desired_accelaration',self.listener_callback_1,10)
        self.sub2 = self.create_subscription(SensorCombined,'/fmu/out/sensor_combined',self.listener_callback_2,qos_profile)
        self.reset_counter = 0
    
    def listener_callback_0(self,msg: VehicleAttitude):
        self.quat = msg.q
        # self.dq = msg.delta_q_reset
        # if(self.reset_counter!= msg.quat_reset_counter):
        #     self.quat = quat_multiply(self.dq,self.quat)
        #     self.reset_counter = msg.quat_reset_counter
        
    def listener_callback_1(self,msg: Vector3):
        self.desired_accel = np.array([msg[0],msg[1],msg[2]])

    def listener_callback_2(self,msg: SensorCombined):
        self.current_accel = msg.accelerometer_m_s2
        # self.get_logger().info(
        #     f"current_accelaration: {msg.accelerometer_m_s2}"
        # )

    def compute_desired_body_rate(self):
        self.da = np.array(self.desired_accel[:3])
        self.ca = np.array(self.current_accel[:3])

        self.norm_da = np.linalg.norm(self.da)
        self.norm_ca = np.linalg.norm(self.ca)

        self.eda = self.da / self.norm_da
        self.eca = self.ca / self.norm_ca

        self.error_quat_vec_dir = np.cross(self.eca, self.eda)
        self.norm_quat_vec_dir = np.linalg.norm(self.error_quat_vec_dir)
        if self.norm_quat_vec_dir > 1e-8:  
            self.standard_error_quat_vec_dir = self.error_quat_vec_dir / self.norm_quat_vec_dir
        else:
            self.standard_error_quat_vec_dir = np.array([0.0, 0.0, 0.0])

        cos_theta = np.clip(np.dot(self.eca, self.eda), -1.0, 1.0)
        theta = np.arccos(cos_theta)

        self.error_quat = np.concatenate((
            [np.cos(theta / 2.0)],
            np.sin(theta / 2.0) * self.standard_error_quat_vec_dir
        ))

        self.time_constant = 0.1
        self.desired_body_rate = (2/self.time_constant)*(np.sign(self.error_quat[0]))*self.error_quat[1:4]


def main(args=None):
    rclpy.init(args=args)
    node = HighLevelController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()