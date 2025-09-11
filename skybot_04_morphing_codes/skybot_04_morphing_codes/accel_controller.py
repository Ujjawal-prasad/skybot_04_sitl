import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Vector3
from std_msgs.msg import Float32
from px4_msgs.msg import VehicleAttitude, SensorCombined, VehicleRatesSetpoint, OffboardControlMode,VehicleThrustSetpoint
import numpy as np

best_effort_qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    depth=10
)

class HighLevelController(Node):
    def __init__(self):
        super().__init__('high_level_controller')

        # State
        self.quat = np.array([1.0, 0.0, 0.0, 0.0])  # body->earth
        self.current_accel = np.array([0.0, 0.0, 0.0])  # body frame (FRD)
        self.desired_accel = np.array([0.0, 0.0, 0.0])  # assume earth/NED
        self.time_constant = 10
        self.req_thrust = 0.0

        self.sub_des_2 = self.create_subscription(
            Vector3, '/vehicle/desired_acceleration', self.cb_des_accel, 10
        )
        self.sub_sens = self.create_subscription(
            SensorCombined, '/fmu/out/sensor_combined', self.cb_sensors, best_effort_qos
        )
        self.sub_thrust = self.create_subscription(
            VehicleThrustSetpoint,'/fmu/in/vehicle_thrust_setpoint',self.cb_thrust,best_effort_qos
        )

        # Pub
        self.pub_rates = self.create_publisher(VehicleRatesSetpoint, '/fmu/in/vehicle_rates_setpoint', best_effort_qos)

        # Timer @100 Hz
        self.timer = self.create_timer(0.01, self.compute_and_publish)

    def cb_des_accel(self, msg: Vector3):
        self.desired_accel = np.array([msg.x, msg.y, msg.z], dtype=float)

    def cb_sensors(self, msg: SensorCombined):
        self.current_accel = np.array(msg.accelerometer_m_s2, dtype=float)
        alpha = 0.98  # smoothing factor
        self.current_accel = alpha*self.current_accel + (1-alpha)*np.array(msg.accelerometer_m_s2)


    def cb_thrust(self, msg: VehicleThrustSetpoint):
        self.req_thrust = msg.xyz[2]

    def compute_and_publish(self):
        # Require valid data
        if not np.isfinite(self.current_accel).all() or not np.isfinite(self.desired_accel).all():
            return

        da_body = self.desired_accel
        ca_body = self.current_accel

        # Normalize with guards
        n_da = np.linalg.norm(da_body)
        n_ca = np.linalg.norm(ca_body)
        if n_da < 1e-6 or n_ca < 1e-6:
            return

        eda = da_body / n_da
        
        eca = ca_body / n_ca
        
        

        # Error axis & angle
        axis = np.cross(eca, eda)
        
        n_axis = np.linalg.norm(axis)
        if n_axis < 1e-8:
            # Already aligned (or exactly opposite where axis is undefined)
            # Handle 180° flip: pick any orthogonal axis if dot≈-1
            cos_th = float(np.clip(np.dot(eca, eda), -1.0, 1.0))
            if cos_th < -0.999999:
                # Choose an orthogonal axis deterministically
                tmp = np.array([1.0, 0.0, 0.0])
                if abs(np.dot(eca, tmp)) > 0.9:
                    tmp = np.array([0.0, 1.0, 0.0])
                axis = np.cross(eca, tmp)
                axis /= np.linalg.norm(axis)
                theta = np.pi
            else:
                theta = 0.0
                axis = np.array([0.0, 0.0, 0.0])
        else:
            axis /= n_axis
            cos_th = float(np.clip(np.dot(eca, eda), -1.0, 1.0))
            theta = np.arccos(cos_th)

        # Error quaternion [w, x, y, z]
        w = np.cos(theta / 2.0)
        vec = np.sin(theta / 2.0) * axis
        q_err = np.array([w, vec[0], vec[1], vec[2]])
        # self.get_logger().info(f"error quat: {q_err}")

        # Desired body rate (3D)
        omega = (2.0 / self.time_constant) * np.sign(q_err[0]) * q_err[1:4]
        # self.get_logger().info(f"omeag: {omega}")
        # Publish
        msg = VehicleRatesSetpoint()
        msg.roll = float(omega[0])
        msg.pitch = -float(omega[1])
        msg.yaw = float(omega[2])
        msg.thrust_body = [0.0, 0.0, -self.req_thrust]   
        msg.reset_integral = False        

        self.pub_rates.publish(msg)    


def main(args=None):
    rclpy.init(args=args)
    node = HighLevelController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


