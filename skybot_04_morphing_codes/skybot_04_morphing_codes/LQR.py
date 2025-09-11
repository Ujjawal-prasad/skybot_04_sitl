#!/home/flow/ros_python_env/bin/python3


import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import Vector3
from px4_msgs.msg import VehicleRatesSetpoint, VehicleTorqueSetpoint,SensorCombined
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import numpy as np
from control.matlab import *

best_effort_qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    depth=10
)

class LQRTorqueController(Node):
    def __init__(self):
        super().__init__('lqr_torque_controller')
        self.sub0 = self.create_subscription(VehicleRatesSetpoint,'/fmu/in/vehicle_rates_setpoint',self.vrs_callback,best_effort_qos)
        self.sub1 = self.create_subscription(SensorCombined,'fmu/out/sensor_combined',self.sc_callcack,best_effort_qos)
        self.sub2 = self.create_subscription(Vector3,'/skybot_04/J',self.J_callback,best_effort_qos)

        self.pub0 = self.create_publisher(VehicleTorqueSetpoint,'/fmu/in/vehicle_torque_setpoint',best_effort_qos)

        self.desired_body_rates = np.array([
            [0],
            [0],
            [0]
            ])
        self.body_rates = np.array([
            [0],
            [0],
            [0]
            ])
        self.angular_accelaration = np.array([
            [0],
            [0],
            [0]
            ])
        self.time_diff = 0.004
        self.torque = np.array([
            [0],
            [0],
            [0]
            ])
        self.desired_torque = np.array([
            [0],
            [0],
            [0]
            ])
        self.J = np.array([
            [2,0,0],
            [0,2,0],
            [0,0,2]
        ])
        self.alpha = 0.4
        self.Q_wt = 2.3
        self.timer = self.create_timer(0.01, self.compute_and_publish)  # 10 ms loop


    def vrs_callback(self,msg: VehicleRatesSetpoint):
        self.desired_body_rates = np.array([
            [msg.roll],
            [msg.pitch],
            [msg.yaw]
            ])

    def sc_callcack(self,msg: SensorCombined):
        self.w0 = self.body_rates
        self.body_rates = np.array([
            [msg.gyro_rad[0]],
            [msg.gyro_rad[1]],
            [msg.gyro_rad[2]]
            ])
        self.w1 = self.body_rates
        self.angular_accelaration = (self.w1 - self.w0)/0.04

    def J_callback(self,msg: Vector3):
        self.J[0][0] = msg.x
        self.J[1][1] = msg.y
        self.J[2][2] = msg.z

    def compute_and_publish(self):
        
        eps = 1e-5  # regularization
        Jd = np.array([max(self.J[0,0], eps),
                    max(self.J[1,1], eps),
                    max(self.J[2,2], eps)])
        self.Jinv = np.diag(1.0 / Jd)
        omega = self.body_rates.flatten()
        Jomega = (self.J @ self.body_rates).flatten()
        self.torque = self.J@self.angular_accelaration + np.cross(omega,Jomega).reshape(3,1)
        self.ref_torque = self.J@self.angular_accelaration + np.cross(omega,Jomega).reshape(3,1) #body rate dynamics of a multirotor

        self.state = np.array([
            [self.body_rates],
            [self.torque]
            ])

        self.A = np.block([
        [np.zeros((3,3)), self.Jinv],
        [np.zeros((3,3)), np.eye(3)/self.alpha]
        ])
        self.B = np.block([
            [np.zeros((3,3))],
            [np.eye(3)/self.alpha]
        ])
        self.Q = self.Q_wt * np.eye(6) 
        self.R = np.eye(3)              

        self.K ,self.S, self.E= lqr(self.A,self.B,self.Q,self.R)
        
        self.state_diff = np.vstack([
            (self.desired_body_rates - self.body_rates).reshape(3,1),
            (self.ref_torque - self.torque).reshape(3,1)
        ])

        self.desired_torque = self.K @ self.state_diff + np.cross(omega, Jomega).reshape(3,1) + self.J @ self.angular_accelaration
        self.desired_torque = self.desired_torque.flatten()
        # self.get_logger().info(f"desired torque: {self.desired_torque}")

        msg = VehicleTorqueSetpoint()
        msg.xyz[0] = float(self.desired_torque[0])
        msg.xyz[1] = float(self.desired_torque[1])
        msg.xyz[2] = float(self.desired_torque[2])
        self.pub0.publish(msg)



def main(args=None):
    rclpy.init(args=args)
    node = LQRTorqueController()
    rclpy.spin(node=node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()