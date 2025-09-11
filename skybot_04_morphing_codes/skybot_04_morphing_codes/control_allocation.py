import rclpy
from rclpy.node import Node
from px4_msgs.msg import VehicleTorqueSetpoint, VehicleThrustSetpoint, ActuatorMotors
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import JointState
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import numpy as np 

best_effort_qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    depth=10
)

class ControlAllocation(Node):
    def __init__(self):
        super().__init__('control_allocation')

        self.sub0 = self.create_subscription(VehicleTorqueSetpoint,'/fmu/in/vehicle_torque_setpoint',self.Tor_callback,best_effort_qos)
        self.sub1 = self.create_subscription(VehicleThrustSetpoint,'/fmu/in/vehicle_thrust_setpoint',self.thrust_callback,best_effort_qos)
        self.sub2 = self.create_subscription(Vector3,'skybot_04/COG',self.com_callback,best_effort_qos)
        # self.sub3 = self.create_subscription(JointState,'/skybot_04/joint_arm/state',self.listener_callback,10)
        # self.sub4 = self.create_subscription(Vector3,'/vehicle/desired_acceleration',self.rc_callback,10)

        self.pub0 = self.create_publisher(ActuatorMotors,'fmu/in/actuator_motors',best_effort_qos)

        self.theta_0 = 0.45884
        self.theta_1 = np.pi + 0.45884
        self.theta_2 = np.pi - 0.45884
        self.theta_3 = - 0.45884

        self.arm_x_dist = 0.03465
        self.arm_y_dist = 0.02568
        self.rot_com_dist = 0.06
        self.momentum_constant = 0.016
        self.desired_yaw = 0.00
        self.rc_thrusts = 0.00

        self.tor_x_sens = 100
        self.tor_y_sens = 100

        self.desired_torque = np.array([
            [0.2],
            [0],
            [0]
        ])
        self.desired_thrust = np.array([
            [0],
            [0],
            [1.88]
        ])
        self.force = np.array([
            [0],
            [0],
            [0],
            [0]
        ])
        self.com = np.array([
            [0],
            [0],
            [0]
        ])
        self.timer = self.create_timer(0.01, self.compute_and_publish)

    def Tor_callback(self, msg:VehicleTorqueSetpoint):
        self.desired_torque = np.array([
            [msg.xyz[0]],
            [msg.xyz[1]],
            [msg.xyz[2]]
        ])

    def thrust_callback(self, msg:VehicleThrustSetpoint):
        self.desired_thrust = np.array([
            [msg.xyz[0]],
            [msg.xyz[1]],
            [msg.xyz[2]]
        ])
    def com_callback(self, msg:Vector3):
        self.com = np.array([
            [msg.x],
            [msg.y],
            [msg.z]
        ])
    
    # def rc_callback(self, msg):
    #     self.rc_thrusts = -msg.z - 8.4

    # def listener_callback(self, msg):
    #     self.theta_0 = msg.position[0] + 0.45884
    #     self.theta_1 = msg.position[1] + np.pi + 0.45884
    #     self.theta_2 = msg.position[2] + np.pi - 0.45884
    #     self.theta_3 = msg.position[3] - 0.45884

    def compute_and_publish(self):
        self.motor_pos_0 = np.array([
            [self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_0)],
            [self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_0)]
        ])
        self.motor_pos_1 = np.array([
            [-self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_1)],
            [-self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_1)]
        ])
        self.motor_pos_2 = np.array([
            [self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_2)],
            [-self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_2)]
        ])
        self.motor_pos_3 = np.array([
            [-self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_3)],
            [self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_3)]
        ])

        self.Mxy = np.array([
            [self.motor_pos_0[1][0] - self.com[1][0], self.motor_pos_0[0][0] - self.com[0][0]],
            [self.motor_pos_1[1][0] - self.com[1][0], self.motor_pos_1[0][0] - self.com[0][0]],
            [self.motor_pos_2[1][0] - self.com[1][0], self.motor_pos_2[0][0] - self.com[0][0]],
            [self.motor_pos_3[1][0] - self.com[1][0], self.motor_pos_3[0][0] - self.com[0][0]],
        ])
        self.Mxy = self.Mxy.T

        self.A = np.array([
            [self.motor_pos_0[1][0] - self.com[1][0],self.motor_pos_1[1][0] - self.com[1][0],self.motor_pos_2[1][0] - self.com[1][0],self.motor_pos_3[1][0] - self.com[1][0]],
            [self.motor_pos_0[0][0] - self.com[0][0],self.motor_pos_1[0][0] - self.com[0][0],self.motor_pos_2[0][0] - self.com[0][0],self.motor_pos_3[0][0] - self.com[0][0]],
            [                 self.momentum_constant,                 self.momentum_constant,                -self.momentum_constant,                -self.momentum_constant],
            [                                      1,                                      1,                                      1,                                      1]
        ])

        self.A[0] *= self.tor_x_sens
        self.A[1] *= self.tor_y_sens

        self.B = np.array([
            [self.desired_torque[0][0]],
            [self.desired_torque[1][0]],
            [self.desired_yaw],
            [self.desired_thrust[2][0]]
            ])

        self.f = np.linalg.solve(self.A,self.B)
        self.f = self.f.flatten()
        self.f = np.clip(self.f,0.0,1.0)
        print(self.f)

        # self.f *=1.6

        msg1 = ActuatorMotors()

        # set timestamps
        msg1.timestamp = int(self.get_clock().now().nanoseconds / 1000)   # PX4 wants [µs]
        msg1.timestamp_sample = msg1.timestamp

        # set motor outputs
        msg1.control = np.full(12, float('nan'), dtype=np.float32)  # fill all with NaN
        msg1.control[0] = float(self.f[0])
        msg1.control[1] = float(self.f[1])
        msg1.control[2] = float(self.f[2])
        msg1.control[3] = float(self.f[3])

        # reversible_flags optional unless you need bidirectional motors
        msg1.reversible_flags = 0

        self.pub0.publish(msg1)
            
def main(args=None):
    rclpy.init(args=args)
    node = ControlAllocation()
    rclpy.spin(node=node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()