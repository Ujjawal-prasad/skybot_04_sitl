import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import JointState
import numpy as np

class CogAndJ(Node):
    def __init__(self):
        super().__init__('COG_and_J_calc')

        self.theta_0 = + 0.45884
        self.theta_1 = + np.pi + 0.45884
        self.theta_2 = + np.pi - 0.45884
        self.theta_3 = - 0.45884

        # self.sub = self.create_subscription(JointState,'/skybot_04/joint_arm/state',self.listener_callback,10)

        self.pub0 = self.create_publisher(Vector3, 'skybot_04/COG', 10)
        self.pub1 = self.create_publisher(Vector3, 'skybot_04/J', 10)

        # Inertias as numpy arrays
        self.frame_inertia     = np.array([0.0015, 0.0015, 0.0015])
        self.arm_inertia       = np.array([0.0010, 0.0010, 0.0010])
        self.motor_inertia     = np.array([0.0005, 0.0005, 0.0005])
        self.propeller_inertia = np.array([0.0001, 0.0001, 0.0001])
        self.cover_inertia     = np.array([0.00005, 0.00005, 0.00005])

        # Masses
        self.frame_mass = 0.3
        self.arm_mass = 0.1
        self.motor_mass = 0.05
        self.prop_mass = 0.001
        self.cover_mass = 0.0005

        # Distances
        self.arm_x_dist = 0.03465
        self.arm_y_dist = 0.02568

        self.arm_com_dist = 0.03
        self.rot_com_dist = 0.06
        self.motor_com_hgt = -0.0025
        self.propeller_com_hgt = 0.015
        self.cover_com_hgt = 0.0175

        # Frame position
        self.frame_pos = np.array([0.0, 0.0, 0.0])


    # def listener_callback(self, msg):
    #     self.theta_0 = msg.position[0] + 0.45884
    #     self.theta_1 = msg.position[1] + np.pi + 0.45884
    #     self.theta_2 = msg.position[2] + np.pi - 0.45884
    #     self.theta_3 = msg.position[3] - 0.45884
    #     self.compute_and_publish()
        
    def rotation_matrix_z_3D(self, angle):
        return np.array([
            [np.cos(angle), -np.sin(angle), 0],
            [np.sin(angle),  np.cos(angle), 0],
            [0,              0,             1]
        ])

    def arm_J_rot(self, arm_vec, angle):
        J_mat = np.array([
            [arm_vec[0], 0, 0],
            [0, arm_vec[1], 0],
            [0, 0, arm_vec[2]]
        ])

        R = self.rotation_matrix_z_3D(angle)
        J_mat_rot = R @ J_mat @ R.T
        J_rot = np.diag(J_mat_rot)  
        return J_rot


    def compute_and_publish(self):
        # Arm COM positions
        self.arm_pos_0 = np.array([
            self.arm_x_dist + self.arm_com_dist*np.sin(self.theta_0),
            self.arm_y_dist + self.arm_com_dist*np.cos(self.theta_0),
            0.0
        ])
        self.arm_pos_1 = np.array([
            -self.arm_x_dist + self.arm_com_dist*np.sin(self.theta_1),
            -self.arm_y_dist + self.arm_com_dist*np.cos(self.theta_1),
            0.0
        ])
        self.arm_pos_2 = np.array([
            self.arm_x_dist + self.arm_com_dist*np.sin(self.theta_2),
            -self.arm_y_dist + self.arm_com_dist*np.cos(self.theta_2),
            0.0
        ])
        self.arm_pos_3 = np.array([
            -self.arm_x_dist + self.arm_com_dist*np.sin(self.theta_3),
            self.arm_y_dist + self.arm_com_dist*np.cos(self.theta_3),
            0.0
        ])

        # Motor COM positions
        self.motor_pos_0 = np.array([
            self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_0),
            self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_0),
            self.motor_com_hgt
        ])
        self.motor_pos_1 = np.array([
            -self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_1),
            -self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_1),
            self.motor_com_hgt
        ])
        self.motor_pos_2 = np.array([
            self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_2),
            -self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_2),
            self.motor_com_hgt
        ])
        self.motor_pos_3 = np.array([
            -self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_3),
            self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_3),
            self.motor_com_hgt
        ])

        # Propeller COM positions
        self.propeller_pos_0 = np.array([
            self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_0),
            self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_0),
            self.propeller_com_hgt
        ])
        self.propeller_pos_1 = np.array([
            -self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_1),
            -self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_1),
            self.propeller_com_hgt
        ])
        self.propeller_pos_2 = np.array([
            self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_2),
            -self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_2),
            self.propeller_com_hgt
        ])
        self.propeller_pos_3 = np.array([
            -self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_3),
            self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_3),
            self.propeller_com_hgt
        ])

        # Cover COM positions
        self.cover_pos_0 = np.array([
            self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_0),
            self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_0),
            self.cover_com_hgt
        ])
        self.cover_pos_1 = np.array([
            -self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_1),
            -self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_1),
            self.cover_com_hgt
        ])
        self.cover_pos_2 = np.array([
            self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_2),
            -self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_2),
            self.cover_com_hgt
        ])
        self.cover_pos_3 = np.array([
            -self.arm_x_dist + self.rot_com_dist*np.sin(self.theta_3),
            self.arm_y_dist + self.rot_com_dist*np.cos(self.theta_3),
            self.cover_com_hgt
        ])


        self.masses = np.array([self.frame_mass,self.arm_mass,self.motor_mass,self.prop_mass,self.cover_mass])
        self.positions = np.array([self.frame_pos,self.arm_pos_0,self.arm_pos_1,self.arm_pos_2,self.arm_pos_3,self.motor_pos_0,self.motor_pos_1,self.motor_pos_2,self.motor_pos_3,self.propeller_pos_0,self.propeller_pos_1,self.propeller_pos_2,self.propeller_pos_3,self.cover_pos_0,self.cover_pos_1,self.cover_pos_2,self.cover_pos_3])
        
        self.skybot_04_com = (self.masses[0]*self.positions[0]
                              +self.masses[1]*np.sum(self.positions[1:5],axis=0)
                              +self.masses[2]*np.sum(self.positions[5:9],axis=0)
                              +self.masses[3]*np.sum(self.positions[9:13],axis=0)
                              +self.masses[4]*np.sum(self.positions[13:17],axis=0))/np.sum(self.masses[0:5],axis=0)
        
        self.skybot_04_J = (self.frame_inertia - self.masses[0]*((self.positions[0]-self.skybot_04_com)**2)
                            +self.arm_J_rot(self.arm_inertia,self.theta_0) - self.masses[1]*((self.positions[1]-self.skybot_04_com)**2)
                            +self.arm_J_rot(self.arm_inertia,self.theta_1) - self.masses[1]*((self.positions[2]-self.skybot_04_com)**2)
                            +self.arm_J_rot(self.arm_inertia,self.theta_2) - self.masses[1]*((self.positions[3]-self.skybot_04_com)**2)
                            +self.arm_J_rot(self.arm_inertia,self.theta_3) - self.masses[1]*((self.positions[4]-self.skybot_04_com)**2)
                            +self.motor_inertia - self.masses[2]*((self.positions[5]-self.skybot_04_com)**2)
                            +self.motor_inertia - self.masses[2]*((self.positions[6]-self.skybot_04_com)**2)
                            +self.motor_inertia - self.masses[2]*((self.positions[7]-self.skybot_04_com)**2)
                            +self.motor_inertia - self.masses[2]*((self.positions[8]-self.skybot_04_com)**2)
                            +self.propeller_inertia - self.masses[3]*((self.positions[9]-self.skybot_04_com)**2)
                            +self.propeller_inertia - self.masses[3]*((self.positions[10]-self.skybot_04_com)**2)
                            +self.propeller_inertia - self.masses[3]*((self.positions[11]-self.skybot_04_com)**2)
                            +self.propeller_inertia - self.masses[3]*((self.positions[12]-self.skybot_04_com)**2)
                            +self.cover_inertia - self.masses[4]*((self.positions[13]-self.skybot_04_com)**2)
                            +self.cover_inertia - self.masses[4]*((self.positions[14]-self.skybot_04_com)**2)
                            +self.cover_inertia - self.masses[4]*((self.positions[15]-self.skybot_04_com)**2)
                            +self.cover_inertia - self.masses[4]*((self.positions[16]-self.skybot_04_com)**2)
                            )

        msg0 = Vector3()
        msg0.x = float(self.skybot_04_com[0])
        msg0.y = float(self.skybot_04_com[1])
        msg0.z = float(self.skybot_04_com[2])

        msg1 = Vector3()
        msg1.x = float(self.skybot_04_J[0])
        msg1.y = float(self.skybot_04_J[1])
        msg1.z = float(self.skybot_04_J[2])

        self.pub0.publish(msg0)
        self.pub1.publish(msg1)

def main(args=None):
    rclpy.init(args=args)
    COG_and_J_calc = CogAndJ()
    rclpy.spin(COG_and_J_calc)
    COG_and_J_calc.destroy_node()
    rclpy.shutdown()